/*
 * test_fwu_model.c
 *
 * DEV-699: a fault simulator for the Shimmer3R firmware update (copy-install).
 * It runs the real FwUpdate code (records, boot loop, image checks, update
 * session) on a simulated flash (the app slot, both holding areas and the two
 * status pages) and hand-off block, with a copy of the boot stage's start-up
 * sequence and copy routine, and a host that updates the unit as
 * docs/SHIMMER3R_FIRMWARE_UPDATE.md section 7.4 says.
 *
 * It builds start states (updates, a failed update, abandoned downloads,
 * flashes from outside, nearly full and compacted pages, ...), runs a sequence
 * of updates from each (good, bad, abandoned, outside, same image, older,
 * retried), and repeats each run once for every single fault at every step: a
 * power cut or failed write or erase of each kind, a reset with and without
 * the hand-off block, sensing starting, the host going silent, power
 * toggling, a flash from outside, a dead page, or a status-page or image word
 * that becomes unreadable (a status-page word is one copy of a record or of
 * the page header; each copy is also a write of its own, so the power cuts
 * fall in each copy and between the two). After each it checks the unit ends on
 * the newest good firmware, never starts a failed or older image, tells the
 * host the truth, and still takes the next update.
 *
 * KNOWN OUTCOMES are listed in knownClass(), as narrowly as each can be put;
 * any other outcome fails the test.
 *
 * KEEP IN STEP: boot() copies the hand-off reads and writes of the boot
 * stage's start-up (BootStage/boot_main.c in shimmer3r-firmware) step for step,
 * so a reset can be put between any two, and copyToApp() copies
 * BootHw_copyToApp() (BootStage/boot_hw.c). Change them together.
 *
 * RUNS:
 *   (no arguments)  CI: states 1, 13, 21 and 27 with the good and bad
 *                   sequences, every fault: about 150,000 runs, 1-2 minutes.
 *   full            every state and sequence: about 3.5 million runs, about
 *                   45 minutes on one core (each state runs on its own, so
 *                   "<n>" for n = 0..29 splits it across cores: about 5
 *                   minutes on 12).
 *   <n>             state n, every sequence.
 *   list            the states and the length of each sequence.
 *   x 0x420 <state> <sequence> <kind> <step> <mode> <keep> <page> <word>
 *                   one run in detail, as printed after each outcome.
 *   S<seed>         random histories with one fault each (N runs).
 * Environment: SC=<n> sweeps only sequence n.
 * It exits 1 if any outcome is not a known one.
 *
 * WHY THE GUARD BELOW - do not remove it. Both firmware projects compile every
 * .c file in this repository, and this file defines main(). Only the
 * host-test build passes -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include "FwUpdate/option2_copy/shimmer_fwu_boot.h"
#include "FwUpdate/option2_copy/shimmer_fwu_handoff.h"
#include "FwUpdate/option2_copy/shimmer_fwu_image.h"
#include "FwUpdate/option2_copy/shimmer_fwu_layout.h"
#include "FwUpdate/option2_copy/shimmer_fwu_records.h"
#include "FwUpdate/option2_copy/shimmer_fwu_session.h"
#include <setjmp.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef NP
#define NP 2 /* pages modelled per image region */
#endif
#define QP     512
#define NPAGES (3 * NP + 2)

enum
{
  ST_OK = 0,
  ST_BAD = 1,
  ST_PHANTOM = 2
};

typedef struct
{
  uint8_t d[NPAGES][QP][16];
  uint8_t st[NPAGES][QP];
  uint8_t dead[NPAGES];
} flash_t;

typedef struct
{
  flash_t f;
  fwu_handoff_t h;
  uint32_t wdt;
} unit_t;

static unit_t U;

static int pageOf(uint32_t a)
{
  int r, p;
  if (a >= FWU_STATUS_PAGE1_ADDR)
  {
    p = (a - FWU_STATUS_PAGE1_ADDR) / 0x2000;
    if (p > 1)
    {
      abort();
    }
    return 3 * NP + p;
  }
  if (a >= FWU_AREA2_ADDR)
  {
    r = 2;
    p = (a - FWU_AREA2_ADDR) / 0x2000;
  }
  else if (a >= FWU_AREA1_ADDR)
  {
    r = 1;
    p = (a - FWU_AREA1_ADDR) / 0x2000;
  }
  else if (a >= FWU_APP_ADDR)
  {
    r = 0;
    p = (a - FWU_APP_ADDR) / 0x2000;
  }
  else
  {
    fprintf(stderr, "addr %x\n", a);
    abort();
  }
  if (p >= NP)
  {
    fprintf(stderr, "page %x\n", a);
    abort();
  }
  return r * NP + p;
}

/* ---- fault injection ---- */
enum
{
  F_NONE,
  F_CUT,
  F_FAIL,
  F_WORD,
  F_DEAD,
  F_HANDOFF,
  F_CUTB,
  F_SENSE,
  F_QUIET,
  F_OUT,
  F_POW
};

typedef struct
{
  int kind;
  long at;
  int mode;
  int keep;
  int pg, q;
} fault_t;

static fault_t F;
static long ops, bnd;
static bool fired;
static bool armed;
static jmp_buf rst;

enum
{
  R_CUT = 1,
  R_CUTLOST,
  R_SOFT,
  R_WDG,
  R_DONE
};

static int trace;
static bool sensing;
static uint32_t rs = 1;

static uint32_t rnd(void)
{
  rs = rs * 1103515245u + 12345u;
  return rs >> 8;
}

static void wordBad(void)
{
  U.f.st[F.pg][F.q] = ST_BAD;
  for (int i = 0; i < 16; i++)
  {
    U.f.d[F.pg][F.q][i] = (uint8_t) rnd();
  }
}

static long wordFrom(void)
{
  return F.at;
}

static void tickFault(void)
{ /* called before every flash op and at every boundary */
  if (!armed || fired)
  {
    return;
  }
  if (F.kind == F_WORD && bnd == wordFrom())
  {
    fired = true;
    wordBad();
    if (trace)
    {
      printf("   ** word p%d q%d bad\n", F.pg, F.q);
    }
  }
  if (F.kind == F_DEAD && bnd == F.at)
  {
    fired = true;
    U.f.dead[F.pg] = 1;
    if (trace)
    {
      printf("   ** page %d dead\n", F.pg);
    }
  }
  if (F.kind == F_HANDOFF && bnd == F.at)
  {
    fired = true;
    memset(&U.h, 0, sizeof U.h);
    if (trace)
    {
      printf("   ** handoff lost\n");
    }
  }
  if (F.kind == F_CUTB && bnd == F.at)
  {
    fired = true;
    if (trace)
    {
      printf("   ** cut at boundary keep%d\n", F.keep);
    }
    bnd++;
    longjmp(rst, F.keep ? R_CUT : R_CUTLOST);
  }
}

static void outside(int k);
static int expectOut, newest;
static bool inApp;
static bool extPower;
static int stage;
static bool outAtEnd;
static void ticks(int n);

static void boundary(void)
{
  tickFault();
  if (armed && !fired && bnd == F.at)
  {
    if (F.kind == F_SENSE && inApp)
    {
      fired = true;
      sensing = true;
      ticks(80);
    }
    if (F.kind == F_QUIET && inApp)
    {
      fired = true;
      bnd++;
      ticks(130);
      bnd--;
    }
    if (F.kind == F_POW)
    {
      fired = true;
      extPower = !extPower;
      if (inApp)
      {
        ticks(F.mode);
      }
    }
    if (F.kind == F_OUT)
    {
      fired = true;
      outAtEnd = (stage == 1);
      outside(F.mode);
      bnd++;
      longjmp(rst, R_CUTLOST);
    }
  }
  if (armed)
  {
    bnd++;
  }
}

static bool fRead(uint32_t a, void *dst, uint32_t len)
{
  uint8_t *o = dst;
  bool ok = true;
  if (a == FWU_BOOT_VERSION_ADDR)
  {
    memset(dst, 0, len);
    return true;
  }
  while (len)
  {
    int p = pageOf(a), q = (a & 0x1fff) / 16, b = a & 15;
    uint32_t n = 16 - b;
    if (n > len)
    {
      n = len;
    }
    memcpy(o, &U.f.d[p][q][b], n);
    if (U.f.st[p][q] == ST_BAD)
    {
      ok = false;
    }
    a += n;
    o += n;
    len -= n;
  }
  return ok;
}

/* write modes: 0 none, 1 unreadable, 2 readable garbage, 3 full, 4 phantom(reads erased, cannot be written) */
static void putW(int p, int q, const uint8_t *s, int mode)
{
  switch (mode)
  {
    case 0:
      break;
    case 1:
      U.f.st[p][q] = ST_BAD;
      memcpy(U.f.d[p][q], s, 16);
      for (int i = 0; i < 16; i++)
      {
        U.f.d[p][q][i] |= (uint8_t) rnd();
      }
      break;
    case 2:
      memcpy(U.f.d[p][q], s, 16);
      memset(U.f.d[p][q] + 8, 0xFF, 8);
      U.f.st[p][q] = ST_OK;
      break;
    case 3:
      memcpy(U.f.d[p][q], s, 16);
      U.f.st[p][q] = ST_OK;
      break;
    case 4:
      U.f.st[p][q] = ST_PHANTOM;
      break;
  }
}

static bool erased(int p, int q)
{
  for (int i = 0; i < 16; i++)
  {
    if (U.f.d[p][q][i] != 0xFF)
    {
      return false;
    }
  }
  return U.f.st[p][q] == ST_OK;
}

static bool fWrite(uint32_t a, const void *s)
{
  int p = pageOf(a), q = (a & 0x1fff) / 16;
  tickFault();
  if (armed)
  {
    ops++;
  }
  bool can = erased(p, q) && !U.f.dead[p];
  if (trace > 1 && p >= 3 * NP)
  {
    const uint8_t *b = s;
    printf("   op%ld W p%d q%d %02x %02x %02x %02x %s\n", ops, p - 3 * NP, q,
        b[0], b[1], b[2], b[3], can ? "" : "CANNOT");
  }
  if (armed && !fired && (F.kind == F_CUT || F.kind == F_FAIL) && ops == F.at)
  {
    fired = true;
    if (trace)
    {
      printf("   ** %s write p%d q%d mode%d\n",
          F.kind == F_CUT ? "cut" : "fail", p, q, F.mode);
    }
    if (can)
    {
      putW(p, q, s, F.mode);
    }
    if (F.kind == F_CUT)
    {
      longjmp(rst, F.keep ? R_CUT : R_CUTLOST);
    }
    return false;
  }
  if (!can)
  {
    return false;
  }
  putW(p, q, s, 3);
  return true;
}

static void er(int p, int q)
{
  memset(U.f.d[p][q], 0xFF, 16);
  U.f.st[p][q] = ST_OK;
}

/* erase modes: 0 none,1 all words unreadable,2 first half erased,3 full,4 second half erased, 5 header kept others erased, 6 only header erased, 7 random mix */
static void doErase(int p, int mode)
{
  for (int q = 0; q < QP; q++)
  {
    switch (mode)
    {
      case 0:
        break;
      case 1:
        U.f.st[p][q] = ST_BAD;
        break;
      case 2:
        if (q < QP / 2 && q < 40)
        {
          er(p, q);
        }
        else if (q < 20)
        {
          er(p, q);
        }
        break;
      case 3:
        er(p, q);
        break;
      case 4:
        if (q >= 8)
        {
          er(p, q);
        }
        break;
      case 5:
        if (q)
        {
          er(p, q);
        }
        break;
      case 6:
        if (!q)
        {
          er(p, q);
        }
        break;
      case 7:
      {
        int r = rnd() % 3;
        if (r == 0)
        {
          er(p, q);
        }
        else if (r == 1)
        {
          U.f.st[p][q] = ST_BAD;
        }
      }
      break;
    }
  }
}

static bool fErase(uint32_t a)
{
  int p = pageOf(a);
  tickFault();
  if (armed)
  {
    ops++;
  }
  if (trace > 1 && p >= 3 * NP)
  {
    printf("   op%ld E p%d\n", ops, p - 3 * NP);
  }
  if (armed && !fired && (F.kind == F_CUT || F.kind == F_FAIL) && ops == F.at)
  {
    fired = true;
    if (trace)
    {
      printf("   ** %s erase p%d mode%d\n", F.kind == F_CUT ? "cut" : "fail", p, F.mode);
    }
    if (!U.f.dead[p])
    {
      doErase(p, F.mode);
    }
    if (F.kind == F_CUT)
    {
      longjmp(rst, F.keep ? R_CUT : R_CUTLOST);
    }
    return false;
  }
  if (U.f.dead[p])
  {
    return false;
  }
  doErase(p, 3);
  return true;
}

static const fwu_flash_ops_t fops = { fRead, fWrite, fErase };
/* ---- images ---- */
#define NIMG 12
static uint8_t img[NIMG][NP * 0x2000];
static uint32_t ilen[NIMG], icrc[NIMG];
static bool ibad[NIMG];

static void mkImg(int k, uint32_t len, bool bad)
{
  for (uint32_t i = 0; i < len; i++)
  {
    img[k][i] = (uint8_t) (rnd() | 1u) & 0xFB;
  }
  uint32_t v[2] = { 0x20010000u, FWU_APP_ADDR + 0x201 };
  memcpy(img[k], v, 8);
  fwu_image_header_t h = { FWU_IMAGE_MAGIC, 1, 1, 1, 1, (uint8_t) (40 + k), len,
    0xffffffff, FWU_APP_ADDR, { 0xffffffff, 0xffffffff } };
  memcpy(img[k] + 0x400, &h, sizeof h);
  icrc[k] = ShimFwu_imageCrc(img[k], len);
  memcpy(img[k] + 0x410, &icrc[k], 4);
  ilen[k] = len;
  ibad[k] = bad;
}

static int imgByCrc(uint32_t c)
{
  for (int k = 0; k < NIMG; k++)
  {
    if (ilen[k] && icrc[k] == c)
    {
      return k;
    }
  }
  return -1;
}

/* ---- violations ---- */
#define MAXV 4000

static struct
{
  char s[400];
  long n;
  char ex[200];
} V[MAXV];

static int nV;
static char curV[200];
static char allV[24][120];
static int nA;
static int runViol;
static bool okStrand;

static void viol(const char *s)
{
  if (trace)
  {
    printf("   !! %s\n", s);
  }
  if (!runViol++)
  {
    strncpy(curV, s, 199);
  }
  for (int i = 0; i < nA; i++)
  {
    if (!strcmp(allV[i], s))
    {
      return;
    }
  }
  if (nA < 24)
  {
    strncpy(allV[nA++], s, 119);
  }
}

/* ---- host script ---- */
enum
{
  G_UPD,
  G_ABORT,
  G_RESET,
  G_BKCUT,
  G_OUTSIDE,
  G_IDLE,
  G_END
};

typedef struct
{
  int t, i;
} goal_t;

static goal_t goals[40];
static int ng, gi;
static int tries;
static int tstart;
static int boots;
static int started;
static int healthyRun;
static int expectOut;
static int told;
static int gresult[40];
#ifndef EXTP
#define EXTP true
#endif
static bool extPower = EXTP;
static bool oneMore;

static bool pw(void)
{
  return extPower;
}

/* ---- boot ---- */
static bool appImage(uint32_t *crc, uint32_t *len)
{
  fwu_image_header_t h;
  uint32_t v[2];
  static uint8_t b[NP * 0x2000];
  if (!fRead(FWU_APP_ADDR + 0x400, &h, sizeof h)
      || ShimFwu_checkHeader(&h, NP * 0x2000, FWU_APP_ADDR) != FWU_HDR_OK)
  {
    return false;
  }
  if (!fRead(FWU_APP_ADDR, v, 8) || (v[0] & 0xFF000000UL) != 0x20000000UL
      || v[1] < FWU_APP_ADDR || v[1] >= FWU_APP_ADDR + h.imageLength)
  {
    return false;
  }
  if (!fRead(FWU_APP_ADDR, b, h.imageLength)
      || ShimFwu_imageCrc(b, h.imageLength) != h.imageCrc32)
  {
    return false;
  }
  *crc = h.imageCrc32;
  *len = h.imageLength;
  return true;
}

static bool intact(uint32_t a, uint32_t len, uint32_t crc)
{
  static uint8_t b[NP * 0x2000];
  if (!len || len > NP * 0x2000)
  {
    return false;
  }
  return fRead(a, b, len) && ShimFwu_imageCrc(b, len) == crc;
}

static fwu_copy_result_t copyToApp(uint32_t from, uint32_t len, uint32_t crc)
{
  uint8_t q[16];
  if (len == 0 || len > FWU_IMAGE_MAX_BYTES || len % 16)
  {
    return FWU_COPY_SOURCE_BAD;
  }
  U.wdt = 1;
  if (trace)
  {
    printf("   copy from %x\n", from);
  }
  if (!intact(from, len, crc))
  {
    return FWU_COPY_SOURCE_BAD;
  }
  for (uint32_t o = 0; o < len; o += 0x2000)
  {
    if (!fErase(FWU_APP_ADDR + o))
    {
      return FWU_COPY_FAILED;
    }
  }
  for (uint32_t o = 0; o < len; o += 16)
  {
    if (!fRead(from + o, q, 16) || !fWrite(FWU_APP_ADDR + o, q))
    {
      return FWU_COPY_FAILED;
    }
  }
  return intact(FWU_APP_ADDR, len, crc) ? FWU_COPY_OK : FWU_COPY_FAILED;
}

static void outside(int k)
{
  for (int p = 0; p < NP; p++)
  {
    doErase(p, 3);
  }
  for (uint32_t q = 0; q < ilen[k] / 16; q++)
  {
    memcpy(U.f.d[q / QP][q % QP], img[k] + q * 16, 16);
  }
  expectOut = k;
  stage = 0;
  tstart = 0;
  if (trace)
  {
    printf("   ** outside flash of %d\n", k);
  }
}

static fwu_store_t bst;
static fwu_state_t bstate;

static fwu_handoff_t *H(void)
{
  if (!ShimFwu_handoffValid(&U.h))
  {
    memset(&U.h, 0, sizeof U.h);
  }
  return &U.h;
}

static int boot(void)
{ /* returns image or longjmps */
  fwu_boot_run_t run;
  memset(&run, 0, sizeof run);
  fwu_handoff_t *h = &U.h;
  U.wdt = 0;
  if (!ShimFwu_handoffValid(h))
  {
    h->bootloaderRequest = 0;
    h->failedStarts = 0;
    h->reserved = 0;
    h->compactRequest = 0;
    h->pendingRecord = 0;
  }
  h->resetCause = 1;
  run.stBootloaderRequested = h->bootloaderRequest == FWU_REQUEST_ST_BOOTLOADER;
  run.noCopy = h->bootloaderRequest == FWU_REQUEST_NO_COPY;
  bool count = h->bootloaderRequest != FWU_REQUEST_PLAIN_RESET && !run.noCopy;
  h->bootloaderRequest = 0;
  ShimFwu_handoffSeal(h);
  run.externalPower = pw;
  run.appImage = appImage;
  run.areaIntact = intact;
  run.copyToApp = copyToApp;
  run.failedStarts = h->failedStarts;
  run.compactRequested = h->compactRequest == FWU_REQUEST_COMPACT;
  run.pendingRecord = h->pendingRecord;
  fwu_boot_decision_t d = ShimFwu_bootRun(&fops, &bst, &bstate, &run);
  if (run.compactRequestServed)
  {
    h->compactRequest = 0;
  }
  if (run.pendingRecordServed)
  {
    h->pendingRecord = 0;
  }
  if (trace)
  {
    printf(" boot: action %d loc %d cnt %d copied%d slot%u page%x fs%u\n",
        d.action, d.location, d.count, run.copied, bst.nextSlot, bst.page,
        (unsigned) h->failedStarts);
  }
  if ((d.action == FWU_BOOT_ENTER_ST_BOOTLOADER || d.action == FWU_BOOT_WAIT_FOR_POWER)
      && U.wdt)
  {
    h->bootloaderRequest = FWU_REQUEST_NO_COPY;
    ShimFwu_handoffSeal(h);
    longjmp(rst, R_SOFT);
  }
  /* as enterStBootloader() and the wait do */
  if (d.action == FWU_BOOT_ENTER_ST_BOOTLOADER)
  {
    h->failedStarts = 0;
    ShimFwu_handoffSeal(h);
    return -1;
  }
  if (d.action == FWU_BOOT_WAIT_FOR_POWER)
  {
    ShimFwu_handoffSeal(h);
    return -1;
  }
  if (run.zeroFailedStarts)
  {
    h->failedStarts = 0;
  }
  if (count)
  {
    h->failedStarts++;
  }
  ShimFwu_handoffSeal(h);
  uint32_t c, l;
  if (!appImage(&c, &l))
  {
    longjmp(rst, R_WDG);
  }
  return imgByCrc(c);
}

/* ---- app platform ---- */
static bool cOut;
static bool queued;

static bool pSens(void)
{
  return sensing;
}

static uint16_t pBatt(void)
{
  return 4000;
}

static void pQ(void)
{
  queued = true;
}

static void pReset(void)
{
  H()->bootloaderRequest = FWU_REQUEST_PLAIN_RESET;
  ShimFwu_handoffSeal(&U.h);
  longjmp(rst, R_SOFT);
}

static void pRF(void)
{
  H()->compactRequest = FWU_REQUEST_COMPACT;
  ShimFwu_handoffSeal(&U.h);
}

static void pKeep(uint32_t r)
{
  H()->pendingRecord = r;
  ShimFwu_handoffSeal(&U.h);
}

static bool pCard(void)
{
  return false;
}

static bool pCF(void)
{
  return cOut;
}

static const fwu_session_platform_t plt
    = { &fops, pSens, pw, pBatt, pQ, pReset, pRF, pKeep, pCard, pCF };

static void st(uint8_t *b)
{
  ShimFwu_sessionStatus(FWU_LINK_USB, b);
}

static void drainRun(void)
{
  while (queued)
  {
    queued = false;
    boundary();
    ShimFwu_sessionRun();
  }
}

static void ticks(int n)
{
  for (int i = 0; i < n; i++)
  {
    ShimFwu_sessionTick1s();
  }
}

static fwu_result_code_t hStart(int k)
{
  if (goals[gi].t == G_BKCUT)
  {
    k = 2;
  }
  uint8_t a[13];
  uint32_t l = ilen[k];
  memcpy(a, &l, 4);
  a[4] = 1;
  a[5] = 0;
  a[6] = 1;
  a[7] = (uint8_t) (40 + k);
  memcpy(a + 8, &icrc[k], 4);
  a[12] = 1;
  boundary();
  return ShimFwu_sessionStart(FWU_LINK_USB, a);
}

static bool hData(int k, uint32_t upto)
{
  uint32_t o = 0;
  uint8_t a[4 + 112];
  while (o < upto)
  {
    uint32_t n = upto - o > 112 ? 112 : upto - o;
    memcpy(a, &o, 4);
    memcpy(a + 4, img[k] + o, n);
    if ((o / 112) % 4 == 0)
    {
      boundary();
    }
    fwu_result_code_t r = ShimFwu_sessionData(FWU_LINK_USB, a, (uint16_t) (n + 4));
    if (r != FWU_OK)
    {
      return false;
    }
    uint8_t s[12];
    st(s);
    uint32_t no;
    memcpy(&no, s + 2, 4);
    if (no != o + n)
    {
      viol("next offset wrong");
    }
    o += n;
  }
  return true;
}

static void nextGoal(int res)
{
  gresult[gi] = res;
  gi++;
  stage = 0;
  tries = 0;
  tstart = 0;
  told = 0;
}

static void app(int run)
{
  uint8_t s[12];
  started++;
  bool isT = (goals[gi].t == G_UPD && run == goals[gi].i && stage >= 1);
  if (run < 0)
  {
    viol("unknown image runs");
  }
  else if (run != newest && run != expectOut)
  {
    if (isT)
    {
      tstart++;
    }
    else
    {
      char b[80];
      snprintf(b, 80, "started image other than newest healthy (%s)",
          run >= 0 && ibad[run] ? "BAD" : "older");
      viol(b);
    }
  }
  cOut = ShimFwu_handoffValid(&U.h) && U.h.compactRequest == FWU_REQUEST_COMPACT;
  queued = false;
  ShimFwu_sessionInit(&plt);
  inApp = true;
  if (trace)
  {
    printf(" app: image %d%s, goal %d t%d i%d stage %d newest %d\n", run,
        run >= 0 && ibad[run] ? " BAD" : "", gi, goals[gi].t, goals[gi].i, stage, newest);
  }
  boundary();
  if (run < 0)
  {
    return;
  }
  if (oneMore && isT && tstart == 1)
  {
    longjmp(rst, R_CUT);
  }
  if (ibad[run])
  {
    if (tstart > 4 || run == newest)
    {
      viol("bad image started over and over");
    }
    longjmp(rst, R_WDG);
  }
  /* a Status before healthy */
  st(s);
  int s7 = s[7], s6 = s[6];
  if (isT && run != newest && s7 == 0)
  {
    viol("trial image told confirmed before healthy");
  }
  if (s6 == 1 && s7 == 0 && stage == 1 && goals[gi].t == G_UPD
      && run != goals[gi].i)
  {
    viol("told success while old image runs (pre healthy)");
  }
  {
    fwu_result_code_t r = (isT && run != newest) ? hStart(goals[gi].i) : FWU_OK;
    if (isT && run != newest && r == FWU_OK)
    {
      viol("Start accepted on trial");
    }
    (void) r;
  }
  boundary();
  ticks(9);
  /* healthy point */
  newest = run;
  expectOut = -1;
  healthyRun = run;
  if (ShimFwu_handoffValid(&U.h))
  {
    U.h.failedStarts = 0;
    ShimFwu_handoffSeal(&U.h);
  }
  ShimFwu_sessionHealthy();
  boundary();
  ticks(12);
  for (int guard = 0; guard < 400; guard++)
  {
    goal_t g = goals[gi];
    boundary();
    if (g.t == G_END)
    {
      longjmp(rst, R_DONE);
    }
    if (g.t == G_IDLE)
    {
      ticks(70);
      nextGoal(0);
      continue;
    }
    if (g.t == G_RESET)
    {
      nextGoal(0);
      longjmp(rst, R_CUT);
    }
    if (g.t == G_OUTSIDE)
    {
      nextGoal(0);
      for (int p = 0; p < NP; p++)
      {
        doErase(p, 3);
      }
      for (uint32_t q = 0; q < ilen[g.i] / 16; q++)
      {
        memcpy(U.f.d[q / QP][q % QP], img[g.i] + q * 16, 16);
      }
      expectOut = g.i;
      longjmp(rst, R_CUTLOST);
    }
    if (stage == 1)
    { /* an update was ended (or End's reply never came) */
      st(s);
      if (trace)
      {
        printf("  status st%d code%d b6=%d b7=%d run %d\n", s[0], s[1], s[6], s[7], run);
      }
      if (s[0] != 0)
      {
        viol("session open after restart");
        ticks(200);
        continue;
      }
      if (s[6] == 4)
      {
        if (tries++ > 4)
        {
          viol("install pending for ever");
          nextGoal(-1);
          continue;
        }
        ticks(200); /* waits for restart */
        /* no restart came: host reads it still; power cycle once */ if (tries > 1)
        {
          longjmp(rst, R_CUT);
        }
        continue;
      }
      told = s[6];
      if (s[7] != 0)
      {
        char b[64];
        snprintf(b, 64, "running state told %d after healthy", s[7]);
        viol(b);
      }
      if (told == 1)
      {
        if (run != g.i)
        {
          viol("told success, other image runs");
        }
        nextGoal(1);
        continue;
      }
      if (told == 2)
      {
        if (run == g.i)
        {
          viol("told rolled back, but new image runs");
        }
        if (!tstart)
        {
          viol("told rolled back, never tried");
        }
        if (ibad[g.i])
        {
          nextGoal(2);
          continue;
        }
        viol("good update rolled back");
        stage = 0;
        tstart = 0;
        if (tries++ > 5)
        {
          nextGoal(-1);
        }
        continue;
      }
      if (told == 3)
      {
        if (run == g.i)
        {
          viol("told gave up, but new image runs");
        }
        if (tstart)
        {
          viol("told gave up before a trial, but trial ran");
        }
        stage = 0;
        tstart = 0;
        if (tries++ > 5)
        {
          viol("update never succeeds (3)");
          nextGoal(-1);
        }
        continue;
      }
      if (told == 0)
      {
        if (run == g.i)
        {
          viol("told none after a successful update");
          nextGoal(1);
          continue;
        }
        if (tstart && ibad[g.i])
        {
          viol("told none after a rollback");
          nextGoal(2);
          continue;
        }
        if (tstart)
        {
          viol("told none after a trial");
        }
        stage = 0;
        tstart = 0;
        if (tries++ > 5)
        {
          viol("update never succeeds (0)");
          nextGoal(-1);
        }
        continue;
      }
      viol("result out of range");
      nextGoal(-1);
      continue;
    }
    /* stage 0: start it */
    fwu_result_code_t r = hStart(g.i);
    if (trace)
    {
      printf("  Start(%d) -> %d\n", g.i, r);
    }
    if (r == FWU_BUSY)
    {
      if (g.t == G_BKCUT && g.i == 0)
      {
        queued = false;
        ShimFwu_sessionRun();
      }
      else
      {
        drainRun();
      }
      if (g.t == G_BKCUT)
      {
        nextGoal(0);
        longjmp(rst, R_CUT);
      }
      if (tries++ > 30)
      {
        viol("busy for ever");
        nextGoal(-1);
      }
      continue;
    }
    if (r == FWU_FLASH_ERROR)
    {
      if (tries++ > 30)
      {
        viol("11 for ever");
        nextGoal(-1);
      }
      if (tries % 4 == 3)
      {
        viol("11 until a restart");
        longjmp(rst, R_CUT);
      }
      continue;
    }
    if (r == FWU_REFUSED_ON_TRIAL)
    {
      viol("Start answers 7 until a restart, on a healthy confirmed image");
      if (tries++ > 12)
      {
        viol("7 for ever");
        nextGoal(-1);
      }
      longjmp(rst, R_CUT);
    }
    if (r == FWU_REFUSED_SENSING)
    {
      sensing = false;
      ticks(20);
      continue;
    }
    if (r == FWU_RECORDS_FULL)
    {
      if (tries++ > 12)
      {
        viol("14 for ever");
        nextGoal(-1);
      }
      ticks(300);
      viol("no restart after 14");
      longjmp(rst, R_CUT);
    }
    if (r == FWU_FLASH_FAULT)
    {
      if (tries++ > 12)
      {
        if (F.kind == F_DEAD)
        {
          longjmp(rst, R_DONE);
        }
        viol("18 for ever");
        nextGoal(-1);
      }
      longjmp(rst, R_CUT);
    }
    if (r == FWU_REFUSED_BATTERY)
    {
      ticks(70);
      if (tries++ > 20)
      {
        viol("6 for ever");
        nextGoal(-1);
      }
      continue;
    }
    if (r != FWU_OK)
    {
      char b[64];
      snprintf(b, 64, "Start refused %d", r);
      viol(b);
      nextGoal(-1);
      continue;
    }
    if (g.t == G_BKCUT)
    {
      ShimFwu_sessionAbort(FWU_LINK_USB);
      nextGoal(0);
      continue;
    }
    if (g.t == G_ABORT)
    {
      hData(g.i, ilen[g.i] / 2 / 112 * 112);
      ShimFwu_sessionAbort(FWU_LINK_USB);
      nextGoal(0);
      continue;
    }
    if (!hData(g.i, ilen[g.i]))
    {
      if (tries++ > 12)
      {
        if (F.kind == F_DEAD)
        {
          longjmp(rst, R_DONE);
        }
        viol("data fails for ever");
        nextGoal(-1);
      }
      continue;
    }
    boundary();
    stage = 1;
    tstart = 0; /* End sent: the host does not know until a reply */
    r = ShimFwu_sessionEnd(FWU_LINK_USB);
    if (trace)
    {
      printf("  End -> %d\n", r);
    }
    if (r == FWU_OK)
    {
      st(s);
      if (s[6] != 4)
      {
        viol("End ok but not pending");
      }
      ticks(300);
      viol("no reset after End");
      longjmp(rst, R_CUT);
    }
    stage = 0;
    if (tries++ > 12)
    {
      viol("End fails for ever");
      nextGoal(-1);
    }
    if (r == FWU_REFUSED_SENSING)
    {
      sensing = false;
      ticks(20);
      continue;
    }
    if (r == FWU_REFUSED_BATTERY)
    {
      ticks(50);
      stage = 1;
      r = ShimFwu_sessionEnd(FWU_LINK_USB);
      if (r == FWU_REFUSED_BATTERY)
      {
        ticks(20);
        uint8_t z[12];
        st(z);
        ticks(5);
        r = ShimFwu_sessionEnd(FWU_LINK_USB);
      }
      if (r == FWU_OK)
      {
        ticks(300);
        viol("no reset after End");
        longjmp(rst, R_CUT);
      }
      stage = 0;
      continue;
    }
    /* anything but ok: host told it failed; it must not be installed later */
    if (r == FWU_RECORDS_FULL || r == FWU_FLASH_FAULT)
    {
      ticks(300);
      longjmp(rst, R_CUT);
    }
  }
  viol("host loop did not end");
  longjmp(rst, R_DONE);
}

/* one run from the unit's current state; returns when goals are done */
static void runAll(void)
{
  volatile int strands = 0;
  boots = 0;
  int r = setjmp(rst);
  if (r == R_DONE)
  {
    return;
  }
  if (r == R_CUTLOST)
  {
    memset(&U.h, 0, sizeof U.h);
  }
  if (++boots > 150)
  {
    viol("does not settle (150 boots)");
    return;
  }
  inApp = false;
  sensing = false;
  boundary();
  int im = boot();
  if (im == -1)
  {
    if (!strands++)
    {
      if (!okStrand)
      {
        viol("STRANDED (ST bootloader / wait)");
      }
    }
    if (strands > 3 || !okStrand)
    {
      return;
    }
    if (okStrand)
    {
      return;
    }
    longjmp(rst, R_CUT);
  }
  app(im);
  return;
}

typedef struct
{
  unit_t u;
  int newest;
  char name[40];
  bool hasCopy;
} state_t;

static state_t S[60];
static int nS;

static void setGoals(const goal_t *g)
{
  for (ng = 0;; ng++)
  {
    goals[ng] = g[ng];
    if (g[ng].t == G_END)
    {
      break;
    }
  }
  gi = 0;
  stage = 0;
  tries = 0;
  tstart = 0;
  boots = 0;
  expectOut = -1;
}

static void addState(const char *name, const goal_t *g, int from)
{
  if (from >= 0)
  {
    U = S[from].u;
    newest = S[from].newest;
  }
  setGoals(g);
  armed = false;
  fired = false;
  F.kind = F_NONE;
  runViol = 0;
  runAll();
  if (runViol)
  {
    printf("state %s: setup violation %s\n", name, curV);
  }
  S[nS].u = U;
  S[nS].newest = newest;
  strcpy(S[nS].name, name);
  fwu_store_t a;
  fwu_state_t b;
  ShimFwu_scan(&fops, &a, &b);
  S[nS].hasCopy = ShimFwu_confirmedCopy(&b) != 0;
  if (getenv("SHOW"))
  {
    printf(
        "state %d %s: newest %d slot %u page %x copy %d a1 %d a2 %d res %d\n",
        nS, name, newest, a.nextSlot, a.page, ShimFwu_confirmedCopy(&b),
        b.area[0].status, b.area[1].status, b.lastResult);
  }
  nS++;
}

static void factory(int k)
{
  memset(&U, 0, sizeof U);
  memset(U.f.d, 0xFF, sizeof U.f.d);
  for (uint32_t q = 0; q < ilen[k] / 16; q++)
  {
    memcpy(U.f.d[q / QP][q % QP], img[k] + q * 16, 16);
  }
  newest = k;
}

static void buildStates(void)
{
#define G(...)   \
  (goal_t[])     \
  {              \
    __VA_ARGS__, \
    {            \
      G_END, 0   \
    }            \
  }
  factory(0);
  expectOut = 0;
  addState("fresh", G({ G_IDLE, 0 }), -1);                         /*0*/
  addState("1upd", G({ G_UPD, 1 }), 0);                            /*1*/
  addState("2upd", G({ G_UPD, 2 }), 1);                            /*2*/
  addState("3upd", G({ G_UPD, 3 }), 2);                            /*3*/
  addState("fresh+failed", G({ G_UPD, 4 }), 0);                    /*4*/
  addState("1upd+failed", G({ G_UPD, 4 }), 1);                     /*5*/
  addState("2upd+failed", G({ G_UPD, 4 }), 2);                     /*6*/
  addState("fresh+abandon", G({ G_ABORT, 2 }), 0);                 /*7*/
  addState("1upd+abandon", G({ G_ABORT, 2 }), 1);                  /*8*/
  addState("backup cut", G({ G_BKCUT, 0 }), 0);                    /*9*/
  addState("1upd+outside", G({ G_OUTSIDE, 5 }, { G_IDLE, 0 }), 1); /*10*/
  addState("2upd+outside", G({ G_OUTSIDE, 5 }, { G_IDLE, 0 }), 2); /*11*/
  addState("outside+1upd", G({ G_UPD, 1 }), 11);                   /*12*/
  for (int from = 0; from < 2; from++)
  {
    U = S[from].u;
    newest = S[from].newest;
    setGoals(G({ G_UPD, 1 + from }));
    armed = false;
    /* a reset during the trial's first start, before the healthy point */
    armed = true;
    fired = false;
    ops = bnd = 0;
    runViol = 0;
    oneMore = true;
    runAll();
    oneMore = false;
    armed = false;
    char n[40];
    sprintf(n, "%dupd, trial took 2 starts", from + 1);
    S[nS].u = U;
    S[nS].newest = newest;
    strcpy(S[nS].name, n);
    nS++;
  }
  {
    goal_t g[2] = { { G_ABORT, 2 }, { G_END, 0 } };
    int from = 1; /* nearly full at many fills */
    U = S[from].u;
    newest = S[from].newest;
    fwu_store_t a;
    fwu_state_t b;
    /* each record takes two places: 10 below the tidy-up point (the boot
     * stage compacts above FWU_SLOTS_PER_PAGE - FWU_COMPACT_BELOW_FREE = 448),
     * at it, just past it, and at Start's limit (496) */
    int want[4] = { 438, 448, 450, 496 };
    int w = 0;
    for (int k = 0; k < 400 && w < 4; k++)
    {
      setGoals(g);
      armed = false;
      F.kind = F_NONE;
      runViol = 0;
      /* no reset between: aborts in one run */
      ShimFwu_scan(&fops, &a, &b);
      if ((int) (a.nextSlot + 3U * FWU_SLOTS_PER_RECORD) > want[w])
      {
        /* the last few places one record at a time, so the state lands on
         * the place wanted */
        while (a.nextSlot < want[w])
        {
          ShimFwu_append(&fops, &a, FWU_REC_RESULT, 0, 3, 0, 0);
        }
      }
      if (a.nextSlot >= want[w])
      {
        char n[40];
        sprintf(n, "nearly full %u", a.nextSlot);
        S[nS].u = U;
        S[nS].newest = newest;
        strcpy(S[nS].name, n);
        S[nS].hasCopy = true;
        if (getenv("SHOW"))
        {
          printf("state %d %s\n", nS, n);
        }
        nS++;
        w++;
        continue; /* the next place wanted may be close */
      }
      ShimFwu_append(&fops, &a, FWU_REC_DL_START, FWU_LOC_AREA1 + 0, 0, icrc[2], ilen[2]);
      { /* undo location: use the area that is not the copy */
      }
      ShimFwu_append(&fops, &a, FWU_REC_INVALIDATE, FWU_LOC_AREA1, 0, 0, 0);
      ShimFwu_append(&fops, &a, FWU_REC_RESULT, 0, 3, 0, 0);
    }
  } /* states 15..18 */
  addState("just compacted", G({ G_RESET, 0 }, { G_IDLE, 0 }), nS - 1);
  addState("compacted+1upd", G({ G_UPD, 2 }), nS - 1);
  addState("1upd+outside+backup", G({ G_BKCUT, 1 }), 10);
  addState("same img again", G({ G_UPD, 1 }), 1);
  {
    int k;
    addState("1upd full+failed", G({ G_UPD, 4 }), 1);
    k = nS - 1;
    U = S[k].u;
    fwu_store_t a;
    fwu_state_t b;
    ShimFwu_scan(&fops, &a, &b);
    while (a.nextSlot < 454) /* past the tidy-up point (448) */
    {
      ShimFwu_append(&fops, &a, FWU_REC_RESULT, 0, 2, 0, 0);
    }
    S[k].u = U;
    addState("failed+compacted", G({ G_RESET, 0 }, { G_IDLE, 0 }), k);
  }
  for (int fill = 440; fill <= 448; fill += 2) /* up to the tidy-up point */
  {
    U = S[1].u;
    newest = S[1].newest;
    fwu_store_t a;
    fwu_state_t b;
    ShimFwu_scan(&fops, &a, &b);
    while (a.nextSlot < fill)
    {
      ShimFwu_append(&fops, &a, FWU_REC_RESULT, 0, 1, 0, 0);
    }
    S[nS].u = U;
    S[nS].newest = 1;
    char n[40];
    sprintf(n, "filled %d + 1upd", fill);
    int k2 = nS;
    addState(n, G({ G_UPD, 2 }), k2);
  }
}

static void rec1(const char *fd, const char *ex)
{
  char key[400];
  snprintf(key, sizeof key, "%-50s| %s", curV, fd);
  for (int i = 0; i < nV; i++)
  {
    if (!strcmp(V[i].s, key))
    {
      V[i].n++;
      return;
    }
  }
  if (nV < MAXV)
  {
    strcpy(V[nV].s, key);
    strcpy(V[nV].ex, ex);
    V[nV].n = 1;
    nV++;
  }
}

static long runs;
static int lastWordType;
static int NSC = 7;
static goal_t SC[8][12] = {
  { { G_RESET, 0 }, { G_UPD, 6 }, { G_RESET, 0 }, { G_UPD, 7 }, { G_RESET, 0 },
      { G_UPD, 8 }, { G_RESET, 0 }, { G_UPD, 9 }, { G_RESET, 0 }, { G_IDLE, 0 },
      { G_END, 0 } }, /* good */
  { { G_RESET, 0 }, { G_UPD, 8 }, { G_RESET, 0 }, { G_UPD, 7 }, { G_RESET, 0 },
      { G_UPD, 4 }, { G_RESET, 0 }, { G_UPD, 9 }, { G_RESET, 0 }, { G_IDLE, 0 },
      { G_END, 0 } }, /* bad */
  { { G_RESET, 0 }, { G_ABORT, 6 }, { G_RESET, 0 }, { G_UPD, 7 },
      { G_RESET, 0 }, { G_UPD, 8 }, { G_RESET, 0 }, { G_UPD, 9 },
      { G_RESET, 0 }, { G_IDLE, 0 }, { G_END, 0 } }, /* abort */
  { { G_OUTSIDE, 10 }, { G_IDLE, 0 }, { G_RESET, 0 }, { G_UPD, 7 },
      { G_RESET, 0 }, { G_UPD, 8 }, { G_RESET, 0 }, { G_UPD, 9 },
      { G_RESET, 0 }, { G_IDLE, 0 }, { G_END, 0 } }, /* outside */
  { { G_RESET, 0 }, { G_UPD, -1 }, { G_RESET, 0 }, { G_UPD, 7 }, { G_RESET, 0 }, { G_UPD, 8 },
      { G_RESET, 0 }, { G_UPD, 9 }, { G_RESET, 0 }, { G_IDLE, 0 }, { G_END, 0 } },
  { { G_RESET, 0 }, { G_UPD, 0 }, { G_RESET, 0 }, { G_UPD, 7 }, { G_RESET, 0 }, { G_UPD, 8 },
      { G_RESET, 0 }, { G_UPD, 9 }, { G_RESET, 0 }, { G_IDLE, 0 }, { G_END, 0 } },
  { { G_RESET, 0 }, { G_UPD, 4 }, { G_RESET, 0 }, { G_UPD, 7 }, { G_RESET, 0 }, { G_UPD, 8 },
      { G_RESET, 0 }, { G_UPD, 9 }, { G_RESET, 0 }, { G_IDLE, 0 }, { G_END, 0 } },
};
static const char *SN[]
    = { "good", "bad", "abort", "outside", "same", "older", "retry4good" };
static int winGoal = 4; /* faults inject until this goal is reached */
static int si, sc;

static void one(fault_t f)
{
  U = S[si].u;
  newest = S[si].newest;
  setGoals(SC[sc]);
  F = f;
  fired = false;
  outAtEnd = false;
  armed = true;
  ops = 0;
  bnd = 0;
  extPower = EXTP;
  runViol = 0;
  nA = 0;
  rs = 12345 + (uint32_t) f.at * 7;
  runs++;
  lastWordType = -1;
  runAll();
  if (!runViol)
  {
    if (goals[gi].t != G_END && !okStrand)
    {
      viol("goals not finished");
    }
    else if (goals[gi].t == G_END)
    {
      if (newest != 9)
      {
        viol("final image wrong");
      }
    }
  }
}

static long winOps, winBnd;

/* dry run recording, per boundary, ops at the end of the window, and the record contents */
static void dry(void)
{
  okStrand = false;
  fault_t f = { F_NONE, 0, 0, 0, 0, 0 };
  goal_t save[12];
  memcpy(save, SC[sc], sizeof save);
  int k;
  for (k = 0; k < winGoal; k++)
    ;
  SC[sc][k].t = G_END;
  one(f);
  winOps = ops;
  winBnd = bnd;
  if (runViol)
  {
    if (strcmp(curV, "final image wrong"))
    {
      printf("DRY %s/%s violates: %s\n", S[si].name, SN[sc], curV);
    }
  }
  memcpy(SC[sc], save, sizeof save);
  one(f);
  if (runViol)
  {
    printf("DRYFULL %s/%s violates: %s\n", S[si].name, SN[sc], curV);
  }
}

/* The outcomes that are known and accepted, each as narrow as it can be:
 * anything else is a failure.
 * K1 the only copy going unreadable while a bad image is on trial (a word of
 *    a holding area, the "bad" sequence): there is no third copy;
 * K2 a word of the app slot going unreadable;
 * K3 a permanently dead page;
 * K4 the "last update" byte after the same image is installed again (the
 *    sequence's update is the image the start state already runs);
 * K5 an image flashed from outside while an End waits for its restart: the
 *    waiting update is installed over it.
 * A word of a status page is one copy of a record or of the page header: the
 * other copy stands, so no outcome is known for it. */
static const char *knownClass(fault_t f, const char *v)
{
  bool area = f.pg >= NP && f.pg < 3 * NP;
  if (f.kind == F_WORD && area && sc == 1
      && (!strcmp(v, "STRANDED (ST bootloader / wait)")
          || !strcmp(v, "bad image started over and over")))
  {
    return "K1";
  }
  if (f.kind == F_WORD && f.pg < NP)
  {
    return "K2";
  }
  if (f.kind == F_DEAD)
  {
    return "K3";
  }
  /* the sequence installs the image the state already runs: "same", and
   * "older" from the states still on image 0 */
  bool sameImage = SC[sc][1].t == G_UPD && SC[sc][1].i == S[si].newest;
  if (sameImage
      && (!strcmp(v, "told none after a successful update")
          || !strcmp(v, "told gave up, but new image runs")))
  {
    return "K4";
  }
  if (f.kind == F_OUT && outAtEnd
      && !strncmp(v, "started image other than newest healthy", 39))
  {
    return "K5";
  }
  return NULL;
}

static long nUnknown, nKnown;

static void report(fault_t f, const char *what)
{
  if (!runViol)
  {
    return;
  }
  char ex[200];
  snprintf(ex, 200, "%d %d %d %ld %d %d %d %d", si, sc, f.kind, f.at, f.mode,
      f.keep, f.pg, f.q);
  for (int i = 0; i < nA; i++)
  {
    const char *kc = knownClass(f, allV[i]);
    char k[200];
    snprintf(k, 200, "%s %s [%s]", kc ? kc : "UNKNOWN", what, SN[sc]);
    if (kc)
    {
      nKnown++;
    }
    else
    {
      nUnknown++;
    }
    strcpy(curV, allV[i]);
    rec1(k, ex);
  }
}

/* word faults: snapshot whether the word is written when it goes bad */
static int scMask = 0x7F; /* the sequences swept (bit per entry of SC) */

static int scWanted(int s)
{
  if (getenv("SC"))
  {
    return atoi(getenv("SC")) == s;
  }
  return (scMask >> s) & 1;
}

/* Every single fault at every step of each wanted sequence, from state part */
static void sweepState(int part, uint32_t L)
{
  si = part;
  for (sc = 0; sc < NSC; sc++)
  {
    if (!scWanted(sc))
    {
      continue;
    }
    if (sc == 4)
    {
      SC[4][1].i = S[si].newest;
    }
    ibad[4] = sc != 6;
    dry();
    long wo = winOps, wb = winBnd;
    for (long at = 1; at <= wo; at++)
    {
      for (int m = 0; m < 8; m++)
      {
        fault_t f = { F_CUT, at, m, 1, 0, 0 };
        one(f);
        report(f, "cut at op");
        f.keep = 0;
        one(f);
        report(f, "cut at op, handoff lost");
        f.kind = F_FAIL;
        one(f);
        report(f, "op fails");
      }
    }
    for (long at = 0; at < wb; at++)
    {
      fault_t f = { F_CUTB, at, 0, 1, 0, 0 };
      one(f);
      report(f, "reset at boundary");
      f.keep = 0;
      one(f);
      report(f, "reset at boundary, handoff lost");
      f.kind = F_HANDOFF;
      one(f);
      report(f, "handoff lost");
      f.kind = F_SENSE;
      one(f);
      report(f, "sensing starts");
      f.kind = F_QUIET;
      one(f);
      report(f, "host silent 130 s");
      f.kind = F_POW;
      f.mode = 0;
      one(f);
      report(f, "power toggles");
      f.mode = 5;
      one(f);
      report(f, "power toggles");
      f.kind = F_OUT;
      for (int k = 0; k <= 10; k += (k == 0 ? 10 : 1))
      {
        f.mode = k;
        one(f);
        report(f, k ? "outside flash new img" : "outside flash old img 0");
      }
      f.mode = 0;
      for (int p = NP; p < NPAGES; p++)
      {
        fault_t g = { F_DEAD, at, 0, 0, p, 0 };
        one(g);
        char w[60];
        sprintf(w, "dead page %s", p >= 3 * NP ? "status" : "area");
        report(g, w);
      }
    }
    /* words */
    for (int p = 0; p < NPAGES; p++)
    {
      for (int q = 0; q < QP; q++)
      {
        if (p < 3 * NP)
        {
          int qq = (p % NP) * QP + q;
          if (!(qq == 0 || qq == 1 || qq == 30 || qq == 64 || qq == 65
                  || qq == (int) (L / 16) - 1))
          {
            continue;
          }
        }
        else if (q > 60 && q < 460 && (q % 97))
        {
          continue;
        }
        for (long at = 0; at < wb; at++)
        {
          fault_t f = { F_WORD, at, 0, 0, p, q };
          okStrand = false;
          one(f);
          if (runViol)
          {
            char w[80];
            if (p >= 3 * NP)
            {
              sprintf(w, "word: status %s", q < 2 ? "HEADER" : "record");
            }
            else
            {
              sprintf(w, "word: %s",
                  p / NP == 0     ? "app" :
                      p / NP == 1 ? "area1" :
                                    "area2");
            }
            report(f, w);
          }
        }
      }
    }
  }
}

int main(int argc, char **argv)
{
  uint32_t L = argc > 2 ? strtoul(argv[2], 0, 0) : 0x420;
  for (int k = 0; k < NIMG; k++)
  {
    mkImg(k, L + (k % 3) * 0x20 * (L > 0x420 || 1), k == 4 || k == 8);
  }
  buildStates();
  if (argc > 3)
  { /* replay: si sc kind at mode keep pg q */
    si = atoi(argv[3]);
    sc = atoi(argv[4]);
    if (sc == 4)
    {
      SC[4][1].i = S[si].newest;
    }
    ibad[4] = sc != 6;
    fault_t f = { atoi(argv[5]), atol(argv[6]), atoi(argv[7]), atoi(argv[8]),
      atoi(argv[9]), atoi(argv[10]) };
    trace = 2;
    one(f);
    printf("violations %d %s\n", runViol, runViol ? curV : "");
    return 0;
  }
  if (argc > 1 && argv[1][0] == 'S')
  { /* soak: S<firstseed> n */
    static const int good[10] = { 0, 1, 2, 3, 5, 6, 7, 9, 10, 11 };
    long first = atol(argv[1] + 1), n = getenv("N") ? atol(getenv("N")) : 1000;
    ibad[4] = 1;
    int wordOnly = getenv("WORD") != 0;
    int hf = getenv("HF") ? atoi(getenv("HF")) : 50;
    if (getenv("TR"))
    {
      trace = 2;
    }
    for (long sd = first; sd < first + n; sd++)
    {
      rs = (uint32_t) sd * 2654435761u + 7;
      for (int i = 0; i < 5; i++)
      {
        rnd();
      }
      factory(0);
      expectOut = 0;
      int h = 1 + rnd() % 10;
      int cur = 0;
      goal_t g[12];
      for (int j = 0; j <= h; j++)
      {
        int L2 = 0;
        int t = rnd() % 8;
        int nw = cur;
        while (nw == cur)
        {
          nw = good[rnd() % 10];
        }
        if (rnd() % 2)
        {
          g[L2++] = (goal_t){ G_RESET, 0 };
        }
        if (t < 4)
        {
          g[L2++] = (goal_t){ G_UPD, nw };
          cur = nw;
        }
        else if (t == 4)
        {
          g[L2++] = (goal_t){ G_UPD, (rnd() % 2) ? 4 : 8 };
        }
        else if (t == 5)
        {
          g[L2++] = (goal_t){ G_ABORT, nw };
        }
        else if (t == 6)
        {
          g[L2++] = (goal_t){ G_OUTSIDE, nw };
          g[L2++] = (goal_t){ G_IDLE, 0 };
          cur = nw;
        }
        else
        {
          g[L2++] = (goal_t){ G_BKCUT, rnd() % 2 };
        }
        if (rnd() % 2)
        {
          g[L2++] = (goal_t){ G_RESET, 0 };
        }
        int isT = (j == h);
        if (isT)
        {
          int u = cur;
          for (int k = 0; k < 2; k++)
          {
            int v = u;
            while (v == u)
            {
              v = good[rnd() % 10];
            }
            u = v;
            g[L2++] = (goal_t){ G_UPD, u };
            g[L2++] = (goal_t){ G_RESET, 0 };
          }
          cur = u;
        }
        g[L2++] = (goal_t){ G_IDLE, 0 };
        g[L2] = (goal_t){ G_END, 0 };
        /* one fault in this goal: random */
        fault_t f = { F_NONE, 0, 0, 0, 0, 0 };
        int kind = rnd() % 8;
        if (!isT && (int) (rnd() % 100) >= hf)
        {
          kind = 99;
        }
        if (isT && wordOnly)
        {
          kind = 6 + rnd() % 2;
        }
        if (kind <= 1)
        {
          f.kind = F_CUT;
          f.at = 1 + rnd() % (150 + (rnd() % 2) * 160);
          f.mode = rnd() % 8;
          f.keep = rnd() % 2;
        }
        else if (kind == 2)
        {
          f.kind = F_FAIL;
          f.at = 1 + rnd() % (150 + (rnd() % 2) * 160);
          f.mode = rnd() % 8;
        }
        else if (kind == 3)
        {
          f.kind = F_CUTB;
          f.at = rnd() % 50;
          f.keep = rnd() % 2;
        }
        else if (kind == 4)
        {
          f.kind = (rnd() % 2) ? F_SENSE : F_QUIET;
          f.at = rnd() % 50;
        }
        else if (kind == 5)
        {
          f.kind = F_HANDOFF;
          f.at = rnd() % 50;
        }
        else if (isT && kind <= 7)
        {
          f.kind = F_WORD;
          f.at = rnd() % 45;
          fwu_store_t a;
          fwu_state_t b;
          ShimFwu_scan(&fops, &a, &b);
          f.pg = 3 * NP + (a.page == FWU_STATUS_PAGE2_ADDR);
          f.q = 1 + rnd() % (a.nextSlot + 6);
          if (f.q > 511)
          {
            f.q = 511;
          }
        }
        setGoals(g);
        F = f;
        fired = false;
        armed = true;
        ops = bnd = 0;
        runViol = 0;
        nA = 0;
        uint32_t keep = rs;
        if (trace)
        {
          printf("---- goal set %d fault k%d at%ld m%d\n", j, f.kind, f.at, f.mode);
        }
        runAll();
        rs = keep ^ 0x55;
        armed = false;
        runs++;
        if (!runViol && goals[gi].t != G_END)
        {
          viol("goals not finished");
        }
        if (!runViol && newest != cur)
        {
          viol("final image wrong");
        }
        if (runViol)
        {
          char k[60];
          sprintf(k, "%s fault %d%s", isT ? "TEST" : "hist", f.kind, "");
          char ex[60];
          sprintf(ex, "seed %ld goal %d", sd, j);
          for (int i = 0; i < nA; i++)
          {
            strcpy(curV, allV[i]);
            rec1(k, ex);
          }
          break;
        }
      }
    }
    printf("soak goals %ld\n", runs);
    for (int i = 0; i < nV; i++)
    {
      printf("%6ld %s | %s\n", V[i].n, V[i].s, V[i].ex);
    }
    return 0;
  }
  /* list the states and the length of each sequence */
  if (argc > 1 && !strcmp(argv[1], "list"))
  {
    printf("%d states\n", nS);
    for (si = 0; si < nS; si++)
    {
      for (sc = 0; sc < 4; sc++)
      {
        dry();
        printf("%d %s/%s ops %ld bnd %ld\n", si, S[si].name, SN[sc], winOps, winBnd);
      }
    }
    return 0;
  }
  if (argc > 1 && !strcmp(argv[1], "full"))
  {
    for (int k = 0; k < nS; k++)
    {
      sweepState(k, L);
      printf("== state %d %s done, runs so far %ld\n", k, S[k].name, runs);
      fflush(stdout);
    }
  }
  else if (argc > 1)
  {
    int part = atoi(argv[1]);
    if (part < 0 || part >= nS)
    {
      printf("no state %d (0-%d)\n", part, nS - 1);
      return 2;
    }
    sweepState(part, L);
  }
  else
  { /* CI: the states and sequences the last review's four faults came
     * from, every single fault at every step */
    static const int ciStates[] = { 1, 13, 21, 27 };
    scMask = 0x3; /* good, bad */
    for (unsigned k = 0; k < sizeof ciStates / sizeof ciStates[0]; k++)
    {
      sweepState(ciStates[k], L);
    }
  }
  printf("test_fwu_model: %ld runs, %ld known outcomes, %ld UNKNOWN\n", runs, nKnown, nUnknown);
  for (int i = 0; i < nV; i++)
  {
    printf("%6ld %s | replay: test_fwu_model x 0x%x %s\n", V[i].n, V[i].s,
        (unsigned) L, V[i].ex);
  }
  printf("fwu_model: %s\n", nUnknown ? "FAILED" : "PASSED");
  return nUnknown ? 1 : 0;
}

#endif /* SHIMMER_HOST_TEST */
