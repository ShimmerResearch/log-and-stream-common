/*
 * test_fwu_model.c
 *
 * DEV-699: a fault simulator for the Shimmer3R firmware update (A/B slots).
 * It runs the real FwUpdate code (records, boot loop, image checks, update
 * session) on a simulated flash and hand-off block, with a copy of the boot
 * stage's start-up sequence (BootStage/boot_main.c in shimmer3r-firmware) and
 * of the firmware's platform hooks (Shimmer_Driver/hal_FwUpdate.c), and a host
 * that updates the unit as SHIMMER3R_FIRMWARE_UPDATE.md section 7.4 says.
 *
 * Each case builds a start state from a sequence of operations (a base:
 * updates, a failed update, an update confirmed after a two-start trial,
 * abandoned downloads, ST's bootloader with and without a flash, restarts),
 * takes one more operation (the act), and repeats it once for every single
 * fault at every step: a power cut (in either copy of a record, or between
 * them) or a failed write or erase of each kind, a reset, or one copy of a
 * record, or one image word, becoming unreadable. After each it checks the
 * unit ends on the newest good firmware, never starts a failed image again or
 * an old one, and still takes the next update.
 *
 * KEEP IN STEP: boot() and the FWU_BOOT_ENTER_ST_BOOTLOADER case below copy
 * boot_main.c's hand-off reads and writes, step for step, so a reset can be
 * put between any two. Change them together.
 *
 * In CI (no arguments) it runs every base up to length 1 from an empty page,
 * and every act from a page filled to about the tidy-up point (place 448, the
 * "N" operation): about 352,000 runs, about 2 minutes. Longer bases (more
 * history before the fault) take much longer: "test_fwu_model 2" runs one
 * step more of each, and "test_fwu_model <len> <part> <parts>" splits a run
 * across processes. Environment: ACTS and ALPHA pick the acts and base
 * operations, PREFIX a fixed start in place of the two, FILL how full "N"
 * fills the page, PERM adds permanent write
 * failures, NOLOSE leaves out unreadable words, EARLY faults the settling
 * start too, STATUS also checks the status reply. One case in detail:
 * "test_fwu_model -v <base> <act> <kind> <step> <word> <keep>", as printed.
 * It exits 1 if any case fails.
 *
 * WHY THE GUARD BELOW - do not remove it. Both firmware projects compile every
 * .c file in this repository, and this file defines main(). Only the host-test
 * build passes -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include "FwUpdate/option1_ab/shimmer_fwu_boot.h"
#include "FwUpdate/option1_ab/shimmer_fwu_handoff.h"
#include "FwUpdate/option1_ab/shimmer_fwu_image.h"
#include "FwUpdate/option1_ab/shimmer_fwu_layout.h"
#include "FwUpdate/option1_ab/shimmer_fwu_session.h"
#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef IMG
#define IMG 1120u
#endif
#define SLOTB ((IMG + 8191u) & ~8191u)
#define TOT   (2u * SLOTB + 16384u)
#define NQ    (TOT / 16u)
#define SQ0   (2u * SLOTB / 16u)

typedef struct
{
  uint8_t mem[TOT];
  uint8_t wr[NQ];
  uint8_t ecc[NQ];
  fwu_handoff_t h;
  /* oracle */
  int newestHealthy, host;
  int outcome;
  int route;     /* true last result / route */
  int badFailed; /* a bad version rolled back already */
  uint32_t version;
} world_t;

static world_t W;

/* ---- faults ---- */
enum
{
  F_NONE,
  F_CUT_NONE,
  F_CUT_BLANKBLOCK,
  F_CUT_ECC,
  F_CUT_PART,
  F_CUT_FULL,
  F_FAIL_NONE,
  F_FAIL_BLOCK,
  F_FAIL_ECC,
  F_FAIL_PART,
  F_FAIL_FULL,
  F_FAIL_PERM,
  F_LOSE,
  F_RESET,
  F_KINDS
};

static const char *fn[] = { "none", "cut-none", "cut-blankblock", "cut-ecc",
  "cut-part", "cut-full", "fail-none", "fail-block", "fail-ecc", "fail-part",
  "fail-full", "fail-perm", "lose", "reset" };

static struct
{
  int kind;
  long step;
  int quad;
  int keep;
  bool done;
  uint32_t permPage;
} F;

static long stepNo;
static bool armed;

enum
{
  S_WRITE = 'w',
  S_DATA = 'd',
  S_ERASE = 'e',
  S_HAND = 'h',
  S_TIME = 't',
  S_ERASED = 'E'
};

static char trace[20000];
static bool tracing;
static jmp_buf *rst;
static bool verbose;
#define V(...)             \
  do                       \
  {                        \
    if (verbose)           \
      printf(__VA_ARGS__); \
  } while (0)

static void powerLoss(int keep)
{
  if (!keep)
  {
    memset(&W.h, 0, sizeof W.h);
  }
  V("   ** reset (handoff %s)\n", keep ? "kept" : "lost");
  longjmp(*rst, 1);
}

/* returns fault kind to apply to this step */
static int step(char kind)
{
  if (!armed)
  {
    return F_NONE;
  }
  long n = stepNo++;
  if (tracing && n < (long) sizeof trace)
  {
    trace[n] = kind;
  }
  if (F.kind != F_NONE && !F.done && n == F.step)
  {
    F.done = true;
    return F.kind;
  }
  return F_NONE;
}

static void lose(void)
{
  W.ecc[F.quad] = 1;
  V("   ** quad %d unreadable (type %02x)\n", F.quad, W.mem[F.quad * 16]);
}

static void softStep(char k)
{
  int f = step(k);
  if (f == F_LOSE)
  {
    lose();
  }
  else if (f == F_RESET || (f >= F_CUT_NONE && f <= F_CUT_FULL))
  {
    powerLoss(F.keep);
  }
}

static uint32_t off(uint32_t a)
{
  if (a >= FWU_STATUS_PAGE1_ADDR && a < FWU_STATUS_PAGE2_ADDR + 8192u)
  {
    return 2u * SLOTB + (a - FWU_STATUS_PAGE1_ADDR);
  }
  if (a >= FWU_SLOT_B_ADDR && a < FWU_SLOT_B_ADDR + SLOTB)
  {
    return SLOTB + (a - FWU_SLOT_B_ADDR);
  }
  if (a >= FWU_SLOT_A_ADDR && a < FWU_SLOT_A_ADDR + SLOTB)
  {
    return a - FWU_SLOT_A_ADDR;
  }
  return 0xFFFFFFFFu;
}

static bool rd(uint32_t a, void *d, uint32_t n)
{
  uint32_t o = off(a);
  bool ok = true;
  if (o == 0xFFFFFFFFu)
  {
    memset(d, 0, n);
    if (a == FWU_BOOT_VERSION_ADDR)
    {
      uint32_t w[2] = { FWU_BOOT_VERSION_MAGIC, 1 };
      memcpy(d, w, 8);
    }
    return true;
  }
  memcpy(d, &W.mem[o], n);
  for (uint32_t q = o / 16; q <= (o + n - 1) / 16; q++)
  {
    if (W.ecc[q])
    {
      ok = false;
      memset(d, 0xA5, n);
    }
  }
  return ok;
}

static const char *rn(int t)
{
  static const char *n[] = { "?", "DL_START", "INSTALL", "TRIAL", "ATTEMPT", "CONFIRM",
    "TRIAL_FAILED", "ADOPT", "REJECT", "?", "?", "RESULT", "KNOWN", "ROUTE" };
  return t < 14 ? n[t] : (t == 0x46 ? "HEADER" : "?");
}

static bool wr(uint32_t a, const void *s)
{
  uint32_t o = off(a), q = o / 16;
  bool data = o < 2u * SLOTB;
  const uint8_t *r = s;
  if (o == 0xFFFFFFFFu)
  {
    printf("bad write %x\n", a);
    exit(1);
  }
  int f = step(data ? S_DATA : S_WRITE);
  if (!data)
  {
    V("   write %s slot %d cnt %d entry %d%s%s\n", rn(r[0]), r[2], r[3],
        (int) ((o - 2 * SLOTB) / 16), W.wr[q] ? " (BLOCKED)" : "", f ? "  <- FAULT " : "");
  }
  if (f)
  {
    V("   ** %s at write\n", fn[f]);
  }
  if (F.permPage && (a & ~8191u) == F.permPage)
  {
    return false;
  }
  if (f == F_FAIL_PERM)
  {
    F.permPage = a & ~8191u;
    return false;
  }
  if (f == F_CUT_NONE)
  {
    powerLoss(F.keep);
  }
  if (f == F_FAIL_NONE)
  {
    return false;
  }
  if (W.wr[q])
  {
    if (f >= F_CUT_NONE && f <= F_CUT_FULL)
    {
      powerLoss(F.keep);
    }
    if (f == F_LOSE)
    {
      lose();
    }
    return false;
  }
  if (f == F_CUT_BLANKBLOCK || f == F_FAIL_BLOCK)
  {
    W.wr[q] = 1;
    if (f == F_CUT_BLANKBLOCK)
    {
      powerLoss(F.keep);
    }
    return false;
  }
  if (f == F_CUT_ECC || f == F_FAIL_ECC)
  {
    W.wr[q] = 1;
    W.ecc[q] = 1;
    memcpy(&W.mem[o], s, 7);
    if (f == F_CUT_ECC)
    {
      powerLoss(F.keep);
    }
    return false;
  }
  if (f == F_CUT_PART || f == F_FAIL_PART)
  {
    W.wr[q] = 1;
    memcpy(&W.mem[o], s, 9);
    if (f == F_CUT_PART)
    {
      powerLoss(F.keep);
    }
    return false;
  }
  W.wr[q] = 1;
  memcpy(&W.mem[o], s, 16);
  if (f == F_CUT_FULL || f == F_RESET)
  {
    powerLoss(F.keep);
  }
  if (f == F_LOSE)
  {
    lose();
  }
  if (f == F_FAIL_FULL)
  {
    return false;
  }
  return true;
}

static bool er(uint32_t a)
{
  uint32_t o = off(a);
  int f = step(S_ERASE);
  if (o == 0xFFFFFFFFu)
  {
    printf("bad erase %x\n", a);
    exit(1);
  }
  V("   erase %08x%s\n", a, f ? " <- FAULT" : "");
  if (f)
  {
    V("   ** %s at erase\n", fn[f]);
  }
  if (F.permPage && a == F.permPage)
  {
    return false;
  }
  if (f == F_FAIL_PERM)
  {
    F.permPage = a;
    return false;
  }
  if (f == F_CUT_NONE)
  {
    powerLoss(F.keep);
  }
  if (f == F_FAIL_NONE)
  {
    return false;
  }
  if (f == F_CUT_ECC || f == F_FAIL_ECC || f == F_CUT_PART || f == F_FAIL_PART
      || f == F_CUT_BLANKBLOCK || f == F_FAIL_BLOCK)
  {
    bool cut = f <= F_CUT_FULL;
    /* ECC: second half unreadable; PART: first quad gone, rest intact; BLANKBLOCK: all reads blank but will not program; */
    for (int q = 0; q < 512; q++)
    {
      uint32_t i = o / 16 + q;
      if (f == F_CUT_ECC || f == F_FAIL_ECC)
      {
        W.wr[i] = 1;
        if (q < 256)
        {
          memset(&W.mem[i * 16], 0xFF, 16), W.ecc[i] = 0;
        }
        else
        {
          W.ecc[i] = 1;
        }
      }
      else if (f == F_CUT_PART || f == F_FAIL_PART)
      {
        if (q == 0)
        {
          memset(&W.mem[i * 16], 0xFF, 16);
          W.wr[i] = 1;
          W.ecc[i] = 0;
        }
      }
      else
      {
        memset(&W.mem[i * 16], 0xFF, 16);
        W.wr[i] = 1;
        W.ecc[i] = 0;
      }
    }
    if (cut)
    {
      powerLoss(F.keep);
    }
    return false;
  }
  memset(&W.mem[o], 0xFF, 8192);
  memset(&W.wr[o / 16], 0, 512);
  memset(&W.ecc[o / 16], 0, 512);
  if (f == F_CUT_FULL || f == F_RESET)
  {
    powerLoss(F.keep);
  }
  if (f == F_LOSE)
  {
    lose();
  }
  if (f == F_FAIL_FULL)
  {
    return false;
  }
  return true;
}

static const fwu_flash_ops_t flash = { rd, wr, er };

/* ---- images: version in verPatch, bad flag at 0x420 ---- */
static uint8_t imgBuf[IMG];

static uint32_t mkImage(int v, bool bad, fwu_slot_t slot)
{
  uint32_t base = ShimFwu_slotAddr(slot);
  for (uint32_t i = 0; i < IMG; i++)
  {
    imgBuf[i] = (uint8_t) (i * 7 + v);
  }
  uint32_t vec[2] = { 0x20010000u, base + 0x421u };
  memcpy(imgBuf, vec, 8);
  fwu_image_header_t h;
  memset(&h, 0xFF, sizeof h);
  h.magic = FWU_IMAGE_MAGIC;
  h.headerVersion = 1;
  h.productId = 1;
  h.verMajor = 1;
  h.verMinor = 2;
  h.verPatch = (uint8_t) v;
  h.imageLength = IMG;
  h.linkAddress = base;
  h.imageCrc32 = 0xFFFFFFFFu;
  memcpy(imgBuf + 0x400, &h, sizeof h);
  imgBuf[0x420] = bad;
  h.imageCrc32 = ShimFwu_imageCrc(imgBuf, IMG);
  memcpy(imgBuf + 0x400, &h, sizeof h);
  return h.imageCrc32;
}

static void putImage(int v, bool bad, fwu_slot_t slot)
{ /* from outside */
  uint32_t o = off(ShimFwu_slotAddr(slot));
  mkImage(v, bad, slot);
  memset(&W.mem[o], 0xFF, SLOTB);
  memset(&W.wr[o / 16], 0, SLOTB / 16);
  memset(&W.ecc[o / 16], 0, SLOTB / 16);
  memcpy(&W.mem[o], imgBuf, IMG);
  memset(&W.wr[o / 16], 1, IMG / 16);
}

/* ---- the device ---- */
enum
{
  D_RESET,
  D_RUN,
  D_ST,
  D_WAIT
};

static int dev;
static fwu_slot_t runSlot;
static int runVer;
static bool runBad;
static bool extPower = true, sensing;
static uint32_t upS;
static bool healthy;
static bool compactionOutstanding;
static int boots, badStarts, badStartsAfterFail;
static fwu_boot_decision_t lastD;
static bool button;

static bool bext(void)
{
  return extPower;
}

#define H    (&W.h)
#define HS() softStep(S_HAND)

static void slotImage(fwu_slot_t slot, fwu_slot_image_t *img)
{
  uint32_t base = ShimFwu_slotAddr(slot);
  fwu_image_header_t hdr;
  memset(img, 0, sizeof *img);
  if (!rd(base + 0x400, &hdr, sizeof hdr)
      || ShimFwu_checkHeader(&hdr, FWU_IMAGE_MAX_BYTES, base) != FWU_HDR_OK)
  {
    return;
  }
  uint32_t vec[2];
  if (!rd(base, vec, 8) || (vec[0] & 0xFF000000u) != 0x20000000u
      || vec[1] < base || vec[1] >= base + hdr.imageLength)
  {
    return;
  }
  for (uint32_t q = off(base) / 16; q < (off(base) + hdr.imageLength) / 16; q++)
  {
    if (W.ecc[q])
    {
      return;
    }
  }
  if (ShimFwu_imageCrc(&W.mem[off(base)], hdr.imageLength) != hdr.imageCrc32)
  {
    return;
  }
  img->valid = true;
  img->crc = hdr.imageCrc32;
  img->length = hdr.imageLength;
}

static bool session_isSensing(void)
{
  return sensing;
}

static uint16_t batt(void)
{
  return 4000;
}

static void resetChip(void)
{
  powerLoss(1);
}

static fwu_slot_t rslot(void)
{
  return runSlot;
}

static void fixH(void)
{
  if (!ShimFwu_handoffValid(H))
  {
    H->resetCause = 0;
    H->bootloaderRequest = 0;
    H->failedStarts = 0;
  }
}

static void keepRecord(uint32_t p)
{
  fixH();
  H->pendingRecord = p;
  HS();
  ShimFwu_handoffSeal(H);
  HS();
  V("   pending %08x\n", p);
}

static void requestCompaction(void)
{
  fixH();
  H->compactRequest = FWU_REQUEST_COMPACT;
  HS();
  ShimFwu_handoffSeal(H);
  HS();
  V("   compact requested\n");
}

static void restartForRecords(void)
{
  if (!compactionOutstanding)
  {
    powerLoss(1);
  }
}

static bool yes(void)
{
  return true;
}

static bool no(void)
{
  return false;
}

static const fwu_session_platform_t plat = { &flash, session_isSensing, bext, batt,
  resetChip, rslot, requestCompaction, keepRecord, restartForRecords, yes, no };

static void startSlot(fwu_slot_t slot, uint32_t ls)
{
  H->failedStarts++;
  HS();
  H->stBootloaderEntered = ls;
  HS();
  ShimFwu_handoffSeal(H);
  HS();
  uint32_t o = off(ShimFwu_slotAddr(slot));
  runSlot = slot;
  runVer = W.mem[o + 0x400 + 11];
  runBad = W.mem[o + 0x420];
  upS = 0;
  healthy = false;
  dev = D_RUN;
  if (runBad)
  {
    badStarts++;
    if (W.badFailed == runVer)
    {
      badStartsAfterFail++;
    }
  }
  V("   start slot %c v%d%s%s\n", slot == 1 ? 'A' : 'B', runVer,
      runBad ? " BAD" : "", ls ? " (trial)" : "");
  compactionOutstanding = ShimFwu_handoffValid(H) && H->compactRequest == FWU_REQUEST_COMPACT;
  ShimFwu_sessionInit(&plat);
}

static void boot(void)
{
  static fwu_store_t store;
  static fwu_state_t state;
  fwu_boot_run_t run;
  memset(&run, 0, sizeof run);
  boots++;
  /* KEEP IN STEP with boot_main.c (the hand-off reads at its start) */
  if (!ShimFwu_handoffValid(H))
  {
    H->bootloaderRequest = 0;
    H->failedStarts = 0;
    H->stBootloaderEntered = 0;
    H->compactRequest = 0;
    H->pendingRecord = 0;
  }
  else if (H->failedStarts == 0 && (H->stBootloaderEntered & FWU_PENDING_TAG_MASK) == FWU_STARTED_TRIAL)
  {
    run.healthyTrialSlot = (fwu_slot_t) (H->stBootloaderEntered & 0xFF);
  }
  run.outsideRoute = (H->stBootloaderEntered == FWU_ENTERED_ST_BOOTLOADER) ?
      FWU_ROUTE_ST_BOOTLOADER :
      FWU_ROUTE_DOCK;
  HS();
  H->stBootloaderEntered = 0;
  HS();
  H->resetCause = 1;
  HS();
  run.stBootloaderRequested = H->bootloaderRequest == FWU_REQUEST_ST_BOOTLOADER;
  H->bootloaderRequest = 0;
  HS();
  ShimFwu_handoffSeal(H);
  HS();
  if (button)
  {
    button = false;
    run.stBootloaderRequested = true;
  }
  slotImage(FWU_SLOT_A, &run.image[0]);
  slotImage(FWU_SLOT_B, &run.image[1]);
  run.externalPower = bext;
  run.failedStarts = H->failedStarts;
  run.compactRequested = H->compactRequest == FWU_REQUEST_COMPACT;
  run.pendingRecord = H->pendingRecord;
  V("  boot: failed %u route %d healthyTrial %d compact %d pending %08x A %d B "
    "%d\n",
      (unsigned) H->failedStarts, run.outsideRoute, run.healthyTrialSlot, run.compactRequested,
      (unsigned) run.pendingRecord, run.image[0].valid, run.image[1].valid);
  fwu_boot_decision_t d = ShimFwu_bootRun(&flash, &store, &state, &run);
  lastD = d;
  HS();
  if (run.compactRequestServed)
  {
    H->compactRequest = 0;
    HS();
  }
  if (run.pendingRecordServed)
  {
    H->pendingRecord = 0;
    HS();
  }
  switch (d.action)
  {
    case FWU_BOOT_ENTER_ST_BOOTLOADER: /* KEEP IN STEP with boot_main.c enterStBootloader() */
      H->failedStarts = 0;
      HS();
      H->stBootloaderEntered = FWU_ENTERED_ST_BOOTLOADER;
      HS();
      ShimFwu_handoffSeal(H);
      dev = D_ST;
      V("   ST bootloader\n");
      HS();
      return;
    case FWU_BOOT_WAIT_FOR_POWER:
      dev = D_WAIT;
      V("   wait for power\n");
      return;
    default:
      if (run.zeroFailedStarts)
      {
        H->failedStarts = 0;
        HS();
      }
      startSlot(d.slot,
          d.action == FWU_BOOT_START_TRIAL ? (FWU_STARTED_TRIAL | d.slot) : 0);
  }
}

/* one pass a second of a healthy firmware */
static void fwSecond(void)
{
  upS++;
  ShimFwu_sessionTick1s();
  if (!healthy && upS > 10)
  {
    healthy = true;
    if (runVer > W.newestHealthy)
    {
      W.newestHealthy = runVer;
    }
    HS();
    if (ShimFwu_handoffValid(H))
    {
      H->failedStarts = 0;
      HS();
      ShimFwu_handoffSeal(H);
      HS();
    }
    ShimFwu_sessionHealthy();
  }
}

/* let secs pass; survives resets */
static int bootBudget;

static bool runFor(int secs)
{
  jmp_buf j;
  jmp_buf *old = rst;
  static int left;
  left = secs;
  rst = &j;
  bool wasReset = false;
  if (setjmp(j))
  {
    dev = D_RESET;
    wasReset = true;
  }
  (void) wasReset;
  while (left > 0)
  {
    if (dev == D_RESET)
    {
      if (--bootBudget < 0)
      {
        V("BOOT LOOP\n");
        break;
      }
      boot();
      left -= 1;
      continue;
    }
    if (dev == D_ST || dev == D_WAIT)
    {
      softStep(S_TIME);
      break;
    }
    if (runBad)
    {
      left -= 65;
      softStep(S_TIME);
      powerLoss(1);
    }
    if (upS == 0 || upS == 5 || upS == 12)
    {
      softStep(S_TIME);
    }
    left--;
    fwSecond();
  }
  rst = old;
  return dev == D_RUN && !runBad;
}

static void reset(int keep)
{
  if (!keep)
  {
    memset(&W.h, 0, sizeof W.h);
  }
  dev = D_RESET;
  V(" -- %s\n", keep ? "soft reset" : "power cycle");
}

/* host command; -1 = device reset under it / no answer */
enum
{
  C_START,
  C_DATA,
  C_END,
  C_ABORT,
  C_STATUS,
  C_CAP
};

static uint8_t st[16], cap[16];

static int cmd(int c, const uint8_t *a, int n)
{
  jmp_buf j;
  jmp_buf *old = rst;
  if (dev != D_RUN)
  {
    runFor(30);
  }
  if (dev != D_RUN || runBad)
  {
    return -1;
  }
  rst = &j;
  if (setjmp(j))
  {
    dev = D_RESET;
    rst = old;
    return -1;
  }
  switch (c)
  {
    case C_START:
      ShimFwu_sessionStart(FWU_LINK_USB, a);
      break;
    case C_DATA:
      ShimFwu_sessionData(FWU_LINK_USB, a, (uint16_t) n);
      break;
    case C_END:
      ShimFwu_sessionEnd(FWU_LINK_USB);
      break;
    case C_ABORT:
      ShimFwu_sessionAbort(FWU_LINK_USB);
      break;
    case C_CAP:
      ShimFwu_sessionCapability(cap, 112);
      break;
    default:
      break;
  }
  if (c != C_CAP)
  {
    ShimFwu_sessionStatus(st);
  }
  if (c != C_DATA)
  {
    V("   cmd %d -> result %d state %d\n", c, st[1], st[0]);
  }
  if (c == C_START || c == C_END)
  {
    softStep(S_TIME);
  }
  rst = old;
  return c == C_CAP ? 0 : st[1];
}

static uint32_t nextOff(void)
{
  return st[2] | st[3] << 8 | st[4] << 16 | (uint32_t) st[5] << 24;
}

/* one attempt: 0 ended OK, 1 refused/lost. stopAt: 1 = leave part way, 2 = leave complete without End */
static int lastErr;

static int attempt(int v, bool bad, int stopAt)
{
  uint8_t a[13 + 0], b[116];
  if (cmd(C_CAP, 0, 0) < 0)
  {
    return 1;
  }
  fwu_slot_t dst = cap[10] == 1 ? FWU_SLOT_B : FWU_SLOT_A;
  uint32_t crc = mkImage(v, bad, dst);
  uint8_t img[IMG];
  memcpy(img, imgBuf, IMG);
  uint32_t L = IMG;
  memcpy(a, &L, 4);
  a[4] = 1;
  a[5] = 0;
  a[6] = 2;
  a[7] = (uint8_t) v;
  memcpy(a + 8, &crc, 4);
  a[12] = 0;
  int r = cmd(C_START, a, 13);
  lastErr = r;
  if (r != 0)
  {
    return 1;
  }
  uint32_t lim = stopAt == 1 ? 336 : IMG;
  int guard = 0;
  while (nextOff() < lim && guard++ < 500 + (int) (IMG / 50))
  {
    uint32_t o = nextOff(), n = IMG - o;
    if (n > 112)
    {
      n = 112;
    }
    memcpy(b, &o, 4);
    memcpy(b + 4, img + o, n);
    r = cmd(C_DATA, b, (int) n + 4);
    lastErr = r;
    if (r == 11)
    {
      cmd(C_ABORT, 0, 0);
      return 1;
    }
    if (r != 0)
    {
      return 1;
    }
  }
  if (stopAt)
  {
    return 1;
  }
  r = cmd(C_END, 0, 0);
  lastErr = r;
  return r == 0 ? 0 : 1;
}

/* the host's procedure of section 7.4: true if v ends up running and confirmed */
static int hostUpdate(int v, int tries)
{
  for (int i = 0; i < tries; i++)
  {
    int r = attempt(v, false, 0);
    runFor(r == 0 ? 200 : 60);
    if (dev == D_RUN && runVer == v && cmd(C_STATUS, 0, 0) >= 0 && st[7] == 0)
    {
      return i + 1;
    }
    if (r != 0 && lastErr == 14)
    {
      reset(0);
      runFor(30);
    }
  }
  return 0;
}

static int nextV = 2;

static void enterSt(void)
{ /* 0x09 */
  if (dev != D_RUN)
  {
    return;
  }
  jmp_buf j, *old = rst;
  rst = &j;
  if (!setjmp(j))
  {
    fixH();
    H->bootloaderRequest = FWU_REQUEST_ST_BOOTLOADER;
    HS();
    ShimFwu_handoffSeal(H);
    HS();
    powerLoss(1);
  }
  rst = old;
  dev = D_RESET;
  runFor(1);
}

/* ---- operations ---- */
static int fillTo;

static void op(char c)
{
  int v;
  V("== op %c\n", c);
  switch (c)
  {
    case 'U':
      v = nextV++;
      attempt(v, false, 0);
      runFor(200);
      break;
    case 'X':
      v = nextV++;
      attempt(v, true, 0);
      runFor(400);
      W.badFailed = v;
      break;
    case 'A':
      v = nextV++;
      attempt(v, false, 1);
      runFor(70);
      break;
    case 'C':
      v = nextV++;
      attempt(v, false, 2);
      runFor(70);
      break;
    case 'S':
      reset(1);
      runFor(30);
      break;
    case 'P':
      reset(0);
      runFor(30);
      break;
    case 'I':
      runFor(30);
      break;
    case 'E':
      enterSt();
      if (dev == D_ST)
      {
        runFor(1);
        reset(1);
      }
      runFor(30);
      break;
    case 'Q':
      enterSt();
      if (dev == D_ST)
      {
        runFor(1);
        reset(0);
      }
      runFor(30);
      break;
    case 'D':
      enterSt();
      if (dev == D_ST)
      {
        v = nextV++;
        putImage(v, false, FWU_SLOT_A);
        putImage(v, false, FWU_SLOT_B);
        if (v > W.newestHealthy)
        {
          W.newestHealthy = v;
        }
        runFor(1);
        reset(1);
      }
      runFor(30);
      break;
    case 'J':
      v = nextV++;
      attempt(v, false, 0);
      enterSt();
      if (dev == D_ST)
      {
        reset(1);
      }
      runFor(200);
      break;
    case 'R': /* an update whose first trial start is cut before the healthy
               * point: confirmed by the second start */
      v = nextV++;
      attempt(v, false, 0);
      runFor(8);
      reset(1);
      runFor(200);
      break;
    case 'K':
      v = nextV++;
      attempt(v, false, 0);
      runFor(8);
      enterSt();
      if (dev == D_ST)
      {
        reset(1);
      }
      runFor(200);
      break;
    case 'G':
      v = nextV++;
      attempt(v, true, 0);
      button = true;
      runFor(1);
      if (dev == D_ST)
      {
        reset(1);
      }
      runFor(400);
      W.badFailed = v;
      break;
    case 'L':
      v = nextV++;
      attempt(v, false, 0);
      goto flash;
    case 'M':
      v = nextV++;
      attempt(v, false, 0);
      runFor(8);
      goto flash;
    case 'O':
      v = nextV++;
      attempt(v, true, 0);
      button = true;
      runFor(67);
    flash:
      enterSt();
      if (dev == D_ST)
      {
        v = nextV++;
        putImage(v, false, FWU_SLOT_A);
        putImage(v, false, FWU_SLOT_B);
        if (v > W.newestHealthy)
        {
          W.newestHealthy = v;
        }
        runFor(1);
        reset(1);
      }
      runFor(200);
      break;
    case 'T':
      enterSt();
      if (dev == D_ST)
      {
        v = nextV++;
        putImage(v, false, FWU_SLOT_A);
        putImage(v, false, FWU_SLOT_B);
        if (v > W.newestHealthy)
        {
          W.newestHealthy = v;
        }
        runFor(1);
        reset(0);
      }
      runFor(30);
      break; /* flashed, then power off */
    case 'Z':
      memset(&W.mem[2 * SLOTB], 0xFF, 16384);
      memset(&W.wr[SQ0], 0, 1024);
      memset(&W.ecc[SQ0], 0, 1024);
      v = nextV++;
      putImage(v, false, FWU_SLOT_A);
      putImage(v, false, FWU_SLOT_B);
      if (v > W.newestHealthy)
      {
        W.newestHealthy = v;
      }
      reset(1);
      runFor(30);
      break;  /* dock */
    case 'Y': /* no good image left: the boot stage enters ST's bootloader,
               * which gets a new image in slot A only */
    {
      uint32_t oa = off(FWU_SLOT_A_ADDR), ob = off(FWU_SLOT_B_ADDR);
      memset(&W.mem[oa], 0xFF, 16);
      memset(&W.mem[ob], 0xFF, 16);
      reset(1);
      runFor(2);
      if (dev == D_ST)
      {
        v = nextV++;
        putImage(v, false, FWU_SLOT_A);
        if (v > W.newestHealthy)
        {
          W.newestHealthy = v;
        }
        runFor(1);
        reset(1);
      }
      runFor(30);
      break;
    }
    case 'W': /* a crashing image from outside reaches the start limit; ST's
               * bootloader then gets a good image in slot B only */
      memset(&W.mem[2 * SLOTB], 0xFF, 16384);
      memset(&W.wr[SQ0], 0, 1024);
      memset(&W.ecc[SQ0], 0, 1024);
      v = nextV++;
      putImage(v, true, FWU_SLOT_A);
      putImage(v, true, FWU_SLOT_B);
      reset(1);
      /* long enough for the limit even if a fault restarts the count */
      runFor(3000);
      if (dev == D_ST)
      {
        v = nextV++;
        putImage(v, false, FWU_SLOT_B);
        if (v > W.newestHealthy)
        {
          W.newestHealthy = v;
        }
        runFor(1);
        reset(1);
      }
      runFor(30);
      break;
    case 'H': /* a new image flashed through ST's bootloader into the slot
               * not running (the good firmware stays in the other), then
               * the same image flashed again the same way: it must start
               * whatever fault hit the first (no allowance) */
    {
      fwu_slot_t to = (runSlot == FWU_SLOT_A) ? FWU_SLOT_B : FWU_SLOT_A;
      enterSt();
      if (dev == D_ST)
      {
        v = nextV++;
        putImage(v, false, to);
        if (v > W.newestHealthy)
        {
          W.newestHealthy = v;
        }
        runFor(1);
        reset(1);
      }
      runFor(30);
      if (dev == D_RUN)
      {
        enterSt();
      }
      else
      {
        button = true;
        reset(1);
        runFor(1);
      }
      if (dev == D_ST)
      {
        putImage(nextV - 1, false, to); /* the same image */
        runFor(1);
        reset(1);
      }
      runFor(30);
      break;
    }
    case 'N': /* abandoned downloads until the page is nearly full */
      for (int g = 0; g < 400; g++)
      {
        fwu_store_t s;
        fwu_state_t q;
        ShimFwu_scan(&flash, &s, &q);
        if (s.nextEntry >= fillTo)
        {
          break;
        }
        uint8_t a[13];
        cmd(C_CAP, 0, 0);
        fwu_slot_t dst = cap[10] == 1 ? FWU_SLOT_B : FWU_SLOT_A;
        uint32_t crc = mkImage(nextV, false, dst), L = IMG;
        memcpy(a, &L, 4);
        a[4] = 1;
        a[5] = 0;
        a[6] = 2;
        a[7] = (uint8_t) nextV;
        memcpy(a + 8, &crc, 4);
        a[12] = 0;
        cmd(C_START, a, 13);
        cmd(C_ABORT, 0, 0);
      }
      nextV++;
      break;
  }
}

static void fresh(void)
{
  memset(&W, 0, sizeof W);
  memset(W.mem, 0xFF, sizeof W.mem);
  putImage(1, false, FWU_SLOT_A);
  putImage(1, false, FWU_SLOT_B);
  nextV = 2;
  dev = D_RESET;
  W.newestHealthy = 1;
}

/* ---- the check ---- */
static long nRun, nFail;
static bool imgFault;
#define CLS 400

static struct
{
  char key[200];
  long n;
  char ex[260];
} cls[CLS];

static int nCls;

static void report(const char *base, char act, const char *what, int lostType)
{
  char k[200];
  snprintf(k, sizeof k, "act %c | %-14s | word %-12s | %s", act, fn[F.kind],
      F.kind == F_LOSE ? (F.quad < (int) SQ0 ? "IMAGE" : rn(lostType)) : "-", what);
  nFail++;
  for (int i = 0; i < nCls; i++)
  {
    if (!strcmp(cls[i].key, k))
    {
      cls[i].n++;
      return;
    }
  }
  if (nCls == CLS)
  {
    return;
  }
  strcpy(cls[nCls].key, k);
  cls[nCls].n = 1;
  snprintf(cls[nCls].ex, sizeof cls[nCls].ex, "%s %c %d %ld %d %d", base, act,
      F.kind, F.step, F.quad, F.keep);
  nCls++;
}

static world_t snap;
static int snapV;
static bool statusChk;

static void runCase(const char *base, char act)
{
  W = snap;
  nextV = snapV;
  F.done = false;
  F.permPage = 0;
  stepNo = 0;
  bootBudget = 60;
  boots = 0;
  badStarts = badStartsAfterFail = 0;
  extPower = true;
  sensing = false;
  button = false;
  static int early = -1;
  if (early < 0)
  {
    early = getenv("EARLY") != 0;
  }
  armed = early;
  dev = D_RESET;
  bool dummy = runFor(30);
  (void) dummy; /* settled, running */
  int before = runVer;
  armed = true;
  nRun++;
  int lostType = 0;
  op(act);
  {
    static jmp_buf j;
    rst = &j;
    if (!setjmp(j))
    {
      softStep(S_TIME);
    }
    else
    {
      dev = D_RESET;
    }
    rst = 0;
  }
  if (F.kind == F_LOSE && F.quad >= 0)
  {
    lostType = snap.mem[F.quad * 16] != 0xFF ? snap.mem[F.quad * 16] : W.mem[F.quad * 16];
  }
  armed = false;
  imgFault = F.kind == F_LOSE && F.quad < (int) SQ0;
  V("== settle\n");
  runFor(200);
  bool ok = true;
  char msg[120];
  for (int i = 0; i < 3 && ok; i++)
  {
    if (dev == D_ST || dev == D_WAIT)
    {
      reset(0);
      runFor(200);
    }
    if (bootBudget < 0)
    {
      report(base, act, "reset loop", lostType);
      return;
    }
    fwu_slot_image_t ia, ib;
    slotImage(FWU_SLOT_A, &ia);
    slotImage(FWU_SLOT_B, &ib);
    if (dev != D_RUN)
    {
      if (!ia.valid && !ib.valid)
      {
        if (!imgFault)
        {
          report(base, act, "nothing left to run", lostType);
        }
        return;
      }
      bool ga = ia.valid && !W.mem[0x420] && W.mem[0x400 + 11] <= W.newestHealthy,
           gb = ib.valid && !W.mem[SLOTB + 0x420]
          && W.mem[SLOTB + 0x400 + 11] <= W.newestHealthy;
      if (ga || gb)
      {
        report(base, act, "does not start with a good image there", lostType);
      }
      else if (!imgFault)
      {
        report(base, act, "does not start, only a bad or unchecked image left", lostType);
      }
      return;
    }
    if (runBad)
    {
      report(base, act, "bad firmware running", lostType);
      return;
    }
    if (runVer < W.newestHealthy)
    {
      /* fine if the newest healthy image itself was hit */
      bool still = (ia.valid && W.mem[0x400 + 11] == W.newestHealthy)
          || (ib.valid && W.mem[SLOTB + 0x400 + 11] == W.newestHealthy);
      if (!(imgFault && !still))
      {
        snprintf(msg, sizeof msg, "older firmware runs (%s)%s",
            i == 0 ? "at once" : "after a restart", W.badFailed ? "" : "");
        report(base, act, msg, lostType);
        return;
      }
    }
    if (i == 0 && act != 'X' && badStartsAfterFail)
    {
      report(base, act, "failed image started again", lostType);
    }
    if (i == 0 && act == 'X' && badStarts > 2)
    {
      snprintf(msg, sizeof msg, "bad image started more than 2 times");
      report(base, act, msg, lostType);
    }
    if (i == 0 && act == 'U')
    {
      fwu_store_t s;
      fwu_state_t q;
      ShimFwu_scan(&flash, &s, &q);
      int dsti = runSlot == 1;
      int att = snapV;
      uint32_t cr = mkImage(att, false, dsti ? FWU_SLOT_B : FWU_SLOT_A);
      if (runVer == before && q.slot[dsti].status == FWU_SLOT_REJECTED
          && q.slot[dsti].crc == cr && q.lastResult == FWU_RESULT_FAILED && !imgFault)
      {
        report(base, act, "good update rolled back", lostType);
      }
    }
    if (cmd(C_STATUS, 0, 0) >= 0 && i > 0 && st[7] != 0)
    {
      report(base, act, "running image not confirmed", lostType);
      return;
    }
    if (statusChk && i == 0 && cmd(C_STATUS, 0, 0) >= 0)
    {
      static int r0, r1, rv;
      if (F.kind == F_NONE)
      {
        r0 = st[6];
        r1 = st[12];
        rv = runVer;
      }
      else if (rv == runVer && (st[6] != r0 || st[12] != r1))
      {
        snprintf(msg, sizeof msg, "status: result %d route %d, true %d %d",
            st[6], st[12], r0, r1);
        report(base, act, msg, lostType);
      }
    }
    reset(i == 0 ? 0 : 1);
    runFor(200);
  }
  badStartsAfterFail = 0;
  V("== next update\n");
  int cur = nextV++;
  int n = hostUpdate(cur, 4);
  if (!n)
  {
    report(base, act, "next update refused", lostType);
    return;
  }
  if (n > 2)
  {
    report(base, act, "next update needs >2 tries", lostType);
  }
  reset(0);
  runFor(200);
  if (dev != D_RUN || runVer != cur)
  {
    report(base, act, "next update lost after restart", lostType);
    return;
  }
}

int main(int argc, char **argv)
{
  /* model <maxBaseLen> <fillTo> | model -v base act kind step quad keep */
  statusChk = getenv("STATUS") != 0;
  setvbuf(stdout, 0, _IOLBF, 1 << 16);
  const char *acts = getenv("ACTS") ? getenv("ACTS") : "UXACSPIEQDYWH";
  const char *alpha = getenv("ALPHA") ? getenv("ALPHA") : "UXACDR";
  /* without PREFIX: every base from an empty page, and again from a page
   * filled to about the tidy-up point (the "N" operation) */
  const char *prefixes[2] = { "", "N" };
  int nPrefixes = 2;
  if (getenv("PREFIX"))
  {
    prefixes[0] = getenv("PREFIX");
    nPrefixes = 1;
  }
  fillTo = getenv("FILL") ? atoi(getenv("FILL")) : 448;
  if (argc > 2 && !strcmp(argv[1], "-v"))
  {
    fresh();
    bootBudget = 100000;
    runFor(30);
    for (const char *p = argv[2]; *p; p++)
    {
      if (*p != '-')
      {
        verbose = *p != 'N';
        op(*p);
      }
    }
    snap = W;
    snapV = nextV;
    verbose = true;
    F.kind = atoi(argv[4]);
    F.step = atol(argv[5]);
    F.quad = atoi(argv[6]);
    F.keep = atoi(argv[7]);
    printf("######## fault run\n");
    runCase(argv[2], argv[3][0]);
    for (int i = 0; i < nCls; i++)
    {
      printf("RESULT %s\n", cls[i].key);
    }
    if (!nCls)
    {
      printf("RESULT ok (running v%d)\n", runVer);
    }
    return 0;
  }
  int maxLen = argc > 1 ? atoi(argv[1]) : 1;
  int k = (int) strlen(alpha);
  int part = argc > 2 ? atoi(argv[2]) : 0, parts = argc > 3 ? atoi(argv[3]) : 1;
  long idx = 0;
  for (int pf = 0; pf < nPrefixes; pf++)
  {
    const char *prefix = prefixes[pf];
    /* the near-full page one base step shorter: its runs are long */
    int lenLimit = (prefix[0] == 'N' && maxLen > 0) ? maxLen - 1 : maxLen;
    for (int len = 0; len <= lenLimit; len++)
    {
      long total = 1;
      for (int i = 0; i < len; i++)
      {
        total *= k;
      }
      for (long c = 0; c < total; c++)
      {
        if (idx++ % parts != part)
        {
          continue;
        }
        char base[40];
        strcpy(base, prefix);
        long x = c;
        size_t pl = strlen(base);
        for (int i = 0; i < len; i++)
        {
          base[pl + i] = alpha[x % k];
          x /= k;
        }
        base[pl + len] = 0;
        if (!base[0])
        {
          strcpy(base, "-");
        }
        F.kind = F_NONE;
        armed = false;
        fresh();
        bootBudget = 100000;
        runFor(30);
        for (char *p = base; *p; p++)
        {
          if (*p != '-')
          {
            op(*p);
          }
        }
        snap = W;
        snapV = nextV;
        for (const char *a = acts; *a; a++)
        {
          F.kind = F_NONE;
          tracing = true;
          runCase(base, *a);
          tracing = false;
          long steps = stepNo;
          static char tr[20000];
          memcpy(tr, trace, sizeof tr);
          for (long s = 0; s < steps; s++)
          {
            for (F.keep = 0; F.keep < 2; F.keep++)
            {
              F.step = s;
              F.quad = -1;
              if (tr[s] == S_WRITE || tr[s] == S_ERASE || tr[s] == S_DATA)
              {
                for (int f = F_CUT_NONE; f <= F_CUT_FULL; f++)
                {
                  F.kind = f;
                  runCase(base, *a);
                }
                if (!F.keep)
                {
                  for (int f = F_FAIL_NONE; f <= F_FAIL_PERM; f++)
                  {
                    if (f == F_FAIL_PERM && !getenv("PERM"))
                    {
                      continue;
                    }
                    F.kind = f;
                    runCase(base, *a);
                  }
                }
              }
              else
              {
                F.kind = F_RESET;
                runCase(base, *a);
              }
              if (!F.keep && tr[s] != S_DATA && !getenv("NOLOSE"))
              {
                F.kind = F_LOSE;
                /* the words written by then: rerun fault-free to that step is costly, so try each word written in the snapshot or by the end */
                static uint8_t cand[NQ];
                if (s == 0)
                {
                  memset(cand, 0, sizeof cand);
                  int sk = F.kind;
                  F.kind = F_NONE;
                  W = snap;
                  for (uint32_t q = SQ0; q < NQ; q++)
                  {
                    cand[q] = W.wr[q];
                  }
                  runCase(base, *a);
                  for (uint32_t q = SQ0; q < NQ; q++)
                  {
                    cand[q] |= W.wr[q];
                  }
                  F.kind = sk;
                  for (int i = 0; i < 2; i++)
                  {
                    cand[i * SLOTB / 16] = cand[i * SLOTB / 16 + 64]
                        = cand[i * SLOTB / 16 + 65] = cand[i * SLOTB / 16 + 10] = 1;
                  }
                }
                for (uint32_t q = 0; q < NQ; q++)
                {
                  if (cand[q])
                  {
                    F.quad = (int) q;
                    F.step = s;
                    runCase(base, *a);
                  }
                }
              }
            }
          }
        }
      }
    }
  }
  printf("fwu_model: bases up to length %d (prefixes \"\" and \"N\"), %ld "
         "runs, %ld failed\n",
      maxLen, nRun, nFail);
  for (int i = 0; i < nCls; i++)
  {
    printf("%7ld  %s   e.g. [%s]\n", cls[i].n, cls[i].key, cls[i].ex);
  }
  printf("fwu_model: %s\n", nFail ? "FAILED" : "PASSED");
  return nFail ? 1 : 0;
}

#endif /* SHIMMER_HOST_TEST */
