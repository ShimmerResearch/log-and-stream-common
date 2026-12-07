/*
 * Host-side test for FwUpdate/: the image header and CRC, the update records,
 * and the boot stage's decision (DEV-699, Shimmer3R firmware update).
 *
 * The records live in two flash pages that a power cut can tear at any write.
 * The boot stage that reads them cannot be updated in the field, so every way
 * a write or an erase can be cut short is walked here against a simulated
 * flash, which also refuses to write a slot twice between erases, as the
 * STM32U5 does.
 *
 * WHY THE GUARD BELOW - do not remove it. Both firmware projects compile every
 * .c file in this repository, and this file defines main(). Only the host-test
 * build passes -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "FwUpdate/option2_copy/shimmer_fwu_boot.h"
#include "FwUpdate/option2_copy/shimmer_fwu_image.h"
#include "FwUpdate/option2_copy/shimmer_fwu_layout.h"
#include "FwUpdate/option2_copy/shimmer_fwu_records.h"
#include "host_test.h"

/* ---- simulated status pages ------------------------------------------- */

#define SIM_BASE  FWU_STATUS_PAGE1_ADDR
#define SIM_SIZE  (2U * FWU_FLASH_PAGE_SIZE)
#define SIM_QUADS (SIM_SIZE / FWU_FLASH_WRITE_SIZE)

typedef enum
{
  TEAR_ECC,     /* the cut write fails the chip's error check on every read */
  TEAR_PARTIAL, /* the cut write left some bytes, which read back */
} tear_mode_t;

static uint8_t simMem[SIM_SIZE];
static bool simWritten[SIM_QUADS]; /* written since the last erase */
static bool simEccBad[SIM_QUADS];
static int simOpsLeft = -1; /* ops before the power cut; -1 = never */
static bool simPowerOff;
static tear_mode_t simTear = TEAR_ECC;
static uint32_t simOps;

static void simReset(void)
{
  memset(simMem, 0xFF, sizeof(simMem));
  memset(simWritten, 0, sizeof(simWritten));
  memset(simEccBad, 0, sizeof(simEccBad));
  simOpsLeft = -1;
  simPowerOff = false;
  simOps = 0U;
}

static void simPowerOn(void)
{
  simOpsLeft = -1;
  simPowerOff = false;
}

/* Returns true when this op is the one the power cut lands on */
static bool simCutNow(void)
{
  simOps++;
  if (simOpsLeft < 0)
  {
    return false;
  }
  if (simOpsLeft == 0)
  {
    simPowerOff = true;
    return true;
  }
  simOpsLeft--;
  return false;
}

static bool simRead(uint32_t addr, void *dst, uint32_t len)
{
  uint32_t off = addr - SIM_BASE;
  bool ok = true;

  for (uint32_t q = off / FWU_FLASH_WRITE_SIZE;
       q <= (off + len - 1U) / FWU_FLASH_WRITE_SIZE; q++)
  {
    if (simEccBad[q])
    {
      ok = false;
    }
  }
  memcpy(dst, &simMem[off], len);
  return ok;
}

static bool simWrite16(uint32_t addr, const void *src)
{
  uint32_t off = addr - SIM_BASE;
  uint32_t q = off / FWU_FLASH_WRITE_SIZE;

  if (simPowerOff || simWritten[q] || (off % FWU_FLASH_WRITE_SIZE) != 0U)
  {
    return false;
  }
  simWritten[q] = true;
  if (simCutNow())
  {
    if (simTear == TEAR_ECC)
    {
      simEccBad[q] = true;
      memcpy(&simMem[off], src, 7U);
    }
    else
    {
      memcpy(&simMem[off], src, 9U); /* the rest stays erased */
    }
    return false;
  }
  memcpy(&simMem[off], src, FWU_FLASH_WRITE_SIZE);
  return true;
}

static bool simErase(uint32_t addr)
{
  uint32_t off = addr - SIM_BASE;

  if (simPowerOff)
  {
    return false;
  }
  if (simCutNow())
  {
    /* half erased: the first half of the page reads erased, the rest fails */
    memset(&simMem[off], 0xFF, FWU_FLASH_PAGE_SIZE / 2U);
    for (uint32_t q = 0U; q < FWU_FLASH_PAGE_SIZE / FWU_FLASH_WRITE_SIZE; q++)
    {
      uint32_t idx = off / FWU_FLASH_WRITE_SIZE + q;
      simWritten[idx] = true;
      simEccBad[idx] = (q >= FWU_FLASH_PAGE_SIZE / FWU_FLASH_WRITE_SIZE / 2U);
    }
    return false;
  }
  memset(&simMem[off], 0xFF, FWU_FLASH_PAGE_SIZE);
  for (uint32_t q = 0U; q < FWU_FLASH_PAGE_SIZE / FWU_FLASH_WRITE_SIZE; q++)
  {
    simWritten[off / FWU_FLASH_WRITE_SIZE + q] = false;
    simEccBad[off / FWU_FLASH_WRITE_SIZE + q] = false;
  }
  return true;
}

static const fwu_flash_ops_t simOpsTable = { simRead, simWrite16, simErase };
static const fwu_flash_ops_t *ops = &simOpsTable;

/* ---- helpers ------------------------------------------------------------ */

static bool statesEqual(const fwu_state_t *a, const fwu_state_t *b)
{
  if (a->confirmedValid != b->confirmedValid || a->trialActive != b->trialActive
      || a->failedTrialValid != b->failedTrialValid
      || a->installPending != b->installPending || a->lastResult != b->lastResult)
  {
    return false;
  }
  if (a->confirmedValid
      && (a->confirmedCrc != b->confirmedCrc || a->confirmedLength != b->confirmedLength))
  {
    return false;
  }
  if (a->trialActive
      && (a->trialCrc != b->trialCrc || a->trialSource != b->trialSource
          || a->attempts != b->attempts || a->trialLength != b->trialLength))
  {
    return false;
  }
  if (a->failedTrialValid && a->failedTrialCrc != b->failedTrialCrc)
  {
    return false;
  }
  if (a->installPending && a->installArea != b->installArea)
  {
    return false;
  }
  for (int i = 0; i < 2; i++)
  {
    if (a->area[i].status != b->area[i].status)
    {
      return false;
    }
    if (a->area[i].status != FWU_AREA_EMPTY && a->area[i].status != FWU_AREA_TRIAL_SOURCE
        && (a->area[i].crc != b->area[i].crc || a->area[i].length != b->area[i].length))
    {
      return false;
    }
  }
  return true;
}

typedef struct
{
  fwu_rec_type_t type;
  fwu_loc_t loc;
  uint8_t count;
  uint32_t crc;
  uint32_t len;
} step_t;

#define CRC_OLD 0x11111111UL
#define CRC_NEW 0x22222222UL
#define LEN_OLD 400000UL
#define LEN_NEW 420000UL

/* One whole update, from a unit whose firmware was programmed from outside */
static const step_t updateSteps[] = {
  { FWU_REC_ADOPT, FWU_LOC_APP, 0U, CRC_OLD, LEN_OLD },
  { FWU_REC_BACKUP_START, FWU_LOC_AREA1, 0U, CRC_OLD, LEN_OLD },
  { FWU_REC_BACKUP_DONE, FWU_LOC_AREA1, 0U, CRC_OLD, LEN_OLD },
  { FWU_REC_DL_START, FWU_LOC_AREA2, 0U, CRC_NEW, LEN_NEW },
  { FWU_REC_INSTALL, FWU_LOC_AREA2, 0U, CRC_NEW, LEN_NEW },
  { FWU_REC_TRIAL, FWU_LOC_AREA2, 0U, CRC_NEW, LEN_NEW },
  { FWU_REC_ATTEMPT, FWU_LOC_APP, 1U, CRC_NEW, 0U },
  { FWU_REC_CONFIRM, FWU_LOC_APP, 0U, CRC_NEW, LEN_NEW },
};
#define UPDATE_STEPS (sizeof(updateSteps) / sizeof(updateSteps[0]))

static bool appendStep(fwu_store_t *store, const step_t *s)
{
  return ShimFwu_append(ops, store, s->type, s->loc, s->count, s->crc, s->len);
}

static void applyStep(fwu_state_t *state, const step_t *s)
{
  fwu_record_t rec;

  memset(&rec, 0, sizeof(rec));
  rec.type = (uint8_t) s->type;
  rec.format = FWU_RECORD_FORMAT;
  rec.location = (uint8_t) s->loc;
  rec.count = s->count;
  rec.imageCrc32 = s->crc;
  rec.imageLength = s->len;
  ShimFwu_apply(state, &rec);
}

/* ---- image header and CRC ----------------------------------------------- */

static void test_crc32_reference(void)
{
  const uint8_t check[] = "123456789";

  testCase("test_crc32_reference");
  /* the CRC-32 check value every zlib-compatible library gives */
  expectX("crc32(\"123456789\")", ShimFwu_crc32(0U, check, 9U), 0xCBF43926UL);
  expectX("crc32 of nothing", ShimFwu_crc32(0U, check, 0U), 0U);
  expectX("chained over two calls",
      ShimFwu_crc32(ShimFwu_crc32(0U, check, 4U), check + 4, 5U), 0xCBF43926UL);
}

static uint8_t image[4096];

static void buildImage(uint32_t len)
{
  fwu_image_header_t hdr;

  for (uint32_t i = 0U; i < sizeof(image); i++)
  {
    image[i] = (uint8_t) (i * 7U + 3U);
  }
  memset(&hdr, 0xFF, sizeof(hdr));
  hdr.magic = FWU_IMAGE_MAGIC;
  hdr.headerVersion = FWU_IMAGE_HEADER_VER;
  hdr.productId = FWU_PRODUCT_SHIMMER3R;
  hdr.verMajor = 1U;
  hdr.verMinor = 2U;
  hdr.verPatch = 3U;
  hdr.imageLength = len;
  hdr.linkAddress = FWU_APP_ADDR;
  memcpy(&image[FWU_IMAGE_HEADER_OFFSET], &hdr, sizeof(hdr));
}

static void test_image_header(void)
{
  fwu_image_header_t hdr;

  testCase("test_image_header");
  expectU("header is 32 bytes", sizeof(fwu_image_header_t), 32U);
  expectX("magic reads S3RF in memory",
      memcmp("S3RF", &(uint32_t){ FWU_IMAGE_MAGIC }, 4) == 0, 1U);

  buildImage(2048U);
  memcpy(&hdr, &image[FWU_IMAGE_HEADER_OFFSET], sizeof(hdr));
  expectU("good header",
      ShimFwu_checkHeader(&hdr, FWU_IMAGE_MAX_BYTES, FWU_APP_ADDR), FWU_HDR_OK);

  fwu_image_header_t bad = hdr;
  bad.magic ^= 1U;
  expectU("bad magic", ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_APP_ADDR),
      FWU_HDR_BAD_MAGIC);
  bad = hdr;
  bad.headerVersion = 2U;
  expectU("later header version",
      ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_APP_ADDR), FWU_HDR_BAD_VERSION);
  bad = hdr;
  bad.productId = 2U;
  expectU("another product", ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_APP_ADDR),
      FWU_HDR_WRONG_PRODUCT);
  bad = hdr;
  bad.imageLength = FWU_IMAGE_MAX_BYTES + 16U;
  expectU("longer than a holding area",
      ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_APP_ADDR), FWU_HDR_BAD_LENGTH);
  bad.imageLength = 2050U;
  expectU("length not a multiple of 16",
      ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_APP_ADDR), FWU_HDR_BAD_LENGTH);
  bad.imageLength = FWU_IMAGE_HEADER_OFFSET;
  expectU("shorter than its own header",
      ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_APP_ADDR), FWU_HDR_BAD_LENGTH);
  bad = hdr;
  bad.linkAddress = 0x08000000UL;
  expectU("linked for the boot stage's address",
      ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_APP_ADDR),
      FWU_HDR_WRONG_LINK_ADDRESS);
}

static void test_image_crc_ignores_its_own_field(void)
{
  uint32_t crcField = FWU_IMAGE_HEADER_OFFSET + 16U; /* offsetof(imageCrc32) */
  uint32_t a;
  uint32_t b;

  testCase("test_image_crc_ignores_its_own_field");
  buildImage(2048U);
  memset(&image[crcField], 0xFF, 4U);
  uint32_t expect = ShimFwu_crc32(0U, image, 2048U);

  a = ShimFwu_imageCrc(image, 2048U);
  memcpy(&image[crcField], &a, 4U); /* stamped, as the post-build script does */
  b = ShimFwu_imageCrc(image, 2048U);
  expectX("CRC = plain CRC with the field as 0xFFFFFFFF", a, expect);
  expectX("stamping the CRC does not change it", b, a);
  image[100] ^= 0x01U;
  expectTrue("one changed bit changes the CRC", ShimFwu_imageCrc(image, 2048U) != a);
}

/* ---- records ------------------------------------------------------------ */

static void test_blank_flash(void)
{
  fwu_store_t store;
  fwu_state_t state;
  fwu_state_t blank;

  testCase("test_blank_flash");
  simReset();
  ShimFwu_scan(ops, &store, &state);
  ShimFwu_stateInit(&blank);
  expectU("no page", store.page, 0U);
  expectTrue("blank flash = no records", statesEqual(&state, &blank));
  expectU("scan wrote nothing", simOps, 0U);
}

static void test_record_layout(void)
{
  testCase("test_record_layout");
  expectU("record is one flash write", sizeof(fwu_record_t), 16U);
  expectU("page header is one flash write", sizeof(fwu_page_header_t), 16U);
  expectU("type values are fixed: DL_START", FWU_REC_DL_START, 0x01U);
  expectU("type values are fixed: RESULT", FWU_REC_RESULT, 0x0BU);
  expectU("two status pages below infomem",
      FWU_STATUS_PAGE2_ADDR + FWU_FLASH_PAGE_SIZE, FWU_INFOMEM_ADDR);
  expectU("holding area 2 ends at the status pages",
      FWU_AREA2_ADDR + FWU_AREA_SIZE, FWU_STATUS_PAGE1_ADDR);
  expectU("holding area 1 starts bank 2", FWU_AREA1_ADDR, 0x08200000UL);
  expectU("app slot ends at bank 1's end", FWU_APP_ADDR + FWU_APP_SLOT_SIZE, 0x08200000UL);
}

static void test_update_replays(void)
{
  fwu_store_t store;
  fwu_state_t state;
  fwu_state_t expect;

  testCase("test_update_replays");
  simReset();
  ShimFwu_scan(ops, &store, &state);
  ShimFwu_stateInit(&expect);
  for (uint32_t i = 0U; i < UPDATE_STEPS; i++)
  {
    expectTrue("append", appendStep(&store, &updateSteps[i]));
    applyStep(&expect, &updateSteps[i]);
    ShimFwu_scan(ops, &store, &state);
    expectTrue("scan after each record = the records applied in order",
        statesEqual(&state, &expect));
  }
  expectTrue("confirmed is the new image",
      state.confirmedValid && state.confirmedCrc == CRC_NEW);
  expectU("area 2 holds its copy", state.area[1].status, FWU_AREA_COPY);
  expectU("area 1 (the old firmware) is free", state.area[0].status, FWU_AREA_EMPTY);
  expectU("result", state.lastResult, FWU_RESULT_SUCCESS);
  expectU("next slot after 8 records", store.nextSlot, 9U);
  expectU("confirmed copy", ShimFwu_confirmedCopy(&state), FWU_LOC_AREA2);
}

/* A power cut on the write of record k, in both ways a write can tear: the
 * record is lost, nothing else is, and the next write goes after it */
static void test_torn_record_write(void)
{
  testCase("test_torn_record_write");
  for (int mode = 0; mode < 2; mode++)
  {
    simTear = (mode == 0) ? TEAR_ECC : TEAR_PARTIAL;
    for (uint32_t k = 1U; k < UPDATE_STEPS; k++)
    {
      fwu_store_t store;
      fwu_state_t state;
      fwu_state_t before;

      simReset();
      ShimFwu_scan(ops, &store, &state);
      ShimFwu_stateInit(&before);
      for (uint32_t i = 0U; i < k; i++)
      {
        appendStep(&store, &updateSteps[i]);
        applyStep(&before, &updateSteps[i]);
      }
      simOpsLeft = 0; /* the next op is cut */
      expectFalse("cut write reports failure", appendStep(&store, &updateSteps[k]));
      simPowerOn();

      ShimFwu_scan(ops, &store, &state);
      expectTrue("torn record ignored, the ones before stand", statesEqual(&state, &before));
      expectU("next write goes after the torn slot", store.nextSlot, k + 2U);

      expectTrue("append after a torn slot", appendStep(&store, &updateSteps[k]));
      applyStep(&before, &updateSteps[k]);
      ShimFwu_scan(ops, &store, &state);
      expectTrue("and it replays", statesEqual(&state, &before));
    }
  }
  simTear = TEAR_ECC;
}

static void test_first_page_creation_cut(void)
{
  testCase("test_first_page_creation_cut");
  for (int cut = 0; cut < 3; cut++) /* erase, header, first record */
  {
    fwu_store_t store;
    fwu_state_t state;
    fwu_state_t blank;

    simReset();
    ShimFwu_scan(ops, &store, &state);
    simOpsLeft = cut;
    expectFalse("cut", appendStep(&store, &updateSteps[0]));
    simPowerOn();
    ShimFwu_scan(ops, &store, &state);
    ShimFwu_stateInit(&blank);
    expectTrue("nothing recorded", statesEqual(&state, &blank));
    expectTrue("next append works", appendStep(&store, &updateSteps[0]));
    ShimFwu_scan(ops, &store, &state);
    expectTrue("adopted", state.confirmedValid && state.confirmedCrc == CRC_OLD);
  }
}

static void test_page_full_refuses(void)
{
  fwu_store_t store;
  fwu_state_t state;

  testCase("test_page_full_refuses");
  simReset();
  ShimFwu_scan(ops, &store, &state);
  for (uint32_t i = 1U; i < FWU_SLOTS_PER_PAGE; i++)
  {
    if (!ShimFwu_append(ops, &store, FWU_REC_RESULT, FWU_LOC_NONE, FWU_RESULT_NONE, 0U, 0U))
    {
      expectU("only the last slot may fail", i, FWU_SLOTS_PER_PAGE);
    }
  }
  expectFalse("a full page refuses",
      ShimFwu_append(ops, &store, FWU_REC_RESULT, FWU_LOC_NONE, 0U, 0U, 0U));
  ShimFwu_scan(ops, &store, &state);
  expectU("a full page scans as full", store.nextSlot, FWU_SLOTS_PER_PAGE);
}

/* Fills a page with the update and padding, so compaction has work */
static void fillForCompaction(fwu_store_t *store, fwu_state_t *expect, uint32_t steps)
{
  simReset();
  ShimFwu_scan(ops, store, expect);
  for (uint32_t i = 0U; i < steps; i++)
  {
    appendStep(store, &updateSteps[i]);
  }
  while (store->nextSlot < FWU_SLOTS_PER_PAGE - 4U)
  {
    /* names no holding area, so changes nothing */
    ShimFwu_append(ops, store, FWU_REC_INVALIDATE, FWU_LOC_NONE, 0U, 0U, 0U);
  }
  ShimFwu_scan(ops, store, expect);
}

static void test_compaction(void)
{
  testCase("test_compaction");
  for (uint32_t steps = 1U; steps <= UPDATE_STEPS; steps++)
  {
    fwu_store_t store;
    fwu_state_t expect;
    fwu_state_t state;

    fillForCompaction(&store, &expect, steps);
    uint32_t oldPage = store.page;
    uint32_t oldSeq = store.sequence;

    expectTrue("compact", ShimFwu_compact(ops, &store, &expect));
    ShimFwu_scan(ops, &store, &state);
    expectTrue("same state after compaction", statesEqual(&state, &expect));
    expectTrue("the other page is current", store.page != oldPage);
    expectU("sequence moves on", store.sequence, oldSeq + 1U);
    expectTrue("plenty of room again", store.nextSlot < 16U);
  }

  /* a trial in progress, with attempts, and a pending install: compaction
   * keeps each of them */
  {
    fwu_store_t store;
    fwu_state_t expect;
    fwu_state_t state;

    fillForCompaction(&store, &expect, 7U); /* trial with one attempt */
    expectTrue("trial on", expect.trialActive && expect.attempts == 1U);
    ShimFwu_compact(ops, &store, &expect);
    ShimFwu_scan(ops, &store, &state);
    expectTrue("trial kept", statesEqual(&state, &expect));

    fillForCompaction(&store, &expect, 5U); /* install pending */
    expectTrue("install pending", expect.installPending);
    ShimFwu_compact(ops, &store, &expect);
    ShimFwu_scan(ops, &store, &state);
    expectTrue("install kept", statesEqual(&state, &expect));
  }

  /* a failed trial keeps its image named, so it is never adopted */
  {
    fwu_store_t store;
    fwu_state_t expect;
    fwu_state_t state;

    fillForCompaction(&store, &expect, 7U);
    ShimFwu_append(ops, &store, FWU_REC_TRIAL_FAILED, FWU_LOC_APP, 0U, CRC_NEW, 0U);
    ShimFwu_scan(ops, &store, &expect);
    expectTrue("failed trial named",
        expect.failedTrialValid && expect.failedTrialCrc == CRC_NEW);
    ShimFwu_compact(ops, &store, &expect);
    ShimFwu_scan(ops, &store, &state);
    expectTrue("failed trial kept", statesEqual(&state, &expect));
  }
}

/* A power cut at every write and erase of a compaction: the state always reads
 * back the same, and the next compaction completes */
static void test_compaction_cut_everywhere(void)
{
  testCase("test_compaction_cut_everywhere");
  for (int mode = 0; mode < 2; mode++)
  {
    simTear = (mode == 0) ? TEAR_ECC : TEAR_PARTIAL;
    for (int cut = 0; cut < 40; cut++)
    {
      fwu_store_t store;
      fwu_state_t expect;
      fwu_state_t state;

      fillForCompaction(&store, &expect, 7U);
      simOps = 0U;
      simOpsLeft = cut;
      bool done = ShimFwu_compact(ops, &store, &expect);
      bool wasCut = simPowerOff;
      simPowerOn();
      if (!wasCut)
      {
        expectTrue("completed without a cut", done);
        break; /* the cut is past the end of compaction */
      }

      ShimFwu_scan(ops, &store, &state);
      expectTrue("state unchanged after a cut compaction", statesEqual(&state, &expect));
      expectTrue("a page is current", store.page != 0U);

      expectTrue("compaction again", ShimFwu_compact(ops, &store, &state));
      fwu_state_t after;
      ShimFwu_scan(ops, &store, &after);
      expectTrue("and the state still reads the same", statesEqual(&after, &expect));
      expectTrue("room again", store.nextSlot < 16U);
    }
  }
  simTear = TEAR_ECC;
}

static void test_unknown_type_skipped(void)
{
  fwu_store_t store;
  fwu_state_t state;
  fwu_state_t expect;

  testCase("test_unknown_type_skipped");
  simReset();
  ShimFwu_scan(ops, &store, &state);
  appendStep(&store, &updateSteps[0]);
  ShimFwu_append(ops, &store, (fwu_rec_type_t) 0x40, FWU_LOC_APP, 9U, 1U, 2U);
  appendStep(&store, &updateSteps[1]);
  ShimFwu_scan(ops, &store, &state);
  ShimFwu_stateInit(&expect);
  applyStep(&expect, &updateSteps[0]);
  applyStep(&expect, &updateSteps[1]);
  expectTrue("a record type from a later format is skipped", statesEqual(&state, &expect));
}

/* ---- boot decision -------------------------------------------------------- */

static fwu_boot_inputs_t inputs(bool appValid, uint32_t appCrc, bool power)
{
  fwu_boot_inputs_t in;

  memset(&in, 0, sizeof(in));
  in.appValid = appValid;
  in.appCrc = appCrc;
  in.appLength = LEN_OLD;
  in.externalPower = power;
  return in;
}

static fwu_state_t stateAfter(uint32_t steps)
{
  fwu_state_t s;

  ShimFwu_stateInit(&s);
  for (uint32_t i = 0U; i < steps; i++)
  {
    applyStep(&s, &updateSteps[i]);
  }
  return s;
}

static void
expectDecision(const char *what, fwu_boot_decision_t d, fwu_boot_action_t action, fwu_loc_t loc)
{
  expectU(what, d.action, action);
  if (action == FWU_BOOT_INSTALL || action == FWU_BOOT_REFUSE_INSTALL || action == FWU_BOOT_RESTORE)
  {
    expectU(what, d.location, loc);
  }
}

static void test_decide(void)
{
  fwu_state_t s;
  fwu_boot_inputs_t in;

  testCase("test_decide");

  ShimFwu_stateInit(&s);
  in = inputs(true, CRC_OLD, false);
  expectDecision("fresh unit, valid firmware: adopt", ShimFwu_decide(&s, &in),
      FWU_BOOT_ADOPT_AND_START, FWU_LOC_NONE);
  in = inputs(false, 0U, true);
  expectDecision("fresh unit, no firmware, on USB: ST bootloader",
      ShimFwu_decide(&s, &in), FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_LOC_NONE);
  in = inputs(false, 0U, false);
  expectDecision("fresh unit, no firmware, on battery: wait",
      ShimFwu_decide(&s, &in), FWU_BOOT_WAIT_FOR_POWER, FWU_LOC_NONE);

  s = stateAfter(1U);
  in = inputs(true, CRC_OLD, false);
  expectDecision("confirmed firmware: start", ShimFwu_decide(&s, &in),
      FWU_BOOT_START, FWU_LOC_NONE);
  in.stBootloaderRequested = true;
  expectDecision("0x09 on battery is ignored", ShimFwu_decide(&s, &in),
      FWU_BOOT_START, FWU_LOC_NONE);
  in.externalPower = true;
  expectDecision("0x09 with power: ST bootloader", ShimFwu_decide(&s, &in),
      FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_LOC_NONE);

  in = inputs(true, CRC_NEW, false);
  expectDecision("a different image flashed from outside: adopt",
      ShimFwu_decide(&s, &in), FWU_BOOT_ADOPT_AND_START, FWU_LOC_NONE);

  /* boot loop of a confirmed image */
  in = inputs(true, CRC_OLD, false);
  in.failedStarts = FWU_BOOT_LOOP_LIMIT;
  expectDecision("boot loop on battery: keep starting", ShimFwu_decide(&s, &in),
      FWU_BOOT_START, FWU_LOC_NONE);
  in.externalPower = true;
  expectDecision("boot loop with power: ST bootloader", ShimFwu_decide(&s, &in),
      FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_LOC_NONE);
  in.failedStarts = FWU_BOOT_LOOP_LIMIT - 1U;
  expectDecision("one start short of the limit: start", ShimFwu_decide(&s, &in),
      FWU_BOOT_START, FWU_LOC_NONE);

  /* install pending, with and without a copy to fall back on */
  s = stateAfter(5U);
  in = inputs(true, CRC_OLD, false);
  expectDecision("install pending, copy in area 1: install area 2",
      ShimFwu_decide(&s, &in), FWU_BOOT_INSTALL, FWU_LOC_AREA2);
  in = inputs(false, 0U, false);
  expectDecision("install cut part way (app invalid): install again",
      ShimFwu_decide(&s, &in), FWU_BOOT_INSTALL, FWU_LOC_AREA2);
  {
    fwu_state_t noCopy;
    ShimFwu_stateInit(&noCopy);
    applyStep(&noCopy, &updateSteps[0]);
    applyStep(&noCopy, &updateSteps[3]);
    applyStep(&noCopy, &updateSteps[4]);
    in = inputs(true, CRC_OLD, false);
    expectDecision("install with no backup copy: refused",
        ShimFwu_decide(&noCopy, &in), FWU_BOOT_REFUSE_INSTALL, FWU_LOC_AREA2);
  }

  /* the trial */
  s = stateAfter(6U);
  in = inputs(true, CRC_NEW, false);
  fwu_boot_decision_t d = ShimFwu_decide(&s, &in);
  expectDecision("trial recorded: first start", d, FWU_BOOT_START_TRIAL, FWU_LOC_NONE);
  expectU("ATTEMPT 1", d.count, 1U);
  s.attempts = 1U;
  d = ShimFwu_decide(&s, &in);
  expectU("second start", d.action, FWU_BOOT_START_TRIAL);
  expectU("ATTEMPT 2", d.count, 2U);
  expectU("two starts, no more", FWU_TRIAL_MAX_STARTS, 2U);
  s.attempts = FWU_TRIAL_MAX_STARTS;
  expectDecision("after two starts: fail the trial", ShimFwu_decide(&s, &in),
      FWU_BOOT_FAIL_TRIAL, FWU_LOC_NONE);
  s.attempts = 0U;
  in = inputs(false, 0U, false);
  expectDecision("trial image damaged: fail the trial", ShimFwu_decide(&s, &in),
      FWU_BOOT_FAIL_TRIAL, FWU_LOC_NONE);
  in = inputs(true, CRC_NEW, true);
  in.stBootloaderRequested = true;
  expectDecision("0x09 during a trial, with power: ST bootloader",
      ShimFwu_decide(&s, &in), FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_LOC_NONE);
  in = inputs(true, CRC_NEW, false);
  in.trialBlocked = true;
  expectDecision(
      "trial start cannot be recorded: restore, never an uncounted start",
      ShimFwu_decide(&s, &in), FWU_BOOT_RESTORE, FWU_LOC_AREA1);

  /* after a failed trial */
  s = stateAfter(7U);
  {
    fwu_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.type = FWU_REC_TRIAL_FAILED;
    rec.imageCrc32 = CRC_NEW;
    ShimFwu_apply(&s, &rec);
  }
  in = inputs(true, CRC_NEW, false);
  expectDecision(
      "failed trial image still in the app slot: restore, never adopt",
      ShimFwu_decide(&s, &in), FWU_BOOT_RESTORE, FWU_LOC_AREA1);
  in = inputs(true, CRC_OLD, false);
  expectDecision("restored: start the previous firmware",
      ShimFwu_decide(&s, &in), FWU_BOOT_START, FWU_LOC_NONE);
  expectU("result says failed", s.lastResult, FWU_RESULT_FAILED);

  /* confirmed firmware damaged later */
  s = stateAfter(UPDATE_STEPS);
  in = inputs(false, 0U, false);
  expectDecision("confirmed image damaged: restore from its copy",
      ShimFwu_decide(&s, &in), FWU_BOOT_RESTORE, FWU_LOC_AREA2);

  /* an image named by a download in progress, in the app slot */
  s = stateAfter(4U);
  in = inputs(true, CRC_NEW, false);
  expectDecision("an image the records name as downloading is not adopted",
      ShimFwu_decide(&s, &in), FWU_BOOT_RESTORE, FWU_LOC_AREA1);
}

/* ---- whole updates, as the boot stage would run them -------------------- */

/* The app slot and both areas as the CRC each currently holds (0 = garbage) */
static uint32_t appImage;
static uint32_t areaImage[2];

static fwu_boot_action_t bootOnce(fwu_store_t *store, bool power, uint32_t failedStarts)
{
  for (int guard = 0; guard < 8; guard++)
  {
    fwu_state_t s;
    fwu_boot_inputs_t in;

    ShimFwu_scan(ops, store, &s);
    if (store->nextSlot > FWU_SLOTS_PER_PAGE - FWU_COMPACT_BELOW_FREE)
    {
      ShimFwu_compact(ops, store, &s);
    }
    in = inputs(appImage != 0U, appImage, power);
    in.failedStarts = failedStarts;
    fwu_boot_decision_t d = ShimFwu_decide(&s, &in);
    uint8_t ai = (d.location == FWU_LOC_AREA2) ? 1U : 0U;

    switch (d.action)
    {
      case FWU_BOOT_INSTALL:
        appImage = areaImage[ai];
        if (appImage == s.area[ai].crc)
        {
          ShimFwu_append(ops, store, FWU_REC_TRIAL, d.location, 0U,
              s.area[ai].crc, s.area[ai].length);
        }
        else
        {
          ShimFwu_append(ops, store, FWU_REC_INVALIDATE, d.location, 0U, 0U, 0U);
          ShimFwu_append(ops, store, FWU_REC_RESULT, FWU_LOC_NONE,
              FWU_RESULT_INCOMPLETE, 0U, 0U);
        }
        continue;
      case FWU_BOOT_REFUSE_INSTALL:
        ShimFwu_append(ops, store, FWU_REC_INVALIDATE, d.location, 0U, 0U, 0U);
        ShimFwu_append(ops, store, FWU_REC_RESULT, FWU_LOC_NONE,
            FWU_RESULT_INCOMPLETE, 0U, 0U);
        continue;
      case FWU_BOOT_FAIL_TRIAL:
        ShimFwu_append(ops, store, FWU_REC_TRIAL_FAILED, FWU_LOC_APP, 0U, s.trialCrc, 0U);
        continue;
      case FWU_BOOT_RESTORE:
        appImage = areaImage[ai];
        if (appImage != s.confirmedCrc)
        {
          ShimFwu_append(ops, store, FWU_REC_INVALIDATE, d.location, 0U, 0U, 0U);
        }
        continue;
      case FWU_BOOT_START_TRIAL:
        ShimFwu_append(ops, store, FWU_REC_ATTEMPT, FWU_LOC_APP, d.count, s.trialCrc, 0U);
        return d.action;
      case FWU_BOOT_ADOPT_AND_START:
        ShimFwu_append(ops, store, FWU_REC_ADOPT, FWU_LOC_APP, 0U, appImage, LEN_OLD);
        return d.action;
      default:
        return d.action;
    }
  }
  return FWU_BOOT_WAIT_FOR_POWER;
}

/* What the firmware does to download crc into the free area */
static void firmwareDownload(fwu_store_t *store, uint32_t crc, bool complete)
{
  fwu_state_t s;

  ShimFwu_scan(ops, store, &s);
  fwu_loc_t copy = ShimFwu_confirmedCopy(&s);
  if (copy == FWU_LOC_NONE)
  {
    ShimFwu_append(ops, store, FWU_REC_BACKUP_START, FWU_LOC_AREA1, 0U,
        s.confirmedCrc, LEN_OLD);
    areaImage[0] = s.confirmedCrc;
    ShimFwu_append(ops, store, FWU_REC_BACKUP_DONE, FWU_LOC_AREA1, 0U, s.confirmedCrc, LEN_OLD);
    copy = FWU_LOC_AREA1;
  }
  fwu_loc_t dest = (copy == FWU_LOC_AREA1) ? FWU_LOC_AREA2 : FWU_LOC_AREA1;
  uint8_t di = (dest == FWU_LOC_AREA2) ? 1U : 0U;
  ShimFwu_append(ops, store, FWU_REC_DL_START, dest, 0U, crc, LEN_NEW);
  areaImage[di] = complete ? crc : 0U;
  if (complete)
  {
    ShimFwu_append(ops, store, FWU_REC_INSTALL, dest, 0U, crc, LEN_NEW);
  }
}

static void test_whole_updates(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_whole_updates");

  /* a field unit: firmware flashed from outside, no records */
  simReset();
  appImage = CRC_OLD;
  areaImage[0] = areaImage[1] = 0U;
  ShimFwu_scan(ops, &store, &s);
  expectU("first boot adopts", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  expectU("next boot starts it", bootOnce(&store, false, 0U), FWU_BOOT_START);

  /* a good update */
  firmwareDownload(&store, CRC_NEW, true);
  expectU("install, then the first trial start", bootOnce(&store, false, 0U),
      FWU_BOOT_START_TRIAL);
  expectX("the new image is running", appImage, CRC_NEW);
  ShimFwu_append(ops, &store, FWU_REC_CONFIRM, FWU_LOC_APP, 0U, CRC_NEW, LEN_NEW);
  expectU("confirmed: plain start", bootOnce(&store, false, 0U), FWU_BOOT_START);
  ShimFwu_scan(ops, &store, &s);
  expectU("result success", s.lastResult, FWU_RESULT_SUCCESS);

  /* a bad update: the image never confirms */
  const uint32_t CRC_BAD = 0x33333333UL;
  firmwareDownload(&store, CRC_BAD, true);
  expectU("trial start 1", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectU("trial start 2", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectU("then back to the previous firmware", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectX("previous firmware restored", appImage, CRC_NEW);
  ShimFwu_scan(ops, &store, &s);
  expectU("result failed", s.lastResult, FWU_RESULT_FAILED);
  expectTrue("still the confirmed firmware", s.confirmedValid && s.confirmedCrc == CRC_NEW);

  /* an abandoned download: nothing happens at boot */
  firmwareDownload(&store, 0x44444444UL, false);
  expectU("abandoned download: start as before", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectX("unchanged", appImage, CRC_NEW);

  /* the update after that works, into the area the abandoned one used */
  firmwareDownload(&store, 0x55555555UL, true);
  expectU("next update installs", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  ShimFwu_append(ops, &store, FWU_REC_CONFIRM, FWU_LOC_APP, 0U, 0x55555555UL, LEN_NEW);
  expectU("and confirms", bootOnce(&store, false, 0U), FWU_BOOT_START);

  /* ST's DFU writes a different image over a unit with records */
  appImage = 0x66666666UL;
  expectU("an outside flash is adopted", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("adopted, old copies dropped",
      s.confirmedCrc == 0x66666666UL && ShimFwu_confirmedCopy(&s) == FWU_LOC_NONE);

  /* many updates: the page fills and compacts, and the history survives */
  for (uint32_t n = 0U; n < 120U; n++)
  {
    uint32_t crc = 0x70000000UL + n;
    firmwareDownload(&store, crc, true);
    bootOnce(&store, false, 0U);
    ShimFwu_append(ops, &store, FWU_REC_CONFIRM, FWU_LOC_APP, 0U, crc, LEN_NEW);
    expectU("after many updates: start", bootOnce(&store, false, 0U), FWU_BOOT_START);
  }
  ShimFwu_scan(ops, &store, &s);
  expectX("the last update is the confirmed firmware", s.confirmedCrc, 0x70000000UL + 119U);
  expectTrue("its copy is kept", ShimFwu_confirmedCopy(&s) != FWU_LOC_NONE);
  expectTrue("compaction happened", store.sequence > 1U);
}

/* A power cut at every flash operation of an update, from the download to
 * the confirm: after the cut, booting always ends in the old firmware or the
 * new one, never in nothing */
static void test_update_cut_everywhere(void)
{
  testCase("test_update_cut_everywhere");
  for (int cut = 0; cut < 30; cut++)
  {
    fwu_store_t store;
    fwu_state_t s;

    simReset();
    appImage = CRC_OLD;
    areaImage[0] = areaImage[1] = 0U;
    ShimFwu_scan(ops, &store, &s);
    bootOnce(&store, false, 0U); /* adopt */

    simOps = 0U;
    simOpsLeft = cut;
    firmwareDownload(&store, CRC_NEW, true);
    if (!simPowerOff)
    {
      bootOnce(&store, false, 0U);
    }
    bool cutHappened = simPowerOff;
    simPowerOn();

    fwu_boot_action_t a = bootOnce(&store, false, 0U);
    expectTrue("after the cut, something starts",
        a == FWU_BOOT_START || a == FWU_BOOT_START_TRIAL || a == FWU_BOOT_ADOPT_AND_START);
    expectTrue("and it is the old firmware or the new one",
        appImage == CRC_OLD || appImage == CRC_NEW);
    if (!cutHappened)
    {
      break;
    }
  }
}

int main(void)
{
  hostTestSilenceUnused();
  test_crc32_reference();
  test_image_header();
  test_image_crc_ignores_its_own_field();
  test_record_layout();
  test_blank_flash();
  test_update_replays();
  test_torn_record_write();
  test_first_page_creation_cut();
  test_page_full_refuses();
  test_compaction();
  test_compaction_cut_everywhere();
  test_unknown_type_skipped();
  test_decide();
  test_whole_updates();
  test_update_cut_everywhere();
  return hostTestReport("fwu");
}

#endif /* SHIMMER_HOST_TEST */
