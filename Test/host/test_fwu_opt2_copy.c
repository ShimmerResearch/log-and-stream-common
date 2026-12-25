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
#include "FwUpdate/option2_copy/shimmer_fwu_flashread.h"
#include "FwUpdate/option2_copy/shimmer_fwu_handoff.h"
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
static uint32_t simDeadPage; /* pages whose erase always fails (0 = none) */
static uint32_t simDeadPage2;
static bool simHeaderLies; /* the next page header written lands, but reports failure */
static int simFailSlot = -1; /* this record of either page (both its places)
                              * never programs; -1 = none */
static int simGarble[2] = { -1, -1 }; /* these places of either page store a wrong
                                       * byte, yet the write reports success */

static void simReset(void)
{
  memset(simMem, 0xFF, sizeof(simMem));
  memset(simWritten, 0, sizeof(simWritten));
  memset(simEccBad, 0, sizeof(simEccBad));
  simOpsLeft = -1;
  simPowerOff = false;
  simOps = 0U;
  simDeadPage = 0U;
  simDeadPage2 = 0U;
  simHeaderLies = false;
  simFailSlot = -1;
  simGarble[0] = simGarble[1] = -1;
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
  if (simFailSlot >= 0
      && (int) ((off % FWU_FLASH_PAGE_SIZE) / FWU_FLASH_WRITE_SIZE / FWU_SLOTS_PER_RECORD) == simFailSlot)
  {
    simWritten[q] = true;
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
  int place = (int) ((off % FWU_FLASH_PAGE_SIZE) / FWU_FLASH_WRITE_SIZE);
  if (place == simGarble[0] || place == simGarble[1])
  {
    simMem[off + 5U] ^= 0x10U;
  }
  if (simHeaderLies && (off % FWU_FLASH_PAGE_SIZE) == 0U)
  {
    simHeaderLies = false;
    return false; /* written, but the flash reported an error */
  }
  return true;
}

static bool simErase(uint32_t addr)
{
  uint32_t off = addr - SIM_BASE;

  if (simPowerOff || addr == simDeadPage || addr == simDeadPage2)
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
  expectU("next place after 8 records, two places each", store.nextSlot,
      FWU_FIRST_RECORD_SLOT + 8U * FWU_SLOTS_PER_RECORD);
  expectU("confirmed copy", ShimFwu_confirmedCopy(&state), FWU_LOC_AREA2);
}

/* A power cut on the write of record k, in both ways a write can tear. Cut in
 * its first copy (so neither copy is written whole): the record is lost,
 * nothing else is, and the next write goes after it. Cut in its second copy:
 * the first stands, and so does the record. */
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
      fwu_state_t kept = before;
      applyStep(&kept, &updateSteps[k]);

      simOpsLeft = 0; /* the next op, the first copy's write, is cut */
      expectFalse("cut write reports failure", appendStep(&store, &updateSteps[k]));
      simPowerOn();

      ShimFwu_scan(ops, &store, &state);
      expectTrue("torn record ignored, the ones before stand", statesEqual(&state, &before));
      expectU("next write goes after the torn pair", store.nextSlot,
          FWU_FIRST_RECORD_SLOT + (k + 1U) * FWU_SLOTS_PER_RECORD);

      expectTrue("append after a torn pair", appendStep(&store, &updateSteps[k]));
      applyStep(&before, &updateSteps[k]);
      ShimFwu_scan(ops, &store, &state);
      expectTrue("and it replays", statesEqual(&state, &before));

      /* the cut in the second copy */
      simReset();
      ShimFwu_scan(ops, &store, &state);
      for (uint32_t i = 0U; i < k; i++)
      {
        appendStep(&store, &updateSteps[i]);
      }
      simOpsLeft = 1;
      (void) appendStep(&store, &updateSteps[k]);
      simPowerOn();
      ShimFwu_scan(ops, &store, &state);
      expectTrue("cut in the second copy: the record stands", statesEqual(&state, &kept));
      expectU("and the next write goes after it", store.nextSlot,
          FWU_FIRST_RECORD_SLOT + (k + 1U) * FWU_SLOTS_PER_RECORD);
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
  uint32_t written = 0U;
  while (ShimFwu_append(ops, &store, FWU_REC_RESULT, FWU_LOC_NONE, FWU_RESULT_NONE, 0U, 0U))
  {
    written++;
  }
  expectU("a page holds 255 records, two places each", written,
      (FWU_SLOTS_PER_PAGE - FWU_FIRST_RECORD_SLOT) / FWU_SLOTS_PER_RECORD);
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

  /* an image with the CRC of a download in progress, in the app slot: the
   * boot stage never copies an unfinished download, so it came from outside
   * (a DFU of the same build) and is adopted, not restored over */
  s = stateAfter(4U);
  in = inputs(true, CRC_NEW, false);
  expectDecision("an image matching an unfinished download is adopted",
      ShimFwu_decide(&s, &in), FWU_BOOT_ADOPT_AND_START, FWU_LOC_NONE);
}

/* ---- whole updates, as the boot stage would run them -------------------- */

/* The app slot and both areas as the CRC each currently holds (0 = garbage),
 * and what the boot stage's copy does to them */
static uint32_t appImage;
static uint32_t appLen = LEN_OLD;
static uint32_t areaImage[2];
static bool bootPower;
static int copyFaults; /* copies whose write into the app slot fails */
/* copies longer than this always fail (an app slot page past it that never
 * programs); 0 = none */
static uint32_t copyFailBeyond;
static int copies;

static bool modelExternalPower(void)
{
  return bootPower;
}

static bool modelAppImage(uint32_t *crc, uint32_t *length)
{
  if (appImage == 0U)
  {
    return false;
  }
  *crc = appImage;
  *length = appLen;
  return true;
}

static bool modelAreaIntact(uint32_t addr, uint32_t length, uint32_t crc)
{
  uint8_t i = (addr == FWU_AREA2_ADDR) ? 1U : 0U;

  (void) length;
  return areaImage[i] != 0U && areaImage[i] == crc;
}

/* A copy is one flash operation for the power-cut walks: cut, it leaves the
 * app slot torn (no image) */
static fwu_copy_result_t modelCopy(uint32_t from, uint32_t length, uint32_t crc)
{
  if (!modelAreaIntact(from, length, crc))
  {
    return FWU_COPY_SOURCE_BAD;
  }
  copies++;
  if (simPowerOff || simCutNow())
  {
    appImage = 0U;
    return FWU_COPY_FAILED;
  }
  if (copyFaults > 0 || (copyFailBeyond != 0U && length > copyFailBeyond))
  {
    if (copyFaults > 0)
    {
      copyFaults--;
    }
    appImage = 0U;
    return FWU_COPY_FAILED;
  }
  appImage = crc;
  appLen = length;
  return FWU_COPY_OK;
}

static void runFor(fwu_boot_run_t *run, bool power, uint32_t failedStarts)
{
  memset(run, 0, sizeof(*run));
  bootPower = power;
  run->externalPower = modelExternalPower;
  run->appImage = modelAppImage;
  run->areaIntact = modelAreaIntact;
  run->copyToApp = modelCopy;
  run->failedStarts = failedStarts;
}

/* One reset of the boot stage: ShimFwu_bootRun() itself, against the model */
static fwu_boot_action_t bootOnce(fwu_store_t *store, bool power, uint32_t failedStarts)
{
  fwu_boot_run_t run;
  fwu_state_t s;

  runFor(&run, power, failedStarts);
  return ShimFwu_bootRun(ops, store, &s, &run).action;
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

/* ---- the boot stage's loop against faults ---------------------------------- */

static void adoptedUnit(fwu_store_t *store)
{
  fwu_state_t s;

  simReset();
  appImage = CRC_OLD;
  appLen = LEN_OLD;
  areaImage[0] = areaImage[1] = 0U;
  copyFaults = 0;
  copyFailBeyond = 0U;
  copies = 0;
  ShimFwu_scan(ops, store, &s);
  bootOnce(store, false, 0U);
}

/* Both places of the next record will not program (a power cut left them half
 * written), and neither page will erase: no record can be written at this
 * reset, not even after a compaction */
static void blockRecords(fwu_store_t *store)
{
  fwu_state_t s;

  ShimFwu_scan(ops, store, &s);
  simWritten[(store->page - SIM_BASE) / FWU_FLASH_WRITE_SIZE + store->nextSlot] = true;
  simWritten[(store->page - SIM_BASE) / FWU_FLASH_WRITE_SIZE + store->nextSlot + 1U] = true;
  simDeadPage = (store->page == FWU_STATUS_PAGE1_ADDR) ? FWU_STATUS_PAGE2_ADDR :
                                                         FWU_STATUS_PAGE1_ADDR;
  /* and the current page will not erase either, so no compaction in place */
  simDeadPage2 = store->page;
}

static bool started(fwu_boot_action_t a)
{
  return a == FWU_BOOT_START || a == FWU_BOOT_START_TRIAL || a == FWU_BOOT_ADOPT_AND_START;
}

/* Both copies of the record whose pair starts at place `first` of the page
 * fail the chip's error check: the record is lost */
static void loseBothCopies(uint32_t page, uint16_t first)
{
  simEccBad[(page - SIM_BASE) / FWU_FLASH_WRITE_SIZE + first] = true;
  simEccBad[(page - SIM_BASE) / FWU_FLASH_WRITE_SIZE + first + 1U] = true;
}

static void test_copy_faults(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_copy_faults");

  /* Round 2, item 1: the app slot will not take the install twice at one
   * reset. The install is given up (result 3) and the old firmware restored
   * from its copy, which is kept. */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  copyFaults = 2;
  expectU("app slot fails twice: the old firmware is restored",
      bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectX("the old firmware runs", appImage, CRC_OLD);
  expectU("two install tries and the restore", copies, 3);
  ShimFwu_scan(ops, &store, &s);
  expectFalse("the install is given up", s.installPending);
  expectU("result incomplete", s.lastResult, FWU_RESULT_INCOMPLETE);
  expectTrue("the copy of the old firmware is kept", ShimFwu_confirmedCopy(&s) != FWU_LOC_NONE);

  /* a page of the app slot that never programs, past the old image's length:
   * every install fails, the old image always fits */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  copyFailBeyond = LEN_OLD;
  expectU("worn app page: the old firmware is restored",
      bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectX("the old firmware runs", appImage, CRC_OLD);
  int copiesThen = copies;
  for (int i = 0; i < 3; i++)
  {
    expectU("and keeps running", bootOnce(&store, false, 0U), FWU_BOOT_START);
  }
  expectU("no copy at the later resets", copies, copiesThen);
  ShimFwu_scan(ops, &store, &s);
  expectU("result incomplete", s.lastResult, FWU_RESULT_INCOMPLETE);
  copyFailBeyond = 0U;

  /* no copy to fall back on, and the app slot holds nothing worth keeping: the
   * install stays for the next reset, the only image there is */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  areaImage[0] = 0x0BADBAD2UL; /* the backup reads back bad */
  appImage = 0U;               /* and the app slot is torn */
  copyFaults = 2;
  expectU("install fails twice with nothing else: wait",
      bootOnce(&store, false, 0U), FWU_BOOT_WAIT_FOR_POWER);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("the download is still pending", s.installPending);
  expectU("fault gone: installs and starts the trial",
      bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectX("the new image runs", appImage, CRC_NEW);

  /* one failure, then the retry at the same reset works */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  copyFaults = 1;
  expectU("retried at the same reset", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);

  /* the download itself reads back wrong: it is given up, the old firmware
   * runs, and the app slot was never touched */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  areaImage[1] = 0x0BADBAD0UL;
  copies = 0;
  expectU("bad download: the old firmware starts", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("no copy was started", copies, 0);
  expectX("old firmware untouched", appImage, CRC_OLD);
  ShimFwu_scan(ops, &store, &s);
  expectFalse("install given up", s.installPending);
  expectU("result incomplete", s.lastResult, FWU_RESULT_INCOMPLETE);

  /* the copy of the old firmware reads back wrong while the old firmware is
   * in the app slot: the install is refused before the app slot is erased */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  areaImage[0] = 0x0BADBAD1UL;
  copies = 0;
  expectU("bad backup: install refused, old firmware starts",
      bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("no copy was started", copies, 0);
  ShimFwu_scan(ops, &store, &s);
  expectFalse("install refused", s.installPending);
  expectTrue("the bad copy is no copy", ShimFwu_confirmedCopy(&s) == FWU_LOC_NONE);

  /* Round 2, item 16: a cut during the copy left the app slot torn, then the
   * backup reads bad. Refusing would throw away the only image left: the
   * download is installed instead, on trial. */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  appImage = 0U;
  areaImage[0] = 0x0BADBAD3UL;
  expectU("torn app slot, bad backup: the download is installed",
      bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectX("the new image runs", appImage, CRC_NEW);

  /* and if the copy had finished before the reset (TRIAL not written yet),
   * the image starts as a counted trial, never adopted untried */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  appImage = CRC_NEW;
  appLen = LEN_NEW;
  areaImage[0] = 0x0BADBAD4UL;
  expectU("copied, bad backup: a counted trial", bootOnce(&store, false, 0U),
      FWU_BOOT_START_TRIAL);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("on trial, its start counted", s.trialActive && s.attempts == 1U);

  /* a restore whose write fails keeps the copy for the next reset */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  bootOnce(&store, false, 0U); /* trial start 1 */
  bootOnce(&store, false, 0U); /* trial start 2 */
  copyFaults = 2;
  expectU("restore fails: wait", bootOnce(&store, false, 0U), FWU_BOOT_WAIT_FOR_POWER);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("the copy is kept", ShimFwu_confirmedCopy(&s) != FWU_LOC_NONE);
  expectU("next reset restores", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectX("the old firmware is back", appImage, CRC_OLD);

  /* already copied when the reset came (before TRIAL): no second copy */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  appImage = CRC_NEW;
  appLen = LEN_NEW;
  copies = 0;
  expectU("already in the app slot: trial without a copy",
      bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectU("no copy", copies, 0);
}

/* A power cut during the copy, at an install and at a restore: the next reset
 * copies again and nothing is lost */
static void test_copy_cut(void)
{
  fwu_store_t store;

  testCase("test_copy_cut");
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  simOps = 0U;
  simOpsLeft = 0; /* the first flash operation of the boot stage: the copy */
  bootOnce(&store, false, 0U);
  expectTrue("the cut landed", simPowerOff);
  simPowerOn();
  expectU("next reset: copied again, trial starts", bootOnce(&store, false, 0U),
      FWU_BOOT_START_TRIAL);
  expectX("the new image runs", appImage, CRC_NEW);

  bootOnce(&store, false, 0U); /* trial start 2 */
  simOps = 0U;
  simOpsLeft = 1; /* TRIAL_FAILED goes, then the restore is cut */
  bootOnce(&store, false, 0U);
  simPowerOn();
  expectU("next reset: restored", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectX("the old firmware is back", appImage, CRC_OLD);
}

/* A record whose two places will not program: compacted once and tried again */
static void test_record_slot_unwritable(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_record_slot_unwritable");
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  ShimFwu_scan(ops, &store, &s);
  /* neither place of the next record will program (a power cut left them
   * half written) */
  simWritten[(store.page - SIM_BASE) / FWU_FLASH_WRITE_SIZE + store.nextSlot] = true;
  simWritten[(store.page - SIM_BASE) / FWU_FLASH_WRITE_SIZE + store.nextSlot + 1U] = true;
  expectU("compacted past it: the install goes ahead",
      bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("on trial", s.trialActive && s.attempts == 1U);
  expectTrue("on the other page", store.sequence > 1U);
}

/* Both pages refuse every write: nothing more is written, the confirmed
 * firmware runs */
static void test_records_blocked(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_records_blocked");
  adoptedUnit(&store);
  ShimFwu_scan(ops, &store, &s);
  simPowerOff = true; /* no write or erase works; reads still do */
  fwu_boot_run_t run;
  runFor(&run, false, 0U);
  run.pendingRecord = FWU_PENDING_RESULT | FWU_RESULT_FAILED;
  expectU("records blocked: the confirmed firmware starts",
      ShimFwu_bootRun(ops, &store, &s, &run).action, FWU_BOOT_START);
  expectFalse("the pending record is kept for later", run.pendingRecordServed);

  /* the status pages stop taking writes after End, the app slot still does:
   * the new image is copied in, its TRIAL will not write, and the old
   * firmware is restored over it rather than the new one started untried */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  simDeadPage = FWU_STATUS_PAGE1_ADDR; /* neither page erases ... */
  simDeadPage2 = FWU_STATUS_PAGE2_ADDR;
  for (uint32_t q = 0U; q < SIM_QUADS; q++)
  {
    simWritten[q] = true; /* ... or programs */
  }
  expectU("records blocked mid-install: the confirmed firmware starts",
      bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectX("restored over the untried image", appImage, CRC_OLD);
}

/* The firmware's CONFIRM that would not write, written by the boot stage */
static void test_pending_confirm(void)
{
  fwu_store_t store;
  fwu_state_t s;
  fwu_boot_run_t run;

  testCase("test_pending_confirm");
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  bootOnce(&store, false, 0U); /* installed, trial start 1 */
  runFor(&run, false, 0U);
  run.pendingRecord = FWU_PENDING_CONFIRM | (CRC_NEW & 0xFFFFU);
  run.compactRequested = true;
  expectU("confirmed by the boot stage: plain start",
      ShimFwu_bootRun(ops, &store, &s, &run).action, FWU_BOOT_START);
  expectTrue("served", run.pendingRecordServed && run.compactRequestServed);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("confirmed", !s.trialActive && s.confirmedCrc == CRC_NEW);
  expectU("result success", s.lastResult, FWU_RESULT_SUCCESS);
}

/* An image flashed from outside after End, before the boot stage installed */
static void test_outside_flash_beats_install(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_outside_flash_beats_install");
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  appImage = 0x77777777UL; /* ST's DFU or the dock, before the deferred reset */
  copies = 0;
  expectU("the outside image is adopted", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  expectU("and not copied over", copies, 0);
  ShimFwu_scan(ops, &store, &s);
  expectFalse("the install is dropped", s.installPending);
  expectX("the outside image is confirmed", s.confirmedCrc, 0x77777777UL);
}

/* A compaction during a trial keeps the trial image named, so a trial whose
 * start cannot be recorded restores rather than adopts it */
static void test_compaction_during_trial(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_compaction_during_trial");
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  bootOnce(&store, false, 0U); /* installed, trial start 1 */
  ShimFwu_scan(ops, &store, &s);
  expectTrue("compacted", ShimFwu_compact(ops, &store, &s));
  ShimFwu_scan(ops, &store, &s);
  expectTrue("the trial's source keeps its CRC", s.area[1].crc == CRC_NEW);
  expectTrue("the trial image stays named", ShimFwu_namedByRecords(&s, CRC_NEW));
  fwu_boot_inputs_t in = inputs(true, CRC_NEW, false);
  in.trialBlocked = true;
  expectDecision("trial start not recordable after a compaction: restore",
      ShimFwu_decide(&s, &in), FWU_BOOT_RESTORE, FWU_LOC_AREA1);
}

/* Page 1 will not take a header: page 2 is used */
static void test_dead_page_one(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_dead_page_one");
  simReset();
  simDeadPage = FWU_STATUS_PAGE1_ADDR;
  ShimFwu_scan(ops, &store, &s);
  expectTrue("a record still goes in",
      ShimFwu_append(ops, &store, FWU_REC_ADOPT, FWU_LOC_APP, 0U, CRC_OLD, LEN_OLD));
  ShimFwu_scan(ops, &store, &s);
  expectTrue("adopted", s.confirmedValid && s.confirmedCrc == CRC_OLD);
  expectX("on page 2", store.page, FWU_STATUS_PAGE2_ADDR);
  /* page 1 never takes a compaction: it goes in place, on page 2 (round 2,
   * item 15), so the records never fill for good */
  uint32_t seq = store.sequence;
  expectTrue("a compaction with page 1 dead goes in place",
      ShimFwu_compact(ops, &store, &s));
  ShimFwu_scan(ops, &store, &s);
  expectTrue("page 2 stays current, the state kept",
      store.page == FWU_STATUS_PAGE2_ADDR && s.confirmedValid && s.confirmedCrc == CRC_OLD);
  expectU("with the next sequence number", store.sequence, seq + 1U);
}

/* Round 2, item 15: the second page is dead. Many updates fill page 1 again
 * and again; each compaction goes in place, and updates go on. Not during a
 * trial: an in-place compaction has no commit, and a power cut in it would
 * leave the trial image to be adopted untried. */
static void test_dead_second_page(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_dead_second_page");
  adoptedUnit(&store);
  simDeadPage = FWU_STATUS_PAGE2_ADDR;
  for (uint32_t n = 0U; n < 300U; n++)
  {
    uint32_t crc = 0x70000000UL + n;
    firmwareDownload(&store, crc, true);
    expectU("installs", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
    ShimFwu_append(ops, &store, FWU_REC_CONFIRM, FWU_LOC_APP, 0U, crc, LEN_NEW);
    expectU("and confirms", bootOnce(&store, false, 0U), FWU_BOOT_START);
  }
  ShimFwu_scan(ops, &store, &s);
  expectX("the last update is confirmed", s.confirmedCrc, 0x70000000UL + 299U);
  expectX("still on page 1", store.page, FWU_STATUS_PAGE1_ADDR);
  expectTrue("compacted in place several times", store.sequence > 3U);

  /* never in place during a trial */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  bootOnce(&store, false, 0U); /* trial start 1 */
  simDeadPage = FWU_STATUS_PAGE2_ADDR;
  ShimFwu_scan(ops, &store, &s);
  expectFalse("no in-place compaction during a trial", ShimFwu_compact(ops, &store, &s));
}

/* Round 2, item 1 with item 23: a compaction whose header lands but reports a
 * failure. The records are read again after it, so the next record goes to
 * the page that is now current, not to the one that lost. */
static void test_compaction_header_lies(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_compaction_header_lies");
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  ShimFwu_scan(ops, &store, &s);
  while (store.nextSlot <= FWU_SLOTS_PER_PAGE - FWU_COMPACT_BELOW_FREE)
  {
    ShimFwu_append(ops, &store, FWU_REC_RESULT, FWU_LOC_NONE, 0U, 0U, 0U);
  }
  uint32_t losing = store.page;
  uint16_t losingNext = store.nextSlot;
  simHeaderLies = true;
  expectU("the install goes ahead", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  uint8_t slot[16];
  simRead(losing + (uint32_t) losingNext * FWU_FLASH_WRITE_SIZE, slot, sizeof(slot));
  expectX("nothing was written to the page that lost", slot[0], 0xFFU);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("the page whose header landed is current", store.page != losing);
  uint8_t hdr[16];
  simRead(losing, hdr, sizeof(hdr));
  expectX("and the page that lost is erased, so no tie can come", hdr[0], 0xFFU);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("its start is on the current page", s.trialActive && s.attempts == 1U);
  expectU("one more start", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectU("then the trial fails: no third start", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectX("the old firmware is back", appImage, CRC_OLD);
}

/* Round 2, items 4, 5, 17 and 25: no record can be written at this reset */
static void test_records_blocked_cases(void)
{
  fwu_store_t store;
  fwu_state_t s;
  fwu_boot_run_t run;

  testCase("test_records_blocked_cases");

  /* item 4: an image flashed from outside whose ADOPT will not write is
   * started, not restored over, at every reset */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  bootOnce(&store, false, 0U);
  ShimFwu_append(ops, &store, FWU_REC_CONFIRM, FWU_LOC_APP, 0U, CRC_NEW, LEN_NEW);
  appImage = 0x77777777UL;
  blockRecords(&store);
  copies = 0;
  for (int i = 0; i < 3; i++)
  {
    expectU("the outside image starts", bootOnce(&store, false, 0U), FWU_BOOT_START);
    expectX("not restored over", appImage, 0x77777777UL);
  }
  expectU("no copy", copies, 0);

  /* item 25: and its starts count: at the start limit, with power, ST's
   * bootloader (none of the starts cleared the count, as no ADOPT was
   * written); with a debugger attached, never */
  runFor(&run, true, FWU_BOOT_LOOP_LIMIT);
  expectU("at the start limit with power: ST's bootloader",
      ShimFwu_bootRun(ops, &store, &s, &run).action, FWU_BOOT_ENTER_ST_BOOTLOADER);
  runFor(&run, false, 3U);
  ShimFwu_bootRun(ops, &store, &s, &run);
  expectFalse("an unwritten ADOPT does not clear the count", run.zeroFailedStarts);
  runFor(&run, false, 1U);
  run.compactRequested = true; /* this reset's compaction is used up first */
  expectU("ADOPT fails after the compaction: started",
      ShimFwu_bootRun(ops, &store, &s, &run).action, FWU_BOOT_START);
  expectFalse("and its count is kept", run.zeroFailedStarts);
  runFor(&run, true, FWU_BOOT_LOOP_LIMIT);
  run.debuggerAttached = true;
  expectU("under a debugger the limit never sends it to ST's bootloader",
      ShimFwu_bootRun(ops, &store, &s, &run).action, FWU_BOOT_START);

  /* item 5: a healthy trial whose CONFIRM will not write is started as if
   * confirmed, not rolled back */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  bootOnce(&store, false, 0U); /* trial start 1 */
  blockRecords(&store);
  runFor(&run, false, 0U);
  run.pendingRecord = FWU_PENDING_CONFIRM | (CRC_NEW & 0xFFFFU);
  copies = 0;
  expectU("a healthy trial starts",
      ShimFwu_bootRun(ops, &store, &s, &run).action, FWU_BOOT_START);
  expectX("the new image runs", appImage, CRC_NEW);
  expectU("no restore", copies, 0);
  expectFalse("the CONFIRM is kept for later", run.pendingRecordServed);

  /* item 17: the records blocked and the backup bad: the restore is not
   * tried again and again until the steps run out; the valid image in the
   * app slot starts */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  bootOnce(&store, false, 0U); /* trial start 1 */
  areaImage[0] = 0x0BADBAD5UL;
  blockRecords(&store);
  fwu_boot_action_t a = bootOnce(&store, false, 0U);
  expectTrue("a valid image starts", a == FWU_BOOT_START);
  expectX("the image in the app slot", appImage, CRC_NEW);
}

/* Round 2, item 2 (and option 1's lost-record review): each record of an
 * update made unreadable in turn, afterwards. A good image starts every time,
 * and the image that failed its trial never does while a good one can. */
static void buildConfirmed(fwu_store_t *store, bool laterDownload)
{
  adoptedUnit(store);
  firmwareDownload(store, CRC_NEW, true);
  bootOnce(store, false, 0U); /* trial start 1 */
  ShimFwu_append(ops, store, FWU_REC_CONFIRM, FWU_LOC_APP, 0U, CRC_NEW, LEN_NEW);
  bootOnce(store, false, 0U);
  if (laterDownload)
  {
    /* the next download started into the old copy's area, erasing it */
    ShimFwu_append(ops, store, FWU_REC_DL_START, FWU_LOC_AREA1, 0U, 0x88888888UL, LEN_NEW);
    areaImage[0] = 0U;
  }
}

static void buildRolledBack(fwu_store_t *store, bool laterDownload)
{
  adoptedUnit(store);
  firmwareDownload(store, CRC_NEW, true);
  bootOnce(store, false, 0U); /* trial start 1 */
  bootOnce(store, false, 0U); /* trial start 2 */
  bootOnce(store, false, 0U); /* failed, the old firmware restored */
  if (laterDownload)
  {
    ShimFwu_append(ops, store, FWU_REC_DL_START, FWU_LOC_AREA2, 0U, 0x88888888UL, LEN_NEW);
    areaImage[1] = 0U;
  }
}

static void test_lost_records(void)
{
  testCase("test_lost_records");
  for (int scenario = 0; scenario < 4; scenario++)
  {
    bool rolledBack = (scenario & 1) != 0;
    bool later = (scenario & 2) != 0;
    fwu_store_t store;
    fwu_state_t s;

    if (rolledBack)
    {
      buildRolledBack(&store, later);
    }
    else
    {
      buildConfirmed(&store, later);
    }
    ShimFwu_scan(ops, &store, &s);
    uint16_t slots = store.nextSlot;
    uint32_t page = store.page;

    for (uint16_t k = FWU_FIRST_RECORD_SLOT; k < slots; k += FWU_SLOTS_PER_RECORD)
    {
      if (rolledBack)
      {
        buildRolledBack(&store, later);
      }
      else
      {
        buildConfirmed(&store, later);
      }
      loseBothCopies(page, k);
      for (int reset = 0; reset < 4; reset++)
      {
        fwu_boot_action_t a = bootOnce(&store, false, 0U);
        expectTrue("a record lost: something starts", started(a));
        expectTrue("a valid image", appImage == CRC_OLD || appImage == CRC_NEW);
        if (rolledBack)
        {
          expectTrue("never the failed image", appImage == CRC_OLD);
        }
      }
    }
  }

  /* both copies of the ADOPT of a rolled-back unit unreadable: the image in
   * the app slot is taken back as the confirmed firmware, and the records say
   * so again */
  {
    fwu_store_t store;
    fwu_state_t s;

    buildRolledBack(&store, false);
    ShimFwu_scan(ops, &store, &s);
    loseBothCopies(store.page, FWU_FIRST_RECORD_SLOT); /* the ADOPT */
    expectU("taken back", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
    ShimFwu_scan(ops, &store, &s);
    expectTrue("confirmed again", s.confirmedValid && s.confirmedCrc == CRC_OLD);
    expectU("then a plain start", bootOnce(&store, false, 0U), FWU_BOOT_START);
  }

  /* the records of a confirmed update with its TRIAL unreadable: the CONFIRM
   * alone names the image (its CRC and length) */
  fwu_state_t st;
  fwu_record_t r;
  ShimFwu_stateInit(&st);
  memset(&r, 0, sizeof(r));
  r.type = FWU_REC_ADOPT;
  r.imageCrc32 = CRC_OLD;
  r.imageLength = LEN_OLD;
  ShimFwu_apply(&st, &r);
  r.type = FWU_REC_CONFIRM;
  r.location = FWU_LOC_APP;
  r.imageCrc32 = CRC_NEW;
  r.imageLength = LEN_NEW;
  ShimFwu_apply(&st, &r);
  expectTrue("a CONFIRM with no trial on record confirms its image",
      st.confirmedValid && st.confirmedCrc == CRC_NEW && st.confirmedLength == LEN_NEW);

  /* a trial on record when a download starts: the firmware starts none while
   * on trial, so it was confirmed */
  ShimFwu_stateInit(&st);
  r.type = FWU_REC_TRIAL;
  r.location = FWU_LOC_AREA2;
  r.imageCrc32 = CRC_NEW;
  r.imageLength = LEN_NEW;
  ShimFwu_apply(&st, &r);
  r.type = FWU_REC_DL_START;
  r.location = FWU_LOC_AREA1;
  r.imageCrc32 = 0x88888888UL;
  ShimFwu_apply(&st, &r);
  expectTrue("a DL_START during a trial confirms it",
      !st.trialActive && st.confirmedValid && st.confirmedCrc == CRC_NEW);
  expectU("and its source is its copy", st.area[1].status, FWU_AREA_COPY);

  /* the last resort: only the failed trial's image is left, with no copy to
   * restore: it starts (counted towards the start limit), rather than the unit
   * waiting for ever */
  ShimFwu_stateInit(&st);
  st.failedTrialValid = true;
  st.failedTrialCrc = CRC_NEW;
  fwu_boot_inputs_t in = inputs(true, CRC_NEW, false);
  expectDecision(
      "only a failed image left: it starts, adopted so it can be updated",
      ShimFwu_decide(&st, &in), FWU_BOOT_ADOPT_AND_START, FWU_LOC_APP);
  in.recordsBlocked = true;
  expectDecision("with the records blocked: started, not adopted",
      ShimFwu_decide(&st, &in), FWU_BOOT_START, FWU_LOC_APP);
  in.recordsBlocked = false;
  in.externalPower = true;
  in.failedStarts = FWU_BOOT_LOOP_LIMIT;
  expectDecision("but not past the start limit, with power",
      ShimFwu_decide(&st, &in), FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_LOC_NONE);
}

static void
applyRec(fwu_state_t *st, fwu_rec_type_t type, fwu_loc_t loc, uint8_t count, uint32_t crc, uint32_t len);

/* Final review: a record lost DURING a failing trial (after its first start,
 * and after its second), each record in turn. The trial still fails, the old
 * firmware comes back from its copy, and the failed image never ends up
 * confirmed. And an earlier failed update's TRIAL_FAILED lost: the next
 * download, into the trial's own source area, shows the trial had failed. */
static void test_lost_records_during_trial(void)
{
  testCase("test_lost_records_during_trial");
  for (uint32_t startsBefore = 1U; startsBefore <= 2U; startsBefore++)
  {
    fwu_store_t store;
    fwu_state_t s;

    adoptedUnit(&store);
    firmwareDownload(&store, CRC_NEW, true);
    for (uint32_t i = 0U; i < startsBefore; i++)
    {
      bootOnce(&store, false, 0U);
    }
    ShimFwu_scan(ops, &store, &s);
    uint16_t slots = store.nextSlot;
    uint32_t page = store.page;

    for (uint16_t k = FWU_FIRST_RECORD_SLOT; k < slots; k += FWU_SLOTS_PER_RECORD)
    {
      adoptedUnit(&store);
      firmwareDownload(&store, CRC_NEW, true);
      for (uint32_t i = 0U; i < startsBefore; i++)
      {
        bootOnce(&store, false, 0U);
      }
      loseBothCopies(page, k);
      fwu_boot_action_t a = FWU_BOOT_WAIT_FOR_POWER;
      for (int reset = 0; reset < 6; reset++)
      {
        a = bootOnce(&store, false, 0U);
      }
      expectTrue("lost during the trial: something starts", started(a));
      expectX("the old firmware is back", appImage, CRC_OLD);
      ShimFwu_scan(ops, &store, &s);
      expectFalse("the failed image is not confirmed",
          s.confirmedValid && s.confirmedCrc == CRC_NEW);
    }
  }

  /* case 4: the failed trial's TRIAL_FAILED unreadable, then a new download
   * into the area the trial came from */
  fwu_state_t st;
  ShimFwu_stateInit(&st);
  applyRec(&st, FWU_REC_ADOPT, FWU_LOC_APP, 0U, CRC_OLD, LEN_OLD);
  applyRec(&st, FWU_REC_BACKUP_START, FWU_LOC_AREA1, 0U, CRC_OLD, LEN_OLD);
  applyRec(&st, FWU_REC_BACKUP_DONE, FWU_LOC_AREA1, 0U, CRC_OLD, LEN_OLD);
  applyRec(&st, FWU_REC_TRIAL, FWU_LOC_AREA2, 0U, CRC_NEW, LEN_NEW);
  /* TRIAL_FAILED lost here */
  applyRec(&st, FWU_REC_DL_START, FWU_LOC_AREA2, 0U, 0x99999999UL, LEN_NEW);
  expectTrue("a download into the trial's source: the trial had failed",
      st.confirmedValid && st.confirmedCrc == CRC_OLD && st.failedTrialValid
          && st.failedTrialCrc == CRC_NEW);
  expectU("the old copy is kept", ShimFwu_confirmedCopy(&st), FWU_LOC_AREA1);

  /* BACKUP_DONE stands without its BACKUP_START */
  ShimFwu_stateInit(&st);
  applyRec(&st, FWU_REC_ADOPT, FWU_LOC_APP, 0U, CRC_OLD, LEN_OLD);
  applyRec(&st, FWU_REC_BACKUP_DONE, FWU_LOC_AREA1, 0U, CRC_OLD, LEN_OLD);
  expectU("BACKUP_DONE alone: a copy", ShimFwu_confirmedCopy(&st), FWU_LOC_AREA1);
}

/* Makes both copies of the last record of this type and CRC on the current
 * page unreadable */
static bool loseRecord(fwu_store_t *store, fwu_rec_type_t type, uint32_t crc)
{
  fwu_state_t s;

  ShimFwu_scan(ops, store, &s);
  for (int slot = (int) store->nextSlot - (int) FWU_SLOTS_PER_RECORD;
       slot >= (int) FWU_FIRST_RECORD_SLOT; slot -= (int) FWU_SLOTS_PER_RECORD)
  {
    fwu_record_t r;
    uint32_t off = store->page - SIM_BASE + (uint32_t) slot * FWU_FLASH_WRITE_SIZE;

    memcpy(&r, &simMem[off], sizeof(r));
    if (r.type == (uint8_t) type && r.imageCrc32 == crc)
    {
      loseBothCopies(store->page, (uint16_t) slot);
      return true;
    }
  }
  return false;
}

/* Extra review, fault 2: two sequences in which one lost record left a failed
 * update running although a good copy was in flash.
 * A: firmware B flashed from outside over A, then an update that fails its
 *    trial, with B's ADOPT unreadable after End: A is confirmed again, so B's
 *    copy is not the confirmed one's, and was not restored.
 * B: an earlier update failed and a compaction has run since (it writes the
 *    failed trial's TRIAL with no source); during the next failing trial that
 *    TRIAL_FAILED is unreadable: the replayed DL_START took the old failed
 *    image for confirmed. */
static void test_lost_record_extra(void)
{
  fwu_store_t store;
  fwu_state_t s;
  const uint32_t CRC_B = 0x44444444UL;
  const uint32_t CRC_F = 0x55555555UL;

  testCase("test_lost_record_extra");

  /* A */
  adoptedUnit(&store);
  appImage = CRC_B;
  expectU("B flashed from outside: adopted", bootOnce(&store, false, 0U),
      FWU_BOOT_ADOPT_AND_START);
  firmwareDownload(&store, CRC_NEW, true); /* backs B up into area 1 */
  expectTrue("B's ADOPT made unreadable", loseRecord(&store, FWU_REC_ADOPT, CRC_B));
  fwu_boot_action_t a = FWU_BOOT_WAIT_FOR_POWER;
  for (int reset = 0; reset < 6; reset++)
  {
    a = bootOnce(&store, false, 0U);
  }
  expectTrue("A: something starts", started(a));
  expectX("A: B is back from its copy", appImage, CRC_B);
  ShimFwu_scan(ops, &store, &s);
  expectFalse("A: the failed image is not confirmed",
      s.confirmedValid && s.confirmedCrc == CRC_NEW);

  /* B */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_F, true);
  for (int reset = 0; reset < 3; reset++)
  {
    bootOnce(&store, false, 0U); /* F fails its trial, A is restored */
  }
  expectX("B: A back after F", appImage, CRC_OLD);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("B: compacted", ShimFwu_compact(ops, &store, &s));
  firmwareDownload(&store, CRC_NEW, true);
  bootOnce(&store, false, 0U); /* NEW's first trial start */
  expectTrue("B: F's TRIAL_FAILED made unreadable",
      loseRecord(&store, FWU_REC_TRIAL_FAILED, CRC_F));
  for (int reset = 0; reset < 6; reset++)
  {
    a = bootOnce(&store, false, 0U);
  }
  expectTrue("B: something starts", started(a));
  expectX("B: A is back", appImage, CRC_OLD);
  ShimFwu_scan(ops, &store, &s);
  expectFalse("B: F is not confirmed", s.confirmedValid && s.confirmedCrc == CRC_F);
  expectFalse("B: NEW is not confirmed", s.confirmedValid && s.confirmedCrc == CRC_NEW);
}

/* ---- every entry stored twice ---------------------------------------- */

/* The histories the one-copy test damages: each ends with records a later
 * fault could find in a pair. */
#define HISTORIES 9

static void buildHistory(int h, fwu_store_t *store)
{
  fwu_state_t s;

  switch (h)
  {
    case 0:
    case 1:
      buildConfirmed(store, h == 1);
      break;
    case 2:
    case 3:
      buildRolledBack(store, h == 3);
      break;
    case 4:
    case 5: /* a trial after one start, after two */
      adoptedUnit(store);
      firmwareDownload(store, CRC_NEW, true);
      bootOnce(store, false, 0U);
      if (h == 5)
      {
        bootOnce(store, false, 0U);
      }
      break;
    case 6: /* an image flashed from outside over the confirmed one, adopted
             * and backed up (its ADOPT lost was the last review's fault 1) */
      buildConfirmed(store, false);
      appImage = 0x44444444UL;
      appLen = LEN_OLD;
      bootOnce(store, false, 0U);
      ShimFwu_append(ops, store, FWU_REC_BACKUP_START, FWU_LOC_AREA1, 0U,
          0x44444444UL, LEN_OLD);
      areaImage[0] = 0x44444444UL;
      ShimFwu_append(ops, store, FWU_REC_BACKUP_DONE, FWU_LOC_AREA1, 0U, 0x44444444UL, LEN_OLD);
      break;
    case 7: /* compacted during a trial, then confirmed (its TRIAL lost was
             * fault 3) */
      adoptedUnit(store);
      firmwareDownload(store, CRC_NEW, true);
      bootOnce(store, false, 0U);
      ShimFwu_scan(ops, store, &s);
      expectTrue("compacted during the trial", ShimFwu_compact(ops, store, &s));
      ShimFwu_append(ops, store, FWU_REC_CONFIRM, FWU_LOC_APP, 0U, CRC_NEW, LEN_NEW);
      break;
    default: /* the same image installed again and confirmed (its TRIAL or
              * CONFIRM lost was fault 4) */
      buildConfirmed(store, false);
      firmwareDownload(store, CRC_NEW, true);
      bootOnce(store, false, 0U);
      ShimFwu_append(ops, store, FWU_REC_CONFIRM, FWU_LOC_APP, 0U, CRC_NEW, LEN_NEW);
      break;
  }
}

typedef struct
{
  fwu_state_t scanned;
  fwu_boot_action_t action[6];
  uint32_t app[6];
  int copies;
  fwu_state_t after;
  uint32_t areas[2];
} outcome_t;

/* What the records say now, then six resets of the boot stage */
static void outcomeOf(fwu_store_t *store, outcome_t *o)
{
  memset(o, 0, sizeof(*o));
  ShimFwu_scan(ops, store, &o->scanned);
  copies = 0;
  for (int i = 0; i < 6; i++)
  {
    o->action[i] = bootOnce(store, false, 0U);
    o->app[i] = appImage;
  }
  o->copies = copies;
  ShimFwu_scan(ops, store, &o->after);
  o->areas[0] = areaImage[0];
  o->areas[1] = areaImage[1];
}

static bool outcomesEqual(const outcome_t *a, const outcome_t *b)
{
  return statesEqual(&a->scanned, &b->scanned) && statesEqual(&a->after, &b->after)
      && memcmp(a->action, b->action, sizeof(a->action)) == 0
      && memcmp(a->app, b->app, sizeof(a->app)) == 0 && a->copies == b->copies
      && a->areas[0] == b->areas[0] && a->areas[1] == b->areas[1];
}

/* One copy of any record, or of the page header, unreadable or holding a
 * wrong byte: nothing changes. The records say what they said, and the next
 * six resets start, copy and write exactly what they would have. This covers
 * the last review's four lost-record faults (ADOPT, page header, TRIAL after a
 * compaction, CONFIRM) and K6 (a lost TRIAL_FAILED), which with one copy left
 * do not happen. */
static void test_one_copy_lost(void)
{
  testCase("test_one_copy_lost");
  for (int h = 0; h < HISTORIES; h++)
  {
    fwu_store_t store;
    fwu_state_t s;
    outcome_t clean;

    buildHistory(h, &store);
    ShimFwu_scan(ops, &store, &s);
    uint32_t page = store.page;
    uint16_t places = store.nextSlot;
    outcomeOf(&store, &clean);
    expectTrue("the history has records", places > FWU_FIRST_RECORD_SLOT);

    for (uint16_t p = 0U; p < places; p++) /* the header's two places, then each copy */
    {
      for (int how = 0; how < 2; how++)
      {
        char what[96];
        outcome_t damaged;

        buildHistory(h, &store);
        if (how == 0)
        {
          simEccBad[(page - SIM_BASE) / FWU_FLASH_WRITE_SIZE + p] = true;
        }
        else
        {
          simMem[page - SIM_BASE + (uint32_t) p * FWU_FLASH_WRITE_SIZE + 5U] ^= 0x10U;
        }
        outcomeOf(&store, &damaged);
        snprintf(what, sizeof(what), "history %d, place %u %s: as if undamaged",
            h, (unsigned) p, (how == 0) ? "unreadable" : "wrong");
        expectTrue(what, outcomesEqual(&damaged, &clean));
      }
    }
  }
}

/* The write side: each copy is read back. A copy that will not program, or
 * that stores a wrong byte though its write reports success, costs nothing
 * while the other copy reads back right; with both bad the write fails and
 * the pair is stepped over. */
static void test_write_read_back(void)
{
  fwu_store_t store;
  fwu_state_t s;
  fwu_state_t expect;

  testCase("test_write_read_back");
  for (int bad = 0; bad < 4; bad++) /* copy 1 or 2 will not program, or stores a wrong byte */
  {
    simReset();
    ShimFwu_scan(ops, &store, &s);
    appendStep(&store, &updateSteps[0]);
    uint16_t at = store.nextSlot;
    uint32_t q = (store.page - SIM_BASE) / FWU_FLASH_WRITE_SIZE + at
        + (uint32_t) (bad & 1);
    if (bad < 2)
    {
      simWritten[q] = true;
    }
    else
    {
      simGarble[0] = (int) (at + (uint16_t) (bad & 1));
    }
    expectTrue("one copy bad: the write succeeds", appendStep(&store, &updateSteps[1]));
    expectU("and the next goes after the pair", store.nextSlot, at + FWU_SLOTS_PER_RECORD);
    ShimFwu_scan(ops, &store, &s);
    ShimFwu_stateInit(&expect);
    applyStep(&expect, &updateSteps[0]);
    applyStep(&expect, &updateSteps[1]);
    expectTrue("and the record stands", statesEqual(&s, &expect));
  }

  /* both copies store a wrong byte, though both writes report success: the
   * read-back fails the record, its pair is used up and skipped */
  simReset();
  ShimFwu_scan(ops, &store, &s);
  appendStep(&store, &updateSteps[0]);
  uint16_t at = store.nextSlot;
  simGarble[0] = (int) at;
  simGarble[1] = (int) at + 1;
  expectFalse("both copies wrong: the write fails", appendStep(&store, &updateSteps[1]));
  expectU("the pair is used up", store.nextSlot, at + FWU_SLOTS_PER_RECORD);
  simGarble[0] = simGarble[1] = -1;
  expectTrue("the next write goes after it", appendStep(&store, &updateSteps[1]));
  ShimFwu_scan(ops, &store, &s);
  ShimFwu_stateInit(&expect);
  applyStep(&expect, &updateSteps[0]);
  applyStep(&expect, &updateSteps[1]);
  expectTrue("the bad pair skipped, the record after it read", statesEqual(&s, &expect));
  expectU("scan goes past it", store.nextSlot, at + 2U * FWU_SLOTS_PER_RECORD);

  /* neither copy will program and both still read erased: the write fails,
   * the pair is not used up (nothing was written), and a scan ends there */
  simReset();
  ShimFwu_scan(ops, &store, &s);
  appendStep(&store, &updateSteps[0]);
  at = store.nextSlot;
  simWritten[(store.page - SIM_BASE) / FWU_FLASH_WRITE_SIZE + at] = true;
  simWritten[(store.page - SIM_BASE) / FWU_FLASH_WRITE_SIZE + at + 1U] = true;
  expectFalse("neither copy programs: the write fails",
      appendStep(&store, &updateSteps[1]));
  expectU("nothing written: the same pair next time", store.nextSlot, at);
  ShimFwu_scan(ops, &store, &s);
  expectU("a scan ends there too", store.nextSlot, at);

  /* the header: one copy will not program, or stores a wrong byte; the page
   * is still created and valid */
  for (int bad = 0; bad < 4; bad++)
  {
    simReset();
    ShimFwu_scan(ops, &store, &s);
    if (bad < 2)
    {
      simWritten[(uint32_t) (bad & 1)] = true; /* page 1's header place */
    }
    else
    {
      simGarble[0] = bad & 1;
    }
    expectTrue("a header copy bad: the first record writes",
        appendStep(&store, &updateSteps[0]));
    ShimFwu_scan(ops, &store, &s);
    expectX("on page 1", store.page, FWU_STATUS_PAGE1_ADDR);
    expectTrue("and it is read", s.confirmedValid && s.confirmedCrc == CRC_OLD);
  }
}

/* Pages written by development builds before every entry was stored twice
 * (format 1, one place a record) are not read: to this code they hold no
 * records, as after erasing the status pages. The boot stage then adopts the
 * image in the app slot, on a page of the current format. */
static void test_old_format_not_read(void)
{
  fwu_store_t store;
  fwu_state_t s;
  fwu_page_header_t hdr;
  fwu_record_t r;

  testCase("test_old_format_not_read");
  simReset();
  hdr.magic = FWU_PAGE_MAGIC;
  hdr.format = 1U;
  hdr.reserved = 0xFFFFU;
  hdr.sequence = 5U;
  hdr.headerCrc32 = ShimFwu_crc32(0U, (const uint8_t *) &hdr, 12U);
  memcpy(&simMem[0], &hdr, sizeof(hdr));
  simWritten[0] = true;
  memset(&r, 0, sizeof(r));
  r.type = FWU_REC_ADOPT;
  r.format = 1U;
  r.location = FWU_LOC_APP;
  r.imageCrc32 = 0x55555555UL;
  r.imageLength = LEN_OLD;
  r.recordCrc32 = ShimFwu_crc32(0U, (const uint8_t *) &r, 12U);
  memcpy(&simMem[FWU_FLASH_WRITE_SIZE], &r, sizeof(r));
  simWritten[1] = true;

  ShimFwu_scan(ops, &store, &s);
  expectU("a format 1 page is not current", store.page, 0U);
  expectFalse("and names nothing", s.confirmedValid);

  appImage = CRC_OLD;
  appLen = LEN_OLD;
  areaImage[0] = areaImage[1] = 0U;
  expectU("the image in the app slot is adopted", bootOnce(&store, false, 0U),
      FWU_BOOT_ADOPT_AND_START);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("on a page of this format", store.page != 0U && s.confirmedCrc == CRC_OLD);
}

/* The reset after a copy that started the watchdog, made only to leave it
 * behind: nothing is copied, and ST's bootloader or the wait follows */
static void test_no_copy_reset(void)
{
  fwu_store_t store;
  fwu_state_t s;
  fwu_boot_run_t run;

  testCase("test_no_copy_reset");
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  areaImage[0] = 0x0BADBAD6UL;
  appImage = 0U;
  copyFaults = 2;
  run.noCopy = false;
  runFor(&run, true, 0U);
  fwu_boot_action_t a = ShimFwu_bootRun(ops, &store, &s, &run).action;
  expectU("install failed, nothing else: ST's bootloader", a, FWU_BOOT_ENTER_ST_BOOTLOADER);
  expectTrue("a copy ran", run.copied);
  copies = 0;
  runFor(&run, true, 0U);
  run.noCopy = true;
  expectU("after the no-copy reset: ST's bootloader at once",
      ShimFwu_bootRun(ops, &store, &s, &run).action, FWU_BOOT_ENTER_ST_BOOTLOADER);
  expectU("and nothing copied", copies, 0);
  expectFalse("no copy ran", run.copied);
}

/* Two pages that both carry a valid header: the higher sequence wins */
static void test_two_valid_pages(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_two_valid_pages");
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  ShimFwu_scan(ops, &store, &s);
  uint32_t old = store.page;
  uint32_t oldOff = old - SIM_BASE;
  uint8_t saved[FWU_FLASH_PAGE_SIZE];
  bool savedW[FWU_FLASH_PAGE_SIZE / FWU_FLASH_WRITE_SIZE];
  memcpy(saved, &simMem[oldOff], sizeof(saved));
  memcpy(savedW, &simWritten[oldOff / FWU_FLASH_WRITE_SIZE], sizeof(savedW));
  /* a compaction whose last step, erasing the old page, never happened */
  expectTrue("compacted", ShimFwu_compact(ops, &store, &s));
  memcpy(&simMem[oldOff], saved, sizeof(saved));
  memcpy(&simWritten[oldOff / FWU_FLASH_WRITE_SIZE], savedW, sizeof(savedW));
  fwu_store_t again;
  ShimFwu_scan(ops, &again, &s);
  expectTrue("both pages valid, the newer one is current",
      again.page != old && again.sequence == 2U);
  expectTrue("the install is still pending", s.installPending);
  expectU("and the boot stage installs it", bootOnce(&again, false, 0U), FWU_BOOT_START_TRIAL);
}

/* ---- round 2, item 34: rules no earlier test pinned ------------------------ */

static void
applyRec(fwu_state_t *st, fwu_rec_type_t type, fwu_loc_t loc, uint8_t count, uint32_t crc, uint32_t len)
{
  fwu_record_t r;

  memset(&r, 0, sizeof(r));
  r.type = (uint8_t) type;
  r.format = FWU_RECORD_FORMAT;
  r.location = (uint8_t) loc;
  r.count = count;
  r.imageCrc32 = crc;
  r.imageLength = len;
  ShimFwu_apply(st, &r);
}

static void test_pins_records(void)
{
  fwu_state_t st;
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_pins_records");

  /* TRIAL sets its source area's CRC and length (a compaction rewrites it) */
  ShimFwu_stateInit(&st);
  applyRec(&st, FWU_REC_TRIAL, FWU_LOC_AREA2, 0U, CRC_NEW, LEN_NEW);
  expectU("TRIAL sets the area's length", st.area[1].length, LEN_NEW);

  /* a new download into an area ends the install pending there */
  ShimFwu_stateInit(&st);
  applyRec(&st, FWU_REC_INSTALL, FWU_LOC_AREA2, 0U, CRC_NEW, LEN_NEW);
  applyRec(&st, FWU_REC_DL_START, FWU_LOC_AREA2, 0U, 0x99999999UL, LEN_NEW);
  expectFalse("DL_START ends the install pending in its area", st.installPending);

  /* ADOPT ends a trial */
  ShimFwu_stateInit(&st);
  applyRec(&st, FWU_REC_TRIAL, FWU_LOC_AREA2, 0U, CRC_NEW, LEN_NEW);
  applyRec(&st, FWU_REC_ADOPT, FWU_LOC_APP, 0U, CRC_OLD, LEN_OLD);
  expectFalse("ADOPT ends a trial", st.trialActive);

  /* a CONFIRM of another image confirms nothing while a trial is on */
  ShimFwu_stateInit(&st);
  applyRec(&st, FWU_REC_ADOPT, FWU_LOC_APP, 0U, CRC_OLD, LEN_OLD);
  applyRec(&st, FWU_REC_TRIAL, FWU_LOC_AREA2, 0U, CRC_NEW, LEN_NEW);
  applyRec(&st, FWU_REC_CONFIRM, FWU_LOC_APP, 0U, 0x99999999UL, LEN_NEW);
  expectTrue("the trial is still on", st.trialActive && st.confirmedCrc == CRC_OLD);

  /* a BACKUP_DONE for another CRC is no copy */
  ShimFwu_stateInit(&st);
  applyRec(&st, FWU_REC_ADOPT, FWU_LOC_APP, 0U, CRC_OLD, LEN_OLD);
  applyRec(&st, FWU_REC_BACKUP_START, FWU_LOC_AREA1, 0U, CRC_OLD, LEN_OLD);
  applyRec(&st, FWU_REC_BACKUP_DONE, FWU_LOC_AREA1, 0U, 0x99999999UL, LEN_OLD);
  expectU("BACKUP_DONE of another image: not a copy", st.area[0].status, FWU_AREA_BACKUP_PARTIAL);

  /* a copy of another image is not the confirmed firmware's copy */
  ShimFwu_stateInit(&st);
  st.confirmedValid = true;
  st.confirmedCrc = CRC_OLD;
  st.area[0].status = FWU_AREA_COPY;
  st.area[0].crc = 0x99999999UL;
  expectU("a copy of another image is no copy", ShimFwu_confirmedCopy(&st), FWU_LOC_NONE);

  /* no current page and page 1 dead: a compaction goes to page 2 */
  simReset();
  simDeadPage = FWU_STATUS_PAGE1_ADDR;
  ShimFwu_scan(ops, &store, &s);
  ShimFwu_stateInit(&st);
  st.confirmedValid = true;
  st.confirmedCrc = CRC_OLD;
  st.confirmedLength = LEN_OLD;
  expectTrue("no page, page 1 dead: compacted onto page 2",
      ShimFwu_compact(ops, &store, &st));
  ShimFwu_scan(ops, &store, &s);
  expectTrue("page 2 current, the state kept",
      store.page == FWU_STATUS_PAGE2_ADDR && s.confirmedCrc == CRC_OLD);

  /* the old page is erased once the compaction has committed */
  adoptedUnit(&store);
  ShimFwu_scan(ops, &store, &s);
  uint32_t old = store.page;
  expectTrue("compacted", ShimFwu_compact(ops, &store, &s));
  uint8_t hdr[16];
  simRead(old, hdr, sizeof(hdr));
  bool erased = true;
  for (int i = 0; i < 16; i++)
  {
    erased = erased && hdr[i] == 0xFFU;
  }
  expectTrue("the old page is erased", erased);

  /* two pages with the same sequence: page 1 is current (the rule both the
   * boot stage and the firmware read by) */
  adoptedUnit(&store);
  ShimFwu_scan(ops, &store, &s);
  uint32_t seq = store.sequence;
  /* copy page 1 into page 2 as it is */
  memcpy(&simMem[FWU_FLASH_PAGE_SIZE], &simMem[0], FWU_FLASH_PAGE_SIZE);
  memcpy(&simWritten[FWU_FLASH_PAGE_SIZE / FWU_FLASH_WRITE_SIZE],
      &simWritten[0], FWU_FLASH_PAGE_SIZE / FWU_FLASH_WRITE_SIZE);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("equal sequences: page 1",
      store.page == FWU_STATUS_PAGE1_ADDR && store.sequence == seq);

  /* compaction keeps the install that is pending, not the last READY area */
  adoptedUnit(&store);
  ShimFwu_append(ops, &store, FWU_REC_INSTALL, FWU_LOC_AREA2, 0U, 0x99999999UL, LEN_NEW);
  ShimFwu_append(ops, &store, FWU_REC_INSTALL, FWU_LOC_AREA1, 0U, CRC_NEW, LEN_NEW);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("compacted", ShimFwu_compact(ops, &store, &s));
  ShimFwu_scan(ops, &store, &s);
  expectU("the pending install is still area 1's", s.installArea, FWU_LOC_AREA1);
}

static void test_pins_decide(void)
{
  fwu_state_t st;
  fwu_boot_inputs_t in;

  testCase("test_pins_decide");

  /* unfinished backups and emptied areas do not name an image */
  ShimFwu_stateInit(&st);
  st.confirmedValid = true;
  st.confirmedCrc = CRC_OLD;
  st.area[0].status = FWU_AREA_BACKUP_PARTIAL;
  st.area[0].crc = 0x99999999UL;
  in = inputs(true, 0x99999999UL, false);
  expectDecision("an image matching an unfinished backup is adopted",
      ShimFwu_decide(&st, &in), FWU_BOOT_ADOPT_AND_START, FWU_LOC_APP);
  expectU("as a new image (count 1)", ShimFwu_decide(&st, &in).count, 1U);
  st.area[0].status = FWU_AREA_EMPTY;
  expectDecision("an emptied area's old CRC names nothing",
      ShimFwu_decide(&st, &in), FWU_BOOT_ADOPT_AND_START, FWU_LOC_APP);
  expectU("as a new image (count 1)", ShimFwu_decide(&st, &in).count, 1U);
}

static void test_pins_boot_run(void)
{
  fwu_store_t store;
  fwu_state_t s;
  fwu_boot_run_t run;

  testCase("test_pins_boot_run");

  /* a refused install says so with result 3 */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  areaImage[0] = 0x0BADBAD7UL;
  bootOnce(&store, false, 0U);
  ShimFwu_scan(ops, &store, &s);
  expectU("refused install: result 3", s.lastResult, FWU_RESULT_INCOMPLETE);

  /* the already-copied shortcut needs the length too */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  appImage = CRC_NEW;
  appLen = LEN_OLD; /* same CRC, other length: not the download */
  copies = 0;
  bootOnce(&store, false, 0U);
  expectU("a different length is copied", copies, 1);

  /* the start count: cleared by an adopt of a new image and by a trial start,
   * never by an install that ends in the old firmware */
  adoptedUnit(&store);
  appImage = 0x77777777UL;
  runFor(&run, false, 5U);
  ShimFwu_bootRun(ops, &store, &s, &run);
  expectTrue("adopting a new image clears the count", run.zeroFailedStarts);
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  runFor(&run, false, 5U);
  expectU("trial start", ShimFwu_bootRun(ops, &store, &s, &run).action, FWU_BOOT_START_TRIAL);
  expectTrue("a trial start clears the count", run.zeroFailedStarts);
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  copyFaults = 2;
  runFor(&run, false, 3U);
  expectU("install fails, old restored",
      ShimFwu_bootRun(ops, &store, &s, &run).action, FWU_BOOT_START);
  expectFalse("and the count is kept", run.zeroFailedStarts);

  /* no compaction in a start loop (two failed starts in a row), asked for or
   * nearly full, and a request with no page to compact is served */
  adoptedUnit(&store);
  ShimFwu_scan(ops, &store, &s);
  uint32_t seq = store.sequence;
  runFor(&run, false, 2U);
  run.compactRequested = true;
  ShimFwu_bootRun(ops, &store, &s, &run);
  ShimFwu_scan(ops, &store, &s);
  expectU("asked for, in a start loop: no compaction", store.sequence, seq);
  expectFalse("and the request stays", run.compactRequestServed);
  while (store.nextSlot <= FWU_SLOTS_PER_PAGE - FWU_COMPACT_BELOW_FREE)
  {
    ShimFwu_append(ops, &store, FWU_REC_RESULT, FWU_LOC_NONE, 0U, 0U, 0U);
  }
  runFor(&run, false, 2U);
  ShimFwu_bootRun(ops, &store, &s, &run);
  ShimFwu_scan(ops, &store, &s);
  expectU("nearly full, in a start loop: no compaction", store.sequence, seq);
  simReset();
  appImage = 0U;
  ShimFwu_scan(ops, &store, &s);
  runFor(&run, false, 0U);
  run.compactRequested = true;
  ShimFwu_bootRun(ops, &store, &s, &run);
  expectTrue("no page to compact: the request is served", run.compactRequestServed);
  ShimFwu_scan(ops, &store, &s);
  expectU("and nothing is written", store.page, 0U);

  /* the compaction asked for is this reset's one: a record that then will
   * not write blocks the records, it is not compacted past again */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  ShimFwu_scan(ops, &store, &s);
  seq = store.sequence;
  simFailSlot = 7; /* the TRIAL, after the header and the compaction's six records */
  runFor(&run, false, 0U);
  run.compactRequested = true;
  expectU("TRIAL will not write after the compaction: old firmware",
      ShimFwu_bootRun(ops, &store, &s, &run).action, FWU_BOOT_START);
  ShimFwu_scan(ops, &store, &s);
  expectU("one compaction at this reset", store.sequence, seq + 1U);

  /* the threshold: exactly FWU_COMPACT_BELOW_FREE slots left is not nearly
   * full; one fewer is */
  adoptedUnit(&store);
  ShimFwu_scan(ops, &store, &s);
  while (store.nextSlot < FWU_SLOTS_PER_PAGE - FWU_COMPACT_BELOW_FREE)
  {
    ShimFwu_append(ops, &store, FWU_REC_RESULT, FWU_LOC_NONE, 0U, 0U, 0U);
  }
  seq = store.sequence;
  bootOnce(&store, false, 0U);
  ShimFwu_scan(ops, &store, &s);
  expectU("32 slots left: no compaction", store.sequence, seq);
  ShimFwu_append(ops, &store, FWU_REC_RESULT, FWU_LOC_NONE, 0U, 0U, 0U);
  bootOnce(&store, false, 0U);
  ShimFwu_scan(ops, &store, &s);
  expectU("31 left: compacted", store.sequence, seq + 1U);

  /* a pending CONFIRM is written only for the trial image in the app slot,
   * by its CRC's low 16 bits; otherwise it is dropped */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  bootOnce(&store, false, 0U); /* trial start 1 */
  runFor(&run, false, 0U);
  run.pendingRecord = FWU_PENDING_CONFIRM | ((CRC_NEW + 1U) & 0xFFFFU);
  ShimFwu_bootRun(ops, &store, &s, &run);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("another CRC's CONFIRM: not written", s.trialActive);
  expectTrue("and dropped", run.pendingRecordServed);
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  bootOnce(&store, false, 0U); /* trial start 1 */
  appImage = CRC_OLD;          /* the app slot no longer holds it */
  runFor(&run, false, 0U);
  run.pendingRecord = FWU_PENDING_CONFIRM | (CRC_NEW & 0xFFFFU);
  ShimFwu_bootRun(ops, &store, &s, &run);
  ShimFwu_scan(ops, &store, &s);
  expectFalse("the trial image gone from the app slot: not confirmed",
      s.confirmedValid && s.confirmedCrc == CRC_NEW);
  expectU("its trial failed instead", s.lastResult, FWU_RESULT_FAILED);

  /* a TRIAL_FAILED that will not write: the records are blocked and the old
   * firmware restored, not the trial failed again and again until the steps
   * run out */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  bootOnce(&store, false, 0U);
  bootOnce(&store, false, 0U); /* two trial starts */
  blockRecords(&store);
  expectU("TRIAL_FAILED will not write: the old firmware",
      bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectX("restored", appImage, CRC_OLD);

  /* six steps at one reset: a pending RESULT, two failed install copies,
   * the install given up, a failed restore, a restore that works */
  adoptedUnit(&store);
  firmwareDownload(&store, CRC_NEW, true);
  copyFaults = 3;
  runFor(&run, false, 0U);
  run.pendingRecord = FWU_PENDING_RESULT | FWU_RESULT_FAILED;
  expectU("a long reset still ends in a start",
      ShimFwu_bootRun(ops, &store, &s, &run).action, FWU_BOOT_START);
  expectX("the old firmware", appImage, CRC_OLD);
}

static void test_pins_handoff_and_faults(void)
{
  fwu_handoff_t h;

  testCase("test_pins_handoff_and_faults");
  memset(&h, 0, sizeof(h));
  h.failedStarts = 3U;
  ShimFwu_handoffSeal(&h);
  expectTrue("sealed: valid", ShimFwu_handoffValid(&h));
  h.check ^= 1U;
  expectFalse("a wrong check word: invalid", ShimFwu_handoffValid(&h));
  ShimFwu_handoffSeal(&h);
  h.failedStarts = 4U;
  expectFalse("the check covers the start count", ShimFwu_handoffValid(&h));
  expectTrue("the requests are all different",
      FWU_REQUEST_PLAIN_RESET != FWU_REQUEST_ST_BOOTLOADER && FWU_REQUEST_NO_COPY != FWU_REQUEST_ST_BOOTLOADER
          && FWU_REQUEST_NO_COPY != FWU_REQUEST_PLAIN_RESET);

  const uint32_t precise = 1UL << 9;
  const uint32_t bfarValid = 1UL << 15;
  expectTrue("a precise bus error in flash is a read error",
      ShimFwu_isFlashReadBusError(precise | bfarValid, FWU_STATUS_PAGE1_ADDR));
  expectFalse("not without a valid BFAR",
      ShimFwu_isFlashReadBusError(precise, FWU_STATUS_PAGE1_ADDR));
  expectFalse("not outside flash",
      ShimFwu_isFlashReadBusError(precise | bfarValid, 0x20000000UL));
  expectFalse("not past its end",
      ShimFwu_isFlashReadBusError(precise | bfarValid, FWU_FLASH_READ_END));
  expectFalse("not an imprecise one",
      ShimFwu_isFlashReadBusError(bfarValid, FWU_STATUS_PAGE1_ADDR));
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
  test_copy_faults();
  test_copy_cut();
  test_record_slot_unwritable();
  test_records_blocked();
  test_pending_confirm();
  test_outside_flash_beats_install();
  test_compaction_during_trial();
  test_dead_page_one();
  test_two_valid_pages();
  test_dead_second_page();
  test_compaction_header_lies();
  test_records_blocked_cases();
  test_lost_records();
  test_lost_records_during_trial();
  test_lost_record_extra();
  test_one_copy_lost();
  test_write_read_back();
  test_old_format_not_read();
  test_no_copy_reset();
  test_pins_records();
  test_pins_decide();
  test_pins_boot_run();
  test_pins_handoff_and_faults();
  return hostTestReport("fwu");
}

#endif /* SHIMMER_HOST_TEST */
