/*
 * Host-side test for FwUpdate/: the image header and CRC, the update records,
 * and the boot stage's decision (DEV-699, Shimmer3R firmware update, A/B slots).
 *
 * The records live in two flash pages that a power cut can tear at any write.
 * The boot stage that reads them cannot be updated in the field, so every way
 * a write or an erase can be cut short is walked here against a simulated
 * flash, which also refuses to write an entry twice between erases, as the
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

#include "FwUpdate/option1_ab/shimmer_fwu_boot.h"
#include "FwUpdate/option1_ab/shimmer_fwu_handoff.h"
#include "FwUpdate/option1_ab/shimmer_fwu_image.h"
#include "FwUpdate/option1_ab/shimmer_fwu_layout.h"
#include "FwUpdate/option1_ab/shimmer_fwu_records.h"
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
static bool simWritesFail; /* every write reports an error and changes nothing */
static uint32_t simEraseFailAt; /* an erase of this page fails and changes nothing */
static uint32_t simLiesLeft; /* the next writes land but report a failure */
static tear_mode_t simTear = TEAR_ECC;
static uint32_t simOps;

static void simReset(void)
{
  memset(simMem, 0xFF, sizeof(simMem));
  memset(simWritten, 0, sizeof(simWritten));
  memset(simEccBad, 0, sizeof(simEccBad));
  simOpsLeft = -1;
  simPowerOff = false;
  simWritesFail = false;
  simEraseFailAt = 0U;
  simLiesLeft = 0U;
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

  if (simPowerOff || simWritesFail || simWritten[q] || (off % FWU_FLASH_WRITE_SIZE) != 0U)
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
  if (simLiesLeft != 0U)
  {
    simLiesLeft--;
    return false;
  }
  return true;
}

static bool simErase(uint32_t addr)
{
  uint32_t off = addr - SIM_BASE;

  if (simPowerOff || simWritesFail || addr == simEraseFailAt)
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
  if (a->confirmedSlot != b->confirmedSlot || a->trialActive != b->trialActive
      || a->installPending != b->installPending
      || a->lastResult != b->lastResult || a->lastRoute != b->lastRoute)
  {
    return false;
  }
  if ((a->trialActive || a->installPending) && a->pendingRoute != b->pendingRoute)
  {
    return false;
  }
  if (a->trialActive && (a->trialSlot != b->trialSlot || a->attempts != b->attempts))
  {
    return false;
  }
  if (a->installPending && a->installSlot != b->installSlot)
  {
    return false;
  }
  for (int i = 0; i < 2; i++)
  {
    if (a->slot[i].status != b->slot[i].status)
    {
      return false;
    }
    if (a->slot[i].status != FWU_SLOT_EMPTY
        && (a->slot[i].crc != b->slot[i].crc || a->slot[i].length != b->slot[i].length))
    {
      return false;
    }
  }
  return true;
}

typedef struct
{
  fwu_rec_type_t type;
  fwu_slot_t slot;
  uint8_t count;
  uint32_t crc;
  uint32_t len;
} step_t;

#define CRC_OLD \
  0x11111111UL /* the release a unit was flashed with, slot A build */
#define CRC_OLD_B 0x1111111BUL /* the same release, slot B build */
#define CRC_NEW   0x22222222UL /* the next release, slot B build */
#define LEN_OLD   400000UL
#define LEN_NEW   420000UL

/* One whole update, from a unit flashed with the full release hex */
static const step_t updateSteps[] = {
  { FWU_REC_KNOWN, FWU_SLOT_B, 0U, CRC_OLD_B, LEN_OLD },
  { FWU_REC_ADOPT, FWU_SLOT_A, 0U, CRC_OLD, LEN_OLD },
  { FWU_REC_DL_START, FWU_SLOT_B, 0U, CRC_NEW, LEN_NEW },
  { FWU_REC_INSTALL, FWU_SLOT_B, FWU_ROUTE_USB, CRC_NEW, LEN_NEW },
  { FWU_REC_TRIAL, FWU_SLOT_B, FWU_ROUTE_USB, CRC_NEW, LEN_NEW },
  { FWU_REC_ATTEMPT, FWU_SLOT_B, 1U, CRC_NEW, 0U },
  { FWU_REC_CONFIRM, FWU_SLOT_B, 0U, CRC_NEW, LEN_NEW },
};
#define UPDATE_STEPS (sizeof(updateSteps) / sizeof(updateSteps[0]))

static bool appendStep(fwu_store_t *store, const step_t *s)
{
  return ShimFwu_append(ops, store, s->type, s->slot, s->count, s->crc, s->len);
}

static void applyStep(fwu_state_t *state, const step_t *s)
{
  fwu_record_t rec;

  memset(&rec, 0, sizeof(rec));
  rec.type = (uint8_t) s->type;
  rec.format = FWU_RECORD_FORMAT;
  rec.slot = (uint8_t) s->slot;
  rec.count = s->count;
  rec.imageCrc32 = s->crc;
  rec.imageLength = s->len;
  ShimFwu_apply(state, &rec);
}

static void
applyRecord(fwu_state_t *state, fwu_rec_type_t type, fwu_slot_t slot, uint32_t crc, uint32_t len)
{
  step_t s = { type, slot, 0U, crc, len };

  applyStep(state, &s);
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

static void buildImage(uint32_t len, uint32_t linkAddress)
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
  hdr.linkAddress = linkAddress;
  memcpy(&image[FWU_IMAGE_HEADER_OFFSET], &hdr, sizeof(hdr));
}

static void test_image_header(void)
{
  fwu_image_header_t hdr;

  testCase("test_image_header");
  expectU("header is 32 bytes", sizeof(fwu_image_header_t), 32U);
  expectX("magic reads S3RF in memory",
      memcmp("S3RF", &(uint32_t){ FWU_IMAGE_MAGIC }, 4) == 0, 1U);

  buildImage(2048U, FWU_SLOT_B_ADDR);
  memcpy(&hdr, &image[FWU_IMAGE_HEADER_OFFSET], sizeof(hdr));
  expectU("good header",
      ShimFwu_checkHeader(&hdr, FWU_IMAGE_MAX_BYTES, FWU_SLOT_B_ADDR), FWU_HDR_OK);
  expectU("the slot B build is refused for slot A",
      ShimFwu_checkHeader(&hdr, FWU_IMAGE_MAX_BYTES, FWU_SLOT_A_ADDR),
      FWU_HDR_WRONG_LINK_ADDRESS);

  fwu_image_header_t bad = hdr;
  bad.magic ^= 1U;
  expectU("bad magic", ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_SLOT_B_ADDR),
      FWU_HDR_BAD_MAGIC);
  bad = hdr;
  bad.headerVersion = 2U;
  expectU("later header version",
      ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_SLOT_B_ADDR), FWU_HDR_BAD_VERSION);
  bad = hdr;
  bad.productId = 2U;
  expectU("another product", ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_SLOT_B_ADDR),
      FWU_HDR_WRONG_PRODUCT);
  bad = hdr;
  bad.imageLength = FWU_IMAGE_MAX_BYTES + 16U;
  expectU("longer than slot B",
      ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_SLOT_B_ADDR), FWU_HDR_BAD_LENGTH);
  bad.imageLength = 2050U;
  expectU("length not a multiple of 16",
      ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_SLOT_B_ADDR), FWU_HDR_BAD_LENGTH);
  bad.imageLength = FWU_IMAGE_HEADER_OFFSET;
  expectU("shorter than its own header",
      ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_SLOT_B_ADDR), FWU_HDR_BAD_LENGTH);
  bad = hdr;
  bad.linkAddress = 0x08000000UL;
  expectU("linked for the boot stage's address",
      ShimFwu_checkHeader(&bad, FWU_IMAGE_MAX_BYTES, FWU_SLOT_B_ADDR),
      FWU_HDR_WRONG_LINK_ADDRESS);
}

static void test_image_crc_ignores_its_own_field(void)
{
  uint32_t crcField = FWU_IMAGE_HEADER_OFFSET + 16U; /* offsetof(imageCrc32) */
  uint32_t a;
  uint32_t b;

  testCase("test_image_crc_ignores_its_own_field");
  buildImage(2048U, FWU_SLOT_A_ADDR);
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

static void test_layout(void)
{
  testCase("test_layout");
  expectU("record is one flash write", sizeof(fwu_record_t), 16U);
  expectU("page header is one flash write", sizeof(fwu_page_header_t), 16U);
  expectU("type values are fixed: DL_START", FWU_REC_DL_START, 0x01U);
  expectU("type values are fixed: RESULT", FWU_REC_RESULT, 0x0BU);
  expectU("type values are fixed: KNOWN", FWU_REC_KNOWN, 0x0CU);
  expectU("slot values are fixed: A", FWU_SLOT_A, 1U);
  expectU("slot values are fixed: B", FWU_SLOT_B, 2U);
  expectU("two status pages below infomem",
      FWU_STATUS_PAGE2_ADDR + FWU_FLASH_PAGE_SIZE, FWU_INFOMEM_ADDR);
  expectU("slot B ends at the status pages", FWU_SLOT_B_ADDR + FWU_SLOT_B_SIZE,
      FWU_STATUS_PAGE1_ADDR);
  expectU("slot B starts bank 2", FWU_SLOT_B_ADDR, 0x08200000UL);
  expectU("slot A starts after the boot stage", FWU_SLOT_A_ADDR,
      FWU_BOOT_STAGE_ADDR + FWU_BOOT_STAGE_SIZE);
  expectU("slot A ends at bank 1's end", FWU_SLOT_A_ADDR + FWU_SLOT_A_SIZE, 0x08200000UL);
  expectU("the largest image fits both slots", FWU_IMAGE_MAX_BYTES <= FWU_SLOT_A_SIZE, 1U);
  expectU("slot of A's address", ShimFwu_slotAt(FWU_SLOT_A_ADDR), FWU_SLOT_A);
  expectU("slot of B's address", ShimFwu_slotAt(FWU_SLOT_B_ADDR), FWU_SLOT_B);
  expectU("slot of the boot stage's address", ShimFwu_slotAt(0x08000000UL), FWU_SLOT_NONE);
  expectU("the other slot of A", ShimFwu_otherSlot(FWU_SLOT_A), FWU_SLOT_B);
  expectU("the other slot of B", ShimFwu_otherSlot(FWU_SLOT_B), FWU_SLOT_A);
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
  expectU("confirmed is slot B", state.confirmedSlot, FWU_SLOT_B);
  expectX("holding the new image", state.slot[1].crc, CRC_NEW);
  expectU("slot A (the old firmware) is the fallback", state.slot[0].status, FWU_SLOT_FALLBACK);
  expectX("with the old image", state.slot[0].crc, CRC_OLD);
  expectU("result", state.lastResult, FWU_RESULT_SUCCESS);
  expectU("next entry after 7 records", store.nextEntry, FWU_FIRST_RECORD_ENTRY + 2U * 7U);
}

static void test_records_name_images(void)
{
  fwu_state_t s;

  testCase("test_records_name_images");
  ShimFwu_stateInit(&s);
  expectFalse("nothing named with no records", ShimFwu_slotNamed(&s, FWU_SLOT_A, CRC_OLD));
  for (uint32_t i = 0U; i < 2U; i++)
  {
    applyStep(&s, &updateSteps[i]);
  }
  expectTrue("adopted image named", ShimFwu_slotNamed(&s, FWU_SLOT_A, CRC_OLD));
  expectTrue("the other half of the flash named",
      ShimFwu_slotNamed(&s, FWU_SLOT_B, CRC_OLD_B));
  expectFalse("another image in A is not", ShimFwu_slotNamed(&s, FWU_SLOT_A, CRC_NEW));
  expectFalse("a slot's image is not named for the other slot",
      ShimFwu_slotNamed(&s, FWU_SLOT_B, CRC_OLD));

  /* a refused download stays named, so it is never adopted */
  applyRecord(&s, FWU_REC_DL_START, FWU_SLOT_B, CRC_NEW, LEN_NEW);
  applyRecord(&s, FWU_REC_REJECT, FWU_SLOT_B, CRC_NEW, LEN_NEW);
  expectU("rejected", s.slot[1].status, FWU_SLOT_REJECTED);
  expectTrue("and named", ShimFwu_slotNamed(&s, FWU_SLOT_B, CRC_NEW));
  expectU("the confirmed firmware is unchanged", s.confirmedSlot, FWU_SLOT_A);

  /* an outside flash of slot B: the old confirmed slot becomes the fallback,
   * and a download waiting to be tried is dropped */
  ShimFwu_stateInit(&s);
  applyRecord(&s, FWU_REC_ADOPT, FWU_SLOT_A, CRC_OLD, LEN_OLD);
  applyRecord(&s, FWU_REC_INSTALL, FWU_SLOT_B, CRC_NEW, LEN_NEW);
  applyRecord(&s, FWU_REC_ADOPT, FWU_SLOT_A, 0x99999999UL, LEN_OLD);
  expectFalse("install dropped by an adoption", s.installPending);
  expectU("its image rejected", s.slot[1].status, FWU_SLOT_REJECTED);
  applyRecord(&s, FWU_REC_ADOPT, FWU_SLOT_B, 0x88888888UL, LEN_OLD);
  expectU("adopting B makes B confirmed", s.confirmedSlot, FWU_SLOT_B);
  expectU("and A the fallback", s.slot[0].status, FWU_SLOT_FALLBACK);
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
      /* the cut lands on the first copy, so neither is written: the pair is
       * skipped */
      expectU("next write goes after the torn pair", store.nextEntry,
          FWU_FIRST_RECORD_ENTRY + 2U * (k + 1U));

      expectTrue("append after a torn entry", appendStep(&store, &updateSteps[k]));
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
    expectFalse("cut", appendStep(&store, &updateSteps[1]));
    simPowerOn();
    ShimFwu_scan(ops, &store, &state);
    ShimFwu_stateInit(&blank);
    expectTrue("nothing recorded", statesEqual(&state, &blank));
    expectTrue("next append works", appendStep(&store, &updateSteps[1]));
    ShimFwu_scan(ops, &store, &state);
    expectU("adopted", state.confirmedSlot, FWU_SLOT_A);
  }
}

static void test_page_full_refuses(void)
{
  fwu_store_t store;
  fwu_state_t state;

  testCase("test_page_full_refuses");
  simReset();
  ShimFwu_scan(ops, &store, &state);
  /* 255 records, each a pair of entries after the header's two */
  for (uint32_t i = FWU_FIRST_RECORD_ENTRY; i < FWU_ENTRIES_PER_PAGE; i += 2U)
  {
    if (!ShimFwu_append(ops, &store, FWU_REC_RESULT, FWU_SLOT_NONE, FWU_RESULT_NONE, 0U, 0U))
    {
      expectU("no record before the page is full may fail", i, FWU_ENTRIES_PER_PAGE);
    }
  }
  expectFalse("a full page refuses",
      ShimFwu_append(ops, &store, FWU_REC_RESULT, FWU_SLOT_NONE, 0U, 0U, 0U));
  ShimFwu_scan(ops, &store, &state);
  expectU("a full page scans as full", store.nextEntry, FWU_ENTRIES_PER_PAGE);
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
  while (store->nextEntry < FWU_ENTRIES_PER_PAGE - 4U)
  {
    /* names no slot, so changes nothing */
    ShimFwu_append(ops, store, FWU_REC_REJECT, FWU_SLOT_NONE, 0U, 0U, 0U);
  }
  ShimFwu_append(ops, store, FWU_REC_RESULT, FWU_SLOT_NONE, FWU_RESULT_NONE, 0U, 0U);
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
    expectTrue("plenty of room again", store.nextEntry < 16U);
  }

  /* a failed trial keeps its image named and rejected */
  {
    fwu_store_t store;
    fwu_state_t expect;
    fwu_state_t state;

    fillForCompaction(&store, &expect, 6U);
    ShimFwu_append(ops, &store, FWU_REC_TRIAL_FAILED, FWU_SLOT_B, 0U, CRC_NEW, 0U);
    ShimFwu_scan(ops, &store, &expect);
    expectU("failed trial rejected", expect.slot[1].status, FWU_SLOT_REJECTED);
    ShimFwu_compact(ops, &store, &expect);
    ShimFwu_scan(ops, &store, &state);
    expectTrue("failed trial kept", statesEqual(&state, &expect));
  }

  /* a download in progress */
  {
    fwu_store_t store;
    fwu_state_t expect;
    fwu_state_t state;

    fillForCompaction(&store, &expect, 3U);
    expectU("downloading", expect.slot[1].status, FWU_SLOT_DOWNLOADING);
    ShimFwu_compact(ops, &store, &expect);
    ShimFwu_scan(ops, &store, &state);
    expectTrue("download kept", statesEqual(&state, &expect));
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

      fillForCompaction(&store, &expect, 6U);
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
      expectTrue("room again", store.nextEntry < 16U);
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
  ShimFwu_append(ops, &store, (fwu_rec_type_t) 0x40, FWU_SLOT_A, 9U, 1U, 2U);
  ShimFwu_append(ops, &store, (fwu_rec_type_t) 0x09, FWU_SLOT_A, 0U, 1U, 2U);
  appendStep(&store, &updateSteps[1]);
  ShimFwu_scan(ops, &store, &state);
  ShimFwu_stateInit(&expect);
  applyStep(&expect, &updateSteps[0]);
  applyStep(&expect, &updateSteps[1]);
  expectTrue("a record type this layout does not use is skipped",
      statesEqual(&state, &expect));
}

/* ---- boot decision -------------------------------------------------------- */

/* crcA / crcB: the image each slot holds, 0 = nothing valid */
static fwu_boot_inputs_t inputs(uint32_t crcA, uint32_t crcB, bool power)
{
  fwu_boot_inputs_t in;

  memset(&in, 0, sizeof(in));
  in.image[0].valid = crcA != 0U;
  in.image[0].crc = crcA;
  in.image[0].length = LEN_OLD;
  in.image[1].valid = crcB != 0U;
  in.image[1].crc = crcB;
  in.image[1].length = LEN_NEW;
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
expectDecision(const char *what, fwu_boot_decision_t d, fwu_boot_action_t action, fwu_slot_t slot)
{
  expectU(what, d.action, action);
  if (slot != FWU_SLOT_NONE)
  {
    expectU(what, d.slot, slot);
  }
}

static void test_decide(void)
{
  fwu_state_t s;
  fwu_boot_inputs_t in;

  testCase("test_decide");

  /* a unit with no records */
  ShimFwu_stateInit(&s);
  in = inputs(CRC_OLD, 0U, false);
  expectDecision("slot A only: adopt A", ShimFwu_decide(&s, &in),
      FWU_BOOT_ADOPT_AND_START, FWU_SLOT_A);
  in = inputs(CRC_OLD, CRC_OLD_B, false);
  expectDecision("a full flash: keep B as the fallback first",
      ShimFwu_decide(&s, &in), FWU_BOOT_KEEP_AS_FALLBACK, FWU_SLOT_B);
  in = inputs(0U, CRC_OLD_B, false);
  expectDecision("slot B only: adopt B", ShimFwu_decide(&s, &in),
      FWU_BOOT_ADOPT_AND_START, FWU_SLOT_B);
  in = inputs(0U, 0U, true);
  expectDecision("nothing valid, on USB: ST bootloader",
      ShimFwu_decide(&s, &in), FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_SLOT_NONE);
  in = inputs(0U, 0U, false);
  expectDecision("nothing valid, on battery: wait", ShimFwu_decide(&s, &in),
      FWU_BOOT_WAIT_FOR_POWER, FWU_SLOT_NONE);

  /* after the full flash was taken on */
  s = stateAfter(2U);
  in = inputs(CRC_OLD, CRC_OLD_B, false);
  expectDecision("confirmed A: start it", ShimFwu_decide(&s, &in), FWU_BOOT_START, FWU_SLOT_A);
  in.stBootloaderRequested = true;
  expectDecision("0x09 on battery is ignored", ShimFwu_decide(&s, &in),
      FWU_BOOT_START, FWU_SLOT_A);
  in.externalPower = true;
  expectDecision("0x09 with power: ST bootloader", ShimFwu_decide(&s, &in),
      FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_SLOT_NONE);

  in = inputs(0x99999999UL, CRC_OLD_B, false);
  expectDecision("a different image flashed into A from outside: adopt",
      ShimFwu_decide(&s, &in), FWU_BOOT_ADOPT_AND_START, FWU_SLOT_A);
  in = inputs(CRC_OLD, 0x99999999UL, false);
  expectDecision("a different image flashed into B from outside: adopt B",
      ShimFwu_decide(&s, &in), FWU_BOOT_ADOPT_AND_START, FWU_SLOT_B);

  /* boot loop of a confirmed image */
  in = inputs(CRC_OLD, CRC_OLD_B, false);
  in.failedStarts = FWU_BOOT_LOOP_LIMIT;
  expectDecision("boot loop on battery: keep starting", ShimFwu_decide(&s, &in),
      FWU_BOOT_START, FWU_SLOT_A);
  in.externalPower = true;
  expectDecision("boot loop with power: ST bootloader", ShimFwu_decide(&s, &in),
      FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_SLOT_NONE);
  in.failedStarts = FWU_BOOT_LOOP_LIMIT - 1U;
  expectDecision("one start short of the limit: start", ShimFwu_decide(&s, &in),
      FWU_BOOT_START, FWU_SLOT_A);

  /* a download into B, not finished: its image is never adopted */
  s = stateAfter(3U);
  in = inputs(CRC_OLD, CRC_NEW, false);
  expectDecision(
      "a complete image the records name as downloading: not adopted",
      ShimFwu_decide(&s, &in), FWU_BOOT_START, FWU_SLOT_A);

  /* install pending */
  s = stateAfter(4U);
  in = inputs(CRC_OLD, CRC_NEW, false);
  expectDecision("install pending: put B on trial", ShimFwu_decide(&s, &in),
      FWU_BOOT_BEGIN_TRIAL, FWU_SLOT_B);
  in = inputs(CRC_OLD, 0U, false);
  expectDecision("install pending, B damaged: refused", ShimFwu_decide(&s, &in),
      FWU_BOOT_REFUSE_INSTALL, FWU_SLOT_B);
  in = inputs(CRC_OLD, 0x77777777UL, false);
  expectDecision("install pending, B holds another image: refused",
      ShimFwu_decide(&s, &in), FWU_BOOT_REFUSE_INSTALL, FWU_SLOT_B);
  {
    fwu_state_t odd = stateAfter(2U);
    applyRecord(&odd, FWU_REC_INSTALL, FWU_SLOT_A, CRC_OLD, LEN_OLD);
    in = inputs(CRC_OLD, CRC_OLD_B, false);
    expectDecision("install of the confirmed slot itself: refused",
        ShimFwu_decide(&odd, &in), FWU_BOOT_REFUSE_INSTALL, FWU_SLOT_A);
  }

  /* the trial */
  s = stateAfter(5U);
  in = inputs(CRC_OLD, CRC_NEW, false);
  fwu_boot_decision_t d = ShimFwu_decide(&s, &in);
  expectDecision("trial recorded: first start", d, FWU_BOOT_START_TRIAL, FWU_SLOT_B);
  expectU("ATTEMPT 1", d.count, 1U);
  s.attempts = 1U;
  d = ShimFwu_decide(&s, &in);
  expectU("second start", d.action, FWU_BOOT_START_TRIAL);
  expectU("ATTEMPT 2", d.count, 2U);
  expectU("two starts, no more", FWU_TRIAL_MAX_STARTS, 2U);
  s.attempts = FWU_TRIAL_MAX_STARTS;
  expectDecision("after two starts: fail the trial", ShimFwu_decide(&s, &in),
      FWU_BOOT_FAIL_TRIAL, FWU_SLOT_B);
  s.attempts = 0U;
  in = inputs(CRC_OLD, 0U, false);
  expectDecision("trial image damaged: fail the trial", ShimFwu_decide(&s, &in),
      FWU_BOOT_FAIL_TRIAL, FWU_SLOT_B);
  in = inputs(CRC_OLD, CRC_NEW, false);
  in.trialBlocked = true;
  expectDecision("the start could not be recorded: the confirmed firmware runs",
      ShimFwu_decide(&s, &in), FWU_BOOT_START, FWU_SLOT_A);
  in = inputs(CRC_OLD, CRC_NEW, true);
  in.stBootloaderRequested = true;
  expectDecision("0x09 during a trial, with power: ST bootloader",
      ShimFwu_decide(&s, &in), FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_SLOT_NONE);

  /* after a failed trial */
  s = stateAfter(6U);
  applyRecord(&s, FWU_REC_TRIAL_FAILED, FWU_SLOT_B, CRC_NEW, 0U);
  in = inputs(CRC_OLD, CRC_NEW, false);
  expectDecision("failed trial image still in B: start A, never adopt B",
      ShimFwu_decide(&s, &in), FWU_BOOT_START, FWU_SLOT_A);
  expectU("result says failed", s.lastResult, FWU_RESULT_FAILED);

  /* after a good update */
  s = stateAfter(UPDATE_STEPS);
  in = inputs(CRC_OLD, CRC_NEW, false);
  expectDecision("confirmed B: start B", ShimFwu_decide(&s, &in), FWU_BOOT_START, FWU_SLOT_B);
  in = inputs(CRC_OLD, 0U, false);
  expectDecision("B damaged later: fall back to A", ShimFwu_decide(&s, &in),
      FWU_BOOT_ADOPT_AND_START, FWU_SLOT_A);
  in = inputs(0U, 0U, false);
  expectDecision("both damaged, on battery: wait", ShimFwu_decide(&s, &in),
      FWU_BOOT_WAIT_FOR_POWER, FWU_SLOT_NONE);

  /* a download that End refused keeps its image from ever being adopted */
  s = stateAfter(2U);
  applyRecord(&s, FWU_REC_DL_START, FWU_SLOT_B, CRC_NEW, LEN_NEW);
  applyRecord(&s, FWU_REC_REJECT, FWU_SLOT_B, CRC_NEW, LEN_NEW);
  in = inputs(CRC_OLD, CRC_NEW, false);
  expectDecision("a refused download in B: start A", ShimFwu_decide(&s, &in),
      FWU_BOOT_START, FWU_SLOT_A);
}

/* ---- whole updates, as the boot stage would run them -------------------- */

/* The image each slot holds, as its CRC (0 = nothing valid) */
static uint32_t slotImage[2];
static fwu_slot_t running;
/* the route the boot stage gives a new image it adopts: the dock, unless it
 * entered ST's bootloader before this reset */
static uint8_t adoptRoute = FWU_ROUTE_DOCK;

static uint32_t imgOf(fwu_slot_t slot)
{
  return slotImage[(slot == FWU_SLOT_B) ? 1 : 0];
}

static bool bootPower;

static bool bootExternalPower(void)
{
  return bootPower;
}

/* hand-off words the next bootOnce() brings, and what the last one left */
static bool bootCompactRequested;
static uint32_t bootPendingRecord;
static fwu_slot_t bootHealthyTrialSlot; /* the hand-off's healthy trial start */
static fwu_boot_run_t lastRun;

/* One reset of the boot stage: its real loop (ShimFwu_bootRun), on the
 * simulated flash, with the images slotImage[] says each slot holds */
static fwu_boot_action_t bootOnce(fwu_store_t *store, bool power, uint32_t failedStarts)
{
  fwu_state_t s;
  fwu_boot_inputs_t in = inputs(slotImage[0], slotImage[1], power);
  fwu_boot_run_t run;

  memset(&run, 0, sizeof(run));
  bootPower = power;
  run.externalPower = bootExternalPower;
  run.image[0] = in.image[0];
  run.image[1] = in.image[1];
  run.failedStarts = failedStarts;
  run.compactRequested = bootCompactRequested;
  run.pendingRecord = bootPendingRecord;
  run.outsideRoute = adoptRoute;
  run.healthyTrialSlot = bootHealthyTrialSlot;

  fwu_boot_decision_t d = ShimFwu_bootRun(ops, store, &s, &run);
  lastRun = run;
  if (run.compactRequestServed)
  {
    bootCompactRequested = false;
  }
  if (run.pendingRecordServed)
  {
    bootPendingRecord = 0U;
  }
  switch (d.action)
  {
    case FWU_BOOT_START:
    case FWU_BOOT_START_TRIAL:
    case FWU_BOOT_ADOPT_AND_START:
      running = d.slot;
      break;
    default:
      running = FWU_SLOT_NONE;
      break;
  }
  return d.action;
}

/* What the firmware does to download crc into the slot it is not running from */
static void firmwareDownload(fwu_store_t *store, uint32_t crc, bool complete)
{
  fwu_state_t s;

  ShimFwu_scan(ops, store, &s);
  fwu_slot_t dest = ShimFwu_otherSlot(running);
  /* as the session does: no DL_START on record, no download */
  if (!ShimFwu_append(ops, store, FWU_REC_DL_START, dest, 0U, crc, LEN_NEW))
  {
    return;
  }
  slotImage[(dest == FWU_SLOT_B) ? 1 : 0] = complete ? crc : 0U;
  if (complete)
  {
    ShimFwu_append(ops, store, FWU_REC_INSTALL, dest, FWU_ROUTE_USB, crc, LEN_NEW);
  }
}

static void confirmRunning(fwu_store_t *store)
{
  ShimFwu_append(ops, store, FWU_REC_CONFIRM, running, 0U, imgOf(running), LEN_NEW);
}

static void test_whole_updates(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_whole_updates");

  /* a unit flashed with the full release hex, no records */
  simReset();
  slotImage[0] = CRC_OLD;
  slotImage[1] = CRC_OLD_B;
  running = FWU_SLOT_NONE;
  ShimFwu_scan(ops, &store, &s);
  expectU("first boot adopts", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  expectU("slot A", running, FWU_SLOT_A);
  expectU("next boot starts it", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("still slot A", running, FWU_SLOT_A);

  /* a good update, into B */
  firmwareDownload(&store, CRC_NEW, true);
  expectU("the first trial start", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectU("runs from B", running, FWU_SLOT_B);
  confirmRunning(&store);
  expectU("confirmed: plain start", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("from B", running, FWU_SLOT_B);
  ShimFwu_scan(ops, &store, &s);
  expectU("result success", s.lastResult, FWU_RESULT_SUCCESS);
  expectU("A is the fallback", s.slot[0].status, FWU_SLOT_FALLBACK);

  /* a bad update, into A: the image never confirms */
  const uint32_t CRC_BAD = 0x33333333UL;
  firmwareDownload(&store, CRC_BAD, true);
  expectU("trial start 1", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectU("in A", running, FWU_SLOT_A);
  expectU("trial start 2", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectU("then back to the previous firmware", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("in B", running, FWU_SLOT_B);
  ShimFwu_scan(ops, &store, &s);
  expectU("result failed", s.lastResult, FWU_RESULT_FAILED);
  expectU("B still the confirmed firmware", s.confirmedSlot, FWU_SLOT_B);
  expectU("the bad image is rejected", s.slot[0].status, FWU_SLOT_REJECTED);
  expectU("and stays unstarted", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("B again", running, FWU_SLOT_B);

  /* an abandoned download: nothing happens at boot */
  firmwareDownload(&store, 0x44444444UL, false);
  expectU("abandoned download: start as before", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("from B", running, FWU_SLOT_B);

  /* the update after that works, into the slot the abandoned one used */
  firmwareDownload(&store, 0x55555555UL, true);
  expectU("next update tries", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectU("from A", running, FWU_SLOT_A);
  confirmRunning(&store);
  expectU("and confirms", bootOnce(&store, false, 0U), FWU_BOOT_START);

  /* ST's DFU writes the full release hex over a unit with records */
  slotImage[0] = 0x66666666UL;
  slotImage[1] = 0x6666666BUL;
  expectU("a full flash from outside is adopted", bootOnce(&store, false, 0U),
      FWU_BOOT_ADOPT_AND_START);
  expectU("slot A", running, FWU_SLOT_A);
  ShimFwu_scan(ops, &store, &s);
  expectU("slot B kept as its fallback", s.slot[1].status, FWU_SLOT_FALLBACK);
  expectX("with the new release's B build", s.slot[1].crc, 0x6666666BUL);
  expectU("and then a plain start", bootOnce(&store, false, 0U), FWU_BOOT_START);

  /* many updates: the page fills and compacts, and the history survives */
  for (uint32_t n = 0U; n < 120U; n++)
  {
    uint32_t crc = 0x70000000UL + n;
    firmwareDownload(&store, crc, true);
    bootOnce(&store, false, 0U);
    confirmRunning(&store);
    expectU("after many updates: start", bootOnce(&store, false, 0U), FWU_BOOT_START);
  }
  ShimFwu_scan(ops, &store, &s);
  expectX("the last update is the confirmed firmware",
      ShimFwu_slotState(&s, (fwu_slot_t) s.confirmedSlot)->crc, 0x70000000UL + 119U);
  expectX("and the one before is the fallback",
      ShimFwu_slotState(&s, ShimFwu_otherSlot((fwu_slot_t) s.confirmedSlot))->crc,
      0x70000000UL + 118U);
  expectTrue("compaction happened", store.sequence > 1U);
}

/* The debug launches flash the boot stage and one slot's build, and spoil the
 * other slot's vector table, so the unit runs the slot being debugged whatever
 * the records say - including the same build flashed again (named already) */
static void test_debug_flash_one_slot(void)
{
  fwu_store_t store;
  fwu_state_t s;
  const uint32_t A1 = 0x0A000001UL, B1 = 0x0B000001UL, B2 = 0x0B000002UL;

  testCase("test_debug_flash_one_slot");
  simReset();
  running = FWU_SLOT_NONE;
  ShimFwu_scan(ops, &store, &s);

  slotImage[0] = A1;
  slotImage[1] = 0U;
  expectU("slot A launch: adopted", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  expectU("runs A", running, FWU_SLOT_A);

  slotImage[0] = 0U;
  slotImage[1] = B1;
  expectU("slot B launch: adopted", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  expectU("runs B", running, FWU_SLOT_B);

  slotImage[0] = A1;
  slotImage[1] = 0U;
  expectU("slot A launch, same build", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  expectU("runs A again", running, FWU_SLOT_A);

  slotImage[0] = 0U;
  slotImage[1] = B1;
  expectU("slot B launch, same build", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  expectU("runs B again", running, FWU_SLOT_B);
  expectU("and keeps running it", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("B", running, FWU_SLOT_B);

  slotImage[1] = B2;
  expectU("slot B launch, a new build", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  expectU("runs B", running, FWU_SLOT_B);

  /* the combined hex of a build the records already name keeps the confirmed
   * slot: B here, though the hex holds A too */
  slotImage[0] = A1;
  slotImage[1] = B2;
  expectU("combined hex, both named: the confirmed slot",
      bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("B", running, FWU_SLOT_B);
}

/* How the last successful update came, whatever the route: the update
 * commands (USB, Bluetooth), or an image flashed from outside (ST's
 * bootloader, the dock). A failed trial and a fallback leave it alone, and a
 * compaction keeps it. */
static void test_route_reporting(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_route_reporting");
  simReset();
  slotImage[0] = CRC_OLD;
  slotImage[1] = CRC_OLD_B;
  running = FWU_SLOT_NONE;
  ShimFwu_scan(ops, &store, &s);

  /* a unit fresh from the factory: the full release, flashed from outside */
  adoptRoute = FWU_ROUTE_DOCK;
  expectU("first boot adopts", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  ShimFwu_scan(ops, &store, &s);
  expectU("an outside flash is a successful update", s.lastResult, FWU_RESULT_SUCCESS);
  expectU("by the dock (no ST bootloader marker)", s.lastRoute, FWU_ROUTE_DOCK);

  /* an update over USB, confirmed */
  firmwareDownload(&store, CRC_NEW, true);
  ShimFwu_scan(ops, &store, &s);
  expectU("INSTALL carries the route", s.pendingRoute, FWU_ROUTE_USB);
  expectU("not an update yet", s.lastRoute, FWU_ROUTE_DOCK);
  expectU("trial start", bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  ShimFwu_scan(ops, &store, &s);
  expectU("TRIAL carries the route", s.pendingRoute, FWU_ROUTE_USB);
  confirmRunning(&store);
  ShimFwu_scan(ops, &store, &s);
  expectU("confirmed: succeeded", s.lastResult, FWU_RESULT_SUCCESS);
  expectU("over USB", s.lastRoute, FWU_ROUTE_USB);

  /* an update that fails its trial: the route of the last SUCCESS stays */
  firmwareDownload(&store, 0x33333333UL, true);
  bootOnce(&store, false, 0U);
  bootOnce(&store, false, 0U);
  bootOnce(&store, false, 0U);
  ShimFwu_scan(ops, &store, &s);
  expectU("failed, rolled back", s.lastResult, FWU_RESULT_FAILED);
  expectU("last successful update still USB", s.lastRoute, FWU_ROUTE_USB);

  /* a recovery through ST's bootloader: a new image in slot A */
  adoptRoute = FWU_ROUTE_ST_BOOTLOADER;
  slotImage[0] = 0x44444444UL;
  expectU("the new image is adopted", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  ShimFwu_scan(ops, &store, &s);
  expectU("succeeded again", s.lastResult, FWU_RESULT_SUCCESS);
  expectU("through ST's bootloader", s.lastRoute, FWU_ROUTE_ST_BOOTLOADER);

  /* the next boot: no change */
  expectU("plain start", bootOnce(&store, false, 0U), FWU_BOOT_START);
  ShimFwu_scan(ops, &store, &s);
  expectU("still ST's bootloader", s.lastRoute, FWU_ROUTE_ST_BOOTLOADER);

  /* a compaction keeps the route and the result */
  {
    fwu_state_t before = s;
    expectTrue("compaction", ShimFwu_compact(ops, &store, &before));
    ShimFwu_scan(ops, &store, &s);
    expectU("route kept", s.lastRoute, FWU_ROUTE_ST_BOOTLOADER);
    expectU("result kept", s.lastResult, FWU_RESULT_SUCCESS);
  }

  /* a compaction in the middle of a trial keeps the trial's route */
  firmwareDownload(&store, 0x55555555UL, true);
  bootOnce(&store, false, 0U);
  ShimFwu_scan(ops, &store, &s);
  {
    fwu_state_t before = s;
    expectTrue("compaction on trial", ShimFwu_compact(ops, &store, &before));
  }
  confirmRunning(&store);
  ShimFwu_scan(ops, &store, &s);
  expectU("confirmed after compaction", s.lastResult, FWU_RESULT_SUCCESS);
  expectU("route came through compaction", s.lastRoute, FWU_ROUTE_USB);

  /* the fallback adopted when the confirmed image is damaged: not an update */
  adoptRoute = FWU_ROUTE_DOCK;
  slotImage[(running == FWU_SLOT_B) ? 1 : 0] = 0U;
  expectU("fallback adopted", bootOnce(&store, false, 0U), FWU_BOOT_ADOPT_AND_START);
  ShimFwu_scan(ops, &store, &s);
  expectU("a fallback leaves the route", s.lastRoute, FWU_ROUTE_USB);
}

/* When a record cannot be written at this reset, the boot stage writes nothing
 * more and starts the best valid image; it waits or enters ST's bootloader
 * only when nothing valid is left */
static void test_records_blocked(void)
{
  fwu_state_t s;
  fwu_boot_inputs_t in;

  testCase("test_records_blocked");

  /* an install waiting: it would be put on trial, but nothing can be written */
  s = stateAfter(4U); /* KNOWN B, ADOPT A, DL_START B, INSTALL B */
  in = inputs(CRC_OLD, CRC_NEW, false);
  expectDecision("normally: begin the trial", ShimFwu_decide(&s, &in),
      FWU_BOOT_BEGIN_TRIAL, FWU_SLOT_B);
  in.recordsBlocked = true;
  expectDecision("blocked: start the confirmed firmware",
      ShimFwu_decide(&s, &in), FWU_BOOT_START, FWU_SLOT_A);

  /* the confirmed image is damaged: the fallback, without an ADOPT */
  s = stateAfter(2U); /* KNOWN B, ADOPT A */
  in = inputs(0U, CRC_OLD_B, false);
  in.recordsBlocked = true;
  expectDecision("blocked: the fallback", ShimFwu_decide(&s, &in), FWU_BOOT_START, FWU_SLOT_B);

  /* no records at all, a new image: started without adopting it */
  ShimFwu_stateInit(&s);
  in = inputs(CRC_OLD, 0U, false);
  in.recordsBlocked = true;
  expectDecision("blocked: any valid image", ShimFwu_decide(&s, &in),
      FWU_BOOT_START, FWU_SLOT_A);

  /* only a rejected image is left: never started */
  ShimFwu_stateInit(&s);
  {
    fwu_record_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.type = FWU_REC_REJECT;
    rec.format = FWU_RECORD_FORMAT;
    rec.slot = FWU_SLOT_B;
    rec.imageCrc32 = CRC_NEW;
    rec.imageLength = LEN_NEW;
    ShimFwu_apply(&s, &rec);
  }
  in = inputs(0U, CRC_NEW, false);
  in.recordsBlocked = true;
  expectDecision("blocked, only a rejected image: wait",
      ShimFwu_decide(&s, &in), FWU_BOOT_WAIT_FOR_POWER, FWU_SLOT_NONE);
  in.externalPower = true;
  expectDecision("with power: ST's bootloader", ShimFwu_decide(&s, &in),
      FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_SLOT_NONE);

  /* nothing better than a download End never checked: not started */
  s = stateAfter(3U); /* KNOWN B, ADOPT A, DL_START B */
  in = inputs(0U, CRC_NEW, false);
  in.recordsBlocked = true;
  expectDecision("blocked, only an unchecked download: wait",
      ShimFwu_decide(&s, &in), FWU_BOOT_WAIT_FOR_POWER, FWU_SLOT_NONE);
  /* but another image flashed into that slot from outside is */
  in = inputs(0U, CRC_OLD_B, false);
  in.recordsBlocked = true;
  expectDecision("blocked, an outside image in it: started",
      ShimFwu_decide(&s, &in), FWU_BOOT_START, FWU_SLOT_B);

  /* the ST bootloader request still comes first */
  s = stateAfter(2U);
  in = inputs(CRC_OLD, CRC_OLD_B, true);
  in.stBootloaderRequested = true;
  in.recordsBlocked = true;
  expectDecision("request first", ShimFwu_decide(&s, &in),
      FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_SLOT_NONE);
}

/* An outside image is adopted with count 1, a fallback with count 0 */
static void test_adopt_count(void)
{
  fwu_state_t s;
  fwu_boot_inputs_t in;
  fwu_boot_decision_t d;

  testCase("test_adopt_count");
  ShimFwu_stateInit(&s);
  in = inputs(CRC_OLD, 0U, false);
  d = ShimFwu_decide(&s, &in);
  expectU("outside image: adopt", d.action, FWU_BOOT_ADOPT_AND_START);
  expectU("count 1 = a new image", d.count, 1U);

  s = stateAfter(2U); /* KNOWN B, ADOPT A */
  in = inputs(0U, CRC_OLD_B, false);
  d = ShimFwu_decide(&s, &in);
  expectU("damaged confirmed: adopt the fallback", d.action, FWU_BOOT_ADOPT_AND_START);
  expectU("count 0 = not an update", d.count, 0U);
}

/* If the trial's starts cannot be recorded, the trial image never runs: an
 * uncounted trial could never be rolled back */
static void test_trial_start_not_recorded(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_trial_start_not_recorded");
  simReset();
  slotImage[0] = CRC_OLD;
  slotImage[1] = 0U;
  running = FWU_SLOT_NONE;
  ShimFwu_scan(ops, &store, &s);
  bootOnce(&store, false, 0U);
  firmwareDownload(&store, CRC_NEW, true);
  ShimFwu_scan(ops, &store, &s);
  expectTrue("install pending", s.installPending);

  /* the boot stage records the trial, then the flash stops taking writes */
  ShimFwu_append(ops, &store, FWU_REC_TRIAL, FWU_SLOT_B, 0U, CRC_NEW, LEN_NEW);
  simWritesFail = true;
  for (int boot = 0; boot < 5; boot++)
  {
    expectU("every start: the confirmed firmware", bootOnce(&store, false, 0U), FWU_BOOT_START);
    expectU("from A", running, FWU_SLOT_A);
  }
  simWritesFail = false;
  expectU("writes back: the trial gets its first counted start",
      bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectU("from B", running, FWU_SLOT_B);
}

/* A power cut at every flash operation of an update, from the download to
 * the trial: after the cut, booting always ends in the old firmware or the
 * new one, never in nothing */
static void test_update_cut_everywhere(void)
{
  testCase("test_update_cut_everywhere");
  for (int cut = 0; cut < 30; cut++)
  {
    fwu_store_t store;
    fwu_state_t s;

    simReset();
    slotImage[0] = CRC_OLD;
    slotImage[1] = CRC_OLD_B;
    running = FWU_SLOT_NONE;
    ShimFwu_scan(ops, &store, &s);
    bootOnce(&store, false, 0U); /* keep B, adopt A */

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
        (running == FWU_SLOT_A && imgOf(running) == CRC_OLD)
            || (running == FWU_SLOT_B && imgOf(running) == CRC_NEW));
    if (!cutHappened)
    {
      break;
    }
  }
}

/* A new image flashed from outside after the old firmware crash-looped: adopted
 * and started with a clean count, not sent to ST's bootloader (F2) */
static void test_new_image_after_boot_loop(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_new_image_after_boot_loop");
  simReset();
  bootCompactRequested = false;
  bootPendingRecord = 0U;
  /* the dock's mass erase cleared the records; the count stayed */
  slotImage[0] = CRC_NEW;
  slotImage[1] = CRC_OLD_B;
  ShimFwu_scan(ops, &store, &s);
  expectU("a full flash: adopted",
      bootOnce(&store, true, FWU_BOOT_LOOP_LIMIT + 2U), FWU_BOOT_ADOPT_AND_START);
  expectU("slot A", running, FWU_SLOT_A);
  expectTrue("with a clean count", lastRun.zeroFailedStarts);
  expectU("a confirmed image still at the limit: ST's bootloader",
      bootOnce(&store, true, FWU_BOOT_LOOP_LIMIT), FWU_BOOT_ENTER_ST_BOOTLOADER);
  expectU("one more new image into B",
      (slotImage[1] = 0x33333333UL, bootOnce(&store, true, FWU_BOOT_LOOP_LIMIT)),
      FWU_BOOT_ADOPT_AND_START);
  expectU("slot B", running, FWU_SLOT_B);
  expectTrue("with a clean count", lastRun.zeroFailedStarts);
  expectU("a confirmed start keeps its count", bootOnce(&store, false, 3U), FWU_BOOT_START);
  expectFalse("not zeroed", lastRun.zeroFailedStarts);
}

/* KNOWN on the confirmed slot: nothing confirmed until an ADOPT, and a
 * compaction then does not write the kept image back as confirmed (F8) */
static void test_known_on_confirmed_slot(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_known_on_confirmed_slot");
  simReset();
  ShimFwu_scan(ops, &store, &s);
  for (uint32_t i = 0U; i < UPDATE_STEPS; i++)
  {
    appendStep(&store, &updateSteps[i]); /* B confirmed, A the fallback */
  }
  ShimFwu_append(ops, &store, FWU_REC_KNOWN, FWU_SLOT_B, 0U, 0x44444444UL, LEN_NEW);
  ShimFwu_scan(ops, &store, &s);
  expectU("nothing confirmed", s.confirmedSlot, FWU_SLOT_NONE);
  expectTrue("compaction", ShimFwu_compact(ops, &store, &s));
  ShimFwu_scan(ops, &store, &s);
  expectU("still nothing confirmed after it", s.confirmedSlot, FWU_SLOT_NONE);
  expectU("B kept as a fallback", s.slot[1].status, FWU_SLOT_FALLBACK);
}

/* Page 1 that will not erase: the records go to page 2 (F9) */
static void test_page1_faulty(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_page1_faulty");
  simReset();
  simEraseFailAt = FWU_STATUS_PAGE1_ADDR;
  ShimFwu_scan(ops, &store, &s);
  expectTrue("the first record goes in",
      ShimFwu_append(ops, &store, FWU_REC_ADOPT, FWU_SLOT_A, 0U, CRC_OLD, LEN_OLD));
  expectX("on page 2", store.page, FWU_STATUS_PAGE2_ADDR);
  ShimFwu_scan(ops, &store, &s);
  expectU("and reads back", s.confirmedSlot, FWU_SLOT_A);

  simReset();
  simEraseFailAt = FWU_STATUS_PAGE1_ADDR;
  ShimFwu_stateInit(&s);
  store.page = 0U;
  store.sequence = 0U;
  store.nextEntry = 1U;
  applyRecord(&s, FWU_REC_ADOPT, FWU_SLOT_A, CRC_OLD, LEN_OLD);
  expectTrue("a compaction with no valid page", ShimFwu_compact(ops, &store, &s));
  expectX("lands on page 2", store.page, FWU_STATUS_PAGE2_ADDR);
}

/* The compaction request stays until a compaction has worked (F10) */
static void test_compaction_request_kept(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_compaction_request_kept");
  simReset();
  ShimFwu_scan(ops, &store, &s);
  ShimFwu_append(ops, &store, FWU_REC_ADOPT, FWU_SLOT_A, 0U, CRC_OLD, LEN_OLD);
  slotImage[0] = CRC_OLD;
  slotImage[1] = 0U;
  bootPendingRecord = 0U;
  bootCompactRequested = true;
  simEraseFailAt = FWU_STATUS_PAGE2_ADDR; /* the compaction cannot erase its target */
  expectU("starts", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectTrue("the request kept", bootCompactRequested);
  expectU("not in a start loop", bootOnce(&store, false, 2U), FWU_BOOT_START);
  expectTrue("still kept", bootCompactRequested);
  simEraseFailAt = 0U;
  expectU("starts", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectFalse("served once a compaction works", bootCompactRequested);
  expectX("on page 2 now", store.page, FWU_STATUS_PAGE2_ADDR);
}

/* A CONFIRM or RESULT the firmware handed over is written (F11, F12) */
static void test_pending_records(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_pending_records");
  simReset();
  bootCompactRequested = false;
  ShimFwu_scan(ops, &store, &s);
  for (uint32_t i = 0U; i < 6U; i++)
  {
    appendStep(&store, &updateSteps[i]); /* B on trial, one start */
  }
  slotImage[0] = CRC_OLD;
  slotImage[1] = CRC_NEW;
  bootPendingRecord = FWU_PENDING_CONFIRM | (CRC_NEW & 0xFFFFU);
  expectU("the confirmed trial starts as confirmed", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("B", running, FWU_SLOT_B);
  expectU("served", bootPendingRecord, 0U);
  ShimFwu_scan(ops, &store, &s);
  expectU("B confirmed", s.confirmedSlot, FWU_SLOT_B);
  expectU("succeeded", s.lastResult, FWU_RESULT_SUCCESS);

  simReset();
  ShimFwu_scan(ops, &store, &s);
  for (uint32_t i = 0U; i < 6U; i++)
  {
    appendStep(&store, &updateSteps[i]);
  }
  bootPendingRecord = FWU_PENDING_CONFIRM | ((CRC_NEW ^ 1U) & 0xFFFFU);
  expectU("a CONFIRM for another image: the trial goes on",
      bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  expectU("dropped", bootPendingRecord, 0U);

  simReset();
  ShimFwu_scan(ops, &store, &s);
  ShimFwu_append(ops, &store, FWU_REC_ADOPT, FWU_SLOT_A, 0U, CRC_OLD, LEN_OLD);
  slotImage[1] = 0U;
  bootPendingRecord = FWU_PENDING_RESULT | FWU_RESULT_INCOMPLETE;
  expectU("the confirmed A starts", bootOnce(&store, false, 0U), FWU_BOOT_START);
  ShimFwu_scan(ops, &store, &s);
  expectU("RESULT written", s.lastResult, FWU_RESULT_INCOMPLETE);
  expectU("served", bootPendingRecord, 0U);
}

/* Two valid pages: the higher sequence wins; a compaction erases the old one
 * (N4) */
static void test_two_valid_pages(void)
{
  fwu_store_t store;
  fwu_state_t s;
  uint32_t seq;

  testCase("test_two_valid_pages");
  simReset();
  ShimFwu_scan(ops, &store, &s);
  ShimFwu_append(ops, &store, FWU_REC_ADOPT, FWU_SLOT_A, 0U, CRC_OLD, LEN_OLD);
  simEraseFailAt = FWU_STATUS_PAGE1_ADDR; /* the old page is not erased */
  ShimFwu_scan(ops, &store, &s);
  applyRecord(&s, FWU_REC_ADOPT, FWU_SLOT_B, CRC_OLD_B, LEN_OLD);
  expectTrue("compaction onto page 2", ShimFwu_compact(ops, &store, &s));
  simEraseFailAt = 0U;
  ShimFwu_scan(ops, &store, &s);
  expectX("page 2 is current", store.page, FWU_STATUS_PAGE2_ADDR);
  expectU("its records count, not page 1's", s.confirmedSlot, FWU_SLOT_B);
  seq = store.sequence;
  expectTrue("a compaction back onto page 1", ShimFwu_compact(ops, &store, &s));
  expectX("page 1", store.page, FWU_STATUS_PAGE1_ADDR);
  expectU("a higher sequence", store.sequence, seq + 1U);
  uint8_t hdr[16];
  simRead(FWU_STATUS_PAGE2_ADDR, hdr, sizeof(hdr));
  bool erased = true;
  for (int i = 0; i < 16; i++)
  {
    erased = erased && hdr[i] == 0xFFU;
  }
  expectTrue("the old page erased", erased);
}

/* The record last appended becomes unreadable: both of its copies fail the
 * error check (one copy alone loses nothing) */
static void loseLastRecord(const fwu_store_t *store)
{
  uint32_t addr = store->page + (uint32_t) (store->nextEntry - 2U) * FWU_FLASH_WRITE_SIZE;

  simEccBad[(addr - SIM_BASE) / FWU_FLASH_WRITE_SIZE] = true;
  simEccBad[(addr - SIM_BASE) / FWU_FLASH_WRITE_SIZE + 1U] = true;
}

/* One unreadable TRIAL or CONFIRM must not stop good firmware starting
 * (review of the last fixes, finding 1) */
static void test_lost_record(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_lost_record");
  bootCompactRequested = false;
  bootPendingRecord = 0U;

  /* CONFIRM lost, then a later Start erased slot A: the download into A
   * proves B was confirmed */
  simReset();
  ShimFwu_scan(ops, &store, &s);
  for (uint32_t i = 0U; i < UPDATE_STEPS; i++)
  {
    appendStep(&store, &updateSteps[i]);
  }
  loseLastRecord(&store); /* the CONFIRM */
  ShimFwu_append(ops, &store, FWU_REC_DL_START, FWU_SLOT_A, 0U, 0x55555555UL, LEN_OLD);
  slotImage[0] = 0U; /* page 0 erased by Start */
  slotImage[1] = CRC_NEW;
  expectU("B starts", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("B", running, FWU_SLOT_B);
  ShimFwu_scan(ops, &store, &s);
  expectU("B confirmed", s.confirmedSlot, FWU_SLOT_B);

  /* TRIAL lost: the CONFIRM names the slot and the image */
  simReset();
  ShimFwu_scan(ops, &store, &s);
  for (uint32_t i = 0U; i < UPDATE_STEPS; i++)
  {
    appendStep(&store, &updateSteps[i]);
    if (updateSteps[i].type == FWU_REC_TRIAL)
    {
      loseLastRecord(&store);
    }
  }
  slotImage[0] = CRC_OLD;
  slotImage[1] = CRC_NEW;
  expectU("B starts", bootOnce(&store, false, 0U), FWU_BOOT_START);
  expectU("B, not a new trial or A", running, FWU_SLOT_B);

  /* CONFIRM lost after the last trial start, and A damaged: the rejected but
   * valid B is started rather than nothing */
  simReset();
  ShimFwu_scan(ops, &store, &s);
  for (uint32_t i = 0U; i < 6U; i++)
  {
    appendStep(&store, &updateSteps[i]);
  }
  ShimFwu_append(ops, &store, FWU_REC_ATTEMPT, FWU_SLOT_B, 2U, CRC_NEW, 0U);
  ShimFwu_append(ops, &store, FWU_REC_CONFIRM, FWU_SLOT_B, 0U, CRC_NEW, LEN_NEW);
  loseLastRecord(&store);
  slotImage[0] = 0U;
  slotImage[1] = CRC_NEW;
  expectU("on battery: B adopted as a last resort", bootOnce(&store, false, 0U),
      FWU_BOOT_ADOPT_AND_START);
  expectU("B", running, FWU_SLOT_B);
  expectU("but not past the start limit with power",
      bootOnce(&store, true, FWU_BOOT_LOOP_LIMIT), FWU_BOOT_ENTER_ST_BOOTLOADER);

  /* CONFIRM lost after the last trial start, A still good: without the
   * hand-off's word it can only be rolled back; with it (the trial start
   * reached the healthy point) it is confirmed */
  for (int healthy = 0; healthy < 2; healthy++)
  {
    simReset();
    ShimFwu_scan(ops, &store, &s);
    for (uint32_t i = 0U; i < 6U; i++)
    {
      appendStep(&store, &updateSteps[i]);
    }
    ShimFwu_append(ops, &store, FWU_REC_ATTEMPT, FWU_SLOT_B, 2U, CRC_NEW, 0U);
    ShimFwu_append(ops, &store, FWU_REC_CONFIRM, FWU_SLOT_B, 0U, CRC_NEW, LEN_NEW);
    loseLastRecord(&store);
    slotImage[0] = CRC_OLD;
    slotImage[1] = CRC_NEW;
    bootHealthyTrialSlot = healthy ? FWU_SLOT_B : FWU_SLOT_NONE;
    (void) bootOnce(&store, false, 0U);
    ShimFwu_scan(ops, &store, &s);
    if (healthy)
    {
      expectU("healthy start known: B runs", running, FWU_SLOT_B);
      expectU("and is confirmed", s.confirmedSlot, FWU_SLOT_B);
      expectU("as a success", s.lastResult, FWU_RESULT_SUCCESS);
    }
    else
    {
      expectU("not known: rolled back to A", running, FWU_SLOT_A);
    }
  }
  bootHealthyTrialSlot = FWU_SLOT_NONE;

  /* the word alone never confirms a trial that has not started */
  simReset();
  ShimFwu_scan(ops, &store, &s);
  for (uint32_t i = 0U; i < 5U; i++)
  {
    appendStep(&store, &updateSteps[i]); /* TRIAL, no ATTEMPT yet */
  }
  bootHealthyTrialSlot = FWU_SLOT_B;
  expectU("a trial with no start is started, not confirmed",
      bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  bootHealthyTrialSlot = FWU_SLOT_NONE;
}

/* Is there a record of this type on the current page? */
static bool pageHasRecord(const fwu_store_t *store, fwu_rec_type_t type)
{
  for (uint16_t e = 1U; e < store->nextEntry; e++)
  {
    if (simMem[store->page - SIM_BASE + (uint32_t) e * FWU_FLASH_WRITE_SIZE] == (uint8_t) type)
    {
      return true;
    }
  }
  return false;
}

/* Each condition of the lost-record fixes, so none can be undone unnoticed
 * (review, final batch B4) */
static void test_lost_record_conditions(void)
{
  fwu_store_t store;
  fwu_state_t s;

  testCase("test_lost_record_conditions");
  bootCompactRequested = false;
  bootPendingRecord = 0U;

  /* the healthy-start word with another image (or none) in that slot: not
   * confirmed */
  for (int img = 0; img < 2; img++)
  {
    simReset();
    ShimFwu_scan(ops, &store, &s);
    for (uint32_t i = 0U; i < 6U; i++)
    {
      appendStep(&store, &updateSteps[i]); /* B on trial, one start */
    }
    slotImage[0] = CRC_OLD;
    slotImage[1] = (img == 0) ? 0x66666666UL : 0U;
    bootHealthyTrialSlot = FWU_SLOT_B;
    (void) bootOnce(&store, false, 0U);
    ShimFwu_scan(ops, &store, &s);
    /* the trial's image (CRC_NEW) is never the one confirmed; another valid
     * image there is adopted as one flashed from outside, by design */
    expectFalse(img == 0 ? "another image in B: the trial not confirmed" :
                           "no image in B: the trial not confirmed",
        s.confirmedSlot == FWU_SLOT_B && s.slot[1].crc == CRC_NEW);
    expectU("and no trial left on", s.trialActive, false);
    expectFalse("no CONFIRM written for an image not in the slot",
        pageHasRecord(&store, FWU_REC_CONFIRM));
  }

  /* the word naming the other slot: the trial is started, not confirmed */
  simReset();
  ShimFwu_scan(ops, &store, &s);
  for (uint32_t i = 0U; i < 6U; i++)
  {
    appendStep(&store, &updateSteps[i]);
  }
  slotImage[0] = CRC_OLD;
  slotImage[1] = CRC_NEW;
  bootHealthyTrialSlot = FWU_SLOT_A;
  expectU("the word names A, the trial is B: started again",
      bootOnce(&store, false, 0U), FWU_BOOT_START_TRIAL);
  bootHealthyTrialSlot = FWU_SLOT_NONE;

  /* the last resort never starts a download End did not check */
  simReset();
  ShimFwu_scan(ops, &store, &s);
  for (uint32_t i = 0U; i < 3U; i++)
  {
    appendStep(&store, &updateSteps[i]); /* B downloading */
  }
  slotImage[0] = 0U;
  slotImage[1] = CRC_NEW;
  expectU("only a downloading image in B: not started, waits",
      bootOnce(&store, false, 0U), FWU_BOOT_WAIT_FOR_POWER);

  /* a DL_START into the trial's own slot does not confirm the trial */
  ShimFwu_stateInit(&s);
  for (uint32_t i = 0U; i < 6U; i++)
  {
    applyStep(&s, &updateSteps[i]);
  }
  applyRecord(&s, FWU_REC_DL_START, FWU_SLOT_B, 0x77777777UL, LEN_NEW);
  expectU("A still the confirmed slot", s.confirmedSlot, FWU_SLOT_A);

  /* a CONFIRM for another image while a trial is on record is ignored */
  ShimFwu_stateInit(&s);
  for (uint32_t i = 0U; i < 6U; i++)
  {
    applyStep(&s, &updateSteps[i]);
  }
  applyRecord(&s, FWU_REC_CONFIRM, FWU_SLOT_B, 0x88888888UL, LEN_NEW);
  expectTrue("the trial still on", s.trialActive);
  expectU("A still confirmed", s.confirmedSlot, FWU_SLOT_A);
}

/* Every record and the page header are stored twice, side by side: one copy
 * damaged or torn loses nothing (the record design of 23 December 2026) */
static void test_record_pairs(void)
{
  fwu_store_t store;
  fwu_state_t state;
  fwu_state_t expect;

  testCase("test_record_pairs");

  /* either copy of every record, and of the header, unreadable */
  for (uint32_t copy = 0U; copy < 2U; copy++)
  {
    simReset();
    ShimFwu_scan(ops, &store, &state);
    ShimFwu_stateInit(&expect);
    for (uint32_t i = 0U; i < UPDATE_STEPS; i++)
    {
      appendStep(&store, &updateSteps[i]);
      applyStep(&expect, &updateSteps[i]);
    }
    uint32_t page = store.page, next = store.nextEntry;
    for (uint32_t e = copy; e < next; e += 2U)
    {
      simEccBad[(page + e * FWU_FLASH_WRITE_SIZE - SIM_BASE) / FWU_FLASH_WRITE_SIZE] = true;
    }
    ShimFwu_scan(ops, &store, &state);
    expectU(copy ? "second copies lost: the page stands" : "first copies lost: the page stands",
        store.page, page);
    expectTrue("every record stands", statesEqual(&state, &expect));
    expectU("and the next record goes after them", store.nextEntry, next);
  }

  /* a power cut between the two writes: the first copy carries the record */
  simReset();
  ShimFwu_scan(ops, &store, &state);
  ShimFwu_stateInit(&expect);
  appendStep(&store, &updateSteps[0]);
  applyStep(&expect, &updateSteps[0]);
  simOpsLeft = 1; /* the second copy's write is cut */
  expectTrue("cut after the first copy: written", appendStep(&store, &updateSteps[1]));
  applyStep(&expect, &updateSteps[1]);
  simPowerOn();
  ShimFwu_scan(ops, &store, &state);
  expectTrue("and it replays", statesEqual(&state, &expect));
  expectU("after two pairs", store.nextEntry, FWU_FIRST_RECORD_ENTRY + 4U);

  /* both copies land but the flash reports a failure: what reads back counts */
  simReset();
  ShimFwu_scan(ops, &store, &state);
  ShimFwu_stateInit(&expect);
  appendStep(&store, &updateSteps[0]);
  applyStep(&expect, &updateSteps[0]);
  simLiesLeft = 2U;
  expectTrue("both writes report failure, both read back: written",
      appendStep(&store, &updateSteps[1]));
  applyStep(&expect, &updateSteps[1]);
  ShimFwu_scan(ops, &store, &state);
  expectTrue("and it replays", statesEqual(&state, &expect));

  /* a pair that will not program at all stays where it is: the reader stops
   * at a blank pair, so nothing may be written past it */
  simReset();
  ShimFwu_scan(ops, &store, &state);
  appendStep(&store, &updateSteps[0]);
  uint32_t q = (store.page + (uint32_t) store.nextEntry * FWU_FLASH_WRITE_SIZE - SIM_BASE)
      / FWU_FLASH_WRITE_SIZE;
  simWritten[q] = true;
  simWritten[q + 1U] = true;
  expectFalse("a pair that will not program", appendStep(&store, &updateSteps[1]));
  expectU("is not stepped over", store.nextEntry, FWU_FIRST_RECORD_ENTRY + 2U);
  ShimFwu_scan(ops, &store, &state);
  expectU("the reader stops there too", store.nextEntry, FWU_FIRST_RECORD_ENTRY + 2U);

  /* a page of format 1 (development builds before the pairs) reads as no
   * records, so the firmware found is adopted */
  simReset();
  {
    fwu_page_header_t hdr;
    hdr.magic = FWU_PAGE_MAGIC;
    hdr.format = 1U;
    hdr.reserved = 0xFFFFU;
    hdr.sequence = 1U;
    hdr.headerCrc32 = ShimFwu_crc32(0U, (const uint8_t *) &hdr, 12U);
    simWrite16(FWU_STATUS_PAGE1_ADDR, &hdr);
    fwu_record_t r;
    r.type = FWU_REC_ADOPT;
    r.format = 1U;
    r.slot = FWU_SLOT_A;
    r.count = 0U;
    r.imageCrc32 = CRC_OLD;
    r.imageLength = LEN_OLD;
    r.recordCrc32 = ShimFwu_crc32(0U, (const uint8_t *) &r, 12U);
    simWrite16(FWU_STATUS_PAGE1_ADDR + FWU_FLASH_WRITE_SIZE, &r);
  }
  ShimFwu_scan(ops, &store, &state);
  expectU("a format 1 page is not current", store.page, 0U);
  expectU("no record read", state.confirmedSlot, FWU_SLOT_NONE);
}

int main(void)
{
  hostTestSilenceUnused();
  test_crc32_reference();
  test_image_header();
  test_image_crc_ignores_its_own_field();
  test_layout();
  test_blank_flash();
  test_update_replays();
  test_record_pairs();
  test_records_name_images();
  test_torn_record_write();
  test_first_page_creation_cut();
  test_page_full_refuses();
  test_compaction();
  test_compaction_cut_everywhere();
  test_unknown_type_skipped();
  test_decide();
  test_whole_updates();
  test_debug_flash_one_slot();
  test_route_reporting();
  test_records_blocked();
  test_adopt_count();
  test_trial_start_not_recorded();
  test_update_cut_everywhere();
  test_new_image_after_boot_loop();
  test_known_on_confirmed_slot();
  test_page1_faulty();
  test_compaction_request_kept();
  test_pending_records();
  test_two_valid_pages();
  test_lost_record();
  test_lost_record_conditions();
  return hostTestReport("fwu");
}

#endif /* SHIMMER_HOST_TEST */
