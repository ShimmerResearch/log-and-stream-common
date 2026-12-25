/*
 * Host-side test for FwUpdate/shimmer_fwu_session.c: the firmware's side of a
 * Shimmer3R update (DEV-699, A/B slots). A whole 4 MB flash is simulated, with
 * the STM32U5's rules (a 16-byte write once between erases, 8 KB pages), and
 * real images with stamped headers are updated through every command, every
 * refusal, and the boot stage's trial and confirm.
 *
 * WHY THE GUARD BELOW - do not remove it. Both firmware projects compile every
 * .c file in this repository, and this file defines main(). Only the host-test
 * build passes -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "FwUpdate/option1_ab/shimmer_fwu_boot.h"
#include "FwUpdate/option1_ab/shimmer_fwu_handoff.h"
#include "FwUpdate/option1_ab/shimmer_fwu_image.h"
#include "FwUpdate/option1_ab/shimmer_fwu_layout.h"
#include "FwUpdate/option1_ab/shimmer_fwu_records.h"
#include "FwUpdate/option1_ab/shimmer_fwu_session.h"
#include "host_test.h"

/* ---- simulated flash ----------------------------------------------------- */

#define FLASH_BASE_ADDR 0x08000000UL
#define FLASH_BYTES     0x00400000UL

static uint8_t *mem;
static uint8_t *written; /* per 16-byte write unit */
static uint32_t writes;
static uint32_t erases;
static uint32_t failWriteOnceAt; /* a write here fails once, leaving it erased */
static uint32_t lieWriteOnceAt;  /* a write here, and the next entry's, land but
                                  * report a failure, once (both copies of a  record)  */
static uint32_t failEraseAt;     /* an erase of this page fails */

static bool inFlash(uint32_t addr, uint32_t len)
{
  return addr >= FLASH_BASE_ADDR && addr + len <= FLASH_BASE_ADDR + FLASH_BYTES;
}

static bool simRead(uint32_t addr, void *dst, uint32_t len)
{
  if (!inFlash(addr, len))
  {
    return false;
  }
  memcpy(dst, &mem[addr - FLASH_BASE_ADDR], len);
  return true;
}

static bool simWrite16(uint32_t addr, const void *src)
{
  uint32_t off = addr - FLASH_BASE_ADDR;

  if (!inFlash(addr, 16U) || (off % 16U) != 0U || written[off / 16U])
  {
    return false;
  }
  if (addr == failWriteOnceAt)
  {
    failWriteOnceAt = 0U;
    return false;
  }
  written[off / 16U] = 1U;
  memcpy(&mem[off], src, 16U);
  writes++;
  if (lieWriteOnceAt != 0U && addr == lieWriteOnceAt)
  {
    static int lies;
    /* this entry, then the next one (the record's second copy) */
    lieWriteOnceAt = (++lies < 2) ? addr + 16U : 0U;
    lies = (lieWriteOnceAt == 0U) ? 0 : lies;
    return false;
  }
  return true;
}

static bool simErase(uint32_t addr)
{
  uint32_t off = addr - FLASH_BASE_ADDR;

  if (!inFlash(addr, FWU_FLASH_PAGE_SIZE) || (off % FWU_FLASH_PAGE_SIZE) != 0U || addr == failEraseAt)
  {
    return false;
  }
  erases++;
  memset(&mem[off], 0xFF, FWU_FLASH_PAGE_SIZE);
  memset(&written[off / 16U], 0, FWU_FLASH_PAGE_SIZE / 16U);
  return true;
}

static const fwu_flash_ops_t flashOps = { simRead, simWrite16, simErase };

/* ---- simulated platform ----------------------------------------------------- */

static bool sensing;
static bool externalPower;
static uint16_t batteryMv = 4000U;
static int resets;
static fwu_slot_t here = FWU_SLOT_A;

static bool platIsSensing(void)
{
  return sensing;
}

static bool platExternalPower(void)
{
  return externalPower;
}

static uint16_t platBatteryMv(void)
{
  return batteryMv;
}

static void platReset(void)
{
  resets++;
}

static fwu_slot_t platRunningSlot(void)
{
  return here;
}

static int compactRequests;
static uint32_t keptRecord; /* the last record handed to the boot stage */
static int restarts;        /* restarts asked for, so the boot stage compacts */

static void platRecordWriteFailed(void)
{
  compactRequests++;
}

static void platKeepRecord(uint32_t pendingRecord)
{
  keptRecord = pendingRecord;
}

static void platRestartForRecords(void)
{
  restarts++;
}

static bool usbDriveIdle = true; /* the host has left the USB drive alone */

static bool platUsbDriveIdle(void)
{
  return usbDriveIdle;
}

static bool dockHasCard = false; /* the dock has the SD card */

static bool platDockHasCard(void)
{
  return dockHasCard;
}

static const fwu_session_platform_t platform = {
  &flashOps,
  platIsSensing,
  platExternalPower,
  platBatteryMv,
  platReset,
  platRunningSlot,
  platRecordWriteFailed,
  platKeepRecord,
  platRestartForRecords,
  platUsbDriveIdle,
  platDockHasCard,
};

/* ---- images ----------------------------------------------------------------- */

#define IMG_LEN 40000U /* a multiple of 16, a few pages */

static uint8_t imgOld[IMG_LEN];  /* v1.01.032, slot A build: on the unit */
static uint8_t imgNew[IMG_LEN];  /* v1.01.033, slot B build: the update */
static uint8_t imgNewA[IMG_LEN]; /* v1.01.033, slot A build */

static uint32_t
makeImage(uint8_t *img, uint16_t maj, uint8_t min, uint8_t pat, uint8_t seed, uint32_t linkAddress)
{
  fwu_image_header_t hdr;

  for (uint32_t i = 0U; i < IMG_LEN; i++)
  {
    img[i] = (uint8_t) (i * 31U + seed);
  }
  memset(&hdr, 0xFF, sizeof(hdr));
  hdr.magic = FWU_IMAGE_MAGIC;
  hdr.headerVersion = FWU_IMAGE_HEADER_VER;
  hdr.productId = FWU_PRODUCT_SHIMMER3R;
  hdr.verMajor = maj;
  hdr.verMinor = min;
  hdr.verPatch = pat;
  hdr.imageLength = IMG_LEN;
  hdr.linkAddress = linkAddress;
  memcpy(&img[FWU_IMAGE_HEADER_OFFSET], &hdr, sizeof(hdr));
  uint32_t crc = ShimFwu_imageCrc(img, IMG_LEN);
  memcpy(&img[FWU_IMAGE_HEADER_OFFSET + 16U], &crc, 4U);
  return crc;
}

static void putImage(uint32_t addr, const uint8_t *img)
{
  for (uint32_t off = 0U; off < IMG_LEN; off += FWU_FLASH_PAGE_SIZE)
  {
    simErase(addr + off);
  }
  for (uint32_t off = 0U; off < IMG_LEN; off += 16U)
  {
    simWrite16(addr + off, &img[off]);
  }
}

static uint32_t crcOld;
static uint32_t crcNew;
static uint32_t crcNewA;

/* A unit with the old firmware in slot A, adopted by the boot stage, and a
 * boot stage version marker */
static void freshUnit(void)
{
  fwu_store_t store;
  fwu_state_t st;
  uint32_t marker[2] = { FWU_BOOT_VERSION_MAGIC, 7U };

  memset(mem, 0xFF, FLASH_BYTES);
  memset(written, 0, FLASH_BYTES / 16U);
  memcpy(&mem[FWU_BOOT_VERSION_ADDR - FLASH_BASE_ADDR], marker, sizeof(marker));
  crcOld = makeImage(imgOld, 1U, 1U, 32U, 1U, FWU_SLOT_A_ADDR);
  crcNew = makeImage(imgNew, 1U, 1U, 33U, 2U, FWU_SLOT_B_ADDR);
  crcNewA = makeImage(imgNewA, 1U, 1U, 33U, 3U, FWU_SLOT_A_ADDR);
  putImage(FWU_SLOT_A_ADDR, imgOld);
  ShimFwu_scan(&flashOps, &store, &st);
  ShimFwu_append(&flashOps, &store, FWU_REC_ADOPT, FWU_SLOT_A, 0U, crcOld, IMG_LEN);

  here = FWU_SLOT_A;
  sensing = false;
  externalPower = false;
  batteryMv = 4000U;
  resets = 0;
  compactRequests = 0;
  keptRecord = 0U;
  restarts = 0;
  failWriteOnceAt = 0U;
  lieWriteOnceAt = 0U;
  failEraseAt = 0U;
  usbDriveIdle = true;
  dockHasCard = false;
  ShimFwu_sessionInit(&platform);
}

/* The next record entry reads as erased but will not program (a torn write) */
static void jamNextEntry(void)
{
  fwu_store_t store;
  fwu_state_t st;

  ShimFwu_scan(&flashOps, &store, &st);
  /* both copies of the next record: one alone would still be written */
  written[(store.page + (uint32_t) store.nextEntry * 16U - FLASH_BASE_ADDR) / 16U] = 1U;
  written[(store.page + (uint32_t) store.nextEntry * 16U - FLASH_BASE_ADDR) / 16U + 1U] = 1U;
}

/* Status byte n */
static uint8_t statusByte(uint32_t n)
{
  uint8_t st[FWU_STATUS_REPLY_LEN];
  ShimFwu_sessionStatus(st);
  return st[n];
}

static void
startArgs(uint8_t *a, uint32_t len, uint16_t maj, uint8_t min, uint8_t pat, uint32_t crc, uint8_t flags)
{
  memcpy(&a[0], &len, 4U);
  a[4] = (uint8_t) maj;
  a[5] = (uint8_t) (maj >> 8);
  a[6] = min;
  a[7] = pat;
  memcpy(&a[8], &crc, 4U);
  a[12] = flags;
}

static fwu_result_code_t startWith(fwu_link_t link, uint32_t crc)
{
  uint8_t a[FWU_START_ARGS_LEN];
  startArgs(a, IMG_LEN, 1U, 1U, 33U, crc, 0U);
  return ShimFwu_sessionStart(link, a);
}

static fwu_result_code_t startNew(fwu_link_t link)
{
  return startWith(link, crcNew);
}

static fwu_result_code_t
sendBlock(fwu_link_t link, const uint8_t *img, uint32_t offset, uint32_t n)
{
  uint8_t args[FWU_DATA_HEADER_LEN + 112U];
  memcpy(args, &offset, 4U);
  memcpy(&args[4], &img[offset], n);
  return ShimFwu_sessionData(link, args, (uint16_t) (4U + n));
}

static fwu_result_code_t sendBlocks(fwu_link_t link, const uint8_t *img)
{
  fwu_result_code_t r = FWU_OK;

  for (uint32_t off = 0U; off < IMG_LEN && r == FWU_OK; off += 112U)
  {
    uint32_t n = (IMG_LEN - off < 112U) ? IMG_LEN - off : 112U;
    r = sendBlock(link, img, off, n);
  }
  return r;
}

/* Start, every block, End */
static fwu_result_code_t sendWholeAs(fwu_link_t link, const uint8_t *img, uint32_t crc)
{
  fwu_result_code_t r = startWith(link, crc);
  if (r != FWU_OK)
  {
    return r;
  }
  r = sendBlocks(link, img);
  if (r != FWU_OK)
  {
    return r;
  }
  return ShimFwu_sessionEnd(link);
}

static fwu_result_code_t sendWhole(fwu_link_t link, const uint8_t *img)
{
  return sendWholeAs(link, img, crcNew);
}

static void readState(fwu_state_t *st)
{
  fwu_store_t store;
  ShimFwu_scan(&flashOps, &store, st);
}

static fwu_boot_inputs_t bootInputs(void)
{
  fwu_boot_inputs_t in;
  fwu_image_header_t hdr;

  memset(&in, 0, sizeof(in));
  for (int i = 0; i < 2; i++)
  {
    uint32_t base = (i == 0) ? FWU_SLOT_A_ADDR : FWU_SLOT_B_ADDR;
    simRead(base + FWU_IMAGE_HEADER_OFFSET, &hdr, sizeof(hdr));
    if (ShimFwu_checkHeader(&hdr, FWU_IMAGE_MAX_BYTES, base) == FWU_HDR_OK
        && ShimFwu_imageCrc(&mem[base - FLASH_BASE_ADDR], hdr.imageLength) == hdr.imageCrc32)
    {
      in.image[i].valid = true;
      in.image[i].crc = hdr.imageCrc32;
      in.image[i].length = hdr.imageLength;
    }
  }
  return in;
}

/* The boot stage, after the reset: put the new image on trial and start it */
static void bootStageTrial(void)
{
  fwu_store_t store;
  fwu_state_t st;
  fwu_boot_inputs_t in = bootInputs();

  ShimFwu_scan(&flashOps, &store, &st);
  fwu_boot_decision_t d = ShimFwu_decide(&st, &in);
  expectU("boot stage begins the trial", d.action, FWU_BOOT_BEGIN_TRIAL);
  const fwu_slot_state_t *s = ShimFwu_slotState(&st, d.slot);
  ShimFwu_append(&flashOps, &store, FWU_REC_TRIAL, d.slot, st.pendingRoute,
      s->crc, s->length);
  ShimFwu_scan(&flashOps, &store, &st);
  d = ShimFwu_decide(&st, &in);
  expectU("and starts it", d.action, FWU_BOOT_START_TRIAL);
  ShimFwu_append(&flashOps, &store, FWU_REC_ATTEMPT, d.slot, d.count, s->crc, 0U);
  here = d.slot;
}

/* ---- tests -------------------------------------------------------------------- */

static void test_battery_curve(void)
{
  testCase("test_battery_curve");
  /* the Java driver's battPercentageToBattVoltage(40) = 3.795 V */
  expectU("40 % = 3795 mV", ShimFwu_batteryPercentToMv(40U), 3795U);
  expectU("0 % = 3300 mV", ShimFwu_batteryPercentToMv(0U), 3300U);
  expectTrue("rises with charge",
      ShimFwu_batteryPercentToMv(60U) > ShimFwu_batteryPercentToMv(40U));
  expectU("above 100 is 100", ShimFwu_batteryPercentToMv(150U),
      ShimFwu_batteryPercentToMv(100U));
}

static void test_capability(void)
{
  uint8_t r[FWU_CAPABILITY_REPLY_LEN];

  testCase("test_capability");
  freshUnit();
  expectU("length", ShimFwu_sessionCapability(r, 112U), 12U);
  expectU("protocol", r[0], FWU_PROTOCOL_VERSION);
  expectU("layout A/B", r[1], 1U);
  expectU("boot stage version", (uint32_t) (r[2] | (r[3] << 8)), 7U);
  uint32_t maxImg;
  memcpy(&maxImg, &r[4], 4U);
  expectU("largest image", maxImg, FWU_IMAGE_MAX_BYTES);
  expectU("largest block", (uint32_t) (r[8] | (r[9] << 8)), 112U);
  expectU("running slot A", r[10], 1U);
  here = FWU_SLOT_B;
  ShimFwu_sessionCapability(r, 112U);
  expectU("running slot B", r[10], 2U);
}

static void test_good_update(void)
{
  uint8_t st[FWU_STATUS_REPLY_LEN];
  uint8_t r[FWU_CAPABILITY_REPLY_LEN];
  fwu_state_t rec;

  testCase("test_good_update");
  freshUnit();
  ShimFwu_sessionStatus(st);
  expectU("running state confirmed", st[7], 0U);
  expectU("running version patch 32", st[11], 32U);
  expectU("no update recorded yet", st[12], FWU_ROUTE_NONE);

  expectU("Start: straight away, nothing to copy first", startNew(FWU_LINK_USB), FWU_OK);
  readState(&rec);
  expectU("download into slot B", rec.slot[1].status, FWU_SLOT_DOWNLOADING);
  expectU("blocks", sendBlocks(FWU_LINK_USB, imgNew), FWU_OK);
  expectU("End", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_OK);
  readState(&rec);
  expectTrue("install pending in slot B", rec.installPending && rec.installSlot == FWU_SLOT_B);
  ShimFwu_sessionStatus(st);
  expectU("status: verified", st[0], FWU_SESSION_VERIFIED);
  expectU("no reset before the reply has gone", resets, 0);
  ShimFwu_sessionTick1s();
  ShimFwu_sessionTick1s();
  expectU("reset after the delay", resets, 1);

  /* the boot stage starts B on trial; the firmware gets healthy */
  bootStageTrial();
  expectU("running from B", here, FWU_SLOT_B);
  ShimFwu_sessionInit(&platform);
  ShimFwu_sessionStatus(st);
  expectU("running on trial", st[7], 1U);
  expectU("running the new version", st[11], 33U);
  ShimFwu_sessionHealthy();
  ShimFwu_sessionStatus(st);
  expectU("confirmed", st[7], 0U);
  expectU("last update succeeded", st[6], FWU_RESULT_SUCCESS);
  expectU("by USB", st[12], FWU_ROUTE_USB);
  readState(&rec);
  expectU("slot A is the fallback", rec.slot[0].status, FWU_SLOT_FALLBACK);
  ShimFwu_sessionCapability(r, 112U);
  expectU("capability says B runs", r[10], 2U);

  /* the next update goes into A, and needs the slot A build */
  uint8_t newer[IMG_LEN];
  uint32_t c = makeImage(newer, 1U, 1U, 34U, 5U, FWU_SLOT_B_ADDR);
  uint8_t a[FWU_START_ARGS_LEN];
  startArgs(a, IMG_LEN, 1U, 1U, 34U, c, 0U);
  expectU("Start", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_OK);
  expectU("the slot B build is refused once its header is in",
      sendBlocks(FWU_LINK_USB, newer), FWU_REFUSED_WRONG_SLOT);
  expectU("the session has ended", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_NO_SESSION);
  readState(&rec);
  expectU("slot A's image rejected", rec.slot[0].status, FWU_SLOT_REJECTED);
  expectU("B still confirmed", rec.confirmedSlot, FWU_SLOT_B);
  c = makeImage(newer, 1U, 1U, 34U, 5U, FWU_SLOT_A_ADDR);
  startArgs(a, IMG_LEN, 1U, 1U, 34U, c, 0U);
  expectU("Start again", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_OK);
  expectU("blocks of the slot A build", sendBlocks(FWU_LINK_USB, newer), FWU_OK);
  expectU("End", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_OK);
  readState(&rec);
  expectTrue("install pending in slot A", rec.installPending && rec.installSlot == FWU_SLOT_A);
}

/* Only the image on trial is ever confirmed: a different image running while
 * the records say "trial" (put there by a debugger, say) is not */
static void test_confirm_only_the_trial_image(void)
{
  fwu_state_t rec;
  uint8_t other[IMG_LEN];

  testCase("test_confirm_only_the_trial_image");
  freshUnit();
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  bootStageTrial();
  (void) makeImage(other, 1U, 1U, 33U, 8U, FWU_SLOT_B_ADDR);
  putImage(FWU_SLOT_B_ADDR, other); /* not the trial image */
  ShimFwu_sessionInit(&platform);
  ShimFwu_sessionHealthy();
  readState(&rec);
  expectTrue("still on trial, not confirmed", rec.trialActive);
  expectU("confirmed firmware unchanged", rec.confirmedSlot, FWU_SLOT_A);
}

static void test_resume_and_repeats(void)
{
  uint8_t st[FWU_STATUS_REPLY_LEN];

  testCase("test_resume_and_repeats");
  freshUnit();
  expectU("Start", startNew(FWU_LINK_USB), FWU_OK);
  expectU("block 0", sendBlock(FWU_LINK_USB, imgNew, 0U, 112U), FWU_OK);
  expectU("block 1", sendBlock(FWU_LINK_USB, imgNew, 112U, 112U), FWU_OK);
  uint32_t before = writes;
  expectU("block 1 again (lost ack): accepted",
      sendBlock(FWU_LINK_USB, imgNew, 112U, 112U), FWU_OK);
  expectU("and not written again", writes, before);
  expectU("block 0 from another image: mismatch",
      sendBlock(FWU_LINK_USB, imgOld, 0U, 112U), FWU_MISMATCH);
  expectU("a gap: bad offset", sendBlock(FWU_LINK_USB, imgNew, 448U, 112U), FWU_BAD_OFFSET);
  ShimFwu_sessionStatus(st);
  uint32_t next;
  memcpy(&next, &st[2], 4U);
  expectU("status gives the offset to resume from", next, 224U);

  uint8_t args[4 + 20];
  uint32_t off = 224U;
  memcpy(args, &off, 4U);
  expectU("not a multiple of 16",
      ShimFwu_sessionData(FWU_LINK_USB, args, sizeof(args)), FWU_BAD_LENGTH);
  off = 232U;
  memcpy(args, &off, 4U);
  expectU("offset not aligned", ShimFwu_sessionData(FWU_LINK_USB, args, 20U), FWU_BAD_OFFSET);

  /* an offset near 4 GB: offset + n would wrap to 0 */
  off = 0xFFFFFFF0UL;
  memcpy(args, &off, 4U);
  before = writes;
  expectU("an offset that would wrap: bad length",
      ShimFwu_sessionData(FWU_LINK_USB, args, 20U), FWU_BAD_LENGTH);
  expectU("nothing written", writes, before);
}

static void test_links(void)
{
  testCase("test_links");
  freshUnit();
  expectU("Start from USB", startNew(FWU_LINK_USB), FWU_OK);
  expectU("Start from Bluetooth while USB has a session",
      startNew(FWU_LINK_BLUETOOTH), FWU_REFUSED_OTHER_LINK);
  expectU("Data from Bluetooth", sendBlock(FWU_LINK_BLUETOOTH, imgNew, 0U, 112U), FWU_NO_SESSION);
  expectU("Abort from Bluetooth", ShimFwu_sessionAbort(FWU_LINK_BLUETOOTH), FWU_NO_SESSION);
  expectU("Abort from USB", ShimFwu_sessionAbort(FWU_LINK_USB), FWU_OK);
  expectU("now Bluetooth may start", startNew(FWU_LINK_BLUETOOTH), FWU_OK);

  /* a session whose link has gone quiet ends */
  for (uint32_t i = 0U; i < FWU_SESSION_TIMEOUT_S; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("timed out: USB may start", startNew(FWU_LINK_USB), FWU_OK);
  fwu_state_t rec;
  readState(&rec);
  expectU("abandoned session recorded", rec.lastResult, FWU_RESULT_INCOMPLETE);
}

static void test_refusals(void)
{
  uint8_t a[FWU_START_ARGS_LEN];

  testCase("test_refusals");
  freshUnit();
  sensing = true;
  expectU("logging or streaming", startNew(FWU_LINK_USB), FWU_REFUSED_SENSING);
  sensing = false;

  batteryMv = 3700U; /* below 40 % */
  expectU("low battery", startNew(FWU_LINK_USB), FWU_REFUSED_BATTERY);
  externalPower = true;
  expectU("low battery on USB power is fine", startNew(FWU_LINK_USB), FWU_OK);
  ShimFwu_sessionAbort(FWU_LINK_USB);
  externalPower = false;
  ShimFwu_sessionSetMinBatteryPercent(10U);
  expectU("limit changed at run time", startNew(FWU_LINK_USB), FWU_OK);
  ShimFwu_sessionAbort(FWU_LINK_USB);
  ShimFwu_sessionSetMinBatteryPercent(FWU_MIN_BATTERY_PERCENT);
  batteryMv = 4000U;

  startArgs(a, IMG_LEN, 1U, 1U, 31U, crcNew, 0U);
  expectU("older version", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_REFUSED_OLDER);
  startArgs(a, IMG_LEN, 1U, 1U, 31U, crcNew, FWU_START_FLAG_ALLOW_OLDER);
  expectU("older with the flag", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_OK);
  ShimFwu_sessionAbort(FWU_LINK_USB);
  startArgs(a, IMG_LEN, FWU_MIN_IMAGE_VERSION_MAJOR, FWU_MIN_IMAGE_VERSION_MINOR,
      FWU_MIN_IMAGE_VERSION_PATCH, crcNew, FWU_START_FLAG_ALLOW_OLDER);
  expectU("down to the floor with the flag", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_OK);
  ShimFwu_sessionAbort(FWU_LINK_USB);
  startArgs(a, IMG_LEN, FWU_MIN_IMAGE_VERSION_MAJOR, FWU_MIN_IMAGE_VERSION_MINOR,
      FWU_MIN_IMAGE_VERSION_PATCH - 1U, crcNew, FWU_START_FLAG_ALLOW_OLDER);
  expectU("below the floor, even with the flag",
      ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_REFUSED_BELOW_FLOOR);
  startArgs(a, IMG_LEN, 1U, 0U, 99U, crcNew, FWU_START_FLAG_ALLOW_OLDER);
  expectU("an older minor is below the floor",
      ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_REFUSED_BELOW_FLOOR);
  startArgs(a, IMG_LEN, 1U, 1U, 32U, crcNew, 0U);
  expectU("same version is allowed", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_OK);
  ShimFwu_sessionAbort(FWU_LINK_USB);
  startArgs(a, FWU_IMAGE_MAX_BYTES + 16U, 1U, 1U, 33U, crcNew, 0U);
  expectU("larger than slot B", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_REFUSED_TOO_LARGE);
  startArgs(a, IMG_LEN + 1U, 1U, 1U, 33U, crcNew, 0U);
  expectU("length not a multiple of 16", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_BAD_LENGTH);
  expectU("Data with no session", sendBlock(FWU_LINK_USB, imgNew, 0U, 112U), FWU_NO_SESSION);
  expectU("End with no session", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_NO_SESSION);

  /* logging started part way through: Data and End wait, the session stays */
  expectU("Start", startNew(FWU_LINK_USB), FWU_OK);
  expectU("block 0", sendBlock(FWU_LINK_USB, imgNew, 0U, 112U), FWU_OK);
  sensing = true;
  expectU("Data while logging", sendBlock(FWU_LINK_USB, imgNew, 112U, 112U), FWU_REFUSED_SENSING);
  sensing = false;
  for (uint32_t off = 112U; off < IMG_LEN; off += 112U)
  {
    uint32_t n = (IMG_LEN - off < 112U) ? IMG_LEN - off : 112U;
    sendBlock(FWU_LINK_USB, imgNew, off, n);
  }
  sensing = true;
  expectU("End while logging", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_REFUSED_SENSING);
  sensing = false;
  expectU("End once it stops", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_OK);

  /* while the running firmware is itself on trial */
  bootStageTrial();
  ShimFwu_sessionInit(&platform);
  expectU("no update during a trial", startNew(FWU_LINK_USB), FWU_REFUSED_ON_TRIAL);
}

/* The reset after End waits while a log is running */
static void test_reset_waits_for_logging(void)
{
  testCase("test_reset_waits_for_logging");
  freshUnit();
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  sensing = true; /* a log started after End */
  for (int i = 0; i < 10; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("no reset while logging", resets, 0);
  sensing = false;
  ShimFwu_sessionTick1s();
  expectU("reset once it stops", resets, 1);
}

/* A reset between Start and the first block: the slot's old image must not be
 * adopted, untried, as if flashed from outside */
static void test_start_then_reset(void)
{
  fwu_state_t st;
  fwu_boot_inputs_t in;
  fwu_boot_decision_t d;

  testCase("test_start_then_reset");
  freshUnit();
  /* B confirmed with the new build; A keeps the old one as the fallback */
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  bootStageTrial();
  ShimFwu_sessionInit(&platform);
  ShimFwu_sessionHealthy();
  readState(&st);
  expectU("B confirmed", st.confirmedSlot, FWU_SLOT_B);
  in = bootInputs();
  expectU("A holds the fallback", in.image[0].valid, true);

  /* Start into A, then a reset (or Abort) before any block */
  expectU("Start into A", startWith(FWU_LINK_USB, crcNewA), FWU_OK);
  in = bootInputs();
  expectU("A's old image no longer valid", in.image[0].valid, false);
  readState(&st);
  d = ShimFwu_decide(&st, &in);
  expectU("reset: the confirmed B starts", d.action, FWU_BOOT_START);
  expectU("in B", d.slot, FWU_SLOT_B);
  expectU("Abort", ShimFwu_sessionAbort(FWU_LINK_USB), FWU_OK);
  readState(&st);
  d = ShimFwu_decide(&st, &in);
  expectU("after Abort too", d.action, FWU_BOOT_START);
  expectU("in B, still", d.slot, FWU_SLOT_B);
  expectU("the last update did not succeed", st.lastResult, FWU_RESULT_INCOMPLETE);

  /* a whole image with no End, then Start again with another CRC: not
   * adopted either */
  ShimFwu_sessionInit(&platform);
  expectU("Start", startWith(FWU_LINK_USB, crcNewA), FWU_OK);
  expectU("every block", sendBlocks(FWU_LINK_USB, imgNewA), FWU_OK);
  expectU("Start again, another CRC", startWith(FWU_LINK_USB, crcOld), FWU_OK);
  in = bootInputs();
  expectU("A not valid", in.image[0].valid, false);
  readState(&st);
  d = ShimFwu_decide(&st, &in);
  expectU("the confirmed B starts", d.slot, FWU_SLOT_B);
}

/* A host that polls End through a log keeps its session past 60 s */
static void test_end_polled_while_logging(void)
{
  testCase("test_end_polled_while_logging");
  freshUnit();
  expectU("Start", startNew(FWU_LINK_USB), FWU_OK);
  expectU("every block", sendBlocks(FWU_LINK_USB, imgNew), FWU_OK);
  sensing = true;
  for (uint32_t i = 0U; i < 2U * FWU_SESSION_TIMEOUT_S; i++)
  {
    (void) ShimFwu_sessionEnd(FWU_LINK_USB);
    ShimFwu_sessionTick1s();
  }
  sensing = false;
  expectU("End once the log stops", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_OK);

  /* Status polling keeps it too */
  freshUnit();
  uint8_t st[FWU_STATUS_REPLY_LEN];
  expectU("Start", startNew(FWU_LINK_USB), FWU_OK);
  for (uint32_t i = 0U; i < 2U * FWU_SESSION_TIMEOUT_S; i++)
  {
    (void) ShimFwu_sessionStatus(st);
    ShimFwu_sessionTick1s();
  }
  expectU("still receiving", ShimFwu_sessionStatus(st) && st[0] == FWU_SESSION_RECEIVING, 1);
  /* and with no command at all it ends */
  for (uint32_t i = 0U; i < FWU_SESSION_TIMEOUT_S; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("ended after 60 s with no command",
      ShimFwu_sessionData(FWU_LINK_USB, imgNew, 20U), FWU_NO_SESSION);
}

/* A record that will not write asks the boot stage for a compaction */
static void test_record_write_failure(void)
{
  fwu_store_t store;
  fwu_state_t st;

  testCase("test_record_write_failure");
  freshUnit();
  ShimFwu_scan(&flashOps, &store, &st);
  /* the next record's two entries read as erased but will not program (a
   * torn write on both copies) */
  uint32_t entry = store.page + (uint32_t) store.nextEntry * 16U;
  written[(entry - FLASH_BASE_ADDR) / 16U] = 1U;
  written[(entry - FLASH_BASE_ADDR) / 16U + 1U] = 1U;
  expectU("Start: the record will not write", startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
  expectU("the boot stage is asked to compact", compactRequests, 1);
  freshUnit();
  expectU("an update that works", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  expectU("no request", compactRequests, 0);
}

/* Start with these args, send the image whole, and End: the first refusal */
static fwu_result_code_t sendClaimed(const uint8_t *args, const uint8_t *img)
{
  fwu_result_code_t r = ShimFwu_sessionStart(FWU_LINK_USB, args);

  if (r == FWU_OK)
  {
    r = sendBlocks(FWU_LINK_USB, img);
  }
  return (r == FWU_OK) ? ShimFwu_sessionEnd(FWU_LINK_USB) : r;
}

/* Sends img in blocks of n bytes until one is refused; *refusedAt is that
 * block's offset (IMG_LEN if none was) */
static fwu_result_code_t sendUntilRefused(const uint8_t *img, uint32_t n, uint32_t *refusedAt)
{
  for (uint32_t off = 0U; off < IMG_LEN; off += n)
  {
    fwu_result_code_t r
        = sendBlock(FWU_LINK_USB, img, off, (IMG_LEN - off < n) ? IMG_LEN - off : n);
    if (r != FWU_OK)
    {
      *refusedAt = off;
      return r;
    }
  }
  *refusedAt = IMG_LEN;
  return FWU_OK;
}

static void test_bad_image(void)
{
  fwu_state_t rec;
  uint8_t bad[IMG_LEN];

  testCase("test_bad_image");
  freshUnit();
  memcpy(bad, imgNew, IMG_LEN);
  bad[20000] ^= 0x40U; /* one bit, after Start announced the right CRC */
  expectU("a corrupt image fails at End", sendWhole(FWU_LINK_USB, bad), FWU_BAD_IMAGE);
  readState(&rec);
  expectFalse("nothing to try", rec.installPending);
  expectU("result recorded", rec.lastResult, FWU_RESULT_INCOMPLETE);
  expectU("no reset", resets, 0);
  expectU("the next update goes ahead", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);

  /* the slot A build sent while slot A runs: refused at the block that
   * completes its header, and never adopted */
  const uint32_t headerEnd = FWU_IMAGE_HEADER_OFFSET + sizeof(fwu_image_header_t);
  uint32_t at;
  freshUnit();
  expectU("Start", startWith(FWU_LINK_USB, crcNewA), FWU_OK);
  expectU("a build for the running slot is refused early",
      sendUntilRefused(imgNewA, 112U, &at), FWU_REFUSED_WRONG_SLOT);
  expectU("at the block holding the header's end", at, ((headerEnd - 1U) / 112U) * 112U);
  readState(&rec);
  expectU("slot B rejected", rec.slot[1].status, FWU_SLOT_REJECTED);
  expectU("result recorded", rec.lastResult, FWU_RESULT_INCOMPLETE);
  expectU("the session has ended", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_NO_SESSION);
  expectU("the right build goes ahead", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);

  /* blocks of 16: the block with the header's first bytes passes, the one
   * that completes it is checked */
  freshUnit();
  expectU("Start", startWith(FWU_LINK_USB, crcNewA), FWU_OK);
  expectU("refused in 16-byte blocks", sendUntilRefused(imgNewA, 16U, &at),
      FWU_REFUSED_WRONG_SLOT);
  expectU("at the header's last 16 bytes", at, headerEnd - 16U);

  /* a header that does not match what Start announced: refused early */
  freshUnit();
  expectU("Start with another CRC", startWith(FWU_LINK_USB, crcNew ^ 1U), FWU_OK);
  expectU("header CRC differs from Start's", sendUntilRefused(imgNew, 112U, &at), FWU_BAD_IMAGE);
  expectU("refused at the header", at, ((headerEnd - 1U) / 112U) * 112U);

  /* an image whose own header is older than Start claimed */
  uint8_t older[IMG_LEN];
  freshUnit();
  uint32_t c = makeImage(older, 1U, 1U, 31U, 9U, FWU_SLOT_B_ADDR);
  uint8_t a[FWU_START_ARGS_LEN];
  startArgs(a, IMG_LEN, 1U, 1U, 34U, c, 0U);
  expectU("the image's own version is checked as its header arrives",
      sendClaimed(a, older), FWU_REFUSED_OLDER);
  readState(&rec);
  expectU("a refused image is rejected, so it is never adopted",
      rec.slot[1].status, FWU_SLOT_REJECTED);
  {
    fwu_boot_inputs_t in = bootInputs();
    fwu_boot_decision_t d = ShimFwu_decide(&rec, &in);
    expectU("the boot stage starts slot A, not the refused image", d.action, FWU_BOOT_START);
    expectU("slot A", d.slot, FWU_SLOT_A);
  }

  /* below the floor in its own header, though Start claimed more and set the flag */
  freshUnit();
  c = makeImage(older, FWU_MIN_IMAGE_VERSION_MAJOR, FWU_MIN_IMAGE_VERSION_MINOR,
      FWU_MIN_IMAGE_VERSION_PATCH - 1U, 9U, FWU_SLOT_B_ADDR);
  startArgs(a, IMG_LEN, 1U, 1U, 34U, c, FWU_START_FLAG_ALLOW_OLDER);
  expectU("the image is checked against the floor as its header arrives",
      sendClaimed(a, older), FWU_REFUSED_BELOW_FLOOR);
  readState(&rec);
  expectFalse("nothing to try below the floor", rec.installPending);
  expectU("no reset below the floor", resets, 0);
}

/* A record that will not write: Start refuses before it erases anything, until
 * a reset; the firmware restarts once nothing runs, so the boot stage can
 * compact (F3, N2) */
static void test_records_latch(void)
{
  testCase("test_records_latch");
  freshUnit();
  jamNextEntry();
  expectU("Start: the record will not write", startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
  uint32_t before = erases;
  for (int i = 0; i < 5; i++)
  {
    expectU("Start again: refused", startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
  }
  expectU("and nothing more erased", erases, before);
  sensing = true;
  ShimFwu_sessionTick1s();
  expectU("no restart while sensing", restarts, 0);
  sensing = false;
  for (uint32_t i = 0U; i < FWU_RESTART_QUIET_S; i++) /* the reply's quiet time */
  {
    ShimFwu_sessionTick1s();
  }
  expectTrue("a restart once nothing runs", restarts >= 1);
  expectTrue("and the compaction asked for", compactRequests >= 1);
}

/* A RESULT or CONFIRM that will not write is handed to the boot stage (F11,
 * F12) */
static void test_records_handed_over(void)
{
  testCase("test_records_handed_over");
  freshUnit();
  expectU("Start", startNew(FWU_LINK_USB), FWU_OK);
  jamNextEntry();
  expectU("Abort", ShimFwu_sessionAbort(FWU_LINK_USB), FWU_OK);
  expectU("the RESULT is handed over", keptRecord, FWU_PENDING_RESULT | FWU_RESULT_INCOMPLETE);

  freshUnit();
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  bootStageTrial();
  ShimFwu_sessionInit(&platform);
  jamNextEntry();
  ShimFwu_sessionHealthy();
  expectU("the CONFIRM is handed over", keptRecord, FWU_PENDING_CONFIRM | (crcNew & 0xFFFFU));
  ShimFwu_sessionTick1s();
  expectTrue("and the firmware restarts for it", restarts >= 1);
}

/* Records the running image disagrees with: 11, and a compaction (F13, and
 * the running slot not confirmed) */
static void test_records_disagree(void)
{
  fwu_store_t store;
  fwu_state_t st;

  testCase("test_records_disagree");
  freshUnit();
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  bootStageTrial(); /* B on trial... */
  here = FWU_SLOT_A; /* ...but the confirmed A runs: its start was not recorded */
  ShimFwu_sessionInit(&platform);
  expectU("not 7: the trial is not the image running", startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
  expectU("a compaction asked for", compactRequests, 1);

  freshUnit();
  ShimFwu_scan(&flashOps, &store, &st);
  putImage(FWU_SLOT_B_ADDR, imgNew);
  ShimFwu_append(&flashOps, &store, FWU_REC_ADOPT, FWU_SLOT_B, FWU_ROUTE_DOCK, crcNew, IMG_LEN);
  ShimFwu_sessionInit(&platform); /* A runs, the records say B is confirmed */
  expectU("the running slot is not the confirmed one", startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
  expectU("a compaction asked for", compactRequests, 1);

  freshUnit();
  putImage(FWU_SLOT_A_ADDR, imgNewA); /* flashed from outside, its ADOPT not written */
  ShimFwu_sessionInit(&platform);
  expectU("the running image is not the one confirmed there",
      startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
  expectU("a compaction asked for", compactRequests, 1);
}

static void test_records_full(void)
{
  fwu_store_t store;
  fwu_state_t st;

  testCase("test_records_full");
  freshUnit();
  ShimFwu_scan(&flashOps, &store, &st);
  while (store.nextEntry <= FWU_ENTRIES_PER_PAGE - 8U)
  {
    ShimFwu_append(&flashOps, &store, FWU_REC_RESULT, FWU_SLOT_NONE,
        FWU_RESULT_NONE, 0U, 0U);
  }
  ShimFwu_sessionInit(&platform);
  expectU("no room for a whole update", startNew(FWU_LINK_USB), FWU_RECORDS_FULL);
}

/* Start or Abort after End: 1, and nothing changes (F16) */
static void test_after_end(void)
{
  fwu_state_t rec;

  testCase("test_after_end");
  freshUnit();
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  expectU("Start after End", startNew(FWU_LINK_USB), FWU_BUSY);
  expectU("Abort after End", ShimFwu_sessionAbort(FWU_LINK_USB), FWU_BUSY);
  expectU("End again", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_OK);
  readState(&rec);
  expectTrue("still installed", rec.installPending && rec.installSlot == FWU_SLOT_B);
  expectTrue("the image not erased", bootInputs().image[1].valid);
}

/* The reset after End waits for a charge if the battery has run down (F17) */
static void test_reset_waits_for_charge(void)
{
  testCase("test_reset_waits_for_charge");
  freshUnit();
  externalPower = true;
  batteryMv = 3500U;
  expectU("update on USB power", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  externalPower = false; /* unplugged before the reset */
  for (int i = 0; i < 10; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("no reset on a low battery", resets, 0);
  batteryMv = 4000U;
  ShimFwu_sessionTick1s();
  expectU("reset once charged", resets, 1);
}

/* While sensing no command can arrive over USB: the session waits (F15), and
 * a session with no command at all records its end (N4) */
static void test_timeouts(void)
{
  uint8_t st[FWU_STATUS_REPLY_LEN];
  fwu_state_t rec;

  testCase("test_timeouts");
  freshUnit();
  expectU("Start", startNew(FWU_LINK_USB), FWU_OK);
  sensing = true;
  for (uint32_t i = 0U; i < 3U * FWU_SESSION_TIMEOUT_S; i++)
  {
    ShimFwu_sessionTick1s();
  }
  sensing = false;
  ShimFwu_sessionStatus(st);
  expectU("still receiving after a long stream", st[0], FWU_SESSION_RECEIVING);
  readState(&rec);
  expectU("no result yet", rec.lastResult, FWU_RESULT_NONE);
  for (uint32_t i = 0U; i < FWU_SESSION_TIMEOUT_S; i++)
  {
    ShimFwu_sessionTick1s();
  }
  ShimFwu_sessionStatus(st);
  expectU("ended 60 s after the stream", st[0], FWU_SESSION_IDLE);
  readState(&rec);
  expectU("the end is recorded", rec.lastResult, FWU_RESULT_INCOMPLETE);
}

/* A write error on the block that completes the header: the header is checked
 * at the next block, so a wrong image never reaches End (F5) */
static void test_header_after_write_error(void)
{
  uint8_t st[FWU_STATUS_REPLY_LEN];
  fwu_state_t rec;
  const uint32_t headerEnd = FWU_IMAGE_HEADER_OFFSET + sizeof(fwu_image_header_t);
  uint32_t blockAt = ((headerEnd - 1U) / 112U) * 112U;

  testCase("test_header_after_write_error");
  freshUnit();
  expectU("Start with a CRC the header does not hold",
      startWith(FWU_LINK_USB, crcNew ^ 1U), FWU_OK);
  for (uint32_t off = 0U; off < blockAt; off += 112U)
  {
    sendBlock(FWU_LINK_USB, imgNew, off, 112U);
  }
  failWriteOnceAt = FWU_SLOT_B_ADDR + headerEnd; /* the quad after the header */
  expectU("the write fails past the header",
      sendBlock(FWU_LINK_USB, imgNew, blockAt, 112U), FWU_FLASH_ERROR);
  ShimFwu_sessionStatus(st);
  uint32_t next;
  memcpy(&next, &st[2], 4U);
  expectU("resume at the failed quad", next, headerEnd);
  expectU("the next block checks the header",
      sendBlock(FWU_LINK_USB, imgNew, next, 112U), FWU_BAD_IMAGE);
  readState(&rec);
  expectU("refused and rejected", rec.slot[1].status, FWU_SLOT_REJECTED);
}

/* Start's erase fails: no DL_START, so the slot's old image is never renamed
 * while still valid (the round-2 order, N4) */
static void test_start_erase_fails(void)
{
  fwu_state_t rec;

  testCase("test_start_erase_fails");
  freshUnit();
  failEraseAt = FWU_SLOT_B_ADDR;
  expectU("Start: the erase fails", startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
  readState(&rec);
  expectU("no download recorded", rec.slot[1].status, FWU_SLOT_EMPTY);
}

/* End checks the header again, and the battery (N4) */
static void test_end_checks(void)
{
  testCase("test_end_checks");
  freshUnit();
  expectU("Start", startNew(FWU_LINK_USB), FWU_OK);
  expectU("blocks", sendBlocks(FWU_LINK_USB, imgNew), FWU_OK);
  uint32_t linkB = FWU_SLOT_A_ADDR; /* the header changed in flash after Data */
  memcpy(&mem[FWU_SLOT_B_ADDR - FLASH_BASE_ADDR + FWU_IMAGE_HEADER_OFFSET + 20U],
      &linkB, 4U);
  expectU("End checks the header again", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_REFUSED_WRONG_SLOT);

  freshUnit();
  expectU("Start", startNew(FWU_LINK_USB), FWU_OK);
  expectU("blocks", sendBlocks(FWU_LINK_USB, imgNew), FWU_OK);
  batteryMv = 3500U;
  expectU("End on a low battery", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_REFUSED_BATTERY);
  batteryMv = 4000U;
  expectU("End once charged", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_OK);
}

/* The major version counts (N4) */
static void test_major_version(void)
{
  uint8_t a[FWU_START_ARGS_LEN];

  testCase("test_major_version");
  freshUnit();
  startArgs(a, IMG_LEN, 2U, 0U, 0U, crcNew, 0U);
  expectU("2.0.0 is newer than 1.1.32", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_OK);
  expectU("status says so", statusByte(1), FWU_OK);
}

/* A Bluetooth reboot asked for during a session waits for it to end
 * (review of the last fixes, finding 3) */
static void test_reboot_when_idle(void)
{
  testCase("test_reboot_when_idle");
  freshUnit();
  expectU("Start", startNew(FWU_LINK_USB), FWU_OK);
  ShimFwu_sessionRebootWhenIdle();
  ShimFwu_sessionTick1s();
  expectU("no reboot while the session is open", resets, 0);
  expectU("Abort", ShimFwu_sessionAbort(FWU_LINK_USB), FWU_OK);
  sensing = true;
  ShimFwu_sessionTick1s();
  expectU("nor while sensing", resets, 0);
  usbDriveIdle = false; /* the host has just written the drive */
  sensing = false;
  ShimFwu_sessionTick1s();
  expectU("nor while the host is using the USB drive", resets, 0);
  usbDriveIdle = true;
  for (uint32_t i = 0U; i < FWU_RESTART_QUIET_S; i++) /* the reply's quiet time */
  {
    ShimFwu_sessionTick1s();
  }
  expectU("once it has ended and the drive is idle", resets, 1);
  ShimFwu_sessionTick1s();
  expectU("once only", resets, 1);

  /* the restart for the records waits for the drive the same way */
  freshUnit();
  jamNextEntry();
  expectU("Start: the record will not write", startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
  usbDriveIdle = false;
  ShimFwu_sessionTick1s();
  expectU("no restart while the drive is in use", restarts, 0);
  usbDriveIdle = true;
  for (uint32_t i = 0U; i < FWU_RESTART_QUIET_S; i++) /* the reply's quiet time */
  {
    ShimFwu_sessionTick1s();
  }
  expectTrue("a restart once it is idle", restarts >= 1);
}

/* A unit started as a last resort (a valid image the records reject, nothing
 * else valid) can still be updated: the boot stage adopts that image, so the
 * records name a confirmed slot (review, final batch B1) */
static void test_update_after_last_resort(void)
{
  fwu_store_t store;
  fwu_state_t st;
  fwu_boot_run_t run;

  testCase("test_update_after_last_resort");
  freshUnit();
  ShimFwu_scan(&flashOps, &store, &st);
  putImage(FWU_SLOT_B_ADDR, imgNew);
  ShimFwu_append(&flashOps, &store, FWU_REC_REJECT, FWU_SLOT_B, 0U, crcNew, IMG_LEN);
  simErase(FWU_SLOT_A_ADDR); /* A damaged: nothing else valid */

  memset(&run, 0, sizeof(run));
  run.externalPower = platExternalPower;
  fwu_boot_inputs_t in = bootInputs();
  run.image[0] = in.image[0];
  run.image[1] = in.image[1];
  fwu_boot_decision_t d = ShimFwu_bootRun(&flashOps, &store, &st, &run);
  expectU("B started as a last resort", d.slot, FWU_SLOT_B);
  expectU("by adopting it", d.action, FWU_BOOT_ADOPT_AND_START);

  here = FWU_SLOT_B;
  ShimFwu_sessionInit(&platform);
  uint8_t a[FWU_START_ARGS_LEN];
  startArgs(a, IMG_LEN, 1U, 1U, 34U, crcNewA, 0U);
  expectU("an update from it is accepted", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_OK);
}

/* The reset after End waits while the host writes the USB drive, for a minute
 * at most (review, final batch part 2 item 1) */
static void test_reset_waits_for_drive(void)
{
  testCase("test_reset_waits_for_drive");
  freshUnit();
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  usbDriveIdle = false;
  for (uint32_t i = 0U; i < FWU_RESET_DELAY_S + 10U; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("no reset while the drive is in use", resets, 0);
  usbDriveIdle = true;
  ShimFwu_sessionTick1s();
  expectU("reset once it is idle", resets, 1);

  /* a PC that never leaves the drive alone does not hold the update for ever */
  freshUnit();
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  usbDriveIdle = false;
  for (uint32_t i = 0U; i < FWU_RESET_DELAY_S + FWU_RESET_DRIVE_WAIT_S - 1U; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("still waiting just before the limit", resets, 0);
  ShimFwu_sessionTick1s();
  expectU("reset at the limit", resets, 1);
}

/* The address of the next record entry */
static uint32_t nextEntryAddr(void)
{
  fwu_store_t store;
  fwu_state_t st;

  ShimFwu_scan(&flashOps, &store, &st);
  return store.page + (uint32_t) store.nextEntry * 16U;
}

/* End's INSTALL reports a flash error: taken as written if it reads back,
 * otherwise taken back out of the records (final review, low point 1) */
static void test_end_record_reads_back(void)
{
  fwu_state_t st;

  testCase("test_end_record_reads_back");

  /* it landed: End answers OK, and the reset follows */
  freshUnit();
  expectU("Start", startWith(FWU_LINK_USB, crcNew), FWU_OK);
  expectU("data", sendBlocks(FWU_LINK_USB, imgNew), FWU_OK);
  lieWriteOnceAt = nextEntryAddr(); /* both copies */
  expectU("End: the INSTALL landed though the flash said not",
      ShimFwu_sessionEnd(FWU_LINK_USB), FWU_OK);
  readState(&st);
  expectTrue("install pending", st.installPending);
  expectU("in B", st.installSlot, FWU_SLOT_B);
  for (uint32_t i = 0U; i < FWU_RESET_DELAY_S; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("the reset follows", resets, 1);

  /* it did not land: End answers 11, and nothing can install it */
  freshUnit();
  expectU("Start", startWith(FWU_LINK_USB, crcNew), FWU_OK);
  expectU("data", sendBlocks(FWU_LINK_USB, imgNew), FWU_OK);
  jamNextEntry();
  expectU("End: the INSTALL did not land", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_FLASH_ERROR);
  readState(&st);
  expectFalse("no install pending", st.installPending);
  {
    fwu_boot_inputs_t in = bootInputs();
    fwu_boot_decision_t d = ShimFwu_decide(&st, &in);
    expectTrue("the boot stage does not try it", d.action != FWU_BOOT_BEGIN_TRIAL);
    expectU("it starts A", d.slot, FWU_SLOT_A);
  }
  expectU("the session ended: Abort finds none",
      ShimFwu_sessionAbort(FWU_LINK_USB), FWU_NO_SESSION);
  for (uint32_t i = 0U; i < FWU_RESET_DELAY_S + 2U; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("no update reset", resets, 0);
}

/* The reset after End waits while the dock has the SD card: a unit docked
 * while it waits for a charge (final review, low point 3) */
static void test_reset_waits_for_dock_card(void)
{
  testCase("test_reset_waits_for_dock_card");
  freshUnit();
  externalPower = true;
  batteryMv = 3500U;
  expectU("update on USB power", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  externalPower = false; /* unplugged: the reset waits for a charge */
  for (uint32_t i = 0U; i < 5U; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("waiting for a charge", resets, 0);
  externalPower = true; /* docked: power, and the dock takes the card */
  dockHasCard = true;
  for (uint32_t i = 0U; i < FWU_RESET_DRIVE_WAIT_S; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("no reset while the dock has the card", resets, 0);
  ShimFwu_sessionTick1s();
  expectU("a unit left on the dock still updates, at the limit", resets, 1);

  /* the dock gives the card back: the reset goes at once */
  freshUnit();
  externalPower = true;
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  dockHasCard = true;
  for (uint32_t i = 0U; i < FWU_RESET_DELAY_S + 3U; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("waiting for the card", resets, 0);
  dockHasCard = false;
  ShimFwu_sessionTick1s();
  expectU("reset once the dock gives it back", resets, 1);
}

/* Neither waiting restart runs until FWU_RESTART_QUIET_S after the last update
 * command, so its reply goes out first (bench, end_record_failed: End's 11 was
 * lost to the restart for the records) */
static void tickN(uint32_t n)
{
  for (uint32_t i = 0U; i < n; i++)
  {
    ShimFwu_sessionTick1s();
  }
}

static void test_restart_waits_for_reply(void)
{
  testCase("test_restart_waits_for_reply");

  /* End: the install record will not write (both copies) */
  freshUnit();
  expectU("Start", startWith(FWU_LINK_USB, crcNew), FWU_OK);
  expectU("data", sendBlocks(FWU_LINK_USB, imgNew), FWU_OK);
  jamNextEntry();
  expectU("End: 11", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_FLASH_ERROR);
  tickN(FWU_RESTART_QUIET_S - 1U);
  expectU("End: no restart before the quiet time", restarts, 0);
  tickN(1U);
  expectU("then the restart for the records", restarts, 1);

  /* Start answering 11: a record will not write */
  freshUnit();
  jamNextEntry();
  expectU("Start: 11", startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
  tickN(FWU_RESTART_QUIET_S - 1U);
  expectU("Start: no restart before the quiet time", restarts, 0);
  tickN(1U);
  expectU("then the restart", restarts, 1);

  /* Abort, with a reboot held by the session */
  freshUnit();
  expectU("Start", startNew(FWU_LINK_USB), FWU_OK);
  ShimFwu_sessionRebootWhenIdle();
  expectU("Abort", ShimFwu_sessionAbort(FWU_LINK_USB), FWU_OK);
  tickN(FWU_RESTART_QUIET_S - 1U);
  expectU("Abort: no reboot before the quiet time", resets, 0);
  tickN(1U);
  expectU("then the held reboot", resets, 1);

  /* a refused command counts too: an Abort with no session */
  freshUnit();
  ShimFwu_sessionRebootWhenIdle();
  expectU("Abort with no session: 12", ShimFwu_sessionAbort(FWU_LINK_USB), FWU_NO_SESSION);
  tickN(FWU_RESTART_QUIET_S - 1U);
  expectU("its reply is waited for too", resets, 0);
  tickN(1U);
  expectU("then the reboot", resets, 1);

  /* a held reboot after a session timeout is not delayed further */
  freshUnit();
  expectU("Start", startNew(FWU_LINK_USB), FWU_OK);
  ShimFwu_sessionRebootWhenIdle();
  tickN(FWU_SESSION_TIMEOUT_S - 1U);
  expectU("no reboot while the session is open", resets, 0);
  tickN(1U);
  expectU("the timeout ends it, and the reboot follows at once", resets, 1);

  /* nor one with no update command before it */
  freshUnit();
  ShimFwu_sessionRebootWhenIdle();
  tickN(1U);
  expectU("no command: the reboot at the next tick", resets, 1);
}

int main(void)
{
  mem = malloc(FLASH_BYTES);
  written = malloc(FLASH_BYTES / 16U);
  if (mem == NULL || written == NULL)
  {
    return 2;
  }
  hostTestSilenceUnused();
  test_battery_curve();
  test_capability();
  test_good_update();
  test_confirm_only_the_trial_image();
  test_resume_and_repeats();
  test_links();
  test_refusals();
  test_reset_waits_for_logging();
  test_bad_image();
  test_start_then_reset();
  test_end_polled_while_logging();
  test_record_write_failure();
  test_records_latch();
  test_records_handed_over();
  test_records_disagree();
  test_records_full();
  test_after_end();
  test_reset_waits_for_charge();
  test_timeouts();
  test_header_after_write_error();
  test_start_erase_fails();
  test_end_checks();
  test_major_version();
  test_reboot_when_idle();
  test_restart_waits_for_reply();
  test_update_after_last_resort();
  test_reset_waits_for_drive();
  test_end_record_reads_back();
  test_reset_waits_for_dock_card();
  return hostTestReport("fwu_session");
}

#endif /* SHIMMER_HOST_TEST */
