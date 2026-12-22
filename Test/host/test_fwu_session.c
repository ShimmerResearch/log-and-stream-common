/*
 * Host-side test for FwUpdate/shimmer_fwu_session.c: the firmware's side of a
 * Shimmer3R update (DEV-699). A whole 4 MB flash is simulated, with the
 * STM32U5's rules (a 16-byte write once between erases, 8 KB pages), and a
 * real image with a stamped header is updated through every command, every
 * refusal, and the boot stage's install and confirm.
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

#include "FwUpdate/shimmer_fwu_boot.h"
#include "FwUpdate/shimmer_fwu_handoff.h"
#include "FwUpdate/shimmer_fwu_image.h"
#include "FwUpdate/shimmer_fwu_layout.h"
#include "FwUpdate/shimmer_fwu_records.h"
#include "FwUpdate/shimmer_fwu_session.h"
#include "host_test.h"

/* ---- simulated flash ----------------------------------------------------- */

#define FLASH_BASE_ADDR 0x08000000UL
#define FLASH_BYTES     0x00400000UL

static uint8_t *mem;
static uint8_t *written; /* per 16-byte write unit */
static uint32_t writes;
static uint32_t failFrom; /* writes and erases from here ... */
static uint32_t failTo;   /* ... to here fail (a fault in that flash) */

static bool failing(uint32_t addr)
{
  return addr >= failFrom && addr < failTo;
}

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

  if (!inFlash(addr, 16U) || (off % 16U) != 0U || written[off / 16U] || failing(addr))
  {
    return false;
  }
  written[off / 16U] = 1U;
  memcpy(&mem[off], src, 16U);
  writes++;
  return true;
}

static bool simErase(uint32_t addr)
{
  uint32_t off = addr - FLASH_BASE_ADDR;

  if (!inFlash(addr, FWU_FLASH_PAGE_SIZE) || (off % FWU_FLASH_PAGE_SIZE) != 0U
      || failing(addr))
  {
    return false;
  }
  memset(&mem[off], 0xFF, FWU_FLASH_PAGE_SIZE);
  memset(&written[off / 16U], 0, FWU_FLASH_PAGE_SIZE / 16U);
  return true;
}

static const fwu_flash_ops_t flashOps = { simRead, simWrite16, simErase };

/* ---- simulated platform ----------------------------------------------------- */

static bool sensing;
static bool externalPower;
static uint16_t batteryMv = 4000U;
static int runsQueued;
static int resets;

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

static void platQueueRun(void)
{
  runsQueued++;
}

static void platReset(void)
{
  resets++;
}

static int compactionsAsked;
static uint32_t keptRecord;
static int restartsForRecords;

static void platRecordWriteFailed(void)
{
  compactionsAsked++;
}

static void platKeepRecord(uint32_t pending)
{
  keptRecord = pending;
}

static void platRestartForRecords(void)
{
  restartsForRecords++;
}

static const fwu_session_platform_t platform = {
  &flashOps,
  platIsSensing,
  platExternalPower,
  platBatteryMv,
  platQueueRun,
  platReset,
  platRecordWriteFailed,
  platKeepRecord,
  platRestartForRecords,
};

/* ---- images ----------------------------------------------------------------- */

#define IMG_LEN 40000U /* a multiple of 16, a few pages */

static uint8_t imgOld[IMG_LEN];
static uint8_t imgNew[IMG_LEN];

static uint32_t makeImage(uint8_t *img, uint16_t maj, uint8_t min, uint8_t pat, uint8_t seed)
{
  fwu_image_header_t hdr;

  for (uint32_t i = 0U; i < IMG_LEN; i++)
  {
    img[i] = (uint8_t) (i * 31U + seed);
  }
  /* a stack pointer in RAM and a reset vector inside the image, as End and
   * the boot stage require */
  uint32_t vec[2] = { 0x20030000UL, FWU_APP_ADDR + 0x201UL };
  memcpy(img, vec, sizeof(vec));
  memset(&hdr, 0xFF, sizeof(hdr));
  hdr.magic = FWU_IMAGE_MAGIC;
  hdr.headerVersion = FWU_IMAGE_HEADER_VER;
  hdr.productId = FWU_PRODUCT_SHIMMER3R;
  hdr.verMajor = maj;
  hdr.verMinor = min;
  hdr.verPatch = pat;
  hdr.imageLength = IMG_LEN;
  hdr.linkAddress = FWU_APP_ADDR;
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

/* A unit with the old firmware, adopted by the boot stage, and a boot stage
 * version marker */
static void freshUnit(void)
{
  fwu_store_t store;
  fwu_state_t st;
  uint32_t marker[2] = { FWU_BOOT_VERSION_MAGIC, 7U };

  memset(mem, 0xFF, FLASH_BYTES);
  memset(written, 0, FLASH_BYTES / 16U);
  simWrite16(FWU_BOOT_VERSION_ADDR, (uint8_t[16]){ 0 }); /* placeholder, rewritten below */
  memcpy(&mem[FWU_BOOT_VERSION_ADDR - FLASH_BASE_ADDR], marker, sizeof(marker));
  crcOld = makeImage(imgOld, 1U, 1U, 40U, 1U);
  crcNew = makeImage(imgNew, 1U, 1U, 41U, 2U);
  putImage(FWU_APP_ADDR, imgOld);
  ShimFwu_scan(&flashOps, &store, &st);
  ShimFwu_append(&flashOps, &store, FWU_REC_ADOPT, FWU_LOC_APP, 0U, crcOld, IMG_LEN);

  sensing = false;
  externalPower = false;
  batteryMv = 4000U;
  runsQueued = 0;
  resets = 0;
  failFrom = failTo = 0U;
  compactionsAsked = 0;
  keptRecord = 0U;
  restartsForRecords = 0;
  ShimFwu_sessionInit(&platform);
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

static fwu_result_code_t startNew(fwu_link_t link)
{
  uint8_t a[FWU_START_ARGS_LEN];
  startArgs(a, IMG_LEN, 1U, 1U, 41U, crcNew, 0U);
  return ShimFwu_sessionStart(link, a);
}

static fwu_result_code_t
sendBlock(fwu_link_t link, const uint8_t *img, uint32_t offset, uint32_t n)
{
  uint8_t args[FWU_DATA_HEADER_LEN + 112U];
  memcpy(args, &offset, 4U);
  memcpy(&args[4], &img[offset], n);
  return ShimFwu_sessionData(link, args, (uint16_t) (4U + n));
}

/* Start (including the backup), every block, End */
static fwu_result_code_t sendWhole(fwu_link_t link, const uint8_t *img)
{
  fwu_result_code_t r = startNew(link);
  for (int i = 0; i < 200 && r == FWU_BUSY; i++)
  {
    ShimFwu_sessionRun();
    r = startNew(link);
  }
  if (r != FWU_OK)
  {
    return r;
  }
  for (uint32_t off = 0U; off < IMG_LEN; off += 112U)
  {
    uint32_t n = (IMG_LEN - off < 112U) ? IMG_LEN - off : 112U;
    r = sendBlock(link, img, off, n);
    if (r != FWU_OK)
    {
      return r;
    }
  }
  return ShimFwu_sessionEnd(link);
}

static void readState(fwu_state_t *st)
{
  fwu_store_t store;
  ShimFwu_scan(&flashOps, &store, st);
}

/* The boot stage, after the reset: install and start the trial */
static void bootStageInstall(void)
{
  fwu_store_t store;
  fwu_state_t st;
  fwu_boot_inputs_t in;

  ShimFwu_scan(&flashOps, &store, &st);
  memset(&in, 0, sizeof(in));
  in.appValid = true;
  in.appCrc = crcOld;
  fwu_boot_decision_t d = ShimFwu_decide(&st, &in);
  expectU("boot stage installs", d.action, FWU_BOOT_INSTALL);
  uint32_t from = (d.location == FWU_LOC_AREA2) ? FWU_AREA2_ADDR : FWU_AREA1_ADDR;
  uint8_t copy[IMG_LEN];
  simRead(from, copy, IMG_LEN);
  putImage(FWU_APP_ADDR, copy);
  ShimFwu_append(&flashOps, &store, FWU_REC_TRIAL, d.location, 0U,
      st.area[d.location == FWU_LOC_AREA2].crc, IMG_LEN);
  ShimFwu_append(&flashOps, &store, FWU_REC_ATTEMPT, FWU_LOC_APP, 1U, crcNew, 0U);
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
  expectU("layout copy-install", r[1], 2U);
  expectU("boot stage version", (uint32_t) (r[2] | (r[3] << 8)), 7U);
  uint32_t maxImg;
  memcpy(&maxImg, &r[4], 4U);
  expectU("largest image", maxImg, FWU_IMAGE_MAX_BYTES);
  expectU("largest block", (uint32_t) (r[8] | (r[9] << 8)), 112U);
}

static void test_good_update(void)
{
  uint8_t st[FWU_STATUS_REPLY_LEN];
  fwu_state_t rec;

  testCase("test_good_update");
  freshUnit();
  ShimFwu_sessionStatus(st);
  expectU("running state confirmed", st[7], 0U);
  expectU("running version patch 40", st[11], 40U);

  expectU("first Start: busy making the backup", startNew(FWU_LINK_USB), FWU_BUSY);
  expectTrue("backup queued a task", runsQueued > 0);
  readState(&rec);
  expectU("backup started in area 1", rec.area[0].status, FWU_AREA_BACKUP_PARTIAL);

  expectU("whole update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  sensing = true;
  ShimFwu_sessionTick1s();
  ShimFwu_sessionTick1s();
  ShimFwu_sessionTick1s();
  expectU("no reset while logging", resets, 0);
  sensing = false;
  readState(&rec);
  expectU("backup done", rec.area[0].status, FWU_AREA_COPY);
  expectTrue("install pending in area 2", rec.installPending && rec.installArea == FWU_LOC_AREA2);
  ShimFwu_sessionStatus(st);
  expectU("status: verified", st[0], FWU_SESSION_VERIFIED);
  expectU("no reset before the reply has gone", resets, 0);
  ShimFwu_sessionTick1s();
  ShimFwu_sessionTick1s();
  expectU("reset after the delay", resets, 1);

  /* the boot stage installs and starts the trial; the firmware gets healthy */
  bootStageInstall();
  ShimFwu_sessionInit(&platform);
  ShimFwu_sessionStatus(st);
  expectU("running on trial", st[7], 1U);
  expectU("running the new version", st[11], 41U);
  ShimFwu_sessionHealthy();
  ShimFwu_sessionStatus(st);
  expectU("confirmed", st[7], 0U);
  expectU("last update succeeded", st[6], FWU_RESULT_SUCCESS);

  /* the next update needs no backup: area 2 holds the copy now */
  readState(&rec);
  expectU("copy is area 2", ShimFwu_confirmedCopy(&rec), FWU_LOC_AREA2);
}

/* Only the image on trial is ever confirmed: a different image running while
 * the records say "trial" (put there by a debugger, say) is not */
static void test_confirm_only_the_trial_image(void)
{
  fwu_state_t rec;

  testCase("test_confirm_only_the_trial_image");
  freshUnit();
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  bootStageInstall();
  putImage(FWU_APP_ADDR, imgOld); /* not the trial image */
  ShimFwu_sessionInit(&platform);
  ShimFwu_sessionHealthy();
  readState(&rec);
  expectTrue("still on trial, not confirmed", rec.trialActive);
  expectTrue("confirmed firmware unchanged", rec.confirmedCrc == crcOld);
}

static void test_resume_and_repeats(void)
{
  uint8_t st[FWU_STATUS_REPLY_LEN];

  testCase("test_resume_and_repeats");
  freshUnit();
  while (startNew(FWU_LINK_USB) == FWU_BUSY)
  {
    ShimFwu_sessionRun();
  }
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
}

static void test_links(void)
{
  testCase("test_links");
  freshUnit();
  while (startNew(FWU_LINK_USB) == FWU_BUSY)
  {
    ShimFwu_sessionRun();
  }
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
  fwu_state_t rec;
  readState(&rec);
  expectU("abandoned session recorded", rec.lastResult, FWU_RESULT_INCOMPLETE);
  expectU("its download is given up", rec.area[1].status, FWU_AREA_EMPTY);
  expectU("timed out: USB may start", startNew(FWU_LINK_USB), FWU_OK);
  readState(&rec);
  expectU("a new download clears the last result", rec.lastResult, FWU_RESULT_NONE);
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
  expectU("low battery on USB power is fine", startNew(FWU_LINK_USB), FWU_BUSY);
  ShimFwu_sessionAbort(FWU_LINK_USB);
  externalPower = false;
  ShimFwu_sessionSetMinBatteryPercent(10U);
  expectU("limit changed at run time", startNew(FWU_LINK_USB), FWU_BUSY);
  ShimFwu_sessionAbort(FWU_LINK_USB);
  ShimFwu_sessionSetMinBatteryPercent(FWU_MIN_BATTERY_PERCENT);
  batteryMv = 4000U;

  startArgs(a, IMG_LEN, 1U, 1U, 39U, crcNew, 0U);
  expectU("older version", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_REFUSED_OLDER);
  startArgs(a, IMG_LEN, 1U, 1U, 39U, crcNew, FWU_START_FLAG_ALLOW_OLDER);
  expectU("older with the flag", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_BUSY);
  ShimFwu_sessionAbort(FWU_LINK_USB);
  startArgs(a, IMG_LEN, FWU_MIN_IMAGE_VERSION_MAJOR, FWU_MIN_IMAGE_VERSION_MINOR,
      FWU_MIN_IMAGE_VERSION_PATCH, crcNew, FWU_START_FLAG_ALLOW_OLDER);
  expectU("down to the floor with the flag", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_BUSY);
  ShimFwu_sessionAbort(FWU_LINK_USB);
  startArgs(a, IMG_LEN, FWU_MIN_IMAGE_VERSION_MAJOR, FWU_MIN_IMAGE_VERSION_MINOR,
      FWU_MIN_IMAGE_VERSION_PATCH - 1U, crcNew, FWU_START_FLAG_ALLOW_OLDER);
  expectU("below the floor, even with the flag",
      ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_REFUSED_BELOW_FLOOR);
  startArgs(a, IMG_LEN, 1U, 0U, 99U, crcNew, FWU_START_FLAG_ALLOW_OLDER);
  expectU("an older minor is below the floor",
      ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_REFUSED_BELOW_FLOOR);
  startArgs(a, IMG_LEN, 1U, 1U, 40U, crcNew, 0U);
  expectU("same version is allowed", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_BUSY);
  ShimFwu_sessionAbort(FWU_LINK_USB);
  startArgs(a, FWU_IMAGE_MAX_BYTES + 16U, 1U, 1U, 41U, crcNew, 0U);
  expectU("larger than a holding area", ShimFwu_sessionStart(FWU_LINK_USB, a),
      FWU_REFUSED_TOO_LARGE);
  startArgs(a, IMG_LEN + 1U, 1U, 1U, 41U, crcNew, 0U);
  expectU("length not a multiple of 16", ShimFwu_sessionStart(FWU_LINK_USB, a), FWU_BAD_LENGTH);
  expectU("Data with no session", sendBlock(FWU_LINK_USB, imgNew, 0U, 112U), FWU_NO_SESSION);
  expectU("End with no session", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_NO_SESSION);

  /* logging started after Start */
  while (startNew(FWU_LINK_USB) == FWU_BUSY)
  {
    ShimFwu_sessionRun();
  }
  sensing = true;
  expectU("Data while logging", sendBlock(FWU_LINK_USB, imgNew, 0U, 112U), FWU_REFUSED_SENSING);
  sensing = false;
  expectU("Data once logging stops", sendBlock(FWU_LINK_USB, imgNew, 0U, 112U), FWU_OK);
  for (uint32_t off = 112U; off < IMG_LEN; off += 112U)
  {
    uint32_t n = (IMG_LEN - off < 112U) ? IMG_LEN - off : 112U;
    sendBlock(FWU_LINK_USB, imgNew, off, n);
  }
  sensing = true;
  expectU("End while logging", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_REFUSED_SENSING);
  sensing = false;
  expectU("End once logging stops", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_OK);
  ShimFwu_sessionAbort(FWU_LINK_USB);
  freshUnit();

  /* while the running firmware is itself on trial */
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  bootStageInstall();
  ShimFwu_sessionInit(&platform);
  expectU("no update during a trial", startNew(FWU_LINK_USB), FWU_REFUSED_ON_TRIAL);
}

/* Start with these args, send the image whole, and End */
static fwu_result_code_t sendClaimed(const uint8_t *args, const uint8_t *img)
{
  while (ShimFwu_sessionStart(FWU_LINK_USB, args) == FWU_BUSY)
  {
    ShimFwu_sessionRun();
  }
  for (uint32_t off = 0U; off < IMG_LEN; off += 112U)
  {
    uint32_t n = (IMG_LEN - off < 112U) ? IMG_LEN - off : 112U;
    sendBlock(FWU_LINK_USB, img, off, n);
  }
  return ShimFwu_sessionEnd(FWU_LINK_USB);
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
  expectFalse("nothing to install", rec.installPending);
  expectU("result recorded", rec.lastResult, FWU_RESULT_INCOMPLETE);
  expectU("no reset", resets, 0);
  expectU("the next update goes ahead", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);

  /* an image whose own header is older than Start claimed */
  uint8_t older[IMG_LEN];
  freshUnit();
  uint32_t c = makeImage(older, 1U, 1U, 39U, 9U);
  uint8_t a[FWU_START_ARGS_LEN];
  startArgs(a, IMG_LEN, 1U, 1U, 42U, c, 0U);
  expectU("End checks the image's own version", sendClaimed(a, older), FWU_REFUSED_OLDER);

  /* below the floor in its own header, though Start claimed more and set the flag */
  freshUnit();
  c = makeImage(older, FWU_MIN_IMAGE_VERSION_MAJOR, FWU_MIN_IMAGE_VERSION_MINOR,
      FWU_MIN_IMAGE_VERSION_PATCH - 1U, 9U);
  startArgs(a, IMG_LEN, 1U, 1U, 42U, c, FWU_START_FLAG_ALLOW_OLDER);
  expectU("End checks the image against the floor", sendClaimed(a, older),
      FWU_REFUSED_BELOW_FLOOR);
  fwu_state_t rec2;
  readState(&rec2);
  expectFalse("nothing to install below the floor", rec2.installPending);
  expectU("no reset below the floor", resets, 0);
}

/* ---- the review's findings ------------------------------------------------------ */

/* Run the backup to its end */
static fwu_result_code_t backupThenStart(void)
{
  fwu_result_code_t r = startNew(FWU_LINK_USB);
  for (int i = 0; i < 400 && r == FWU_BUSY; i++)
  {
    ShimFwu_sessionRun();
    r = startNew(FWU_LINK_USB);
  }
  return r;
}

static uint8_t statusByte(uint32_t i)
{
  uint8_t st[FWU_STATUS_REPLY_LEN];
  ShimFwu_sessionStatus(st);
  return st[i];
}

static void test_backup_failures(void)
{
  fwu_state_t rec;

  testCase("test_backup_failures");
  /* area 1 will not take the backup: reported, and the next one uses area 2 */
  freshUnit();
  failFrom = FWU_AREA1_ADDR;
  failTo = FWU_AREA2_ADDR;
  expectU("Start: backup begins", startNew(FWU_LINK_USB), FWU_BUSY);
  ShimFwu_sessionRun();
  expectU("the failure is reported", statusByte(1), FWU_FLASH_ERROR);
  expectU("the session ended", statusByte(0), FWU_SESSION_IDLE);
  expectU("Start again: a backup in area 2", backupThenStart(), FWU_OK);
  readState(&rec);
  expectU("the copy is in area 2", rec.area[1].status, FWU_AREA_COPY);
  expectU("the download goes to area 1", rec.area[0].status, FWU_AREA_DOWNLOADING);

  /* both areas fail: Start says so instead of answering busy for ever */
  freshUnit();
  failFrom = FWU_AREA1_ADDR;
  failTo = FWU_STATUS_PAGE1_ADDR;
  expectU("first backup", startNew(FWU_LINK_USB), FWU_BUSY);
  ShimFwu_sessionRun();
  expectU("second backup", startNew(FWU_LINK_USB), FWU_BUSY);
  ShimFwu_sessionRun();
  expectU("both areas failed: 11", startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
}

static void test_backup_sensing_and_timeout(void)
{
  testCase("test_backup_sensing_and_timeout");
  freshUnit();
  expectU("backup begins", startNew(FWU_LINK_USB), FWU_BUSY);
  ShimFwu_sessionRun();
  sensing = true;
  ShimFwu_sessionRun();
  expectU("logging stops the backup", statusByte(0), FWU_SESSION_IDLE);
  expectU("and says why", statusByte(1), FWU_REFUSED_SENSING);
  sensing = false;
  expectU("nobody waiting: begins again", startNew(FWU_LINK_USB), FWU_BUSY);
  for (uint32_t i = 0U; i < FWU_SESSION_TIMEOUT_S; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("a backup nobody polls ends", statusByte(0), FWU_SESSION_IDLE);
  expectU("the next Start begins it again", backupThenStart(), FWU_OK);
}

static void test_abort_and_after_end(void)
{
  fwu_state_t rec;

  testCase("test_abort_and_after_end");
  freshUnit();
  expectU("download open", backupThenStart(), FWU_OK);
  expectU("one block", sendBlock(FWU_LINK_USB, imgNew, 0U, 112U), FWU_OK);
  expectU("Abort", ShimFwu_sessionAbort(FWU_LINK_USB), FWU_OK);
  readState(&rec);
  expectU("the aborted download is given up", rec.area[1].status, FWU_AREA_EMPTY);
  expectU("result incomplete", rec.lastResult, FWU_RESULT_INCOMPLETE);
  expectU("offset back to 0", statusByte(2), 0U);

  /* after End: Start and Abort change nothing, and say so */
  freshUnit();
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  expectU("Start after End: busy", startNew(FWU_LINK_USB), FWU_BUSY);
  expectU("Abort after End: busy", ShimFwu_sessionAbort(FWU_LINK_USB), FWU_BUSY);
  readState(&rec);
  expectTrue("the install stands", rec.installPending);
}

static void test_records_cannot_write(void)
{
  fwu_state_t rec;
  fwu_store_t store;

  testCase("test_records_cannot_write");
  /* End's INSTALL will not write: 11, the image taken back out, compaction
   * asked for, and a restart once nothing runs */
  freshUnit();
  expectU("download open", backupThenStart(), FWU_OK);
  for (uint32_t off = 0U; off < IMG_LEN; off += 112U)
  {
    uint32_t n = (IMG_LEN - off < 112U) ? IMG_LEN - off : 112U;
    sendBlock(FWU_LINK_USB, imgNew, off, n);
  }
  failFrom = FWU_STATUS_PAGE1_ADDR;
  failTo = FWU_STATUS_PAGE2_ADDR + FWU_FLASH_PAGE_SIZE;
  expectU("INSTALL will not write: 11", ShimFwu_sessionEnd(FWU_LINK_USB), FWU_FLASH_ERROR);
  expectTrue("the boot stage is asked to compact", compactionsAsked > 0);
  expectX("the RESULT goes to the boot stage", keptRecord,
      FWU_PENDING_RESULT | FWU_RESULT_INCOMPLETE);
  expectU("Start refused until then", startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
  ShimFwu_sessionTick1s();
  expectTrue("restarted for the compaction", restartsForRecords > 0);
  failFrom = failTo = 0U;
  readState(&rec);
  expectFalse("nothing to install", rec.installPending);

  /* the records nearly full: 14, and a restart for the compaction */
  freshUnit();
  ShimFwu_scan(&flashOps, &store, &rec);
  while (store.nextSlot <= FWU_SLOTS_PER_PAGE - 8U)
  {
    ShimFwu_append(&flashOps, &store, FWU_REC_RESULT, FWU_LOC_NONE, 0U, 0U, 0U);
  }
  expectU("records nearly full: 14", startNew(FWU_LINK_USB), FWU_RECORDS_FULL);
  ShimFwu_sessionTick1s();
  expectTrue("restarted for the compaction", restartsForRecords > 0);

  /* the CONFIRM will not write: handed to the boot stage */
  freshUnit();
  expectU("update", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  bootStageInstall();
  ShimFwu_sessionInit(&platform);
  failFrom = FWU_STATUS_PAGE1_ADDR;
  failTo = FWU_STATUS_PAGE2_ADDR + FWU_FLASH_PAGE_SIZE;
  ShimFwu_sessionHealthy();
  expectX("the CONFIRM goes to the boot stage", keptRecord,
      FWU_PENDING_CONFIRM | (crcNew & 0xFFFFU));
}

static void test_running_not_on_record(void)
{
  fwu_store_t store;
  fwu_state_t st;

  testCase("test_running_not_on_record");
  freshUnit();
  /* the records confirm an image other than the one running (its ADOPT
   * would not write): no backup of an image the records do not know */
  ShimFwu_scan(&flashOps, &store, &st);
  ShimFwu_append(&flashOps, &store, FWU_REC_ADOPT, FWU_LOC_APP, 0U, 0x12345678UL, IMG_LEN);
  ShimFwu_sessionInit(&platform);
  expectU("Start: 11", startNew(FWU_LINK_USB), FWU_FLASH_ERROR);
  expectTrue("and the boot stage is asked to compact", compactionsAsked > 0);
}

static void test_data_bounds_and_vectors(void)
{
  testCase("test_data_bounds_and_vectors");
  freshUnit();
  expectU("download open", backupThenStart(), FWU_OK);
  uint8_t args[FWU_DATA_HEADER_LEN + 16U];
  uint32_t off = 0xFFFFFFF0UL;
  memset(args, 0, sizeof(args));
  memcpy(args, &off, 4U);
  expectU("an offset that would wrap",
      ShimFwu_sessionData(FWU_LINK_USB, args, sizeof(args)), FWU_BAD_LENGTH);

  /* an image whose stack pointer is not in RAM fails End, as it would fail
   * the boot stage */
  freshUnit();
  uint8_t bad[IMG_LEN];
  memcpy(bad, imgNew, IMG_LEN);
  uint32_t sp = 0x08000000UL;
  memcpy(bad, &sp, 4U);
  uint32_t c = ShimFwu_imageCrc(bad, IMG_LEN);
  memcpy(&bad[FWU_IMAGE_HEADER_OFFSET + 16U], &c, 4U);
  uint8_t a[FWU_START_ARGS_LEN];
  startArgs(a, IMG_LEN, 1U, 1U, 41U, c, 0U);
  expectU("bad stack pointer: 13", sendClaimed(a, bad), FWU_BAD_IMAGE);
}

static void test_session_keepalive_and_reset_power(void)
{
  testCase("test_session_keepalive_and_reset_power");
  freshUnit();
  expectU("download open", backupThenStart(), FWU_OK);
  for (uint32_t i = 0U; i < 2U * FWU_SESSION_TIMEOUT_S; i++)
  {
    ShimFwu_sessionTick1s();
    (void) statusByte(0); /* the host only polls Status */
  }
  expectU("Status polls keep the session", statusByte(0), FWU_SESSION_RECEIVING);
  expectTrue("an open session is active", ShimFwu_sessionActive());

  /* End on USB power with a low battery, then the cable goes: the reset
   * waits for charge */
  freshUnit();
  externalPower = true;
  batteryMv = 3500U;
  expectU("update on USB power", sendWhole(FWU_LINK_USB, imgNew), FWU_OK);
  externalPower = false;
  for (uint32_t i = 0U; i < 10U; i++)
  {
    ShimFwu_sessionTick1s();
  }
  expectU("no reset on a low battery", resets, 0);
  batteryMv = 4000U;
  ShimFwu_sessionTick1s();
  ShimFwu_sessionTick1s();
  expectU("reset once charged", resets, 1);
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
  test_bad_image();
  test_backup_failures();
  test_backup_sensing_and_timeout();
  test_abort_and_after_end();
  test_records_cannot_write();
  test_running_not_on_record();
  test_data_bounds_and_vectors();
  test_session_keepalive_and_reset_power();
  return hostTestReport("fwu_session");
}

#endif /* SHIMMER_HOST_TEST */
