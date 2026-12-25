/* DEV-1178: both DEV-699 layouts are carried on this branch until one is
 * chosen; the other is then removed. This file is layout 1, option 1 (A/B slots),
 * built only with FWU_LAYOUT=1. Copied from the DEV-699 branch as is
 * (log-and-stream-common 819c347). */
#if defined(FWU_LAYOUT) && (FWU_LAYOUT == 1)

/*
 * shimmer_fwu_session.c
 *
 * See shimmer_fwu_session.h.
 *
 * Order of an update, as the records see it:
 * - Start: the first page of the slot the firmware is not running from erased
 *   (so the image there stops being valid), then DL_START for that slot;
 * - each Data: pages erased as the blocks reach them, each block written once;
 *   once the image header has arrived, it is checked (slot, length, CRC,
 *   version), so a wrong image is refused about 1 KB in;
 * - End: the image checked, INSTALL, a reset; the boot stage puts it on trial;
 * - healthy: CONFIRM, if the running image is the trial.
 */

#include "shimmer_fwu_session.h"

#if defined(SHIMMER3R) || defined(SHIMMER_HOST_TEST)

#include <stddef.h>
#include <string.h>

#include "shimmer_fwu_handoff.h"
#include "shimmer_fwu_image.h"
#include "shimmer_fwu_layout.h"

#define CRC_CHUNK 256U

_Static_assert((int) FWU_LINK_USB == (int) FWU_ROUTE_USB, "INSTALL's count is the link");
_Static_assert((int) FWU_LINK_BLUETOOTH == (int) FWU_ROUTE_BLUETOOTH,
    "INSTALL's count is the link");

static const fwu_session_platform_t *plat;
static fwu_store_t store;
static fwu_state_t rec;
/* a reboot asked for while a session was open, done once it ends; set from
 * interrupt context too */
static volatile bool rebootWhenIdle;

static struct
{
  fwu_session_state_t state;
  fwu_link_t owner;
  fwu_result_code_t lastCode;
  uint8_t dest; /* fwu_slot_t */
  uint32_t length;
  uint32_t crc;
  uint32_t nextOffset;
  uint32_t erasedTo; /* bytes of the destination erased so far */
  uint32_t quietS;
  uint32_t resetInS;
  uint32_t driveWaitS; /* seconds the reset after End has waited for the drive */
  /* seconds since the last Start, Data, End or Abort, accepted or refused, up
   * to FWU_RESTART_QUIET_S */
  uint32_t sinceCommandS;
  bool allowOlder;
  bool headerChecked; /* the image header has arrived and passed its checks */
  /* a record would not write: until the next reset, Start answers 11 before it
   * erases anything, and once nothing is running the firmware restarts so the
   * boot stage can compact the records */
  bool recordsFailed;
  uint16_t minBatteryMv;
} s;

/* ---- helpers --------------------------------------------------------------- */

static void recordsFailed(void)
{
  /* an entry a power cut left unwritable stays in the way of every append
   * until the records are compacted, which only the boot stage does */
  s.recordsFailed = true;
  plat->recordWriteFailed();
}

static bool append(fwu_rec_type_t type, fwu_slot_t slot, uint8_t count, uint32_t crc, uint32_t len)
{
  bool ok = ShimFwu_append(plat->flash, &store, type, slot, count, crc, len);
  ShimFwu_scan(plat->flash, &store, &rec);
  if (!ok)
  {
    recordsFailed();
    /* the two records nothing else would bring back: the boot stage writes
     * them after its compaction */
    if (type == FWU_REC_RESULT)
    {
      plat->keepRecord(FWU_PENDING_RESULT | count);
    }
    else if (type == FWU_REC_CONFIRM)
    {
      plat->keepRecord(FWU_PENDING_CONFIRM | (crc & 0xFFFFU));
    }
  }
  return ok;
}

static bool readRunningHeader(fwu_image_header_t *hdr)
{
  uint32_t base = ShimFwu_slotAddr(plat->runningSlot());

  return plat->flash->read(base + FWU_IMAGE_HEADER_OFFSET, hdr, sizeof(*hdr))
      && ShimFwu_checkHeader(hdr, FWU_IMAGE_MAX_BYTES, base) == FWU_HDR_OK;
}

static int
compareVersion(uint16_t aMaj, uint8_t aMin, uint8_t aPat, uint16_t bMaj, uint8_t bMin, uint8_t bPat)
{
  uint32_t a = ((uint32_t) aMaj << 16) | ((uint32_t) aMin << 8) | aPat;
  uint32_t b = ((uint32_t) bMaj << 16) | ((uint32_t) bMin << 8) | bPat;

  return (a > b) - (a < b);
}

static bool belowFloor(uint16_t maj, uint8_t min, uint8_t pat)
{
  return compareVersion(maj, min, pat, FWU_MIN_IMAGE_VERSION_MAJOR,
             FWU_MIN_IMAGE_VERSION_MINOR, FWU_MIN_IMAGE_VERSION_PATCH)
      < 0;
}

/* CRC of an image in flash, its header's CRC field counted as 0xFFFFFFFF */
static bool imageCrcInFlash(uint32_t addr, uint32_t length, uint32_t *crcOut)
{
  const uint32_t field = FWU_IMAGE_HEADER_OFFSET + offsetof(fwu_image_header_t, imageCrc32);
  uint8_t buf[CRC_CHUNK];
  uint32_t crc = 0U;

  for (uint32_t off = 0U; off < length; off += CRC_CHUNK)
  {
    uint32_t n = (length - off < CRC_CHUNK) ? length - off : CRC_CHUNK;

    if (!plat->flash->read(addr + off, buf, n))
    {
      return false;
    }
    if (field >= off && field < off + n)
    {
      memset(&buf[field - off], 0xFF, 4U); /* the field never straddles a chunk */
    }
    crc = ShimFwu_crc32(crc, buf, n);
  }
  *crcOut = crc;
  return true;
}

static bool batteryOk(void)
{
  return plat->externalPower() || plat->batteryMv() >= s.minBatteryMv;
}

static uint32_t getU32(const uint8_t *p)
{
  return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16)
      | ((uint32_t) p[3] << 24);
}

static void putU32(uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t) v;
  p[1] = (uint8_t) (v >> 8);
  p[2] = (uint8_t) (v >> 16);
  p[3] = (uint8_t) (v >> 24);
}

static fwu_result_code_t done(fwu_result_code_t code)
{
  s.lastCode = code;
  return code;
}

static void endSession(void)
{
  s.state = FWU_SESSION_IDLE;
  s.owner = (fwu_link_t) 0;
}

/* The checks on an image's header: at the Data block that completes it, and
 * again at End. The CRC of the whole image waits for End. */
static fwu_result_code_t checkArrivedHeader(const fwu_image_header_t *hdr, uint32_t base)
{
  fwu_image_header_t running;
  fwu_hdr_result_t c = ShimFwu_checkHeader(hdr, FWU_IMAGE_MAX_BYTES, base);

  /* the build for the running slot would not run from the other one */
  if (c == FWU_HDR_WRONG_LINK_ADDRESS)
  {
    return FWU_REFUSED_WRONG_SLOT;
  }
  if (c != FWU_HDR_OK || hdr->imageLength != s.length || hdr->imageCrc32 != s.crc)
  {
    return FWU_BAD_IMAGE;
  }
  /* the image's own version, not only what Start said */
  if (belowFloor(hdr->verMajor, hdr->verMinor, hdr->verPatch))
  {
    return FWU_REFUSED_BELOW_FLOOR;
  }
  if (!s.allowOlder && readRunningHeader(&running)
      && compareVersion(hdr->verMajor, hdr->verMinor, hdr->verPatch,
             running.verMajor, running.verMinor, running.verPatch)
          < 0)
  {
    return FWU_REFUSED_OLDER;
  }
  return FWU_OK;
}

/* Ends a download whose image will not be tried: the slot's image is rejected,
 * so the boot stage never takes it for one programmed from outside */
static fwu_result_code_t refuseImage(fwu_result_code_t code)
{
  append(FWU_REC_REJECT, (fwu_slot_t) s.dest, 0U, s.crc, s.length);
  append(FWU_REC_RESULT, FWU_SLOT_NONE, FWU_RESULT_INCOMPLETE, 0U, 0U);
  endSession();
  return done(code);
}

/* ---- public ---------------------------------------------------------------- */

uint16_t ShimFwu_batteryPercentToMv(uint8_t percent)
{
  /* ShimmerBattStatusDetails.battPercentageToBattVoltage(): a 4th order fit,
   * volts = -6.6e-8 p^4 + 1.6e-5 p^3 - 0.0012 p^2 + 0.039 p + 3.3 */
  float p = (float) ((percent > 100U) ? 100U : percent);
  float v = -6.6e-8f * p * p * p * p + 1.6e-5f * p * p * p - 0.0012f * p * p
      + 0.039f * p + 3.3f;

  return (uint16_t) (v * 1000.0f + 0.5f);
}

void ShimFwu_sessionSetMinBatteryPercent(uint8_t percent)
{
  s.minBatteryMv = ShimFwu_batteryPercentToMv(percent);
}

void ShimFwu_sessionInit(const fwu_session_platform_t *platform)
{
  plat = platform;
  memset(&s, 0, sizeof(s));
  s.sinceCommandS = FWU_RESTART_QUIET_S; /* no command yet: nothing to wait for */
  rebootWhenIdle = false;
  ShimFwu_sessionSetMinBatteryPercent(FWU_MIN_BATTERY_PERCENT);
  ShimFwu_scan(plat->flash, &store, &rec);
}

fwu_result_code_t ShimFwu_sessionStart(fwu_link_t link, const uint8_t *args)
{
  s.sinceCommandS = 0U;
  fwu_image_header_t running;
  fwu_slot_t here = plat->runningSlot();
  uint32_t length = getU32(&args[0]);
  uint16_t major = (uint16_t) (args[4] | (args[5] << 8));
  uint8_t minor = args[6];
  uint8_t patch = args[7];
  uint32_t crc = getU32(&args[8]);
  uint8_t flags = args[12];

  if (s.state != FWU_SESSION_IDLE && s.owner != link)
  {
    return done(FWU_REFUSED_OTHER_LINK);
  }
  if (s.state == FWU_SESSION_VERIFIED)
  {
    return done(FWU_BUSY); /* nothing changes: the install is recorded, the reset is coming */
  }
  if (plat->isSensing())
  {
    return done(FWU_REFUSED_SENSING);
  }
  if (s.recordsFailed)
  {
    return done(FWU_FLASH_ERROR); /* before any erase: the records cannot take DL_START */
  }
  ShimFwu_scan(plat->flash, &store, &rec);
  if (rec.trialActive)
  {
    if (rec.trialSlot == here)
    {
      return done(FWU_REFUSED_ON_TRIAL);
    }
    /* a trial on record while another image runs: the boot stage could not
     * write the trial's start, so the records need compacting */
    recordsFailed();
    return done(FWU_FLASH_ERROR);
  }
  if (length > FWU_IMAGE_MAX_BYTES)
  {
    return done(FWU_REFUSED_TOO_LARGE);
  }
  if (length < FWU_IMAGE_HEADER_OFFSET + sizeof(fwu_image_header_t)
      || (length % FWU_FLASH_WRITE_SIZE) != 0U)
  {
    return done(FWU_BAD_LENGTH);
  }
  if (here == FWU_SLOT_NONE || !readRunningHeader(&running))
  {
    return done(FWU_FLASH_ERROR);
  }
  /* the boot stage records the running image as confirmed before it starts
   * it, unless that record would not write: the records need compacting */
  if (rec.confirmedSlot != here || ShimFwu_slotState(&rec, here)->crc != running.imageCrc32)
  {
    /* or the image running is not the one the records confirm there (one
     * flashed from outside whose ADOPT would not write): an update now would
     * be followed by that image adopted again, over it */
    recordsFailed();
    return done(FWU_FLASH_ERROR);
  }
  if (belowFloor(major, minor, patch))
  {
    return done(FWU_REFUSED_BELOW_FLOOR); /* the flag does not lift this */
  }
  if ((flags & FWU_START_FLAG_ALLOW_OLDER) == 0U
      && compareVersion(major, minor, patch, running.verMajor, running.verMinor,
             running.verPatch)
          < 0)
  {
    return done(FWU_REFUSED_OLDER);
  }
  if (!batteryOk())
  {
    return done(FWU_REFUSED_BATTERY);
  }
  /* room for a whole update's records before the next compaction: 8 records,
   * each a pair of entries */
  if (store.nextEntry > FWU_ENTRIES_PER_PAGE - 16U)
  {
    return done(FWU_RECORDS_FULL); /* the boot stage compacts at the next reset */
  }

  s.state = FWU_SESSION_RECEIVING;
  s.owner = link;
  s.dest = (uint8_t) ShimFwu_otherSlot(here);
  s.length = length;
  s.crc = crc;
  s.allowOlder = (flags & FWU_START_FLAG_ALLOW_OLDER) != 0U;
  s.nextOffset = 0U;
  s.erasedTo = 0U;
  s.quietS = 0U;
  s.headerChecked = false;
  /* the image in the destination stops being valid before the records rename
   * the slot: a reset between Start and the first block must not leave a
   * complete image that no record names, which the boot stage would adopt
   * and start untried. Its first page holds the vectors and the header. */
  if (!plat->flash->erasePage(ShimFwu_slotAddr((fwu_slot_t) s.dest)))
  {
    endSession();
    return done(FWU_FLASH_ERROR);
  }
  s.erasedTo = FWU_FLASH_PAGE_SIZE;
  if (!append(FWU_REC_DL_START, (fwu_slot_t) s.dest, 0U, crc, length))
  {
    endSession();
    return done(FWU_FLASH_ERROR);
  }
  return done(FWU_OK);
}

fwu_result_code_t ShimFwu_sessionData(fwu_link_t link, const uint8_t *args, uint16_t argsLen)
{
  s.sinceCommandS = 0U;
  if (s.state != FWU_SESSION_RECEIVING || s.owner != link)
  {
    return done(FWU_NO_SESSION);
  }
  s.quietS = 0U;
  if (plat->isSensing())
  {
    return done(FWU_REFUSED_SENSING); /* the session stays: carry on once it stops */
  }
  if (argsLen <= FWU_DATA_HEADER_LEN)
  {
    return done(FWU_BAD_LENGTH);
  }

  uint32_t offset = getU32(args);
  const uint8_t *data = &args[FWU_DATA_HEADER_LEN];
  uint32_t n = (uint32_t) argsLen - FWU_DATA_HEADER_LEN;
  uint32_t base = ShimFwu_slotAddr((fwu_slot_t) s.dest);

  /* written so that offset + n cannot wrap */
  if ((n % FWU_FLASH_WRITE_SIZE) != 0U || offset > s.length || n > s.length - offset)
  {
    return done(FWU_BAD_LENGTH);
  }
  if ((offset % FWU_FLASH_WRITE_SIZE) != 0U)
  {
    return done(FWU_BAD_OFFSET);
  }

  /* a block already written (its acknowledgement was lost): compare, never
   * write again */
  if (offset + n <= s.nextOffset)
  {
    uint8_t quad[FWU_FLASH_WRITE_SIZE];

    for (uint32_t i = 0U; i < n; i += FWU_FLASH_WRITE_SIZE)
    {
      if (!plat->flash->read(base + offset + i, quad, sizeof(quad))
          || memcmp(quad, &data[i], sizeof(quad)) != 0)
      {
        return done(FWU_MISMATCH);
      }
    }
    return done(FWU_OK);
  }
  if (offset != s.nextOffset)
  {
    return done(FWU_BAD_OFFSET);
  }

  const uint32_t headerEnd = FWU_IMAGE_HEADER_OFFSET + sizeof(fwu_image_header_t);

  for (uint32_t i = 0U; i < n; i += FWU_FLASH_WRITE_SIZE)
  {
    uint32_t at = offset + i;

    if (at >= s.erasedTo)
    {
      if (!plat->flash->erasePage(base + s.erasedTo))
      {
        return done(FWU_FLASH_ERROR);
      }
      s.erasedTo += FWU_FLASH_PAGE_SIZE;
    }
    if (!plat->flash->write16(base + at, &data[i]))
    {
      return done(FWU_FLASH_ERROR);
    }
    s.nextOffset = at + FWU_FLASH_WRITE_SIZE;
  }
  /* the header is in: refuse a wrong image now, not after the whole download.
   * Checked at the first block that finds it complete, whichever that is: a
   * block cut short by a flash error, or a header read that failed, leaves it
   * for the next one, so no image reaches End unchecked */
  if (!s.headerChecked && s.nextOffset >= headerEnd)
  {
    fwu_image_header_t hdr;
    fwu_result_code_t verdict;

    if (!plat->flash->read(base + FWU_IMAGE_HEADER_OFFSET, &hdr, sizeof(hdr)))
    {
      return done(FWU_FLASH_ERROR); /* End reads it again */
    }
    verdict = checkArrivedHeader(&hdr, base);
    if (verdict != FWU_OK)
    {
      return refuseImage(verdict);
    }
    s.headerChecked = true;
  }
  return done(FWU_OK);
}

fwu_result_code_t ShimFwu_sessionEnd(fwu_link_t link)
{
  s.sinceCommandS = 0U;
  fwu_image_header_t hdr;
  fwu_result_code_t verdict;
  uint32_t crc;
  uint32_t base = ShimFwu_slotAddr((fwu_slot_t) s.dest);

  if (s.state == FWU_SESSION_VERIFIED && s.owner == link)
  {
    return done(FWU_OK);
  }
  if (s.state != FWU_SESSION_RECEIVING || s.owner != link)
  {
    return done(FWU_NO_SESSION);
  }
  s.quietS = 0U; /* a host polling End during a log keeps the session */
  if (s.nextOffset != s.length)
  {
    return done(FWU_BAD_LENGTH);
  }
  if (plat->isSensing())
  {
    return done(FWU_REFUSED_SENSING); /* the session stays: End again once it stops */
  }
  /* the header again (Data checked it as it arrived), then the whole image */
  if (!plat->flash->read(base + FWU_IMAGE_HEADER_OFFSET, &hdr, sizeof(hdr)))
  {
    return refuseImage(FWU_BAD_IMAGE);
  }
  verdict = checkArrivedHeader(&hdr, base);
  if (verdict != FWU_OK)
  {
    return refuseImage(verdict);
  }
  if (!imageCrcInFlash(base, s.length, &crc) || crc != s.crc)
  {
    return refuseImage(FWU_BAD_IMAGE);
  }
  if (!batteryOk())
  {
    return done(FWU_REFUSED_BATTERY); /* the session stays: End again once charged */
  }
  /* the route the image came by: FWU_LINK_USB and FWU_LINK_BLUETOOTH are
   * FWU_ROUTE_USB and FWU_ROUTE_BLUETOOTH */
  if (!append(FWU_REC_INSTALL, (fwu_slot_t) s.dest, (uint8_t) s.owner, s.crc, s.length)
      && !(rec.installPending && rec.installSlot == s.dest
          && ShimFwu_slotState(&rec, (fwu_slot_t) s.dest)->crc == s.crc))
  {
    /* it did not land: take the image back out of the records (as far as
     * they still write), so the boot stage cannot install what the host is
     * told failed. One that reports a failure but reads back as written is
     * taken as written: the records are what the boot stage goes by. */
    return refuseImage(FWU_FLASH_ERROR);
  }
  s.state = FWU_SESSION_VERIFIED;
  s.resetInS = FWU_RESET_DELAY_S;
  s.driveWaitS = 0U;
  return done(FWU_OK);
}

fwu_result_code_t ShimFwu_sessionAbort(fwu_link_t link)
{
  s.sinceCommandS = 0U;
  if (s.state == FWU_SESSION_IDLE || s.owner != link)
  {
    return done(FWU_NO_SESSION);
  }
  if (s.state == FWU_SESSION_VERIFIED)
  {
    return done(FWU_BUSY); /* too late: the install is recorded, the reset is coming */
  }
  append(FWU_REC_RESULT, FWU_SLOT_NONE, FWU_RESULT_INCOMPLETE, 0U, 0U);
  endSession();
  return done(FWU_OK);
}

uint16_t ShimFwu_sessionStatus(uint8_t *dst)
{
  fwu_image_header_t running;
  bool haveRunning = readRunningHeader(&running);
  fwu_slot_t here = plat->runningSlot();
  const fwu_slot_state_t *hs = ShimFwu_slotState(&rec, here);

  if (s.state == FWU_SESSION_RECEIVING)
  {
    s.quietS = 0U; /* any command keeps the session, Status included */
  }
  dst[0] = (uint8_t) s.state;
  dst[1] = (uint8_t) s.lastCode;
  putU32(&dst[2], s.nextOffset);
  dst[6] = rec.lastResult;
  if (!haveRunning || hs == NULL || hs->crc != running.imageCrc32)
  {
    dst[7] = 2U;
  }
  else if (rec.trialActive && rec.trialSlot == here)
  {
    dst[7] = 1U;
  }
  else if (rec.confirmedSlot == here)
  {
    dst[7] = 0U;
  }
  else
  {
    dst[7] = 2U;
  }
  dst[8] = haveRunning ? (uint8_t) running.verMajor : 0U;
  dst[9] = haveRunning ? (uint8_t) (running.verMajor >> 8) : 0U;
  dst[10] = haveRunning ? running.verMinor : 0U;
  dst[11] = haveRunning ? running.verPatch : 0U;
  dst[12] = rec.lastRoute; /* fwu_route_t of the last successful update */
  return FWU_STATUS_REPLY_LEN;
}

uint16_t ShimFwu_sessionCapability(uint8_t *dst, uint16_t maxBlock)
{
  uint32_t words[2] = { 0U, 0U };
  uint16_t bootVersion = 0U;

  if (plat->flash->read(FWU_BOOT_VERSION_ADDR, words, sizeof(words)) && words[0] == FWU_BOOT_VERSION_MAGIC)
  {
    bootVersion = (uint16_t) words[1];
  }
  dst[0] = FWU_PROTOCOL_VERSION;
  dst[1] = FWU_LAYOUT_AB_SLOTS;
  dst[2] = (uint8_t) bootVersion;
  dst[3] = (uint8_t) (bootVersion >> 8);
  putU32(&dst[4], FWU_IMAGE_MAX_BYTES);
  dst[8] = (uint8_t) maxBlock;
  dst[9] = (uint8_t) (maxBlock >> 8);
  dst[10] = (uint8_t) plat->runningSlot();
  dst[11] = 0U;
  return FWU_CAPABILITY_REPLY_LEN;
}

void ShimFwu_sessionTick1s(void)
{
  if (s.sinceCommandS < FWU_RESTART_QUIET_S)
  {
    s.sinceCommandS++;
  }
  if (s.state == FWU_SESSION_VERIFIED)
  {
    if (s.resetInS != 0U)
    {
      s.resetInS--;
    }
    /* a stream started after End is not cut short: the reset waits for it
     * to stop, and the boot stage tries the new firmware then. Nor is the
     * trial started on a battery that has run down meanwhile: the reset
     * waits for external power or a charge */
    if (s.resetInS == 0U && !plat->isSensing() && batteryOk())
    {
      /* nor while the host is writing the USB drive, or the dock has the SD
       * card (a unit docked while it waits for a charge), for a minute at
       * most */
      if ((plat->usbDriveIdle() && !plat->dockHasCard()) || s.driveWaitS >= FWU_RESET_DRIVE_WAIT_S)
      {
        plat->reset();
      }
      else
      {
        s.driveWaitS++;
      }
    }
    return;
  }
  if (s.state == FWU_SESSION_RECEIVING)
  {
    /* sensing turns USB off, so no command can come until it stops: the
     * session waits for it rather than timing out */
    if (plat->isSensing())
    {
      s.quietS = 0U;
    }
    else if (++s.quietS >= FWU_SESSION_TIMEOUT_S)
    {
      append(FWU_REC_RESULT, FWU_SLOT_NONE, FWU_RESULT_INCOMPLETE, 0U, 0U);
      endSession();
    }
  }
  /* neither the reboot nor the restart while the host may be writing the USB
   * drive: a reset would cut its write. Nor until FWU_RESTART_QUIET_S after the
   * last update command: the main loop has its reply still to send */
  if (s.state == FWU_SESSION_IDLE && !plat->isSensing() && plat->usbDriveIdle()
      && s.sinceCommandS >= FWU_RESTART_QUIET_S)
  {
    if (rebootWhenIdle)
    {
      rebootWhenIdle = false;
      plat->reset();
    }
    else if (s.recordsFailed)
    {
      plat->restartForRecords();
    }
  }
}

void ShimFwu_sessionRebootWhenIdle(void)
{
  rebootWhenIdle = true;
}

bool ShimFwu_sessionActive(void)
{
  return s.state != FWU_SESSION_IDLE;
}

void ShimFwu_sessionHealthy(void)
{
  fwu_image_header_t running;
  fwu_slot_t here = plat->runningSlot();
  const fwu_slot_state_t *hs;

  ShimFwu_scan(plat->flash, &store, &rec);
  hs = ShimFwu_slotState(&rec, here);
  if (rec.trialActive && rec.trialSlot == here && hs != NULL
      && readRunningHeader(&running) && running.imageCrc32 == hs->crc)
  {
    append(FWU_REC_CONFIRM, here, 0U, hs->crc, hs->length);
  }
}

#endif /* SHIMMER3R || SHIMMER_HOST_TEST */

#endif /* FWU_LAYOUT == 1 */
