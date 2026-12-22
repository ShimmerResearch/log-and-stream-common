/*
 * shimmer_fwu_session.c
 *
 * See shimmer_fwu_session.h.
 *
 * Order of an update, as the records see it:
 * - the first update after a flash from outside: BACKUP_START, BACKUP_DONE;
 * - Start: DL_START into the holding area that is not the copy;
 * - each Data: pages erased as the blocks reach them, each block written once;
 * - End: the image checked, INSTALL, a reset; the boot stage takes it on;
 * - healthy: CONFIRM, if the running image is the trial.
 */

#include "shimmer_fwu_session.h"

#if defined(SHIMMER3R) || defined(SHIMMER_HOST_TEST)

#include <stddef.h>
#include <string.h>

#include "shimmer_fwu_handoff.h"
#include "shimmer_fwu_image.h"
#include "shimmer_fwu_layout.h"

/* One page of copying per call (about 50 to 75 ms at the firmware's clock),
 * then the check of the copy CRC_PAGES_PER_RUN pages at a time: the main loop,
 * and sampling with it, is never held for long */
#define BACKUP_PAGES_PER_RUN 1U
#define CRC_PAGES_PER_RUN    2U
#define CRC_CHUNK            256U

static const fwu_session_platform_t *plat;
static fwu_store_t store;
static fwu_state_t rec;

static struct
{
  fwu_session_state_t state;
  fwu_link_t owner;
  fwu_result_code_t lastCode;
  uint8_t dest; /* fwu_loc_t */
  uint32_t length;
  uint32_t crc;
  uint32_t nextOffset;
  uint32_t erasedTo; /* bytes of the destination erased so far */
  uint32_t quietS;
  uint32_t resetInS;
  bool allowOlder;
  /* the backup: copied up to backupOffset, then checked up to crcOffset */
  uint8_t backupDest; /* fwu_loc_t */
  uint32_t backupOffset;
  uint32_t crcOffset;
  uint32_t crcSoFar;
  /* holding areas a backup failed in since this start (bit 0 area 1, bit 1
   * area 2): the next backup uses the other one, and with both failed Start
   * answers 11 */
  uint8_t backupFailed;
  /* a record would not write: until the next reset, Start answers 11 before
   * it erases anything, and once nothing is running the firmware restarts so
   * the boot stage can compact the records */
  bool recordsFailed;
  uint16_t minBatteryMv;
} s;

/* ---- helpers --------------------------------------------------------------- */

static uint32_t areaAddr(uint8_t loc)
{
  return (loc == FWU_LOC_AREA2) ? FWU_AREA2_ADDR : FWU_AREA1_ADDR;
}

static uint8_t areaBit(uint8_t loc)
{
  return (loc == FWU_LOC_AREA2) ? 2U : 1U;
}

static void recordsFailed(void)
{
  /* a slot a power cut left unwritable stays in the way of every append
   * until the records are compacted, which only the boot stage does */
  s.recordsFailed = true;
  plat->recordWriteFailed();
}

static bool append(fwu_rec_type_t type, fwu_loc_t loc, uint8_t count, uint32_t crc, uint32_t len)
{
  bool ok = ShimFwu_append(plat->flash, &store, type, loc, count, crc, len);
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
  return plat->flash->read(FWU_APP_ADDR + FWU_IMAGE_HEADER_OFFSET, hdr, sizeof(*hdr))
      && ShimFwu_checkHeader(hdr, FWU_IMAGE_MAX_BYTES, FWU_APP_ADDR) == FWU_HDR_OK;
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

/* CRC of part of an image in flash, carrying on from crc. The header's CRC
 * field (at a fixed offset from the image's start) counts as 0xFFFFFFFF. */
static bool imageCrcPart(uint32_t image, uint32_t from, uint32_t to, uint32_t *crc)
{
  const uint32_t field = FWU_IMAGE_HEADER_OFFSET + offsetof(fwu_image_header_t, imageCrc32);
  uint8_t buf[CRC_CHUNK];

  for (uint32_t off = from; off < to; off += CRC_CHUNK)
  {
    uint32_t n = (to - off < CRC_CHUNK) ? to - off : CRC_CHUNK;
    if (!plat->flash->read(image + off, buf, n))
    {
      return false;
    }
    if (field >= off && field < off + n)
    {
      memset(&buf[field - off], 0xFF, 4U); /* the field never straddles a chunk */
    }
    *crc = ShimFwu_crc32(*crc, buf, n);
  }
  return true;
}

static bool imageCrcInFlash(uint32_t addr, uint32_t length, uint32_t *crcOut)
{
  *crcOut = 0U;
  return imageCrcPart(addr, 0U, length, crcOut);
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
  s.nextOffset = 0U;
}

/* An open download that will not be installed: its area is no use any more,
 * and is no longer named, so an image with its CRC flashed from outside is
 * adopted like any other */
static void abandonDownload(void)
{
  append(FWU_REC_INVALIDATE, (fwu_loc_t) s.dest, 0U, 0U, 0U);
  append(FWU_REC_RESULT, FWU_LOC_NONE, FWU_RESULT_INCOMPLETE, 0U, 0U);
  endSession();
}

static void backupFailed(fwu_result_code_t code)
{
  s.backupFailed |= areaBit(s.backupDest);
  append(FWU_REC_INVALIDATE, (fwu_loc_t) s.backupDest, 0U, 0U, 0U);
  endSession();
  s.lastCode = code;
}

/* The stack pointer and reset vector of an image linked for the app slot point
 * somewhere sane: what the boot stage checks before it starts one */
static bool vectorsSane(uint32_t image, uint32_t length)
{
  uint32_t vec[2];

  return plat->flash->read(image, vec, sizeof(vec)) && (vec[0] & 0xFF000000UL) == 0x20000000UL
      && vec[1] >= FWU_APP_ADDR && vec[1] < FWU_APP_ADDR + length;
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
  ShimFwu_sessionSetMinBatteryPercent(FWU_MIN_BATTERY_PERCENT);
  ShimFwu_scan(plat->flash, &store, &rec);
}

fwu_result_code_t ShimFwu_sessionStart(fwu_link_t link, const uint8_t *args)
{
  fwu_image_header_t running;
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
  if (s.state == FWU_SESSION_BACKUP)
  {
    s.quietS = 0U;
    return done(FWU_BUSY); /* still copying */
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
  if (length > FWU_IMAGE_MAX_BYTES)
  {
    return done(FWU_REFUSED_TOO_LARGE);
  }
  if (length < FWU_IMAGE_HEADER_OFFSET + sizeof(fwu_image_header_t)
      || (length % FWU_FLASH_WRITE_SIZE) != 0U)
  {
    return done(FWU_BAD_LENGTH);
  }
  if (!readRunningHeader(&running))
  {
    return done(FWU_FLASH_ERROR);
  }
  if (rec.trialActive)
  {
    if (rec.trialCrc == running.imageCrc32)
    {
      return done(FWU_REFUSED_ON_TRIAL);
    }
    /* a trial on record while another image runs: the boot stage could not
     * write the trial's start, so the records need compacting */
    recordsFailed();
    return done(FWU_FLASH_ERROR);
  }
  /* the boot stage records the running image as confirmed before it starts
   * it, unless that record would not write (an image flashed from outside
   * whose ADOPT would not write): the records need compacting first, or the
   * backup would copy an image the records do not know */
  if (!rec.confirmedValid || rec.confirmedCrc != running.imageCrc32)
  {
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
  if (store.nextSlot > FWU_SLOTS_PER_PAGE - 8U)
  {
    /* the boot stage compacts at the restart this asks for */
    recordsFailed();
    return done(FWU_RECORDS_FULL);
  }

  /* the previous firmware must be kept before anything is received */
  fwu_loc_t copy = ShimFwu_confirmedCopy(&rec);
  if (copy == FWU_LOC_NONE)
  {
    uint8_t dest = ((s.backupFailed & 1U) == 0U) ? FWU_LOC_AREA1 : FWU_LOC_AREA2;

    if ((s.backupFailed & areaBit(dest)) != 0U)
    {
      return done(FWU_FLASH_ERROR); /* both areas failed a backup since this start */
    }
    s.state = FWU_SESSION_BACKUP;
    s.owner = link;
    s.backupDest = dest;
    s.backupOffset = 0U;
    s.crcOffset = 0U;
    s.crcSoFar = 0U;
    s.quietS = 0U;
    if (!append(FWU_REC_BACKUP_START, (fwu_loc_t) s.backupDest, 0U,
            rec.confirmedCrc, rec.confirmedLength))
    {
      endSession();
      return done(FWU_FLASH_ERROR);
    }
    plat->queueRun();
    return done(FWU_BUSY);
  }

  s.state = FWU_SESSION_RECEIVING;
  s.owner = link;
  s.dest = (copy == FWU_LOC_AREA1) ? FWU_LOC_AREA2 : FWU_LOC_AREA1;
  s.length = length;
  s.crc = crc;
  s.allowOlder = (flags & FWU_START_FLAG_ALLOW_OLDER) != 0U;
  s.nextOffset = 0U;
  s.erasedTo = 0U;
  s.quietS = 0U;
  if (!append(FWU_REC_DL_START, (fwu_loc_t) s.dest, 0U, crc, length))
  {
    endSession();
    return done(FWU_FLASH_ERROR);
  }
  return done(FWU_OK);
}

fwu_result_code_t ShimFwu_sessionData(fwu_link_t link, const uint8_t *args, uint16_t argsLen)
{
  if (s.state != FWU_SESSION_RECEIVING || s.owner != link)
  {
    return done(FWU_NO_SESSION);
  }
  s.quietS = 0U;
  if (plat->isSensing())
  {
    return done(FWU_REFUSED_SENSING); /* logging started after Start */
  }
  if (argsLen <= FWU_DATA_HEADER_LEN)
  {
    return done(FWU_BAD_LENGTH);
  }
  uint32_t offset = getU32(args);
  const uint8_t *data = &args[FWU_DATA_HEADER_LEN];
  uint32_t n = (uint32_t) argsLen - FWU_DATA_HEADER_LEN;
  uint32_t base = areaAddr(s.dest);

  /* written so no offset near the top of the range can wrap past the length */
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
  return done(FWU_OK);
}

fwu_result_code_t ShimFwu_sessionEnd(fwu_link_t link)
{
  fwu_image_header_t hdr;
  fwu_image_header_t running;
  uint32_t crc;
  uint32_t base = areaAddr(s.dest);

  if (s.state == FWU_SESSION_VERIFIED && s.owner == link)
  {
    return done(FWU_OK);
  }
  if (s.state != FWU_SESSION_RECEIVING || s.owner != link)
  {
    return done(FWU_NO_SESSION);
  }
  s.quietS = 0U;
  if (plat->isSensing())
  {
    return done(FWU_REFUSED_SENSING); /* the session stays: End again later */
  }
  if (s.nextOffset != s.length)
  {
    return done(FWU_BAD_LENGTH);
  }
  /* everything the boot stage checks before it would start the image, so a
   * bad image costs nothing more than this download */
  if (!plat->flash->read(base + FWU_IMAGE_HEADER_OFFSET, &hdr, sizeof(hdr))
      || ShimFwu_checkHeader(&hdr, FWU_IMAGE_MAX_BYTES, FWU_APP_ADDR) != FWU_HDR_OK
      || hdr.imageLength != s.length || hdr.imageCrc32 != s.crc
      || !vectorsSane(base, s.length) || !imageCrcInFlash(base, s.length, &crc)
      || crc != s.crc)
  {
    abandonDownload();
    return done(FWU_BAD_IMAGE);
  }
  /* the image's own version, not only what Start said */
  if (belowFloor(hdr.verMajor, hdr.verMinor, hdr.verPatch))
  {
    abandonDownload();
    return done(FWU_REFUSED_BELOW_FLOOR);
  }
  if (!s.allowOlder && readRunningHeader(&running)
      && compareVersion(hdr.verMajor, hdr.verMinor, hdr.verPatch,
             running.verMajor, running.verMinor, running.verPatch)
          < 0)
  {
    abandonDownload();
    return done(FWU_REFUSED_OLDER);
  }
  if (!batteryOk())
  {
    return done(FWU_REFUSED_BATTERY); /* the session stays: End again once charged */
  }
  if (!append(FWU_REC_INSTALL, (fwu_loc_t) s.dest, 0U, s.crc, s.length))
  {
    /* the write may have landed all the same: take the image back out of
     * the records, so the boot stage cannot install what the host was told
     * failed */
    abandonDownload();
    return done(FWU_FLASH_ERROR);
  }
  s.state = FWU_SESSION_VERIFIED;
  s.resetInS = FWU_RESET_DELAY_S;
  return done(FWU_OK);
}

fwu_result_code_t ShimFwu_sessionAbort(fwu_link_t link)
{
  if (s.state == FWU_SESSION_IDLE || s.owner != link)
  {
    return done(FWU_NO_SESSION);
  }
  if (s.state == FWU_SESSION_VERIFIED)
  {
    return done(FWU_BUSY); /* too late: the install is recorded, the reset is coming */
  }
  if (s.state == FWU_SESSION_RECEIVING)
  {
    abandonDownload();
  }
  else
  {
    endSession(); /* a backup stops; the next Start begins it again */
  }
  return done(FWU_OK);
}

uint16_t ShimFwu_sessionStatus(uint8_t *dst)
{
  fwu_image_header_t running;
  bool haveRunning = readRunningHeader(&running);

  if (s.state == FWU_SESSION_RECEIVING || s.state == FWU_SESSION_BACKUP)
  {
    s.quietS = 0U; /* any command keeps the session, Status included */
  }
  dst[0] = (uint8_t) s.state;
  dst[1] = (uint8_t) s.lastCode;
  putU32(&dst[2], s.nextOffset);
  dst[6] = rec.lastResult;
  if (!haveRunning)
  {
    dst[7] = 2U;
  }
  else if (rec.trialActive && rec.trialCrc == running.imageCrc32)
  {
    dst[7] = 1U;
  }
  else if (rec.confirmedValid && rec.confirmedCrc == running.imageCrc32)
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
  dst[1] = FWU_LAYOUT_COPY_INSTALL;
  dst[2] = (uint8_t) bootVersion;
  dst[3] = (uint8_t) (bootVersion >> 8);
  putU32(&dst[4], FWU_IMAGE_MAX_BYTES);
  dst[8] = (uint8_t) maxBlock;
  dst[9] = (uint8_t) (maxBlock >> 8);
  dst[10] = 0U;
  dst[11] = 0U;
  return FWU_CAPABILITY_REPLY_LEN;
}

void ShimFwu_sessionRun(void)
{
  uint8_t quad[FWU_FLASH_WRITE_SIZE];
  uint32_t base = areaAddr(s.backupDest);
  uint32_t len = rec.confirmedLength;

  if (s.state != FWU_SESSION_BACKUP)
  {
    return;
  }
  /* sensing comes first: the backup stops and the next Start begins it again
   * (sensing turns USB off anyway) */
  if (plat->isSensing())
  {
    endSession();
    s.lastCode = FWU_REFUSED_SENSING;
    return;
  }

  if (s.backupOffset < len)
  {
    for (uint32_t p = 0U; p < BACKUP_PAGES_PER_RUN && s.backupOffset < len; p++)
    {
      if (!plat->flash->erasePage(base + s.backupOffset))
      {
        backupFailed(FWU_FLASH_ERROR);
        return;
      }
      for (uint32_t i = 0U; i < FWU_FLASH_PAGE_SIZE && s.backupOffset < len; i += FWU_FLASH_WRITE_SIZE)
      {
        if (!plat->flash->read(FWU_APP_ADDR + s.backupOffset, quad, sizeof(quad))
            || !plat->flash->write16(base + s.backupOffset, quad))
        {
          backupFailed(FWU_FLASH_ERROR);
          return;
        }
        s.backupOffset += FWU_FLASH_WRITE_SIZE;
      }
    }
    plat->queueRun();
    return;
  }

  /* the check, a few pages at a time */
  uint32_t to = s.crcOffset + CRC_PAGES_PER_RUN * FWU_FLASH_PAGE_SIZE;
  if (to > len)
  {
    to = len;
  }
  if (!imageCrcPart(base, s.crcOffset, to, &s.crcSoFar))
  {
    backupFailed(FWU_FLASH_ERROR);
    return;
  }
  s.crcOffset = to;
  if (s.crcOffset < len)
  {
    plat->queueRun();
    return;
  }
  if (s.crcSoFar != rec.confirmedCrc)
  {
    backupFailed(FWU_FLASH_ERROR);
    return;
  }
  append(FWU_REC_BACKUP_DONE, (fwu_loc_t) s.backupDest, 0U, rec.confirmedCrc, len);
  endSession(); /* the host's next Start goes ahead */
  s.lastCode = FWU_OK;
}

void ShimFwu_sessionTick1s(void)
{
  if (s.state == FWU_SESSION_VERIFIED)
  {
    if (plat->isSensing())
    {
      return; /* the reset waits until logging or streaming stops */
    }
    if (!batteryOk())
    {
      return; /* external power went after End: the copy waits for charge */
    }
    if (s.resetInS == 0U || --s.resetInS == 0U)
    {
      plat->reset();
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
      abandonDownload();
    }
  }
  else if (s.state == FWU_SESSION_BACKUP && ++s.quietS >= FWU_SESSION_TIMEOUT_S)
  {
    endSession(); /* nobody is waiting for it: the next Start begins it again */
  }
  if (s.recordsFailed && s.state == FWU_SESSION_IDLE && !plat->isSensing())
  {
    plat->restartForRecords();
  }
}

bool ShimFwu_sessionActive(void)
{
  return s.state != FWU_SESSION_IDLE;
}

void ShimFwu_sessionHealthy(void)
{
  fwu_image_header_t running;

  ShimFwu_scan(plat->flash, &store, &rec);
  if (rec.trialActive && readRunningHeader(&running) && running.imageCrc32 == rec.trialCrc)
  {
    append(FWU_REC_CONFIRM, FWU_LOC_APP, 0U, rec.trialCrc, rec.trialLength);
  }
}

#endif /* SHIMMER3R || SHIMMER_HOST_TEST */
