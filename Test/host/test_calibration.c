/*
 * Host-side test for the length and offset bounds in
 * Calibration/shimmer_calibration.c.
 *
 * Built against the stub platform in Test/host/stubs - see stubs/README.md.
 * Run by .github/workflows/host-tests.yml.
 *
 * WHAT THIS IS FOR. The calibration dump is a 1024-byte blob that arrives from
 * outside the firmware: a Bluetooth host writes it in 128-byte chunks
 * (SET_CALIB_DUMP), the SD card's calibration file is read back into it at
 * boot, and every record inside it carries its own length byte. Each of those
 * lengths used to size a memcpy() or memset() with nothing to check it against
 * the buffer behind it. A host, or a corrupt card, could write past the
 * calibration RAM or the caller's sc_t, or hang file2Ram on a dead card.
 *
 * Every case below drives one of those bounds from both sides: the largest
 * input that is still accepted, and the smallest that is not. Each one fails
 * with its fix taken out.
 *
 * HOW AN OVERFLOW IS SEEN WITHOUT CAUSING ONE. A broken build would write past
 * an object, and a test of that is only as good as what it can observe safely.
 * So:
 *   - a caller's sc_t sits in guarded_sc_t, with a guard band straight after
 *     it, and the test checks the band;
 *   - the fake SD card below never copies past the calibration RAM. It counts
 *     the bytes a read asked for there instead, and it ends a read loop that
 *     would otherwise never stop.
 *
 * Built TWICE, once per platform. The RAM is 1024 bytes on both, but it is
 * sized from a different header on each (the literal on Shimmer3,
 * INFOMEM_CALIB_SIZE on Shimmer3R), the two read the SD file's size from
 * different FatFs releases, and they seed different default sensors.
 *
 * WHY THE GUARD BELOW - do not remove it. Both consuming firmware projects add
 * this repository as a source-path root with no exclusions, so every .c file
 * under it is compiled into the firmware. This file defines main(). Without the
 * guard it collides with the firmware's own main() at link time, in both the
 * STM32 and the MSP430 build. Only the host-test build passes
 * -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "host_stubs.h"
#include "host_test.h"
#include "log_and_stream_includes.h"
#include "shimmer_definitions.h" /* DEVICE_VER, as the module itself includes it */

#if defined(SHIMMER3)
#define PLATFORM_NAME "Shimmer3"
#else
#define PLATFORM_NAME "Shimmer3R"
#endif

#define RAM_MAX     SHIMMER_CALIB_RAM_MAX
#define CHUNK       SHIMMER_CALIB_COPY_SIZE
#define HDR         SC_OFFSET_SENSOR_DATA /* a record's 12-byte header */
#define IMU_LEN     SC_DATA_LEN_STD_IMU_CALIB

/* The record the cases read and write. SC_SENSOR_HOST_ECG is declared on both
 * platforms and seeded on neither, so it is never among the defaults. */
#define TEST_SENSOR SC_SENSOR_HOST_ECG

/* The sensor whose calibration the config bytes keep in lnAccelCalib, and the
 * range configBytesToCalibDump files it under once reset() has zeroed the
 * config bytes (Shimmer3R's lnAccelRange is then 0). */
#if defined(SHIMMER3)
#define LN_ACCEL_SENSOR SC_SENSOR_ANALOG_ACCEL
#define LN_ACCEL_RANGE  SC_SENSOR_RANGE_ANALOG_ACCEL
#else
#define LN_ACCEL_SENSOR SC_SENSOR_LSM6DSV_ACCEL
#define LN_ACCEL_RANGE  0
#endif

/* The buffer SET_CALIB_DUMP chunks are staged in. The module keeps it as a
 * plain global with no accessor; a refused chunk must leave it alone, so the
 * suite looks at it directly. */
extern uint8_t shimmerCalib_ramTemp[SHIMMER_CALIB_RAM_MAX];
/* Padding records, there only to move the next one to a chosen offset. */
#define FILLER_ID 0xFFF0
#define GUARD     0x5A

/* --- building a dump -------------------------------------------------------- */

static uint8_t *ram(void)
{
  return ShimCalib_getBytesPtr();
}

/* The dump's length field counts the bytes after its own two. */
static void setLenField(uint8_t *dump, uint16_t len)
{
  dump[SC_OFFSET_LENGTH_L] = len & 0xFF;
  dump[SC_OFFSET_LENGTH_H] = len >> 8;
}

static uint16_t ramLenField(void)
{
  return (uint16_t) (ram()[SC_OFFSET_LENGTH_L] | (ram()[SC_OFFSET_LENGTH_H] << 8));
}

/* One record at `at`: header, then a payload counting up from `first`. Written
 * only as far as the end of the RAM, so a record can be placed to run off it. */
static void
putRecord(uint8_t *dump, uint16_t at, uint16_t id, uint8_t range, uint8_t dataLen, uint8_t first)
{
  uint8_t rec[HDR + 255];
  unsigned i;

  memset(rec, 0, sizeof(rec));
  rec[SC_OFFSET_SENSOR_ID_L] = id & 0xFF;
  rec[SC_OFFSET_SENSOR_ID_H] = id >> 8;
  rec[SC_OFFSET_SENSOR_RANGE] = range;
  rec[SC_OFFSET_SENSOR_LENGTH] = dataLen;
  for (i = 0; i < dataLen; i++)
  {
    rec[HDR + i] = (uint8_t) (first + i);
  }
  for (i = 0; (i < HDR + (unsigned) dataLen) && (at + i < RAM_MAX); i++)
  {
    dump[at + i] = rec[i];
  }
}

/* Pad with filler records from the first record slot up to `end`, so the next
 * record starts there. A record is 12 to 267 bytes, so `end` must be the first
 * slot itself or at least 12 bytes past it. */
static void fillTo(uint8_t *dump, uint16_t end)
{
  uint16_t at = SC_OFFSET_FIRST_SENSOR;

  while (at < end)
  {
    uint16_t rec = end - at;
    if (rec > HDR + 255)
    {
      rec = HDR + 255;
      if (end - at - rec < HDR)
      {
        rec = end - at - HDR;
      }
    }
    putRecord(dump, at, FILLER_ID, 0, (uint8_t) (rec - HDR), 0x33);
    at += rec;
  }
}

/* A dump holding nothing but its 10-byte header, and zeros after it. */
static void ramEmpty(void)
{
  memset(ram(), 0, RAM_MAX);
  setLenField(ram(), SC_OFFSET_FIRST_SENSOR - 2);
}

static int allBytes(const uint8_t *p, unsigned n, uint8_t value)
{
  unsigned i;

  for (i = 0; i < n; i++)
  {
    if (p[i] != value)
    {
      return 0;
    }
  }
  return 1;
}

static int isRamp(const uint8_t *p, unsigned n, uint8_t first)
{
  unsigned i;

  for (i = 0; i < n; i++)
  {
    if (p[i] != (uint8_t) (first + i))
    {
      return 0;
    }
  }
  return 1;
}

/* --- a caller's sc_t, with a guard band behind it ---------------------------- */

typedef struct
{
  sc_t sc;
  uint8_t after[256];
} guarded_sc_t;

/* The guard band only means something if it starts where sc_t ends. */
_Static_assert(offsetof(guarded_sc_t, after) == sizeof(sc_t),
    "the guard band must follow sc_t directly");
_Static_assert(sizeof(sc_t) == HDR + SHIMMER_CALIB_DATA_MAX,
    "sc_t is a record header and SHIMMER_CALIB_DATA_MAX payload bytes");

/* A caller asking for TEST_SENSOR, range 0, into a slot of `slotLen` bytes.
 * Timestamp and payload start as 0xAA, so anything left unwritten shows. */
static void guardInit(guarded_sc_t *g, uint8_t slotLen)
{
  memset(&g->sc, 0xAA, sizeof(g->sc));
  memset(g->after, GUARD, sizeof(g->after));
  g->sc.id = TEST_SENSOR;
  g->sc.range = 0;
  g->sc.data_len = slotLen;
}

static int guardIntact(const guarded_sc_t *g)
{
  return allBytes(g->after, sizeof(g->after), GUARD);
}

/* --- a fake SD card ----------------------------------------------------------- *
 * FatFs as ShimCalib_file2Ram() uses it: one calibration file, read in chunks.
 * Shimmer3 (FatFs R0.08b) takes the file size from FIL; Shimmer3R (R0.12c)
 * takes it from f_stat(). Both are served from card.fileLen.
 * --------------------------------------------------------------------------- */

#define CARD_FILE_MAX    2048
/* A file read here takes at most a dozen reads. Past this many, the module is
 * looping on a card that has stopped answering. */
#define CARD_READ_BUDGET 64

static struct
{
  uint8_t file[CARD_FILE_MAX];
  uint32_t fileLen;
  uint8_t present;
  /* 0: every read succeeds. Otherwise every read from this one (1-based) on
   * returns failWith with nothing read - the card has gone away. */
  uint32_t failFromRead;
  FRESULT failWith;
  /* f_stat() fails, leaving a size that is not the file's (Shimmer3R). */
  uint8_t failStat;
  uint32_t reads;
  uint32_t closes;
  /* Opens for writing, and f_write calls: ShimCalib_ram2File() at work. */
  uint32_t writeOpens;
  uint32_t writes;
  /* The last write open's mode, and the file pointer at each f_truncate()
   * (with how many came before the file was closed). */
  BYTE writeMode;
  uint32_t truncates;
  uint32_t truncatesBeforeClose;
  uint32_t truncatedAt;
  /* Bytes a read was asked to put past the end of the calibration RAM. */
  uint32_t pastRamEnd;
  /* Set when CARD_READ_BUDGET ran out: the read loop would not have ended. */
  uint8_t stuck;
  /* The card's power (DEV-1746): Board_setSdPower(1) and Board_sd2Mcu() calls,
   * the power-ons of Shimmer3 and Shimmer3R, LogAndStream_sdPowerOffForMcu()
   * calls, and how often FatFs was asked to open something on a card that was
   * off. */
  uint32_t railOns;
  uint32_t bringUps;
  uint32_t powerOffs;
  uint32_t opensWhileOff;
  char path[64];
} card;

void Board_setSdPower(uint8_t state)
{
  if (state)
  {
    card.railOns++;
  }
  shimmerStatus.sdPowerOn = state;
}

/* As the Shimmer3R's: it ends with the card powered */
void Board_sd2Mcu(void)
{
  card.bringUps++;
  shimmerStatus.sdPowerOn = 1;
}

/* log_and_stream_common.c's, which the suite does not link */
void LogAndStream_sdPowerOffForMcu(void)
{
  card.powerOffs++;
  shimmerStatus.sdPowerOn = 0;
}

static void cardReset(void)
{
  memset(&card, 0, sizeof(card));
  card.failWith = FR_DISK_ERR;
}

/* A calibration file of `len` bytes: a dump whose length field says so, then a
 * byte pattern that shows where every byte came from. */
static void cardInsert(uint32_t len)
{
  uint32_t i;

  for (i = 0; i < len; i++)
  {
    card.file[i] = (uint8_t) (i * 7U + 3U);
  }
  setLenField(card.file, (uint16_t) (len - 2U));
  card.fileLen = len;
  card.present = 1;
}

#if defined(SHIMMER3)
FRESULT f_opendir(DIRS *dp, const TCHAR *path)
#else
FRESULT f_opendir(DIR *dp, const TCHAR *path)
#endif
{
  (void) dp;
  card.opensWhileOff += !shimmerStatus.sdPowerOn;
  return (strcmp(path, "/Calibration") == 0) ? FR_OK : FR_NO_PATH;
}

FRESULT f_mkdir(const TCHAR *path)
{
  (void) path;
  return FR_OK;
}

FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode)
{
  card.opensWhileOff += !shimmerStatus.sdPowerOn;
  snprintf(card.path, sizeof(card.path), "%s", path);
  memset(fp, 0, sizeof(*fp));
  if (mode & FA_WRITE)
  {
    card.writeOpens++; /* ShimCalib_ram2File(), counted but not modelled */
    card.writeMode = mode;
    return FR_OK;
  }
  if (!card.present)
  {
    return FR_NO_FILE;
  }
#if defined(SHIMMER3)
  fp->fsize = card.fileLen;
#endif
  return FR_OK;
}

FRESULT f_stat(const TCHAR *path, FILINFO *fno)
{
  (void) path;
  if (card.failStat)
  {
    /* What a caller that ignores the result would then read as the size. */
    fno->fsize = 0x7FFFFFFF;
    return FR_DISK_ERR;
  }
  fno->fsize = card.fileLen;
  return card.present ? FR_OK : FR_NO_FILE;
}

FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br)
{
  uintptr_t ramStart = (uintptr_t) ShimCalib_getBytesPtr();
  uintptr_t at = (uintptr_t) buff - ramStart;
  UINT n = btr;
  UINT keep;

  *br = 0;
  card.reads++;
  if (card.reads > CARD_READ_BUDGET)
  {
    card.stuck = 1;
    fp->fptr = card.fileLen; /* end the loop, so the suite reports */
    return FR_DISK_ERR;
  }
  if (card.failFromRead && (card.reads >= card.failFromRead))
  {
    return card.failWith;
  }

  if (n > card.fileLen - fp->fptr)
  {
    n = (UINT) (card.fileLen - fp->fptr);
  }
  /* Every read here targets the calibration RAM. Copy only the part that is
   * inside it and count the rest, so a broken build reports an overrun rather
   * than committing one. */
  keep = n;
  if (at >= RAM_MAX)
  {
    keep = 0;
  }
  else if (at + n > RAM_MAX)
  {
    keep = (UINT) (RAM_MAX - at);
  }
  card.pastRamEnd += n - keep;
  memcpy(buff, card.file + fp->fptr, keep);
  fp->fptr += n;
  *br = n;
  return FR_OK;
}

FRESULT f_write(FIL *fp, const void *buff, UINT btw, UINT *bw)
{
  (void) buff;
  card.writes++;
  fp->fptr += btw;
  *bw = btw;
  return FR_OK;
}

FRESULT f_truncate(FIL *fp)
{
  card.truncates++;
  if (card.closes == 0)
  {
    card.truncatesBeforeClose++;
  }
  card.truncatedAt = (uint32_t) fp->fptr;
  return FR_OK;
}

FRESULT f_close(FIL *fp)
{
  (void) fp;
  card.closes++;
  return FR_OK;
}

/* --- the cases ---------------------------------------------------------------- */

/* Power-on state: the firmware defaults in the RAM, no transfer under way, an
 * empty card slot. */
static void reset(void)
{
  hostStub_reset();
  cardReset();
  ShimSdPower_init();
  ShimCalib_init();
  ShimCalib_ramTempInit();
}

/*
 * GET_CALIB_DUMP. Out-of-range requests are answered with zeros, and the
 * length to zero is the host's. The caller's buffer is sized for the 128 bytes
 * a chunk can be, so a length above that must not be zeroed in full.
 */
static void test_ram_read_bounds(void)
{
  uint8_t buf[256];
  unsigned i;

  testCase("test_ram_read_bounds");
  reset();
  for (i = 0; i < RAM_MAX; i++)
  {
    ram()[i] = (uint8_t) (i ^ 0x5AU);
  }

  memset(buf, 0xAA, sizeof(buf));
  expectU("a read ending on the last byte succeeds",
      ShimCalib_ramRead(buf, CHUNK, RAM_MAX - CHUNK), 0);
  expectX("from its offset", buf[0], (uint8_t) ((RAM_MAX - CHUNK) ^ 0x5AU));
  expectX("to the RAM's last byte", buf[CHUNK - 1], (uint8_t) ((RAM_MAX - 1) ^ 0x5AU));
  expectX("and writes no further", buf[CHUNK], 0xAA);

  memset(buf, 0xAA, sizeof(buf));
  expectU("a read ending past the RAM is refused",
      ShimCalib_ramRead(buf, CHUNK, RAM_MAX - CHUNK + 1), 1);
  expectTrue("and answered with zeros", allBytes(buf, CHUNK, 0));
  expectX("only for its length", buf[CHUNK], 0xAA);

  memset(buf, 0xAA, sizeof(buf));
  expectU("a 129-byte read is refused", ShimCalib_ramRead(buf, CHUNK + 1, 0), 1);
  expectTrue("its first 128 bytes are zeroed", allBytes(buf, CHUNK, 0));
  expectX("but not the 129th", buf[CHUNK], 0xAA);

  memset(buf, 0xAA, sizeof(buf));
  expectU("a 255-byte read is refused", ShimCalib_ramRead(buf, 255, 0), 1);
  expectTrue("nothing past 128 bytes is zeroed", allBytes(buf + CHUNK, 255 - CHUNK, 0xAA));
}

/*
 * SET_CALIB_DUMP, first chunk. Its length field sets how many bytes the
 * transfer will copy into the 1024-byte RAM when it completes, so a dump that
 * would not fit is refused at the start. A field of 0xFFFF used to wrap the
 * 16-bit expected size to 1 and commit the dump on the spot.
 */
static void test_ram_write_declared_length(void)
{
  uint8_t chunk[CHUNK];
  uint8_t before[RAM_MAX];

  testCase("test_ram_write_declared_length");
  reset();
  memcpy(before, ram(), RAM_MAX);
  memset(chunk, 0x42, sizeof(chunk));

  setLenField(chunk, RAM_MAX - 1); /* 1023 + its own 2 = 1025 */
  expectX("a dump declaring 1025 bytes is refused",
      ShimCalib_ramWrite(chunk, sizeof(chunk), 0), 0xFF);

  setLenField(chunk, 0xFFFF);
  expectX("a dump declaring 65537 bytes is refused",
      ShimCalib_ramWrite(chunk, sizeof(chunk), 0), 0xFF);

  /* The other end: the field has to cover the 8-byte version header after
   * it. A shorter dump would have that header stamped outside it, and its
   * next appended record written over it. */
  setLenField(chunk, SC_OFFSET_FIRST_SENSOR - 3);
  expectX("a dump declaring 7 bytes, short of its version header, is refused",
      ShimCalib_ramWrite(chunk, sizeof(chunk), 0), 0xFF);
  setLenField(chunk, 0);
  expectX("and so is one declaring 0", ShimCalib_ramWrite(chunk, sizeof(chunk), 0), 0xFF);
  expectTrue("and the calibration RAM is untouched", memcmp(before, ram(), RAM_MAX) == 0);

  setLenField(chunk, SC_OFFSET_FIRST_SENSOR - 2);
  expectU(
      "a dump of just the header, 8 bytes, is accepted and completes at once",
      ShimCalib_ramWrite(chunk, SC_OFFSET_FIRST_SENSOR, 0), 1);
  expectU("its length field reads back as 8", ramLenField(), SC_OFFSET_FIRST_SENSOR - 2);

  setLenField(chunk, RAM_MAX - 2);
  expectU("a dump declaring exactly 1024 bytes is accepted",
      ShimCalib_ramWrite(chunk, sizeof(chunk), 0), 0);
}

/*
 * SET_CALIB_DUMP, a chunk past the start with no transfer in progress. With
 * none under way the expected total is 0, so such a chunk used to "complete" a
 * transfer at once: an empty copy, then the old dump re-applied to the
 * configuration and saved again. It is refused, and the staging buffer is not
 * written, and nothing reaches the configuration or the SD header. Three ways
 * to get there: a stray chunk before any transfer, the chunk after a refused
 * start, and one after a finished transfer. A proper transfer still goes
 * through after them.
 */
static void test_ram_write_no_transfer(void)
{
  static uint8_t ramBefore[RAM_MAX];
  static uint8_t stagingBefore[RAM_MAX];
  static gConfigBytes configBefore;
  static uint8_t sdHeadBefore[SD_HEAD_SIZE];
  static uint8_t image[CHUNK];
  gConfigBytes *config;
  uint8_t chunk[CHUNK];

  testCase("test_ram_write_no_transfer");
  reset();
  memset(chunk, 0x42, sizeof(chunk));
  /* A completed transfer copies the dump on into the configuration bytes and
   * the SD header. Mark both so that a refused chunk visibly reached neither. */
  config = ShimConfig_getStoredConfig();
  memset(config, 0xEE, sizeof(*config));
  memset(ShimSdHead_getSdHeadText(), 0xEE, SD_HEAD_SIZE);
  memcpy(&configBefore, config, sizeof(configBefore));
  memcpy(sdHeadBefore, ShimSdHead_getSdHeadText(), SD_HEAD_SIZE);

  memcpy(ramBefore, ram(), RAM_MAX);
  memcpy(stagingBefore, shimmerCalib_ramTemp, RAM_MAX);
  expectX("a chunk at offset 128 before any transfer is refused",
      ShimCalib_ramWrite(chunk, CHUNK, CHUNK), 0xFF);
  expectX("and so is one at offset 2", ShimCalib_ramWrite(chunk, CHUNK, 2), 0xFF);
  expectTrue("the staging buffer is untouched",
      memcmp(stagingBefore, shimmerCalib_ramTemp, RAM_MAX) == 0);
  expectTrue("and so is the calibration RAM", memcmp(ramBefore, ram(), RAM_MAX) == 0);
  expectTrue("and the config bytes",
      memcmp(&configBefore, config, sizeof(configBefore)) == 0);
  expectTrue("and the SD header",
      memcmp(sdHeadBefore, ShimSdHead_getSdHeadText(), SD_HEAD_SIZE) == 0);

  /* A start declaring too much is refused, and that leaves no transfer open. */
  setLenField(chunk, RAM_MAX - 1);
  expectX("an oversized start is refused", ShimCalib_ramWrite(chunk, CHUNK, 0), 0xFF);
  memcpy(stagingBefore, shimmerCalib_ramTemp, RAM_MAX);
  memset(chunk, 0x43, sizeof(chunk));
  expectX("the chunk after a refused start is refused",
      ShimCalib_ramWrite(chunk, CHUNK, CHUNK), 0xFF);
  expectTrue("without touching the staging buffer",
      memcmp(stagingBefore, shimmerCalib_ramTemp, RAM_MAX) == 0);
  expectTrue("or the calibration RAM", memcmp(ramBefore, ram(), RAM_MAX) == 0);

  expectTrue("or the config bytes",
      memcmp(&configBefore, config, sizeof(configBefore)) == 0);
  expectTrue("or the SD header",
      memcmp(sdHeadBefore, ShimSdHead_getSdHeadText(), SD_HEAD_SIZE) == 0);

  /* After all those refusals a proper transfer still goes through. A 128-byte
   * dump completes in its one chunk, and closes the transfer. */
  memset(image, 0, sizeof(image));
  setLenField(image, CHUNK - 2);
  fillTo(image, CHUNK);
  expectU("a one-chunk dump from offset 0 still completes",
      ShimCalib_ramWrite(image, CHUNK, 0), 1);
  expectTrue("and lands in the calibration RAM",
      memcmp(ram() + SC_OFFSET_FIRST_SENSOR, image + SC_OFFSET_FIRST_SENSOR, CHUNK - SC_OFFSET_FIRST_SENSOR)
          == 0);
  memcpy(ramBefore, ram(), RAM_MAX);
  memcpy(stagingBefore, shimmerCalib_ramTemp, RAM_MAX);
  expectX("a chunk after a finished transfer is refused",
      ShimCalib_ramWrite(chunk, CHUNK, CHUNK), 0xFF);
  expectTrue("without touching the staging buffer",
      memcmp(stagingBefore, shimmerCalib_ramTemp, RAM_MAX) == 0);
  expectTrue("or the calibration RAM", memcmp(ramBefore, ram(), RAM_MAX) == 0);
}

/*
 * SET_CALIB_DUMP, a start without its whole length header. The dump's first
 * two bytes are its declared length. A start that does not carry both - length
 * 0 or 1 at offset 0, or any start at offset 1 - used to take the missing byte
 * from the staging buffer, which still holds the previous transfer, and open a
 * transfer of that stale length. Such a start is refused, and it closes any
 * transfer in progress.
 *
 * A start that does carry the header clears what the previous transfer left in
 * the staging buffer. Completion counts bytes received, not bytes covered, so a
 * host that repeats a chunk can complete a transfer with a gap in it, and that
 * gap used to commit the previous dump's bytes.
 */
static void test_ram_write_start_header(void)
{
  static uint8_t image[RAM_MAX];
  uint8_t chunk[CHUNK];
  const uint16_t total = 300; /* declared 298 + the 2 length bytes */

  testCase("test_ram_write_start_header");
  reset();
  memset(chunk, 0x66, sizeof(chunk));

  /* Leave a 300-byte transfer open, with its header in the staging buffer. */
  memset(image, 0x55, sizeof(image));
  setLenField(image, total - 2);
  expectU("a 300-byte transfer starts", ShimCalib_ramWrite(image, CHUNK, 0), 0);

  expectX("a zero-length start is refused", ShimCalib_ramWrite(chunk, 0, 0), 0xFF);
  expectX("and it closes the open transfer",
      ShimCalib_ramWrite(image + CHUNK, CHUNK, CHUNK), 0xFF);
  expectX("a one-byte start is refused", ShimCalib_ramWrite(chunk, 1, 0), 0xFF);
  expectX("so is a start at offset 1", ShimCalib_ramWrite(chunk, CHUNK, 1), 0xFF);

  /* A start too long for any chunk fails the range check before the rest, and
   * it closes an open transfer just the same. */
  expectU("another 300-byte transfer starts", ShimCalib_ramWrite(image, CHUNK, 0), 0);
  expectX("a 129-byte start is refused", ShimCalib_ramWrite(image, CHUNK + 1, 0), 0xFF);
  expectX("and it closes the open transfer as well",
      ShimCalib_ramWrite(image + CHUNK, CHUNK, CHUNK), 0xFF);

  /* A whole 300-byte dump of 0x55 goes through... */
  expectU("chunk 1 of the 0x55 dump", ShimCalib_ramWrite(image, CHUNK, 0), 0);
  expectU("chunk 2", ShimCalib_ramWrite(image + CHUNK, CHUNK, CHUNK), 0);
  expectU("chunk 3 completes it",
      ShimCalib_ramWrite(image + 2 * CHUNK, total - 2 * CHUNK, 2 * CHUNK), 1);
  expectTrue("its tail is in the RAM", allBytes(ram() + 2 * CHUNK, total - 2 * CHUNK, 0x55));

  /* ...then a 300-byte dump of 0x66 whose second chunk is sent twice and whose
   * third never is. It completes on byte count, and its unwritten tail is zero,
   * not the 0x55 dump's. */
  memset(image, 0x66, sizeof(image));
  setLenField(image, total - 2);
  expectU("chunk 1 of the 0x66 dump", ShimCalib_ramWrite(image, CHUNK, 0), 0);
  expectU("chunk 2", ShimCalib_ramWrite(image + CHUNK, CHUNK, CHUNK), 0);
  expectU("chunk 2 again completes it on count",
      ShimCalib_ramWrite(image + CHUNK, CHUNK, CHUNK), 1);
  expectTrue("its second chunk is in the RAM", allBytes(ram() + CHUNK, CHUNK, 0x66));
  expectTrue("and the tail it never sent is zero, not the old dump's",
      allBytes(ram() + 2 * CHUNK, total - 2 * CHUNK, 0));
}

/* SET_CALIB_DUMP, the transfer that should go through: chunks at increasing
 * offsets, committed when the declared length has arrived. */
static void test_ram_write_multi_chunk(void)
{
  static uint8_t image[RAM_MAX];
  sc_t sc;
  unsigned i;

  testCase("test_ram_write_multi_chunk");
  reset();

  /* 300 bytes: one record, then a filler to the end. */
  memset(image, 0, sizeof(image));
  setLenField(image, 300 - 2);
  putRecord(image, SC_OFFSET_FIRST_SENSOR, TEST_SENSOR, 1, IMU_LEN, 0x60);
  putRecord(image, SC_OFFSET_FIRST_SENSOR + HDR + IMU_LEN, FILLER_ID, 0,
      300 - (SC_OFFSET_FIRST_SENSOR + HDR + IMU_LEN) - HDR, 0x33);

  expectU("chunk 1 of 3 is taken", ShimCalib_ramWrite(image, CHUNK, 0), 0);
  expectU("chunk 2 of 3 is taken", ShimCalib_ramWrite(image + CHUNK, CHUNK, CHUNK), 0);
  expectU("chunk 3 completes the dump",
      ShimCalib_ramWrite(image + 2 * CHUNK, 300 - 2 * CHUNK, 2 * CHUNK), 1);
  expectU("its length field is the host's", ramLenField(), 300 - 2);
  expectTrue("every record byte arrived",
      memcmp(ram() + SC_OFFSET_FIRST_SENSOR, image + SC_OFFSET_FIRST_SENSOR, 300 - SC_OFFSET_FIRST_SENSOR)
          == 0);
  expectX("and the version bytes are the firmware's own",
      ram()[SC_OFFSET_VER_HW_ID_L], DEVICE_VER & 0xFF);

  memset(&sc, 0, sizeof(sc));
  sc.id = TEST_SENSOR;
  sc.range = 1;
  sc.data_len = IMU_LEN;
  expectU("the record reads back", ShimCalib_singleSensorRead(&sc), 0);
  expectTrue("with its payload", isRamp(sc.data.raw, IMU_LEN, 0x60));

  /* The largest dump there is, eight full chunks, still goes through. */
  memset(image, 0, sizeof(image));
  setLenField(image, RAM_MAX - 2);
  fillTo(image, RAM_MAX);
  for (i = 0; i < RAM_MAX / CHUNK - 1; i++)
  {
    expectU("a chunk of the 1024-byte dump is taken",
        ShimCalib_ramWrite(image + i * CHUNK, CHUNK, (uint16_t) (i * CHUNK)), 0);
  }
  expectU("the eighth chunk completes a 1024-byte dump",
      ShimCalib_ramWrite(image + RAM_MAX - CHUNK, CHUNK, RAM_MAX - CHUNK), 1);
  expectU("whose length field is 1022", ramLenField(), RAM_MAX - 2);
}

/*
 * The change count the dock's CALIB_DUMP reply carries (DEV-1826). A host pages
 * the image 128 bytes at a time and compares the count on every page, so the
 * count has to move on every change to the image: a record rewritten or
 * appended (the per-sensor Bluetooth writes), a dump committed (Bluetooth's
 * SET_CALIB_DUMP), the card's file loaded. Reads, a refused write and a dump
 * still arriving must leave it, or a host would read the image again for
 * nothing.
 */
static void test_ram_change_count(void)
{
  static uint8_t image[RAM_MAX];
  guarded_sc_t g;
  uint8_t buf[CHUNK];
  uint8_t c;
  unsigned i;

  testCase("test_ram_change_count");
  reset();
  ramEmpty();
  putRecord(ram(), SC_OFFSET_FIRST_SENSOR, TEST_SENSOR, 0, IMU_LEN, 0x10);
  setLenField(ram(), SC_OFFSET_FIRST_SENSOR + HDR + IMU_LEN - 2);

  c = ShimCalib_getRamChangeCount();
  ShimCalib_ramRead(buf, CHUNK, 0);
  ShimCalib_ramRead(buf, CHUNK, RAM_MAX);
  expectU("reads, in range or not, leave it", ShimCalib_getRamChangeCount(), c);

  guardInit(&g, IMU_LEN);
  memset(g.sc.ts, 0, sizeof(g.sc.ts));
  memset(g.sc.data.raw, 0x22, sizeof(g.sc.data.raw));
  expectU("a record is rewritten", ShimCalib_singleSensorWrite(&g.sc), 0);
  expectU("which moves it by one", ShimCalib_getRamChangeCount(), (uint8_t) (c + 1));

  g.sc.range = 1;
  expectU("a record is appended", ShimCalib_singleSensorWrite(&g.sc), 0);
  expectU("which moves it again", ShimCalib_getRamChangeCount(), (uint8_t) (c + 2));

  c = ShimCalib_getRamChangeCount();
  fillTo(ram(), RAM_MAX);
  setLenField(ram(), RAM_MAX - 2);
  g.sc.range = 2;
  expectU("a record that does not fit is refused", ShimCalib_singleSensorWrite(&g.sc), 1);
  expectU("and leaves it", ShimCalib_getRamChangeCount(), c);

  memset(image, 0, sizeof(image));
  setLenField(image, 300 - 2);
  fillTo(image, 300);
  expectU("chunk 1 of 3 is taken", ShimCalib_ramWrite(image, CHUNK, 0), 0);
  expectU("chunk 2 of 3 is taken", ShimCalib_ramWrite(image + CHUNK, CHUNK, CHUNK), 0);
  expectU("a dump still arriving leaves it", ShimCalib_getRamChangeCount(), c);
  expectU("chunk 3 completes the dump",
      ShimCalib_ramWrite(image + 2 * CHUNK, 300 - 2 * CHUNK, 2 * CHUNK), 1);
  expectU("which moves it by one", ShimCalib_getRamChangeCount(), (uint8_t) (c + 1));

  c = ShimCalib_getRamChangeCount();
  expectU("a chunk with no transfer under way is refused",
      ShimCalib_ramWrite(image + CHUNK, CHUNK, CHUNK), 0xFF);
  expectU("and leaves it", ShimCalib_getRamChangeCount(), c);

  cardInsert(300);
  setLenField(card.file, 300 - 2);
  expectU("the card's file is loaded", ShimCalib_file2Ram(), 0);
  expectU("which moves it by one", ShimCalib_getRamChangeCount(), (uint8_t) (c + 1));

  /* Eight bits: it wraps, and only whether it moved means anything. */
  c = ShimCalib_getRamChangeCount();
  ramEmpty();
  g.sc.range = 0;
  for (i = 0; i < 256; i++)
  {
    ShimCalib_singleSensorWrite(&g.sc);
  }
  expectU("256 writes later it has wrapped to where it was",
      ShimCalib_getRamChangeCount(), c);
}

/*
 * singleSensorRead, the slot. The caller's data_len is the size of the slot it
 * copies the result into - InfoMem, the SD header, a BT response - so it is
 * the most that may come back, whatever length the record's own byte claims.
 * And no slot can be larger than the sc_t it lives in.
 */
static void test_single_sensor_read_slot(void)
{
  guarded_sc_t g;

  testCase("test_single_sensor_read_slot");
  reset();
  ramEmpty();
  putRecord(ram(), SC_OFFSET_FIRST_SENSOR, TEST_SENSOR, 0, 40, 0x70);
  setLenField(ram(), SC_OFFSET_FIRST_SENSOR + HDR + 40 - 2);

  guardInit(&g, IMU_LEN);
  expectU("a 40-byte record is found", ShimCalib_singleSensorRead(&g.sc), 0);
  expectU("into a 21-byte slot it reads back as 21 bytes", g.sc.data_len, IMU_LEN);
  expectTrue("the record's first 21", isRamp(g.sc.data.raw, IMU_LEN, 0x70));
  expectX("the slot's spare byte is untouched", g.sc.data.raw[IMU_LEN], 0xAA);
  expectTrue("and nothing past the caller's sc_t is written", guardIntact(&g));

  guardInit(&g, 255);
  expectU("into a 255-byte slot it is found", ShimCalib_singleSensorRead(&g.sc), 0);
  expectU("cut to the 22 bytes sc_t holds", g.sc.data_len, SHIMMER_CALIB_DATA_MAX);
  expectTrue("and nothing past the caller's sc_t is written", guardIntact(&g));
}

/* singleSensorRead, the RAM end. A record placed so its payload runs off the
 * end of the 1024-byte RAM is read only as far as the RAM goes. */
static void test_single_sensor_read_ram_end(void)
{
  guarded_sc_t g;
  const uint16_t at = 1000; /* payload at 1012-1032; the RAM ends at 1023 */

  testCase("test_single_sensor_read_ram_end");
  reset();
  ramEmpty();
  fillTo(ram(), at);
  putRecord(ram(), at, TEST_SENSOR, 0, IMU_LEN, 0x40);
  setLenField(ram(), RAM_MAX - 2);

  guardInit(&g, IMU_LEN);
  expectU("a record running off the RAM is found", ShimCalib_singleSensorRead(&g.sc), 0);
  expectU("its payload is cut at the RAM end", g.sc.data_len, RAM_MAX - (at + HDR));
  expectTrue("to the bytes that are there",
      isRamp(g.sc.data.raw, RAM_MAX - (at + HDR), 0x40));
  expectTrue("and zeros for the rest of the slot",
      allBytes(g.sc.data.raw + (RAM_MAX - (at + HDR)), IMU_LEN - (RAM_MAX - (at + HDR)), 0));

  /* A record whose 12-byte header itself is cut by the end is not a record. */
  ramEmpty();
  fillTo(ram(), RAM_MAX - 8);
  putRecord(ram(), RAM_MAX - 8, TEST_SENSOR, 0, IMU_LEN, 0x40);
  setLenField(ram(), RAM_MAX - 2);

  guardInit(&g, IMU_LEN);
  expectU("a record with only 8 header bytes in the RAM is not matched",
      ShimCalib_singleSensorRead(&g.sc), 1);
  expectTrue("and the slot reads as zeros", allBytes(g.sc.data.raw, IMU_LEN, 0));
}

/*
 * singleSensorRead and singleSensorWrite, the declared end. The dump is as long
 * as its own length field says, and that can end well before the RAM does.
 * What lies after it is not part of the dump: the rest of an earlier, longer
 * dump, or of a calibration file longer than its own length field. So a record
 * whose payload runs past the declared end is read, and updated, only up to it.
 */
static void test_single_sensor_declared_end(void)
{
  guarded_sc_t g;
  const uint16_t data = SC_OFFSET_FIRST_SENSOR + HDR;
  const uint16_t inDump = 5; /* payload bytes inside the declared length */
  unsigned i;

  testCase("test_single_sensor_declared_end");
  reset();
  ramEmpty();
  putRecord(ram(), SC_OFFSET_FIRST_SENSOR, TEST_SENSOR, 0, IMU_LEN, 0x40);
  setLenField(ram(), data + inDump - 2);

  guardInit(&g, IMU_LEN);
  expectU("a record cut by the declared end is found",
      ShimCalib_singleSensorRead(&g.sc), 0);
  expectU("its payload is cut at the declared end", g.sc.data_len, inDump);
  expectTrue("to the bytes inside the dump", isRamp(g.sc.data.raw, inDump, 0x40));
  expectTrue("and zeros for the rest of the slot, not the bytes after the dump",
      allBytes(g.sc.data.raw + inDump, IMU_LEN - inDump, 0));

  guardInit(&g, IMU_LEN);
  for (i = 0; i < sizeof(g.sc.data.raw); i++)
  {
    g.sc.data.raw[i] = (uint8_t) (0xC0 + i);
  }
  expectU("the same record is updated", ShimCalib_singleSensorWrite(&g.sc), 0);
  expectTrue("inside the dump", isRamp(ram() + data, inDump, 0xC0));
  expectTrue("but not past its declared end",
      isRamp(ram() + data + inDump, IMU_LEN - inDump, (uint8_t) (0x40 + inDump)));
  expectU("and the dump keeps its length", ramLenField(), data + inDump - 2);
}

/* singleSensorRead, a sensor the dump does not hold. It reads back as the
 * all-zero block and the all-zero timestamp of a default calibration. The
 * timestamp used to be left as it was, and the SD header got stack bytes. */
static void test_single_sensor_read_missing(void)
{
  guarded_sc_t g;

  testCase("test_single_sensor_read_missing");
  reset(); /* the defaults, which never include TEST_SENSOR */

  guardInit(&g, IMU_LEN);
  expectU("a sensor missing from the dump is not found",
      ShimCalib_singleSensorRead(&g.sc), 1);
  expectTrue("its timestamp reads as zero", allBytes(g.sc.ts, SC_TIMESTAMP_LENGTH, 0));
  expectTrue("and its payload too", allBytes(g.sc.data.raw, IMU_LEN, 0));
  expectU("at the slot's length", g.sc.data_len, IMU_LEN);
}

/*
 * singleSensorWrite, a new record. It is appended only if all of it fits in
 * the RAM; a full dump keeps what it has. A record claiming a payload larger
 * than sc_t holds is refused too, because the append copies that many bytes
 * out of the caller's sc_t.
 */
static void test_single_sensor_write_full_ram(void)
{
  static uint8_t before[RAM_MAX];
  guarded_sc_t g;
  /* The largest dump a 33-byte record still fits: 2 + 989 + 33 = 1024. */
  const uint16_t fitsLen = RAM_MAX - 2 - (HDR + IMU_LEN);

  testCase("test_single_sensor_write_full_ram");
  reset();

  ramEmpty();
  fillTo(ram(), fitsLen + 2);
  setLenField(ram(), fitsLen);
  guardInit(&g, IMU_LEN);
  memset(g.sc.ts, 0, sizeof(g.sc.ts));
  memset(g.sc.data.raw, 0x21, sizeof(g.sc.data.raw));
  expectU("a record that exactly fills the RAM is appended",
      ShimCalib_singleSensorWrite(&g.sc), 0);
  expectU("and the dump is full", ramLenField(), RAM_MAX - 2);
  expectTrue("with its payload in the last 21 bytes",
      allBytes(ram() + RAM_MAX - IMU_LEN, IMU_LEN, 0x21));

  ramEmpty();
  fillTo(ram(), 1000 + 2);
  setLenField(ram(), 1000);
  memcpy(before, ram(), RAM_MAX);
  expectU("a record that does not fit is refused", ShimCalib_singleSensorWrite(&g.sc), 1);
  expectU("the dump keeps its length", ramLenField(), 1000);
  expectTrue("and its bytes", memcmp(before, ram(), RAM_MAX) == 0);

  ramEmpty();
  g.sc.data_len = SHIMMER_CALIB_DATA_MAX + 1;
  expectU("a record longer than sc_t holds is refused",
      ShimCalib_singleSensorWrite(&g.sc), 1);
  expectU("and not appended", ramLenField(), SC_OFFSET_FIRST_SENSOR - 2);
}

/*
 * singleSensorWrite, an existing record. The new payload is copied over the
 * old one for the length the STORED record gives, and that length came from a
 * host or the SD card. It is capped at the caller's payload (data_len), and
 * that at what the caller's sc_t holds; a longer stored record keeps the rest
 * of its bytes.
 */
static void test_single_sensor_write_stored_length(void)
{
  guarded_sc_t g;
  const uint16_t data = SC_OFFSET_FIRST_SENSOR + HDR;
  unsigned i;

  testCase("test_single_sensor_write_stored_length");
  reset();
  ramEmpty();
  putRecord(ram(), SC_OFFSET_FIRST_SENSOR, TEST_SENSOR, 0, 200, 0);
  memset(ram() + data, 0x11, 200);
  setLenField(ram(), data + 200 - 2);

  guardInit(&g, IMU_LEN);
  for (i = 0; i < SC_TIMESTAMP_LENGTH; i++)
  {
    g.sc.ts[i] = (uint8_t) (i + 1);
  }
  for (i = 0; i < sizeof(g.sc.data.raw); i++)
  {
    g.sc.data.raw[i] = (uint8_t) (0xC0 + i);
  }
  expectU("the stored 200-byte record is updated", ShimCalib_singleSensorWrite(&g.sc), 0);
  expectTrue("with the caller's timestamp",
      memcmp(ram() + SC_OFFSET_FIRST_SENSOR + SC_OFFSET_SENSOR_TIMESTAMP, g.sc.ts, SC_TIMESTAMP_LENGTH)
          == 0);
  expectTrue("and the caller's 21 payload bytes", isRamp(ram() + data, IMU_LEN, 0xC0));
  expectTrue("but nothing past the caller's payload",
      allBytes(ram() + data + IMU_LEN, 200 - IMU_LEN, 0x11));

  /* A caller claiming more than sc_t holds is still held to sc_t. */
  memset(ram() + data, 0x11, 200);
  guardInit(&g, 255);
  for (i = 0; i < sizeof(g.sc.data.raw); i++)
  {
    g.sc.data.raw[i] = (uint8_t) (0xC0 + i);
  }
  expectU("a 255-byte payload claim still updates the record",
      ShimCalib_singleSensorWrite(&g.sc), 0);
  expectTrue("with the 22 bytes sc_t holds",
      isRamp(ram() + data, SHIMMER_CALIB_DATA_MAX, 0xC0));
  expectTrue("and nothing from past the caller's sc_t",
      allBytes(ram() + data + SHIMMER_CALIB_DATA_MAX, 200 - SHIMMER_CALIB_DATA_MAX, 0x11));
}

/*
 * singleSensorWrite, the RAM end. With the dump declaring the whole 1024-byte
 * RAM, its declared end is the RAM end, so a record whose payload runs off the
 * end is updated up to the last RAM byte and no further. This pins the bound at
 * the boundary where the two ends coincide. A write past the RAM itself cannot
 * be watched here - what lies after the array is the toolchain's choice - so
 * the bound is pinned against regression by test_single_sensor_declared_end,
 * where the declared end falls inside the RAM and an overrun shows in it.
 */
static void test_single_sensor_write_ram_end(void)
{
  guarded_sc_t g;
  const uint16_t at = 1000; /* payload at 1012-1032; the RAM ends at 1023 */
  unsigned i;

  testCase("test_single_sensor_write_ram_end");
  reset();
  ramEmpty();
  fillTo(ram(), at);
  putRecord(ram(), at, TEST_SENSOR, 0, IMU_LEN, 0x40);
  setLenField(ram(), RAM_MAX - 2);

  guardInit(&g, IMU_LEN);
  for (i = 0; i < sizeof(g.sc.data.raw); i++)
  {
    g.sc.data.raw[i] = (uint8_t) (0xC0 + i);
  }
  expectU("a record running off the RAM is updated",
      ShimCalib_singleSensorWrite(&g.sc), 0);
  expectTrue("up to the last RAM byte",
      isRamp(ram() + at + HDR, RAM_MAX - (at + HDR), 0xC0));
  expectTrue("with the record's header left as it was",
      ram()[at + SC_OFFSET_SENSOR_LENGTH] == IMU_LEN);
}

/*
 * file2Ram, a file larger than the RAM. The size is whatever is on the card,
 * and the read used to run on to the end of the file, past the calibration
 * RAM. It stops at the RAM's 1024 bytes. What is then kept depends on the
 * file's own length field, taken before it is clamped to the RAM: a dump that
 * fits the RAM, with more bytes after it in the file, is read and kept; a
 * dump declared larger than the RAM can only have been read in part, so the
 * RAM is rebuilt as boot builds it instead, and the card is left alone.
 */
static void test_file2ram_truncates(void)
{
  static uint8_t before[RAM_MAX];
  static uint8_t booted[RAM_MAX];

  testCase("test_file2ram_truncates");
  reset();

  memcpy(before, ram(), RAM_MAX);
  expectU("a missing file is reported", ShimCalib_file2Ram(), 1);
  expectTrue("and leaves the defaults", memcmp(before, ram(), RAM_MAX) == 0);

  /* A 1500-byte file holding a whole 1024-byte dump, then more. */
  cardInsert(1500);
  setLenField(card.file, RAM_MAX - 2);
  expectU("a 1500-byte file is read", ShimCalib_file2Ram(), 0);
  expectStr("from the file named for the MAC", card.path, "/Calibration/calib_5A1C");
  expectU("no read reaches past the calibration RAM", card.pastRamEnd, 0);
  expectU("which takes eight 128-byte reads", card.reads, RAM_MAX / CHUNK);
  expectTrue("and keeps the 1024-byte dump it declares",
      memcmp(ram(), card.file, RAM_MAX) == 0);
  expectU("the file is closed", card.closes, 1);

  /* The same file declaring all 1500 of its bytes as the dump - and a field of
   * 0xFFFF, which clamps to the same 1022 - is more than the RAM holds. */
  reset();
  ShimCalib_init();
  ShimCalib_initFromConfigBytesAll();
  memcpy(booted, ram(), RAM_MAX);
  cardInsert(1500);
  expectU("a file declaring a 1500-byte dump still reports success",
      ShimCalib_file2Ram(), 0);
  expectU("and still reads no further than the RAM", card.pastRamEnd, 0);
  expectTrue("but the RAM is rebuilt as boot builds it",
      memcmp(booted, ram(), RAM_MAX) == 0);
  expectU("and nothing is written to the card", card.writeOpens, 0);

  reset();
  cardInsert(1500);
  setLenField(card.file, 0xFFFF);
  expectU("a file declaring 0xFFFF reports success", ShimCalib_file2Ram(), 0);
  expectTrue("and is rebuilt the same way", memcmp(booted, ram(), RAM_MAX) == 0);
}

/*
 * file2Ram, a card that stops answering part-way. A failed read leaves the
 * file pointer where it was, and the loop, which runs until the pointer
 * reaches the file size, used to spin there for ever. So does a read that
 * succeeds with nothing in it, which is what a file shorter than its directory
 * entry gives. Either one ends the read.
 *
 * The RAM then holds part of a file, and the callers would apply it to the
 * configuration. So it is rebuilt from the configuration bytes instead, the
 * way boot builds it before it reads the file: ShimCalib_init(), then
 * ShimCalib_initFromConfigBytesAll(). And file2Ram still reports success,
 * because on failure its callers write the RAM back to the card, over a file
 * that may read cleanly next time.
 */
static void test_file2ram_failed_read(void)
{
  static const FRESULT failures[] = { FR_DISK_ERR, FR_OK };
  static const char *const names[]
      = { "test_file2ram_failed_read (FR_DISK_ERR)", "test_file2ram_failed_read (FR_OK, 0 bytes)" };
  static uint8_t booted[RAM_MAX];
  gConfigBytes *config;
  sc_t sc;
  unsigned f;
  unsigned i;

  for (f = 0; f < sizeof(failures) / sizeof(failures[0]); f++)
  {
    testCase(names[f]);
    reset();

    /* A calibration in the config bytes, for the rebuild to carry over. */
    config = ShimConfig_getStoredConfig();
    for (i = 0; i < sizeof(config->lnAccelCalib.rawBytes); i++)
    {
      config->lnAccelCalib.rawBytes[i] = (uint8_t) (0x30 + i);
    }
    /* What boot builds from that configuration, before any file is read. */
    ShimCalib_init();
    ShimCalib_initFromConfigBytesAll();
    memcpy(booted, ram(), RAM_MAX);

    cardInsert(300);
    card.failFromRead = 2;
    card.failWith = failures[f];

    expectU("file2Ram still reports success", ShimCalib_file2Ram(), 0);
    expectFalse("does not leave the read loop spinning", card.stuck);
    expectU("the read stops at it", card.reads, 2);
    expectU("and the file is closed", card.closes, 1);

    expectTrue("the RAM is rebuilt as boot builds it", memcmp(booted, ram(), RAM_MAX) == 0);
    expectFalse("with nothing of the file's first chunk",
        memcmp(ram(), card.file, CHUNK) == 0);
    expectTrue("its length field is the rebuilt dump's, not the file's",
        ramLenField() != 300 - 2);
    expectX("its version bytes are the firmware's",
        ram()[SC_OFFSET_VER_HW_ID_L], DEVICE_VER & 0xFF);

    memset(&sc, 0xAA, sizeof(sc));
    sc.id = LN_ACCEL_SENSOR;
    sc.range = 0;
    sc.data_len = IMU_LEN;
    expectU("the config bytes' accel calibration is in it",
        ShimCalib_singleSensorRead(&sc), 0);
    expectTrue("with their payload", isRamp(sc.data.raw, IMU_LEN, 0x30));
    expectTrue("and the zero timestamp of a boot rebuild",
        allBytes(sc.ts, SC_TIMESTAMP_LENGTH, 0));

    expectU("nothing is opened for writing on the card", card.writeOpens, 0);
    expectU("and nothing written to it", card.writes, 0);
  }
}

/*
 * file2Ram, a file whose length field is too short for its own version
 * header. The file reads cleanly, but a dump declaring fewer than 8 bytes has
 * its header outside itself, so it is not a dump the firmware can use or save
 * back. It is handled like a failed read: the RAM is rebuilt as boot builds
 * it, the call still reports success, and the card is left alone.
 */
static void test_file2ram_short_header(void)
{
  static uint8_t booted[RAM_MAX];

  testCase("test_file2ram_short_header");
  reset();
  ShimCalib_init();
  ShimCalib_initFromConfigBytesAll();
  memcpy(booted, ram(), RAM_MAX);

  cardInsert(300);
  setLenField(card.file, SC_OFFSET_FIRST_SENSOR - 3); /* 7, one short */

  expectU("file2Ram reports success", ShimCalib_file2Ram(), 0);
  expectTrue("the RAM is rebuilt as boot builds it", memcmp(booted, ram(), RAM_MAX) == 0);
  expectU("with the rebuilt dump's length field, not the file's 7", ramLenField(),
      (uint16_t) ((booted[SC_OFFSET_LENGTH_H] << 8) | booted[SC_OFFSET_LENGTH_L]));
  expectU("nothing is opened for writing on the card", card.writeOpens, 0);
}

/*
 * file2Ram, a file shorter than the dump it declares. The RAM is cleared before
 * the read, so whatever the file did not supply reads as zero, and a dump
 * missing its tail - or a file of one byte, whose second length byte is that
 * zero - would be applied as if it were whole. Each is handled like a failed
 * read: the RAM is rebuilt as boot builds it, the call still reports success,
 * and the card is left alone.
 */
static void test_file2ram_truncated(void)
{
  static uint8_t booted[RAM_MAX];
  static const uint32_t lens[] = { 1, 200 };
  static const char *const names[]
      = { "test_file2ram_truncated (1 byte of an 8-byte dump)",
          "test_file2ram_truncated (200 of 300 bytes)" };
  static const uint16_t declared[] = { SC_OFFSET_FIRST_SENSOR - 2, 300 - 2 };
  unsigned c;

  for (c = 0; c < sizeof(lens) / sizeof(lens[0]); c++)
  {
    testCase(names[c]);
    reset();
    ShimCalib_init();
    ShimCalib_initFromConfigBytesAll();
    memcpy(booted, ram(), RAM_MAX);

    cardInsert(300);
    setLenField(card.file, declared[c]);
    card.fileLen = lens[c];

    expectU("file2Ram reports success", ShimCalib_file2Ram(), 0);
    expectTrue("the RAM is rebuilt as boot builds it", memcmp(booted, ram(), RAM_MAX) == 0);
    expectU("nothing is opened for writing on the card", card.writeOpens, 0);
  }

  /* The same file read whole is taken. */
  reset();
  cardInsert(300);
  expectU("a 300-byte file declaring 300 is read", ShimCalib_file2Ram(), 0);
  expectTrue("into the RAM",
      memcmp(ram() + SC_OFFSET_FIRST_SENSOR, card.file + SC_OFFSET_FIRST_SENSOR, 300 - SC_OFFSET_FIRST_SENSOR)
          == 0);
}

#if defined(SHIMMER3R)
/*
 * file2Ram on Shimmer3R, f_stat() failing. The read loop runs to the size
 * f_stat() reports, and the result was not checked, so a failure left the
 * loop running to whatever FILINFO held - here 2 GB. It is handled like a
 * failed read: nothing is read, the RAM is rebuilt as boot builds it, the
 * call still reports success, and the card is left alone.
 */
static void test_file2ram_stat_fails(void)
{
  static uint8_t booted[RAM_MAX];

  testCase("test_file2ram_stat_fails");
  reset();
  ShimCalib_init();
  ShimCalib_initFromConfigBytesAll();
  memcpy(booted, ram(), RAM_MAX);

  cardInsert(300);
  card.failStat = 1;

  expectU("file2Ram reports success", ShimCalib_file2Ram(), 0);
  expectU("nothing is read to a size f_stat() did not give", card.reads, 0);
  expectFalse("and the read loop does not spin", card.stuck);
  expectU("the file is closed", card.closes, 1);
  expectTrue("the RAM is rebuilt as boot builds it", memcmp(booted, ram(), RAM_MAX) == 0);
  expectU("nothing is opened for writing on the card", card.writeOpens, 0);
}
#endif

/* What the dump holds for the low-noise accel. Returns 0 if found. */
static uint8_t readLnAccel(sc_t *sc)
{
  sc->id = LN_ACCEL_SENSOR;
  sc->range = LN_ACCEL_RANGE;
  sc->data_len = IMU_LEN;
  return ShimCalib_singleSensorRead(sc);
}

/*
 * configBytesToCalibDump promotes a config-byte block into the dump only if
 * the block is not all 0xFF, InfoMem's erased value. The scan ran from byte 21
 * down to byte 1 of the 21-byte block: it read the first byte of the block
 * after it, and never byte 0. lnAccelCalib is followed by gyroCalib, so:
 *   - an erased block followed by a written one was promoted, and its 21 bytes
 *     of 0xFF replaced the seed;
 *   - a block written only in byte 0, followed by an erased one, was not.
 */
static void test_config_block_scan(void)
{
  gConfigBytes *config;
  uint8_t seed[IMU_LEN];
  sc_t sc;

  testCase("test_config_block_scan");
  reset();
  config = ShimConfig_getStoredConfig();
  expectU("gyroCalib starts where lnAccelCalib ends",
      (unsigned) (config->gyroCalib.rawBytes - config->lnAccelCalib.rawBytes), IMU_LEN);
  expectU("the seed has a low-noise accel record", readLnAccel(&sc), 0);
  memcpy(seed, sc.data.raw, IMU_LEN);

  memset(config->lnAccelCalib.rawBytes, 0xFF, IMU_LEN);
  memset(config->gyroCalib.rawBytes, 0x00, IMU_LEN);
  ShimCalib_configBytesToCalibDump(LN_ACCEL_SENSOR, 1);
  expectU("erased block, written block after it: the record is still there",
      readLnAccel(&sc), 0);
  expectTrue("and still the seed, not 0xFF", memcmp(sc.data.raw, seed, IMU_LEN) == 0);

  reset();
  config = ShimConfig_getStoredConfig();
  memset(config->lnAccelCalib.rawBytes, 0xFF, IMU_LEN);
  config->lnAccelCalib.rawBytes[0] = 0x12;
  memset(config->gyroCalib.rawBytes, 0xFF, IMU_LEN);
  ShimCalib_configBytesToCalibDump(LN_ACCEL_SENSOR, 1);
  expectU("block written only in byte 0: there is a record", readLnAccel(&sc), 0);
  expectTrue("and it is the block",
      memcmp(sc.data.raw, config->lnAccelCalib.rawBytes, IMU_LEN) == 0);
}

/* --- InfoMem written over Bluetooth in chunks (DEV-1562) ---------------------- */

/* The six calibration blocks in the config bytes, and the sensor each one's
 * dump record belongs to. reset() zeroes the config bytes, so every range is
 * 0 and each record is filed under range 0. */
static const struct
{
  uint16_t id;
  uint16_t at;
  const char *name;
} chunkBlocks[] = {
#if defined(SHIMMER3)
  { SC_SENSOR_ANALOG_ACCEL, NV_LN_ACCEL_CALIBRATION, "LN accel" },
  { SC_SENSOR_MPU9X50_ICM20948_GYRO, NV_GYRO_CALIBRATION, "gyro" },
  { SC_SENSOR_LSM303_MAG, NV_MAG_CALIBRATION, "mag" },
  { SC_SENSOR_LSM303_ACCEL, NV_WR_ACCEL_CALIBRATION, "WR accel" },
  { SC_SENSOR_MPU9X50_ICM20948_ACCEL, NV_ALT_ACCEL_CALIBRATION, "alt accel" },
  { SC_SENSOR_MPU9X50_ICM20948_MAG, NV_ALT_MAG_CALIBRATION, "alt mag" },
#else
  { SC_SENSOR_LSM6DSV_ACCEL, NV_LN_ACCEL_CALIBRATION, "LN accel" },
  { SC_SENSOR_LSM6DSV_GYRO, NV_GYRO_CALIBRATION, "gyro" },
  { SC_SENSOR_LIS2MDL_MAG, NV_MAG_CALIBRATION, "mag" },
  { SC_SENSOR_LIS2DW12_ACCEL, NV_WR_ACCEL_CALIBRATION, "WR accel" },
  { SC_SENSOR_ADXL371_ACCEL, NV_ALT_ACCEL_CALIBRATION, "alt accel" },
  { SC_SENSOR_LIS3MDL_MAG, NV_ALT_MAG_CALIBRATION, "alt mag" },
#endif
};
#define N_CHUNK_BLOCKS \
  ((unsigned) (sizeof(chunkBlocks) / sizeof(chunkBlocks[0])))
#define GYRO_BLOCK 1

/* Calibration set `base` is a ramp per block, distinct between blocks, so a
 * byte that lands in the wrong block or keeps another set's value shows. Bases
 * 0x00 and 0x80 keep every byte below 0xFF, the erased value. */
#define OLD_SET    0x00
#define NEW_SET    0x80

static uint8_t blockFirst(unsigned b, uint8_t base)
{
  return (uint8_t) (base + b * IMU_LEN);
}

static void putBlocks(uint8_t *image, uint8_t base)
{
  unsigned b, i;

  for (b = 0; b < N_CHUNK_BLOCKS; b++)
  {
    for (i = 0; i < IMU_LEN; i++)
    {
      image[chunkBlocks[b].at + i] = (uint8_t) (blockFirst(b, base) + i);
    }
  }
}

/* Boot with calibration set `base` in InfoMem: the config bytes hold it and
 * initFromConfigBytesAll copies it into the dump. `image` gets the config
 * bytes, for a test to edit and write back. */
static void bootWithBlocks(uint8_t *image, uint8_t base)
{
  gConfigBytes *config;

  reset();
  config = ShimConfig_getStoredConfig();
  putBlocks(config->rawBytes, base);
  ShimCalib_initFromConfigBytesAll();
  memcpy(image, config->rawBytes, STOREDCONFIG_SIZE);
}

/* The dump's record for block b holds the block as set `base` has it. */
static int dumpBlockIs(unsigned b, uint8_t base)
{
  sc_t sc;

  sc.id = chunkBlocks[b].id;
  sc.range = 0;
  sc.data_len = IMU_LEN;
  return (ShimCalib_singleSensorRead(&sc) == 0)
      && isRamp(sc.data.raw, IMU_LEN, blockFirst(b, base));
}

static int configBlockIs(unsigned b, uint8_t base)
{
  return isRamp(&ShimConfig_getStoredConfig()->rawBytes[chunkBlocks[b].at],
      IMU_LEN, blockFirst(b, base));
}

/* One SET_INFOMEM chunk, as far as calibration goes (ShimBt_processCmd): the
 * bytes are stored, each block the chunk touched is copied into the dump, and
 * ShimSdHead_config2SdHead() then copies the dump back over every block. */
static void setInfomemChunk(const uint8_t *image, uint16_t offset, uint16_t len)
{
  memcpy(&ShimConfig_getStoredConfig()->rawBytes[offset], &image[offset], len);
  ShimCalib_configBytesWriteToCalibDump(offset, len, 0);
  ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(0);
}

/* The rule the handler followed before DEV-1562: the dump was updated only for
 * a chunk starting at 0 (blocks in bytes 0-127) or at 128 (bytes 128-255). */
static void setInfomemChunkOldRule(const uint8_t *image, uint16_t offset, uint16_t len)
{
  memcpy(&ShimConfig_getStoredConfig()->rawBytes[offset], &image[offset], len);
  if (offset == 0)
  {
    ShimCalib_configBytes0To127ToCalibDumpBytes(0);
  }
  else if (offset == 128)
  {
    ShimCalib_configBytes128To255ToCalibDumpBytes(0);
  }
  ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(0);
}

/* The whole image, in `chunk`-byte writes from offset 0, as a host sends it. */
static void setInfomemInChunks(const uint8_t *image,
    uint16_t chunk,
    void (*write)(const uint8_t *, uint16_t, uint16_t))
{
  uint16_t offset;

  for (offset = 0; offset < STOREDCONFIG_SIZE; offset += chunk)
  {
    uint16_t len = (STOREDCONFIG_SIZE - offset < chunk) ? STOREDCONFIG_SIZE - offset : chunk;
    write(image, offset, len);
  }
}

/* The handler finds the blocks by their InfoMem offsets. Each must be where
 * its config-bytes field is. */
static void test_infomem_block_offsets(void)
{
  gConfigBytes *config;

  testCase("test_infomem_block_offsets");
  reset();
  config = ShimConfig_getStoredConfig();
  expectU("NV_LN_ACCEL_CALIBRATION is lnAccelCalib",
      (unsigned) (config->lnAccelCalib.rawBytes - config->rawBytes), NV_LN_ACCEL_CALIBRATION);
  expectU("NV_GYRO_CALIBRATION is gyroCalib",
      (unsigned) (config->gyroCalib.rawBytes - config->rawBytes), NV_GYRO_CALIBRATION);
  expectU("NV_MAG_CALIBRATION is magCalib",
      (unsigned) (config->magCalib.rawBytes - config->rawBytes), NV_MAG_CALIBRATION);
  expectU("NV_WR_ACCEL_CALIBRATION is wrAccelCalib",
      (unsigned) (config->wrAccelCalib.rawBytes - config->rawBytes), NV_WR_ACCEL_CALIBRATION);
  expectU("NV_ALT_ACCEL_CALIBRATION is altAccelCalib",
      (unsigned) (config->altAccelCalib.rawBytes - config->rawBytes),
      NV_ALT_ACCEL_CALIBRATION);
  expectU("NV_ALT_MAG_CALIBRATION is altMagCalib",
      (unsigned) (config->altMagCalib.rawBytes - config->rawBytes), NV_ALT_MAG_CALIBRATION);
  expectU("the gyro block straddles the 64-byte chunk boundary",
      (NV_GYRO_CALIBRATION < 64) && (NV_GYRO_CALIBRATION + IMU_LEN > 64), 1);
}

/*
 * The bench case (DEV-1562): Shimmer Capture web writes InfoMem over BLE in
 * 64-byte chunks. Under the old rule the chunk at 64 was copied back over from
 * the dump, so the gyro block read back new up to byte 63 and old from 64 on,
 * and the mag and WR accel blocks, wholly in that chunk, read back old. The
 * next 64-byte write copied the mixed gyro block into the dump, so it stayed.
 */
static void test_infomem_64_byte_chunks(void)
{
  static uint8_t image[STOREDCONFIG_SIZE];
  unsigned b;
  unsigned split = 64 - NV_GYRO_CALIBRATION;

  testCase("test_infomem_64_byte_chunks");

  bootWithBlocks(image, OLD_SET);
  putBlocks(image, NEW_SET);
  setInfomemInChunks(image, 64, setInfomemChunkOldRule);
  expectTrue("old rule: gyro bytes before 64 are new",
      isRamp(&ShimConfig_getStoredConfig()->rawBytes[NV_GYRO_CALIBRATION],
          split, blockFirst(GYRO_BLOCK, NEW_SET)));
  expectTrue("old rule: gyro bytes from 64 on are old",
      isRamp(&ShimConfig_getStoredConfig()->rawBytes[64], IMU_LEN - split,
          (uint8_t) (blockFirst(GYRO_BLOCK, OLD_SET) + split)));
  expectTrue("old rule: the mag block is old", configBlockIs(2, OLD_SET));
  expectTrue("old rule: the WR accel block is old", configBlockIs(3, OLD_SET));
  setInfomemInChunks(image, 64, setInfomemChunkOldRule);
  expectTrue("old rule: a second write leaves the gyro block mixed",
      !configBlockIs(GYRO_BLOCK, NEW_SET) && !configBlockIs(GYRO_BLOCK, OLD_SET));

  bootWithBlocks(image, OLD_SET);
  putBlocks(image, NEW_SET);
  setInfomemInChunks(image, 64, setInfomemChunk);
  for (b = 0; b < N_CHUNK_BLOCKS; b++)
  {
    char what[80];

    snprintf(what, sizeof(what), "%s block is new in the config bytes",
        chunkBlocks[b].name);
    expectTrue(what, configBlockIs(b, NEW_SET));
    snprintf(what, sizeof(what), "%s block is new in the dump", chunkBlocks[b].name);
    expectTrue(what, dumpBlockIs(b, NEW_SET));
  }

  /* The repair: a unit left mixed by the old rule, written once more in
   * 64-byte chunks with the fix */
  bootWithBlocks(image, OLD_SET);
  putBlocks(image, NEW_SET);
  setInfomemInChunks(image, 64, setInfomemChunkOldRule);
  setInfomemInChunks(image, 64, setInfomemChunk);
  expectTrue("a mixed unit is repaired by one fixed 64-byte write",
      configBlockIs(GYRO_BLOCK, NEW_SET) && dumpBlockIs(GYRO_BLOCK, NEW_SET));
}

/*
 * Every chunk size a host could use, 1 to 128 bytes: each ends with every
 * block new in both the config bytes and the dump, as a 128-byte page write
 * does. Most of these sizes split some block across two or more chunks.
 */
static void test_infomem_any_chunk_size(void)
{
  static uint8_t image[STOREDCONFIG_SIZE];
  uint16_t chunk;
  unsigned b;

  testCase("test_infomem_any_chunk_size");
  for (chunk = 1; chunk <= 128; chunk++)
  {
    int ok = 1;
    char what[80];

    bootWithBlocks(image, OLD_SET);
    putBlocks(image, NEW_SET);
    setInfomemInChunks(image, chunk, setInfomemChunk);
    for (b = 0; b < N_CHUNK_BLOCKS; b++)
    {
      ok = ok && configBlockIs(b, NEW_SET) && dumpBlockIs(b, NEW_SET);
    }
    snprintf(what, sizeof(what), "%u-byte chunks: every block is new", (unsigned) chunk);
    expectTrue(what, ok);
  }
}

/*
 * Only the blocks a write touched are copied, so a write that touches none,
 * such as a sampling-rate change, leaves the dump's records and their
 * timestamps alone. The old rule restamped all four blocks of bytes 0-127 on
 * any write at offset 0, however short.
 */
static void test_infomem_chunk_touches_only_its_blocks(void)
{
  static uint8_t image[STOREDCONFIG_SIZE];
  sc_t sc;

  testCase("test_infomem_chunk_touches_only_its_blocks");
  bootWithBlocks(image, OLD_SET);
  hostStub_setTick(5000);

  expectU("bytes 0-33: no block", ShimCalib_configBytesWriteToCalibDump(0, 34, 0), 0);
  expectU("bytes 0-34: the LN accel block's first byte",
      ShimCalib_configBytesWriteToCalibDump(0, 35, 0), 1);
  expectU("bytes 0-63: LN accel and gyro",
      ShimCalib_configBytesWriteToCalibDump(0, 64, 0), 2);
  expectU("bytes 64-127: gyro, mag and WR accel",
      ShimCalib_configBytesWriteToCalibDump(64, 64, 0), 3);
  expectU("byte 117: the WR accel block's last byte",
      ShimCalib_configBytesWriteToCalibDump(117, 1, 0), 1);
  expectU("bytes 118-132: between the pages' blocks",
      ShimCalib_configBytesWriteToCalibDump(118, 15, 0), 0);
  expectU("bytes 128-191: alt accel and alt mag",
      ShimCalib_configBytesWriteToCalibDump(128, 64, 0), 2);
  expectU("bytes 192-255: no block", ShimCalib_configBytesWriteToCalibDump(192, 64, 0), 0);
  expectU("bytes 0-511 in 128-byte pages: all six",
      (unsigned) ShimCalib_configBytesWriteToCalibDump(0, 128, 0)
          + ShimCalib_configBytesWriteToCalibDump(128, 128, 0)
          + ShimCalib_configBytesWriteToCalibDump(256, 128, 0)
          + ShimCalib_configBytesWriteToCalibDump(384, 128, 0),
      N_CHUNK_BLOCKS);
  expectU("an empty write: no block", ShimCalib_configBytesWriteToCalibDump(60, 0, 0), 0);

  bootWithBlocks(image, OLD_SET);
  hostStub_setTick(5000);
  setInfomemChunk(image, 0, 16);
  setInfomemChunk(image, 192, 64);
  sc.id = chunkBlocks[GYRO_BLOCK].id;
  sc.range = 0;
  sc.data_len = IMU_LEN;
  expectU("after writes touching no block, the gyro record is there",
      ShimCalib_singleSensorRead(&sc), 0);
  expectTrue("with its boot timestamp still zero", allBytes(sc.ts, SC_TIMESTAMP_LENGTH, 0));

  setInfomemChunk(image, 64, 64);
  expectU("after a write touching it, the gyro record is there",
      ShimCalib_singleSensorRead(&sc), 0);
  expectFalse("restamped with the time of the write",
      allBytes(sc.ts, SC_TIMESTAMP_LENGTH, 0));
}

#if defined(SHIMMER3)
/* Config bytes holding a recognisable alt accel and alt mag block. */
static gConfigBytes *altBlocks(uint8_t altAccelRange)
{
  gConfigBytes *config = ShimConfig_getStoredConfig();
  unsigned i;

  config->altAccelRange = altAccelRange;
  for (i = 0; i < IMU_LEN; i++)
  {
    config->altAccelCalib.rawBytes[i] = (uint8_t) (0x30 + i);
    config->altMagCalib.rawBytes[i] = (uint8_t) (0x60 + i);
  }
  return config;
}

/* What GET_ALT_ACCEL/ALT_MAG_CALIBRATION answer: the dump's record under the
 * range ShimBt_replySingleSensorCalibCmd asks for. Returns 0 if found. */
static uint8_t readAlt(uint16_t id, uint8_t range, sc_t *sc)
{
  sc->id = id;
  sc->range = range;
  sc->data_len = IMU_LEN;
  return ShimCalib_singleSensorRead(sc);
}

/*
 * SET_ALT_ACCEL_CALIBRATION / SET_ALT_MAG_CALIBRATION, then the matching GET
 * (DEV-996). The SET stores the block in the config bytes and hands the
 * sensor id to configBytesToCalibDump. That had no case for either id on
 * Shimmer3, so the dump never held them and the GET answered 21 zeros.
 */
static void test_alt_blocks_reach_the_dump(void)
{
  sc_t sc;

  testCase("test_alt_blocks_reach_the_dump");
  reset();
  altBlocks(2);
  ShimCalib_configBytesToCalibDump(SC_SENSOR_MPU9X50_ICM20948_ACCEL, 0);
  ShimCalib_configBytesToCalibDump(SC_SENSOR_MPU9X50_ICM20948_MAG, 0);

  expectU("the alt accel block is in the dump under the alt accel range",
      readAlt(SC_SENSOR_MPU9X50_ICM20948_ACCEL, 2, &sc), 0);
  expectTrue("as written", isRamp(sc.data.raw, IMU_LEN, 0x30));
  expectU("the alt mag block is in the dump under range 0",
      readAlt(SC_SENSOR_MPU9X50_ICM20948_MAG, 0, &sc), 0);
  expectTrue("as written", isRamp(sc.data.raw, IMU_LEN, 0x60));
}

/*
 * The same blocks already in the config bytes at boot, written before a
 * reset: they reach the dump through initFromConfigBytesAll, so the GET still
 * answers them after a reboot, with the zero timestamp every block promoted
 * at boot carries.
 */
static void test_alt_blocks_at_boot(void)
{
  sc_t sc;

  testCase("test_alt_blocks_at_boot");
  reset();
  altBlocks(1);
  ShimCalib_initFromConfigBytesAll();

  expectU("the alt accel block is in the dump",
      readAlt(SC_SENSOR_MPU9X50_ICM20948_ACCEL, 1, &sc), 0);
  expectTrue("as stored", isRamp(sc.data.raw, IMU_LEN, 0x30));
  expectTrue("with a zero timestamp", allBytes(sc.ts, SC_TIMESTAMP_LENGTH, 0));
  expectU("and so is the alt mag block",
      readAlt(SC_SENSOR_MPU9X50_ICM20948_MAG, 0, &sc), 0);
  expectTrue("as stored", isRamp(sc.data.raw, IMU_LEN, 0x60));
}

/* An LSM303 mag block as the seed stores it (CALIBRATION §3): bias 0, the
 * three sensitivities as big-endian int16, then the int8 alignment matrix. */
static void magSeedBlock(uint8_t *out, uint16_t sxy, uint16_t sz, const int8_t align[9])
{
  memset(out, 0, 6);
  out[6] = sxy >> 8;
  out[7] = sxy & 0xFF;
  out[8] = sxy >> 8;
  out[9] = sxy & 0xFF;
  out[10] = sz >> 8;
  out[11] = sz & 0xFF;
  memcpy(out + 12, align, 9);
}

/* The LSM303DLHC's gains, codes 1 to 7 (±1.3 to ±8.1 gauss): X/Y, then Z. */
static const uint16_t dlhcMagSens[7][2] = {
  { 1100, 980 },
  { 855, 760 },
  { 670, 600 },
  { 450, 400 },
  { 400, 355 },
  { 330, 295 },
  { 230, 205 },
};
static const int8_t dlhcMagAlign[9] = { -100, 0, 0, 0, 100, 0, 0, 0, -100 };
/* The LSM303AH's X and Y are the LSM303DLHC's swapped and negated: a mirror
 * image, determinant -1, measured on the bench. */
static const int8_t ahMagAlign[9] = { 0, -100, 0, 100, 0, 0, 0, 0, -100 };

/*
 * The default LSM303 mag records: one for every range, 0 to 7 (DEV-985,
 * DEV-995). The seed loop ran 0 to 6 against gain codes 1 to 7, so range 7
 * (±8.1 gauss) had no record and range 0 fell through to ±8.1 gauss's
 * 230/230/205. Range 0 is the LSM303AH, the range the configuration forces on
 * every board without an LSM303DLHC: 667 LSB/gauss on every axis
 * (1.5 mgauss/LSB) and its own alignment.
 */
static void test_lsm303_mag_seed_every_range(void)
{
  uint8_t want[IMU_LEN];
  char what[96];
  uint8_t range;
  sc_t sc;

  testCase("test_lsm303_mag_seed_every_range");
  reset();
  for (range = 0; range <= SC_SENSOR_RANGE_LSM303_MAG_8_1G; range++)
  {
    if (range == SC_SENSOR_RANGE_LSM303AH_MAG_49G)
    {
      magSeedBlock(want, 667, 667, ahMagAlign);
    }
    else
    {
      magSeedBlock(want, dlhcMagSens[range - 1][0], dlhcMagSens[range - 1][1], dlhcMagAlign);
    }
    sc.id = SC_SENSOR_LSM303_MAG;
    sc.range = range;
    sc.data_len = IMU_LEN;
    snprintf(what, sizeof(what), "range %u has a default record", (unsigned) range);
    expectU(what, ShimCalib_singleSensorRead(&sc), 0);
    snprintf(what, sizeof(what), "range %u holds its part's datasheet seed", (unsigned) range);
    expectTrue(what, memcmp(sc.data.raw, want, IMU_LEN) == 0);
    snprintf(what, sizeof(what),
        "range %u carries the default's zero timestamp", (unsigned) range);
    expectTrue(what, allBytes(sc.ts, SC_TIMESTAMP_LENGTH, 0));
  }
}

/*
 * A new LSM303AH board, its InfoMem still erased (all 0xFF), at boot: the
 * configuration forces range 0, no block is promoted, so what
 * GET_MAG_CALIBRATION answers from the dump is range 0's seed.
 */
static void test_lsm303ah_mag_seed_at_boot(void)
{
  gConfigBytes *config;
  uint8_t want[IMU_LEN];
  sc_t sc;

  testCase("test_lsm303ah_mag_seed_at_boot");
  reset();
  config = ShimConfig_getStoredConfig();
  memset(config, 0xFF, sizeof(*config));
  config->magRange = SC_SENSOR_RANGE_LSM303AH_MAG_49G;
  ShimCalib_initFromConfigBytesAll();

  magSeedBlock(want, 667, 667, ahMagAlign);
  sc.id = SC_SENSOR_LSM303_MAG;
  sc.range = config->magRange;
  sc.data_len = IMU_LEN;
  expectU("the range in use has a record", ShimCalib_singleSensorRead(&sc), 0);
  expectTrue("the LSM303AH seed: 667 LSB/gauss, the LSM303AH's alignment",
      memcmp(sc.data.raw, want, IMU_LEN) == 0);
}

/* Store one LSM303 mag record as given. */
static void putMag(uint8_t range, const uint8_t *block, uint8_t tsByte)
{
  sc_t sc;

  sc.id = SC_SENSOR_LSM303_MAG;
  sc.range = range;
  sc.data_len = IMU_LEN;
  memset(sc.ts, tsByte, sizeof(sc.ts));
  memcpy(sc.data.raw, block, IMU_LEN);
  ShimCalib_singleSensorWrite(&sc);
}

static int magIs(uint8_t range, const uint8_t *block)
{
  sc_t sc;

  sc.id = SC_SENSOR_LSM303_MAG;
  sc.range = range;
  sc.data_len = IMU_LEN;
  return (ShimCalib_singleSensorRead(&sc) == 0)
      && (memcmp(sc.data.raw, block, IMU_LEN) == 0);
}

/*
 * A dump older firmware built, as it comes back from the SD card's
 * calibration file or InfoMem (DEV-985, DEV-995): mag records for ranges 0 to
 * 6, range 0 holding range 7's values. The repair gives range 0 the LSM303AH
 * seed and range 7 its own, leaves 1 to 6 alone, and the second pass finds
 * nothing to do.
 */
static void test_lsm303_mag_repair_old_dump(void)
{
  uint8_t old0[IMU_LEN], want[IMU_LEN];
  uint8_t range;

  testCase("test_lsm303_mag_repair_old_dump");
  reset();
  ramEmpty();
  magSeedBlock(old0, 230, 205, dlhcMagAlign);
  putMag(0, old0, 0);
  for (range = 1; range <= 6; range++)
  {
    magSeedBlock(want, dlhcMagSens[range - 1][0], dlhcMagSens[range - 1][1], dlhcMagAlign);
    putMag(range, want, 0);
  }

  expectU("the repair reports a change", ShimCalib_repairLsm303MagDefaults(), 1);
  magSeedBlock(want, 667, 667, ahMagAlign);
  expectTrue("range 0 now holds the LSM303AH seed", magIs(0, want));
  magSeedBlock(want, 230, 205, dlhcMagAlign);
  expectTrue("range 7 now has its seed", magIs(7, want));
  magSeedBlock(want, 1100, 980, dlhcMagAlign);
  expectTrue("range 1 is as it was", magIs(1, want));
  expectU("a second pass changes nothing", ShimCalib_repairLsm303MagDefaults(), 0);
}

/*
 * What the repair must leave alone: any range-0 record whose 21 bytes are not
 * the old default, with a timestamp or without. A calibration one byte away
 * from the old default, a host's block (such as Consensys' own 667 default),
 * a unit's zeros.
 */
static void test_lsm303_mag_repair_keeps_written_blocks(void)
{
  uint8_t block[IMU_LEN];

  testCase("test_lsm303_mag_repair_keeps_written_blocks");
  reset();
  magSeedBlock(block, 230, 205, dlhcMagAlign);
  block[1] = 1; /* an X offset of 1: no longer the old default */
  putMag(0, block, 0x11);
  expectU("one byte off the old values, under a timestamp: no change",
      ShimCalib_repairLsm303MagDefaults(), 0);
  expectTrue("range 0 kept", magIs(0, block));

  reset();
  magSeedBlock(block, 667, 667, dlhcMagAlign);
  putMag(0, block, 0);
  expectU("other values, no timestamp: no change", ShimCalib_repairLsm303MagDefaults(), 0);
  expectTrue("range 0 kept", magIs(0, block));

  reset();
  memset(block, 0, IMU_LEN);
  putMag(0, block, 0);
  expectU("all zeros: no change", ShimCalib_repairLsm303MagDefaults(), 0);
  expectTrue("range 0 kept", magIs(0, block));
}

/*
 * The repair reports a change only when there was one. A dump with no room
 * left for range 7's record used to report one all the same, and the callers
 * rewrite the card's calibration file on a change: at every boot and undock,
 * for nothing. Replacing the old range-0 record needs no room, and counts.
 */
static void test_lsm303_mag_repair_full_dump(void)
{
  /* Filler up to here, then ranges 0 to 6: 780 + 7 x 33 = 1011 bytes, 13 short
   * of the RAM, so range 7's 33 do not fit. */
  const uint16_t fillerEnd = 780;
  uint8_t old0[IMU_LEN], want[IMU_LEN];
  uint16_t lenBefore;
  uint8_t range;

  testCase("test_lsm303_mag_repair_full_dump");
  reset();
  ramEmpty();
  fillTo(ram(), fillerEnd);
  setLenField(ram(), fillerEnd - 2);
  for (range = 0; range <= 6; range++)
  {
    if (range == SC_SENSOR_RANGE_LSM303AH_MAG_49G)
    {
      magSeedBlock(want, 667, 667, ahMagAlign);
    }
    else
    {
      magSeedBlock(want, dlhcMagSens[range - 1][0], dlhcMagSens[range - 1][1], dlhcMagAlign);
    }
    putMag(range, want, 0);
  }
  lenBefore = ramLenField();
  expectU("ranges 0 to 6 take the dump to 1011 bytes", lenBefore + 2U,
      fillerEnd + 7U * (HDR + IMU_LEN));
  expectU("no room for range 7: no change reported",
      ShimCalib_repairLsm303MagDefaults(), 0);
  expectU("and the dump keeps its length", ramLenField(), lenBefore);

  magSeedBlock(old0, 230, 205, dlhcMagAlign);
  putMag(0, old0, 0);
  expectU("the old range-0 record in a full dump is still replaced",
      ShimCalib_repairLsm303MagDefaults(), 1);
  magSeedBlock(want, 667, 667, ahMagAlign);
  expectTrue("with the LSM303AH seed", magIs(0, want));
}

/* One LSM303 mag record in a dump image at `at`. Returns where the next goes. */
static uint16_t
imageMag(uint8_t *image, uint16_t at, uint8_t range, const uint8_t *block, uint8_t tsByte)
{
  putRecord(image, at, SC_SENSOR_LSM303_MAG, range, IMU_LEN, 0);
  memset(image + at + SC_OFFSET_SENSOR_TIMESTAMP, tsByte, SC_TIMESTAMP_LENGTH);
  memcpy(image + at + HDR, block, IMU_LEN);
  return (uint16_t) (at + HDR + IMU_LEN);
}

/*
 * The old range-0 default under a timestamp. The timestamp does not make it
 * someone's calibration: up to v1.01.009, as now, SET_INFOMEM and
 * SET_MAG_CALIBRATION stamp the clock on the record they copy from InfoMem,
 * whatever it holds. So a unit configured over Bluetooth has the old default
 * under a real timestamp in its dump and in its card's calibration file, and
 * the file is read back at every undock and undocked boot. The repair used to
 * skip it there, and the old values went back into InfoMem.
 */
static void test_lsm303_mag_repair_timestamped_old_default(void)
{
  uint8_t old0[IMU_LEN], want[IMU_LEN];
  uint8_t range;
  uint16_t at;
  sc_t sc;

  testCase("test_lsm303_mag_repair_timestamped_old_default");
  reset();
  magSeedBlock(old0, 230, 205, dlhcMagAlign);
  putMag(0, old0, 0x11);
  expectU("in the dump: the repair reports a change",
      ShimCalib_repairLsm303MagDefaults(), 1);
  magSeedBlock(want, 667, 667, ahMagAlign);
  expectTrue("range 0 holds the LSM303AH seed", magIs(0, want));
  sc.id = SC_SENSOR_LSM303_MAG;
  sc.range = SC_SENSOR_RANGE_LSM303AH_MAG_49G;
  sc.data_len = IMU_LEN;
  ShimCalib_singleSensorRead(&sc);
  expectTrue("under a default's zero timestamp", allBytes(sc.ts, SC_TIMESTAMP_LENGTH, 0));
  expectU("a second pass changes nothing", ShimCalib_repairLsm303MagDefaults(), 0);

  /* The card's file as such a unit left it: every range older firmware
   * seeded, 0 to 6, range 0 stamped. Read back as at an undock. */
  reset();
  ShimConfig_getStoredConfig()->magRange = SC_SENSOR_RANGE_LSM303AH_MAG_49G;
  memset(card.file, 0, sizeof(card.file));
  at = imageMag(card.file, SC_OFFSET_FIRST_SENSOR, 0, old0, 0x11);
  for (range = 1; range <= 6; range++)
  {
    magSeedBlock(want, dlhcMagSens[range - 1][0], dlhcMagSens[range - 1][1], dlhcMagAlign);
    at = imageMag(card.file, at, range, want, 0);
  }
  setLenField(card.file, at - 2);
  card.fileLen = at;
  card.present = 1;
  expectU("the card's file is read", ShimCalib_file2Ram(), 0);
  expectTrue("and brings the old range-0 record back", magIs(0, old0));
  expectU(
      "from the card: the repair reports a change, so the file is rewritten",
      ShimCalib_repairLsm303MagDefaults(), 1);
  magSeedBlock(want, 667, 667, ahMagAlign);
  expectTrue("range 0 holds the LSM303AH seed", magIs(0, want));
  ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(1);
  expectTrue("and so does InfoMem's mag block",
      memcmp(ShimConfig_getStoredConfig()->magCalib.rawBytes, want, IMU_LEN) == 0);
}

/*
 * SET_CALIB_DUMP of a dump saved from firmware up to v1.01.009 (DEV-985,
 * DEV-995). Its range-0 mag record is that firmware's default, and it used to
 * go straight on into InfoMem, the SD header and the card, in force until the
 * next boot or undock. The commit replaces it first, with a timestamp or
 * without (the firmware that built the dump may have stamped it). A range the
 * dump leaves out stays out.
 */
static void test_lsm303_mag_dump_write_replaces_old_range0(void)
{
  static uint8_t image[RAM_MAX];
  uint8_t old0[IMU_LEN], want[IMU_LEN];
  gConfigBytes *config;
  uint16_t at;
  sc_t sc;

  testCase("test_lsm303_mag_dump_write_replaces_old_range0");
  reset();
  config = ShimConfig_getStoredConfig();
  config->magRange = SC_SENSOR_RANGE_LSM303AH_MAG_49G;
  magSeedBlock(old0, 230, 205, dlhcMagAlign);
  memset(image, 0, sizeof(image));
  at = imageMag(image, SC_OFFSET_FIRST_SENSOR, 0, old0, 0);
  magSeedBlock(want, 1100, 980, dlhcMagAlign);
  at = imageMag(image, at, 1, want, 0);
  setLenField(image, at - 2);
  expectU("the old dump commits in one chunk",
      ShimCalib_ramWrite(image, (uint8_t) at, 0), 1);

  magSeedBlock(want, 667, 667, ahMagAlign);
  expectTrue("range 0 holds the LSM303AH seed", magIs(0, want));
  expectTrue("and so does InfoMem's mag block",
      memcmp(config->magCalib.rawBytes, want, IMU_LEN) == 0);
  expectTrue("and the SD header's",
      memcmp(ShimSdHead_getSdHeadText() + SDH_MAG_CALIBRATION, want, IMU_LEN) == 0);
  sc.id = SC_SENSOR_LSM303_MAG;
  sc.range = SC_SENSOR_RANGE_LSM303_MAG_8_1G;
  sc.data_len = IMU_LEN;
  expectU("range 7, which the dump left out, is still out",
      ShimCalib_singleSensorRead(&sc), 1);
  expectU("and the length field is the host's", ramLenField(), at - 2U);

  reset();
  config = ShimConfig_getStoredConfig();
  config->magRange = SC_SENSOR_RANGE_LSM303AH_MAG_49G;
  memset(image, 0, sizeof(image));
  at = imageMag(image, SC_OFFSET_FIRST_SENSOR, 0, old0, 0x11);
  setLenField(image, at - 2);
  expectU("a timestamped copy commits", ShimCalib_ramWrite(image, (uint8_t) at, 0), 1);
  expectTrue("and is replaced too", magIs(0, want));
  expectTrue("in InfoMem's mag block as well",
      memcmp(config->magCalib.rawBytes, want, IMU_LEN) == 0);
}

/* The wide-range accel's default sensitivity per range code. The code goes
 * into the part's own full-scale field as it is, so the LSM303AH's run ±2,
 * 16, 4, 8 g and the LSM303DLHC's ±2, 4, 8, 16 g. */
static const uint16_t ahAccelSens[4] = { 1671, 209, 836, 418 };
static const uint16_t dlhcAccelSens[4] = { 1631, 815, 408, 135 };

/* The LSM303 accel block the seed stores for one range on one part. */
static void accelSeedBlock(uint8_t *out, uint8_t isLsm303ah, uint8_t range)
{
  if (isLsm303ah)
  {
    magSeedBlock(out, ahAccelSens[range], ahAccelSens[range], ahMagAlign);
  }
  else
  {
    magSeedBlock(out, dlhcAccelSens[range], dlhcAccelSens[range], dlhcMagAlign);
  }
}

static int accelIs(uint8_t range, const uint8_t *block)
{
  sc_t sc;

  sc.id = SC_SENSOR_LSM303_ACCEL;
  sc.range = range;
  sc.data_len = IMU_LEN;
  return (ShimCalib_singleSensorRead(&sc) == 0)
      && (memcmp(sc.data.raw, block, IMU_LEN) == 0);
}

/* Power-on with the given wide-range accel detected, as detectI2cSlaves()
 * leaves it before the configuration and calibration load. */
static void resetWithWrAccel(uint8_t wrAccelInUse)
{
  ShimBrd_setWrAccelAndMagInUse(wrAccelInUse);
  reset();
}

/*
 * The default wide-range accel records are the fitted part's. Up to v1.01.009
 * every board got the LSM303DLHC's, so on an LSM303AH board range 0 was 2.4%
 * out, ranges 1 to 3 (±16, 4, 8 g there) 2 to 4 times out, and X and Y were
 * swapped. A board without an LSM303DLHC gets the LSM303AH's: the
 * ICM-20948 that stands in for one is run at the same full scale per code.
 */
static void test_lsm303_accel_seed_per_part(void)
{
  static const struct
  {
    uint8_t wrAccelInUse;
    uint8_t isLsm303ah;
    const char *name;
  } parts[] = {
    { WR_ACCEL_AND_MAG_LSM303DLHC_IN_USE, 0, "LSM303DLHC" },
    { WR_ACCEL_AND_MAG_LSM303AHTR_IN_USE, 1, "LSM303AH" },
    { WR_ACCEL_AND_MAG_ICM20948_IN_USE, 1, "ICM-20948 for the LSM303AH" },
  };

  uint8_t want[IMU_LEN];
  char what[96];
  unsigned p;
  uint8_t range;
  sc_t sc;

  testCase("test_lsm303_accel_seed_per_part");
  for (p = 0; p < sizeof(parts) / sizeof(parts[0]); p++)
  {
    resetWithWrAccel(parts[p].wrAccelInUse);
    for (range = 0; range < SC_SENSOR_RANGE_MAX_LSM303_ACCEL; range++)
    {
      accelSeedBlock(want, parts[p].isLsm303ah, range);
      snprintf(what, sizeof(what), "%s: range %u holds the part's seed",
          parts[p].name, (unsigned) range);
      expectTrue(what, accelIs(range, want));
      sc.id = SC_SENSOR_LSM303_ACCEL;
      sc.range = range;
      sc.data_len = IMU_LEN;
      ShimCalib_singleSensorRead(&sc);
      snprintf(what, sizeof(what), "%s: range %u has the default's zero timestamp",
          parts[p].name, (unsigned) range);
      expectTrue(what, allBytes(sc.ts, SC_TIMESTAMP_LENGTH, 0));
    }
  }
  ShimBrd_setWrAccelAndMagInUse(WR_ACCEL_AND_MAG_NONE_IN_USE);
}

/*
 * A new LSM303AH board, its InfoMem still erased, at boot, set to ±16 g
 * (code 1): no block is promoted, so the seed is what reaches the config bytes
 * and the SD header, and so what GET_WR_ACCEL_CALIBRATION answers.
 */
static void test_lsm303ah_accel_seed_at_boot(void)
{
  gConfigBytes *config;
  uint8_t want[IMU_LEN];

  testCase("test_lsm303ah_accel_seed_at_boot");
  resetWithWrAccel(WR_ACCEL_AND_MAG_LSM303AHTR_IN_USE);
  config = ShimConfig_getStoredConfig();
  memset(config, 0xFF, sizeof(*config));
  config->wrAccelRange = SC_SENSOR_RANGE_LSM303AH_ACCEL_16G;
  ShimCalib_initFromConfigBytesAll();
  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(SC_SENSOR_LSM303_ACCEL, 0);

  accelSeedBlock(want, 1, SC_SENSOR_RANGE_LSM303AH_ACCEL_16G);
  expectTrue(
      "the config bytes hold the LSM303AH's ±16 g seed: 209, its own alignment",
      memcmp(config->wrAccelCalib.rawBytes, want, IMU_LEN) == 0);
  expectTrue("and so does the SD header",
      memcmp(ShimSdHead_getSdHeadText() + SDH_WR_ACCEL_CALIBRATION, want, IMU_LEN) == 0);
  ShimBrd_setWrAccelAndMagInUse(WR_ACCEL_AND_MAG_NONE_IN_USE);
}
#endif

/*
 * ram2File, how the file is opened. It is rewritten in place - FA_OPEN_ALWAYS,
 * the dump written over it, then cut to the dump's length - and never opened
 * FA_CREATE_ALWAYS. FatFs truncates a file opened that way and moves its
 * next-free-cluster hint back to the file's first cluster, one of the first on
 * the card. The next log's session folder, made after sampling has started,
 * then waits on a read of the FAT through every cluster in use: seconds on a
 * well-used card, at the first log start after every configuration change
 * (DEV-1429). sdlog.cfg is written the same way (ShimSdCfgFile_generate()).
 */
static void test_ram2file_rewrites_in_place(void)
{
  const uint16_t len = 300;

  testCase("test_ram2file_rewrites_in_place");
  reset();
  setLenField(ram(), len);

  ShimCalib_ram2File();
  expectU("the file is opened for writing once", card.writeOpens, 1);
  expectStr("the file named for the MAC", card.path, "/Calibration/calib_5A1C");
  expectU("in place: FA_OPEN_ALWAYS, not FA_CREATE_ALWAYS",
      card.writeMode & (FA_OPEN_ALWAYS | FA_CREATE_ALWAYS | FA_CREATE_NEW), FA_OPEN_ALWAYS);
  expectTrue("the dump is written", card.writes > 0);
  expectU("then cut once", card.truncates, 1);
  expectU("before the file is closed", card.truncatesBeforeClose, 1);
  expectU("at the dump's end, length field included", card.truncatedAt, len + 2U);
  expectU("and the file is closed", card.closes, 1);
}

/*
 * The calibration file's read and write power a card that is off before they
 * open anything on it (DEV-1746). The card is always on at these calls today -
 * the undock leaves it powered and mounted - but a card that is off sends an
 * open into the card driver's timeout, and on a Shimmer3R the Bluetooth SD
 * file transfer can leave one off (DEV-1742). The power-on is the full
 * bring-up on a Shimmer3R, the rail on a Shimmer3; on a docked Shimmer3R the
 * card is not the MCU's to power.
 */
static void test_file_access_powers_the_card(void)
{
  testCase("test_file_access_powers_the_card");

  reset();
  cardInsert(300);
  expectU("the read finds the file", ShimCalib_file2Ram(), 0);
  expectU("the read opened nothing on a card that was off", card.opensWhileOff, 0);
#if defined(SHIMMER3R)
  expectU("after the full bring-up", card.bringUps, 1);
  expectU("not the rail alone", card.railOns, 0);
#else
  expectU("after switching the rail on", card.railOns, 1);
#endif
  /* Nothing else held it, so it goes back off (SDCard/shimmer_sd_power.h) */
  expectU("the read switched it back off", card.powerOffs, 1);
  expectU("and gave its hold back", ShimSdPower_holds(), 0);

  reset();
  setLenField(ram(), 300);
  ShimCalib_ram2File();
  expectU("the write opened the file", card.writeOpens, 1);
  expectU("the write opened nothing on a card that was off", card.opensWhileOff, 0);
  expectU("one power-on", card.bringUps + card.railOns, 1);
  expectU("the write switched it back off", card.powerOffs, 1);

  /* A card the undock left on, under its hold, is left as it is */
  reset();
  shimmerStatus.sdPowerOn = 1;
  ShimSdPower_acquire(SD_HOLD_UNDOCKED);
  cardInsert(300);
  ShimCalib_file2Ram();
  setLenField(ram(), 300);
  ShimCalib_ram2File();
  expectU("a card that is on: no power-on", card.bringUps + card.railOns, 0);
  expectU("a card the undock holds: not switched off", card.powerOffs, 0);
  expectU("the undock's hold is kept", ShimSdPower_holds(), SD_HOLD_UNDOCKED);

#if defined(SHIMMER3R)
  /* Docked, the card is the dock's: no bring-up behind its back */
  reset();
  shimmerStatus.docked = 1;
  cardInsert(300);
  ShimCalib_file2Ram();
  expectU("docked: no bring-up", card.bringUps + card.railOns, 0);
  expectU("docked: nothing switched off", card.powerOffs, 0);
#endif
}

#if defined(SHIMMER3R)
/*
 * dump to config bytes and SD header, a sensor with no slot. On Shimmer3R the
 * switch that picks the destination offsets had an empty default, so an
 * unlisted sensor was copied using offsets nobody had set. It now copies
 * nothing. (Shimmer3's default falls back to the analog accelerometer's slot,
 * which is a separate behaviour and not pinned here.)
 */
static void test_dump_to_config_unknown_sensor(void)
{
  static gConfigBytes configBefore;
  static uint8_t sdHeadBefore[SD_HEAD_SIZE];
  gConfigBytes *config;

  testCase("test_dump_to_config_unknown_sensor");
  reset();
  config = ShimConfig_getStoredConfig();
  memset(config, 0xEE, sizeof(*config));
  memset(ShimSdHead_getSdHeadText(), 0xEE, SD_HEAD_SIZE);
  memcpy(&configBefore, config, sizeof(configBefore));
  memcpy(sdHeadBefore, ShimSdHead_getSdHeadText(), SD_HEAD_SIZE);

  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(TEST_SENSOR, 1);
  expectTrue("the config bytes are untouched",
      memcmp(&configBefore, config, sizeof(configBefore)) == 0);
  expectTrue("and so is the SD header",
      memcmp(sdHeadBefore, ShimSdHead_getSdHeadText(), SD_HEAD_SIZE) == 0);
}
#endif

#if defined(SHIMMER3R)
/*
 * The default LSM6DSV gyro records: one for every configuration range code,
 * 0 to 5, with the datasheet's sensitivity for it (DEV-999). The seed loops
 * over configuration codes, and the last of them, 4000 dps, is 5 - not the
 * chip's own LSM6DSV_4000dps, which is 0x0C. A seed written against the chip's
 * value (an else-if on LSM6DSV_4000dps, as the old comment there read) leaves
 * code 5 with 2000 dps's sensitivity, which this catches; and a host that keys
 * records on the chip's value finds nothing, which the last check pins down.
 */
static void test_lsm6dsv_gyro_seed_every_range(void)
{
  /* LSB per dps x 100, per code: 125, 250, 500, 1000, 2000, 4000 dps */
  static const uint16_t sens[GYRO_RANGE_CFG_COUNT]
      = { 22900, 11400, 5700, 2900, 1400, 700 };
  static const int8_t align[9] = { -100, 0, 0, 0, 100, 0, 0, 0, -100 };
  uint8_t want[IMU_LEN];
  char what[96];
  uint8_t range;
  sc_t sc;

  testCase("test_lsm6dsv_gyro_seed_every_range");
  reset();
  for (range = 0; range < GYRO_RANGE_CFG_COUNT; range++)
  {
    memset(want, 0, sizeof(want));
    want[6] = want[8] = want[10] = sens[range] >> 8;
    want[7] = want[9] = want[11] = sens[range] & 0xFF;
    memcpy(want + 12, align, sizeof(align));
    sc.id = SC_SENSOR_LSM6DSV_GYRO;
    sc.range = range;
    sc.data_len = IMU_LEN;
    snprintf(what, sizeof(what), "range code %u has a default record", (unsigned) range);
    expectU(what, ShimCalib_singleSensorRead(&sc), 0);
    snprintf(what, sizeof(what), "range code %u holds its datasheet seed", (unsigned) range);
    expectTrue(what, memcmp(sc.data.raw, want, IMU_LEN) == 0);
  }
  expectU("4000 dps is configuration code 5", GYRO_RANGE_CFG_4000DPS, 5);
  sc.id = SC_SENSOR_LSM6DSV_GYRO;
  sc.range = LSM6DSV_4000dps;
  sc.data_len = IMU_LEN;
  expectU("the chip's 4000 dps value keys no record", ShimCalib_singleSensorRead(&sc), 1);
}
#endif

int main(void)
{
  printf("shimmer_calibration host tests (" PLATFORM_NAME ")\n\n");
  hostTestSilenceUnused();

  test_ram_read_bounds();
  test_ram_write_declared_length();
  test_ram_write_no_transfer();
  test_ram_write_start_header();
  test_ram_write_multi_chunk();
  test_ram_change_count();
  test_single_sensor_read_slot();
  test_single_sensor_read_ram_end();
  test_single_sensor_declared_end();
  test_single_sensor_read_missing();
  test_single_sensor_write_full_ram();
  test_single_sensor_write_stored_length();
  test_single_sensor_write_ram_end();
  test_file2ram_truncates();
  test_file2ram_failed_read();
  test_file2ram_short_header();
  test_file2ram_truncated();
#if defined(SHIMMER3R)
  test_file2ram_stat_fails();
#endif
  test_config_block_scan();
  test_infomem_block_offsets();
  test_infomem_64_byte_chunks();
  test_infomem_any_chunk_size();
  test_infomem_chunk_touches_only_its_blocks();
  test_ram2file_rewrites_in_place();
  test_file_access_powers_the_card();
#if defined(SHIMMER3R)
  test_dump_to_config_unknown_sensor();
  test_lsm6dsv_gyro_seed_every_range();
#endif
#if defined(SHIMMER3)
  test_alt_blocks_reach_the_dump();
  test_alt_blocks_at_boot();
  test_lsm303_mag_seed_every_range();
  test_lsm303ah_mag_seed_at_boot();
  test_lsm303_mag_repair_old_dump();
  test_lsm303_mag_repair_keeps_written_blocks();
  test_lsm303_mag_repair_full_dump();
  test_lsm303_mag_repair_timestamped_old_default();
  test_lsm303_mag_dump_write_replaces_old_range0();
  test_lsm303_accel_seed_per_part();
  test_lsm303ah_accel_seed_at_boot();
#endif

  return hostTestReport("shimmer_calibration (" PLATFORM_NAME ")");
}

#endif /* SHIMMER_HOST_TEST */
