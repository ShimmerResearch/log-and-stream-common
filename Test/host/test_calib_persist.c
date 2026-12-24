/*
 * Host-side test for what happens to the calibration store across a restart, a
 * write from the dock and an undock (DEV-1879).
 *
 * WHAT THIS IS FOR. The calibration store holds one record per sensor and
 * range. The configuration bytes hold only six blocks, one per sensor, for the
 * range in use. So a unit that rebuilds the store from the configuration has
 * lost every other range, and the next undock writes that loss to a card with
 * no calibration file. A Shimmer3R keeps a copy of the whole store in flash,
 * and start-up has to use it. Any single step of this looks right on its own,
 * and comparing only the ranges in use hides the loss, so the cases here run
 * the whole sequence and compare every record.
 *
 * WHAT IS REAL. Configuration/shimmer_config.c (the start-up),
 * Calibration/shimmer_calibration.c and Comms/shimmer_dock_usart.c (fed whole
 * packets, a byte at a time) are the firmware's own. InfoMem, the SD card's
 * calibration file and the Bluetooth module are modelled below, and undock()
 * and the Bluetooth writes repeat the calls their callers make, because those
 * callers do not build on a host.
 *
 * Built TWICE, once per platform. The Shimmer3 has no flash copy of the store,
 * so the two differ in what survives, and each build asserts its own.
 *
 * WHY THE GUARD BELOW - do not remove it. Both consuming firmware projects add
 * this repository as a source-path root with no exclusions, so every .c file
 * under it is compiled into the firmware. This file defines main(). Without the
 * guard it collides with the firmware's own main() at link time, in both the
 * STM32 and the MSP430 build. Only the host-test build passes
 * -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "Comms/shimmer_dock_usart.h"
#include "host_stubs.h"
#include "host_test.h"
#include "log_and_stream_includes.h"
#include "shimmer_definitions.h"

#if defined(SHIMMER3)
#include "hal_InfoMem.h"
#define PLATFORM_NAME "Shimmer3"
#else
#include "hal_Infomem.h"
#include "stm32u5xx_hal_uart.h"
#include "ux_device_cdc_acm.h"
#define PLATFORM_NAME "Shimmer3R"
#endif

#define RAM_MAX          SHIMMER_CALIB_RAM_MAX
#define HDR              SC_OFFSET_SENSOR_DATA /* a record's 12-byte header */
#define IMU_LEN          SC_DATA_LEN_STD_IMU_CALIB

/* The bytes of InfoMem a host writes */
#define HOST_INFOMEM_LEN 384

/* --- InfoMem
 * ------------------------------------------------------------------- Both
 * platforms hold the configuration. A Shimmer3R's flash also holds the calibration
 * store, and every write to it, whatever its address, programs all of both from
 * RAM. That is why a write made too early at start-up loses the copy. */
static struct
{
  uint8_t config[STOREDCONFIG_SIZE];
  uint8_t calib[RAM_MAX];
  uint32_t calibReads;
} flash;

#if defined(SHIMMER3R)
void InfoMem_update(uint8_t *configBytePtr, uint8_t *calibDumpPtr)
{
  memcpy(flash.config, configBytePtr, sizeof(flash.config));
  memcpy(flash.calib, calibDumpPtr, sizeof(flash.calib));
}

uint8_t InfoMem_write(uint16_t addr, uint8_t *buf, uint16_t size)
{
  (void) addr;
  (void) buf;
  (void) size;
  InfoMem_update(ShimConfig_getStoredConfig()->rawBytes, ShimCalib_getBytesPtr());
  return 0;
}

uint8_t InfoMem_readCalib(uint8_t *buf, uint16_t addr, uint16_t size)
{
  if (addr + size > INFOMEM_CALIB_SIZE)
  {
    return 1;
  }
  flash.calibReads += size;
  memcpy(buf, flash.calib + addr, size);
  return 0;
}
#else
void InfoMem_update(uint8_t *configBytePtr)
{
  memcpy(flash.config, configBytePtr, sizeof(flash.config));
}

uint8_t InfoMem_write(uint16_t addr, uint8_t *buf, uint16_t size)
{
  memcpy(flash.config + addr, buf, size);
  return 1;
}
#endif

uint8_t InfoMem_read(uint16_t addr, uint8_t *buf, uint16_t size)
{
  memcpy(buf, flash.config + addr, size);
  return 0;
}

/* log_and_stream_common.c's */
void LogAndStream_infomemUpdate(void)
{
#if defined(SHIMMER3)
  InfoMem_update(ShimConfig_getStoredConfig()->rawBytes);
#else
  InfoMem_update(ShimConfig_getStoredConfig()->rawBytes, ShimCalib_getBytesPtr());
#endif
}

/* --- the card's calibration file ---------------------------------------------- */

static struct
{
  uint8_t inserted;
  uint8_t hasFile;
  uint8_t file[2048];
  uint32_t len;
  uint32_t writeOpens;
} card;

#if defined(SHIMMER3)
FRESULT f_opendir(DIRS *dp, const TCHAR *path)
#else
FRESULT f_opendir(DIR *dp, const TCHAR *path)
#endif
{
  (void) dp;
  return (strcmp(path, "/Calibration") == 0) ? FR_OK : FR_NO_PATH;
}

FRESULT f_mkdir(const TCHAR *path)
{
  (void) path;
  return FR_OK;
}

FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode)
{
  (void) path;
  memset(fp, 0, sizeof(*fp));
  if (mode & FA_WRITE)
  {
    card.writeOpens++;
    card.hasFile = 1;
  }
  if (!card.hasFile)
  {
    return FR_NO_FILE;
  }
#if defined(SHIMMER3)
  fp->fsize = card.len;
#endif
  return FR_OK;
}

FRESULT f_stat(const TCHAR *path, FILINFO *fno)
{
  (void) path;
  fno->fsize = card.len;
  return card.hasFile ? FR_OK : FR_NO_FILE;
}

FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br)
{
  UINT n = btr;

  if (n > card.len - fp->fptr)
  {
    n = (UINT) (card.len - fp->fptr);
  }
  memcpy(buff, card.file + fp->fptr, n);
  fp->fptr += n;
  *br = n;
  return FR_OK;
}

FRESULT f_write(FIL *fp, const void *buff, UINT btw, UINT *bw)
{
  memcpy(card.file + fp->fptr, buff, btw);
  fp->fptr += btw;
  if (card.len < fp->fptr)
  {
    card.len = (uint32_t) fp->fptr;
  }
  *bw = btw;
  return FR_OK;
}

FRESULT f_truncate(FIL *fp)
{
  card.len = (uint32_t) fp->fptr;
  return FR_OK;
}

FRESULT f_close(FIL *fp)
{
  (void) fp;
  return FR_OK;
}

uint8_t LogAndStream_checkSdInSlot(void)
{
  return card.inserted;
}

void Board_setSdPower(uint8_t state)
{
  shimmerStatus.sdPowerOn = state;
}

void Board_sd2Mcu(void)
{
  shimmerStatus.sdPowerOn = 1;
}

void LogAndStream_sdPowerOffForMcu(void)
{
  shimmerStatus.sdPowerOn = 0;
}

/* sdlog.cfg: written, and agreeing with the configuration when read */
uint8_t ShimSdCfgFile_generate(void)
{
  return 1;
}

void ShimSdCfgFile_readSdConfiguration(void)
{
}

uint8_t ShimSdDataFile_isFileStatusOk(void)
{
  return 1;
}

/* --- the Bluetooth module, and everything else the two modules call ------------- */

static uint8_t macBytes[6] = { 0x00, 0x06, 0x66, 0x80, 0x5A, 0x1C };

uint8_t *ShimBt_macIdBytesPtrGet(void)
{
  return macBytes;
}

uint8_t ShimBt_isBleCurrentlyEnabled(void)
{
  return 1;
}

uint8_t ShimBt_isBtClassicCurrentlyEnabled(void)
{
  return 1;
}

char *ShimBt_getBtVerStrPtr(void)
{
  static char ver[] = "";
  return ver;
}

uint8_t ShimBt_getBtVerStrLen(void)
{
  return 0;
}

void BtStop(uint8_t isCalledFromMain)
{
  (void) isCalledFromMain;
}

void InitialiseBtAfterBoot(void)
{
}

uint8_t getDefaultBaudForBtVersion(void)
{
  return 0;
}

float samplingClockFreqGet(void)
{
  return 32768.0F;
}

uint8_t ShimEeprom_isBleEnabled(void)
{
  return 1;
}

uint8_t ShimEeprom_isBtClassicEnabled(void)
{
  return 1;
}

uint8_t ShimEeprom_writeDaughterCardMem(uint16_t memOffset, uint8_t memLength, uint8_t *buf)
{
  (void) memOffset;
  (void) memLength;
  (void) buf;
  return 0;
}

void eepromRead(uint16_t dataAddr, uint16_t dataSize, uint8_t *dataBuf)
{
  (void) dataAddr;
  (void) dataSize;
  (void) dataBuf;
}

void eepromWrite(uint16_t dataAddr, uint16_t dataSize, uint8_t *dataBuf)
{
  (void) dataAddr;
  (void) dataSize;
  (void) dataBuf;
}

void ShimEvt_onConfigChanged(void)
{
}

uint8_t ShimEvt_readTtlPinPulledUp(void)
{
  return 0;
}

void ShimFactoryTest_setup(factory_test_target_t target, factory_test_t testToRun)
{
  (void) target;
  (void) testToRun;
}

uint64_t ShimRtc_getRwcConfigTime(void)
{
  return 0;
}

uint8_t ShimRtc_setRwc(uint64_t ticks, uint8_t setByBt)
{
  (void) ticks;
  (void) setByBt;
  return 0;
}

void ShimSdSync_checkSyncCenterName(void)
{
}

void ShimSdSync_setSyncEstExpLen(uint32_t est_exp_len)
{
  (void) est_exp_len;
}

uint8_t ShimTask_NORM_set(TaskId_t task_id)
{
  (void) task_id;
  return 1;
}

bool platform_isDockUartInitialised(void)
{
  return true;
}

static uint8_t dockReply[UART_RSP_PACKET_SIZE];
static uint8_t dockReplyLen;

void DockUart_writeBlocking(uint8_t *buf, uint8_t len)
{
  memcpy(dockReply, buf, len);
  dockReplyLen = len;
}

#if defined(SHIMMER3R)
bool platform_isUsbUartInitialised(void)
{
  return false;
}

uint8_t isBmp581InUse(void)
{
  return 0;
}

uint32_t HAL_GetTick(void)
{
  return 1;
}

void RTC_setAlarmRebootToBootloader(uint8_t secondsFromNow)
{
  (void) secondsFromNow;
}

int USBX_CDC_ACM_Transmit(uint8_t *buffer, uint16_t size)
{
  (void) buffer;
  (void) size;
  return 0;
}

void USBX_CDC_ACM_RxBuf_Reset(void)
{
}
#endif

/* --- what the store holds ------------------------------------------------------ */

/* The six blocks of the configuration, and the sensor each one belongs to */
static const struct
{
  uint8_t id;
  uint16_t at;
  const char *name;
} blocks[] = {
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
#define N_BLOCKS    ((unsigned) (sizeof(blocks) / sizeof(blocks[0])))
#define GYRO_BLOCK  1U
#define GYRO_SENSOR (blocks[GYRO_BLOCK].id)
/* The blocks calibDumpToConfigBytesAndSdHeaderAll() copies back: all six on
 * Shimmer3R, the first four on Shimmer3 */
#if defined(SHIMMER3)
#define N_BLOCKS_COPIED_BACK 4U
#else
#define N_BLOCKS_COPIED_BACK N_BLOCKS
#endif

static gConfigBytes *config(void)
{
  return ShimConfig_getStoredConfig();
}

/* The range the configuration has block b's sensor at */
static uint8_t rangeInUse(unsigned b)
{
  switch (b)
  {
#if defined(SHIMMER3)
    case 1:
      return ShimConfig_gyroRangeGet();
    case 2:
      return config()->magRange;
    case 3:
      return config()->wrAccelRange;
    case 4:
      return config()->altAccelRange;
#else
    case 0:
      return config()->lnAccelRange;
    case 1:
      return ShimConfig_gyroRangeGet();
    case 3:
      return config()->wrAccelRange;
    case 5:
      return config()->altMagRange;
#endif
    default:
      return 0;
  }
}

/* Every sensor and range the firmware seeds, taken from its own defaults */
#define MAX_ENTRIES 32

static struct
{
  uint8_t id;
  uint8_t range;
  uint8_t defaultData[IMU_LEN];
} entries[MAX_ENTRIES];

static unsigned nEntries;

static void listEntries(void)
{
  const uint8_t *ram = ShimCalib_getBytesPtr();
  uint16_t end, at = SC_OFFSET_FIRST_SENSOR;

  hostStub_reset();
  ShimCalib_init();
  end = (uint16_t) (ram[SC_OFFSET_LENGTH_L] | (ram[SC_OFFSET_LENGTH_H] << 8)) + 2U;
  while (at < end)
  {
    entries[nEntries].id = ram[at + SC_OFFSET_SENSOR_ID_L];
    entries[nEntries].range = ram[at + SC_OFFSET_SENSOR_RANGE];
    memcpy(entries[nEntries].defaultData, ram + at + HDR, IMU_LEN);
    nEntries++;
    at += HDR + ram[at + SC_OFFSET_SENSOR_LENGTH];
  }
}

/* The record for (id, range) in a dump, or NULL. The dump may be the store in
 * RAM, the flash copy or the card's file. */
static const uint8_t *findRecord(const uint8_t *dump, uint8_t id, uint8_t range)
{
  uint16_t end
      = (uint16_t) (dump[SC_OFFSET_LENGTH_L] | (dump[SC_OFFSET_LENGTH_H] << 8)) + 2U;
  uint16_t at = SC_OFFSET_FIRST_SENSOR;

  while (at + HDR <= end)
  {
    if ((dump[at + SC_OFFSET_SENSOR_ID_L] == id) && (dump[at + SC_OFFSET_SENSOR_ID_H] == 0)
        && (dump[at + SC_OFFSET_SENSOR_RANGE] == range))
    {
      return dump + at;
    }
    at += HDR + dump[at + SC_OFFSET_SENSOR_LENGTH];
  }
  return NULL;
}

static int holds(const uint8_t *dump, uint8_t id, uint8_t range, const uint8_t *data)
{
  const uint8_t *rec = findRecord(dump, id, range);

  return (rec != NULL) && (memcmp(rec + HDR, data, IMU_LEN) == 0);
}

static const uint8_t *tsOf(const uint8_t *dump, uint8_t id, uint8_t range)
{
  static const uint8_t none[SC_TIMESTAMP_LENGTH] = { 0xEE };
  const uint8_t *rec = findRecord(dump, id, range);

  return rec ? rec + SC_OFFSET_SENSOR_TIMESTAMP : none;
}

static int isZero(const uint8_t *p, unsigned n)
{
  while (n--)
  {
    if (*p++)
    {
      return 0;
    }
  }
  return 1;
}

/* Calibration set `set` for one sensor and range: no two sets, sensors or
 * ranges share a value, and no byte is 0xFF, the erased value. */
static const uint8_t *calib(uint8_t set, uint8_t id, uint8_t range)
{
  static uint8_t data[IMU_LEN];
  unsigned i;

  for (i = 0; i < IMU_LEN; i++)
  {
    data[i] = (uint8_t) ((set * 31U + i) & 0x7FU);
  }
  data[0] = set;
  data[1] = id;
  data[2] = range;
  return data;
}

/* --- driving a unit ------------------------------------------------------------- */

/* A unit out of production test: blank InfoMem, no card */
static void newUnit(void)
{
  hostStub_reset();
  hostStub_setTick(5000);
  memset(&card, 0, sizeof(card));
  memset(&flash, 0, sizeof(flash));
  memset(flash.config, 0xFF, sizeof(flash.config));
  memset(flash.calib, 0xFF, sizeof(flash.calib));
}

/* A restart: RAM is gone, InfoMem and the card stay */
static void boot(uint8_t docked)
{
  memset((void *) &shimmerStatus, 0, sizeof(shimmerStatus));
  memset(config()->rawBytes, 0, STOREDCONFIG_SIZE);
  memset(ShimCalib_getBytesPtr(), 0, RAM_MAX);
  ShimConfig_setRamCalibFlag(0);
  ShimCalib_ramTempInit();
  ShimDock_resetVariables();
  ShimSdPower_init();
  shimmerStatus.docked = docked;
  ShimConfig_loadSensorConfigAndCalib();
}

/* LogAndStream_syncConfigAndCalibOnSd(), which runs at undock if there is a
 * card */
static void undock(void)
{
  shimmerStatus.docked = 0;
  ShimSdPower_acquire(SD_HOLD_INFO_SYNC);
  if (ShimConfig_getFlagWriteCfgToSd())
  {
    ShimConfig_readRam();
    if (ShimSdCfgFile_generate())
    {
      ShimConfig_setFlagWriteCfgToSd(0, 1);
    }
  }
  else
  {
    ShimSdCfgFile_readSdConfiguration();
  }

  if (ShimConfig_getRamCalibFlag())
  {
    ShimCalib_ram2File();
    ShimConfig_setRamCalibFlag(0);
  }
  else if (ShimCalib_file2Ram())
  {
    ShimCalib_ram2File();
  }
  else
  {
#if defined(SHIMMER3)
    if (ShimCalib_repairLsm303MagDefaults())
    {
      ShimCalib_ram2File();
    }
#endif
    ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(1);
  }
  ShimSdPower_release(SD_HOLD_INFO_SYNC);
}

static uint16_t
putRecord(uint8_t *dump, uint16_t at, uint8_t id, uint8_t range, const uint8_t *data)
{
  memset(dump + at, 0, HDR);
  dump[at + SC_OFFSET_SENSOR_ID_L] = id;
  dump[at + SC_OFFSET_SENSOR_RANGE] = range;
  dump[at + SC_OFFSET_SENSOR_LENGTH] = IMU_LEN;
  dump[at + SC_OFFSET_SENSOR_TIMESTAMP] = (uint8_t) (id + range + 1U);
  memcpy(dump + at + HDR, data, IMU_LEN);
  return (uint16_t) (at + HDR + IMU_LEN);
}

static void setLenField(uint8_t *dump, uint16_t len)
{
  dump[SC_OFFSET_LENGTH_L] = len & 0xFF;
  dump[SC_OFFSET_LENGTH_H] = len >> 8;
}

/* A dump of set `set` for every sensor and range the firmware knows, as a host
 * builds one. Returns its size in bytes. */
static uint16_t buildDump(uint8_t *dump, uint8_t set)
{
  uint16_t at = SC_OFFSET_FIRST_SENSOR;
  unsigned e;

  memset(dump, 0, RAM_MAX);
  for (e = 0; e < nEntries; e++)
  {
    at = putRecord(dump, at, entries[e].id, entries[e].range,
        calib(set, entries[e].id, entries[e].range));
  }
  setLenField(dump, at - 2U);
  return at;
}

/* SET_CALIB_DUMP: the whole store, over Bluetooth */
static void setCalibDump(uint8_t set)
{
  static uint8_t dump[RAM_MAX];
  uint16_t size = buildDump(dump, set);
  uint16_t at;

  for (at = 0; at < size; at += 128)
  {
    ShimCalib_ramWrite(dump + at, (uint8_t) ((size - at > 128) ? 128 : size - at), at);
  }
}

/* A running unit with set 1 for every sensor and range, and nothing about it
 * waiting to go to a card */
static void calibratedUnit(void)
{
  newUnit();
  boot(1);
  setCalibDump(1);
}

/* One InfoMem write from the dock, as the bytes arrive. Returns the reply's
 * command byte: UART_ACK_RESPONSE if it was accepted. */
static uint8_t dockSetInfomem(const uint8_t *image, uint16_t offset, uint8_t len)
{
  uint8_t packet[UART_DATA_LEN_MAX + 2];
  unsigned n = 0, i;
  uint32_t crc;

  packet[n++] = '$';
  packet[n++] = UART_SET;
  packet[n++] = (uint8_t) (2 + 3 + len);
  packet[n++] = UART_COMP_SHIMMER;
  packet[n++] = UART_PROP_INFOMEM;
  packet[n++] = len;
  packet[n++] = offset & 0xFF;
  packet[n++] = offset >> 8;
  memcpy(packet + n, image + offset, len);
  n += len;
  crc = platform_crcData(packet, (uint8_t) n);
  packet[n++] = crc & 0xFF;
  packet[n++] = (crc >> 8) & 0xFF;

  dockReplyLen = 0;
  for (i = 0; i < n; i++)
  {
    ShimDock_rxCallback(packet[i]);
  }
  ShimDock_processCmd();
  ShimDock_sendRsp();
  return dockReplyLen ? dockReply[1] : 0;
}

/* SET_INFOMEM over Bluetooth, as far as calibration goes (ShimBt_processCmd):
 * the store takes each block the write touched, and ShimSdHead_config2SdHead()
 * then copies the store back over the configuration. */
static uint8_t btSetInfomem(const uint8_t *image, uint16_t offset, uint8_t len)
{
  ShimConfig_storedConfigSet(image + offset, offset, len);
  ShimConfig_checkAndCorrectConfig();
  ShimCalib_configBytesWriteToCalibDump(offset, len, 0);
  LogAndStream_infomemUpdate();
  ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(0);
  return UART_ACK_RESPONSE;
}

/* The whole image, as a host sends it */
static int writeInChunks(const uint8_t *image,
    uint16_t chunk,
    uint8_t (*write)(const uint8_t *, uint16_t, uint8_t))
{
  uint16_t at;
  int ok = 1;

  for (at = 0; at < HOST_INFOMEM_LEN; at += chunk)
  {
    uint16_t len = (HOST_INFOMEM_LEN - at < chunk) ? HOST_INFOMEM_LEN - at : chunk;
    ok = ok && (write(image, at, (uint8_t) len) == UART_ACK_RESPONSE);
  }
  return ok;
}

/* The configuration bytes now, with set `set` in the blocks of the ranges in
 * use and the gyro at `gyroRange`. */
static void newImage(uint8_t *image, uint8_t set, uint8_t gyroRange)
{
  gConfigBytes *img = (gConfigBytes *) image;
  unsigned b;

  memcpy(image, config()->rawBytes, STOREDCONFIG_SIZE);
  img->gyroRangeLsb = gyroRange & 0x03;
#if defined(SHIMMER3R)
  img->gyroRangeMsb = gyroRange >> 2;
#endif
  for (b = 0; b < N_BLOCKS; b++)
  {
    uint8_t range = (b == GYRO_BLOCK) ? gyroRange : rangeInUse(b);
    memcpy(image + blocks[b].at, calib(set, blocks[b].id, range), IMU_LEN);
  }
}

/* Every record is from set `rest`, except the ranges in use, from set
 * `inUse`. Set 0 is the firmware's default. Names each one that is wrong. */
static void expectStore(const char *what, const uint8_t *dump, uint8_t inUse, uint8_t rest)
{
  unsigned e, b;

  for (e = 0; e < nEntries; e++)
  {
    uint8_t set = rest;
    char msg[120];

    for (b = 0; b < N_BLOCKS; b++)
    {
      if ((blocks[b].id == entries[e].id) && (rangeInUse(b) == entries[e].range))
      {
        set = inUse;
      }
    }
    snprintf(msg, sizeof(msg), "%s: sensor %u range %u is %s%u", what,
        (unsigned) entries[e].id, (unsigned) entries[e].range,
        set ? "set " : "the default, not set ", (unsigned) (set ? set : inUse));
    expectTrue(msg,
        holds(dump, entries[e].id, entries[e].range,
            set ? calib(set, entries[e].id, entries[e].range) : entries[e].defaultData));
  }
}

/* The configuration's own blocks are the store's records for the ranges in
 * use */
static void expectConfigMatchesStore(const char *what)
{
  unsigned b;

  for (b = 0; b < N_BLOCKS_COPIED_BACK; b++)
  {
    char msg[100];

    snprintf(msg, sizeof(msg), "%s: the %s block is the store's record", what,
        blocks[b].name);
    expectTrue(msg,
        holds(ShimCalib_getBytesPtr(), blocks[b].id, rangeInUse(b),
            config()->rawBytes + blocks[b].at));
  }
}

/* What a restart keeps of a store holding `set` for every range: all of it on a
 * Shimmer3R, the ranges in use on a Shimmer3, which has no other copy. */
#if defined(SHIMMER3R)
#define KEPT_BY_RESTART(set) (set)
#else
#define KEPT_BY_RESTART(set) 0
#endif

/* --- start-up -------------------------------------------------------------------- */

/* DEV-1879, the first fault: calibrated for every range, restarted in the dock
 * with no calibration file on the card, then undocked. The undock creates the
 * file from the store. */
static void test_ranges_not_in_use_survive_a_restart(void)
{
  testCase("test_ranges_not_in_use_survive_a_restart");
  calibratedUnit();
  expectStore("before", ShimCalib_getBytesPtr(), 1, 1);

  boot(1);
  expectStore("after a restart", ShimCalib_getBytesPtr(), 1, KEPT_BY_RESTART(1));
  expectConfigMatchesStore("after a restart");
#if defined(SHIMMER3R)
  expectStore("in flash", flash.calib, 1, 1);
#endif

  card.inserted = 1;
  undock();
  expectU("the undock wrote the card's file", card.writeOpens, 1);
  expectStore("on the card", card.file, 1, KEPT_BY_RESTART(1));

  /* Started up undocked, start-up itself creates the file */
  calibratedUnit();
  card.inserted = 1;
  boot(0);
  expectU("start-up wrote the card's file", card.writeOpens, 1);
  expectStore("on the card, from start-up", card.file, 1, KEPT_BY_RESTART(1));
}

/* A card with a calibration file still has the last word */
static void test_card_file_wins_at_start_up(void)
{
  testCase("test_card_file_wins_at_start_up");
  calibratedUnit();
  card.inserted = 1;
  card.hasFile = 1;
  card.len = buildDump(card.file, 2);
  boot(0);
  expectU("the card's file is not written", card.writeOpens, 0);
  expectStore("from the card", ShimCalib_getBytesPtr(), 2, 2);
  expectConfigMatchesStore("from the card");
}

/* InfoMem with nothing in it: the configuration gets the default calibration of
 * the ranges it selects. It used to be copied from an empty store, as zeros,
 * and the zeros were then filed as the calibration of the ranges in use. */
static void test_new_unit_gets_the_defaults(void)
{
  unsigned b;

  testCase("test_new_unit_gets_the_defaults");
  newUnit();
  boot(1);
  expectStore("new unit", ShimCalib_getBytesPtr(), 0, 0);
  expectConfigMatchesStore("new unit");
  for (b = 0; b < N_BLOCKS_COPIED_BACK; b++)
  {
    expectFalse(blocks[b].name, isZero(config()->rawBytes + blocks[b].at, IMU_LEN));
    expectTrue("and InfoMem has the same block",
        memcmp(flash.config + blocks[b].at, config()->rawBytes + blocks[b].at, IMU_LEN) == 0);
  }
}

#if defined(SHIMMER3R)

/* The configuration can be written back to InfoMem while start-up is reading or
 * correcting it, and on a Shimmer3R that writes the store too. So the flash
 * copy has to be in RAM by then. */
static void test_start_up_write_keeps_the_flash_copy(void)
{
  testCase("test_start_up_write_keeps_the_flash_copy");

  /* A configuration start-up corrects: another unit's MAC address */
  calibratedUnit();
  config()->macAddr[5] ^= 0xFF;
  LogAndStream_infomemUpdate();
  boot(1);
  expectU("the address was corrected in InfoMem",
      ((gConfigBytes *) flash.config)->macAddr[5], macBytes[5]);
  expectStore("configuration corrected", ShimCalib_getBytesPtr(), 1, 1);
  expectStore("configuration corrected, flash", flash.calib, 1, 1);

  /* No configuration, so start-up writes the default one */
  calibratedUnit();
  memset(flash.config, 0xFF, sizeof(flash.config));
  boot(1);
  expectStore("configuration replaced", ShimCalib_getBytesPtr(), 1, 1);
  expectStore("configuration replaced, flash", flash.calib, 1, 1);
  expectConfigMatchesStore("configuration replaced");
}

/* What is not a valid copy: each one is refused, and the unit starts from the
 * defaults and the configuration, as it did before there was a copy to use. */
static void test_invalid_flash_copy_is_refused(void)
{
  static const struct
  {
    const char *name;
    uint16_t eraseFrom; /* flash reads 0xFF from here on */
    int32_t lenField;   /* -1: as written */
  } cases[] = {
    { "blank flash", 0, -1 },
    { "write cut short before the last quadword", RAM_MAX - 16, -1 },
    { "write cut short half way", 512, -1 },
    { "length 0", RAM_MAX, 0 },
    { "length 7, short of the version header", RAM_MAX, 7 },
    { "length 1023, past the store", RAM_MAX, 1023 },
    { "length 0xFFFF", RAM_MAX, 0xFFFF },
  };

  unsigned i;

  testCase("test_invalid_flash_copy_is_refused");
  for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
  {
    calibratedUnit();
    if (cases[i].lenField >= 0)
    {
      setLenField(flash.calib, (uint16_t) cases[i].lenField);
    }
    memset(flash.calib + cases[i].eraseFrom, 0xFF, RAM_MAX - cases[i].eraseFrom);
    flash.calibReads = 0;
    boot(1);
    expectStore(cases[i].name, ShimCalib_getBytesPtr(), 1, 0);
    expectConfigMatchesStore(cases[i].name);
    if (cases[i].eraseFrom < RAM_MAX)
    {
      expectU("an unfinished copy is not read past its last quadword", flash.calibReads, 16);
    }
  }

  /* The other side of each length limit */
  calibratedUnit();
  setLenField(flash.calib, SC_OFFSET_FIRST_SENSOR - 2U);
  boot(1);
  expectStore("length 8, a header and no records", ShimCalib_getBytesPtr(), 1, 0);
  calibratedUnit();
  setLenField(flash.calib, RAM_MAX - 2U);
  boot(1);
  expectStore("length 1022, a full store", ShimCalib_getBytesPtr(), 1, 1);
}

/* A copy another firmware version wrote is kept: its records, their timestamps
 * and any a host added. Only what it has no record for is added, and the header
 * gets this firmware's version. */
static void test_older_copy_is_kept_and_completed(void)
{
  static const uint8_t hostRecord[IMU_LEN] = { 0x42, 0x43, 0x44 };
  uint8_t missing = blocks[3].id; /* WR accel */
  uint8_t ts[SC_TIMESTAMP_LENGTH];
  uint8_t otherGyro;
  uint16_t at = SC_OFFSET_FIRST_SENSOR;
  unsigned e;

  testCase("test_older_copy_is_kept_and_completed");
  calibratedUnit();
  otherGyro = (uint8_t) ((ShimConfig_gyroRangeGet() + 1U) % GYRO_RANGE_CFG_COUNT);
  memset(flash.calib, 0, sizeof(flash.calib));
  for (e = 0; e < nEntries; e++)
  {
    if (entries[e].id != missing)
    {
      at = putRecord(flash.calib, at, entries[e].id, entries[e].range,
          calib(1, entries[e].id, entries[e].range));
    }
  }
  at = putRecord(flash.calib, at, SC_SENSOR_HOST_ECG, 0, hostRecord);
  setLenField(flash.calib, at - 2U);
  flash.calib[SC_OFFSET_VER_FW_MAJOR_L] = 0;
  flash.calib[SC_OFFSET_VER_FW_MINOR_L] = 1;
  memcpy(ts, tsOf(flash.calib, GYRO_SENSOR, otherGyro), sizeof(ts));

  boot(1);
  for (e = 0; e < nEntries; e++)
  {
    char msg[80];
    int isMissing = (entries[e].id == missing);
    int isInUse = isMissing && (entries[e].range == rangeInUse(3));

    snprintf(msg, sizeof(msg), "sensor %u range %u", (unsigned) entries[e].id,
        (unsigned) entries[e].range);
    expectTrue(msg,
        holds(ShimCalib_getBytesPtr(), entries[e].id, entries[e].range,
            (isMissing && !isInUse) ? entries[e].defaultData :
                                      calib(1, entries[e].id, entries[e].range)));
  }
  expectTrue("a host's own record is kept",
      holds(ShimCalib_getBytesPtr(), SC_SENSOR_HOST_ECG, 0, hostRecord));
  expectTrue("a record keeps its timestamp",
      memcmp(tsOf(ShimCalib_getBytesPtr(), GYRO_SENSOR, otherGyro), ts, sizeof(ts)) == 0);
  expectU("the header has this firmware's major version",
      ShimCalib_getBytesPtr()[SC_OFFSET_VER_FW_MAJOR_L], FW_VERSION_MAJOR);
  expectU("and minor", ShimCalib_getBytesPtr()[SC_OFFSET_VER_FW_MINOR_L], FW_VERSION_MINOR);
}

/* Older firmware that first started on blank flash stored zeros as the
 * calibration of the ranges its default configuration uses. A host that then
 * wrote a configuration left them in the flash copy, at any range it moved a
 * sensor off. A restart used to clear them, so the copy must not bring them
 * back. */
static void test_zero_records_in_the_copy_get_the_defaults(void)
{
  static const uint8_t zeros[IMU_LEN];
  static const uint8_t almostZeros[IMU_LEN] = { [IMU_LEN - 1U] = 100 };
  uint8_t bootRange, range, otherAccel;
  unsigned b, e;

  testCase("test_zero_records_in_the_copy_get_the_defaults");
  newUnit();
  boot(1);
  bootRange = ShimConfig_gyroRangeGet();
  range = (uint8_t) (bootRange - 1U);
  buildDump(flash.calib, 1);
  for (b = 0; b < N_BLOCKS; b++)
  {
    memcpy((uint8_t *) findRecord(flash.calib, blocks[b].id, rangeInUse(b)) + HDR,
        zeros, IMU_LEN);
    memcpy(flash.config + blocks[b].at, calib(1, blocks[b].id, rangeInUse(b)), IMU_LEN);
  }
  otherAccel = (uint8_t) ((config()->lnAccelRange + 1U) & 3U);
  memcpy((uint8_t *) findRecord(flash.calib, SC_SENSOR_LSM6DSV_ACCEL, otherAccel) + HDR,
      almostZeros, IMU_LEN);
  ((gConfigBytes *) flash.config)->gyroRangeLsb = range & 3U;
  memcpy(flash.config + blocks[1].at, calib(1, GYRO_SENSOR, range), IMU_LEN);

  boot(1);
  expectU("the gyro's range", ShimConfig_gyroRangeGet(), range);
  for (e = 0; e < nEntries; e++)
  {
    char msg[80];
    int wasLeftAtZero = (entries[e].id == GYRO_SENSOR) && (entries[e].range == bootRange);

    if ((entries[e].id == SC_SENSOR_LSM6DSV_ACCEL) && (entries[e].range == otherAccel))
    {
      expectTrue("a record with any byte set is kept",
          holds(ShimCalib_getBytesPtr(), entries[e].id, entries[e].range, almostZeros));
      continue;
    }
    snprintf(msg, sizeof(msg), "sensor %u range %u is %s", (unsigned) entries[e].id,
        (unsigned) entries[e].range, wasLeftAtZero ? "the default" : "set 1");
    expectTrue(msg,
        holds(ShimCalib_getBytesPtr(), entries[e].id, entries[e].range,
            wasLeftAtZero ? entries[e].defaultData :
                            calib(1, entries[e].id, entries[e].range)));
  }
}

/* Where the copy and the configuration disagree about a range in use */
static void test_flash_copy_against_the_configuration(void)
{
  uint8_t range, newRange;
  uint8_t ts[SC_TIMESTAMP_LENGTH];

  testCase("test_flash_copy_against_the_configuration");

  /* They agree: the record stays as it is, timestamp included */
  calibratedUnit();
  range = ShimConfig_gyroRangeGet();
  memcpy(ts, tsOf(flash.calib, GYRO_SENSOR, range), sizeof(ts));
  expectFalse("the record has a timestamp", isZero(ts, sizeof(ts)));
  boot(1);
  expectTrue("agree: the record keeps its timestamp",
      memcmp(tsOf(ShimCalib_getBytesPtr(), GYRO_SENSOR, range), ts, sizeof(ts)) == 0);

  /* The configuration is newer: a Bluetooth calibration command writes InfoMem
   * before it updates the store, so flash has the new block and the old record.
   * An older firmware's dock write leaves the same. */
  calibratedUnit();
  memcpy(config()->gyroCalib.rawBytes, calib(2, GYRO_SENSOR, range), IMU_LEN);
  LogAndStream_infomemUpdate();
  boot(1);
  expectTrue("newer block: it replaces the record",
      holds(ShimCalib_getBytesPtr(), GYRO_SENSOR, range, calib(2, GYRO_SENSOR, range)));
  expectTrue("and has the zero timestamp of a block of unknown age",
      isZero(tsOf(ShimCalib_getBytesPtr(), GYRO_SENSOR, range), SC_TIMESTAMP_LENGTH));
  expectTrue("the range beside it is untouched",
      holds(ShimCalib_getBytesPtr(), GYRO_SENSOR, range + 1U,
          calib(1, GYRO_SENSOR, range + 1U)));

  /* A range changed on its own, as SET_GYRO_RANGE does: InfoMem has the new
   * range beside the old range's block */
  calibratedUnit();
  newRange = range + 1U;
  ShimConfig_gyroRangeSet(newRange);
  LogAndStream_infomemUpdate();
  boot(1);
  expectU("the new range is in use", ShimConfig_gyroRangeGet(), newRange);
  expectStore("range changed on its own", ShimCalib_getBytesPtr(), 1, 1);
  expectConfigMatchesStore("range changed on its own");

  /* A block that was never written says nothing */
  calibratedUnit();
  memset(config()->gyroCalib.rawBytes, 0xFF, IMU_LEN);
  LogAndStream_infomemUpdate();
  boot(1);
  expectStore("erased block", ShimCalib_getBytesPtr(), 1, 1);
  expectConfigMatchesStore("erased block");
}

#endif /* SHIMMER3R */

/* A damaged file on the card clears the store before it is found out. The
 * rebuild has to bring every range back, or the InfoMem write that follows
 * replaces the flash copy with defaults. */
static void test_damaged_card_file_keeps_the_store(void)
{
  testCase("test_damaged_card_file_keeps_the_store");
  calibratedUnit();
  card.inserted = 1;
  card.hasFile = 1;
  card.len = buildDump(card.file, 2) / 2U;
  undock();
  expectU("undock: the card's file is not written", card.writeOpens, 0);
  expectStore("undock", ShimCalib_getBytesPtr(), 1, KEPT_BY_RESTART(1));
#if defined(SHIMMER3R)
  expectStore("undock, in flash", flash.calib, 1, 1);
#endif

  calibratedUnit();
  card.inserted = 1;
  card.hasFile = 1;
  card.len = buildDump(card.file, 2) / 2U;
  boot(0);
  expectU("start-up: the card's file is not written", card.writeOpens, 0);
  expectStore("start-up", ShimCalib_getBytesPtr(), 1, KEPT_BY_RESTART(1));
}

/* RESET_CALIBRATION_VALUE puts the defaults in the store, and a restart must
 * not bring the old calibration back from flash */
static void test_reset_to_defaults_survives_a_restart(void)
{
  testCase("test_reset_to_defaults_survives_a_restart");
  calibratedUnit();
  ShimCalib_init();
  ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(1);
  boot(1);
  expectStore("after the reset", ShimCalib_getBytesPtr(), 0, 0);
}

/* --- the dock's InfoMem write ------------------------------------------------------ */

/* DEV-1879, the second fault: a calibration written from the dock reached the
 * configuration bytes only. */
static void test_dock_write_reaches_the_store(void)
{
  static uint8_t image[STOREDCONFIG_SIZE];
  unsigned b;

  testCase("test_dock_write_reaches_the_store");
  calibratedUnit();
  newImage(image, 2, ShimConfig_gyroRangeGet());
  expectTrue("every page is acknowledged", writeInChunks(image, 128, dockSetInfomem));

  expectStore("after the write", ShimCalib_getBytesPtr(), 2, 1);
  for (b = 0; b < N_BLOCKS; b++)
  {
    expectTrue(blocks[b].name,
        holds(ShimCalib_getBytesPtr(), blocks[b].id, rangeInUse(b),
            calib(2, blocks[b].id, rangeInUse(b))));
    expectFalse("with the time of the write",
        isZero(tsOf(ShimCalib_getBytesPtr(), blocks[b].id, rangeInUse(b)), SC_TIMESTAMP_LENGTH));
  }
#if defined(SHIMMER3R)
  expectStore("in flash", flash.calib, 2, 1);
#endif
  expectU("the store is not marked for writing to the card",
      ShimConfig_getRamCalibFlag(), 0);

  /* No calibration file: the undock creates it from the store */
  card.inserted = 1;
  undock();
  expectU("the undock wrote the card's file", card.writeOpens, 1);
  expectStore("on the card", card.file, 2, 1);

  /* The configuration is not taken back to the old calibration by whatever
   * copies the store over it next */
  ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(0);
  for (b = 0; b < N_BLOCKS; b++)
  {
    expectTrue("the configuration keeps the new block",
        memcmp(config()->rawBytes + blocks[b].at, image + blocks[b].at, IMU_LEN) == 0);
  }
}

/* The host can write the card's file itself while the unit is docked. The
 * undock has to load that file, not replace it. */
static void test_dock_write_leaves_the_card_file_alone(void)
{
  static uint8_t image[STOREDCONFIG_SIZE];

  testCase("test_dock_write_leaves_the_card_file_alone");
  calibratedUnit();
  newImage(image, 2, ShimConfig_gyroRangeGet());
  writeInChunks(image, 128, dockSetInfomem);
  card.inserted = 1;
  card.hasFile = 1;
  card.len = buildDump(card.file, 3);
  undock();
  expectU("the undock does not write the card's file", card.writeOpens, 0);
  expectStore("from the card", ShimCalib_getBytesPtr(), 3, 3);
  expectConfigMatchesStore("from the card");

  /* A calibration Bluetooth left waiting for the card is still waiting */
  calibratedUnit();
  ShimConfig_setRamCalibFlag(1);
  newImage(image, 2, ShimConfig_gyroRangeGet());
  writeInChunks(image, 128, dockSetInfomem);
  expectU("a flag Bluetooth set is not cleared", ShimConfig_getRamCalibFlag(), 1);
}

/* A write that touches no calibration block, and one that is refused */
static void test_dock_write_without_calibration(void)
{
  static uint8_t image[STOREDCONFIG_SIZE + 4]; /* the refused write runs over */
  static uint8_t before[RAM_MAX];

  testCase("test_dock_write_without_calibration");
  calibratedUnit();
  newImage(image, 2, ShimConfig_gyroRangeGet());
  memcpy(before, ShimCalib_getBytesPtr(), RAM_MAX);
  expectU("bytes 0-33 are accepted", dockSetInfomem(image, 0, 34), UART_ACK_RESPONSE);
  expectU("bytes 256-383 are accepted", dockSetInfomem(image, 256, 128), UART_ACK_RESPONSE);
  expectTrue("the store is as it was",
      memcmp(before, ShimCalib_getBytesPtr(), RAM_MAX) == 0);
  expectU("a write past the end is refused",
      dockSetInfomem(image, STOREDCONFIG_SIZE - 4U, 8), UART_BAD_ARG_RESPONSE);
  expectTrue("and changes nothing", memcmp(before, ShimCalib_getBytesPtr(), RAM_MAX) == 0);
}

/* The Shimmer3R's gyro range is split across the configuration: two bits ahead
 * of the gyro's block, one after it, in the next 128-byte page. Every pair of
 * ranges, by both routes, at page size and at the 64 bytes some hosts use: the
 * block ends up under its own range and no other range changes. On the way the
 * range can read as 6 or 7, which the gyro does not have. The record that makes
 * may stay (seen on a unit), but only as zeros, not with the block in it. */
static void test_gyro_range_change(void)
{
  static uint8_t image[STOREDCONFIG_SIZE];
  /* 21 and 70 split the block itself, and 70 also has its end and the high bit
   * in one write */
  static const uint16_t chunks[] = { 128, 64, 70, 21 };
  unsigned c, route;
  uint8_t from, to;
#if defined(SHIMMER3R)
  uint8_t none;
  const uint8_t count = GYRO_RANGE_CFG_COUNT;
#else
  const uint8_t count = SC_SENSOR_RANGE_MAX_MPU9X50_ICM20948_GYRO;
#endif

  testCase("test_gyro_range_change");
  for (route = 0; route < 2; route++)
  {
    for (c = 0; c < sizeof(chunks) / sizeof(chunks[0]); c++)
    {
      for (from = 0; from < count; from++)
      {
        for (to = 0; to < count; to++)
        {
          char what[80];

          newUnit();
          boot(1);
          ShimConfig_gyroRangeSet(from);
          setCalibDump(1);
          newImage(image, 2, to);
          writeInChunks(image, chunks[c], route ? btSetInfomem : dockSetInfomem);
          snprintf(what, sizeof(what), "%s, %u-byte writes, range %u to %u",
              route ? "Bluetooth" : "dock", (unsigned) chunks[c], from, to);
          expectU(what, ShimConfig_gyroRangeGet(), to);
          expectStore(what, ShimCalib_getBytesPtr(), 2, 1);
          expectTrue(what,
              memcmp(config()->gyroCalib.rawBytes, calib(2, GYRO_SENSOR, to), IMU_LEN) == 0);
#if defined(SHIMMER3R)
          for (none = GYRO_RANGE_CFG_COUNT; none < 8U; none++)
          {
            const uint8_t *rec = findRecord(ShimCalib_getBytesPtr(), GYRO_SENSOR, none);

            expectTrue("a range the gyro does not have holds nothing",
                (rec == NULL) || isZero(rec + HDR, IMU_LEN));
          }
#endif
        }
      }
    }
  }
}

#if defined(SHIMMER3R)
/* The split when the second half does not come, or comes to something else */
static void test_gyro_range_split_edges(void)
{
  static uint8_t image[STOREDCONFIG_SIZE];

  testCase("test_gyro_range_split_edges");

  /* Page 0 alone: the block belongs to the range the configuration then shows */
  newUnit();
  boot(1);
  ShimConfig_gyroRangeSet(GYRO_RANGE_CFG_500DPS);
  setCalibDump(1);
  newImage(image, 2, GYRO_RANGE_CFG_1000DPS);
  dockSetInfomem(image, 0, 128);
  expectTrue("page 0 alone: filed under the range shown",
      holds(ShimCalib_getBytesPtr(), GYRO_SENSOR, GYRO_RANGE_CFG_1000DPS,
          calib(2, GYRO_SENSOR, GYRO_RANGE_CFG_1000DPS)));

  /* The high bit alone, with no block before it: a range change, and the block
   * in the configuration is still the old range's */
  newUnit();
  boot(1);
  ShimConfig_gyroRangeSet(GYRO_RANGE_CFG_125DPS);
  setCalibDump(1);
  newImage(image, 1, GYRO_RANGE_CFG_2000DPS);
  dockSetInfomem(image, 128, 128);
  expectU("page 1 alone: the range changed", ShimConfig_gyroRangeGet(), GYRO_RANGE_CFG_2000DPS);
  expectStore("page 1 alone", ShimCalib_getBytesPtr(), 1, 1);

  /* Two whole writes, the second changing the high bit: the range the first one
   * wrote keeps the first one's calibration, not what was there before it */
  newUnit();
  boot(1);
  ShimConfig_gyroRangeSet(GYRO_RANGE_CFG_125DPS);
  setCalibDump(1);
  newImage(image, 2, GYRO_RANGE_CFG_125DPS);
  writeInChunks(image, 128, dockSetInfomem);
  newImage(image, 3, GYRO_RANGE_CFG_2000DPS);
  writeInChunks(image, 128, dockSetInfomem);
  expectTrue("two writes: range 125 dps is the first one's",
      holds(ShimCalib_getBytesPtr(), GYRO_SENSOR, GYRO_RANGE_CFG_125DPS,
          calib(2, GYRO_SENSOR, GYRO_RANGE_CFG_125DPS)));
  expectTrue("two writes: range 2000 dps is the second one's",
      holds(ShimCalib_getBytesPtr(), GYRO_SENSOR, GYRO_RANGE_CFG_2000DPS,
          calib(3, GYRO_SENSOR, GYRO_RANGE_CFG_2000DPS)));

  /* The store is replaced between the two pages: what page 0 displaced is out
   * of date, and must not be put back */
  newUnit();
  boot(1);
  ShimConfig_gyroRangeSet(GYRO_RANGE_CFG_500DPS);
  setCalibDump(1);
  newImage(image, 2, GYRO_RANGE_CFG_2000DPS);
  dockSetInfomem(image, 0, 128);
  setCalibDump(3);
  dockSetInfomem(image, 128, 128);
  expectTrue("replaced between pages: range 125 dps is the new store's",
      holds(ShimCalib_getBytesPtr(), GYRO_SENSOR, GYRO_RANGE_CFG_125DPS,
          calib(3, GYRO_SENSOR, GYRO_RANGE_CFG_125DPS)));
}
#endif

int main(void)
{
  hostTestSilenceUnused();
  listEntries();

  test_ranges_not_in_use_survive_a_restart();
  test_card_file_wins_at_start_up();
  test_new_unit_gets_the_defaults();
#if defined(SHIMMER3R)
  test_start_up_write_keeps_the_flash_copy();
  test_invalid_flash_copy_is_refused();
  test_older_copy_is_kept_and_completed();
  test_zero_records_in_the_copy_get_the_defaults();
  test_flash_copy_against_the_configuration();
#endif
  test_damaged_card_file_keeps_the_store();
  test_reset_to_defaults_survives_a_restart();
  test_dock_write_reaches_the_store();
  test_dock_write_leaves_the_card_file_alone();
  test_dock_write_without_calibration();
  test_gyro_range_change();
#if defined(SHIMMER3R)
  test_gyro_range_split_edges();
#endif

  return hostTestReport("calibration store persistence (" PLATFORM_NAME ")");
}

#endif /* SHIMMER_HOST_TEST */
