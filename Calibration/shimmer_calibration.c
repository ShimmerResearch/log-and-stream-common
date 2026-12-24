/*
 * shimmer_calibration.c
 *
 *  Created on: Jul 11, 2016
 *      Author: WeiboP
 *
 *  Edited on: Jul 26, 2017
 *      Author: Sam OM
 */

#include "shimmer_calibration.h"

#include <stdint.h>
#include <string.h>

#include "log_and_stream_externs.h"
#include "log_and_stream_includes.h"
#include "shimmer_definitions.h"
#include "version.h"

#if defined(SHIMMER3)
#include "msp430.h"

#include "../5xx_HAL/hal_Board.h"
#include "../5xx_HAL/hal_RTC.h"
#include "../BMPX80/bmpX80.h"
#include "../LSM303AHTR/lsm303ahtr.h"
#include "../LSM303DLHC/lsm303dlhc.h"
#include "../RN4X/RN4X.h"
#elif defined(SHIMMER3R)
#include "hal_Infomem.h"

#include "stm32u5xx.h"
#endif

#if USE_FATFS
#include "ff.h"
#endif

void ShimCalib_initVer(void);
uint8_t ShimCalib_findLength(sc_t *sc1);

uint8_t shimmerCalib_ram[SHIMMER_CALIB_RAM_MAX], shimmerCalib_macId[5],
    shimmerCalib_ramTemp[SHIMMER_CALIB_RAM_MAX];
uint16_t shimmerCalib_ramLen, shimmerCalib_ramTempLen, shimmerCalib_ramTempMax;
/* ShimCalib_getRamChangeCount() */
static uint8_t shimmerCalib_ramChangeCount;
#if defined(SHIMMER3R)
/* While set, a default is stored only where the store has no record
 * (ShimCalib_defaultWrite) */
static uint8_t shimmerCalib_seedMissingOnly;
#endif

uint8_t ShimCalib_getRamChangeCount(void)
{
  return shimmerCalib_ramChangeCount;
}

void ShimCalib_init(void)
{
  shimmerCalib_ramLen = 8;

  memcpy(&shimmerCalib_macId[0], ShimBt_macIdStrPtrGet() + 8, 4);
  shimmerCalib_macId[4] = 0;

  memset(shimmerCalib_ram, 0, SHIMMER_CALIB_RAM_MAX);
  shimmerCalib_ramChangeCount++;
  shimmerCalib_ram[SC_OFFSET_LENGTH_L] = shimmerCalib_ramLen & 0xff;
  shimmerCalib_ram[SC_OFFSET_LENGTH_H] = (shimmerCalib_ramLen >> 8) & 0xff;
  ShimCalib_initVer();

  ShimCalib_defaultAll();
}

#if defined(SHIMMER3R)
/* Load the store from the copy that InfoMem_update() keeps in flash. Returns 0
 * if it was loaded, 1 if there is no valid copy, in which case the store is
 * left as it was.
 *
 * A copy is valid if both of these hold:
 *   - its last quadword has been written. InfoMem_update() erases the pages and
 *     then programs the copy in ascending order, so a last quadword that reads
 *     as erased means blank flash, or a write that power loss cut short. It is
 *     looked at first, so that nothing else of an unfinished copy is read;
 *   - its length field covers at least the version header and fits the store:
 *     the rule for the card's file and for a dump written over Bluetooth. That
 *     also refuses a copy written before the store was first filled, which is
 *     all zeros.
 *
 * The firmware version in the header is not looked at. A record means the same
 * whichever firmware wrote it, so a copy from an older one is kept, and gets
 * this firmware's default for any sensor and range it has no record for, or one
 * of all zeros. */
static uint8_t ShimCalib_flash2Ram(void)
{
  uint8_t lastQuadWord[QUAD_WORD_BYTE_SIZE];
  uint16_t declaredLen = 0;
  uint8_t i;

  InfoMem_readCalib(lastQuadWord, SHIMMER_CALIB_RAM_MAX - sizeof(lastQuadWord),
      sizeof(lastQuadWord));
  for (i = 0; (i < sizeof(lastQuadWord)) && (lastQuadWord[i] == 0xFF); i++)
  {
  }
  if (i == sizeof(lastQuadWord))
  {
    return 1;
  }

  InfoMem_readCalib((uint8_t *) &declaredLen, SC_OFFSET_LENGTH_L, sizeof(declaredLen));
  if ((declaredLen < SC_OFFSET_FIRST_SENSOR - 2U)
      || ((uint32_t) declaredLen + 2U > SHIMMER_CALIB_RAM_MAX))
  {
    return 1;
  }

  InfoMem_readCalib(shimmerCalib_ram, 0, SHIMMER_CALIB_RAM_MAX);
  shimmerCalib_ramChangeCount++;
  ShimCalib_checkRamLen();
  ShimCalib_initVer();

  shimmerCalib_seedMissingOnly = 1;
  ShimCalib_defaultAll();
  shimmerCalib_seedMissingOnly = 0;
  return 0;
}
#endif

/* Fill the store for start-up, or after a damaged card file has replaced it:
 * from the flash copy on a Shimmer3R that holds a valid one, otherwise from the
 * firmware's defaults. A Shimmer3 has no flash copy of the store. Either way
 * the configuration's calibration is still to be applied on top
 * (ShimCalib_initFromConfigBytesAll).
 *
 * At start-up this has to run before anything writes InfoMem: on a Shimmer3R
 * every InfoMem write stores the RAM copy of the store too. */
void ShimCalib_initFromFlashOrDefaults(void)
{
  ShimCalib_init();
#if defined(SHIMMER3R)
  ShimCalib_flash2Ram();
#endif
}

void ShimCalib_initVer(void)
{
  shimmerCalib_ram[SC_OFFSET_VER_HW_ID_L] = DEVICE_VER & 0xff;
  shimmerCalib_ram[SC_OFFSET_VER_HW_ID_H] = (DEVICE_VER >> 8) & 0xff;
  shimmerCalib_ram[SC_OFFSET_VER_FW_ID_L] = FW_IDENTIFIER & 0xff;
  shimmerCalib_ram[SC_OFFSET_VER_FW_ID_H] = (FW_IDENTIFIER >> 8) & 0xff;
  shimmerCalib_ram[SC_OFFSET_VER_FW_MAJOR_L] = FW_VERSION_MAJOR & 0xff;
  shimmerCalib_ram[SC_OFFSET_VER_FW_MAJOR_H] = (FW_VERSION_MAJOR >> 8) & 0xff;
  shimmerCalib_ram[SC_OFFSET_VER_FW_MINOR_L] = FW_VERSION_MINOR & 0xff;
  shimmerCalib_ram[SC_OFFSET_VER_FW_INTER_L] = FW_VERSION_PATCH & 0xff;
}

uint8_t ShimCalib_findLength(sc_t *sc1)
{
  switch (sc1->id)
  {
#if defined(SHIMMER3)
    case SC_SENSOR_ANALOG_ACCEL:
      return SC_DATA_LEN_ANALOG_ACCEL;
    case SC_SENSOR_MPU9X50_ICM20948_GYRO:
      return SC_DATA_LEN_MPU9X50_ICM20948_GYRO;
    case SC_SENSOR_LSM303_ACCEL:
      return SC_DATA_LEN_LSM303_ACCEL;
    case SC_SENSOR_LSM303_MAG:
      return SC_DATA_LEN_LSM303_MAG;
    case SC_SENSOR_BMP180_PRESSURE:
      return SC_DATA_LEN_BMP180;
#elif defined(SHIMMER3R)
    case SC_SENSOR_LSM6DSV_ACCEL:
    case SC_SENSOR_LSM6DSV_GYRO:
    case SC_SENSOR_LIS2DW12_ACCEL:
    case SC_SENSOR_ADXL371_ACCEL:
    case SC_SENSOR_LIS3MDL_MAG:
    case SC_SENSOR_LIS2MDL_MAG:
      return SC_DATA_LEN_STD_IMU_CALIB;
#endif
    default:
      return 0;
  }
}

uint8_t *ShimCalib_getBytesPtr(void)
{
  return &shimmerCalib_ram[0];
}

static void ShimCalib_ram2FileOnCard(void)
{
  char cal_file_name[48] = "";
#if _FATFS == FATFS_V_0_08B
  DIRS gdc;
#elif _FATFS == FATFS_V_0_12C
  DIR gdc;
#endif
  FIL gfc;
  //sc_t sc1;
  UINT bw;
  FRESULT res;
  uint8_t this_write_size;

  shimmerCalib_ramLen = min(*(uint16_t *) shimmerCalib_ram, SHIMMER_CALIB_RAM_MAX - 2);

  if (shimmerCalib_ramLen > 0)
  {
    strcpy((char *) cal_file_name, "/Calibration");
    res = f_opendir(&gdc, "/Calibration");
    if (res)
    {
      res = f_opendir(&gdc, "/calibration");
      if (res)
      {
        if (res == FR_NO_PATH)
        { //we'll have to make /Calibration first
          res = f_mkdir("/Calibration");
        }
      }
      else
      {
        strcpy((char *) cal_file_name, "/calibration");
      }
    }
    strcat(cal_file_name, "/calib_");
    strcat(cal_file_name, (char *) shimmerCalib_macId);

    /* Rewritten in place and cut to length, never FA_CREATE_ALWAYS: truncating
     * an existing file moves FatFs's next-free-cluster hint back to it, and the
     * next log's first allocation then reads the FAT through every used
     * cluster on the card (DEV-1429; see ShimSdCfgFile_generate()). */
    res = f_open(&gfc, cal_file_name, (FA_WRITE | FA_OPEN_ALWAYS));
    if (res == FR_NO_FILE)
    {
      return;
    }

    while (gfc.fptr < shimmerCalib_ramLen + 2U)
    {
      this_write_size = min(shimmerCalib_ramLen + 2 - gfc.fptr, SHIMMER_CALIB_COPY_SIZE);
      f_write(&gfc, shimmerCalib_ram + gfc.fptr, this_write_size, &bw);
    }

    f_truncate(&gfc);
    f_close(&gfc);
#if defined(SHIMMER3)
    _delay_cycles(1200000); //50ms
#elif defined(SHIMMER3R)
    HAL_Delay(50); //50ms
    ShimSd_setFileTimestamp(cal_file_name);
#endif
  }
}

/* The calibration file's write and read hold the card while they use it
 * (SDCard/shimmer_sd_power.h). The card is always on here today - the undock's
 * bring-up leaves it powered and mounted - but one that is off would send the
 * first f_opendir() into the card driver's timeout (DEV-1742). The hold
 * switches such a card on first, and off again after, if nothing else holds
 * it. Does nothing to the card's power while it is on, or (Shimmer3R) docked
 * or on USB-C, where it is not the MCU's to switch. */
void ShimCalib_ram2File(void)
{
  ShimSdPower_acquire(SD_HOLD_CALIB_FILE);
  ShimCalib_ram2FileOnCard();
  ShimSdPower_release(SD_HOLD_CALIB_FILE);
}

/*
 * if there wasn't a calibration/calibration file, new file won't be created.
 * ram buffer will use 0 as length, 00000 as content
 */
static uint8_t ShimCalib_file2RamFromCard(void)
{
#if USE_FATFS
  char cal_file_name[48] = "";
#if _FATFS == FATFS_V_0_08B
  DIRS gdc;
#elif _FATFS == FATFS_V_0_12C
  DIR gdc;
  FILINFO calibFileInfo;
#endif
  FIL gfc;
  UINT bw;
  FRESULT res;
  uint8_t this_read_size;
  uint16_t offset = 0;
  uint8_t readFailed = 0;
  uint16_t declaredLen;

  strcpy(cal_file_name, "/Calibration"); //"/Calibration/calibParams"
  if (f_opendir(&gdc, "/Calibration"))
  {
    if (f_opendir(&gdc, "/calibration"))
    {
      //CalibDefault(sensor);
      return 1;
    }
    else
    {
      strcpy(cal_file_name, "/calibration");
    }
  }
  strcat(cal_file_name, "/calib_");
  strcat(cal_file_name, (char *) shimmerCalib_macId);

  res = f_open(&gfc, cal_file_name, (FA_OPEN_EXISTING | FA_READ));
  //TODO investigate why these are different
#if defined(SHIMMER3)
  if (res != FR_OK)
  {
    return 1;
  }
  if (gfc.fptr == gfc.fsize)
  {
    return 1;
  }
#elif defined(SHIMMER3R)
  if (res == FR_NO_FILE)
  {
    return 1;
  }
#endif

  //if file not successfully open, don't wipe the previous dump RAM
  shimmerCalib_ramLen = 0;
  memset(shimmerCalib_ram, 0, SHIMMER_CALIB_RAM_MAX);

#if defined(SHIMMER3R)
  /* The read loop below runs to the size f_stat() reports. If it fails there
   * is no size, only whatever calibFileInfo held, so it is handled like a
   * failed read. */
  if (f_stat(cal_file_name, &calibFileInfo) != FR_OK)
  {
    readFailed = 1;
  }
#endif

#if defined(SHIMMER3)
  while (gfc.fptr != gfc.fsize)
  {
    this_read_size = min(gfc.fsize - gfc.fptr, SHIMMER_CALIB_COPY_SIZE);
#elif defined(SHIMMER3R)
  while (!readFailed && (gfc.fptr != calibFileInfo.fsize))
  {
    this_read_size = min(calibFileInfo.fsize - gfc.fptr, SHIMMER_CALIB_COPY_SIZE);
#endif
    /* The file size is whatever is on the card, so stop at the end of the
     * calibration RAM rather than read past it. Stop on a failed or empty
     * read too: the file pointer would not move and this loop would never
     * end. */
    if (this_read_size > SHIMMER_CALIB_RAM_MAX - offset)
    {
      this_read_size = SHIMMER_CALIB_RAM_MAX - offset;
    }
    if (this_read_size == 0)
    {
      break;
    }
    res = f_read(&gfc, shimmerCalib_ram + offset, this_read_size, &bw);
    if ((res != FR_OK) || (bw == 0))
    {
      readFailed = 1;
      break;
    }
    offset += bw;
  }
  /* The length field as the file has it, checked before it is clamped: a
   * clamped length would make an oversized dump look like one that fits. */
  declaredLen = *(uint16_t *) shimmerCalib_ram;
  shimmerCalib_ramLen = min(declaredLen, SHIMMER_CALIB_RAM_MAX - 2);
  f_close(&gfc);
  /* offset is now the number of bytes actually read. A file shorter than the
   * dump its own length field declares (+ the 2 bytes of the field) was cut
   * short: the rest of the RAM is the zeros it was cleared to, not the
   * file's, and a file of 0 or 1 bytes has not even supplied the field. A
   * dump declared larger than the RAM can only have been read in part. */
  if (readFailed || (declaredLen < SC_OFFSET_FIRST_SENSOR - 2U)
      || ((uint32_t) declaredLen + 2U > SHIMMER_CALIB_RAM_MAX)
      || (offset < declaredLen + 2U))
  {
    /* The RAM now holds part of the file, a file shorter than it declares,
     * one declaring more than the RAM holds, or one whose length field is
     * too short for its own version header, and the callers would apply it
     * to the configuration. Rebuild it instead, as the boot path does before
     * reading the file: from the flash copy on Shimmer3R, so that the ranges
     * not in use survive, and from the configuration. Report success all the
     * same: on failure the callers write the RAM back to the card, which
     * would replace a file that may read cleanly next time. */
    ShimCalib_initFromFlashOrDefaults();
    ShimCalib_initFromConfigBytesAll();
  }
#if defined(SHIMMER3)
  _delay_cycles(1200000); //50ms
#elif defined(SHIMMER3R)
  HAL_Delay(50); //50ms
  ShimSd_setFileTimestamp(cal_file_name);
#endif

#endif
  return 0;
}

/* As ShimCalib_ram2File() */
uint8_t ShimCalib_file2Ram(void)
{
  uint8_t ret;

  ShimSdPower_acquire(SD_HOLD_CALIB_FILE);
  ret = ShimCalib_file2RamFromCard();
  ShimSdPower_release(SD_HOLD_CALIB_FILE);
  /* Counted whatever the result: a read that fails part way has already
   * cleared the image. */
  shimmerCalib_ramChangeCount++;
  return ret;
}

uint8_t ShimCalib_singleSensorWrite(const sc_t *sc1)
{
  sc_t curr_sc;
  uint16_t cnt = SC_OFFSET_FIRST_SENSOR;
  uint8_t sensor_found = 0;
  uint16_t dumpEnd;

  shimmerCalib_ramLen = min(*(uint16_t *) shimmerCalib_ram, SHIMMER_CALIB_RAM_MAX - 2);
  /* The dump is as long as its own length field says (+ the 2 bytes of the
   * field), which is never past the calibration RAM. Bytes after it are not
   * part of the dump. */
  dumpEnd = shimmerCalib_ramLen + 2U;

  while (cnt + SC_OFFSET_SENSOR_DATA < dumpEnd)
  {
    memcpy((uint8_t *) &curr_sc, shimmerCalib_ram + cnt, SC_OFFSET_SENSOR_TIMESTAMP);
    if ((curr_sc.id == sc1->id) && (curr_sc.range == sc1->range))
    {
      /* The entry's length comes from the dump, which the host or the SD
       * card supplied. Copy no more than the caller's payload (sc1->data_len,
       * capped at what sc1->data.raw holds, since nothing guarantees it), and
       * stop at the end of the dump. A longer entry keeps its remaining
       * bytes. */
      uint16_t copyLen = curr_sc.data_len;
      if (copyLen > sc1->data_len)
      {
        copyLen = sc1->data_len;
      }
      if (copyLen > sizeof(sc1->data.raw))
      {
        copyLen = sizeof(sc1->data.raw);
      }
      if (copyLen > dumpEnd - (cnt + SC_OFFSET_SENSOR_DATA))
      {
        copyLen = dumpEnd - (cnt + SC_OFFSET_SENSOR_DATA);
      }
      //setup RTC time as calib timestamp
      memcpy(shimmerCalib_ram + cnt + SC_OFFSET_SENSOR_TIMESTAMP, sc1->ts, SC_TIMESTAMP_LENGTH);
      memcpy(shimmerCalib_ram + cnt + SC_OFFSET_SENSOR_DATA, sc1->data.raw, copyLen);
      shimmerCalib_ramChangeCount++;
      sensor_found = 1;
      break;
    }
    cnt += SC_OFFSET_SENSOR_DATA + curr_sc.data_len;
  }

  if (!sensor_found)
  {
    /* Append only if the whole entry fits. A full dump keeps what it has. */
    if ((sc1->data_len > sizeof(sc1->data.raw))
        || (shimmerCalib_ramLen + 2U + SC_OFFSET_SENSOR_DATA + sc1->data_len > SHIMMER_CALIB_RAM_MAX))
    {
      return 1;
    }
    memcpy(shimmerCalib_ram + shimmerCalib_ramLen + 2, (uint8_t *) sc1,
        SC_OFFSET_SENSOR_DATA + sc1->data_len);
    shimmerCalib_ramLen += SC_OFFSET_SENSOR_DATA + sc1->data_len;
    *(uint16_t *) shimmerCalib_ram = min(shimmerCalib_ramLen, SHIMMER_CALIB_RAM_MAX - 2);
    shimmerCalib_ramChangeCount++;
  }
  return 0;
}

uint8_t ShimCalib_singleSensorRead(sc_t *sc1)
{
  sc_t curr_sc;
  uint16_t cnt = SC_OFFSET_FIRST_SENSOR;
  uint8_t sensor_found = 0;
  /* The caller sets data_len to the size of the slot the result is copied
   * into (InfoMem, the SD header, a BT response), so it is the most this may
   * return - whatever length the dump's own entry gives. */
  uint8_t slotLen = sc1->data_len;
  uint16_t dumpEnd;

  if (slotLen > sizeof(sc1->data.raw))
  {
    slotLen = sizeof(sc1->data.raw);
  }
  /* A sensor missing from the dump reads back as zeros, timestamp included:
   * the same as a default calibration (see ShimCalib_setDefaultForSensor). */
  memset(sc1->ts, 0, sizeof(sc1->ts));
  memset((uint8_t *) sc1->data.raw, 0, slotLen);
  sc1->data_len = slotLen;
  shimmerCalib_ramLen = min(*(uint16_t *) shimmerCalib_ram, SHIMMER_CALIB_RAM_MAX - 2);
  /* Walk only the dump itself: its declared length (+ the 2 bytes of the
   * field), never past the calibration RAM. A record whose header does not
   * fit inside it is not a record, and one whose payload runs past it is
   * read only up to it. */
  dumpEnd = shimmerCalib_ramLen + 2U;
  while (cnt + SC_OFFSET_SENSOR_DATA <= dumpEnd)
  {
    memcpy((uint8_t *) &curr_sc, shimmerCalib_ram + cnt, SC_OFFSET_SENSOR_TIMESTAMP);
    if ((curr_sc.id == sc1->id) && (curr_sc.range == sc1->range))
    {
      uint8_t copyLen = curr_sc.data_len;
      if (copyLen > slotLen)
      {
        copyLen = slotLen;
      }
      if (copyLen > dumpEnd - (cnt + SC_OFFSET_SENSOR_DATA))
      {
        copyLen = (uint8_t) (dumpEnd - (cnt + SC_OFFSET_SENSOR_DATA));
      }
      memcpy((uint8_t *) sc1, shimmerCalib_ram + cnt, SC_OFFSET_SENSOR_DATA);
      memcpy(sc1->data.raw, shimmerCalib_ram + cnt + SC_OFFSET_SENSOR_DATA, copyLen);
      sc1->data_len = copyLen;
      sensor_found = 1;
      break;
    }
    cnt += SC_OFFSET_SENSOR_DATA + curr_sc.data_len;
  }
  if (!sensor_found)
  {
    return 1;
  }
  return 0;
}

void ShimCalib_checkRamLen(void)
{
  shimmerCalib_ramLen = min(*(uint16_t *) shimmerCalib_ram, SHIMMER_CALIB_RAM_MAX - 2);
  memset(shimmerCalib_ram + shimmerCalib_ramLen + 2, 0,
      SHIMMER_CALIB_RAM_MAX - shimmerCalib_ramLen - 2);
}

void ShimCalib_ramTempInit(void)
{
  shimmerCalib_ramTempMax = 0;
  shimmerCalib_ramTempLen = 0;
}

#if defined(SHIMMER3)
static uint8_t ShimCalib_replaceOldLsm303MagRange0(void);
#endif

//return 0 : success on this write; 1: successfully finished all;  0xff: fail
//the calib dump write operation starts with offset = 0, ends with shimmerCalib_ramTempMax bytes received.
uint8_t ShimCalib_ramWrite(const uint8_t *buf, uint8_t length, uint16_t offset)
{
  if (!((length <= 128) && (offset <= (SHIMMER_CALIB_RAM_MAX - 1))
          && (length + offset <= SHIMMER_CALIB_RAM_MAX)))
  {
    /* A refused start closes any transfer in progress, like the refusals
     * below, so its continuation chunks cannot commit the older one. */
    if (offset < 2)
    {
      ShimCalib_ramTempInit();
    }
    return 0xff;
  }
  /* A chunk at offset 0 or 1 starts a new transfer, and the dump's first two
   * bytes are its declared length, which sizes the transfer and the final
   * copy. So a start has to carry both bytes: offset 0, length 2 or more.
   * Anything shorter, or an offset-1 start, would take the missing byte from
   * the staging buffer, which still holds the previous transfer. A refused
   * start ends any transfer in progress, so the chunks after it are refused
   * too. */
  if ((offset < 2) && ((offset != 0) || (length < 2)))
  {
    ShimCalib_ramTempInit();
    return 0xff;
  }
  /* A chunk past the start continues a transfer only if one was started and
   * has not finished. With none in progress, shimmerCalib_ramTempMax is 0 and
   * this chunk would "complete" a transfer that never began: an empty copy,
   * then the old dump re-applied to the configuration and saved again. That
   * includes the chunks after a start refused below. */
  if ((offset >= 2) && (shimmerCalib_ramTempMax == 0))
  {
    return 0xff;
  }
  memcpy(shimmerCalib_ramTemp + offset, buf, length);

  //to start a new calib_dump transmission, the sw must use offset = 0 to setup
  //the correct length. a start at offset 1, or one shorter than the 2 length
  //bytes, is refused above. starting with offset >= 2 is not accepted.
  if (offset == 0)
  {
    /* The declared length is the host's, and it sizes the copy below, so a
     * dump that would not fit the calibration RAM is refused at its start.
     * So is one too short to hold the version header that follows the field:
     * the commit stamps that header, the records start after it, and an
     * append goes at the declared end, which would then land inside it. */
    uint16_t declaredLen = *(uint16_t *) shimmerCalib_ramTemp;
    if ((declaredLen < SC_OFFSET_FIRST_SENSOR - 2U)
        || ((uint32_t) declaredLen + 2U > SHIMMER_CALIB_RAM_MAX))
    {
      ShimCalib_ramTempInit();
      return 0xff;
    }
    /* Clear what the previous transfer left after this chunk, so any byte
     * this transfer does not write commits as zero, not as the old dump. */
    memset(shimmerCalib_ramTemp + length, 0, SHIMMER_CALIB_RAM_MAX - length);
    //+ 2 as length bytes in header are not included in the overall array length
    shimmerCalib_ramTempMax = (*(uint16_t *) shimmerCalib_ramTemp) + 2;
    shimmerCalib_ramTempLen = length;
  }
  else
  {
    shimmerCalib_ramTempLen += length;
  }

  if (shimmerCalib_ramTempLen >= shimmerCalib_ramTempMax)
  {
    memcpy(shimmerCalib_ram, shimmerCalib_ramTemp, shimmerCalib_ramTempMax);
    shimmerCalib_ramChangeCount++;

    ShimCalib_initVer();
    ShimCalib_ramTempInit();
#if defined(SHIMMER3)
    /* A dump saved from firmware up to v1.01.009 carries that firmware's
     * LSM303 mag default at range 0 (DEV-985, DEV-995). Replace it before it
     * reaches InfoMem, the SD header and the card. Ranges the host left out
     * stay out: the dump is the host's, and the next boot or undock adds
     * them. */
    ShimCalib_replaceOldLsm303MagRange0();
#endif

    //Update config bytes with latest & current calib from calib dump
    ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(1);
    return 1;
  }

  return 0;
}

//return 0 : success; 1: fail
uint8_t ShimCalib_ramRead(uint8_t *buf, uint8_t length, uint16_t offset)
{
  shimmerCalib_ramLen = min(*(uint16_t *) shimmerCalib_ram, SHIMMER_CALIB_RAM_MAX - 2);
  if ((length <= 128) && (offset <= (SHIMMER_CALIB_RAM_MAX - 1))
      && (length + offset <= SHIMMER_CALIB_RAM_MAX))
  {
    memcpy(buf, shimmerCalib_ram + offset, length);
    return 0;
  }
  else
  {
    /* Zero no more than the largest read a caller sizes its buffer for: the
     * length is the host's, and it is out of range when this branch runs. */
    memset(buf, 0, (length <= 128) ? length : 128);
    return 1;
  }
}

void ShimCalib_defaultAll(void)
{
#if defined(SHIMMER3)
  ShimCalib_setDefaultForSensor(SC_SENSOR_ANALOG_ACCEL);
  ShimCalib_setDefaultForSensor(SC_SENSOR_MPU9X50_ICM20948_GYRO);
  ShimCalib_setDefaultForSensor(SC_SENSOR_LSM303_ACCEL);
  ShimCalib_setDefaultForSensor(SC_SENSOR_LSM303_MAG);
#elif defined(SHIMMER3R)
  ShimCalib_setDefaultForSensor(SC_SENSOR_LSM6DSV_ACCEL);
  ShimCalib_setDefaultForSensor(SC_SENSOR_LSM6DSV_GYRO);
  ShimCalib_setDefaultForSensor(SC_SENSOR_LIS2DW12_ACCEL);
  ShimCalib_setDefaultForSensor(SC_SENSOR_ADXL371_ACCEL);
  ShimCalib_setDefaultForSensor(SC_SENSOR_LIS3MDL_MAG);
  ShimCalib_setDefaultForSensor(SC_SENSOR_LIS2MDL_MAG);
#endif
}

void ShimCalib_setDefaultForSensor(uint8_t sensor)
{
  sc_t sc1;

  //Set timestamp to 0 to symbolise default calibration in-use
  memset(sc1.ts, 0, sizeof(sc1.ts));

#if defined(SHIMMER3)
  if (sensor == SC_SENSOR_ANALOG_ACCEL)
  {
    ShimCalib_setDefaultKionixCalib(&sc1);
  }
  else if (sensor == SC_SENSOR_MPU9X50_ICM20948_GYRO)
  {
    ShimCalib_setDefaultMpu9X50Icm20948GyroCalib(&sc1);
  }
  else if (sensor == SC_SENSOR_LSM303_ACCEL)
  {
    ShimCalib_setDefaultLsm303AccelCalib(&sc1);
  }
  else if (sensor == SC_SENSOR_LSM303_MAG)
  {
    ShimCalib_setDefaultLsm303MagCalib(&sc1);
  }
#elif defined(SHIMMER3R)
  if (sensor == SC_SENSOR_LSM6DSV_ACCEL)
  {
    ShimCalib_setDefaultLsm6dsvAccelCalib(&sc1);
  }
  else if (sensor == SC_SENSOR_LSM6DSV_GYRO)
  {
    ShimCalib_setDefaultLsm6dsvGyroCalib(&sc1);
  }
  else if (sensor == SC_SENSOR_LIS2DW12_ACCEL)
  {
    ShimCalib_setDefaultLis2dw12AccelCalib(&sc1);
  }
  else if (sensor == SC_SENSOR_ADXL371_ACCEL)
  {
    ShimCalib_setDefaultAdxl371AccelCalib(&sc1);
  }
  else if (sensor == SC_SENSOR_LIS3MDL_MAG)
  {
    ShimCalib_setDefaultLis3mdlMagCalib(&sc1);
  }
  else if (sensor == SC_SENSOR_LIS2MDL_MAG)
  {
    ShimCalib_setDefaultLis2mdlMagCalib(&sc1);
  }
#endif
}

#if defined(SHIMMER3)
void ShimCalib_setDefaultKionixCalib(sc_t *sc1Ptr)
{
  uint16_t bias, sensitivity;
  sc1Ptr->id = SC_SENSOR_ANALOG_ACCEL;
  sc1Ptr->data_len = SC_DATA_LEN_ANALOG_ACCEL;
  sc1Ptr->range = SC_SENSOR_RANGE_ANALOG_ACCEL;

  bias = 2047;
  sensitivity = 83;

  sc1Ptr->data.dd.bias_x = bias;
  sc1Ptr->data.dd.bias_y = bias;
  sc1Ptr->data.dd.bias_z = bias;
  sc1Ptr->data.dd.sens_x = sensitivity;
  sc1Ptr->data.dd.sens_y = sensitivity;
  sc1Ptr->data.dd.sens_z = sensitivity;
  sc1Ptr->data.dd.align_xx = 0;
  sc1Ptr->data.dd.align_xy = -100;
  sc1Ptr->data.dd.align_xz = 0;
  sc1Ptr->data.dd.align_yx = -100;
  sc1Ptr->data.dd.align_yy = 0;
  sc1Ptr->data.dd.align_yz = 0;
  sc1Ptr->data.dd.align_zx = 0;
  sc1Ptr->data.dd.align_zy = 0;
  sc1Ptr->data.dd.align_zz = -100;

  ShimCalib_reverseBiasAndSensitivityByteOrder(sc1Ptr);
  ShimCalib_singleSensorWrite(sc1Ptr);
}

void ShimCalib_setDefaultMpu9X50Icm20948GyroCalib(sc_t *sc1Ptr)
{
  uint16_t bias, sensitivity;
  sc1Ptr->id = SC_SENSOR_MPU9X50_ICM20948_GYRO;
  sc1Ptr->data_len = SC_DATA_LEN_MPU9X50_ICM20948_GYRO;
  for (sc1Ptr->range = 0;
       sc1Ptr->range < SC_SENSOR_RANGE_MAX_MPU9X50_ICM20948_GYRO; sc1Ptr->range++)
  {
    bias = 0;
    if (sc1Ptr->range == SC_SENSOR_RANGE_MPU9X50_ICM20948_GYRO_250DPS)
    {
      sensitivity = 13100;
    }
    else if (sc1Ptr->range == SC_SENSOR_RANGE_MPU9X50_ICM20948_GYRO_500DPS)
    {
      sensitivity = 6550;
    }
    else if (sc1Ptr->range == SC_SENSOR_RANGE_MPU9X50_ICM20948_GYRO_1000DPS)
    {
      sensitivity = 3280;
    }
    else
    { //(sdHeadText[SDH_GYRO_RANGE] == SC_SENSOR_RANGE_MPU9250_GYRO_2000DPS)
      sensitivity = 1640;
    }
    sc1Ptr->data.dd.bias_x = bias;
    sc1Ptr->data.dd.bias_y = bias;
    sc1Ptr->data.dd.bias_z = bias;
    sc1Ptr->data.dd.sens_x = sensitivity;
    sc1Ptr->data.dd.sens_y = sensitivity;
    sc1Ptr->data.dd.sens_z = sensitivity;
    sc1Ptr->data.dd.align_xx = 0;
    sc1Ptr->data.dd.align_xy = -100;
    sc1Ptr->data.dd.align_xz = 0;
    sc1Ptr->data.dd.align_yx = -100;
    sc1Ptr->data.dd.align_yy = 0;
    sc1Ptr->data.dd.align_yz = 0;
    sc1Ptr->data.dd.align_zx = 0;
    sc1Ptr->data.dd.align_zy = 0;
    sc1Ptr->data.dd.align_zz = -100;

    ShimCalib_reverseBiasAndSensitivityByteOrder(sc1Ptr);
    ShimCalib_singleSensorWrite(sc1Ptr);
  }
}

/* The LSM303's alignment matrix, x 100. Its accelerometer and magnetometer
 * share it: they share one frame (LSM303AH datasheet DocID027766 Rev 6,
 * Figure 2), and the LSM303DLHC's two have always had the same seed.
 *
 * The LSM303AH's X and Y are the LSM303DLHC's swapped and negated, Z the same.
 * That makes its matrix a mirror image of the LSM303DLHC's (determinant -1,
 * against +1), not a turn of it. Measured against the low-noise accelerometer
 * on two LSM303AH boards standing in a Base6, and on one of them tilted two
 * ways as well: of the 48 ways to permute and sign the three axes, only this
 * one matches all three orientations. It is also the Java driver's. */
static void ShimCalib_lsm303Align(sc_t *sc1Ptr, uint8_t isLsm303ah)
{
  if (isLsm303ah)
  {
    sc1Ptr->data.dd.align_xx = 0;
    sc1Ptr->data.dd.align_xy = -100;
    sc1Ptr->data.dd.align_xz = 0;
    sc1Ptr->data.dd.align_yx = 100;
    sc1Ptr->data.dd.align_yy = 0;
    sc1Ptr->data.dd.align_yz = 0;
  }
  else
  {
    sc1Ptr->data.dd.align_xx = -100;
    sc1Ptr->data.dd.align_xy = 0;
    sc1Ptr->data.dd.align_xz = 0;
    sc1Ptr->data.dd.align_yx = 0;
    sc1Ptr->data.dd.align_yy = 100;
    sc1Ptr->data.dd.align_yz = 0;
  }
  sc1Ptr->data.dd.align_zx = 0;
  sc1Ptr->data.dd.align_zy = 0;
  sc1Ptr->data.dd.align_zz = -100;
}

/* The default LSM303 wide-range accel record for sc1Ptr->range, 0 to 3, ready
 * to store: zero timestamp, bias and sensitivity in the dump's byte order.
 *
 * isLsm303ah picks the part. The two number their ranges differently, because
 * the firmware writes wrAccelRange into the part's own full-scale field as it
 * is (see SC_SENSOR_RANGE_LSM303*_ACCEL_*). The alignment is the part's
 * (ShimCalib_lsm303Align).
 *
 * LSM303AH: 0.061 / 0.122 / 0.244 / 0.488 mg/digit at ±2 / 4 / 8 / 16 g
 * (datasheet DocID027766 Rev 6, §2.1 Table 3, LA_So), so 1671 / 836 / 418 /
 * 209 LSB per m/s². The ICM-20948 that stands in for a missing LSM303AH is set
 * to the same full scale for each code, and its sensitivities are within 0.1%
 * of these.
 *
 * LSM303DLHC: the values the seed has always had. */
static void ShimCalib_lsm303AccelSeed(sc_t *sc1Ptr, uint8_t isLsm303ah)
{
  uint16_t sensitivity;

  sc1Ptr->id = SC_SENSOR_LSM303_ACCEL;
  sc1Ptr->data_len = SC_DATA_LEN_LSM303_ACCEL;
  memset(sc1Ptr->ts, 0, sizeof(sc1Ptr->ts));
  sc1Ptr->data.dd.bias_x = 0;
  sc1Ptr->data.dd.bias_y = 0;
  sc1Ptr->data.dd.bias_z = 0;
  if (isLsm303ah)
  {
    if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303AH_ACCEL_2G)
    {
      sensitivity = 1671;
    }
    else if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303AH_ACCEL_4G)
    {
      sensitivity = 836;
    }
    else if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303AH_ACCEL_8G)
    {
      sensitivity = 418;
    }
    else
    { //sc1Ptr->range == SC_SENSOR_RANGE_LSM303AH_ACCEL_16G
      sensitivity = 209;
    }
  }
  else
  {
    if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303_ACCEL_2G)
    {
      sensitivity = 1631;
    }
    else if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303_ACCEL_4G)
    {
      sensitivity = 815;
    }
    else if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303_ACCEL_8G)
    {
      sensitivity = 408;
    }
    else
    { //sc1Ptr->range == SC_SENSOR_RANGE_LSM303_ACCEL_16G
      sensitivity = 135;
    }
  }
  sc1Ptr->data.dd.sens_x = sensitivity;
  sc1Ptr->data.dd.sens_y = sensitivity;
  sc1Ptr->data.dd.sens_z = sensitivity;
  ShimCalib_lsm303Align(sc1Ptr, isLsm303ah);
  ShimCalib_reverseBiasAndSensitivityByteOrder(sc1Ptr);
}

/* Seeds the part that is fitted. Up to v1.01.009 every board got the
 * LSM303DLHC's records, so on an LSM303AH board only range 0 was close (2.4%
 * high), ranges 1 to 3 were 2 to 4 times out, and X and Y were swapped. The
 * board type is known here:
 * detectI2cSlaves() runs before ShimConfig_loadSensorConfigAndCalib() at boot,
 * and the other callers of ShimCalib_init() run after boot. A board that is
 * not an LSM303DLHC gets the LSM303AH's, the same test the configuration uses
 * to force magRange to 0. */
void ShimCalib_setDefaultLsm303AccelCalib(sc_t *sc1Ptr)
{
  uint8_t range;
  uint8_t isLsm303ah = !ShimBrd_isWrAccelInUseLsm303dlhc();

  for (range = 0; range < SC_SENSOR_RANGE_MAX_LSM303_ACCEL; range++)
  {
    sc1Ptr->range = range;
    ShimCalib_lsm303AccelSeed(sc1Ptr, isLsm303ah);
    ShimCalib_singleSensorWrite(sc1Ptr);
  }
}

/* The default LSM303 mag record for sc1Ptr->range, 0 to 7, ready to store:
 * zero timestamp, bias and sensitivity in the dump's byte order (DEV-985,
 * DEV-995).
 *
 * Range 0 is the LSM303AH, the range the configuration forces on any board
 * without an LSM303DLHC: 1.5 mgauss/LSB on every axis (LSM303AH datasheet
 * DocID027766 Rev 6, §2.1 Table 3, M_So), so 667 LSB/gauss, with the
 * LSM303AH's alignment (ShimCalib_lsm303Align).
 *
 * Ranges 1 to 7 are the LSM303DLHC's gain codes, ±1.3 to ±8.1 gauss. */
static void ShimCalib_lsm303MagSeed(sc_t *sc1Ptr)
{
  uint8_t isLsm303ah = (sc1Ptr->range == SC_SENSOR_RANGE_LSM303AH_MAG_49G);

  sc1Ptr->id = SC_SENSOR_LSM303_MAG;
  sc1Ptr->data_len = SC_DATA_LEN_LSM303_MAG;
  memset(sc1Ptr->ts, 0, sizeof(sc1Ptr->ts));
  sc1Ptr->data.dd.bias_x = 0;
  sc1Ptr->data.dd.bias_y = 0;
  sc1Ptr->data.dd.bias_z = 0;
  if (isLsm303ah)
  {
    sc1Ptr->data.dd.sens_x = 667;
    sc1Ptr->data.dd.sens_y = 667;
    sc1Ptr->data.dd.sens_z = 667;
  }
  else if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303_MAG_1_3G)
  {
    sc1Ptr->data.dd.sens_x = 1100;
    sc1Ptr->data.dd.sens_y = 1100;
    sc1Ptr->data.dd.sens_z = 980;
  }
  else if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303_MAG_1_9G)
  {
    sc1Ptr->data.dd.sens_x = 855;
    sc1Ptr->data.dd.sens_y = 855;
    sc1Ptr->data.dd.sens_z = 760;
  }
  else if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303_MAG_2_5G)
  {
    sc1Ptr->data.dd.sens_x = 670;
    sc1Ptr->data.dd.sens_y = 670;
    sc1Ptr->data.dd.sens_z = 600;
  }
  else if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303_MAG_4_0G)
  {
    sc1Ptr->data.dd.sens_x = 450;
    sc1Ptr->data.dd.sens_y = 450;
    sc1Ptr->data.dd.sens_z = 400;
  }
  else if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303_MAG_4_7G)
  {
    sc1Ptr->data.dd.sens_x = 400;
    sc1Ptr->data.dd.sens_y = 400;
    sc1Ptr->data.dd.sens_z = 355;
  }
  else if (sc1Ptr->range == SC_SENSOR_RANGE_LSM303_MAG_5_6G)
  {
    sc1Ptr->data.dd.sens_x = 330;
    sc1Ptr->data.dd.sens_y = 330;
    sc1Ptr->data.dd.sens_z = 295;
  }
  else
  { //sc1Ptr->range == SC_SENSOR_RANGE_LSM303_MAG_8_1G
    sc1Ptr->data.dd.sens_x = 230;
    sc1Ptr->data.dd.sens_y = 230;
    sc1Ptr->data.dd.sens_z = 205;
  }
  ShimCalib_lsm303Align(sc1Ptr, isLsm303ah);
  ShimCalib_reverseBiasAndSensitivityByteOrder(sc1Ptr);
}

void ShimCalib_setDefaultLsm303MagCalib(sc_t *sc1Ptr)
{
  uint8_t range;

  for (range = 0; range < SC_SENSOR_RANGE_MAX_LSM303_MAG; range++)
  {
    sc1Ptr->range = range;
    ShimCalib_lsm303MagSeed(sc1Ptr);
    ShimCalib_singleSensorWrite(sc1Ptr);
  }
}

/* Give LSM303 mag range 0 the LSM303AH's seed if its 21 bytes are exactly the
 * default older firmware gave it (DEV-985, DEV-995): range 7's seed. Up to
 * v1.01.009 the seed gave range 0 range 7's values, and that record reaches
 * InfoMem, the SD card's calibration file and any dump a host saves.
 *
 * The timestamp is not looked at. It does not show that someone chose the
 * values: the firmware stamps the clock on every record it copies from
 * InfoMem after SET_INFOMEM or SET_MAG_CALIBRATION, so a unit configured over
 * Bluetooth holds the old default under a real timestamp, in its dump and on
 * its card. And no calibration gives these bytes: zero offsets, 230 / 230 /
 * 205 and the LSM303DLHC's alignment, at a range only the LSM303AH uses. The
 * replacement carries the zero timestamp of a default. Any other record
 * stays, whatever it holds.
 *
 * Returns 1 if the dump changed. */
static uint8_t ShimCalib_replaceOldLsm303MagRange0(void)
{
  sc_t sc1, oldRange0;

  sc1.id = SC_SENSOR_LSM303_MAG;
  sc1.range = SC_SENSOR_RANGE_LSM303AH_MAG_49G;
  sc1.data_len = SC_DATA_LEN_LSM303_MAG;
  if ((ShimCalib_singleSensorRead(&sc1) != 0) || (sc1.data_len != SC_DATA_LEN_LSM303_MAG))
  {
    return 0;
  }
  oldRange0.range = SC_SENSOR_RANGE_LSM303_MAG_8_1G;
  ShimCalib_lsm303MagSeed(&oldRange0);
  if (memcmp(sc1.data.raw, oldRange0.data.raw, SC_DATA_LEN_LSM303_MAG) != 0)
  {
    return 0;
  }
  ShimCalib_lsm303MagSeed(&sc1);
  //the record is there, so this overwrites it and cannot fail
  ShimCalib_singleSensorWrite(&sc1);
  return 1;
}

/* Bring a dump that older firmware built up to the current LSM303 mag seeds
 * (DEV-985, DEV-995). Up to v1.01.009 the seed gave range 7 no record and gave
 * range 0, the LSM303AH's, range 7's values. Those records reach the SD card's
 * calibration file and InfoMem, and come back from either at every boot and
 * undock, so the seed alone would never reach a unit that has run the old
 * firmware.
 *
 * So the old range-0 record is replaced, with a timestamp or without
 * (ShimCalib_replaceOldLsm303MagRange0), and a missing range gets its seed if
 * the dump has room for it. Nothing else is touched.
 *
 * Returns 1 if the dump changed. A seed that did not fit is no change: the
 * callers rewrite the card's file on a change, and a full dump would have them
 * do it at every boot and undock for nothing. */
uint8_t ShimCalib_repairLsm303MagDefaults(void)
{
  sc_t sc1;
  uint8_t range;
  uint8_t changed = ShimCalib_replaceOldLsm303MagRange0();

  for (range = 0; range < SC_SENSOR_RANGE_MAX_LSM303_MAG; range++)
  {
    sc1.id = SC_SENSOR_LSM303_MAG;
    sc1.range = range;
    sc1.data_len = SC_DATA_LEN_LSM303_MAG;
    if (ShimCalib_singleSensorRead(&sc1) != 0)
    {
      ShimCalib_lsm303MagSeed(&sc1);
      if (ShimCalib_singleSensorWrite(&sc1) == 0)
      {
        changed = 1;
      }
    }
  }
  return changed;
}

#elif defined(SHIMMER3R)
/* Store a default. While ShimCalib_flash2Ram() is filling the gaps in a copy it
 * loaded, a sensor and range that has a record keeps it, unless the record is
 * all zeros. That is no calibration, as its sensitivity is zero. Older firmware
 * stored it for the ranges in use when it first started on blank flash. */
static void ShimCalib_defaultWrite(const sc_t *sc1Ptr)
{
  sc_t existing;
  uint8_t i;

  if (shimmerCalib_seedMissingOnly)
  {
    existing.id = sc1Ptr->id;
    existing.range = sc1Ptr->range;
    existing.data_len = sc1Ptr->data_len;
    //A record that is missing reads back as zeros
    ShimCalib_singleSensorRead(&existing);
    for (i = 0; i < existing.data_len; i++)
    {
      if (existing.data.raw[i] != 0)
      {
        return;
      }
    }
  }
  ShimCalib_singleSensorWrite(sc1Ptr);
}

void ShimCalib_setDefaultLsm6dsvAccelCalib(sc_t *sc1Ptr)
{
  uint16_t bias, sensitivity;
  sc1Ptr->id = SC_SENSOR_LSM6DSV_ACCEL;
  sc1Ptr->data_len = SC_DATA_LEN_STD_IMU_CALIB;
  for (sc1Ptr->range = 0; sc1Ptr->range < 4; sc1Ptr->range++)
  {
    bias = 0;
    if (sc1Ptr->range == LSM6DSV_2g)
    {
      sensitivity = 1672;
    }
    else if (sc1Ptr->range == LSM6DSV_4g)
    {
      sensitivity = 836;
    }
    else if (sc1Ptr->range == LSM6DSV_8g)
    {
      sensitivity = 418;
    }
    else
    { //(sc1Ptr->range == LSM6DSV_16g)
      sensitivity = 209;
    }
    sc1Ptr->data.dd.bias_x = bias;
    sc1Ptr->data.dd.bias_y = bias;
    sc1Ptr->data.dd.bias_z = bias;
    sc1Ptr->data.dd.sens_x = sensitivity;
    sc1Ptr->data.dd.sens_y = sensitivity;
    sc1Ptr->data.dd.sens_z = sensitivity;
    sc1Ptr->data.dd.align_xx = -100;
    sc1Ptr->data.dd.align_xy = 0;
    sc1Ptr->data.dd.align_xz = 0;
    sc1Ptr->data.dd.align_yx = 0;
    sc1Ptr->data.dd.align_yy = 100;
    sc1Ptr->data.dd.align_yz = 0;
    sc1Ptr->data.dd.align_zx = 0;
    sc1Ptr->data.dd.align_zy = 0;
    sc1Ptr->data.dd.align_zz = -100;

    ShimCalib_reverseBiasAndSensitivityByteOrder(sc1Ptr);
    ShimCalib_defaultWrite(sc1Ptr);
  }
}

void ShimCalib_setDefaultLsm6dsvGyroCalib(sc_t *sc1Ptr)
{
  uint16_t bias, sensitivity;
  sc1Ptr->id = SC_SENSOR_LSM6DSV_GYRO;
  sc1Ptr->data_len = SC_DATA_LEN_STD_IMU_CALIB;
  /* Over the configuration's range codes, which are what a record is keyed
   * on: GYRO_RANGE_CFG_4000DPS is 5, where the chip's LSM6DSV_4000dps is 0x0C
   * (DEV-999) */
  for (sc1Ptr->range = 0; sc1Ptr->range < GYRO_RANGE_CFG_COUNT; sc1Ptr->range++)
  {
    bias = 0;
    if (sc1Ptr->range == GYRO_RANGE_CFG_125DPS)
    {
      sensitivity = 229;
    }
    else if (sc1Ptr->range == GYRO_RANGE_CFG_250DPS)
    {
      sensitivity = 114;
    }
    else if (sc1Ptr->range == GYRO_RANGE_CFG_500DPS)
    {
      sensitivity = 57;
    }
    else if (sc1Ptr->range == GYRO_RANGE_CFG_1000DPS)
    {
      sensitivity = 29;
    }
    else if (sc1Ptr->range == GYRO_RANGE_CFG_2000DPS)
    {
      sensitivity = 14;
    }
    else
    { /* GYRO_RANGE_CFG_4000DPS, the loop's last code */
      sensitivity = 7;
    }

    sensitivity = sensitivity * 100; //Scale up

    sc1Ptr->data.dd.bias_x = bias;
    sc1Ptr->data.dd.bias_y = bias;
    sc1Ptr->data.dd.bias_z = bias;
    sc1Ptr->data.dd.sens_x = sensitivity;
    sc1Ptr->data.dd.sens_y = sensitivity;
    sc1Ptr->data.dd.sens_z = sensitivity;
    sc1Ptr->data.dd.align_xx = -100;
    sc1Ptr->data.dd.align_xy = 0;
    sc1Ptr->data.dd.align_xz = 0;
    sc1Ptr->data.dd.align_yx = 0;
    sc1Ptr->data.dd.align_yy = 100;
    sc1Ptr->data.dd.align_yz = 0;
    sc1Ptr->data.dd.align_zx = 0;
    sc1Ptr->data.dd.align_zy = 0;
    sc1Ptr->data.dd.align_zz = -100;

    ShimCalib_reverseBiasAndSensitivityByteOrder(sc1Ptr);
    ShimCalib_defaultWrite(sc1Ptr);
  }
}

void ShimCalib_setDefaultAdxl371AccelCalib(sc_t *sc1Ptr)
{
  uint16_t bias, sensitivity;
  sc1Ptr->id = SC_SENSOR_ADXL371_ACCEL;
  sc1Ptr->data_len = SC_DATA_LEN_STD_IMU_CALIB;

  bias = 10;       //+1g
  sensitivity = 1; //100mg/LSB which equates to 1.0197 LSB/m/s^2

  sc1Ptr->range = 0;
  sc1Ptr->data.dd.bias_x = bias;
  sc1Ptr->data.dd.bias_y = bias;
  sc1Ptr->data.dd.bias_z = bias;
  sc1Ptr->data.dd.sens_x = sensitivity;
  sc1Ptr->data.dd.sens_y = sensitivity;
  sc1Ptr->data.dd.sens_z = sensitivity;
  sc1Ptr->data.dd.align_xx = 0;
  sc1Ptr->data.dd.align_xy = 100;
  sc1Ptr->data.dd.align_xz = 0;
  sc1Ptr->data.dd.align_yx = 100;
  sc1Ptr->data.dd.align_yy = 0;
  sc1Ptr->data.dd.align_yz = 0;
  sc1Ptr->data.dd.align_zx = 0;
  sc1Ptr->data.dd.align_zy = 0;
  sc1Ptr->data.dd.align_zz = -100;

  ShimCalib_reverseBiasAndSensitivityByteOrder(sc1Ptr);
  ShimCalib_defaultWrite(sc1Ptr);
}

void ShimCalib_setDefaultLis2dw12AccelCalib(sc_t *sc1Ptr)
{
  uint16_t bias, sensitivity;
  sc1Ptr->id = SC_SENSOR_LIS2DW12_ACCEL;
  sc1Ptr->data_len = SC_DATA_LEN_STD_IMU_CALIB;
  for (sc1Ptr->range = 0; sc1Ptr->range < 4; sc1Ptr->range++)
  {
    bias = 0;
    if (sc1Ptr->range == LIS2DW12_2g)
    {
      sensitivity = 1671;
    }
    else if (sc1Ptr->range == LIS2DW12_4g)
    {
      sensitivity = 836;
    }
    else if (sc1Ptr->range == LIS2DW12_8g)
    {
      sensitivity = 418;
    }
    else
    { //(sc1Ptr->range == LIS2DW12_16g)
      sensitivity = 209;
    }
    sc1Ptr->data.dd.bias_x = bias;
    sc1Ptr->data.dd.bias_y = bias;
    sc1Ptr->data.dd.bias_z = bias;
    sc1Ptr->data.dd.sens_x = sensitivity;
    sc1Ptr->data.dd.sens_y = sensitivity;
    sc1Ptr->data.dd.sens_z = sensitivity;
    sc1Ptr->data.dd.align_xx = 0;
    sc1Ptr->data.dd.align_xy = -100;
    sc1Ptr->data.dd.align_xz = 0;
    sc1Ptr->data.dd.align_yx = -100;
    sc1Ptr->data.dd.align_yy = 0;
    sc1Ptr->data.dd.align_yz = 0;
    sc1Ptr->data.dd.align_zx = 0;
    sc1Ptr->data.dd.align_zy = 0;
    sc1Ptr->data.dd.align_zz = -100;

    ShimCalib_reverseBiasAndSensitivityByteOrder(sc1Ptr);
    ShimCalib_defaultWrite(sc1Ptr);
  }
}

void ShimCalib_setDefaultLis2mdlMagCalib(sc_t *sc1Ptr)
{
  uint16_t bias, sensitivity;
  sc1Ptr->id = SC_SENSOR_LIS2MDL_MAG;
  sc1Ptr->data_len = SC_DATA_LEN_STD_IMU_CALIB;

  bias = 0;
  sensitivity = 667;

  sc1Ptr->range = 0;
  sc1Ptr->data.dd.bias_x = bias;
  sc1Ptr->data.dd.bias_y = bias;
  sc1Ptr->data.dd.bias_z = bias;
  sc1Ptr->data.dd.sens_x = sensitivity;
  sc1Ptr->data.dd.sens_y = sensitivity;
  sc1Ptr->data.dd.sens_z = sensitivity;
  sc1Ptr->data.dd.align_xx = -100;
  sc1Ptr->data.dd.align_xy = 0;
  sc1Ptr->data.dd.align_xz = 0;
  sc1Ptr->data.dd.align_yx = 0;
  sc1Ptr->data.dd.align_yy = -100;
  sc1Ptr->data.dd.align_yz = 0;
  sc1Ptr->data.dd.align_zx = 0;
  sc1Ptr->data.dd.align_zy = 0;
  sc1Ptr->data.dd.align_zz = -100;

  ShimCalib_reverseBiasAndSensitivityByteOrder(sc1Ptr);
  ShimCalib_defaultWrite(sc1Ptr);
}

void ShimCalib_setDefaultLis3mdlMagCalib(sc_t *sc1Ptr)
{
  uint16_t bias, sensitivity;
  sc1Ptr->id = SC_SENSOR_LIS3MDL_MAG;
  sc1Ptr->data_len = SC_DATA_LEN_STD_IMU_CALIB;
  for (sc1Ptr->range = 0; sc1Ptr->range < 4; sc1Ptr->range++)
  {
    bias = 0;
    if (sc1Ptr->range == LIS3MDL_4_GAUSS)
    {
      sensitivity = 6842;
    }
    else if (sc1Ptr->range == LIS3MDL_8_GAUSS)
    {
      sensitivity = 3421;
    }
    else if (sc1Ptr->range == LIS3MDL_12_GAUSS)
    {
      sensitivity = 2281;
    }
    else
    { //(sc1Ptr->range == LIS3MDL_16_GAUSS)
      sensitivity = 1711;
    }
    sc1Ptr->data.dd.bias_x = bias;
    sc1Ptr->data.dd.bias_y = bias;
    sc1Ptr->data.dd.bias_z = bias;
    sc1Ptr->data.dd.sens_x = sensitivity;
    sc1Ptr->data.dd.sens_y = sensitivity;
    sc1Ptr->data.dd.sens_z = sensitivity;
    sc1Ptr->data.dd.align_xx = 100;
    sc1Ptr->data.dd.align_xy = 0;
    sc1Ptr->data.dd.align_xz = 0;
    sc1Ptr->data.dd.align_yx = 0;
    sc1Ptr->data.dd.align_yy = -100;
    sc1Ptr->data.dd.align_yz = 0;
    sc1Ptr->data.dd.align_zx = 0;
    sc1Ptr->data.dd.align_zy = 0;
    sc1Ptr->data.dd.align_zz = -100;

    ShimCalib_reverseBiasAndSensitivityByteOrder(sc1Ptr);
    ShimCalib_defaultWrite(sc1Ptr);
  }
}
#endif

void ShimCalib_reverseBiasAndSensitivityByteOrder(sc_t *sc1Ptr)
{
  uint16_t tmpBias, tmpSens;

  tmpBias = sc1Ptr->data.dd.bias_x;
  sc1Ptr->data.dd.bias_x = (((tmpBias & 0x00FF) << 8) | ((tmpBias & 0xFF00) >> 8));
  tmpBias = sc1Ptr->data.dd.bias_y;
  sc1Ptr->data.dd.bias_y = (((tmpBias & 0x00FF) << 8) | ((tmpBias & 0xFF00) >> 8));
  tmpBias = sc1Ptr->data.dd.bias_z;
  sc1Ptr->data.dd.bias_z = (((tmpBias & 0x00FF) << 8) | ((tmpBias & 0xFF00) >> 8));

  tmpSens = sc1Ptr->data.dd.sens_x;
  sc1Ptr->data.dd.sens_x = (((tmpSens & 0x00FF) << 8) | ((tmpSens & 0xFF00) >> 8));
  tmpSens = sc1Ptr->data.dd.sens_y;
  sc1Ptr->data.dd.sens_y = (((tmpSens & 0x00FF) << 8) | ((tmpSens & 0xFF00) >> 8));
  tmpSens = sc1Ptr->data.dd.sens_z;
  sc1Ptr->data.dd.sens_z = (((tmpSens & 0x00FF) << 8) | ((tmpSens & 0xFF00) >> 8));
}

void ShimCalib_initFromConfigBytesAll(void)
{
  ShimCalib_configBytes0To127ToCalibDumpBytes(1);
  ShimCalib_configBytes128To255ToCalibDumpBytes(1);
}

void ShimCalib_updateFromConfigBytesAll(void)
{
  ShimCalib_configBytes0To127ToCalibDumpBytes(0);
  ShimCalib_configBytes128To255ToCalibDumpBytes(0);
}

void ShimCalib_configBytes0To127ToCalibDumpBytes(uint8_t setCalibTsZero)
{
#if defined(SHIMMER3)
  ShimCalib_configBytesToCalibDump(SC_SENSOR_ANALOG_ACCEL, setCalibTsZero);
  ShimCalib_configBytesToCalibDump(SC_SENSOR_MPU9X50_ICM20948_GYRO, setCalibTsZero);
  ShimCalib_configBytesToCalibDump(SC_SENSOR_LSM303_ACCEL, setCalibTsZero);
  ShimCalib_configBytesToCalibDump(SC_SENSOR_LSM303_MAG, setCalibTsZero);
#elif defined(SHIMMER3R)
  ShimCalib_configBytesToCalibDump(SC_SENSOR_LSM6DSV_ACCEL, setCalibTsZero);
  ShimCalib_configBytesToCalibDump(SC_SENSOR_LSM6DSV_GYRO, setCalibTsZero);
  ShimCalib_configBytesToCalibDump(SC_SENSOR_LIS2DW12_ACCEL, setCalibTsZero);
  ShimCalib_configBytesToCalibDump(SC_SENSOR_LIS2MDL_MAG, setCalibTsZero);
#endif
}

void ShimCalib_configBytes128To255ToCalibDumpBytes(uint8_t setCalibTsZero)
{
#if defined(SHIMMER3)
  /* The alt accel and alt mag blocks (NV_ALT_ACCEL_CALIBRATION,
   * NV_ALT_MAG_CALIBRATION): on Shimmer3 the MPU9x50/ICM20948's own
   * accelerometer and magnetometer. */
  ShimCalib_configBytesToCalibDump(SC_SENSOR_MPU9X50_ICM20948_ACCEL, setCalibTsZero);
  ShimCalib_configBytesToCalibDump(SC_SENSOR_MPU9X50_ICM20948_MAG, setCalibTsZero);
#elif defined(SHIMMER3R)
  ShimCalib_configBytesToCalibDump(SC_SENSOR_ADXL371_ACCEL, setCalibTsZero);
  ShimCalib_configBytesToCalibDump(SC_SENSOR_LIS3MDL_MAG, setCalibTsZero);
#endif
}

#if defined(SHIMMER3R)
/* The gyro range is split across the configuration bytes. Its low two bits are
 * in byte 8, ahead of the gyro's calibration block (bytes 55-75), but its high
 * bit is in byte 130, after it. Hosts write the bytes in chunks of at most 128,
 * so when a write changes the high bit (to or from 2000 or 4000 dps) the block
 * arrives while the range still reads as another one, and is filed under it.
 *
 * So the record a block replaced is kept until the high bit arrives. If the
 * range then turns out different, the record goes back and the block is filed
 * under its own range. If the high bit never comes, the block is already under
 * the range the configuration shows. */
static struct
{
  /* A block has been filed and its chunk did not carry the high bit */
  uint8_t isPending;
  /* shimmerCalib_ramChangeCount after that. If it has moved, something else has
   * written the store since and the kept record may be out of date. */
  uint8_t changeCount;
  sc_t replaced;
} gyroSplit;

/* Call before a chunk's blocks are filed. Returns 1 if it re-filed the gyro
 * block. */
static uint8_t ShimCalib_gyroSplitCheck(uint16_t offset, uint16_t length, uint8_t setCalibTsZero)
{
  uint8_t hasBlock = ShimUtil_rangesOverlap(
      offset, length, NV_GYRO_CALIBRATION, SC_DATA_LEN_STD_IMU_CALIB);
  uint8_t hasHighBit = ShimUtil_rangesOverlap(offset, length, NV_CONFIG_SETUP_BYTE4, 1);
  uint8_t range = ShimConfig_gyroRangeGet();
  uint8_t isRefiled = 0;

  if (gyroSplit.changeCount != shimmerCalib_ramChangeCount)
  {
    gyroSplit.isPending = 0;
  }

  if (hasHighBit)
  {
    if (gyroSplit.isPending && (gyroSplit.replaced.range != range))
    {
      ShimCalib_singleSensorWrite(&gyroSplit.replaced);
      if (!hasBlock)
      {
        ShimCalib_configBytesToCalibDump(SC_SENSOR_LSM6DSV_GYRO, setCalibTsZero);
        isRefiled = 1;
      }
    }
    gyroSplit.isPending = 0;
  }
  else if (hasBlock && !(gyroSplit.isPending && (gyroSplit.replaced.range == range)))
  {
    /* The first chunk with any of this block. Later ones find part of it
     * filed already, and must not take that for the record it replaced. A
     * range with no record reads as zeros, which is also how a missing record
     * reads, so writing that back is as good as removing it. */
    gyroSplit.replaced.id = SC_SENSOR_LSM6DSV_GYRO;
    gyroSplit.replaced.range = range;
    gyroSplit.replaced.data_len = SC_DATA_LEN_STD_IMU_CALIB;
    ShimCalib_singleSensorRead(&gyroSplit.replaced);
    gyroSplit.isPending = 1;
  }
  return isRefiled;
}
#endif

/*
 * Copy into the calibration dump each calibration block of the config bytes
 * that the write [offset, offset + length) touched, under its sensor's current
 * range, as configBytesToCalibDump does for one sensor. Blocks the write did
 * not touch are left alone. Returns the number of blocks copied.
 *
 * SET_INFOMEM and the dock's InfoMem write call this for every chunk, whatever
 * its offset and length (DEV-1562, DEV-1879). SET_INFOMEM used to sync only on a
 * chunk that started at offset 0 (bytes 0-127) or 128 (bytes 128-255), and every
 * chunk then copies the dump back over the config bytes (ShimSdHead_config2SdHead ->
 * calibDumpToConfigBytesAndSdHeaderAll). So a host writing 64-byte chunks, as
 * Shimmer Capture web does over BLE, had the chunk at 64 overwritten from the
 * dump: the gyro block (55-75) kept its old bytes from 64 on, and the mag and
 * wide-range accel blocks (76-117) kept their old values entirely.
 *
 * A block split across two chunks is copied after each of them, half-written
 * after the first, so the dump holds the whole new block once the second
 * arrives.
 */
uint8_t ShimCalib_configBytesWriteToCalibDump(uint16_t offset, uint16_t length, uint8_t setCalibTsZero)
{
  /* The sensor whose calibration each config-byte block holds, as
   * configBytesToCalibDump maps them */
  static const struct
  {
    uint8_t id;
    uint16_t infomemOffset;
  } blocks[] = {
#if defined(SHIMMER3)
    { SC_SENSOR_ANALOG_ACCEL, NV_LN_ACCEL_CALIBRATION },
    { SC_SENSOR_MPU9X50_ICM20948_GYRO, NV_GYRO_CALIBRATION },
    { SC_SENSOR_LSM303_MAG, NV_MAG_CALIBRATION },
    { SC_SENSOR_LSM303_ACCEL, NV_WR_ACCEL_CALIBRATION },
    { SC_SENSOR_MPU9X50_ICM20948_ACCEL, NV_ALT_ACCEL_CALIBRATION },
    { SC_SENSOR_MPU9X50_ICM20948_MAG, NV_ALT_MAG_CALIBRATION },
#elif defined(SHIMMER3R)
    { SC_SENSOR_LSM6DSV_ACCEL, NV_LN_ACCEL_CALIBRATION },
    { SC_SENSOR_LSM6DSV_GYRO, NV_GYRO_CALIBRATION },
    { SC_SENSOR_LIS2MDL_MAG, NV_MAG_CALIBRATION },
    { SC_SENSOR_LIS2DW12_ACCEL, NV_WR_ACCEL_CALIBRATION },
    { SC_SENSOR_ADXL371_ACCEL, NV_ALT_ACCEL_CALIBRATION },
    { SC_SENSOR_LIS3MDL_MAG, NV_ALT_MAG_CALIBRATION },
#endif
  };
  uint8_t i;
  uint8_t copied = 0;

#if defined(SHIMMER3R)
  copied += ShimCalib_gyroSplitCheck(offset, length, setCalibTsZero);
#endif

  for (i = 0; i < sizeof(blocks) / sizeof(blocks[0]); i++)
  {
    if (ShimUtil_rangesOverlap(offset, length, blocks[i].infomemOffset, SC_DATA_LEN_STD_IMU_CALIB))
    {
      ShimCalib_configBytesToCalibDump(blocks[i].id, setCalibTsZero);
      copied++;
    }
  }

#if defined(SHIMMER3R)
  gyroSplit.changeCount = shimmerCalib_ramChangeCount;
#endif
  return copied;
}

void ShimCalib_configBytesToCalibDump(uint8_t id, uint8_t setCalibTsZero)
{
  gConfigBytes *configBytes = ShimConfig_getStoredConfig();

#if defined(SHIMMER3)
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_ANALOG_ACCEL)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_ANALOG_ACCEL,
        SC_SENSOR_RANGE_ANALOG_ACCEL, SC_DATA_LEN_ANALOG_ACCEL,
        &configBytes->lnAccelCalib.rawBytes[0], setCalibTsZero);
  }
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_MPU9X50_ICM20948_GYRO)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_MPU9X50_ICM20948_GYRO,
        ShimConfig_gyroRangeGet(), SC_DATA_LEN_MPU9X50_ICM20948_GYRO,
        &configBytes->gyroCalib.rawBytes[0], setCalibTsZero);
  }
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_LSM303_ACCEL)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_LSM303_ACCEL,
        configBytes->wrAccelRange, SC_DATA_LEN_LSM303_ACCEL,
        &configBytes->wrAccelCalib.rawBytes[0], setCalibTsZero);
  }
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_LSM303_MAG)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_LSM303_MAG, configBytes->magRange,
        SC_DATA_LEN_LSM303_MAG, &configBytes->magCalib.rawBytes[0], setCalibTsZero);
  }
  /* Under the ranges GET_ALT_ACCEL_CALIBRATION and GET_ALT_MAG_CALIBRATION look
   * them up by (ShimBt_replySingleSensorCalibCmd). Without these two, a SET
   * reached InfoMem and the SD header but never the dump, and the GET answered
   * 21 zeros (DEV-996). */
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_MPU9X50_ICM20948_ACCEL)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_MPU9X50_ICM20948_ACCEL,
        configBytes->altAccelRange, SC_DATA_LEN_MPU9X50_ICM20948_ACCEL,
        &configBytes->altAccelCalib.rawBytes[0], setCalibTsZero);
  }
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_MPU9X50_ICM20948_MAG)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_MPU9X50_ICM20948_MAG,
        SC_SENSOR_RANGE_MPU9X50_ICM20948_MAG, SC_DATA_LEN_MPU9X50_ICM20948_MAG,
        &configBytes->altMagCalib.rawBytes[0], setCalibTsZero);
  }
#elif defined(SHIMMER3R)
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_LSM6DSV_ACCEL)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_LSM6DSV_ACCEL,
        configBytes->lnAccelRange, SC_DATA_LEN_STD_IMU_CALIB,
        &configBytes->lnAccelCalib.rawBytes[0], setCalibTsZero);
  }
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_LSM6DSV_GYRO)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_LSM6DSV_GYRO,
        ShimConfig_gyroRangeGet(), SC_DATA_LEN_STD_IMU_CALIB,
        &configBytes->gyroCalib.rawBytes[0], setCalibTsZero);
  }
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_LIS2DW12_ACCEL)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_LIS2DW12_ACCEL,
        configBytes->wrAccelRange, SC_DATA_LEN_STD_IMU_CALIB,
        &configBytes->wrAccelCalib.rawBytes[0], setCalibTsZero);
  }
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_ADXL371_ACCEL)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_ADXL371_ACCEL, 0, SC_DATA_LEN_STD_IMU_CALIB,
        &configBytes->altAccelCalib.rawBytes[0], setCalibTsZero);
  }
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_LIS3MDL_MAG)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_LIS3MDL_MAG, configBytes->altMagRange,
        SC_DATA_LEN_STD_IMU_CALIB, &configBytes->altMagCalib.rawBytes[0], setCalibTsZero);
  }
  if (id == SC_SENSOR_ALL || id == SC_SENSOR_LIS2MDL_MAG)
  {
    ShimCalib_singleSensorToCalibDump(SC_SENSOR_LIS2MDL_MAG, SC_SENSOR_RANGE_LIS2MDL_RANGE,
        SC_DATA_LEN_STD_IMU_CALIB, &configBytes->magCalib.rawBytes[0], setCalibTsZero);
  }
#endif
}

#if defined(SHIMMER3R)
/* Whether start-up should leave the store's record for this sensor and range
 * alone, rather than replace it with the configuration's block.
 *
 * The configuration has the say on the range in use, as it can be the newer of
 * the two: a calibration set over Bluetooth reaches it first, and firmware that
 * did not copy a dock write into the store left the write only there. But not
 * when the block is:
 *   - the same as the record. The record then keeps its timestamp;
 *   - the same as the store's record for another range of the sensor. That is
 *     what a range changed on its own leaves behind, by a Bluetooth range
 *     command or an edited sdlog.cfg: the block still belongs to the old
 *     range. */
static uint8_t ShimCalib_isRecordKeptAtBoot(const sc_t *block)
{
  sc_t record;
  uint16_t cnt = SC_OFFSET_FIRST_SENSOR;
  uint16_t dumpEnd;

  record.id = block->id;
  record.range = block->range;
  record.data_len = block->data_len;
  if ((ShimCalib_singleSensorRead(&record) != 0) || (record.data_len != block->data_len))
  {
    return 0;
  }
  if (memcmp(record.data.raw, block->data.raw, block->data_len) == 0)
  {
    return 1;
  }

  //singleSensorRead() has just set shimmerCalib_ramLen
  dumpEnd = shimmerCalib_ramLen + 2U;
  while (cnt + SC_OFFSET_SENSOR_DATA + block->data_len <= dumpEnd)
  {
    memcpy((uint8_t *) &record, shimmerCalib_ram + cnt, SC_OFFSET_SENSOR_TIMESTAMP);
    if ((record.id == block->id) && (record.range != block->range)
        && (record.data_len == block->data_len)
        && (memcmp(shimmerCalib_ram + cnt + SC_OFFSET_SENSOR_DATA,
                block->data.raw, block->data_len)
            == 0))
    {
      return 1;
    }
    cnt += SC_OFFSET_SENSOR_DATA + record.data_len;
  }
  return 0;
}
#endif

void ShimCalib_singleSensorToCalibDump(uint16_t id,
    uint8_t range,
    uint8_t data_len,
    uint8_t *configBytePtr,
    uint8_t setCalibTsZero)
{
  uint8_t info_valid = 0;
  uint8_t byte_cnt = 0;
  sc_t sc1;

  /* Mark as valid if any calibration byte is not 0xFF (i.e., the default
   * config byte value). The block is bytes 0 to data_len - 1. The loop used to
   * run from data_len down to 1, so it never looked at byte 0 and it read the
   * first byte after the block, which belongs to the next block in the config
   * bytes: an erased block followed by a written one was copied over the seed
   * as 21 bytes of 0xFF, and a block written only in byte 0 was ignored. */
  for (byte_cnt = 0; byte_cnt < data_len; byte_cnt++)
  {
    if (configBytePtr[byte_cnt] != 0xFF)
    {
      info_valid = 1;
      break;
    }
  }

  /* Copy from config bytes to temporary object and then to calib dump in RAM */
  if (info_valid)
  {
    sc1.id = id;
    sc1.range = range;
    sc1.data_len = data_len;

    if (setCalibTsZero)
    {
      memset(sc1.ts, 0, sizeof(sc1.ts));
    }
    else
    {
      *(uint64_t *) (sc1.ts) = RTC_getRwcTime();
    }

    memcpy(sc1.data.raw, configBytePtr, sc1.data_len);
#if defined(SHIMMER3R)
    if (setCalibTsZero && ShimCalib_isRecordKeptAtBoot(&sc1))
    {
      return;
    }
#endif
    ShimCalib_singleSensorWrite(&sc1);
  }
}

//
void ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(uint8_t writeToFlash)
{
#if defined(SHIMMER3)
  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(SC_SENSOR_ANALOG_ACCEL, writeToFlash);
  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(
      SC_SENSOR_MPU9X50_ICM20948_GYRO, writeToFlash);
  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(SC_SENSOR_LSM303_MAG, writeToFlash);
  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(SC_SENSOR_LSM303_ACCEL, writeToFlash);
#elif defined(SHIMMER3R)
  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(SC_SENSOR_LSM6DSV_ACCEL, writeToFlash);
  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(SC_SENSOR_LSM6DSV_GYRO, writeToFlash);
  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(
      SC_SENSOR_LIS2DW12_ACCEL, writeToFlash);
  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(SC_SENSOR_ADXL371_ACCEL, writeToFlash);
  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(SC_SENSOR_LIS3MDL_MAG, writeToFlash);
  ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(SC_SENSOR_LIS2MDL_MAG, writeToFlash);
#endif
}

void ShimCalib_calibDumpToConfigBytesAndSdHeaderSingleSensor(uint8_t sensor, uint8_t writeToFlash)
{
  sc_t sc1;
  uint16_t scs_infomem_offset, scs_sdhead_offset, scs_sdhead_ts;
  sc1.id = sensor;
  sc1.data_len = ShimCalib_findLength(&sc1);

  gConfigBytes *configBytes = ShimConfig_getStoredConfig();

  switch (sensor)
  {
#if defined(SHIMMER3)
    case SC_SENSOR_ANALOG_ACCEL:
      scs_infomem_offset = NV_LN_ACCEL_CALIBRATION;
      scs_sdhead_offset = SDH_LN_ACCEL_CALIBRATION;
      scs_sdhead_ts = SDH_LN_ACCEL_CALIB_TS;
      sc1.range = SC_SENSOR_RANGE_ANALOG_ACCEL;
      break;
    case SC_SENSOR_MPU9X50_ICM20948_GYRO:
      scs_infomem_offset = NV_GYRO_CALIBRATION;
      scs_sdhead_offset = SDH_GYRO_CALIBRATION;
      scs_sdhead_ts = SDH_GYRO_CALIB_TS;
      sc1.range = ShimConfig_gyroRangeGet();
      break;
    case SC_SENSOR_LSM303_MAG:
      scs_infomem_offset = NV_MAG_CALIBRATION;
      scs_sdhead_offset = SDH_MAG_CALIBRATION;
      scs_sdhead_ts = SDH_MAG_CALIB_TS;
      sc1.range = configBytes->magRange;
      break;
    case SC_SENSOR_LSM303_ACCEL:
      scs_infomem_offset = NV_WR_ACCEL_CALIBRATION;
      scs_sdhead_offset = SDH_WR_ACCEL_CALIBRATION;
      scs_sdhead_ts = SDH_WR_ACCEL_CALIB_TS;
      sc1.range = configBytes->wrAccelRange;
      break;
    default:
      scs_infomem_offset = NV_LN_ACCEL_CALIBRATION;
      scs_sdhead_offset = SDH_LN_ACCEL_CALIBRATION;
      scs_sdhead_ts = SDH_LN_ACCEL_CALIB_TS;
      sc1.range = SC_SENSOR_RANGE_ANALOG_ACCEL;
      break;
#elif defined(SHIMMER3R)
    case SC_SENSOR_LSM6DSV_ACCEL:
      scs_infomem_offset = NV_LN_ACCEL_CALIBRATION;
      scs_sdhead_offset = SDH_LN_ACCEL_CALIBRATION;
      scs_sdhead_ts = SDH_LN_ACCEL_CALIB_TS;
      sc1.range = configBytes->lnAccelRange;
      break;
    case SC_SENSOR_LSM6DSV_GYRO:
      scs_infomem_offset = NV_GYRO_CALIBRATION;
      scs_sdhead_offset = SDH_GYRO_CALIBRATION;
      scs_sdhead_ts = SDH_GYRO_CALIB_TS;
      sc1.range = ShimConfig_gyroRangeGet();
      break;
    case SC_SENSOR_LIS2DW12_ACCEL:
      scs_infomem_offset = NV_WR_ACCEL_CALIBRATION;
      scs_sdhead_offset = SDH_WR_ACCEL_CALIBRATION;
      scs_sdhead_ts = SDH_WR_ACCEL_CALIB_TS;
      sc1.range = configBytes->wrAccelRange;
      break;
    case SC_SENSOR_ADXL371_ACCEL:
      scs_infomem_offset = NV_ALT_ACCEL_CALIBRATION;
      scs_sdhead_offset = SDH_ALT_ACCEL_CALIBRATION;
      scs_sdhead_ts = SDH_ALT_ACCEL_CALIB_TS;
      sc1.range = SC_SENSOR_RANGE_ADXL371_RANGE;
      break;
    case SC_SENSOR_LIS2MDL_MAG:
      scs_infomem_offset = NV_MAG_CALIBRATION;
      scs_sdhead_offset = SDH_MAG_CALIBRATION;
      scs_sdhead_ts = SDH_MAG_CALIB_TS;
      sc1.range = SC_SENSOR_RANGE_LIS2MDL_RANGE;
      break;
    case SC_SENSOR_LIS3MDL_MAG:
      scs_infomem_offset = NV_ALT_MAG_CALIBRATION;
      scs_sdhead_offset = SDH_ALT_MAG_CALIBRATION;
      scs_sdhead_ts = SDH_ALT_MAG_CALIB_TS;
      sc1.range = configBytes->altMagRange;
      break;
    default:
      //No slot in the config bytes or the SD header to copy into
      return;
#endif
  }

  ShimCalib_singleSensorRead(&sc1);

  memcpy(&configBytes->rawBytes[scs_infomem_offset], sc1.data.raw, sc1.data_len);
  if (writeToFlash)
  {
    InfoMem_write(scs_infomem_offset, sc1.data.raw, sc1.data_len);
  }

  memcpy(ShimSdHead_getSdHeadText() + scs_sdhead_offset, sc1.data.raw, sc1.data_len);
  memcpy(ShimSdHead_getSdHeadText() + scs_sdhead_ts, sc1.ts, 8);
}
