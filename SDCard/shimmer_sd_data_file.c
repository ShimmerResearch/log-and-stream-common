/*
 * s4sd.cpp
 *
 *  Created on: Mar 21, 2024
 *      Author: MarkNolan
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "log_and_stream_externs.h"
#include "log_and_stream_includes.h"

#if defined(SHIMMER3)
#include "ff.h"

#include "../5xx_HAL/hal_RTC.h"
#include "intrinsics.h"

#elif defined(SHIMMER3R)
#include "main.h"
#include "shimmer_definitions.h"
#include "shimmer_include.h"
#include "stm32u5xx_hal.h"

#if USE_FATFS
#include "fatfs.h"
#include "ff.h"
#else
#include "fx_api.h"
#endif
#endif

#if defined(SHIMMER3)
#define assert_param(expr) ((void) 0U)
#endif

void ShimSdDataFile_openNewDataFile(void);
void ShimSdDataFile_writeSdHeaderToFile(void);
void ShimSdDataFile_closeDataFile(void);

/* The SD write buffers and all of their bookkeeping. The state machine is in
 * SDCard/shimmer_sd_write_buf.c, which knows nothing of FatFs and is driven by
 * Test/host/test_sd_write_buf.c on a PC. Everything here is the file side of
 * the job: opening, writing, splitting and syncing.
 *
 * sdWrBuf.diag holds the refusal counters, which survive a stop so they can be
 * read in the debugger after a bench run. */
SdWriteBuf sdWrBuf;

#if defined(SHIMMER3R)
/* DEV-1098: the most queued buffers one f_write takes (8 KB). A busy card
 * costs about the same time per write whatever its size, so the backlog that
 * builds while it is slow is written in one go. The buffers are not adjacent
 * in memory (each ends after its last whole record), so they are packed here
 * first; the bytes reaching the file are exactly those of buffer-at-a-time. */
#define SD_WR_BATCH_BUFS              16U
/* No batching this close to the hourly split: longer than the ring (~1 s at
 * 1024 Hz) and the buffers can hold between them, so every buffer still queued
 * when batching stops was filled before the split time. */
#define SD_WR_BATCH_SPLIT_GUARD_TICKS (4UL * 32768UL)
/* FatFs passes the whole sectors in the middle of a write straight to the SD
 * driver, from wherever they fall in this buffer, and sd_diskio.c only takes
 * its multi-block DMA path for a word-aligned address - otherwise it writes a
 * sector at a time, which is what this is here to avoid. The data is placed at
 * an offset congruent to the file position mod 4, so every sector boundary of
 * the file lands on an aligned address; hence the 4 spare bytes. */
static uint8_t sdWrBatch[SD_WR_BATCH_BUFS * SD_WRITE_BUF_SIZE + 4U]
    __attribute__((aligned(32)));
/* Set when a record is refused because every buffer is queued, cleared when a
 * write frees one. Read by the sampling interrupts, which must not queue the
 * ring's drain meanwhile (ShimSdDataFile_isRefusingRecords). */
static volatile uint8_t recordRefused;
#endif

uint8_t fileName[64], dirName[64], expDirName[32];
uint16_t fileNum, dirCounter;
uint64_t sdFileCrTs, sdFileSyncTs;
#if USE_FATFS
FRESULT file_status;
#if _FATFS == FATFS_V_0_08B
DIRS dir; //Directory object
#elif _FATFS == FATFS_V_0_12C
DIR dir; //Directory object
#endif
FIL dataFile;
FILINFO dataFileInfo;
/* dirName plus "/" and fileNum, a uint16_t printed with "%03d", so up to five
 * digits (ShimSdDataFile_makeFileName). */
char dataFileName[sizeof(dirName) + 6];

#if _FATFS == FATFS_V_0_12C
extern uint8_t retSD;  /* Return value for SD */
extern char SDPath[4]; /* SD logical drive path */
extern FATFS SDFatFS;  /* File system object for SD logical drive */
extern FIL SDFile;     /* File object for SD */
#endif

#endif

void ShimSdDataFile_init(void)
{
  /* The only place the diagnostics are cleared, other than the start of a
   * logging session. */
  SdWrBuf_init(&sdWrBuf);
  ShimSdDataFile_resetVars();
}

void ShimSdDataFile_resetVars(void)
{
  sensing.isFileCreated = 0;
  sensing.inSdWr = 0;
  sensing.inSdWrCnt = 0;

  memset(&fileName[0], 0x00, sizeof(fileName));
  memset(&dirName[0], 0x00, sizeof(dirName));
  memset(&expDirName[0], 0x00, sizeof(expDirName));
  /* Keeps sdWrBuf.diag - this runs on the stop path, and the counters are
   * there to be read after the run they describe. */
  SdWrBuf_reset(&sdWrBuf);

  fileNum = 0;
  dirCounter = 0;
  sdFileCrTs = 0;
  sdFileSyncTs = 0;
  file_status = FR_OK;
  memset(&dir, 0x00, sizeof(dir));
  memset(&dataFile, 0x00, sizeof(dataFile));
  memset(&dataFileInfo, 0x00, sizeof(dataFileInfo));
  memset(&dataFileName[0], 0x00, sizeof(dataFileName));

  ShimSdDataFile_setFileNameIfEmpty();
}

void ShimSdDataFile_setFileNameIfEmpty(void)
{
  if (strlen((char *) fileName) == 0)
  {
    strcpy((char *) fileName, "no_file   ");
  }
}

#if USE_FATFS
/* Raises dirCounter past every session folder of this Shimmer's in the
 * directory open in dir. Returns 0 for a folder named for this Shimmer with no
 * '-' before its number. */
static uint8_t ShimSdDataFile_countSessions(void)
{
  FILINFO fno;
  uint16_t tmp_counter = 0;
  char lfn[_MAX_LFN + 1] = { 0 }, *fname, *scout, *dash, dirnum[8];

#if _FATFS == FATFS_V_0_08B
  fno.lfname = lfn;
  fno.lfsize = sizeof(lfn);
#endif

  //file name format
  //shimmername    as defined in sdlog.cfg
  //-              separator
  //000
  //we want to create a new directory with a sequential run number each power-up/reset for each shimmer
  while (f_readdir(&dir, &fno) == FR_OK)
  {
    if (*fno.fname == 0)
    {
      break;
    }
    else if (fno.fattrib & AM_DIR)
    {
#if _FATFS == FATFS_V_0_08B
      fname = (*fno.lfname) ? fno.lfname : fno.fname;
#elif _FATFS == FATFS_V_0_12C
      fname = (*lfn) ? lfn : fno.fname;
#endif

      if (!strncmp(fname, ShimConfig_shimmerNameParseToTxtAndPtrGet(), strlen(fname) - 4))
      { //-4 because of the -000 etc.
        scout = strchr(fname, '-');
        if (scout)
        { //if not, something is seriously wrong!
          scout++;
          dash = strchr(scout, '-');
          while (dash)
          { //In case the shimmer name contains '-'
            scout = dash + 1;
            dash = strchr(scout, '-');
          }
          strcpy(dirnum, scout);
          tmp_counter = atoi(dirnum);
          if (tmp_counter >= dirCounter)
          {
            dirCounter = tmp_counter;
            dirCounter++; //start with next in numerical sequence
          }
        }
        else
        {
          return 0; //FAIL;
        }
      }
    }
  }
  return 1;
}

/* The roots companion files sit under, each at its data file's path
 * (docs/SHIMMER3_EVENT_CHANNEL.md 4.1). A new kind of companion file is one
 * more entry here, as it is in the SD file transfer's sdFtDeletableRoots. */
static const char *const sdCompanionRoots[] = {
  "events", /* Events/shimmer_events.c */
  "audio",  /* Audio/shimmer_audio.h */
};
/* Room for a root of up to this many characters in place of "data" */
#define SD_COMPANION_ROOT_MAX 8U
#endif

uint8_t ShimSdDataFile_setBasedir(void)
{
#if USE_FATFS
  /* expDirName with a companion root in place of "data" */
  char companionExpDirName[sizeof(expDirName) - 4U + SD_COMPANION_ROOT_MAX];
  uint8_t i;

  file_status = f_opendir(&dir, "/data");
  if (file_status)
  {
    if (file_status == FR_NO_PATH) //we'll have to make /data first
    {
      file_status = f_mkdir("/data");
    }
    if (file_status) //in every case, we're toast
    {
      return 0; //FAIL;
    }

    //try one more time
    file_status = f_opendir(&dir, "/data");
    if (file_status)
    {
      return 0; //FAIL;
    }
  }
#if _FATFS != FATFS_V_0_08B
  file_status = f_closedir(&dir);
  ShimSd_setFileTimestamp("/data");
#endif

  strcpy((char *) expDirName, "data/");
  strcat((char *) expDirName, ShimConfig_expIdParseToTxtAndPtrGet());
  strcat((char *) expDirName, "_");
  strcat((char *) expDirName, ShimConfig_configTimeParseToTxtAndPtrGet());

  file_status = f_opendir(&dir, (char *) expDirName);
  if (file_status)
  {
    if (file_status == FR_NO_PATH) //we'll have to make the experiment folder first
    {
      file_status = f_mkdir((char *) expDirName);
    }
    if (file_status) //in every case, we're toast
    {
      return 0; //FAIL;
    }

    //try one more time
    file_status = f_opendir(&dir, (char *) expDirName);
    if (file_status)
    {
      return 0; //FAIL;
    }
  }

  dirCounter = 0; //this might be the first log for this shimmer

  if (!ShimSdDataFile_countSessions())
  {
    return 0; //FAIL;
  }
#if _FATFS != FATFS_V_0_08B
  file_status = f_closedir(&dir);
  ShimSd_setFileTimestamp((char *) expDirName);
#endif

  /* A session's companion files sit at the same path under their own root,
   * its event files under events/ and its audio files under audio/. A host
   * that deletes only data/ leaves them behind, and a number still used there
   * is not reused, or the new session's companion files would be written in
   * among the old ones.
   * Nothing there is a reason to fail: the data files are what matter. */
  for (i = 0; i < sizeof(sdCompanionRoots) / sizeof(sdCompanionRoots[0]); i++)
  {
    if (strlen(sdCompanionRoots[i]) > SD_COMPANION_ROOT_MAX)
    {
      continue;
    }
    strcpy(companionExpDirName, sdCompanionRoots[i]);
    strcat(companionExpDirName, (char *) expDirName + 4); //past "data"
    if (f_opendir(&dir, companionExpDirName) == FR_OK)
    {
      (void) ShimSdDataFile_countSessions();
#if _FATFS != FATFS_V_0_08B
      (void) f_closedir(&dir);
#endif
    }
  }

  //at this point, we have the id string and the counter, so we can make a directory name
  return 1; //SUCCESS;
#endif
}

uint8_t ShimSdDataFile_makeBasedir(void)
{
  memset(dirName, 0, 64);

  char dir_counter_text[4];
  ShimUtil_ItoaWith0((uint64_t) dirCounter, (uint8_t *) dir_counter_text, 4);

  strcpy((char *) dirName, (char *) expDirName);
  strcat((char *) dirName, "/");
  strcat((char *) dirName, ShimConfig_shimmerNameParseToTxtAndPtrGet());
  strcat((char *) dirName, "-");
  strcat((char *) dirName, dir_counter_text);

#if USE_FATFS
  file_status = f_mkdir((char *) dirName);
  if (file_status)
  {
    ShimSd_findError(file_status, dirName);
    return 0; //FAIL;
  }

#endif

  memset(fileName, 0, 64);
  strcpy((char *) fileName, (char *) dirName);
  strcat((char *) fileName, "/000");
  fileNum = 0;
  //sprintf((char*)fileName, "/%03d", fileNum++);

  ShimSd_setFileTimestamp((char *) dirName);

  return 1; //SUCCESS;
}

void ShimSdDataFile_makeFileName(char *name_buf)
{
  //strcpy(file_name, "this_is_a_very_long_name_for_the_dataFile");
  uint8_t temp_str[7];
  sprintf((char *) temp_str, "/%03d", fileNum++);

  strcpy((char *) name_buf, (char *) dirName);
  strcat((char *) name_buf, (char *) temp_str);
}

void ShimSdDataFile_fileInit(void)
{
  /* Held until ShimSdDataFile_close() (SDCard/shimmer_sd_power.h) */
  ShimSdPower_acquire(SD_HOLD_LOGGING);

  sensing.isSdOperating = 1;
  ShimSdDataFile_setBasedir();
  ShimSdDataFile_makeBasedir();
  ShimSdHead_config2SdHead();

  ShimSdDataFile_openNewDataFile();

  sdFileSyncTs = sdFileCrTs = RTC_get64();

  ShimSdDataFile_writeSdHeaderToFile();

  sensing.isSdOperating = 0;
  sensing.isFileCreated = 1;
  /* Start of a logging session: the refusal counters describe this run. */
  SdWrBuf_init(&sdWrBuf);
#if defined(SHIMMER3R)
  /* A refusal left over from a session that ended without freeing its
   * buffers would hold the interrupts off the new session's drain for good */
  recordRefused = 0;
#endif

  /* Only queues the companions' opens (event and audio files), so the data
   * file's start is no later */
  ShimSdCompanion_onSessionStart(sdFileCrTs);
}

void ShimSdDataFile_close(void)
{
  ShimSdCompanion_onSessionStop();
  ShimSdDataFile_closeDataFile();
  shimmerStatus.sdBadFile = 0;

  ShimSdDataFile_resetVars();

  /* Switches nothing off while sensing - the stop is still under way when it
   * gets here - so the card stays on until the next release that finds no
   * holds, or the dock */
  ShimSdPower_release(SD_HOLD_LOGGING);
}

void ShimSdDataFile_writeToBuff(uint8_t *buf, uint16_t len)
{
  const uint8_t *headPtr = 0;
  uint8_t headLen = 0;
  SdWrBufPutResult putResult;

  if (sensing.isFileCreated == 0)
  {
    return;
  }

  /* If enabled, the sync offset leads every buffer. Passing it in on every
   * record rather than writing it here keeps the sync module out of the buffer
   * state machine; only a record that starts a fresh buffer consumes it. */
  if (shimmerStatus.sdSyncEnabled)
  {
    headPtr = ShimSdSync_myTimeDiffPtrGet();
    headLen = SYNC_PACKET_PAYLOAD_SIZE;
  }

  putResult = SdWrBuf_put(&sdWrBuf, headPtr, headLen, buf, len);

  if ((putResult == SDWRBUF_PUT_STARTED_FRESH) && (headLen > 0))
  {
    ShimSdSync_resetMyTimeDiff();
  }

  /* Whatever happened to the record, a buffer may have been closed by it - and
   * a refused record means the card is behind, which is when the write matters
   * most. Setting the task is idempotent. */
  if (SdWrBuf_numQueued(&sdWrBuf) > 0)
  {
    ShimTask_set(TASK_SDWRITE);
  }
}

void ShimSdDataFile_writeToCard(void)
{
#if USE_FATFS
  UINT bw;
#endif //USE_FATFS
  const uint8_t *writing_buf;
  uint16_t writing_buf_len;
  uint8_t bufsInWrite = 1;
  uint32_t splitTs;
  uint8_t splitAllowed = 1;
#if defined(SHIMMER3R)
  uint16_t partBytes = 0;
#endif

  __NOP();

  if (!SdWrBuf_peekWrite(&sdWrBuf, &writing_buf, &writing_buf_len))
  {
    return;
  }

#if defined(SHIMMER3R)
  /* Batch only well clear of the hourly split. The split is checked after the
   * write, so a batch spanning the threshold would put up to SD_WR_BATCH_BUFS
   * buffers of post-split records into the old file. Near the split, write a
   * buffer at a time as before, which overshoots by at most one buffer. */
  if ((SdWrBuf_numQueued(&sdWrBuf) > 1)
      && (((uint32_t) sensing.latestTs - (uint32_t) sdFileCrTs)
          < ((uint32_t) BIN_FILE_SPLIT_TIME_TICKS - SD_WR_BATCH_SPLIT_GUARD_TICKS)))
  {
    const uint8_t *bufPtr;
    uint16_t bufLen;
    uint16_t total = 0;
    uint8_t *basePtr = &sdWrBatch[0];

#if USE_FATFS
    basePtr += (uint32_t) f_size(&dataFile) & 3U;
#endif
    for (bufsInWrite = 0; (bufsInWrite < SD_WR_BATCH_BUFS)
         && SdWrBuf_peekQueued(&sdWrBuf, bufsInWrite, &bufPtr, &bufLen);
         bufsInWrite++)
    {
      memcpy(&basePtr[total], bufPtr, bufLen);
      total = (uint16_t) (total + bufLen);
    }
    writing_buf = basePtr;
    writing_buf_len = total;
  }
#endif

  sensing.inSdWr = 1;
  sensing.isSdOperating = 1;

#if USE_FATFS
  //dataFileInfo.fsize was not incrementing the file size.
  file_status = f_lseek(&dataFile, f_size(&dataFile));
  assert_param(file_status == FR_OK);
  file_status = f_write(&dataFile, writing_buf, writing_buf_len, &bw);
  assert_param(file_status == FR_OK);
#if defined(SHIMMER3R)
  /* A failed or short write releases only what reached the file: the buffers
   * it wrote in full, and the written head of one it ended inside, whose
   * unwritten tail stays queued so the next write continues the file exactly
   * where this one stopped. A write that moved nothing releases one buffer,
   * as the one-buffer path always did, so a flush on a dead card still ends. */
  if ((file_status != FR_OK) || (bw < writing_buf_len))
  {
    const uint8_t *bufPtr;
    uint16_t bufLen;
    uint32_t done = 0;
    uint8_t whole = 0;

    while ((whole < bufsInWrite) && SdWrBuf_peekQueued(&sdWrBuf, whole, &bufPtr, &bufLen)
        && ((done + bufLen) <= bw))
    {
      done += bufLen;
      whole++;
    }
    partBytes = (uint16_t) (bw - done);
    bufsInWrite = ((whole == 0U) && (partBytes == 0U)) ? 1U : whole;
    /* Whatever was left unwritten - a tail, or whole buffers when the write
     * stopped on a boundary - belongs to this file, ahead of everything after
     * it. No split until a write completes; the next one carries on. */
    splitAllowed = 0;
  }
#endif
#endif

  __NOP();
  __NOP();

  /* split file every hour upwards from 000 */
  splitTs = (uint32_t) sensing.latestTs;
#if defined(SHIMMER3R)
  /* Judge the hour by the newest record this write put in the file, not the
   * newest sample taken: the ring and buffers can hold a second or more of
   * older data during a stall, and splitting on the sample clock would end
   * the file that much past an hour of sampling. Records begin with their
   * 24-bit timestamp; take the upper bits from latestTs, which is at most a
   * few seconds newer. */
  if (splitAllowed && (writing_buf_len >= (uint16_t) (sensing.dataLen - 1U)))
  {
    const uint8_t *recPtr
        = &writing_buf[writing_buf_len - (uint16_t) (sensing.dataLen - 1U)];
    uint32_t ts24 = (uint32_t) recPtr[0] | ((uint32_t) recPtr[1] << 8)
        | ((uint32_t) recPtr[2] << 16);
    uint32_t full = (splitTs & 0xFF000000UL) | ts24;

    if (full > splitTs)
    {
      full -= 0x01000000UL;
    }
    splitTs = full;
  }
  else
  {
    /* Too short to hold a whole record - the retried tail of a short write -
     * so its last record's timestamp cannot be read, and falling back to the
     * sample clock could split with older buffers still queued. Leave the
     * decision to the next write that carries a whole record. */
    splitAllowed = 0;
  }
#endif
  /* Signed: on Shimmer3R splitTs is a record's own time, and a file's first
   * records can be older than sdFileCrTs: after an hourly split, and in a log
   * added to a running stream, they are the backlog sampled while the file was
   * being created. Unsigned, that negative age wrapped to "far over an hour"
   * and split every file as soon as it was opened. An hour of ticks fits an
   * int32_t many times over, and on Shimmer3 (splitTs = latestTs, never older)
   * this is the same test as before. */
  if (splitAllowed && ((int32_t) (splitTs - (uint32_t) sdFileCrTs) >= (int32_t) BIN_FILE_SPLIT_TIME_TICKS))
  {
    sdFileSyncTs = sdFileCrTs = RTC_get64();

    ShimSdDataFile_closeDataFile();
    ShimSdDataFile_openNewDataFile();
    ShimSdDataFile_writeSdHeaderToFile();

    sensing.newSdFileTsFlag = NEW_SD_FILE_TS_PENDING_UPDATE;
    ShimSdCompanion_onFileSplit(sdFileCrTs);
  }

  /* Sync file every minute */
  else if ((uint32_t) sensing.latestTs - (uint32_t) sdFileSyncTs >= (uint32_t) BIN_FILE_SYNC_TIME_TICKS)
  {
#if USE_FATFS
    file_status = f_sync(&dataFile);
    assert_param(file_status == FR_OK);
#endif
    sdFileSyncTs = RTC_get64();
    ShimSdCompanion_onSyncTick();
  }

  sensing.isSdOperating = 0;

  while (bufsInWrite--)
  {
    SdWrBuf_writeDone(&sdWrBuf);
  }
#if defined(SHIMMER3R)
  if (partBytes > 0U)
  {
    SdWrBuf_writePartial(&sdWrBuf, partBytes);
  }
#endif
  if (ShimSdDataFile_getNumberOfFullBuffers() > 0)
  {
    ShimTask_set(TASK_SDWRITE);
  }
#if defined(SHIMMER3R)
  /* A buffer is free again: resume a drain that ShimSens_saveData() paused
   * because every buffer was queued (DEV-1098). */
  recordRefused = 0;
  if (!PktRing_isEmpty(&sensing.ring))
  {
    ShimTask_set(TASK_SAVEDATA);
  }
#endif

#if USE_FATFS
  if (file_status != 0)
  {
    shimmerStatus.sdBadFile = 1;
  }
  else
  {
    shimmerStatus.sdBadFile = 0;
  }
#endif

  sensing.inSdWr = 0;
  sensing.inSdWrCnt = 0;
  //__enable_irq();
}

void ShimSdDataFile_writeAllBufsToSd(void)
{
  /* 'Package up' any data that is in the current SD sensing buffer. Does
   * nothing when every buffer is already queued - there is no open buffer
   * then, and queueing one anyway is what used to leave this loop unable to
   * reach zero. */
  SdWrBuf_queueCurrent(&sdWrBuf);

  /* Write all buffers with data to the SD card. Each pass releases exactly one
   * buffer, so this always terminates. */
  while (ShimSdDataFile_getNumberOfFullBuffers() > 0)
  {
    ShimSdDataFile_writeToCard();
  }
}

uint8_t ShimSdDataFile_getNumberOfFullBuffers(void)
{
  return SdWrBuf_numQueued(&sdWrBuf);
}

/* SdWrBuf_canAccept does not refuse an oversize record, because waiting on one
 * would never end. So prove here that a ring record (one slot less its header
 * byte) behind a sync head always fits one buffer. */
#if !defined(DATA_BUF_SIZE) || !defined(SYNC_PACKET_PAYLOAD_SIZE) || !defined(SD_WRITE_BUF_SIZE)
#error "the record size check below needs the packet ring, SD sync and write buffer sizes"
#elif ((DATA_BUF_SIZE - 1U) + SYNC_PACKET_PAYLOAD_SIZE) > SD_WRITE_BUF_SIZE
#error "a packet ring record plus its sync head must fit one SD write buffer"
#endif

uint8_t ShimSdDataFile_canAcceptRecord(uint16_t len)
{
#if defined(SHIMMER3R)
  if (!SdWrBuf_canAccept(&sdWrBuf, len))
  {
    recordRefused = 1;
    return 0;
  }
  return 1;
#else
  return SdWrBuf_canAccept(&sdWrBuf, len);
#endif
}

#if defined(SHIMMER3R)
uint8_t ShimSdDataFile_isRefusingRecords(void)
{
  return recordRefused;
}
#endif

uint16_t ShimSdDataFile_getBytesInCurrentSensingBuffer(void)
{
  return SdWrBuf_bytesInCurrent(&sdWrBuf);
}

void ShimSdDataFile_openNewDataFile(void)
{
  ShimSdDataFile_makeFileName(dataFileName);
#if USE_FATFS //USE_FATFS
  file_status = f_open(&dataFile, dataFileName, FA_WRITE | FA_CREATE_NEW);
  assert_param(file_status == FR_OK);
  f_stat(dataFileName, &dataFileInfo);
#endif
}

void ShimSdDataFile_writeSdHeaderToFile(void)
{
#if USE_FATFS
  UINT bw;
#endif

  uint8_t temp_sdHeadText[SD_HEAD_SIZE];
  ShimSdHead_sdHeadTextGet(temp_sdHeadText, 0, SD_HEAD_SIZE);

  /* Because the S3 uses it's RTC in counter mode and it doesn't feature a way
   * of setting the current counter value, S3 code uses an 8-byte RTC diff and
   * a 5 byte clock counter which are both stored to the SD header. Because S3R
   * has an RTC in-which we can set the time, there's no need to have a separate
   * RTC diff variable. Since the header only has space for 5 bytes initial
   * timestamp counter, we need to put the upper 3 bytes of the RTC time within
   * the RTC diff bytes. */

#if defined(SHIMMER3R)
  /* Set lower 5 bytes of RTC diff to be 0*/
  temp_sdHeadText[SDH_RTC_DIFF_7] = 0;
  temp_sdHeadText[SDH_RTC_DIFF_6] = 0;
  temp_sdHeadText[SDH_RTC_DIFF_5] = 0;
  temp_sdHeadText[SDH_RTC_DIFF_4] = 0;
  temp_sdHeadText[SDH_RTC_DIFF_3] = 0;
#endif

  /* Save initial timestamp to header (5 bytes, LSB order) */
  temp_sdHeadText[SDH_INITIAL_TIMESTAMP_0] = (sdFileSyncTs >> 0) & 0xff;
  temp_sdHeadText[SDH_INITIAL_TIMESTAMP_1] = (sdFileSyncTs >> 8) & 0xff;
  temp_sdHeadText[SDH_INITIAL_TIMESTAMP_2] = (sdFileSyncTs >> 16) & 0xff;
  temp_sdHeadText[SDH_INITIAL_TIMESTAMP_3] = (sdFileSyncTs >> 24) & 0xff;
  temp_sdHeadText[SDH_INITIAL_TIMESTAMP_4] = (sdFileSyncTs >> 32) & 0xff;

#if defined(SHIMMER3R)
  /* Save upper 3 bytes to RTC timestamp diff bytes (MSB order) */
  temp_sdHeadText[SDH_RTC_DIFF_2] = (sdFileSyncTs >> 40) & 0xff;
  temp_sdHeadText[SDH_RTC_DIFF_1] = (sdFileSyncTs >> 48) & 0xff;
  temp_sdHeadText[SDH_RTC_DIFF_0] = (sdFileSyncTs >> 56) & 0xff;
#endif

#if USE_FATFS //USE_FATFS
  file_status = f_write(&dataFile, temp_sdHeadText, SD_HEAD_SIZE, &bw);
#endif
}

void ShimSdDataFile_closeDataFile(void)
{
#if USE_FATFS
  file_status = f_sync(&dataFile);
  assert_param(file_status == FR_OK);
  file_status = f_close(&dataFile);
  assert_param(file_status == FR_OK);
  ShimSd_setFileTimestamp(dataFileName);
#endif
}

uint8_t ShimSdDataFile_isFileStatusOk(void)
{
  return file_status == FR_OK;
}

uint8_t *ShimSdDataFile_fileNamePtrGet(void)
{
  return &fileName[0];
}

#if USE_FATFS
const char *ShimSdDataFile_getDataFileName(void)
{
  return dataFileName;
}
#endif
