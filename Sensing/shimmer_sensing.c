/*
 * Copyright (c) 2016, Shimmer Research, Ltd.
 * All rights reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *
 *    * Redistributions of source code must retain the above copyright
 *      notice, this list of conditions and the following disclaimer.
 *    * Redistributions in binary form must reproduce the above
 *      copyright notice, this list of conditions and the following
 *      disclaimer in the documentation and/or other materials provided
 *      with the distribution.
 *    * Neither the name of Shimmer Research, Ltd. nor the names of its
 *      contributors may be used to endorse or promote products derived
 *      from this software without specific prior written permission.
 *    * You may not use or distribute this Software or any derivative works
 *      in any form for commercial purposes with the exception of commercial
 *      purposes when used in conjunction with Shimmer products purchased
 *      from Shimmer or their designated agent or with permission from
 *      Shimmer.
 *      Examples of commercial purposes would be running business
 *      operations, licensing, leasing, or selling the Software, or
 *      distributing the Software for use with commercial products.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * @author Weibo Pan
 * @date May, 2016
 */

#include "shimmer_sensing.h"

#include <stdlib.h>

#include "log_and_stream_externs.h"
#include "log_and_stream_includes.h"
#include "shimmer_autostop.h"
#include "shimmer_definitions.h"

#if defined(SHIMMER3)
#include "RN4X/RN4X.h"
#endif

SENSINGTypeDef sensing;
//static STATTypeDef * pStat;

#if defined(SHIMMER3R)
ADCTypeDef *sensing_adc;
I2C_TypeDef *sensing_i2c;
I2C_TypeDef *sensing_i2c_batt;
#endif

volatile uint8_t expectedCbFlags = 0;
volatile uint8_t currentCbFlags = 0;
#if defined(SHIMMER4_SDK)
uint32_t temp_cnt1, temp_cnt2, temp_cnt3, temp_cnt4;
#endif
//I2CBatteryTypeDef *sensing_i2c_batt;

static volatile Autostop_t autostop;

void ShimSens_init(void)
{
  memset((uint8_t *) &sensing, 0, sizeof(sensing));
  /* Not ShimSens_currentExperimentLengthReset(): that reads the RTC, which may
   * not be running yet. Every log start restarts the count anyway. */
  ShimAutostop_start(&autostop, 0);
  ShimSens_maxExperimentLengthSecsSet(0);
  PktRing_init(&sensing.ring, DATA_PACKET);
  ShimSens_resetCurrentCbFlags();
}

SENSINGTypeDef *ShimSens_getSensing(void)
{
  return &sensing;
}

void ShimSens_configureChannels(void)
{
  sensing.nbrMcuAdcChans = sensing.nbrI2cChans = sensing.nbrSpiChans = 0;
  sensing.ccLen = 0;
  sensing.ptr.ts = 1;
  sensing.dataLen = FIRST_CH_BYTE_IDX;

  if (ShimBrd_areMcuAdcsUsedForSensing())
  {
    ADC_configureChannels();
  }
  I2C_configureChannels();
  SPI_configureChannels();

#if defined(SHIMMER3)
  calculateClassicBtTxSampleSetBufferSize(
      sensing.dataLen, ShimConfig_getStoredConfig()->samplingRateTicks);
#endif

  expectedCbFlags = 0;
  if (sensing.nbrMcuAdcChans)
  {
    expectedCbFlags |= STAT_PERI_ADC;
  }
  if (sensing.nbrI2cChans)
  {
    expectedCbFlags |= STAT_PERI_I2C_SENS;
  }
  if (sensing.nbrSpiChans)
  {
    expectedCbFlags |= STAT_PERI_SPI_SENS;
  }
}

/* Check if the conditions are met to start logging to SD card.
 * Return 1 if conditions are met, 0 otherwise.
 *
 * Every start comes through here - the button, leaving the dock, a Bluetooth
 * command and a single-touch sync - so this is where configuration byte 232
 * turns logging off.
 */
uint8_t ShimSens_checkStartLoggingConditions(void)
{
  return !ShimConfig_isLoggingDisabled() && shimmerStatus.sdInserted
      && !shimmerStatus.sdBadFile && shimmerStatus.sdlogReady && !shimmerStatus.sdLogging
#if TEST_LOG_WITH_USB
      && !shimmerStatus.docked;
#else
      && !LogAndStream_isDockedOrUsbIn();
#endif
}

/* Whether a host's log start (START_LOGGING_COMMAND, START_SDBT_COMMAND) is
 * refused, with a NACK for a host that opted in with SET_FEATURE /
 * FEATURE_LOG_START_NACK: no log is running and
 * ShimSens_checkStartLoggingConditions() will not start one (logging off in
 * byte 232, no SD card, a bad file, the card not ready, docked or on USB).
 * Firmware before DEV-1431 ACKed such a start and did nothing, START_SDBT then
 * streaming alone, so a host could not tell; a host that has not opted in still
 * gets that. A start sent while a log is already running is not refused:
 * START_SDBT then adds the stream to it. Return 1 to refuse, 0 otherwise.
 */
uint8_t ShimSens_isLogStartRefused(void)
{
  return !shimmerStatus.sdLogging && !ShimSens_checkStartLoggingConditions();
}

/* Check if the conditions are met to start streaming to BT.
 * Return 1 if conditions are met, 0 otherwise.
 */
uint8_t ShimSens_checkStartStreamingConditions(void)
{
  return shimmerStatus.btConnected && shimmerStatus.btstreamReady
      && !shimmerStatus.btStreaming;
}

/* Check if the conditions are met to stop logging to SD card.
 * Return 1 if conditions are met, 0 otherwise.
 */
uint8_t ShimSens_shouldStopLogging(void)
{
  return (!shimmerStatus.sdlogReady || shimmerStatus.sdlogCmd == SD_LOG_CMD_STATE_STOP);
}

/* Check if the conditions are met to stop streaming to BT.
 * Return 1 if conditions are met, 0 otherwise.
 */
uint8_t ShimSens_shouldStopStreaming(void)
{
  return (!shimmerStatus.btstreamReady
      || (shimmerStatus.btstreamCmd == BT_STREAM_CMD_STATE_STOP));
}

/* Starts an SD log: its auto-stop, the logging flags, its data file and, when
 * enabled, SD sync. */
static void ShimSens_startSdLog(void)
{
  /* Auto-stop first: the blink-timer interrupt checks it as soon as sdLogging
   * is set, so it must not find it half set up */
  ShimSens_maxExperimentLengthSecsSet(ShimConfig_experimentLengthMaxInMinutesGet());
  ShimSens_currentExperimentLengthReset();

  shimmerStatus.sdLogging = 1;
  sensing.isFileCreated = 0;
  sensing.newSdFileTsFlag = NEW_SD_FILE_TS_PENDING_UPDATE;
  shimmerStatus.sdlogCmd = SD_LOG_CMD_STATE_IDLE;

  gConfigBytes *configBytesPtr = ShimConfig_getStoredConfig();

#if TEST_LOG_WITH_USB && defined(SHIMMER3R)
  /* A log started while a stream is already running skips the hand-over
   * in ShimSens_startSensing(), which only runs when a sensing session begins.
   * Take the card from USB here too, so fileInit() never works on FatFs's
   * pre-USB view. */
  if (shimmerStatus.usbPluggedIn && (shimmerStatus.sdOwner != SD_OWNER_MCU))
  {
    USB_deinit();
    Board_sd2Mcu();
  }
#endif

  ShimSdDataFile_fileInit();

  if (shimmerStatus.sdSyncEnabled)
  {
    ShimSdSync_start(configBytesPtr->masterEnable,
        ShimConfig_experimentLengthEstimatedInSecGet());
  }
}

void ShimSens_startSensing(void)
{
  shimmerStatus.configuring = 1;

  uint8_t sdLogPendingStart = (shimmerStatus.sdlogCmd == SD_LOG_CMD_STATE_START)
      && ShimSens_checkStartLoggingConditions();
  uint8_t streamPendingStart = (shimmerStatus.btstreamCmd == BT_STREAM_CMD_STATE_START)
      && ShimSens_checkStartStreamingConditions();
  uint8_t sdLogStarted = 0;

  if ((sdLogPendingStart || streamPendingStart) && !shimmerStatus.sensing)
  {
    shimmerStatus.sensing = 1;
    ShimSens_resetPacketBuffAll();
    ShimSens_configureChannels();
    ShimBt_txCountersReset();
    if (ShimSens_getNumEnabledChannels() == 0)
    {
      shimmerStatus.configuring = 0;
      shimmerStatus.sensing = 0;
      return;
    }

#if defined(SHIMMER3R)
    Board_enableSensingPower(SENSE_PWR_SENSING, 1);
#endif

    if (ShimConfig_isExpansionBoardPwrEnabled())
    {
      Board_setExpansionBrdPower(1);
    }

    uint16_t samplingRateTicks = ShimConfig_getStoredConfig()->samplingRateTicks;
    sensing.freq = ShimConfig_getShimmerSamplingFreq();
    if (sensing.freq > 4096.0)
    { //Please don't go too fast, Thx, Best Regards.
      shimmerStatus.configuring = 0;
      shimmerStatus.sensing = 0;
      return;
    }
    sensing.clkInterval4096 = (uint16_t) 4096
        / sensing.freq; //216000000 = 8192*26367 or 108000000 = 4096*26367
    sensing.clkInterval16k = samplingRateTicks / 2;

    /* Give a gather ~100 ms before the fail-safe decides it is never coming
     * back. That has to be a duration rather than a sample count: the thing
     * being waited on is an SD write, and on Shimmer3 - one 512-byte write
     * buffer, SPI card - a single f_write can run for tens of milliseconds
     * during the card's own garbage collection. Held as a period count so the
     * tick path needs neither an RTC read nor a 32-bit subtraction.
     * Never below 2, so a very slow sample rate still has a fail-safe. */
    uint16_t stallLimitPeriods = 2U;
    if (samplingRateTicks > 0U)
    {
      stallLimitPeriods = (uint16_t) (TIMEOUT_100_MS / samplingRateTicks);
      if (stallLimitPeriods < 2U)
      {
        stallLimitPeriods = 2U;
      }
    }
    sensing.ring.stallLimitPeriods = stallLimitPeriods;

    if (shimmerStatus.docked)
    {
      DockUart_deinit();
    }
#if defined(SHIMMER3R)
    /* If USB-C is plugged in, the USB device stack (MSC+CDC) may currently
     * own the SD card. Tear it down before starting sensing so the MCU has
     * exclusive access to the SD card for logging, and so the USB peripheral
     * stops issuing SD commands. Mirrors the DockUart_deinit behaviour above. */
    if (shimmerStatus.usbPluggedIn)
    {
      USB_deinit();
#if TEST_LOG_WITH_USB
      /* The host may have written the card through MSC, so drop FatFs's
       * cached view: power-cycle, re-init and remount, as an undock does.
       * Done before the sample timer starts, so it costs no samples. */
      if (sdLogPendingStart)
      {
        Board_sd2Mcu();
      }
#endif
    }
#endif

    /* Open the log's file before sampling starts (DEV-1098). Nothing drains
     * the packet ring while the file opens, and opening can take seconds:
     * numbering the session reads every session folder in the trial, and
     * making its folder reads the FAT upward from FatFs's free-cluster hint,
     * which a host's write over USB can leave low (SD_CARD_FORMAT §7.1). With
     * the timer already running, a slow open overflowed the ring and the log
     * lost a run of samples about 1 s in. Opened first, a slow open only
     * delays the first sample. */
    if (sdLogPendingStart)
    {
      ShimSens_startSdLog();
      sdLogStarted = 1;
    }

    ShimSens_stepInit();

    if (sensing.nbrMcuAdcChans && ShimBrd_areMcuAdcsUsedForSensing())
    {
      ADC_startSensing();
    }
    I2C_startSensing();
    SPI_startSensing();
    /* The sound level's capture, before the first sample (DEV-1413) */
    ShimAudio_onSensingStart();

#if defined(SHIMMER3)
    SampleTimerStart();
#else
    RTC_wakeUpSet(samplingRateTicks);
#endif
  }

  /* A log added to a sensing session that is already running, such as a
   * stream, still opens its file with the timer running: the ring holds the
   * samples taken meanwhile, and a slow open can still overflow it. */
  if (sdLogPendingStart && !sdLogStarted)
  {
    ShimSens_startSdLog();
  }
  //If the conditions are met, start streaming to BT.
  if (streamPendingStart)
  {
    shimmerStatus.btStreaming = 1;
    shimmerStatus.btstreamCmd = BT_STREAM_CMD_STATE_IDLE;
  }

  shimmerStatus.configuring = 0;
}

#if defined(SHIMMER3R) && USE_SD
static void ShimSens_flushRingToSd(void);
#endif

void ShimSens_stopSensing(uint8_t enableDockUartIfDocked)
{
  /* If not sensing, do nothing */
  if (!shimmerStatus.sensing)
  {
    return;
  }

  /* If stop logging has been activated, stop that activity first. */
  if (shimmerStatus.sdLogging && ShimSens_shouldStopLogging())
  {
#if defined(SHIMMER3R) && USE_SD
    ShimSens_flushRingToSd();
#endif
    shimmerStatus.sdLogging = 0;
    shimmerStatus.sdlogCmd = SD_LOG_CMD_STATE_IDLE;

    /* Save any outstanding to SD card before stop logging. */
#if defined(SHIMMER3)
    if (!shimmerStatus.docked)
    {
      ShimSdDataFile_writeAllBufsToSd();
    }
#else
    ShimSdDataFile_writeAllBufsToSd();
#endif

    ShimTask_clear(TASK_SDWRITE);

    ShimSdDataFile_close();
#if defined(SHIMMER3)
    _delay_cycles(240000); //10ms @ 24MHz
#elif defined(SHIMMER3R)
    HAL_Delay(10); //10ms
#endif

    if (shimmerStatus.sdSyncEnabled)
    {
      ShimSdSync_stop();
    }

    ShimSens_currentExperimentLengthReset();
  }

  if (shimmerStatus.btStreaming && ShimSens_shouldStopStreaming())
  {
    shimmerStatus.btStreaming = 0;
    shimmerStatus.btstreamCmd = BT_STREAM_CMD_STATE_IDLE;
  }

  /* Both logging and streaming have been stopped, so we can stop sensing. */
  if (!shimmerStatus.sdLogging && !shimmerStatus.btStreaming)
  {
    //Set configuring flag for LED indication
    shimmerStatus.configuring = 1;

    shimmerStatus.sensing = 0;
    ShimSens_stopPeripherals();
    sensing.newSdFileTsFlag = NEW_SD_FILE_TS_IDLE;
    sensing.firstTsForSdFile = 0;
    sensing.startTs = 0;
    sensing.latestTs = 0;
    sensing.skippingPacketsFlag = 0;
    ShimSens_resetPacketBuffAll();

    /* A clock set that arrived during the session takes effect now, with the
     * sample timer stopped and any log file closed (DEV-1539). */
    ShimRtc_applyDeferredRwc();

#if defined(SHIMMER3R) && !TEST_LOG_WITH_USB
    /* Bring back only the SD card owner's link - USB-C or the dock UART -
     * as LogAndStream_setupDock() keeps it, not every link still connected
     * (DEV-1650). enableDockUartIfDocked is the caller's single "restore
     * external interfaces" request. */
    if (enableDockUartIfDocked)
    {
      LogAndStream_restoreOwnerComms();
    }
#else
    if (enableDockUartIfDocked && shimmerStatus.docked)
    {
      DockUart_init();
    }
#endif
#if defined(SHIMMER3R) && TEST_LOG_WITH_USB
    /* Bench build: a log on USB-C moved the card to the MCU, so the owner is
     * not USB any more; bring USB back as before and hand it the card. */
    /* Mirror of the MX_USBX_Device_DeInit() call in ShimSens_startSensing():
     * if USB-C is still plugged in when sensing stops, bring the USB device
     * stack (MSC + CDC) back up so the host can see the SD card again.
     * Guarded with USBX_IsInitialised() to avoid a double-init, and only
     * attempted when the SD peripheral initialised successfully (MSC needs
     * a working SD backend — matches the check in LogAndStream_assignSdToUsb).
     * Reuses the enableDockUartIfDocked flag as a single "restore external
     * interfaces" request from the caller. */
    if (enableDockUartIfDocked && shimmerStatus.usbPluggedIn && shimmerStatus.sdPeripheralInit)
    {
      USB_init();
      shimmerStatus.sdOwner = SD_OWNER_USB;
    }
#endif

    ShimSens_stopSensingWrapup();

    /* With TEST_LOG_WITH_USB the host may own the card again by now: never
     * write it from here while USB-C is in. */
    if (LogAndStream_isSdInfoSyncDelayed() && !shimmerStatus.docked
        && !(TEST_LOG_WITH_USB && shimmerStatus.usbPluggedIn)
        && LogAndStream_checkSdInSlot())
    {
      LogAndStream_syncConfigAndCalibOnSd();
    }
    ShimTask_clear(TASK_GATHER_DATA);
    /* The drain task goes with it. Benign either way - the ring was reset
     * above, so a leftover TASK_SAVEDATA would find nothing to drain and the
     * sdLogging and btStreaming guards inside the loop would refuse to write
     * regardless - but leaving a sensing task queued after sensing has stopped
     * is the kind of loose end that becomes a real one later. This is the
     * symmetric half of the change above, where a completion now only sets
     * TASK_SAVEDATA for a packet the ring actually accepted. */
    ShimTask_clear(TASK_SAVEDATA);
    shimmerStatus.configuring = 0;
  }
}

void ShimSens_stopPeripherals(void)
{
#if defined(SHIMMER3)
  SampleTimerStop();
#elif defined(SHIMMER4_SDK)
  S4_RTC_WakeUpSetSlow();
#elif defined(SHIMMER3R)
  RTC_wakeUpOff();
#endif

  if (sensing.nbrMcuAdcChans && ShimBrd_areMcuAdcsUsedForSensing())
  {
    ADC_stopSensing();
  }
  if (sensing.nbrI2cChans)
  {
    I2C_stopSensing();
  }
  if (sensing.nbrSpiChans)
  {
    SPI_stopSensing();
  }
  ShimAudio_onSensingStop();

#if defined(SHIMMER3R)
  Board_enableSensingPower(SENSE_PWR_SENSING, 0);
#endif

  if (ShimConfig_isExpansionBoardPwrEnabled())
  { //EXT_RESET_N
    Board_setExpansionBrdPower(0);
  }
}

//Can be overwritten by main application
__attribute__((weak)) void ShimSens_stopSensingWrapup(void)
{
  __NOP();
}

void ShimSens_gatherData(void)
{
  if (!PktRing_gatherMayProceed(&sensing.ring))
  {
    /* Queued for a packet that no longer exists - the fail-safe released it,
     * or sensing stopped. Polling now would fill a slot nothing has stamped. */
    return;
  }

  if (sensing.nbrMcuAdcChans && ShimBrd_areMcuAdcsUsedForSensing())
  {
    ADC_gatherDataStart();
  }
  if (sensing.nbrI2cChans)
  {
    I2C_pollSensors();
  }
  if (sensing.nbrSpiChans)
  {
    SPI_pollSensors();
  }

#if defined(SHIMMER4_SDK)
  //HAL_Delay(500);
  saveData();
#endif
}

void ShimSens_resetCurrentCbFlags(void)
{
  currentCbFlags = 0;
}

void ShimSens_saveTimestampToPacket(void)
{
  uint32_t rtc32;

  if (sensing.newSdFileTsFlag == NEW_SD_FILE_TS_PENDING_UPDATE)
  {
    sensing.firstTsForSdFile = RTC_get64();
    sensing.newSdFileTsFlag = NEW_SD_FILE_TS_UPDATED;
    rtc32 = (uint32_t) sensing.firstTsForSdFile;
  }
  else
  {
    rtc32 = RTC_get32();
  }

  PACKETBufferTypeDef *packetBuf = ShimSens_getPacketBuffAtWrIdx();

  /* Save overall start time for session to use for skipping initial samples */
  if (sensing.startTs == 0)
  {
    sensing.startTs = rtc32;
  }

  /* store 32-bit timestamp (assumes 32-bit aligned, single-core 32-bit MCU) */
  sensing.latestTs = rtc32;
  packetBuf->timestampTicks = rtc32;

  /* store lowest 3 bytes (little-endian) */
  packetBuf->dataBuf[sensing.ptr.ts + 0] = (uint8_t) (rtc32 >> 0);
  packetBuf->dataBuf[sensing.ptr.ts + 1] = (uint8_t) (rtc32 >> 8);
  packetBuf->dataBuf[sensing.ptr.ts + 2] = (uint8_t) (rtc32 >> 16);
}

/* Queues the ring's drain from the sampling interrupts. On Shimmer3R, not
 * while the SD buffers are refusing records: the drain could only stop at once
 * (ShimSens_saveData's back-pressure), and TASK_SAVEDATA outranks
 * TASK_SDWRITE. Queued on every sample, it was the task taken on every pass of
 * the main loop once a pass outlasted a sample period, so the write that frees
 * a buffer never ran and nothing recovered (DEV-99). The writer queues the
 * drain again as each buffer is freed. */
static void ShimSens_queueSaveData(void)
{
#if defined(SHIMMER3R) && USE_SD
  if (shimmerStatus.sdLogging && ShimSdDataFile_isRefusingRecords())
  {
    return;
  }
#endif
  ShimTask_set(TASK_SAVEDATA);
}

uint8_t ShimSens_sampleTimerTriggered(void)
{
  switch (PktRing_onTick(&sensing.ring))
  {
    case PKT_TICK_FULL:
      //Fail-safe - if any packets are complete and haven't been saved.
      ShimSens_queueSaveData();
      return 1; //Wake MCU
    case PKT_TICK_START:
      /* If packet isn't currently underway, start a new one.
       *
       * Stamp before marking it in progress. On Shimmer3R this runs in the RTC
       * wake-up interrupt at priority 1 while every GPDMA/I2C/SPI/ADC IRQ is
       * priority 0, so a completion left over from a released packet can
       * preempt these two writes. Arriving first it finds the slot idle and is
       * dropped; arriving after, the stamp it closes is already in place. */
      ShimSens_saveTimestampToPacket();
      ShimSens_resetCurrentCbFlags();
      PktRing_markInProgress(&sensing.ring);
      return platform_gatherData();
    default:
      /* Busy, stalled or nothing to do - this sample is skipped. */
      return 0;
  }
}

void ShimSens_stepInit(void)
{
#if defined(SHIMMER3R)
  if (ShimBrd_areMcuAdcsUsedForSensing())
  {
    ADC_gatherDataCb(ShimSens_adcCompleteCb);
  }
  I2cSens_gatherDataCb(ShimSens_i2cCompleteCb);
  SPI_gatherDataCb(ShimSens_spiCompleteCb);
#elif defined(SHIMMER4_SDK)
  ADC_gatherDataCb(ShimSens_step2Start);
  //I2C_gatherDataInit(ShimSens_step3Start);
  //I2C2_gatherDataInit(ShimSens_step4Start);
  I2cSens_gatherDataCb(ShimSens_step3Start);
  I2cBatt_gatherDataCb(ShimSens_step4Start);
  SPI_gatherDataCb(ShimSens_step5Start);
  temp_cnt1 = temp_cnt2 = temp_cnt3 = temp_cnt4 = 0;
#endif
}

void ShimSens_adcCompleteCb(void)
{
  ShimSens_stageCompleteCb(STAT_PERI_ADC);
}

void ShimSens_i2cCompleteCb(void)
{
  ShimSens_stageCompleteCb(STAT_PERI_I2C_SENS);
}

void ShimSens_spiCompleteCb(void)
{
  ShimSens_stageCompleteCb(STAT_PERI_SPI_SENS);
}

void ShimSens_stageCompleteCb(uint8_t stage)
{
  currentCbFlags |= stage;
  if (currentCbFlags == expectedCbFlags)
  {
    ShimSens_resetCurrentCbFlags();

    //TODO
    /*
        if (shimmerStatus.sdLogging && shimmerStatus.sdlogReady)
        {
          if (sensing.firstTsFlag == FIRST_TIMESTAMP_UPDATED)
          {
            sensing.firstTsFlag = FIRST_TIMESTAMP_SAVED;
            Timestamp0ToFirstFile();
          }
        }
    */

    if (PktRing_onComplete(&sensing.ring))
    {
      ShimSens_queueSaveData();
    }
  }
}

#if defined(SHIMMER4_SDK)
void ShimSens_step1Start(void)
{
  PeriStat_Set(STAT_PERI_ADC | STAT_PERI_I2C_SENS | STAT_PERI_I2C_BATT | STAT_PERI_SPI_SENS);
  ShimSens_gatherData();
  ADC_gatherDataStart();
  if (temp_cnt2 == 1000)
  {
    __NOP();
    __NOP();
    __NOP();
  }
}

void ShimSens_step2Start(void)
{
  PeriStat_Clr(STAT_PERI_ADC);
  temp_cnt2++;
  //I2C_gatherDataStart();
  I2cSens_gatherDataStart();
}

void ShimSens_step3Start(void)
{
  PeriStat_Clr(STAT_PERI_I2C_SENS);
  temp_cnt3++;
  I2cBatt_gatherDataStart();
}

void ShimSens_step4Start(void)
{
  PeriStat_Clr(STAT_PERI_I2C_BATT);
  //SPI_gatherDataStart();
  ShimSens_step5Start();
}

void ShimSens_step5Start(void)
{
  PeriStat_Clr(STAT_PERI_SPI_SENS);
  temp_cnt4++;
  //ShimSens_streamData();
  ShimSens_stepDone();
}
#endif
void ShimSens_stepDone(void)
{
#if defined(SHIMMER3R)

#endif
}

#if defined(SHIMMER4_SDK)
//void ShimSens_step1End(void){ShimSens_step2Start();}
//void ShimSens_step2End(void){ShimSens_step3Start();}
//void ShimSens_step3End(void){ShimSens_step4Start();}
//void ShimSens_step4End(void){ShimSens_step5Start();}
//void ShimSens_step5End(void){ShimSens_step6Start();}
//void ShimSens_step6End(void){}
#endif

/* Where one drained packet goes: the SD buffers when toSd, and the Bluetooth
 * stream if it is running. Packets inside the TICKS_TO_SKIP window at the
 * start of sensing go nowhere. */
static void ShimSens_routePacket(PACKETBufferTypeDef *slotPtr, uint8_t toSd)
{
  uint8_t *dataBufferPtr = &slotPtr->dataBuf[0];

#if TICKS_TO_SKIP
  if (!sensing.skippingPacketsFlag
      && ((slotPtr->timestampTicks - sensing.startTs) < TICKS_TO_SKIP))
  {
    return;
  }
#endif //TICKS_TO_SKIP
  sensing.skippingPacketsFlag = 1;
#if USE_SD
  if (toSd)
  {
    PeriStat_Set(STAT_PERI_SDMMC);
    ShimSdDataFile_writeToBuff(&dataBufferPtr[PACKET_TIMESTAMP_IDX], sensing.dataLen - 1);
    PeriStat_Clr(STAT_PERI_SDMMC);
  }
#else
  (void) toSd;
#endif
#if USE_BT
  if (shimmerStatus.btStreaming && !ShimSens_shouldStopStreaming())
  {
    COMMS_CRC_MODE crcMode = ShimBt_getCrcMode();
    if (crcMode != CRC_OFF)
    {
      calculateCrcAndInsert(crcMode, &dataBufferPtr[PACKET_HEADER_IDX], sensing.dataLen);
    }
    if (ShimBt_writeToTxBufAndSend(&dataBufferPtr[PACKET_HEADER_IDX],
            sensing.dataLen + crcMode, SENSOR_DATA))
    {
      /* Refused - the radio holding RTS, the queue full or a reply held - so
       * this sample is gone from the stream (it is still in the log). */
      ShimBt_txCountRefused();
#if defined(SHIMMER3R)
      btTxSensorDataDropped++;
#endif
    }
    else
    {
      ShimBt_txCountAccepted();
    }
  }
#endif
}

/* Moves completed packets from the ring to the SD buffers and the stream.
 * holdWhenSdFull: stop at the first record the SD buffers would refuse and
 * leave it, and everything after it, in the ring. Returns 1 if any packet
 * moved. */
static uint8_t ShimSens_drainRing(uint8_t holdWhenSdFull)
{
  /* Snapshot the count so this run is bounded: a completion landing while the
   * loop is running queues TASK_SAVEDATA again. */
  uint16_t budget = PktRing_count(&sensing.ring);
  PACKETBufferTypeDef *slotPtr;
  uint8_t moved = 0U;

  while (budget--)
  {
#if USE_SD
    if (holdWhenSdFull && shimmerStatus.sdLogging
        && !ShimSdDataFile_canAcceptRecord(sensing.dataLen - 1))
    {
      break;
    }
#else
    (void) holdWhenSdFull;
#endif
    if (!PktRing_drainNext(&sensing.ring, &slotPtr))
    {
      break;
    }
    ShimSens_routePacket(slotPtr, shimmerStatus.sdLogging && !ShimSens_shouldStopLogging());

    /* Data packet has moved off dataBuf, device is free to start new packet */
    PktRing_drainDone(&sensing.ring);
    moved = 1U;
  }
  return moved;
}

void ShimSens_saveData(void)
{
#if defined(SHIMMER3R) && USE_SD
  /* Back-pressure: when the SD buffers would refuse this record, leave the
   * packets in the ring - deep enough on Shimmer3R to wait out a write-busy
   * card - rather than lose it. TASK_SDWRITE re-queues this task as each
   * buffer is released. No re-queue here: TASK_SAVEDATA outranks
   * TASK_SDWRITE, so it would starve the write it is waiting for. */
  (void) ShimSens_drainRing(1U);
#else
  (void) ShimSens_drainRing(0U);
#endif
}

uint8_t ShimSens_saveDataWhileSdBusy(void)
{
  /* Called from inside TASK_SDWRITE's wait on the card, so the write in
   * progress holds the oldest queued buffer; records go only into the others.
   * Always with back-pressure, on both platforms: a record the buffers would
   * refuse stays in the ring for TASK_SAVEDATA, which runs once the write is
   * over and has freed a buffer. Handed to the buffers instead it would be
   * dropped there. */
  return ShimSens_drainRing(1U);
}

#if defined(SHIMMER3R) && USE_SD
/* At a log stop, write out what the ring holds before the file is closed. On
 * Shimmer3R the ring can hold up to ~1 s of packets waiting on a busy card
 * (DEV-1098), and discarding them would cut that off the end of every log
 * stopped during a stall. Bounded by the count on entry: sampling is still
 * running, and packets taken after the stop are not part of the log. Each
 * pass either stores a record or writes a buffer out, and a write always
 * releases one, so this terminates even on a failing card. */
static void ShimSens_flushRingToSd(void)
{
  /* Bounded by ring position, not by a packet count: PktRing_drainNext() can
   * step over several incomplete slots in one call, so a count taken on entry
   * would let a packet completed after the stop began be drained into the log.
   * Only slots inside the window [rdIdx, wrIdx) seen on entry are flushed. */
  const uint16_t startIdx = sensing.ring.rdIdx;
  const uint16_t window = (uint16_t) (sensing.ring.wrIdx - startIdx);
  PACKETBufferTypeDef *slotPtr;

  while (((uint16_t) (sensing.ring.rdIdx - startIdx) < window)
      && PktRing_drainNext(&sensing.ring, &slotPtr))
  {
    if ((uint16_t) (sensing.ring.rdIdx - startIdx) >= window)
    {
      break; /* skipped past the window: this packet came after the stop */
    }
    while (!ShimSdDataFile_canAcceptRecord(sensing.dataLen - 1))
    {
      ShimSdDataFile_writeToCard();
    }
    ShimSens_routePacket(slotPtr, 1);
    PktRing_drainDone(&sensing.ring);
  }
}
#endif

uint8_t ShimSens_getNumEnabledChannels(void)
{
  return sensing.nbrMcuAdcChans + sensing.nbrI2cChans + sensing.nbrSpiChans;
}

/* Returns 1 if a start was queued, in which case the in-stream status goes to
 * the host once logging has started */
uint8_t ShimSens_startLoggingIfUndockStartEnabled(void)
{
  if (ShimConfig_doesUndockStartLogging() && ShimSens_checkStartLoggingConditions())
  {
    ShimTask_setStartLoggingIfReady();
    return 1;
  }
  return 0;
}

/* Called by the blink-timer interrupt once a second. It measures the RTC time
 * since the previous call rather than counting calls (DEV-1417): see
 * shimmer_autostop.h. */
uint8_t ShimSens_checkAutostopLoggingCondition(void)
{
  if (shimmerStatus.sdLogging && autostop.limitSecs
      && ShimAutostop_check(&autostop, RTC_get32()))
  {
    /* Count afresh, so the checks that come before logging has actually
     * stopped do not trigger it again */
    ShimSens_currentExperimentLengthReset();
    return 1; //Trigger auto-stop
  }
  return 0; //No action
}

void ShimSens_currentExperimentLengthReset(void)
{
  ShimAutostop_start(&autostop, RTC_get32());
}

void ShimSens_maxExperimentLengthSecsSet(uint16_t maxExpLenMins)
{
  ShimAutostop_setLimitMins(&autostop, maxExpLenMins);
}

uint8_t *ShimSens_getDataBuffAtWrIdx(void)
{
  return &PktRing_wrSlot(&sensing.ring)->dataBuf[0];
}

uint8_t *ShimSens_getDataBuffAtPrevWrIdx(void)
{
  return &PktRing_prevWrSlot(&sensing.ring)->dataBuf[0];
}

PACKETBufferTypeDef *ShimSens_getPacketBuffAtWrIdx(void)
{
  return PktRing_wrSlot(&sensing.ring);
}

void ShimSens_resetPacketBuffAll(void)
{
  PktRing_reset(&sensing.ring);
}

__weak void ADC_gatherDataStart(void)
{
  __NOP();
}
