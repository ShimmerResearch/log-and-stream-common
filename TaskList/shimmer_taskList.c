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

#include "shimmer_taskList.h"
#include "hal_FactoryTest.h"
#include "log_and_stream_externs.h"
#include "log_and_stream_includes.h"

#if defined(SHIMMER3)
#include "msp430.h"
#elif defined(SHIMMER3R)
#include "FwUpdate/shimmer_fwu_session.h"
#include "gpio.h"
#include "ux_device_cdc_acm.h"
#endif

/* Masks interrupts around the empty check in ShimTask_NORM_manage(), so the
 * check and the sleep that follows it are one step (DEV-1222). Unmasking after
 * the sleep is unconditional because the main loop runs with interrupts on.
 *
 * TASK_IRQ_SAVE() and TASK_IRQ_RESTORE() bracket each read-modify-write of
 * taskList (DEV-1233). Main and interrupts at several priorities set and clear
 * tasks, and on Cortex-M the update is a load, a modify and a store: a task
 * that an interrupt set in between would be overwritten by the stale copy. The
 * previous mask state is put back rather than unmasked, as callers may be ISRs
 * or already masked. They are one pair per scope, as SAVE declares the saved
 * state. MSP430 needs neither: cl430 updates each 16-bit half of taskList with
 * one OR.W or AND.W on memory, from -O0 to -O4, and interrupts are taken
 * between instructions. */
#if defined(__MSP430__)
#define TASK_IRQ_DISABLE() __disable_interrupt()
#define TASK_IRQ_ENABLE()  __enable_interrupt()
#define TASK_IRQ_SAVE()
#define TASK_IRQ_RESTORE()
#elif defined(__arm__) || defined(__ARM_ARCH)
#define TASK_IRQ_DISABLE() __disable_irq()
#define TASK_IRQ_ENABLE()  __enable_irq()
#define TASK_IRQ_SAVE()                            \
  uint32_t const taskIrqPrimask = __get_PRIMASK(); \
  __disable_irq()
#define TASK_IRQ_RESTORE() __set_PRIMASK(taskIrqPrimask)
#elif defined(SHIMMER_HOST_TEST)
/* Host builds have no interrupts to mask */
#define TASK_IRQ_DISABLE()
#define TASK_IRQ_ENABLE()
#define TASK_IRQ_SAVE()
#define TASK_IRQ_RESTORE()
#else
#error "TASK_IRQ_DISABLE/ENABLE/SAVE/RESTORE need an implementation for this MCU"
#endif

static volatile uint32_t taskList = 0;
static volatile TaskId_t executingTask = TASK_NONE;

#if TEST_TASK_MONITOR
/* new state for task watchdog */
static volatile uint32_t execStartTick = 0;
#endif //TEST_TASK_MONITOR

void ShimTask_NORM_init(void)
{
  taskList = 0;
  executingTask = TASK_NONE;
#if TEST_TASK_MONITOR
  execStartTick = 0;
#endif
}

void ShimTask_NORM_manage(void)
{
  /* The empty check and the sleep must not be split by an interrupt. One that
   * queued a task in between would find the CPU still awake, so its wake-up
   * would do nothing and the part would sleep with the task pending until some
   * unrelated interrupt. So the check is made with interrupts masked, and the
   * platform enters sleep with them still masked: on MSP430 LPM3 | GIE unmasks
   * and sleeps in one instruction; on Cortex-M WFI wakes on an interrupt that
   * is pending while masked. The scan below stays unmasked, as before, so as
   * not to add interrupt latency; a scan that finds nothing because an
   * interrupt cleared the task just comes round to the check again. */
  TASK_IRQ_DISABLE();
  if (taskList == 0U)
  {
    platform_sleepWhenNoTask();
  }
  TASK_IRQ_ENABLE();

  executingTask = ShimTask_popNext();
  if (executingTask != TASK_NONE)
  {
#if TEST_TASK_MONITOR
    /* mark start of task execution for watchdog */
    ShimTask_executionStart();
#endif //TEST_TASK_MONITOR

    switch (executingTask)
    {
      case TASK_SETUP_DOCK:
        LogAndStream_checkSetupDockUnDock();
        break;
      case TASK_DOCK_PROCESS_CMD:
        ShimDock_processCmd();
        break;
      case TASK_DOCK_RESPOND:
        ShimDock_sendRsp();
        break;
      case TASK_BT_PROCESS_CMD:
        ShimBt_processCmd();
        break;
#if defined(SHIMMER3R)
      case TASK_USB_PROCESS_CMD:
        USBX_CDC_ACM_Receive_To_RxBuf();
        break;
#endif
      case TASK_BT_RESPOND:
        ShimBt_sendRsp();
        break;
      case TASK_RCCENTERR1:
        /* SD Sync - Center */
        ShimSdSync_centerR1();
        break;
      case TASK_RCNODER10:
        /* SD Sync - Node */
        ShimSdSync_nodeR10();
        break;
      case TASK_GATHER_DATA:
        ShimSens_gatherData();
        break;
#if defined(SHIMMER3R)
      case TASK_AUDIO_LEVEL:
        ShimAudio_levelProcess();
        break;
      case TASK_SD_SYNC_TICK:
        ShimSdSync_handleSyncTimerTriggers(RTC_takeSdSyncTicks());
        break;
#endif
#if defined(SHIMMER3)
      case TASK_SAMPLE_MPU9150_MAG:
        MPU9150_startMagMeasurement();
        break;
      case TASK_SAMPLE_BMPX80_PRESS:
        BMPX80_startMeasurement();
        break;
#endif
      case TASK_SAVEDATA:
        ShimSens_saveData();
        break;
      case TASK_STARTSENSING:
        ShimSens_startSensing();
        ShimBt_instreamStatusRespSendIfNotBtCmd();
        break;
      case TASK_STOPSENSING:
        ShimSens_stopSensing(1);
        ShimBt_instreamStatusRespSendIfNotBtCmd();
        break;
      case TASK_SDWRITE:
        ShimSdDataFile_writeToCard();
        break;
      case TASK_SDLOG_CFG_UPDATE:
        if (!shimmerStatus.docked && !shimmerStatus.sensing
            && LogAndStream_checkSdInSlot() && ShimConfig_getFlagWriteCfgToSd())
        {
          shimmerStatus.configuring = 1;
          ShimConfig_readRam();
          if (ShimSdCfgFile_generate())
          {
            ShimConfig_setFlagWriteCfgToSd(0, 1);
          }
          shimmerStatus.configuring = 0;
        }
        break;
      case TASK_BATT_READ:
#if defined(SHIMMER3)
        /* use adc channel2 and mem4, read back battery status every certain period.
         * Safe to run while sensing: manageReadBatt() applies the ADC-priority
         * policy so the read never disturbs the ADC sensor stream. */
        manageReadBatt(1);
#elif defined(SHIMMER3R)
        manageReadBatt(0);
        RTC_setAlarmBattRead();
#elif defined(SHIMMER4_SDK)
        S4_ADC_readBatt();
        I2C_readBatt();
#endif
        break;
#if defined(SHIMMER3R)
      case TASK_FW_UPDATE:
        ShimFwu_sessionRun();
        break;
#endif
      case TASK_FACTORY_TEST:
        /* One task that runs far longer than a watchdog timeout (the LED
         * test alone takes about 20 s) */
        platform_watchdogLongOperationBegin();
        ShimFactoryTest_run();
        platform_watchdogLongOperationEnd();
        break;
      case TASK_DOCK_OR_USB_STATE_CHANGE:
        LogAndStream_dockOrUsbStateUpdate();
        break;
      case TASK_BT_TX_BUF_CLEAR:
        ShimBt_clearBtTxBuf(1U);
        break;
      case TASK_BT_REPLY_RETRY:
        ShimBtReply_retry();
        break;
      case TASK_EVENT_CHANNEL:
        ShimEvt_process();
        break;
#if defined(SHIMMER3R)
      case TASK_AUDIO:
        ShimAudio_process();
        break;
#endif

      case TASK_BT_TURN_ON_AFTER_BOOT:
        InitialiseBtAfterBoot();
        break;

#if defined(SHIMMER3R)
      case TASK_JUMP_TO_BOOT_LOADER:
        JumpToBootloader();
        break;

      case TASK_SD_FILE_TRANSFER:
        ShimSdFileTransfer_run();
        break;
#endif

#if defined(SHIMMER3)
      case TASK_BT_CMD_STEP:
        BT_runCommandStep();
        break;

      case TASK_BT_MODE_CHECK:
        ShimConfig_checkBtModeFromConfig();
        break;

      case TASK_WRITE_RADIO_DETAILS:
        if (ShimEeprom_isPresent())
        {
          ShimEeprom_writeSensorSettingsPage();
        }
        break;
#endif

#if LED_PHASE_LOCK_TO_RWC
      case TASK_LED_PHASE_SYNC:
        ShimLeds_phaseSync();
        break;
#endif

      default:
        break;
    }

#if TEST_TASK_MONITOR
    /* mark end of task execution */
    ShimTask_executionEnd();
#endif //TEST_TASK_MONITOR

    executingTask = TASK_NONE;
  }
}

TaskId_t ShimTask_NORM_popNext(void)
{
  uint8_t i;
  TaskId_t task;
  if (taskList)
  {
    for (i = 0; i < TASK_SIZE; i++)
    {
      task = (TaskId_t) (0x00000001UL << i);
      if (taskList & task)
      {
        ShimTask_clear(task);
        return task;
      }
    }
  }
  return TASK_NONE;
}

void ShimTask_NORM_clear(TaskId_t task_id)
{
  TASK_IRQ_SAVE();
  taskList &= ~task_id;
  TASK_IRQ_RESTORE();
}

uint8_t ShimTask_NORM_set(TaskId_t task_id)
{
  uint8_t is_sleeping = 0;
  TASK_IRQ_SAVE();
  if (!taskList && !executingTask)
  {
    is_sleeping = 1;
  }
  taskList |= task_id;
  TASK_IRQ_RESTORE();
#if defined(SHIMMER3R)
  /* if called from an ISR, force main context to run:
     - Pend PendSV to wake the scheduler / main loop
     - optionally disable Sleep-on-Exit so the main executes after IRQ return */
  if (__get_IPSR() != 0)
  {
    /* If your code uses HAL_PWR_EnableSleepOnExit() elsewhere, disable it so main runs once */
    HAL_PWR_DisableSleepOnExit();

    /* Pend PendSV to ensure main context runs to handle the task */
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
  }
#endif
  return is_sleeping;
}

uint32_t ShimTask_NORM_getList()
{
  return taskList;
}

#if TEST_TASK_MONITOR
void ShimTask_executionStart(void)
{
  execStartTick = platform_getTick();
}

void ShimTask_executionEnd(void)
{
  execStartTick = 0;
}

uint32_t ShimTask_getExecStartTick(void)
{
  return execStartTick;
}
#endif //TEST_TASK_MONITOR

uint32_t ShimTask_getExecutingTask(void)
{
  return executingTask;
}

/* Clears a task if it is queued, and says whether it was. Main loop only, like
 * ShimTask_NORM_popNext: an interrupt can only set bits, so one landing between
 * the test and the clear finds the bit already set and changes nothing. */
static uint8_t ShimTask_takeIfQueued(TaskId_t task)
{
  if (ShimTask_getList() & task)
  {
    ShimTask_clear(task);
    return 1U;
  }
  return 0U;
}

uint8_t ShimTask_serviceSamplingWhileSdBusy(void)
{
  static uint8_t servicing = 0U;
  uint8_t ran = 0U;

  /* Only inside the data file's own write, the one card access that runs all
   * through a log. The others - opening the file as a log starts, reading or
   * writing the configuration file, the flush at a stop - happen while sensing
   * is starting, stopping or being reconfigured, when no sample should run, so
   * they keep the main loop to themselves as before. */
  if (servicing || (executingTask != TASK_SDWRITE) || !shimmerStatus.sensing)
  {
    return 0U;
  }
  servicing = 1U;

  /* The same work, in the same order, as the task loop would do it. The
   * pre-sample starts come first so the gather after them reads a conversion
   * that was started on time. */
#if defined(SHIMMER3)
  if (ShimTask_takeIfQueued(TASK_SAMPLE_MPU9150_MAG))
  {
    MPU9150_startMagMeasurement();
    ran = 1U;
  }
  if (ShimTask_takeIfQueued(TASK_SAMPLE_BMPX80_PRESS))
  {
    BMPX80_startMeasurement();
    ran = 1U;
  }
#endif
  if (ShimTask_takeIfQueued(TASK_GATHER_DATA))
  {
    ShimSens_gatherData();
    ran = 1U;
  }
  /* TASK_SAVEDATA stays queued: the drain below only goes as far as the free
   * SD buffers allow, and the task finishes the job once the write is over. */
  if (ShimSens_saveDataWhileSdBusy())
  {
    ran = 1U;
  }

  servicing = 0U;
  return ran;
}

void ShimTask_setStartLoggingIfReady(void)
{
  if (ShimSens_checkStartLoggingConditions())
  {
    shimmerStatus.sdlogCmd = SD_LOG_CMD_STATE_START;
    ShimTask_set(TASK_STARTSENSING);
  }
}

void ShimTask_setStartStreamingIfReady(void)
{
  if (ShimSens_checkStartStreamingConditions())
  {
    shimmerStatus.btstreamCmd = BT_STREAM_CMD_STATE_START;
    ShimTask_set(TASK_STARTSENSING);
  }
}

void ShimTask_setStartStreamingAndLoggingIfReady(void)
{
  if (ShimSens_checkStartLoggingConditions())
  {
    shimmerStatus.sdlogCmd = SD_LOG_CMD_STATE_START;
  }
  if (ShimSens_checkStartStreamingConditions())
  {
    shimmerStatus.btstreamCmd = BT_STREAM_CMD_STATE_START;
  }

  if (shimmerStatus.sdlogCmd == SD_LOG_CMD_STATE_START
      || shimmerStatus.btstreamCmd == BT_STREAM_CMD_STATE_START)
  {
    ShimTask_set(TASK_STARTSENSING);
  }
}

void ShimTask_setStopSensing(void)
{
  if (shimmerStatus.sdLogging)
  {
    ShimTask_setStopLogging();
  }
  if (shimmerStatus.btStreaming)
  {
    ShimTask_setStopStreaming();
  }
}

void ShimTask_setStopLogging(void)
{
  shimmerStatus.sdlogCmd = SD_LOG_CMD_STATE_STOP;
  ShimTask_set(TASK_STOPSENSING);
}

void ShimTask_setStopStreaming(void)
{
  shimmerStatus.btstreamCmd = BT_STREAM_CMD_STATE_STOP;
  ShimTask_set(TASK_STOPSENSING);
}

void ShimTask_setInitialiseBluetooth(void)
{
  ShimTask_set(TASK_BT_TURN_ON_AFTER_BOOT);
}

void ShimTask_setDockOrUsbStateChange(void)
{
  if (!(ShimTask_getList() & TASK_DOCK_OR_USB_STATE_CHANGE))
  {
    ShimTask_set(TASK_DOCK_OR_USB_STATE_CHANGE);
  }
}
