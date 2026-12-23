/*
 * shimmer_externs.h
 *
 *  Created on: Sep 23, 2024
 *      Author: MarkNolan
 */

#ifndef SHIMMER_EXTERNS_H_
#define SHIMMER_EXTERNS_H_

#include <stdbool.h>

#include "log_and_stream_definitions.h"
#include <Battery/shimmer_battery.h>

#include "hal_FactoryTest.h"

#if defined(SHIMMER3)
#include "BMPX80/bmpX80.h"
#include "MPU9150/mpu9150.h"
#include "hal_InfoMem.h"
#endif

extern STATTypeDef shimmerStatus;
extern BattStatus batteryStatus;

#if defined(SHIMMER3)
extern char *HAL_GetUID(void);

extern void triggerShimmerErrorState(void);
extern uint64_t *RTC_getRwcTimeDiffPtr(void);
extern uint8_t isBtModuleOverflowPinHigh(void);

/* Task list */
extern void MPU9150_startMagMeasurement(void);
extern void BMPX80_startMeasurement(void);
/* TASK_BT_CMD_STEP: the RN4x set-up or connect step that a module reply
 * completed (Shimmer_Driver/RN4X/RN4X.c) */
extern void BT_runCommandStep(void);

extern void SampleTimerStart(void);
extern void SampleTimerStop(void);

extern void saveBtError(uint8_t btError);
extern void resetLatestBtError(void);

/* Timer_A0 is shared by SD sync (CCR1) and the TTL input capture (CCR4):
 * it runs while either uses it (5xx_HAL/hal_TA0.c) */
#define TA0_USER_SD_SYNC 0x01U
#define TA0_USER_TTL     0x02U
extern void TA0_start(uint8_t user);
extern void TA0_stop(uint8_t user);
/* TA0IV_TACCR4, from TIMER0_A1_ISR. Returns 1 if the MCU should wake. */
extern uint8_t TA0_captureIsr(void);
#endif //SHIMMER3

extern void Board_setExpansionBrdPower(uint8_t state);
extern uint8_t Board_isBtnPressed(void);
/* The TTL input (Events/shimmer_events.h): arm or disarm its timer capture,
 * and read its level now. Arming pulls the input down; disarmed, it floats. */
extern void Board_evtTtlArm(uint8_t enable);
/* Interrupt context, from the flood throttle: stop taking edges until the next
 * Board_evtTtlArm(1), changing nothing but the capture interrupt's enable */
extern void Board_evtTtlPause(void);
extern uint8_t Board_evtTtlLevel(void);
/* Main loop, and only while disarmed: the input's level with its pull-up on,
 * given time to settle, and its pull then put back exactly as it was. Changes
 * nothing else about the pin. For the dock's GPIO test
 * (ShimEvt_readTtlPinPulledUp). */
extern uint8_t Board_evtTtlLevelPulledUp(void);
extern void Board_sd2Pc(void);
extern void Board_sd2Mcu(void);
extern void Board_dockDetectN(uint8_t state);
extern uint8_t Board_isSdInserted(void);
extern uint8_t Board_isDocked(void);
#if defined(SHIMMER3R)
extern bool Board_isUsbPluggedIn(void);
/* Audio recording (Audio/shimmer_audio.h), in shimmer3r-firmware's
 * Shimmer_Driver/hal_AudioRecorder.c */
extern void PlatAudio_sessionStart(uint8_t mode, uint64_t dataFileTs);
extern void PlatAudio_fileSplit(uint64_t dataFileTs);
extern void PlatAudio_syncTick(void);
extern void PlatAudio_sessionStop(void);
extern void PlatAudio_process(void);
extern uint8_t PlatAudio_statusBits(void);
extern uint8_t PlatAudio_buildStatus(uint8_t *buf);
/* The sound-level channel (Audio/shimmer_audio_level.h), in
 * shimmer3r-firmware's Shimmer_Driver/hal_AudioLevel.c. Start and stop are
 * called whatever the configuration; stop when nothing started is a no-op. */
extern void PlatAudio_levelStart(void);
extern void PlatAudio_levelStop(void);
extern void PlatAudio_levelProcess(void);
#endif

extern void DockUart_init(void);
extern void DockUart_deinit(void);
extern void USB_init(void);
extern void USB_deinit(void);

#if defined(SHIMMER3R)
extern unsigned int MX_USBX_Device_Init(void);
extern unsigned int MX_USBX_Device_DeInit(void);
extern bool USBX_IsInitialised(void);
#endif

extern void InitialiseBtAfterBoot(void);
extern void BtStop(uint8_t isCalledFromMain);

extern uint32_t RTC_get32(void);
extern uint64_t RTC_get64(void);
extern void RTC_setTimeFromTicksPtr(uint8_t *ticksPtr);
extern uint8_t RTC_isRwcTimeSet(void);
#if defined(SHIMMER3R)
extern void RTC_setAlarmRebootToBootloader(uint8_t secondsFromNow);
extern void RTC_setAlarmBattRead(void);
extern void RTC_wakeUpOff(void);
extern void RTC_wakeUpSet(uint16_t period);
/* SD sync's one-second ticks counted by Alarm B's interrupt since the last
 * call, for TASK_SD_SYNC_TICK */
extern uint32_t RTC_takeSdSyncTicks(void);
#endif

extern void manageReadBatt(uint8_t isBlockingRead);
extern float samplingClockFreqGet(void);
extern void Board_setSdPower(uint8_t state);

/* Powers the SD card for the MCU when it is off. Task context only. Users of
 * the card call ShimSdPower_acquire() (SDCard/shimmer_sd_power.h), which calls
 * this; LogAndStream_sdPowerOffForMcu() is its inverse.
 *
 * On a Shimmer3R the rail alone is not enough. The SDMMC peripheral and FatFs
 * keep their state while the card is off, so they go on treating a card that
 * has just lost power as identified and mounted. The next write then stalls
 * in the card driver, and nothing else runs meanwhile, Bluetooth included
 * (DEV-1742). So the card gets the full bring-up, Board_sd2Mcu(): unmount,
 * peripheral reset, power cycle, identify, mount. It blocks for a few hundred
 * milliseconds. Whether it worked is in shimmerStatus.sdBadFile and
 * .sdPeripheralInit afterwards.
 *
 * On a Shimmer3R it does nothing while the unit is docked or on USB-C. The card
 * is the dock's or USB's then, those paths bring it back with Board_sd2Mcu()
 * themselves, and a bring-up here would take it from under the host. Every
 * caller is undocked today; this keeps a later one from finding out the hard
 * way.
 *
 * A Shimmer3 keeps the rail alone, as before. It has no SD file transfer to
 * cut the card's power between Bluetooth connections, and its card is off
 * while undocked only when it was inserted after the undock.
 *
 * LANDMINE, safe only because _VOLUMES == 1: Board_sd2Mcu() calls
 * MX_FATFS_Init() -> FATFS_LinkDriver(), whose body is guarded by
 * `if (disk.nbr < _VOLUMES)`. With one volume the guard is already false on
 * the second call, so the repeat is a no-op and SDPath stays "0:/". Raise
 * _VOLUMES and it stops being a no-op: disk.nbr increments monotonically
 * (only FATFS_UnLinkDriver decrements) and SDPath gets *rewritten* to the new
 * drive number, so ShimSd_mount() would mount as "1:/", "2:/", ... while
 * relative paths still resolve to drive 0 - and it would run out after
 * _VOLUMES bring-ups. Once only the dock<->MCU handover reached it; this
 * function makes it reachable from any power-on of a card that is off. */
static inline void LogAndStream_sdPowerOnForMcu(void)
{
  if (shimmerStatus.sdPowerOn)
  {
    return;
  }
#if defined(SHIMMER3R)
  if (shimmerStatus.docked || shimmerStatus.usbPluggedIn)
  {
    return;
  }
  Board_sd2Mcu();
#else
  Board_setSdPower(1);
#endif
}

extern uint8_t getDefaultBaudForBtVersion(void);
extern uint8_t InfoMem_write(uint16_t addr, uint8_t *buf, uint16_t size);
extern uint8_t InfoMem_read(uint16_t addr, uint8_t *buf, uint16_t size);
#if defined(SHIMMER3R)
/* DEV-699: was any infomem read since the last call torn? Clears the flag. */
extern bool InfoMem_readFailed(void);
#endif

extern void setDmaWaitingForResponse(uint16_t count);

extern void eepromRead(uint16_t dataAddr, uint16_t dataSize, uint8_t *dataBuf);
extern void eepromWrite(uint16_t dataAddr, uint16_t dataSize, uint8_t *dataBuf);

/* Sensing */
extern void ADC_configureChannels(void);
extern void I2C_configureChannels(void);
extern void SPI_configureChannels(void);

extern void ADC_startSensing(void);
extern void I2C_startSensing(void);
extern void SPI_startSensing(void);

extern void ADC_stopSensing(void);
extern void I2C_stopSensing(void);
extern void SPI_stopSensing(void);

extern void I2C_pollSensors(void);
extern void SPI_pollSensors(void);

#if defined(SHIMMER3) || defined(SHIMMER4_SDK)
extern void calculateClassicBtTxSampleSetBufferSize(uint8_t len, uint16_t samplingRateTicks);
extern uint8_t isBtDeviceRn41orRN42(void);
extern uint8_t isBtDeviceRn41(void);
extern uint8_t isBtDeviceRn42(void);
extern uint8_t isBtDeviceRn4678(void);
/* GET_MPU9150_MAG_SENS_ADJ_VALS: the MPU-9x50 compass's three factory
 * sensitivity-adjustment bytes, into buf. The I2C bus is off while nothing is
 * sensing, so the platform starts it (and the timer its transfers time out on)
 * for the read and stops it again; while sensing, it leaves the bus and an
 * awake MPU as they are. */
extern void I2C_readMpu9150MagSensAdj(uint8_t *buf);
#endif //SHIMMER3

#endif /* SHIMMER_EXTERNS_H_ */
