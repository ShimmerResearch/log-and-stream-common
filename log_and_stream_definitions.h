/*
 * shimmer_definitions.h
 *
 *  Created on: 7 Oct 2024
 *      Author: MarkNolan
 */

#ifndef SHIMMER3_COMMON_SOURCE_SHIMMER_DEFINITIONS_H_
#define SHIMMER3_COMMON_SOURCE_SHIMMER_DEFINITIONS_H_

#include <stdint.h>

#define TEST_UNDOCKED          0
#define TEST_RTC_ERR_FLASH_OFF 0
#define TEST_PRESS2UNDOCK      0
#define TEST_TASK_MONITOR      0
/* Shimmer3R bench builds only (DEV-1098). 1: allow SD logging while USB-C is
 * plugged in but the unit is not docked, so a battery-less unit can be logged
 * and read back without undocking. Starting a log takes the card from USB MSC
 * (USB stack down, card power-cycled and remounted, as on an undock); the card
 * goes back to USB when sensing stops - with a stream still running after the
 * log, when that stream ends too. Never ship with this set: it relies on the
 * USB stack being torn down before the MCU touches the card. */
#ifndef TEST_LOG_WITH_USB
#define TEST_LOG_WITH_USB 0
#endif
/* The USB hand-over it relies on exists only on Shimmer3R; elsewhere the flag
 * would let the MCU log while the host holds the card. */
#if TEST_LOG_WITH_USB && !defined(SHIMMER3R)
#error "TEST_LOG_WITH_USB is Shimmer3R-only"
#endif

/* 1: a host may opt in, with SET_FEATURE / FEATURE_LOG_START_NACK, to a NACK
 * for a START_LOGGING_COMMAND or START_SDBT_COMMAND that cannot start a log
 * (ShimSens_isLogStartRefused, DEV-1431, DEV-1701). A host that has not opted
 * in is ACKed, as before DEV-1431: older Android and C# APIs mishandle the
 * NACK. 0: a kill switch. SET_FEATURE then NACKs FEATURE_LOG_START_NACK, as
 * firmware without it does, and every such start is ACKed. */
#ifndef LOG_START_REFUSAL_NACK
#define LOG_START_REFUSAL_NACK 1
#endif

#define IS_SUPPORTED_SINGLE_TOUCH 0
/* 1: the LED blink phase follows the real-world clock (on an SD-sync node, the
 * centre's clock), so sensors flash in step. 0: free-running blink timer. */
#define LED_PHASE_LOCK_TO_RWC     1
#define USE_FATFS                 1
#define USE_SD                    1
#define USE_BT                    1
#define TICKS_TO_SKIP             2130 //0 = off, 2130 = 65ms, 1638 = 50ms

#define MAX_NODES                 20
#define MAX_CHARS                 13
#define UINT32_LEN                11 //10+1, where the last byte should be 0x00
#define UINT64_LEN                21 //20+1, where the last byte should be 0x00
#if defined(SHIMMER3)
#define RESPONSE_PACKET_SIZE 133
#else
#define RESPONSE_PACKET_SIZE 1024 //133
#endif

#define TIMEOUT_100_MS (3277)

#if defined(SHIMMER3R)
#define USB_DEVICE_ID_STR_LEN 32
#define SHIMMER_PREFIX_LEN    16 /* "Shimmer " + 4 chars + nul = 13; 16 is safe */
#endif

#if defined(SHIMMER3)
#define __NOP() __no_operation()
#endif

#define BOOT_STAGE_TIMEOUT_MS_I2C           1000
#define BOOT_STAGE_TIMEOUT_MS_CONFIGURATION 2000

#define STAT_PERI_ADC                       0x01
#define STAT_PERI_I2C_SENS                  0x02
#if defined(SHIMMER4_SDK)
#define STAT_PERI_I2C_BATT 0x04
#endif
#define STAT_PERI_SPI_SENS 0x08
#define STAT_PERI_SDMMC    0x10
#define STAT_PERI_BT       0x20
#define PeriStat_Set(x)          \
  do                             \
  {                              \
    shimmerStatus.periStat |= x; \
  } while (0)
#define PeriStat_Clr(x)           \
  do                              \
  {                               \
    shimmerStatus.periStat &= ~x; \
  } while (0)

#if defined(SHIMMER3R)
/** Tracks who currently owns the SD card bus.
 *  Re-evaluated only when the current owner disconnects.
 *  USB has priority over Dock when both are connected. */
typedef enum
{
  SD_OWNER_MCU = 0, /**< Default – MCU owns SD for sensor recording */
  SD_OWNER_USB,     /**< USB-C MSC owns SD */
  SD_OWNER_DOCK,    /**< Physical dock bridge owns SD */
} sd_owner_t;
#endif

typedef volatile struct STATTypeDef_t
{ //STATUS
  uint8_t booting          : 1;
  uint8_t docked           : 1;
  uint8_t sensing          : 1;
  uint8_t configuring      : 1;
  uint8_t buttonPressed    : 1;

  uint8_t btSupportEnabled : 1;
  uint8_t btPowerOn        : 1;
  uint8_t btIsInitialised  : 1;
  uint8_t btConnected      : 1;
  uint8_t btStreaming      : 1;
  uint8_t btstreamReady    : 1;
  uint8_t btstreamCmd      : 2;
  /* Indicates whether BT module is currently in SD Sync mode */
  uint8_t btInSyncMode : 1;
#if defined(SHIMMER3R)
  uint8_t btFirstConnectionEstablished : 1;
#endif

#if defined(SHIMMER3R)
  uint8_t sdPeripheralInit : 1;
#endif
  uint8_t sdInserted : 1;
  uint8_t sdPowerOn  : 1;
#if defined(SHIMMER3R)
  uint8_t sdMcu0Pc1 : 1;
  sd_owner_t sdOwner;
#endif
  uint8_t sdLogging  : 1;
  uint8_t sdlogReady : 1;
  uint8_t sdlogCmd   : 2;
  uint8_t sdBadFile  : 1;
  /* Indicates whether SD Sync has been enabled by config */
  uint8_t sdSyncEnabled          : 1;
  uint8_t sdSyncCommTimerRunning : 1;

  uint8_t usbPluggedIn           : 1;

  uint8_t toggleLedRedCmd        : 1;
  uint8_t timerBlinkEnabled      : 1;
  uint8_t timerSamplingEnabled   : 1;
  uint32_t testResult;
#if defined(SHIMMER3R)
  uint8_t micSensing       : 1;
  uint8_t bslRebootPending : 1;
  uint16_t bslCheckTimeMs;
#endif
  uint16_t bootTimePerStageMs;
  uint8_t pinPvI2c : 1;
  //uint8_t pinPvSd: 1;
  uint8_t pinPvExt : 1;
#if defined(SHIMMER3R)
  uint8_t pinPvMic : 1;
#endif
  uint8_t periStat;
} STATTypeDef;

typedef enum
{
  BOOT_STAGE_START,
  BOOT_STAGE_I2C,
  BOOT_STAGE_BLUETOOTH,
  BOOT_STAGE_BLUETOOTH_FAILURE,
  BOOT_STAGE_CONFIGURATION,
  BOOT_STAGE_END
} boot_stage_t;

typedef enum
{
  HAL_SHIM_OK = 0x00,
  HAL_SHIM_ERROR = 0x01,
  HAL_SHIM_BUSY = 0x02,
  HAL_SHIM_TIMEOUT = 0x03
} HAL_StatusTypeDefShimmer;

#endif /* SHIMMER3_COMMON_SOURCE_SHIMMER_DEFINITIONS_H_ */
