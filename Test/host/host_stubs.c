/*
 * The PC "platform" - see host_stubs.h.
 *
 * WHY THE GUARD BELOW - do not remove it. Both consuming firmware projects add
 * this repository as a source-path root with no exclusions, so every .c file
 * under it is discovered and compiled into the firmware. This file defines
 * shimmerStatus and batteryStatus, which log_and_stream_common.c also defines;
 * without the guard they collide at link time in both the STM32 and the MSP430
 * build. The guard makes the translation unit empty for anyone who does not ask
 * for it; only the host-test build passes -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include <stdint.h>
#include <string.h>

#include "host_stubs.h"
#include "log_and_stream_includes.h"

/* The two globals log_and_stream_common.c defines for the firmware. The host
 * tests do not link that file, so they are defined here instead. */
STATTypeDef shimmerStatus;
BattStatus batteryStatus;

static uint8_t stubDockedOrUsbIn;
static uint8_t stubRwcTimeSet;
static uint8_t stubEepromPresent;
static uint8_t stubBmp280InUse;
static uint32_t stubTick;
static uint8_t stubRtcErrorFlash;
static uint32_t stubStopSensingCount;
static uint32_t stubResetCount;
static uint32_t stubDelayMsTotal;
static uint32_t stubInfoMemWriteCount;
static uint16_t stubInfoMemLastAddr;
/* The real-world clock's offset from the free-running tick, as the last
 * RTC_setTimeFromTicksPtr() left it, and what that call was given. */
static uint64_t stubRwcOffset;
static uint32_t stubRwcSetCount;
static uint64_t stubRwcLastSet;
static uint32_t stubBattAlarmCount;
/* The real gConfigBytes union - see ShimConfig_getStoredConfig() below. */
static gConfigBytes stubStoredConfig;
/* The SD file header, at the real header's SD_HEAD_SIZE. */
static uint8_t stubSdHeadText[SD_HEAD_SIZE];

void hostStub_reset(void)
{
  memset((void *) &shimmerStatus, 0, sizeof(shimmerStatus));
  memset((void *) &batteryStatus, 0, sizeof(batteryStatus));
  memset(&stubStoredConfig, 0, sizeof(stubStoredConfig));
  memset(stubSdHeadText, 0, sizeof(stubSdHeadText));
  stubDockedOrUsbIn = 0;
  stubRwcTimeSet = 0;
  stubEepromPresent = 1; /* the common case: SR31-7-0 and later carry one */
  stubBmp280InUse = 0;
  stubTick = 0;
  stubRtcErrorFlash = 0;
  stubStopSensingCount = 0;
  stubResetCount = 0;
  stubDelayMsTotal = 0;
  stubInfoMemWriteCount = 0;
  stubInfoMemLastAddr = 0;
  stubRwcOffset = 0;
  stubRwcSetCount = 0;
  stubRwcLastSet = 0;
  stubBattAlarmCount = 0;
}

void hostStub_setDockedOrUsbIn(uint8_t state)
{
  stubDockedOrUsbIn = state;
}

void hostStub_setRwcTimeSet(uint8_t state)
{
  stubRwcTimeSet = state;
}

void hostStub_setEepromPresent(uint8_t present)
{
  stubEepromPresent = present;
}

void hostStub_setTick(uint32_t tick)
{
  stubTick = tick;
}

uint8_t hostStub_getRtcErrorFlash(void)
{
  return stubRtcErrorFlash;
}

uint32_t hostStub_getStopSensingCount(void)
{
  return stubStopSensingCount;
}

uint32_t hostStub_getInfoMemWriteCount(void)
{
  return stubInfoMemWriteCount;
}

uint16_t hostStub_getInfoMemLastAddr(void)
{
  return stubInfoMemLastAddr;
}

uint32_t hostStub_getResetCount(void)
{
  return stubResetCount;
}

uint32_t hostStub_getDelayMsTotal(void)
{
  return stubDelayMsTotal;
}

/* --- Configuration/shimmer_config.h --------------------------------------- *
 * The REAL gConfigBytes - Configuration/shimmer_config.h is host-clean, so the
 * union, its overlay and every bitfield are the firmware's own. Only the
 * accessor is stubbed, so a suite does not have to link
 * Configuration/shimmer_config.c and all it reaches. A test sets the fields it
 * cares about and hostStub_reset() zeroes the rest. A suite that links the real
 * module is built with -DHOST_TEST_LINKS_CONFIG, which drops the accessors here
 * so they do not collide. */
#if !defined(HOST_TEST_LINKS_CONFIG)
gConfigBytes *ShimConfig_getStoredConfig(void)
{
  return &stubStoredConfig;
}
#endif

#if defined(HOST_TEST_LINKS_LEDS)
/* LEDs/shimmer_leds.c asks the configuration whether logging and the button
 * are turned off (configuration byte 232). The real accessors' bodies, over the
 * stub config, for the one suite that links the real LED module; it links
 * Configuration/shimmer_button_log_mode.c for the rule itself. */
uint8_t ShimConfig_isLoggingDisabled(void)
{
  return ShimBtnLogMode_isLoggingDisabled(stubStoredConfig.buttonLogMode);
}

uint8_t ShimConfig_isButtonDisabled(void)
{
  return ShimBtnLogMode_isButtonDisabled(stubStoredConfig.buttonLogMode);
}
#endif

#if !defined(HOST_TEST_LINKS_CONFIG)
/* The real accessor's body, over the stub config. */
uint8_t ShimConfig_gyroRangeGet(void)
{
#if defined(SHIMMER3)
  return stubStoredConfig.gyroRangeLsb;
#elif defined(SHIMMER3R)
  return (stubStoredConfig.gyroRangeMsb << 2) | stubStoredConfig.gyroRangeLsb;
#endif
}
#endif

/* --- Comms/shimmer_bt_uart.h ---------------------------------------------- *
 * The module's MAC as 12 hex digits. Calibration/ names its SD file after the
 * last four, so a test can predict the path: "/Calibration/calib_5A1C". */
char *ShimBt_macIdStrPtrGet(void)
{
  static char mac[] = "000666805A1C";
  return mac;
}

/* --- SDCard/shimmer_sd_header.h ------------------------------------------- *
 * SDCard/shimmer_sd_header.c is not host-buildable yet, so the accessor hands
 * back stubSdHeadText, which the real header sizes. */
uint8_t *ShimSdHead_getSdHeadText(void)
{
  return stubSdHeadText;
}

/* The real accessor's body, over the same array. */
uint8_t ShimSdHead_sdHeadTextGetByte(uint16_t offset)
{
  if (offset > SD_HEAD_SIZE - 1)
  {
    return 0;
  }
  return stubSdHeadText[offset];
}

/* The real setter's body, over the same array. */
uint8_t ShimSdHead_sdHeadTextSetByte(uint16_t offset, uint8_t val)
{
  if (offset > SD_HEAD_SIZE - 1)
  {
    return 1;
  }
  stubSdHeadText[offset] = val;
  return 0;
}

/* --- SDCard/shimmer_sd.h -------------------------------------------------- */

FRESULT ShimSd_setFileTimestamp(char *path)
{
  (void) path;
  return FR_OK;
}

/* --- log_and_stream_common.h ---------------------------------------------- */

uint8_t LogAndStream_isDockedOrUsbIn(void)
{
  return stubDockedOrUsbIn;
}

/* --- log_and_stream_externs.h --------------------------------------------- */

uint8_t RTC_isRwcTimeSet(void)
{
  return stubRwcTimeSet;
}

uint32_t RTC_get32(void)
{
  return stubTick / 1000U;
}

/* The clocks keep each platform's shape. Shimmer3R's RTC is settable, so a set
 * moves RTC_get64() itself - the counter the sample stamps carry - and
 * RTC_getRwcTime is a macro over it. Shimmer3's counter cannot be set:
 * RTC_get64() runs on untouched and RTC_getRwcTime() adds the stored offset. */
static uint64_t stubFreeRunningTicks(void)
{
  return (uint64_t) stubTick * 32768U / 1000U;
}

uint64_t RTC_get64(void)
{
#if defined(SHIMMER3R)
  return stubFreeRunningTicks() + stubRwcOffset;
#else
  return stubFreeRunningTicks();
#endif
}

#if defined(SHIMMER3)
/* Shimmer3's own function, from 5xx_HAL/hal_RTC.h. */
uint64_t RTC_getRwcTime(void)
{
  return stubFreeRunningTicks() + stubRwcOffset;
}
#endif

/* Both platforms: the clock reads ticksPtr's value from now on, and counts as
 * set. */
void RTC_setTimeFromTicksPtr(uint8_t *ticksPtr)
{
  uint64_t ticks;

  memcpy(&ticks, ticksPtr, sizeof(ticks));
  stubRwcOffset = ticks - stubFreeRunningTicks();
  stubRwcSetCount++;
  stubRwcLastSet = ticks;
  stubRwcTimeSet = 1;
}

#if defined(SHIMMER3R)
void RTC_setAlarmBattRead(void)
{
  stubBattAlarmCount++;
}
#endif

uint32_t hostStub_getRwcSetCount(void)
{
  return stubRwcSetCount;
}

uint64_t hostStub_getRwcLastSet(void)
{
  return stubRwcLastSet;
}

uint32_t hostStub_getBattAlarmCount(void)
{
  return stubBattAlarmCount;
}

/* A suite that needs InfoMem to hold what is written to it defines these itself
 * and is built with -DHOST_TEST_MODELS_INFOMEM. */
#if !defined(HOST_TEST_MODELS_INFOMEM)
uint8_t InfoMem_write(uint16_t addr, uint8_t *buf, uint16_t size)
{
  (void) buf;
  (void) size;
  stubInfoMemWriteCount++;
  stubInfoMemLastAddr = addr;
  return 0;
}

uint8_t InfoMem_read(uint16_t addr, uint8_t *buf, uint16_t size)
{
  (void) addr;
  (void) buf;
  (void) size;
  return 0;
}

#if defined(SHIMMER3R)
/* Flash that has never been written */
uint8_t InfoMem_readCalib(uint8_t *buf, uint16_t addr, uint16_t size)
{
  (void) addr;
  memset(buf, 0xFF, size);
  return 0;
}
#endif
#endif /* HOST_TEST_MODELS_INFOMEM */

#if defined(SHIMMER3R)
/* From the STM32 HAL - see stubs/stm32u5xx.h. */
void HAL_Delay(uint32_t Delay)
{
  (void) Delay;
}
#endif

/* --- LEDs/shimmer_leds.h --------------------------------------------------- *
 * Overriding the real ShimLeds_setRtcErrorFlash() rather than linking
 * LEDs/shimmer_leds.c, for the suites that only need to know what the caller
 * asked for. test_leds links the real module instead and is built with
 * -DHOST_TEST_LINKS_LEDS, which drops these two so they do not collide. */
#if !defined(HOST_TEST_LINKS_LEDS)
void ShimLeds_setRtcErrorFlash(uint8_t state)
{
  stubRtcErrorFlash = state;
}

uint8_t ShimLeds_getRtcErrorFlash(void)
{
  return stubRtcErrorFlash;
}
#endif

/* --- EEPROM/shimmer_eeprom.h ---------------------------------------------- */

uint8_t ShimEeprom_isPresent(void)
{
  return stubEepromPresent;
}

/* --- TaskList/shimmer_taskList.h ------------------------------------------ */

void ShimTask_setStopSensing(void)
{
  stubStopSensingCount++;
}

void ShimTask_setStopLogging(void)
{
}

void ShimTask_setStopStreaming(void)
{
}

void ShimTask_setStartLoggingIfReady(void)
{
}

void ShimTask_setStartStreamingIfReady(void)
{
}

/* --- Sensing/shimmer_sensing.h -------------------------------------------- */

uint8_t ShimSens_isSamplingRateInvalid(void)
{
  return 0;
}

/* Called by the weak platform_gatherData(). Nothing on a host has sensors to
 * gather from; the sampling path itself is covered by test_packet_ring.c. */
void ShimSens_gatherData(void)
{
}

/* --- Platform/platform_api.h ---------------------------------------------- *
 * These are __weak in platform_api.c, so the definitions here win at link time
 * without the test having to exclude that file. */

void platform_reset(void)
{
  stubResetCount++;
}

/* Does not wait: it only adds up what was asked for, so a test can see that
 * this override ran rather than the default, which also does nothing. */
void platform_delayMs(const uint32_t delay_time_ms)
{
  stubDelayMsTotal += delay_time_ms;
}

uint32_t platform_getTick(void)
{
  return stubTick;
}

/* --- BMPX80 (Shimmer3 only) ------------------------------------------------ */

void hostStub_setBmp280InUse(uint8_t inUse)
{
  stubBmp280InUse = inUse;
}

#if defined(SHIMMER3)
uint8_t isBmp280InUse(void)
{
  return stubBmp280InUse;
}

uint8_t isBmp180InUse(void)
{
  return !stubBmp280InUse;
}
#endif

#endif /* SHIMMER_HOST_TEST */
