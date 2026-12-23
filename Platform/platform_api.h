/*
 * platform_api.h
 *
 *  Created on: Oct 16, 2025
 *      Author: MarkNolan
 */

#ifndef PLATFORM_API_H_
#define PLATFORM_API_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

//Compiler-agnostic weak attribute
#if defined(SHIMMER3)
/*TODO Special case for SHIMMER3 shouldn't be needed but for some reason Code composer thinks is already defined so just overwriting it here*/
#define PLATFORM_WEAK __attribute__((weak))
#else
#if !defined(PLATFORM_WEAK)
#if defined(__GNUC__) || defined(__clang__)
#define PLATFORM_WEAK __attribute__((weak))
#elif defined(__ICCARM__) || defined(__IAR_SYSTEMS_ICC__)
#define PLATFORM_WEAK __weak
#elif defined(__ARMCC_VERSION)
#define PLATFORM_WEAK __weak
#else
#define PLATFORM_WEAK
#endif
#endif
#endif

  /* PLATFORM_WEAK belongs on the default definitions in platform_api.c and
   * never on these prototypes. A weak declaration makes every definition that
   * sees it weak, the platform's own overrides included; the override then
   * wins only by link order, or the link fails on toolchains that reject two
   * weak definitions. The same applies to every __weak hook in this library. */
  void platform_reset(void);
  /* a reset the firmware chose (a reboot on disconnect, a Bluetooth module
   * restart), as opposed to one that recovers from a fault */
  void platform_resetPlanned(void);
  /* A planned reset that may have to wait: on Shimmer3R, while a firmware
   * update session is open, a trial is not yet healthy, or a host is using the
   * card (DEV-699). It then runs once it may, or, with dropIfSensing, is
   * dropped if sensing has started meanwhile. The default runs it at once. */
  void platform_resetPlannedWhenAllowed(bool dropIfSensing);
  void platform_delayMs(const uint32_t delay_time_ms);
  uint32_t platform_getTick(void);
  void platform_processHwRevision(void);
  void platform_initGpioForRevision(void);
  uint8_t platform_gatherData(void);
  uint32_t platform_crcData(uint8_t *buf, uint8_t len);
  /* 16-bit-length variant for payloads >255 bytes (e.g. SD file-transfer
   * data frames). Same CRC conventions as platform_crcData(); override in
   * the main application to offload to a hardware CRC peripheral. */
  uint32_t platform_crcData16(uint8_t *buf, uint16_t len);
  bool platform_isDockUartInitialised(void);
  bool platform_isUsbUartInitialised(void);
  /* Called by ShimTask_NORM_manage() with interrupts masked, once it has found
   * the task list empty. Sleep in a way that an interrupt already pending, or
   * raised while masked, still wakes the part (MSP430: LPM3 | GIE in one
   * instruction; Cortex-M: WFI). Never unmask before the sleep: that reopens
   * the window this closes, and a task queued in it is slept through. The hook
   * may return masked, since ShimTask_NORM_manage() unmasks after it, or unmask
   * itself once awake where the order matters, as Shimmer3R does before
   * resuming its tick. */
  void platform_sleepWhenNoTask(void);
  /* LED phase lock (LEDs/shimmer_leds.c). The first returns the time since the
   * LED blink timer last fired, in 32768 Hz ticks; the second moves its next
   * firing later (positive) or earlier (negative) by that many ticks. The
   * defaults report 0 and do nothing, which still aligns the blink frame to
   * the clock but leaves the tick itself up to 100 ms off. */
  uint16_t platform_ledTickElapsedRtcTicks(void);
  void platform_ledTickShift(int16_t rtcTicks);
  /* Bracket a task step that may block for longer than the platform's
   * hardware watchdog timeout, such as the factory test. Shimmer3R feeds its
   * watchdog from passes of the main loop, and between these calls from a
   * timer interrupt instead. They nest. The defaults do nothing, so a
   * platform without a watchdog needs no change. */
  void platform_watchdogLongOperationBegin(void);
  void platform_watchdogLongOperationEnd(void);

#ifdef __cplusplus
}
#endif

#endif /* PLATFORM_API_H_ */
