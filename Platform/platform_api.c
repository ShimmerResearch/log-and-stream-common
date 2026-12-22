/*
 * platform_api.c
 *
 *  Created on: Oct 16, 2025
 *      Author: MarkNolan
 *
 *  These functions can be overridden by the main application to provide a
 *  custom initialization implementation.
 *
 */

#include "platform_api.h"

#include <stdbool.h>
#include <stdint.h>

#include "CRC/shimmer_crc.h"
#include "CRC/shimmer_swCrc.h"
#include "Sensing/shimmer_sensing.h"

PLATFORM_WEAK void platform_reset(void)
{
  //default no-op
}

/* A reset the firmware chose, as opposed to one that recovers from a fault.
 * By default the same as platform_reset(); Shimmer3R marks it for its boot
 * stage, which then does not count the next start as a failed one (DEV-699). */
PLATFORM_WEAK void platform_resetPlanned(void)
{
  platform_reset();
}

PLATFORM_WEAK void platform_resetPlannedWhenAllowed(bool dropIfSensing)
{
  /* nothing to wait for here: the caller has checked sensing already */
  (void) dropIfSensing;
  platform_resetPlanned();
}

PLATFORM_WEAK void platform_delayMs(const uint32_t delay_time_ms)
{
  //This function can be overridden by the main application to provide a custom
  //delay implementation. The default implementation does nothing.
  (void) delay_time_ms; //Suppress unused parameter warning
}

PLATFORM_WEAK uint32_t platform_getTick(void)
{
  //default no-op
  return 0;
}

PLATFORM_WEAK void platform_processHwRevision(void)
{
  //default no-op
}

PLATFORM_WEAK void platform_initGpioForRevision(void)
{
  //default no-op
}

PLATFORM_WEAK uint8_t platform_gatherData(void)
{
  /* The stage flags are cleared by ShimSens_sampleTimerTriggered() before the
   * packet is marked in progress - see the comment there. */
  ShimSens_gatherData();
  return 0;
}

PLATFORM_WEAK uint32_t platform_crcData(uint8_t *buf, uint8_t len)
{
  /* This function can be overridden by the main application to provide hardware
   based CRC calculation. */
  return ShimSwCrc_calc(buf, len);
}

PLATFORM_WEAK uint32_t platform_crcData16(uint8_t *buf, uint16_t len)
{
  /* This function can be overridden by the main application to provide hardware
   based CRC calculation. Same conventions as ShimSwCrc_calc() (CRC_INIT seed,
   odd-length zero pad) with a 16-bit length. */
  return ShimSwCrc_calc16(buf, len);
}

PLATFORM_WEAK bool platform_isDockUartInitialised(void)
{
  return false;
}

PLATFORM_WEAK bool platform_isUsbUartInitialised(void)
{
  return false;
}

PLATFORM_WEAK void platform_sleepWhenNoTask(void)
{
  //default no-op: the main loop spins, and ShimTask_NORM_manage() unmasks interrupts
}

PLATFORM_WEAK uint16_t platform_ledTickElapsedRtcTicks(void)
{
  return 0;
}

PLATFORM_WEAK void platform_ledTickShift(int16_t rtcTicks)
{
  //default no-op
  (void) rtcTicks;
}

PLATFORM_WEAK void platform_watchdogLongOperationBegin(void)
{
  //default no-op: no hardware watchdog
}

PLATFORM_WEAK void platform_watchdogLongOperationEnd(void)
{
  //default no-op: no hardware watchdog
}
