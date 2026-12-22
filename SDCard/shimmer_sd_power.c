/*
 * shimmer_sd_power.c
 *
 * Who is using the SD card, and so whether the MCU may switch it off. See
 * shimmer_sd_power.h.
 */

#include "shimmer_sd_power.h"

#include "log_and_stream_externs.h"
#include "log_and_stream_includes.h"

static uint16_t sdHolds;

/* The guards a release keeps whatever the holds say: the card is not the MCU's
 * to switch, or a recording may be using it */
static uint8_t ShimSdPower_mayPowerOff(void)
{
  if (shimmerStatus.docked || shimmerStatus.sensing || shimmerStatus.sdLogging)
  {
    return 0;
  }
#if defined(SHIMMER3R)
  if (shimmerStatus.usbPluggedIn || shimmerStatus.sdOwner != SD_OWNER_MCU)
  {
    return 0;
  }
#endif
  return 1;
}

void ShimSdPower_init(void)
{
  sdHolds = 0;
}

void ShimSdPower_acquire(sdHold_t hold)
{
  sdHolds |= (uint16_t) hold;

  /* Does nothing while the card is on, or on a Shimmer3R while docked or on
   * USB-C. A Shimmer3 switches the rail whatever the dock, as every Shimmer3
   * caller did before; they all check the dock first. */
  LogAndStream_sdPowerOnForMcu();
}

void ShimSdPower_release(sdHold_t hold)
{
  /* A hold not held: a second release, or one after the dock or USB-C dropped
   * every hold. Nothing to give back, and no reason to switch anything. */
  if ((sdHolds & (uint16_t) hold) == 0)
  {
    return;
  }
  sdHolds &= (uint16_t) ~(uint16_t) hold;

  if (sdHolds == 0 && shimmerStatus.sdPowerOn && ShimSdPower_mayPowerOff())
  {
    LogAndStream_sdPowerOffForMcu();
  }
}

void ShimSdPower_dropAll(void)
{
  sdHolds = 0;
}

uint16_t ShimSdPower_holds(void)
{
  return sdHolds;
}
