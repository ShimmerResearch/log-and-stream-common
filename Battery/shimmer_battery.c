/*
 * battery.c
 *
 *  Created on: Jan 28, 2025
 *      Author: MarkNolan
 */

#include "shimmer_battery.h"

#include "log_and_stream_externs.h"
#include "log_and_stream_includes.h"

#include "hal_Board.h"

battAlarmInterval_t battAlarmInterval;

void ShimBatt_init(void)
{
  memset((uint8_t *) &batteryStatus, 0, sizeof(BattStatus));

  ShimBatt_setBattCritical(0);
  ShimBatt_resetBatteryCriticalCount();
  /* Reset to battery "charging"/"checking" LED indication on boot */
  ShimBatt_resetBatteryChargingStatus();
  ShimBatt_resetBatteryUndockedStatus();
}

void ShimBatt_updateStatus(uint16_t adc_battVal, uint16_t battValMV, uint8_t lm3658sdStat1, uint8_t lm3658sdStat2)
{
  batteryStatus.battStatusRaw.adcBattVal = adc_battVal;
  //Save charging chip status only if Shimmer is docked or USB is connected
  if (LogAndStream_isDockedOrUsbIn())
  {
    batteryStatus.battStatusRaw.rawBytes[2] = 0;
    batteryStatus.battStatusRaw.STAT1 = lm3658sdStat1;
    batteryStatus.battStatusRaw.STAT2 = lm3658sdStat2;
  }
  else
  {
    batteryStatus.battStatusRaw.rawBytes[2] = CHRG_CHIP_STATUS_UNKNOWN;
  }
  batteryStatus.battValMV = battValMV;

  /* Override the raw status byte if the battery voltage is too low */
  if (batteryStatus.battStatusRaw.rawBytes[2] == CHRG_CHIP_STATUS_SUSPENDED
      && batteryStatus.battValMV <= BATTERY_ERROR_VOLTAGE_MIN)
  {
    batteryStatus.battStatusRaw.rawBytes[2] = CHRG_CHIP_STATUS_BAD_BATTERY;
  }

  ShimBatt_rankBattUndockedVoltage();
  ShimBatt_rankBattChargingStatus();
  ShimBatt_determineChargingLedState();

  /* 10% Battery cutoff point - LogAndStream S3 v0.9.6 onwards and S3R.
   *
   * Not while docked or on USB: the battery cannot run out then. Readings taken
   * there are not counted either. The battery is read every 2 s while docked,
   * so a cell still under the cutoff as it charges, or a board with no battery,
   * would otherwise latch battCritical within three readings of the dock and
   * stop every recording at the next one. LogAndStream_setupDock() resets the
   * count, and the count now stays reset until the Shimmer is undocked. */
  if (ShimConfig_getStoredConfig()->lowBatteryAutoStop && !LogAndStream_isDockedOrUsbIn()
      && (batteryStatus.battStatusRaw.adcBattVal < BATT_CUTOFF_3_65VOLTS))
  {
    ShimBatt_incrementBatteryCriticalCount();
    if (ShimBatt_checkIfBatteryCritical() && shimmerStatus.sensing)
    {
      ShimTask_setStopSensing();
    }
  }
}

void ShimBatt_rankBattUndockedVoltage(void)
{
  if (batteryStatus.battStat == BATT_MID)
  {
    if (batteryStatus.battStatusRaw.adcBattVal < BATT_MID_MIN)
    {
      batteryStatus.battStat = BATT_LOW;
    }
    else if (batteryStatus.battStatusRaw.adcBattVal < BATT_MID_MAX)
    {
      batteryStatus.battStat = BATT_MID;
    }
    else
    {
      batteryStatus.battStat = BATT_HIGH;
    }
  }
  else if (batteryStatus.battStat == BATT_LOW)
  {
    if (batteryStatus.battStatusRaw.adcBattVal < BATT_LOW_MAX)
    {
      batteryStatus.battStat = BATT_LOW;
    }
    else if (batteryStatus.battStatusRaw.adcBattVal < BATT_MID_MAX)
    {
      batteryStatus.battStat = BATT_MID;
    }
    else
    {
      batteryStatus.battStat = BATT_HIGH;
    }
  }
  else
  { //high
    if (batteryStatus.battStatusRaw.adcBattVal < BATT_MID_MIN)
    {
      batteryStatus.battStat = BATT_LOW;
    }
    else if (batteryStatus.battStatusRaw.adcBattVal < BATT_HIGH_MIN)
    {
      batteryStatus.battStat = BATT_MID;
    }
    else
    {
      batteryStatus.battStat = BATT_HIGH;
    }
  }

  ShimBatt_determineUndockedLedState();
}

void ShimBatt_rankBattChargingStatus(void)
{
  if (batteryStatus.battValMV > BATTERY_ERROR_VOLTAGE_MAX)
  {
    batteryStatus.battChargingStatus = CHARGING_STATUS_CHECKING;
  }
  else
  {
    switch (batteryStatus.battStatusRaw.rawBytes[2])
    {
      case CHRG_CHIP_STATUS_SUSPENDED:
        batteryStatus.battChargingStatus = CHARGING_STATUS_SUSPENDED;
        break;
      case CHRG_CHIP_STATUS_FULLY_CHARGED:
        batteryStatus.battChargingStatus = CHARGING_STATUS_FULLY_CHARGED;
        break;
      case CHRG_CHIP_STATUS_PRECONDITIONING:
        batteryStatus.battChargingStatus = CHARGING_STATUS_CHARGING;
        break;
      case CHRG_CHIP_STATUS_BAD_BATTERY:
        batteryStatus.battChargingStatus = CHARGING_STATUS_BAD_BATTERY;
        break;
      case CHRG_CHIP_STATUS_UNKNOWN:
        batteryStatus.battChargingStatus = CHARGING_STATUS_UNKNOWN;
        break;
      default:
        batteryStatus.battChargingStatus = CHARGING_STATUS_ERROR;
        break;
    }
  }
}

void ShimBatt_determineChargingLedState(void)
{
  batteryStatus.battStatLedFlash = 0;
  if (LogAndStream_isDockedOrUsbIn())
  {
    if (batteryStatus.battChargingStatus == CHARGING_STATUS_SUSPENDED)
    {
#if defined(SHIMMER3)
      batteryStatus.battStatLedCharging = LED_LWR_YELLOW;
#elif defined(SHIMMER3R)
      batteryStatus.battStatLedCharging = LED_RGB_YELLOW;
#endif
    }
    else if (batteryStatus.battChargingStatus == CHARGING_STATUS_BAD_BATTERY
        || batteryStatus.battChargingStatus == CHARGING_STATUS_ERROR)
    {
#if defined(SHIMMER3)
      batteryStatus.battStatLedCharging = LED_LWR_RED;
#elif defined(SHIMMER3R)
      batteryStatus.battStatLedCharging = LED_RGB_RED;
#endif
      batteryStatus.battStatLedFlash = 1;
    }
    else if (batteryStatus.battChargingStatus == CHARGING_STATUS_CHECKING
        || batteryStatus.battChargingStatus == CHARGING_STATUS_CHARGING)
    {
#if defined(SHIMMER3)
      batteryStatus.battStatLedCharging = LED_LWR_RED;
#elif defined(SHIMMER3R)
      batteryStatus.battStatLedCharging = LED_RGB_RED;
#endif
    }
    else if (batteryStatus.battChargingStatus == CHARGING_STATUS_FULLY_CHARGED)
    {
#if defined(SHIMMER3)
      batteryStatus.battStatLedCharging = LED_LWR_GREEN;
#elif defined(SHIMMER3R)
      batteryStatus.battStatLedCharging = LED_RGB_GREEN;
#endif
    }
    else
    {
      //Unknown charging status: This case occurs when the charging status does not match any known state.
      //To avoid displaying incorrect or misleading information to the user, all LEDs are turned off.
#if defined(SHIMMER3)
      batteryStatus.battStatLedCharging = LED_ALL_OFF;
#elif defined(SHIMMER3R)
      batteryStatus.battStatLedCharging = LED_RGB_ALL_OFF;
#endif
    }
  }
}

void ShimBatt_determineUndockedLedState(void)
{
  switch (batteryStatus.battStat)
  {
    case BATT_LOW:
#if defined(SHIMMER3)
      batteryStatus.battStatLed = LED_LWR_RED;
#elif defined(SHIMMER3R)
      batteryStatus.battStatLed = LED_RGB_RED;
#endif
      break;
    case BATT_MID:
#if defined(SHIMMER3)
      batteryStatus.battStatLed = LED_LWR_YELLOW;
#elif defined(SHIMMER3R)
      batteryStatus.battStatLed = LED_RGB_YELLOW;
#endif
      break;
    case BATT_HIGH:
#if defined(SHIMMER3)
      batteryStatus.battStatLed = LED_LWR_GREEN;
#elif defined(SHIMMER3R)
      batteryStatus.battStatLed = LED_RGB_GREEN;
#endif
      break;
    default:
#if defined(SHIMMER3)
      batteryStatus.battStatLed = LED_LWR_RED;
#elif defined(SHIMMER3R)
      batteryStatus.battStatLed = LED_RGB_RED;
#endif
      break;
  }
}

/**
 * @brief Resets the battery charging status to an unknown state.
 *
 * This function is used to reset the charging status of the battery to
 * CHARGING_STATUS_UNKNOWN. It also updates the charging LED state to
 * reflect this change. This function should be called when the charging
 * status needs to be re-evaluated, such as during initialization or when
 * the charging state is uncertain.
 */
void ShimBatt_resetBatteryChargingStatus(void)
{
  batteryStatus.battStatusRaw.rawBytes[2] = CHRG_CHIP_STATUS_UNKNOWN;
  batteryStatus.battChargingStatus = CHARGING_STATUS_UNKNOWN;
  ShimBatt_determineChargingLedState();
}

void ShimBatt_resetBatteryUndockedStatus(void)
{
  batteryStatus.battStat = BATT_MID;
  ShimBatt_determineUndockedLedState();
}

void ShimBatt_setBatteryInterval(battAlarmInterval_t value)
{
  battAlarmInterval = value;
}

battAlarmInterval_t ShimBatt_getBatteryInterval(void)
{
  return battAlarmInterval;
}

#if defined(SHIMMER3)
uint32_t ShimBatt_getBatteryIntervalTicks(void)
{
  return battAlarmInterval == BATT_INTERVAL_SECS_DOCKED ? BATT_INTERVAL_TICKS_DOCKED :
                                                          BATT_INTERVAL_TICKS_UNDOCKED;
}
#endif

void ShimBatt_resetBatteryCriticalCount(void)
{
  batteryStatus.battCriticalCount = 0;
}

void ShimBatt_incrementBatteryCriticalCount(void)
{
  batteryStatus.battCriticalCount++;
}

void ShimBatt_setBattCritical(uint8_t state)
{
  batteryStatus.battCritical = state;
}

uint8_t ShimBatt_checkIfBatteryCritical(void)
{
  if (batteryStatus.battCriticalCount > 2)
  {
    ShimBatt_setBattCritical(1);
  }
  return batteryStatus.battCritical;
}
