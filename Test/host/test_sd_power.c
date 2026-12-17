/*
 * Host-side test for SDCard/shimmer_sd_power.c: who holds the SD card, and so
 * whether the MCU may switch it off (DEV-1746).
 *
 * Built against the stub platform in Test/host/stubs - see stubs/README.md.
 * Run by .github/workflows/host-tests.yml.
 *
 * WHAT THIS IS FOR. Every user of the card takes a hold before it touches
 * FatFs, and gives it back after. The card is switched off only when the last
 * hold goes, and never while the card is not the MCU's or a recording may be
 * using it. Before this, each user decided for itself: the SD file transfer
 * switched the card off at every disconnect whatever it found, from the UART
 * ISR, and the next user to restore only the rail stalled in the card driver
 * for minutes (DEV-1742). Each case below fails with the rule it names taken
 * out of the module.
 *
 * Board_sd2Mcu(), Board_setSdPower() and LogAndStream_sdPowerOffForMcu() are
 * counted, not run. The power-on between them and the module is the real
 * LogAndStream_sdPowerOnForMcu() (log_and_stream_externs.h): the full bring-up
 * on Shimmer3R, the rail on Shimmer3.
 *
 * Built TWICE, once per platform: the power-on differs, and only a Shimmer3R
 * has USB-C and an SD owner to guard.
 *
 * WHY THE GUARD BELOW - do not remove it. Both consuming firmware projects add
 * this repository as a source-path root with no exclusions, so every .c file
 * under it is compiled into the firmware. This file defines main(). Only the
 * host-test build passes -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include <stdint.h>
#include <stdio.h>

#include "host_stubs.h"
#include "host_test.h"
#include "log_and_stream_includes.h"

#if defined(SHIMMER3)
#define PLATFORM_NAME "Shimmer3"
#else
#define PLATFORM_NAME "Shimmer3R"
#endif

/* ---- the card's power, counted ------------------------------------------- */

static uint32_t railOns;   /* Board_setSdPower(1) */
static uint32_t bringUps;  /* Board_sd2Mcu() */
static uint32_t powerOffs; /* LogAndStream_sdPowerOffForMcu() */

void Board_setSdPower(uint8_t state)
{
  if (state)
  {
    railOns++;
  }
  shimmerStatus.sdPowerOn = state;
}

void Board_sd2Mcu(void)
{
  bringUps++;
  shimmerStatus.sdPowerOn = 1;
}

void LogAndStream_sdPowerOffForMcu(void)
{
  powerOffs++;
  shimmerStatus.sdPowerOn = 0;
}

static uint32_t powerOns(void)
{
  return railOns + bringUps;
}

/* Undocked and idle, the card the MCU's and as given, nothing holding it */
static void unitUndocked(uint8_t cardOn)
{
  hostStub_reset();
#if defined(SHIMMER3R)
  shimmerStatus.sdOwner = SD_OWNER_MCU;
#endif
  shimmerStatus.sdInserted = 1;
  shimmerStatus.sdPowerOn = cardOn;
  railOns = 0;
  bringUps = 0;
  powerOffs = 0;
  ShimSdPower_init();
}

/* ---- cases ----------------------------------------------------------------- */

/* A card that is off is switched on by the first hold, the platform's way, and
 * off by the last release */
static void test_a_hold_powers_a_card_that_is_off(void)
{
  testCase("test_a_hold_powers_a_card_that_is_off");
  unitUndocked(0);

  ShimSdPower_acquire(SD_HOLD_CALIB_FILE);
  expectU("the card is on", shimmerStatus.sdPowerOn, 1);
#if defined(SHIMMER3R)
  expectU("by the full bring-up", bringUps, 1);
  expectU("not the rail alone", railOns, 0);
#else
  expectU("by the rail", railOns, 1);
  expectU("no bring-up", bringUps, 0);
#endif
  expectU("the hold is taken", ShimSdPower_holds(), SD_HOLD_CALIB_FILE);

  ShimSdPower_release(SD_HOLD_CALIB_FILE);
  expectU("the last release switches it off", powerOffs, 1);
  expectU("the card is off", shimmerStatus.sdPowerOn, 0);
  expectU("no hold left", ShimSdPower_holds(), 0);
}

/* A card that is on is never switched on again, and a second hold costs nothing */
static void test_a_card_that_is_on_is_left_on(void)
{
  testCase("test_a_card_that_is_on_is_left_on");
  unitUndocked(1);

  ShimSdPower_acquire(SD_HOLD_UNDOCKED);
  ShimSdPower_acquire(SD_HOLD_CFG_READ);
  expectU("no power-on", powerOns(), 0);
  expectU("both holds taken", ShimSdPower_holds(), SD_HOLD_UNDOCKED | SD_HOLD_CFG_READ);
}

/* While another user holds the card, a release leaves it on. This is the
 * undock's hold in normal use: the card stays on from undock to dock, as it
 * always has. */
static void test_another_hold_keeps_the_card_on(void)
{
  testCase("test_another_hold_keeps_the_card_on");
  unitUndocked(0);

  ShimSdPower_acquire(SD_HOLD_INFO_SYNC);
  ShimSdPower_acquire(SD_HOLD_CFG_WRITE);
  ShimSdPower_release(SD_HOLD_CFG_WRITE);
  expectU("the sync still holds it: not switched off", powerOffs, 0);
  expectU("one power-on for both", powerOns(), 1);

  ShimSdPower_acquire(SD_HOLD_CALIB_FILE);
  expectU("a card that is on: no second power-on", powerOns(), 1);
  ShimSdPower_release(SD_HOLD_CALIB_FILE);
  expectU("still held by the sync", powerOffs, 0);

  ShimSdPower_release(SD_HOLD_INFO_SYNC);
  expectU("the sync's release was the last", powerOffs, 1);
}

/* A hold is a bit, not a count: taking it twice and giving it back once is
 * enough, and giving back one not held does nothing - above all, it never
 * switches off a card someone else has on without a hold */
static void test_holds_are_bits_not_counts(void)
{
  testCase("test_holds_are_bits_not_counts");
  unitUndocked(0);

  ShimSdPower_acquire(SD_HOLD_FILE_TRANSFER);
  ShimSdPower_acquire(SD_HOLD_FILE_TRANSFER);
  ShimSdPower_release(SD_HOLD_FILE_TRANSFER);
  expectU("one release ends a hold taken twice", powerOffs, 1);

  /* On, and held by nobody: a card the log left on after its stop */
  shimmerStatus.sdPowerOn = 1;
  powerOffs = 0;
  ShimSdPower_release(SD_HOLD_FILE_TRANSFER);
  ShimSdPower_release(SD_HOLD_CALIB_FILE);
  expectU("releases of holds not held: nothing switched off", powerOffs, 0);
  expectU("the card is still on", shimmerStatus.sdPowerOn, 1);
}

/* The last release switches nothing off while sensing or logging, whatever the
 * holds say: a user that misses its acquire must not take the card from under a
 * recording */
static void test_never_off_under_a_recording(void)
{
  testCase("test_never_off_under_a_recording");

  unitUndocked(0);
  ShimSdPower_acquire(SD_HOLD_CFG_READ);
  shimmerStatus.sensing = 1;
  ShimSdPower_release(SD_HOLD_CFG_READ);
  expectU("sensing: not switched off", powerOffs, 0);
  expectU("but the hold is given back", ShimSdPower_holds(), 0);

  unitUndocked(0);
  ShimSdPower_acquire(SD_HOLD_CFG_READ);
  shimmerStatus.sdLogging = 1;
  ShimSdPower_release(SD_HOLD_CFG_READ);
  expectU("logging: not switched off", powerOffs, 0);
}

/* Docked, and on a Shimmer3R on USB-C or with another owner, the card is not
 * the MCU's to switch */
static void test_never_off_when_not_the_mcus(void)
{
  testCase("test_never_off_when_not_the_mcus");

  unitUndocked(1);
  ShimSdPower_acquire(SD_HOLD_CALIB_FILE);
  shimmerStatus.docked = 1;
  ShimSdPower_release(SD_HOLD_CALIB_FILE);
  expectU("docked: not switched off", powerOffs, 0);

#if defined(SHIMMER3R)
  unitUndocked(1);
  ShimSdPower_acquire(SD_HOLD_CALIB_FILE);
  shimmerStatus.usbPluggedIn = 1;
  ShimSdPower_release(SD_HOLD_CALIB_FILE);
  expectU("USB-C: not switched off", powerOffs, 0);

  unitUndocked(1);
  ShimSdPower_acquire(SD_HOLD_CALIB_FILE);
  shimmerStatus.sdOwner = SD_OWNER_DOCK;
  ShimSdPower_release(SD_HOLD_CALIB_FILE);
  expectU("the dock's: not switched off", powerOffs, 0);

  /* Nor is it brought up behind the host's back */
  unitUndocked(0);
  shimmerStatus.docked = 1;
  ShimSdPower_acquire(SD_HOLD_CALIB_FILE);
  shimmerStatus.docked = 0;
  shimmerStatus.usbPluggedIn = 1;
  ShimSdPower_acquire(SD_HOLD_CFG_READ);
  expectU("docked or on USB-C: no bring-up", powerOns(), 0);
#endif
}

/* The dock or USB-C taking the card drops every hold and switches nothing: the
 * hand-over drives the card itself. A user that gives its hold back afterwards
 * switches nothing either. */
static void test_a_handover_drops_every_hold(void)
{
  testCase("test_a_handover_drops_every_hold");
  unitUndocked(0);

  ShimSdPower_acquire(SD_HOLD_UNDOCKED);
  ShimSdPower_acquire(SD_HOLD_LOGGING);
  shimmerStatus.docked = 1;
  ShimSdPower_dropAll();
  expectU("no hold left", ShimSdPower_holds(), 0);
  expectU("nothing switched off", powerOffs, 0);

  /* Back undocked, the card on again from the undock's bring-up, and the
   * dropped log's close comes late */
  shimmerStatus.docked = 0;
  ShimSdPower_release(SD_HOLD_LOGGING);
  expectU("a late release of a dropped hold: nothing switched off", powerOffs, 0);
}

int main(void)
{
  printf("shimmer_sd_power host tests (" PLATFORM_NAME ")\n\n");
  hostTestSilenceUnused();

  test_a_hold_powers_a_card_that_is_off();
  test_a_card_that_is_on_is_left_on();
  test_another_hold_keeps_the_card_on();
  test_holds_are_bits_not_counts();
  test_never_off_under_a_recording();
  test_never_off_when_not_the_mcus();
  test_a_handover_drops_every_hold();

  return hostTestReport("shimmer_sd_power (" PLATFORM_NAME ")");
}

#endif /* SHIMMER_HOST_TEST */
