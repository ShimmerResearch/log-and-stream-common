/*
 * shimmer_fwu_boot.h
 *
 * DEV-699: what the boot stage does at a reset, decided from the update records
 * and a few facts the boot stage reads. A pure function, so the host tests can
 * walk every case; the boot stage carries out the action, writes the records it
 * names, scans again and asks again, until the action starts something.
 */

#ifndef SHIMMER_FWU_BOOT_H
#define SHIMMER_FWU_BOOT_H

#include <stdbool.h>
#include <stdint.h>

#include "shimmer_fwu_records.h"

/* Starts of a trial image before it is rolled back. Two keeps the worst case
 * short: a trial image that hangs in start-up is reset by the watchdog's first
 * timeout (about 65 s, set by the boot stage), so two starts and the copy back
 * take about 2 to 2.5 minutes before the previous firmware answers again. */
#define FWU_TRIAL_MAX_STARTS 2U
#define FWU_BOOT_LOOP_LIMIT \
  10U /* starts in a row of a confirmed image that never got healthy */

typedef struct
{
  bool stBootloaderRequested; /* 0x09 or the button hold, passed in RAM */
  bool externalPower;         /* USB power or docked */
  bool appValid;   /* the app slot's header checks out and its CRC matches */
  uint32_t appCrc; /* when appValid */
  uint32_t appLength;
  uint32_t failedStarts; /* starts in a row that did not reach the healthy point */
  /* the ATTEMPT record for a trial start could not be written: the trial is not
   * started, because a start the records do not count could repeat for ever */
  bool trialBlocked;
} fwu_boot_inputs_t;

typedef enum
{
  /* jump to ST's system bootloader. Only ever with external power. */
  FWU_BOOT_ENTER_ST_BOOTLOADER,
  /* nothing to start and no power for ST's bootloader: Stop mode until USB
   * power, the dock or the button wakes the chip, then reset */
  FWU_BOOT_WAIT_FOR_POWER,
  /* copy holding area `location` to the app slot and check it against the
   * area's CRC. Then TRIAL(location); on a mismatch INVALIDATE(location) and
   * RESULT(INCOMPLETE). */
  FWU_BOOT_INSTALL,
  /* an install with no copy of the confirmed firmware to fall back on: write
   * INVALIDATE(location) and RESULT(INCOMPLETE), install nothing */
  FWU_BOOT_REFUSE_INSTALL,
  /* write ATTEMPT(count), then start the trial image */
  FWU_BOOT_START_TRIAL,
  /* write TRIAL_FAILED; the next decision restores the confirmed firmware */
  FWU_BOOT_FAIL_TRIAL,
  /* copy holding area `location` (the confirmed copy) to the app slot and check
   * it against the confirmed CRC. On a mismatch INVALIDATE(location). */
  FWU_BOOT_RESTORE,
  /* write ADOPT for the app slot's image, then start it */
  FWU_BOOT_ADOPT_AND_START,
  /* start the confirmed firmware */
  FWU_BOOT_START,
} fwu_boot_action_t;

typedef struct
{
  fwu_boot_action_t action;
  fwu_loc_t location; /* INSTALL, REFUSE_INSTALL, RESTORE */
  uint8_t count;      /* START_TRIAL: the value for the ATTEMPT record */
} fwu_boot_decision_t;

fwu_boot_decision_t ShimFwu_decide(const fwu_state_t *state, const fwu_boot_inputs_t *in);

#endif /* SHIMMER_FWU_BOOT_H */
