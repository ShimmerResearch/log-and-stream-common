/*
 * shimmer_fwu_boot.h
 *
 * DEV-699: what the boot stage does at a reset, decided from the update records
 * and a few facts the boot stage reads. ShimFwu_decide() is a pure function, so
 * the host tests can walk every case; ShimFwu_bootRun() is the boot stage's
 * loop around it (carry out the action, write the records it names, scan again
 * and ask again, until the action starts something), here so the host tests
 * run it too, against a simulated flash.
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
/* Tries of one copy into the app slot at a reset, before the boot stage gives
 * up on copying until the next reset */
#define FWU_COPY_TRIES_PER_RESET 2U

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
  /* a record could not be written at this reset, even after a compaction:
   * write nothing more. Start the confirmed firmware if it is in the app slot,
   * else any valid image the records do not reject, else restore the confirmed
   * firmware (a copy writes no record). Only with nothing to start is it ST's
   * bootloader or the wait. */
  bool recordsBlocked;
  /* writing the app slot failed at this reset (an erase, a write, or the check
   * after the copy): no more copies until the next reset */
  bool copyBlocked;
} fwu_boot_inputs_t;

typedef enum
{
  /* jump to ST's system bootloader. Only ever with external power. */
  FWU_BOOT_ENTER_ST_BOOTLOADER,
  /* nothing to start and no power for ST's bootloader: Stop mode until USB
   * power, the dock or the button wakes the chip, then reset */
  FWU_BOOT_WAIT_FOR_POWER,
  /* check the confirmed copy, then copy holding area `location` to the app
   * slot (its source checked first) and write TRIAL(location). A source that
   * fails its check is INVALIDATEd with RESULT(INCOMPLETE); a failure writing
   * the app slot invalidates nothing. */
  FWU_BOOT_INSTALL,
  /* an install with no copy of the confirmed firmware to fall back on: write
   * INVALIDATE(location) and RESULT(INCOMPLETE), install nothing */
  FWU_BOOT_REFUSE_INSTALL,
  /* write ATTEMPT(count), then start the trial image */
  FWU_BOOT_START_TRIAL,
  /* write TRIAL_FAILED; the next decision restores the confirmed firmware */
  FWU_BOOT_FAIL_TRIAL,
  /* copy holding area `location` (the confirmed copy) to the app slot. A copy
   * that fails its check is INVALIDATEd; a failure writing the app slot
   * invalidates nothing. */
  FWU_BOOT_RESTORE,
  /* write ADOPT for the app slot's image, then start it. count 1: a new image
   * programmed from outside, which starts with a clean count of failed
   * starts */
  FWU_BOOT_ADOPT_AND_START,
  /* start the image in the app slot: the confirmed firmware or, with
   * recordsBlocked, the best one left, without writing anything */
  FWU_BOOT_START,
} fwu_boot_action_t;

typedef struct
{
  fwu_boot_action_t action;
  fwu_loc_t location; /* INSTALL, REFUSE_INSTALL, RESTORE */
  uint8_t count;      /* START_TRIAL: the value for the ATTEMPT record;
                       * ADOPT_AND_START:      1 for a new image from outside */
} fwu_boot_decision_t;

fwu_boot_decision_t ShimFwu_decide(const fwu_state_t *state, const fwu_boot_inputs_t *in);

/* Is crc an image the records know about, other than the confirmed firmware:
 * a failed trial, the trial image, or a checked image in a holding area (ready
 * to install, the trial's source, a copy)? Such an image is never adopted. An
 * unfinished download or backup does not count: the boot stage never copies
 * one, so an image with its CRC in the app slot was flashed from outside. */
bool ShimFwu_namedByRecords(const fwu_state_t *state, uint32_t crc);

/* The copy into the app slot, as the boot stage reports it */
typedef enum
{
  FWU_COPY_OK = 0,
  FWU_COPY_SOURCE_BAD, /* the source failed its check before anything was erased */
  FWU_COPY_FAILED,     /* erasing, writing or checking the app slot failed */
} fwu_copy_result_t;

/* What the boot stage brings to its loop at a reset, and what the loop tells it
 * to do with the hand-off block afterwards */
typedef struct
{
  /* in */
  bool stBootloaderRequested;  /* 0x09 or the button hold */
  bool (*externalPower)(void); /* read at each step */
  /* the image in the app slot: header, stack pointer, reset vector and CRC */
  bool (*appImage)(uint32_t *crc, uint32_t *length);
  /* the image at addr (a holding area) reads back with this length and CRC */
  bool (*areaIntact)(uint32_t addr, uint32_t length, uint32_t crc);
  /* copies length bytes at from into the app slot: the source checked against
   * crc first, then the app slot erased, written and checked */
  fwu_copy_result_t (*copyToApp)(uint32_t from, uint32_t length, uint32_t crc);
  uint32_t failedStarts;
  bool compactRequested;  /* the firmware's FWU_REQUEST_COMPACT */
  uint32_t pendingRecord; /* the firmware's FWU_PENDING_..., or 0 */
  /* out */
  bool compactRequestServed; /* clear the request: compacted, or nothing to compact */
  bool pendingRecordServed; /* clear it: written, or no longer applies */
  bool zeroFailedStarts;    /* the image starts with a clean count */
} fwu_boot_run_t;

/* The boot stage's loop at a reset: compacts when asked or nearly full, writes
 * a record the firmware handed over, then asks ShimFwu_decide() and carries out
 * its answer - copies and the records they call for - until the answer is to
 * start the image in the app slot (START, START_TRIAL or ADOPT_AND_START,
 * records written), to enter ST's bootloader, or to wait for power. A record
 * that will not write is compacted once and tried again; after that nothing
 * more is written at this reset (recordsBlocked). The boot stage carries out
 * the returned action. */
fwu_boot_decision_t ShimFwu_bootRun(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    fwu_state_t *state,
    fwu_boot_run_t *run);

#endif /* SHIMMER_FWU_BOOT_H */
