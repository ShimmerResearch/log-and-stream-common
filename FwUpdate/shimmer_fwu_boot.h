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
 * timeout (about 65 s, set by the boot stage), so two starts take about two
 * minutes before the previous firmware answers again. */
#define FWU_TRIAL_MAX_STARTS 2U
#define FWU_BOOT_LOOP_LIMIT \
  10U /* starts in a row of a confirmed image that never got healthy */

/* What the boot stage found in one slot */
typedef struct
{
  bool valid;      /* header checks out, linked for this slot, CRC matches */
  uint32_t crc;    /* when valid */
  uint32_t length; /* when valid */
} fwu_slot_image_t;

typedef struct
{
  bool stBootloaderRequested; /* 0x09 or the button hold */
  bool externalPower;         /* USB power or docked */
  fwu_slot_image_t image[2];  /* [0] = FWU_SLOT_A, [1] = FWU_SLOT_B */
  uint32_t failedStarts; /* starts in a row that did not reach the healthy point */
  /* the ATTEMPT record for the trial could not be written at this reset: an
   * uncounted trial is never started, so the confirmed firmware runs instead */
  bool trialBlocked;
  /* a record could not be written at this reset, even after a compaction:
   * write nothing more, and start the confirmed firmware, else the fallback,
   * else any valid image. Only with nothing valid is it ST's bootloader or the
   * wait. */
  bool recordsBlocked;
  /* the trial slot the boot stage started last, if that start reached the
   * healthy point (the firmware cleared failedStarts); FWU_SLOT_NONE if not
   * known. A trial on record for that slot was confirmed, even if its CONFIRM
   * cannot be read. */
  fwu_slot_t healthyTrialSlot;
  /* the last reset came back from ST's bootloader (the hand-off's marker): an
   * image the records do not name was flashed there, whatever they lost */
  bool fromStBootloader;
} fwu_boot_inputs_t;

typedef enum
{
  /* jump to ST's system bootloader. Only ever with external power. */
  FWU_BOOT_ENTER_ST_BOOTLOADER,
  /* nothing to start and no power for ST's bootloader: Stop mode until USB
   * power, the dock or the button wakes the chip, then reset */
  FWU_BOOT_WAIT_FOR_POWER,
  /* write TRIAL(slot) for the image waiting to be tried; nothing is copied */
  FWU_BOOT_BEGIN_TRIAL,
  /* the image waiting to be tried is not there or is the running one:
   * write REJECT(slot) and RESULT(INCOMPLETE) */
  FWU_BOOT_REFUSE_INSTALL,
  /* write ATTEMPT(count), then start the trial slot */
  FWU_BOOT_START_TRIAL,
  /* write CONFIRM for the trial whose last start reached the healthy point but
   * whose CONFIRM cannot be read; the next decision starts it as confirmed */
  FWU_BOOT_CONFIRM_TRIAL,
  /* write TRIAL_FAILED; the next decision starts the confirmed firmware */
  FWU_BOOT_FAIL_TRIAL,
  /* write KNOWN(slot) for the image there: the other half of a full flash */
  FWU_BOOT_KEEP_AS_FALLBACK,
  /* write ADOPT(slot) for the image there, then start it: an image programmed
   * from outside (decision count 1: the boot stage writes the record with the
   * route, 3 ST's bootloader or 4 the dock, and zeroes the failed starts), or
   * the fallback when the confirmed firmware is damaged (count 0) */
  FWU_BOOT_ADOPT_AND_START,
  /* start the firmware in slot: the confirmed one, or, with recordsBlocked,
   * the best valid image, without writing anything */
  FWU_BOOT_START,
} fwu_boot_action_t;

typedef struct
{
  fwu_boot_action_t action;
  fwu_slot_t slot;
  uint8_t count; /* START_TRIAL: the value for the ATTEMPT record. ADOPT_AND_START:
                  * 1 for a new image flashed from outside (the record itself
                  * carries its route, 3 or 4), 0 for the fallback */
} fwu_boot_decision_t;

fwu_boot_decision_t ShimFwu_decide(const fwu_state_t *state, const fwu_boot_inputs_t *in);

/* What the boot stage brings to its loop at a reset, and what the loop tells it
 * to do with the hand-off block afterwards */
typedef struct
{
  /* in */
  bool stBootloaderRequested;  /* 0x09 or the button hold */
  bool (*externalPower)(void); /* read at each step */
  fwu_slot_image_t image[2];   /* [0] = FWU_SLOT_A, [1] = FWU_SLOT_B */
  uint32_t failedStarts;
  bool compactRequested;       /* the firmware's FWU_REQUEST_COMPACT */
  uint32_t pendingRecord;      /* the firmware's FWU_PENDING_..., or 0 */
  uint8_t outsideRoute;        /* fwu_route_t for a new image from outside */
  fwu_slot_t healthyTrialSlot; /* as in fwu_boot_inputs_t */
  /* out */
  bool compactRequestServed; /* clear the request: compacted, or nothing to compact */
  bool pendingRecordServed; /* clear it: written, or no longer applies */
  bool zeroFailedStarts;    /* the slot starts with a clean count */
} fwu_boot_run_t;

/* The boot stage's loop at a reset: compacts when asked or nearly full, writes
 * a record the firmware handed over, then asks ShimFwu_decide() and writes the
 * records it names until the answer is to start a slot (START, START_TRIAL or
 * ADOPT_AND_START, records written), to enter ST's bootloader, or to wait for
 * power. A record that will not write is compacted once and tried again; after
 * that nothing more is written at this reset (recordsBlocked). The boot stage
 * carries out the returned action. */
fwu_boot_decision_t ShimFwu_bootRun(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    fwu_state_t *state,
    fwu_boot_run_t *run);

#endif /* SHIMMER_FWU_BOOT_H */
