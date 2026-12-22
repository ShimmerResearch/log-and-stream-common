/*
 * shimmer_fwu_boot.c
 *
 * See shimmer_fwu_boot.h. The order of the checks is the design:
 *
 *   1. a request for ST's bootloader, with external power
 *   2. an install that is pending: put that slot on trial
 *   3. a trial that is on: confirm it if its last start reached the healthy
 *      point (its CONFIRM lost), else start it again, or fail it after
 *      FWU_TRIAL_MAX_STARTS starts
 *   4. a valid image no record names (programmed from outside): adopt it,
 *      slot A first. When both slots hold one (a full flash), slot B is kept
 *      as the fallback and slot A adopted.
 *   5. the confirmed firmware, if its slot is valid
 *   6. the fallback, if the confirmed firmware is damaged
 *   7. a valid image the records reject, as a last resort
 *   8. nothing valid: ST's bootloader with external power, else wait for it
 *
 * When a record will not write even after a compaction (recordsBlocked), the
 * boot stage writes nothing more at this reset: it starts the confirmed
 * firmware, else the fallback, else any valid image the records neither reject
 * nor hold as an unchecked download, slot A first, and goes to ST's bootloader
 * or waits only when nothing valid is left.
 *
 * A confirmed image that has started FWU_BOOT_LOOP_LIMIT times in a row without
 * reaching the healthy point goes to ST's bootloader, but only with external
 * power: on battery it keeps starting, because it may still partly work. A new
 * image from outside (step 4) is not held to the count its predecessor left:
 * it is adopted and started, and the boot stage zeroes the count for it.
 */

#include "shimmer_fwu_boot.h"

#if defined(SHIMMER3R) || defined(SHIMMER_HOST_TEST)

#include <string.h>

#include "shimmer_fwu_handoff.h"

static fwu_boot_decision_t make(fwu_boot_action_t action, fwu_slot_t slot, uint8_t count)
{
  fwu_boot_decision_t d;

  d.action = action;
  d.slot = slot;
  d.count = count;
  return d;
}

static const fwu_slot_image_t *image(const fwu_boot_inputs_t *in, fwu_slot_t slot)
{
  return &in->image[(slot == FWU_SLOT_B) ? 1 : 0];
}

/* The slot holds a valid image, and it is the one the records name there */
static bool holdsNamed(const fwu_state_t *state, const fwu_boot_inputs_t *in, fwu_slot_t slot)
{
  const fwu_slot_image_t *img = image(in, slot);

  return img->valid && ShimFwu_slotNamed(state, slot, img->crc);
}

/* The slot holds a valid image no record names */
static bool holdsUnnamed(const fwu_state_t *state, const fwu_boot_inputs_t *in, fwu_slot_t slot)
{
  const fwu_slot_image_t *img = image(in, slot);

  return img->valid && !ShimFwu_slotNamed(state, slot, img->crc);
}

static fwu_boot_decision_t
startOrLeaveCount(const fwu_boot_inputs_t *in, fwu_boot_action_t start, fwu_slot_t slot, uint8_t count)
{
  if (in->failedStarts >= FWU_BOOT_LOOP_LIMIT && in->externalPower)
  {
    return make(FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_SLOT_NONE, 0U);
  }
  return make(start, slot, count);
}

static fwu_boot_decision_t
startOrLeave(const fwu_boot_inputs_t *in, fwu_boot_action_t start, fwu_slot_t slot)
{
  return startOrLeaveCount(in, start, slot, 0U);
}

fwu_boot_decision_t ShimFwu_decide(const fwu_state_t *state, const fwu_boot_inputs_t *in)
{
  /* 1 */
  if (in->stBootloaderRequested && in->externalPower)
  {
    return make(FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_SLOT_NONE, 0U);
  }

  /* the records cannot be written at this reset: start the best valid image */
  if (in->recordsBlocked)
  {
    if (state->confirmedSlot != FWU_SLOT_NONE
        && holdsNamed(state, in, (fwu_slot_t) state->confirmedSlot))
    {
      return startOrLeave(in, FWU_BOOT_START, (fwu_slot_t) state->confirmedSlot);
    }
    for (uint8_t i = 0U; i < 2U; i++)
    {
      fwu_slot_t slot = (i == 0U) ? FWU_SLOT_A : FWU_SLOT_B;
      const fwu_slot_state_t *s = ShimFwu_slotState(state, slot);

      if (s->status == FWU_SLOT_FALLBACK && holdsNamed(state, in, slot))
      {
        return startOrLeave(in, FWU_BOOT_START, slot);
      }
    }
    for (uint8_t i = 0U; i < 2U; i++)
    {
      fwu_slot_t slot = (i == 0U) ? FWU_SLOT_A : FWU_SLOT_B;
      const fwu_slot_state_t *s = ShimFwu_slotState(state, slot);

      /* never one the records reject (a failed trial or a refused image), nor
       * a download End never checked. One waiting for its trial, or on trial,
       * can be started: End checked it, and nothing better is left, but the
       * start is not counted (SHIMMER3R_FIRMWARE_UPDATE.md section 5) */
      bool named = s->crc == image(in, slot)->crc;
      if (image(in, slot)->valid && !(named && s->status == FWU_SLOT_REJECTED)
          && !(named && s->status == FWU_SLOT_DOWNLOADING))
      {
        return startOrLeave(in, FWU_BOOT_START, slot);
      }
    }
    return in->externalPower ? make(FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_SLOT_NONE, 0U) :
                               make(FWU_BOOT_WAIT_FOR_POWER, FWU_SLOT_NONE, 0U);
  }

  /* 2: the image must still be there, and must not be the confirmed one */
  if (state->installPending)
  {
    fwu_slot_t slot = (fwu_slot_t) state->installSlot;

    if (slot != state->confirmedSlot && holdsNamed(state, in, slot))
    {
      return make(FWU_BOOT_BEGIN_TRIAL, slot, 0U);
    }
    return make(FWU_BOOT_REFUSE_INSTALL, slot, 0U);
  }

  /* 3 */
  if (state->trialActive && !in->trialBlocked)
  {
    fwu_slot_t slot = (fwu_slot_t) state->trialSlot;

    /* its last start reached the healthy point: confirmed, even with the
     * CONFIRM record lost (a start of it was counted, so it has run) */
    if (state->attempts != 0U && in->healthyTrialSlot == slot && holdsNamed(state, in, slot))
    {
      return make(FWU_BOOT_CONFIRM_TRIAL, slot, 0U);
    }
    if (holdsNamed(state, in, slot) && state->attempts < FWU_TRIAL_MAX_STARTS)
    {
      return make(FWU_BOOT_START_TRIAL, slot, (uint8_t) (state->attempts + 1U));
    }
    return make(FWU_BOOT_FAIL_TRIAL, slot, 0U);
  }

  /* 4: a new image starts with a clean count. The failed starts so far were
   * the previous firmware's (a crash loop that the outside flash is meant to
   * end), so the loop limit is not applied here, and the boot stage clears the
   * count before it starts the new image.
   * Unless a record could not be read: an image they do not name may then be
   * one they named (the previous firmware, or one that failed its trial), so
   * beside a good confirmed image it is kept as the fallback, not started.
   * One flashed through ST's bootloader is new, whatever was lost, and is
   * adopted as before. */
  if (state->entrySkipped && !in->fromStBootloader && state->confirmedSlot != FWU_SLOT_NONE)
  {
    fwu_slot_t confirmed = (fwu_slot_t) state->confirmedSlot;
    fwu_slot_t other = ShimFwu_otherSlot(confirmed);

    if (holdsNamed(state, in, confirmed) && holdsUnnamed(state, in, other))
    {
      return make(FWU_BOOT_KEEP_AS_FALLBACK, other, 0U);
    }
  }
  if (holdsUnnamed(state, in, FWU_SLOT_A))
  {
    if (holdsUnnamed(state, in, FWU_SLOT_B))
    {
      return make(FWU_BOOT_KEEP_AS_FALLBACK, FWU_SLOT_B, 0U);
    }
    return make(FWU_BOOT_ADOPT_AND_START, FWU_SLOT_A, 1U);
  }
  if (holdsUnnamed(state, in, FWU_SLOT_B))
  {
    return make(FWU_BOOT_ADOPT_AND_START, FWU_SLOT_B, 1U);
  }

  /* 5 */
  if (state->confirmedSlot != FWU_SLOT_NONE
      && holdsNamed(state, in, (fwu_slot_t) state->confirmedSlot))
  {
    return startOrLeave(in, FWU_BOOT_START, (fwu_slot_t) state->confirmedSlot);
  }

  /* 6 */
  for (uint8_t i = 0U; i < 2U; i++)
  {
    fwu_slot_t slot = (i == 0U) ? FWU_SLOT_A : FWU_SLOT_B;
    const fwu_slot_state_t *s = ShimFwu_slotState(state, slot);

    if (s->status == FWU_SLOT_FALLBACK && holdsNamed(state, in, slot))
    {
      return startOrLeave(in, FWU_BOOT_ADOPT_AND_START, slot);
    }
  }

  /* 7, last resort: a valid image the records reject is better than none.
   * A good image is rejected only if a record about it could not be read
   * (its CONFIRM, say); one that really fails keeps failing, and with
   * external power the start limit then sends the unit to ST's bootloader */
  for (uint8_t i = 0U; i < 2U; i++)
  {
    fwu_slot_t slot = (i == 0U) ? FWU_SLOT_A : FWU_SLOT_B;
    const fwu_slot_state_t *s = ShimFwu_slotState(state, slot);

    if (s->status == FWU_SLOT_REJECTED && holdsNamed(state, in, slot))
    {
      /* adopted (count 0: not an update), so the records name a confirmed
       * slot again and the firmware can be updated from it */
      return startOrLeave(in, FWU_BOOT_ADOPT_AND_START, slot);
    }
  }

  /* 8 */
  if (in->externalPower)
  {
    return make(FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_SLOT_NONE, 0U);
  }
  return make(FWU_BOOT_WAIT_FOR_POWER, FWU_SLOT_NONE, 0U);
}

/* ---- the boot stage's loop ------------------------------------------------- */

#define MAX_STEPS_PER_RESET 10U

static bool record(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    fwu_rec_type_t type,
    fwu_slot_t slot,
    uint8_t count,
    uint32_t crc,
    uint32_t len)
{
  return ShimFwu_append(ops, store, type, slot, count, crc, len);
}

/* Writes the record the firmware could not (shimmer_fwu_handoff.h). Returns
 * false only if the write itself failed; a record that no longer applies is
 * dropped. */
static bool writePendingRecord(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    const fwu_state_t *state,
    const fwu_boot_run_t *run)
{
  uint32_t pending = run->pendingRecord;
  uint32_t tag = pending & FWU_PENDING_TAG_MASK;

  if (tag == FWU_PENDING_CONFIRM && state->trialActive)
  {
    fwu_slot_t slot = (fwu_slot_t) state->trialSlot;
    const fwu_slot_state_t *t = ShimFwu_slotState(state, slot);
    const fwu_slot_image_t *img = &run->image[(slot == FWU_SLOT_B) ? 1 : 0];

    /* the trial image the firmware confirmed, still in its slot */
    if (t != NULL && img->valid && img->crc == t->crc
        && (t->crc & 0xFFFFU) == (pending & 0xFFFFU))
    {
      return record(ops, store, FWU_REC_CONFIRM, slot, 0U, t->crc, t->length);
    }
  }
  else if (tag == FWU_PENDING_RESULT)
  {
    return record(ops, store, FWU_REC_RESULT, FWU_SLOT_NONE,
        (uint8_t) (pending & 0xFFU), 0U, 0U);
  }
  return true;
}

fwu_boot_decision_t ShimFwu_bootRun(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    fwu_state_t *state,
    fwu_boot_run_t *run)
{
  bool trialBlocked = false;
  bool recordsBlocked = false;
  bool compacted = false;
  bool compactRequested = run->compactRequested;
  bool pendingLeft = run->pendingRecord != 0U;

  run->compactRequestServed = false;
  run->pendingRecordServed = false;
  run->zeroFailedStarts = false;

  for (uint32_t step = 0U; step < MAX_STEPS_PER_RESET; step++)
  {
    fwu_boot_inputs_t in;

    ShimFwu_scan(ops, store, state);
    if (compactRequested)
    {
      /* once per reset: a failure shows up as a record that will not write.
       * With no valid page there is nothing to compact. Not in a start loop
       * (the firmware has failed to get healthy twice): if the other page is
       * bad, every try erases it. The request stays until it is served, so a
       * compaction cut short is tried again. */
      compactRequested = false;
      if (store->page == 0U)
      {
        run->compactRequestServed = true;
      }
      else if (run->failedStarts < 2U)
      {
        compacted = true;
        run->compactRequestServed = ShimFwu_compact(ops, store, state);
      }
    }
    /* a nearly full page, with the same start-loop limit */
    else if (store->page != 0U && store->nextEntry > FWU_ENTRIES_PER_PAGE - FWU_COMPACT_BELOW_FREE
        && run->failedStarts < 2U)
    {
      (void) ShimFwu_compact(ops, store, state);
    }

    /* a CONFIRM or RESULT the firmware could not write: written here, then
     * the records are read again. A failure is handled like any record. */
    if (pendingLeft && !recordsBlocked)
    {
      if (writePendingRecord(ops, store, state, run))
      {
        pendingLeft = false;
        run->pendingRecordServed = true;
        continue;
      }
      if (!compacted)
      {
        compacted = true;
        ShimFwu_scan(ops, store, state);
        recordsBlocked = !ShimFwu_compact(ops, store, state);
      }
      else
      {
        recordsBlocked = true;
      }
      continue;
    }

    memset(&in, 0, sizeof(in));
    in.stBootloaderRequested = run->stBootloaderRequested;
    in.externalPower = run->externalPower();
    in.image[0] = run->image[0];
    in.image[1] = run->image[1];
    in.failedStarts = run->failedStarts;
    in.trialBlocked = trialBlocked;
    in.recordsBlocked = recordsBlocked;
    in.healthyTrialSlot = run->healthyTrialSlot;
    in.fromStBootloader = (run->outsideRoute == FWU_ROUTE_ST_BOOTLOADER);

    fwu_boot_decision_t d = ShimFwu_decide(state, &in);
    bool recordFailed = false;
    const fwu_slot_state_t *s = ShimFwu_slotState(state, d.slot);
    const fwu_slot_image_t *img = &run->image[(d.slot == FWU_SLOT_B) ? 1 : 0];

    switch (d.action)
    {
      case FWU_BOOT_ENTER_ST_BOOTLOADER:
      case FWU_BOOT_WAIT_FOR_POWER:
        return d;

      case FWU_BOOT_BEGIN_TRIAL:
        recordFailed = !record(ops, store, FWU_REC_TRIAL, d.slot,
            state->pendingRoute, s->crc, s->length);
        break;

      case FWU_BOOT_REFUSE_INSTALL:
        recordFailed = !record(ops, store, FWU_REC_REJECT, d.slot, 0U, s->crc, s->length)
            || !record(ops, store, FWU_REC_RESULT, FWU_SLOT_NONE,
                FWU_RESULT_INCOMPLETE, 0U, 0U);
        break;

      case FWU_BOOT_FAIL_TRIAL:
        recordFailed = !record(ops, store, FWU_REC_TRIAL_FAILED, d.slot, 0U, s->crc, 0U);
        break;

      case FWU_BOOT_CONFIRM_TRIAL:
        recordFailed = !record(ops, store, FWU_REC_CONFIRM, d.slot, 0U, s->crc, s->length);
        break;

      case FWU_BOOT_KEEP_AS_FALLBACK:
        recordFailed = !record(ops, store, FWU_REC_KNOWN, d.slot, 0U, img->crc, img->length);
        break;

      case FWU_BOOT_START_TRIAL:
        /* a trial whose start is not on record could never be rolled back:
         * if the record will not write, the confirmed firmware runs instead */
        if (!record(ops, store, FWU_REC_ATTEMPT, d.slot, d.count, s->crc, 0U))
        {
          if (compacted)
          {
            trialBlocked = true;
          }
          recordFailed = true;
          break;
        }
        run->zeroFailedStarts = true; /* the trial has its own count, in the records */
        return d;

      case FWU_BOOT_ADOPT_AND_START:
        /* a new image from outside carries its route; the fallback none. If
         * the record will not write, compact and try again like any other
         * record; if it still will not write after a compaction, the image
         * is started anyway, and adopted again at the next reset. A new
         * image starts with its own count of failed starts. */
        if (!record(ops, store, FWU_REC_ADOPT, d.slot,
                (d.count != 0U) ? run->outsideRoute : 0U, img->crc, img->length)
            && !compacted)
        {
          recordFailed = true;
          break;
        }
        run->zeroFailedStarts = (d.count != 0U);
        return d;

      case FWU_BOOT_START:
      default:
        return d;
    }

    /* a record that will not write (a flash error, or an entry a power cut
     * left unwritable): compact once onto the other page and try again; if
     * that fails too, write nothing more at this reset and start the best
     * valid image (ShimFwu_decide with recordsBlocked) */
    if (recordFailed)
    {
      if (!compacted)
      {
        compacted = true;
        ShimFwu_scan(ops, store, state);
        if (!ShimFwu_compact(ops, store, state))
        {
          recordsBlocked = true;
        }
      }
      else
      {
        recordsBlocked = true;
      }
    }
  }

  /* the steps did not settle: should not happen */
  return make(run->externalPower() ? FWU_BOOT_ENTER_ST_BOOTLOADER : FWU_BOOT_WAIT_FOR_POWER,
      FWU_SLOT_NONE, 0U);
}

#endif /* SHIMMER3R || SHIMMER_HOST_TEST */
