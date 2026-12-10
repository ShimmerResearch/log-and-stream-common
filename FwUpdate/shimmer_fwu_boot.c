/*
 * shimmer_fwu_boot.c
 *
 * See shimmer_fwu_boot.h. The order of the checks is the design:
 *
 *   1. a request for ST's bootloader, with external power
 *   2. an install that is pending: put that slot on trial
 *   3. a trial that is on: start it again, or fail it after
 *      FWU_TRIAL_MAX_STARTS starts
 *   4. a valid image no record names (programmed from outside): adopt it,
 *      slot A first. When both slots hold one (a full flash), slot B is kept
 *      as the fallback and slot A adopted.
 *   5. the confirmed firmware, if its slot is valid
 *   6. the fallback, if the confirmed firmware is damaged
 *   7. nothing valid: ST's bootloader with external power, else wait for it
 *
 * When a record will not write even after a compaction (recordsBlocked), the
 * boot stage writes nothing more at this reset: it starts the confirmed
 * firmware, else the fallback, else any valid image the records neither reject
 * nor hold as an unchecked download, slot A first, and goes to ST's bootloader
 * or waits only when nothing valid is left.
 *
 * A confirmed image that has started FWU_BOOT_LOOP_LIMIT times in a row without
 * reaching the healthy point goes to ST's bootloader, but only with external
 * power: on battery it keeps starting, because it may still partly work.
 */

#include "shimmer_fwu_boot.h"

#if defined(SHIMMER3R) || defined(SHIMMER_HOST_TEST)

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

    if (holdsNamed(state, in, slot) && state->attempts < FWU_TRIAL_MAX_STARTS)
    {
      return make(FWU_BOOT_START_TRIAL, slot, (uint8_t) (state->attempts + 1U));
    }
    return make(FWU_BOOT_FAIL_TRIAL, slot, 0U);
  }

  /* 4 */
  if (holdsUnnamed(state, in, FWU_SLOT_A))
  {
    if (holdsUnnamed(state, in, FWU_SLOT_B))
    {
      return make(FWU_BOOT_KEEP_AS_FALLBACK, FWU_SLOT_B, 0U);
    }
    return startOrLeaveCount(in, FWU_BOOT_ADOPT_AND_START, FWU_SLOT_A, 1U);
  }
  if (holdsUnnamed(state, in, FWU_SLOT_B))
  {
    return startOrLeaveCount(in, FWU_BOOT_ADOPT_AND_START, FWU_SLOT_B, 1U);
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

  /* 7 */
  if (in->externalPower)
  {
    return make(FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_SLOT_NONE, 0U);
  }
  return make(FWU_BOOT_WAIT_FOR_POWER, FWU_SLOT_NONE, 0U);
}

#endif /* SHIMMER3R || SHIMMER_HOST_TEST */
