/* DEV-1178: both DEV-699 layouts are carried on this branch until one is
 * chosen; the other is then removed. This file is layout 2, option 2 (copy-install),
 * built only with FWU_LAYOUT=2. Copied from the DEV-699 branch as is. */
#if defined(FWU_LAYOUT) && (FWU_LAYOUT == 2)

/*
 * shimmer_fwu_boot.c
 *
 * See shimmer_fwu_boot.h. The order of the checks is the design:
 *
 *   1. a request for ST's bootloader, with external power
 *   2. an install that is pending
 *   3. a trial that is on: start it again, or fail it after
 *      FWU_TRIAL_MAX_STARTS starts
 *   4. a valid app image: start it if it is the confirmed one; adopt it if no
 *      record names it (programmed from outside); otherwise it is an image the
 *      records know is not wanted (a failed trial), so restore
 *   5. restore the confirmed firmware from its copy
 *   6. nothing valid: ST's bootloader with external power, else wait for it
 *
 * A confirmed image that has started FWU_BOOT_LOOP_LIMIT times in a row without
 * reaching the healthy point goes to ST's bootloader, but only with external
 * power: on battery it keeps starting, because it may still partly work.
 */

#include "shimmer_fwu_boot.h"

#if defined(SHIMMER3R) || defined(SHIMMER_HOST_TEST)

static fwu_boot_decision_t make(fwu_boot_action_t action, fwu_loc_t location, uint8_t count)
{
  fwu_boot_decision_t d;

  d.action = action;
  d.location = location;
  d.count = count;
  return d;
}

/* Is crc the image of something the records know about, other than the
 * confirmed firmware? Such an image is never adopted. */
static bool namedByRecords(const fwu_state_t *state, uint32_t crc)
{
  if (state->failedTrialValid && state->failedTrialCrc == crc)
  {
    return true;
  }
  for (uint8_t i = 0U; i < 2U; i++)
  {
    if (state->area[i].status != FWU_AREA_EMPTY && state->area[i].crc == crc)
    {
      return true;
    }
  }
  return false;
}

static fwu_boot_decision_t startOrLeave(const fwu_boot_inputs_t *in, fwu_boot_action_t start)
{
  if (in->failedStarts >= FWU_BOOT_LOOP_LIMIT && in->externalPower)
  {
    return make(FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_LOC_NONE, 0U);
  }
  return make(start, FWU_LOC_APP, 0U);
}

fwu_boot_decision_t ShimFwu_decide(const fwu_state_t *state, const fwu_boot_inputs_t *in)
{
  /* 1 */
  if (in->stBootloaderRequested && in->externalPower)
  {
    return make(FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_LOC_NONE, 0U);
  }

  /* 2: installing erases the app slot, so only with a copy to fall back on */
  if (state->installPending)
  {
    fwu_loc_t copy = ShimFwu_confirmedCopy(state);
    fwu_loc_t install = (fwu_loc_t) state->installArea;

    if (copy != FWU_LOC_NONE && copy != install)
    {
      return make(FWU_BOOT_INSTALL, install, 0U);
    }
    return make(FWU_BOOT_REFUSE_INSTALL, install, 0U);
  }

  /* 3. A trial whose start cannot be recorded is left alone: the steps below
   * see its image as named by the records and restore the previous firmware. */
  if (state->trialActive && !in->trialBlocked)
  {
    if (in->appValid && in->appCrc == state->trialCrc && state->attempts < FWU_TRIAL_MAX_STARTS)
    {
      return make(FWU_BOOT_START_TRIAL, FWU_LOC_APP, (uint8_t) (state->attempts + 1U));
    }
    return make(FWU_BOOT_FAIL_TRIAL, FWU_LOC_APP, 0U);
  }

  /* 4 */
  if (in->appValid)
  {
    if (state->confirmedValid && in->appCrc == state->confirmedCrc)
    {
      return startOrLeave(in, FWU_BOOT_START);
    }
    if (!namedByRecords(state, in->appCrc))
    {
      return startOrLeave(in, FWU_BOOT_ADOPT_AND_START);
    }
  }

  /* 5 */
  fwu_loc_t copy = ShimFwu_confirmedCopy(state);
  if (copy != FWU_LOC_NONE)
  {
    return make(FWU_BOOT_RESTORE, copy, 0U);
  }

  /* 6 */
  if (in->externalPower)
  {
    return make(FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_LOC_NONE, 0U);
  }
  return make(FWU_BOOT_WAIT_FOR_POWER, FWU_LOC_NONE, 0U);
}

#endif /* SHIMMER3R || SHIMMER_HOST_TEST */

#endif /* FWU_LAYOUT == 2 */
