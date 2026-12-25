/* DEV-1178: both DEV-699 layouts are carried on this branch until one is
 * chosen; the other is then removed. This file is layout 2, option 2
 * (copy-install), built only with FWU_LAYOUT=2. Copied from the DEV-699 branch
 * as is (log-and-stream-common 981fa20). */
#if defined(FWU_LAYOUT) && (FWU_LAYOUT == 2)

/*
 * shimmer_fwu_boot.c
 *
 * See shimmer_fwu_boot.h. The order of the checks is the design:
 *
 *   1. a request for ST's bootloader, with external power
 *   2. a valid app image no record names (programmed from outside, by ST's
 *      bootloader or the dock): adopt it. Before a pending install, which an
 *      image flashed after End overrides, and with a clean count of failed
 *      starts: the starts so far were the previous firmware's.
 *   3. an install that is pending: copy it in, if there is a checked copy of
 *      the confirmed firmware to fall back on, or if the app slot does not
 *      hold the confirmed firmware (then there is nothing to lose)
 *   4. a trial that is on: start it again, or fail it after
 *      FWU_TRIAL_MAX_STARTS starts
 *   5. the confirmed firmware, if it is in the app slot
 *   6. restore the confirmed firmware from its copy
 *   7. a valid app image the records neither confirm nor reject (the record
 *      that confirmed it became unreadable): take it back as confirmed
 *   8. any valid app image, even one the records reject: it may still partly
 *      work, and its starts count towards the start limit
 *   9. nothing valid: ST's bootloader with external power, else wait for it
 *
 * When a record will not write even after a compaction (recordsBlocked), the
 * boot stage writes nothing more at this reset: it starts the confirmed
 * firmware, else a healthy trial whose CONFIRM is pending, else an image from
 * outside whose ADOPT would not write, else restores the confirmed firmware
 * from its copy, else starts any valid image the records do not reject, then
 * any valid image at all, and goes to ST's bootloader or waits only when
 * there is none. An install
 * or a restore that cannot write the app slot is tried twice per reset; a
 * failed install is then given up if there is a copy to restore.
 *
 * A confirmed image that has started FWU_BOOT_LOOP_LIMIT times in a row without
 * reaching the healthy point goes to ST's bootloader, but only with external
 * power and no debugger: on battery it keeps starting, because it may still
 * partly work.
 */

#include "shimmer_fwu_boot.h"

#if defined(SHIMMER3R) || defined(SHIMMER_HOST_TEST)

#include <string.h>

#include "shimmer_fwu_handoff.h"
#include "shimmer_fwu_layout.h"

static fwu_boot_decision_t make(fwu_boot_action_t action, fwu_loc_t location, uint8_t count)
{
  fwu_boot_decision_t d;

  d.action = action;
  d.location = location;
  d.count = count;
  return d;
}

bool ShimFwu_namedByRecords(const fwu_state_t *state, uint32_t crc)
{
  if (state->failedTrialValid && state->failedTrialCrc == crc)
  {
    return true;
  }
  if (state->trialActive && state->trialCrc == crc)
  {
    return true;
  }
  for (uint8_t i = 0U; i < 2U; i++)
  {
    const fwu_area_state_t *a = &state->area[i];

    /* not an unfinished download or backup: the boot stage never copies one,
     * so a valid image with that CRC in the app slot came from outside (or is
     * the confirmed firmware, checked before this) */
    if (a->status != FWU_AREA_EMPTY && a->status != FWU_AREA_DOWNLOADING
        && a->status != FWU_AREA_BACKUP_PARTIAL && a->crc == crc)
    {
      return true;
    }
  }
  return false;
}

/* The records reject this image: a failed trial, or a download End never
 * checked */
static bool rejected(const fwu_state_t *state, uint32_t crc)
{
  if (state->failedTrialValid && state->failedTrialCrc == crc)
  {
    return true;
  }
  for (uint8_t i = 0U; i < 2U; i++)
  {
    const fwu_area_state_t *a = &state->area[i];

    if ((a->status == FWU_AREA_DOWNLOADING || a->status == FWU_AREA_BACKUP_PARTIAL)
        && a->crc == crc)
    {
      return true;
    }
  }
  return false;
}

static bool appIsConfirmed(const fwu_state_t *state, const fwu_boot_inputs_t *in)
{
  return in->appValid && state->confirmedValid && in->appCrc == state->confirmedCrc;
}

static fwu_boot_decision_t
startOrLeave(const fwu_boot_inputs_t *in, fwu_boot_action_t start, uint8_t count)
{
  if (in->failedStarts >= FWU_BOOT_LOOP_LIMIT && in->externalPower && !in->debuggerAttached)
  {
    return make(FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_LOC_NONE, 0U);
  }
  return make(start, FWU_LOC_APP, count);
}

static fwu_boot_decision_t nothingToStart(const fwu_boot_inputs_t *in)
{
  return in->externalPower ? make(FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_LOC_NONE, 0U) :
                             make(FWU_BOOT_WAIT_FOR_POWER, FWU_LOC_NONE, 0U);
}

/* Nothing the records allow can start: a valid image in the app slot starts
 * all the same, even one they reject (a failed trial, with no copy left to
 * restore), since it may still partly work; its starts count towards the start
 * limit. Only with no valid image is it ST's bootloader or the wait. */
static fwu_boot_decision_t lastResort(const fwu_boot_inputs_t *in)
{
  if (in->appValid)
  {
    /* adopted when the records can be written, so the running image is the
     * confirmed one and the unit can still be updated (the firmware's Start
     * refuses while the running image is not on record as confirmed) */
    return startOrLeave(
        in, in->recordsBlocked ? FWU_BOOT_START : FWU_BOOT_ADOPT_AND_START, 0U);
  }
  return nothingToStart(in);
}

/* Where to restore from: the confirmed firmware's checked copy. With the record
 * that says so unreadable, an area that still names one: a copy (of firmware
 * that was confirmed once, whatever the records confirm now, since an ADOPT
 * that superseded it may be unreadable), or a backup of the confirmed firmware
 * whose BACKUP_DONE is gone. copyToApp() checks its CRC before the erase. */
static fwu_loc_t restoreSource(const fwu_state_t *state, const fwu_boot_inputs_t *in)
{
  fwu_loc_t copy = ShimFwu_confirmedCopy(state);

  for (uint8_t i = 0U; i < 2U && copy == FWU_LOC_NONE; i++)
  {
    const fwu_area_state_t *a = &state->area[i];

    if (in->appValid && in->appCrc == a->crc)
    {
      continue;
    }
    if (a->status == FWU_AREA_COPY
        || (a->status == FWU_AREA_BACKUP_PARTIAL && state->confirmedValid
            && a->crc == state->confirmedCrc))
    {
      copy = (i == 0U) ? FWU_LOC_AREA1 : FWU_LOC_AREA2;
    }
  }
  return copy;
}

/* The app slot holds the image on trial */
static bool appIsTrial(const fwu_state_t *state, const fwu_boot_inputs_t *in)
{
  return in->appValid && state->trialActive && in->appCrc == state->trialCrc;
}

fwu_boot_decision_t ShimFwu_decide(const fwu_state_t *state, const fwu_boot_inputs_t *in)
{
  fwu_loc_t copy = ShimFwu_confirmedCopy(state);

  /* 1 */
  if (in->stBootloaderRequested && in->externalPower)
  {
    return make(FWU_BOOT_ENTER_ST_BOOTLOADER, FWU_LOC_NONE, 0U);
  }

  /* the records cannot be written at this reset. In order: the confirmed
   * firmware; a trial the firmware found healthy (its CONFIRM is pending); an
   * image flashed from outside (its ADOPT would not write); the confirmed
   * firmware restored (a copy writes no record). A new image copied in whose
   * TRIAL would not write is restored over, not started untried. Only with
   * none of those is it any valid image the records do not reject: a trial
   * image or a checked download was checked by End. None of these starts
   * writes a record (SHIMMER3R_FIRMWARE_UPDATE.md section 5). */
  if (in->recordsBlocked)
  {
    if (appIsConfirmed(state, in))
    {
      return startOrLeave(in, FWU_BOOT_START, 0U);
    }
    if (appIsTrial(state, in) && in->trialHealthy)
    {
      return startOrLeave(in, FWU_BOOT_START, 0U);
    }
    if (in->appValid && !ShimFwu_namedByRecords(state, in->appCrc))
    {
      return startOrLeave(in, FWU_BOOT_START, 0U);
    }
    if (copy != FWU_LOC_NONE && !in->restoreBlocked)
    {
      return make(FWU_BOOT_RESTORE, copy, 0U);
    }
    if (in->appValid && !rejected(state, in->appCrc))
    {
      return startOrLeave(in, FWU_BOOT_START, 0U);
    }
    if (!in->restoreBlocked && restoreSource(state, in) != FWU_LOC_NONE)
    {
      return make(FWU_BOOT_RESTORE, restoreSource(state, in), 0U);
    }
    return lastResort(in);
  }

  /* 2 */
  if (in->appValid && !appIsConfirmed(state, in) && !ShimFwu_namedByRecords(state, in->appCrc))
  {
    return make(FWU_BOOT_ADOPT_AND_START, FWU_LOC_APP, 1U);
  }

  /* 3: installing erases the app slot, so only with a copy to fall back on,
   * or with nothing in the app slot worth keeping (a copy cut short, or a
   * failed trial): then the download is the only image left to start */
  if (state->installPending && !in->installBlocked)
  {
    fwu_loc_t install = (fwu_loc_t) state->installArea;

    if ((copy != FWU_LOC_NONE && copy != install) || !appIsConfirmed(state, in))
    {
      return make(FWU_BOOT_INSTALL, install, 0U);
    }
    return make(FWU_BOOT_REFUSE_INSTALL, install, 0U);
  }

  /* 4. A trial whose start cannot be recorded is left alone: the steps below
   * see its image as named by the records and restore the previous firmware. */
  if (state->trialActive && !in->trialBlocked)
  {
    if (appIsTrial(state, in) && state->attempts < FWU_TRIAL_MAX_STARTS)
    {
      return make(FWU_BOOT_START_TRIAL, FWU_LOC_APP, (uint8_t) (state->attempts + 1U));
    }
    return make(FWU_BOOT_FAIL_TRIAL, FWU_LOC_APP, 0U);
  }

  /* 5 */
  if (appIsConfirmed(state, in))
  {
    return startOrLeave(in, FWU_BOOT_START, 0U);
  }

  /* 6 */
  if (copy != FWU_LOC_NONE && !in->restoreBlocked)
  {
    return make(FWU_BOOT_RESTORE, copy, 0U);
  }

  /* 7. A valid image the records name but no longer confirm: the record that
   * confirmed it (an ADOPT or CONFIRM) became unreadable, and its backup still
   * names it. Taken back as confirmed, unless the records reject it (a failed
   * trial, an unchecked download) or it is the trial image (whose start could
   * not be recorded). */
  if (in->appValid && !rejected(state, in->appCrc) && !appIsTrial(state, in))
  {
    return startOrLeave(in, FWU_BOOT_ADOPT_AND_START, 0U);
  }

  if (!in->restoreBlocked && restoreSource(state, in) != FWU_LOC_NONE)
  {
    return make(FWU_BOOT_RESTORE, restoreSource(state, in), 0U);
  }
  /* 8 */
  return lastResort(in);
}

/* ---- the boot stage's loop ------------------------------------------------- */

#define MAX_STEPS_PER_RESET 12U

static uint32_t areaAddr(fwu_loc_t loc)
{
  return (loc == FWU_LOC_AREA2) ? FWU_AREA2_ADDR : FWU_AREA1_ADDR;
}

static const fwu_area_state_t *areaState(const fwu_state_t *state, fwu_loc_t loc)
{
  return &state->area[(loc == FWU_LOC_AREA2) ? 1 : 0];
}

static bool record(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    fwu_rec_type_t type,
    fwu_loc_t loc,
    uint8_t count,
    uint32_t crc,
    uint32_t len)
{
  return ShimFwu_append(ops, store, type, loc, count, crc, len);
}

/* Writes the record the firmware could not (shimmer_fwu_handoff.h). Returns
 * false only if the write itself failed; a record that no longer applies is
 * dropped. */
static bool writePendingRecord(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    const fwu_state_t *state,
    const fwu_boot_inputs_t *in,
    uint32_t pending)
{
  uint32_t tag = pending & FWU_PENDING_TAG_MASK;

  if (tag == FWU_PENDING_CONFIRM && state->trialActive)
  {
    /* the trial image the firmware confirmed, still in the app slot */
    if (in->appValid && in->appCrc == state->trialCrc
        && (state->trialCrc & 0xFFFFU) == (pending & 0xFFFFU))
    {
      return record(ops, store, FWU_REC_CONFIRM, FWU_LOC_APP, 0U,
          state->trialCrc, state->trialLength);
    }
  }
  else if (tag == FWU_PENDING_RESULT)
  {
    return record(ops, store, FWU_REC_RESULT, FWU_LOC_NONE,
        (uint8_t) (pending & 0xFFU), 0U, 0U);
  }
  return true;
}

/* A pending CONFIRM for the image on trial, which is in the app slot */
static bool pendingConfirmsTrial(const fwu_state_t *state, const fwu_boot_inputs_t *in, uint32_t pending)
{
  return (pending & FWU_PENDING_TAG_MASK) == FWU_PENDING_CONFIRM
      && appIsTrial(state, in) && (state->trialCrc & 0xFFFFU) == (pending & 0xFFFFU);
}

/* One compaction, then the records read again: a compaction that failed part
 * way may have moved nothing, or (in place) everything */
static bool compactAndScan(const fwu_flash_ops_t *ops, fwu_store_t *store, fwu_state_t *state)
{
  bool ok = ShimFwu_compact(ops, store, state);
  ShimFwu_scan(ops, store, state);
  return ok;
}

fwu_boot_decision_t ShimFwu_bootRun(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    fwu_state_t *state,
    fwu_boot_run_t *run)
{
  bool trialBlocked = false;
  bool recordsBlocked = false;
  bool installBlocked = run->noCopy;
  bool restoreBlocked = run->noCopy;
  bool compacted = false;
  bool compactRequested = run->compactRequested;
  bool pendingLeft = run->pendingRecord != 0U;
  bool appKnown = false;
  uint32_t installTries = 0U;
  uint32_t restoreTries = 0U;
  fwu_boot_inputs_t in;

  run->compactRequestServed = false;
  run->pendingRecordServed = false;
  run->zeroFailedStarts = false;
  run->copied = false;
  memset(&in, 0, sizeof(in));

  for (uint32_t step = 0U; step < MAX_STEPS_PER_RESET; step++)
  {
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
        run->compactRequestServed = compactAndScan(ops, store, state);
      }
    }
    /* a nearly full page, with the same start-loop limit, once per reset */
    else if (!compacted && store->page != 0U && store->nextSlot > FWU_SLOTS_PER_PAGE - FWU_COMPACT_BELOW_FREE
        && run->failedStarts < 2U)
    {
      compacted = true;
      (void) compactAndScan(ops, store, state);
    }

    /* the app slot is read once, and again only after a copy has written it */
    if (!appKnown)
    {
      in.appValid = run->appImage(&in.appCrc, &in.appLength);
      appKnown = true;
    }

    /* a CONFIRM or RESULT the firmware could not write: written here, then
     * the records are read again. A failure is handled like any record. */
    if (pendingLeft && !recordsBlocked)
    {
      if (writePendingRecord(ops, store, state, &in, run->pendingRecord))
      {
        pendingLeft = false;
        run->pendingRecordServed = true;
        continue;
      }
      if (!compacted)
      {
        compacted = true;
        recordsBlocked = !compactAndScan(ops, store, state);
      }
      else
      {
        recordsBlocked = true;
      }
      continue;
    }

    in.stBootloaderRequested = run->stBootloaderRequested;
    in.externalPower = run->externalPower();
    in.debuggerAttached = run->debuggerAttached;
    in.failedStarts = run->failedStarts;
    in.trialBlocked = trialBlocked;
    in.trialHealthy = pendingConfirmsTrial(state, &in, run->pendingRecord);
    in.recordsBlocked = recordsBlocked;
    in.installBlocked = installBlocked;
    in.restoreBlocked = restoreBlocked;

    fwu_boot_decision_t d = ShimFwu_decide(state, &in);
    bool recordFailed = false;

    switch (d.action)
    {
      case FWU_BOOT_ENTER_ST_BOOTLOADER:
      case FWU_BOOT_WAIT_FOR_POWER:
        return d;

      case FWU_BOOT_INSTALL:
      {
        const fwu_area_state_t *src = areaState(state, d.location);
        fwu_loc_t copyLoc = ShimFwu_confirmedCopy(state);

        /* the copy to fall back on must read back whole before the app
         * slot is erased: a copy that does not is no copy. With no copy, the
         * app slot holds nothing worth keeping (ShimFwu_decide, step 3). */
        if (copyLoc != FWU_LOC_NONE && copyLoc != d.location)
        {
          const fwu_area_state_t *bak = areaState(state, copyLoc);

          if (!run->areaIntact(areaAddr(copyLoc), bak->length, bak->crc))
          {
            recordFailed = !record(ops, store, FWU_REC_INVALIDATE, copyLoc, 0U, 0U, 0U);
            break;
          }
        }
        /* already copied (a reset came before TRIAL was written): just the
         * record */
        if (in.appValid && in.appCrc == src->crc && in.appLength == src->length)
        {
          recordFailed = !record(
              ops, store, FWU_REC_TRIAL, d.location, 0U, src->crc, src->length);
          break;
        }
        run->copied = true;
        fwu_copy_result_t r = run->copyToApp(areaAddr(d.location), src->length, src->crc);
        appKnown = false;
        if (r == FWU_COPY_OK)
        {
          recordFailed = !record(
              ops, store, FWU_REC_TRIAL, d.location, 0U, src->crc, src->length);
        }
        else if (r == FWU_COPY_SOURCE_BAD)
        {
          /* the download itself reads back wrong: it is no use */
          recordFailed = !record(ops, store, FWU_REC_INVALIDATE, d.location, 0U, 0U, 0U)
              || !record(ops, store, FWU_REC_RESULT, FWU_LOC_NONE,
                  FWU_RESULT_INCOMPLETE, 0U, 0U);
        }
        else if (++installTries >= FWU_COPY_TRIES_PER_RESET)
        {
          /* the app slot will not take the new image. With a copy to
           * restore, the update is given up and the copy restored (the next
           * step), so the unit runs again; the download would only fail the
           * same way at every reset. With no copy, it stays for the next
           * reset: it is the only image there is. */
          installBlocked = true;
          if (copyLoc != FWU_LOC_NONE && copyLoc != d.location)
          {
            recordFailed = !record(ops, store, FWU_REC_INVALIDATE, d.location, 0U, 0U, 0U)
                || !record(ops, store, FWU_REC_RESULT, FWU_LOC_NONE,
                    FWU_RESULT_INCOMPLETE, 0U, 0U);
          }
        }
        break;
      }

      case FWU_BOOT_REFUSE_INSTALL:
        recordFailed = !record(ops, store, FWU_REC_INVALIDATE, d.location, 0U, 0U, 0U)
            || !record(ops, store, FWU_REC_RESULT, FWU_LOC_NONE,
                FWU_RESULT_INCOMPLETE, 0U, 0U);
        break;

      case FWU_BOOT_FAIL_TRIAL:
        recordFailed = !record(ops, store, FWU_REC_TRIAL_FAILED, FWU_LOC_APP,
            0U, state->trialCrc, 0U);
        break;

      case FWU_BOOT_RESTORE:
      {
        run->copied = true;
        fwu_copy_result_t r = run->copyToApp(areaAddr(d.location),
            areaState(state, d.location)->length, areaState(state, d.location)->crc);
        appKnown = false;
        if (r == FWU_COPY_SOURCE_BAD)
        {
          /* the copy itself reads back wrong: not tried again at this reset,
           * even if its INVALIDATE will not write */
          restoreBlocked = true;
          recordFailed = !record(ops, store, FWU_REC_INVALIDATE, d.location, 0U, 0U, 0U);
        }
        else if (r == FWU_COPY_FAILED && ++restoreTries >= FWU_COPY_TRIES_PER_RESET)
        {
          restoreBlocked = true;
        }
        break;
      }

      case FWU_BOOT_START_TRIAL:
        /* a trial whose start is not on record could never be rolled back:
         * if the record will not write, the previous firmware is restored */
        if (!record(ops, store, FWU_REC_ATTEMPT, FWU_LOC_APP, d.count, state->trialCrc, 0U))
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
        /* if the record will not write, compact and try again like any other
         * record; if it still will not write after a compaction, the image is
         * started anyway (the next reset finds the records blocked, and starts
         * it again). Its count starts clean only once ADOPT is written: else
         * the start limit could never be reached. */
        if (!record(ops, store, FWU_REC_ADOPT, FWU_LOC_APP, 0U, in.appCrc, in.appLength))
        {
          if (!compacted)
          {
            recordFailed = true;
            break;
          }
          return startOrLeave(&in, FWU_BOOT_START, 0U);
        }
        run->zeroFailedStarts = (d.count != 0U);
        return d;

      case FWU_BOOT_START:
      default:
        return d;
    }

    /* a record that will not write (a flash error, or a slot a power cut
     * left unwritable): compact once onto the other page and try again; if
     * that fails too, write nothing more at this reset and start the best
     * valid image (ShimFwu_decide with recordsBlocked) */
    if (recordFailed)
    {
      if (!compacted)
      {
        compacted = true;
        ShimFwu_scan(ops, store, state);
        if (!compactAndScan(ops, store, state))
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
  in.externalPower = run->externalPower();
  return nothingToStart(&in);
}

#endif /* SHIMMER3R || SHIMMER_HOST_TEST */

#endif /* FWU_LAYOUT == 2 */
