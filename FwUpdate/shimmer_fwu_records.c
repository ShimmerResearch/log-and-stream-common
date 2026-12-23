/*
 * shimmer_fwu_records.c
 *
 * See shimmer_fwu_records.h.
 */

#include "shimmer_fwu_records.h"

#if defined(SHIMMER3R) || defined(SHIMMER_HOST_TEST)

#include <string.h>

#include "shimmer_fwu_image.h"
#include "shimmer_fwu_layout.h"

_Static_assert(sizeof(fwu_record_t) == FWU_FLASH_WRITE_SIZE, "a record is one flash write");
_Static_assert(sizeof(fwu_page_header_t) == FWU_FLASH_WRITE_SIZE, "a header is one flash write");
_Static_assert(FWU_SLOTS_PER_PAGE *FWU_FLASH_WRITE_SIZE == FWU_FLASH_PAGE_SIZE,
    "slots fill the page");

#define RECORD_CRC_BYTES 12U

typedef enum
{
  PAGE_BLANK,   /* header slot erased */
  PAGE_VALID,   /* header checks out */
  PAGE_INVALID, /* header slot written but not valid: an unfinished compaction */
} page_kind_t;

static const uint32_t pageAddr[2] = { FWU_STATUS_PAGE1_ADDR, FWU_STATUS_PAGE2_ADDR };

static bool isErased(const uint8_t *bytes, uint32_t len)
{
  for (uint32_t i = 0U; i < len; i++)
  {
    if (bytes[i] != 0xFFU)
    {
      return false;
    }
  }
  return true;
}

static fwu_area_state_t *areaFor(fwu_state_t *state, uint8_t location)
{
  if (location == FWU_LOC_AREA1)
  {
    return &state->area[0];
  }
  if (location == FWU_LOC_AREA2)
  {
    return &state->area[1];
  }
  return NULL;
}

static page_kind_t readHeader(const fwu_flash_ops_t *ops, uint32_t addr, uint32_t *sequence)
{
  fwu_page_header_t hdr;

  if (!ops->read(addr, &hdr, sizeof(hdr)))
  {
    return PAGE_INVALID;
  }
  if (isErased((const uint8_t *) &hdr, sizeof(hdr)))
  {
    return PAGE_BLANK;
  }
  if (hdr.magic != FWU_PAGE_MAGIC || hdr.format != FWU_RECORD_FORMAT
      || hdr.headerCrc32 != ShimFwu_crc32(0U, (const uint8_t *) &hdr, RECORD_CRC_BYTES))
  {
    return PAGE_INVALID;
  }
  *sequence = hdr.sequence;
  return PAGE_VALID;
}

static bool writeHeader(const fwu_flash_ops_t *ops, uint32_t addr, uint32_t sequence)
{
  fwu_page_header_t hdr;

  hdr.magic = FWU_PAGE_MAGIC;
  hdr.format = FWU_RECORD_FORMAT;
  hdr.reserved = 0xFFFFU;
  hdr.sequence = sequence;
  hdr.headerCrc32 = ShimFwu_crc32(0U, (const uint8_t *) &hdr, RECORD_CRC_BYTES);
  return ops->write16(addr, &hdr);
}

static void makeRecord(fwu_record_t *rec,
    fwu_rec_type_t type,
    fwu_loc_t location,
    uint8_t count,
    uint32_t imageCrc,
    uint32_t imageLength)
{
  rec->type = (uint8_t) type;
  rec->format = FWU_RECORD_FORMAT;
  rec->location = (uint8_t) location;
  rec->count = count;
  rec->imageCrc32 = imageCrc;
  rec->imageLength = imageLength;
  rec->recordCrc32 = ShimFwu_crc32(0U, (const uint8_t *) rec, RECORD_CRC_BYTES);
}

void ShimFwu_stateInit(fwu_state_t *state)
{
  memset(state, 0, sizeof(*state));
  state->trialSource = FWU_LOC_NONE;
  state->installArea = FWU_LOC_NONE;
  state->lastResult = FWU_RESULT_NONE;
}

/* The image crc/length becomes the confirmed firmware: the area that holds a
 * checked copy of it (where it came from) becomes its copy, and the copy of
 * the firmware before it is free for the next download */
static void confirmImage(fwu_state_t *state, uint32_t crc, uint32_t length, uint8_t source)
{
  fwu_area_state_t *area;

  state->confirmedValid = true;
  state->confirmedCrc = crc;
  state->confirmedLength = length;
  for (uint8_t i = 0U; i < 2U; i++)
  {
    if (state->area[i].status == FWU_AREA_COPY)
    {
      state->area[i].status = FWU_AREA_EMPTY;
    }
  }
  area = areaFor(state, source);
  if (area == NULL)
  {
    /* the TRIAL that named the source is not readable: the area that held the
     * image ready to install, or on trial, with this CRC */
    for (uint8_t i = 0U; i < 2U && area == NULL; i++)
    {
      if ((state->area[i].status == FWU_AREA_READY || state->area[i].status == FWU_AREA_TRIAL_SOURCE)
          && state->area[i].crc == crc && state->area[i].length == length)
      {
        area = &state->area[i];
      }
    }
  }
  if (area != NULL)
  {
    area->status = FWU_AREA_COPY;
    area->crc = crc;
    area->length = length;
  }
  if (state->installPending)
  {
    const fwu_area_state_t *inst = areaFor(state, state->installArea);
    if (inst == NULL || inst->status != FWU_AREA_READY)
    {
      state->installPending = false;
    }
  }
  state->trialActive = false;
  if (state->failedTrialValid && state->failedTrialCrc == crc)
  {
    state->failedTrialValid = false;
  }
  state->lastResult = FWU_RESULT_SUCCESS;
}

/* CONFIRM is written twice. The second one, for the image already confirmed and
 * with no area still waiting to become its copy, changes nothing: taking it
 * again would drop the copy. The same image installed again does have one. */
static bool isRepeatedConfirm(const fwu_state_t *state, const fwu_record_t *rec)
{
  if (!state->confirmedValid || state->confirmedCrc != rec->imageCrc32)
  {
    return false;
  }
  for (uint8_t i = 0U; i < 2U; i++)
  {
    if ((state->area[i].status == FWU_AREA_READY || state->area[i].status == FWU_AREA_TRIAL_SOURCE)
        && state->area[i].crc == rec->imageCrc32)
    {
      return false;
    }
  }
  return true;
}

void ShimFwu_apply(fwu_state_t *state, const fwu_record_t *rec)
{
  fwu_area_state_t *area = areaFor(state, rec->location);

  switch (rec->type)
  {
    case FWU_REC_DL_START:
      if (area != NULL)
      {
        /* The firmware starts no download while the running image is on
         * trial, so a trial still on record here was confirmed, and its
         * CONFIRM is no longer readable */
        if (state->trialActive
            && (rec->location == state->trialSource || state->trialSource == FWU_LOC_NONE))
        {
          /* into the area the trial came from: that area was free, so the
           * trial had failed, and its TRIAL_FAILED is no longer readable.
           * The same with no source on record: a compaction writes a failed
           * trial's TRIAL with none (a trial still on writes its area). */
          state->failedTrialValid = true;
          state->failedTrialCrc = state->trialCrc;
          state->trialActive = false;
        }
        else if (state->trialActive)
        {
          confirmImage(state, state->trialCrc, state->trialLength, state->trialSource);
          state->failedTrialValid = false;
        }
        area->status = FWU_AREA_DOWNLOADING;
        area->crc = rec->imageCrc32;
        area->length = rec->imageLength;
        if (state->installPending && state->installArea == rec->location)
        {
          state->installPending = false;
        }
        /* a new update: the last update's outcome no longer applies, so the
         * status reply after the restart reports this one's */
        state->lastResult = FWU_RESULT_NONE;
      }
      break;

    case FWU_REC_INSTALL:
      if (area != NULL)
      {
        area->status = FWU_AREA_READY;
        area->crc = rec->imageCrc32;
        area->length = rec->imageLength;
        state->installPending = true;
        state->installArea = rec->location;
      }
      break;

    case FWU_REC_TRIAL:
      state->trialActive = true;
      state->trialCrc = rec->imageCrc32;
      state->trialLength = rec->imageLength;
      state->trialSource = rec->location;
      state->attempts = 0U;
      state->installPending = false;
      if (area != NULL)
      {
        /* the image on trial came from here: the area still holds it, so it
         * stays named (a compaction rewrites TRIAL, never the INSTALL) */
        area->status = FWU_AREA_TRIAL_SOURCE;
        area->crc = rec->imageCrc32;
        area->length = rec->imageLength;
      }
      break;

    case FWU_REC_ATTEMPT:
      if (state->trialActive)
      {
        state->attempts = rec->count;
      }
      break;

    case FWU_REC_CONFIRM:
      if (state->trialActive && rec->imageCrc32 == state->trialCrc)
      {
        /* the area the new firmware came from now holds its copy; the one
         * that held the previous firmware is free for the next download */
        confirmImage(state, state->trialCrc, state->trialLength, state->trialSource);
        state->failedTrialValid = false;
      }
      else if (!state->trialActive && rec->imageLength != 0U
          && !isRepeatedConfirm(state, rec))
      {
        /* the TRIAL before it is not readable (or a compaction never saw
         * it): the record itself names the image, its CRC and length */
        confirmImage(state, rec->imageCrc32, rec->imageLength, FWU_LOC_NONE);
      }
      break;

    case FWU_REC_TRIAL_FAILED:
      if (state->trialActive)
      {
        area = areaFor(state, state->trialSource);
        if (area != NULL)
        {
          area->status = FWU_AREA_EMPTY;
        }
        state->failedTrialValid = true;
        state->failedTrialCrc = state->trialCrc;
        state->trialActive = false;
        state->lastResult = FWU_RESULT_FAILED;
      }
      else if (rec->imageCrc32 != 0U)
      {
        /* the TRIAL before it is not readable: the record itself names the
         * image that failed. Its download is no longer to be installed, or it
         * would be tried again. */
        for (uint8_t i = 0U; i < 2U; i++)
        {
          if ((state->area[i].status == FWU_AREA_READY || state->area[i].status == FWU_AREA_TRIAL_SOURCE)
              && state->area[i].crc == rec->imageCrc32)
          {
            state->area[i].status = FWU_AREA_EMPTY;
            if (state->installPending
                && areaFor(state, state->installArea) == &state->area[i])
            {
              state->installPending = false;
            }
          }
        }
        if (!(state->confirmedValid && state->confirmedCrc == rec->imageCrc32))
        {
          state->failedTrialValid = true;
          state->failedTrialCrc = rec->imageCrc32;
          state->lastResult = FWU_RESULT_FAILED;
        }
      }
      break;

    case FWU_REC_ADOPT:
      state->confirmedValid = true;
      state->confirmedCrc = rec->imageCrc32;
      state->confirmedLength = rec->imageLength;
      state->trialActive = false;
      state->failedTrialValid = false;
      state->installPending = false;
      state->area[0].status = FWU_AREA_EMPTY;
      state->area[1].status = FWU_AREA_EMPTY;
      break;

    case FWU_REC_INVALIDATE:
      if (area != NULL)
      {
        area->status = FWU_AREA_EMPTY;
        if (state->installPending && state->installArea == rec->location)
        {
          state->installPending = false;
        }
      }
      break;

    case FWU_REC_BACKUP_START:
      if (area != NULL)
      {
        if (!state->trialActive && rec->imageLength != 0U
            && !(state->confirmedValid && state->confirmedCrc == rec->imageCrc32))
        {
          uint8_t last = state->lastResult;
          confirmImage(state, rec->imageCrc32, rec->imageLength, FWU_LOC_NONE);
          state->lastResult = last;
        }
        area->status = FWU_AREA_BACKUP_PARTIAL;
        area->crc = rec->imageCrc32;
        area->length = rec->imageLength;
      }
      break;

    case FWU_REC_BACKUP_DONE:
      /* the record itself names the checked copy, so it stands even with the
       * BACKUP_START before it unreadable */
      if (area != NULL && rec->imageLength != 0U
          && !(area->status == FWU_AREA_BACKUP_PARTIAL && area->crc != rec->imageCrc32))
      {
        area->status = FWU_AREA_COPY;
        area->crc = rec->imageCrc32;
        area->length = rec->imageLength;
      }
      break;

    case FWU_REC_RESULT:
      state->lastResult = rec->count;
      break;

    default:
      /* a type from a later format: skipped, never treated as damage */
      break;
  }
}

void ShimFwu_scan(const fwu_flash_ops_t *ops, fwu_store_t *store, fwu_state_t *state)
{
  uint32_t seq[2] = { 0U, 0U };
  page_kind_t kind[2];
  int current = -1;

  ShimFwu_stateInit(state);
  store->page = 0U;
  store->sequence = 0U;
  store->nextSlot = 1U;

  for (int i = 0; i < 2; i++)
  {
    kind[i] = readHeader(ops, pageAddr[i], &seq[i]);
    if (kind[i] == PAGE_VALID && (current < 0 || seq[i] > seq[current]))
    {
      current = i;
    }
  }
  for (int i = 0; i < 2 && current < 0; i++)
  {
    fwu_record_t r;
    if (kind[i] == PAGE_INVALID
        && ops->read(pageAddr[i] + FWU_FLASH_WRITE_SIZE, &r, sizeof(r)) && r.format == FWU_RECORD_FORMAT
        && r.recordCrc32 == ShimFwu_crc32(0U, (const uint8_t *) &r, RECORD_CRC_BYTES))
    {
      current = i;
      seq[i] = 1U;
    }
  }
  if (current < 0)
  {
    return;
  }

  store->page = pageAddr[current];
  store->sequence = seq[current];

  uint16_t slot;
  for (slot = 1U; slot < FWU_SLOTS_PER_PAGE; slot++)
  {
    fwu_record_t rec;
    uint32_t addr = store->page + (uint32_t) slot * FWU_FLASH_WRITE_SIZE;

    if (!ops->read(addr, &rec, sizeof(rec)))
    {
      continue; /* torn: the chip's error check failed */
    }
    if (isErased((const uint8_t *) &rec, sizeof(rec)))
    {
      break;
    }
    if (rec.format != FWU_RECORD_FORMAT
        || rec.recordCrc32 != ShimFwu_crc32(0U, (const uint8_t *) &rec, RECORD_CRC_BYTES))
    {
      continue; /* torn, or a format this code does not know */
    }
    ShimFwu_apply(state, &rec);
  }
  store->nextSlot = slot;
}

bool ShimFwu_append(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    fwu_rec_type_t type,
    fwu_loc_t location,
    uint8_t count,
    uint32_t imageCrc,
    uint32_t imageLength)
{
  fwu_record_t rec;

  if (store->page == 0U)
  {
    /* no valid page: start page 1, or page 2 if page 1 will not erase or take
     * its header (a fault in that page). A torn header leaves the page
     * invalid, and the next append starts again here. */
    uint32_t first = 0U;

    for (int i = 0; i < 2 && first == 0U; i++)
    {
      if (ops->erasePage(pageAddr[i]) && writeHeader(ops, pageAddr[i], 1U))
      {
        first = pageAddr[i];
      }
    }
    if (first == 0U)
    {
      return false;
    }
    store->page = first;
    store->sequence = 1U;
    store->nextSlot = 1U;
  }
  if (store->nextSlot >= FWU_SLOTS_PER_PAGE)
  {
    return false;
  }

  makeRecord(&rec, type, location, count, imageCrc, imageLength);
  uint32_t addr = store->page + (uint32_t) store->nextSlot * FWU_FLASH_WRITE_SIZE;
  store->nextSlot++;
  return ops->write16(addr, &rec);
}

/* Writes one record of a compaction at *slot */
static bool putRecord(const fwu_flash_ops_t *ops,
    uint32_t page,
    uint16_t *slot,
    fwu_rec_type_t type,
    fwu_loc_t location,
    uint8_t count,
    uint32_t crc,
    uint32_t length)
{
  fwu_record_t rec;

  makeRecord(&rec, type, location, count, crc, length);
  bool ok = ops->write16(page + (uint32_t) (*slot) * FWU_FLASH_WRITE_SIZE, &rec);
  (*slot)++;
  return ok;
}

static bool
compactInto(const fwu_flash_ops_t *ops, fwu_store_t *store, const fwu_state_t *state, uint32_t target)
{
  uint32_t oldPage = store->page;
  uint16_t slot = 1U;
  bool ok;

  ok = ops->erasePage(target);

  /* The records below rebuild state when replayed in this order */
  if (ok && state->confirmedValid)
  {
    ok = putRecord(ops, target, &slot, FWU_REC_ADOPT, FWU_LOC_APP, 0U,
        state->confirmedCrc, state->confirmedLength);
  }
  if (ok && state->failedTrialValid)
  {
    ok = putRecord(ops, target, &slot, FWU_REC_TRIAL, FWU_LOC_NONE, 0U,
             state->failedTrialCrc, 0U)
        && putRecord(ops, target, &slot, FWU_REC_TRIAL_FAILED, FWU_LOC_NONE, 0U,
            state->failedTrialCrc, 0U);
  }
  for (uint8_t i = 0U; ok && i < 2U; i++)
  {
    const fwu_area_state_t *a = &state->area[i];
    fwu_loc_t loc = (i == 0U) ? FWU_LOC_AREA1 : FWU_LOC_AREA2;

    switch (a->status)
    {
      case FWU_AREA_DOWNLOADING:
        ok = putRecord(ops, target, &slot, FWU_REC_DL_START, loc, 0U, a->crc, a->length);
        break;
      case FWU_AREA_READY:
        ok = putRecord(ops, target, &slot, FWU_REC_INSTALL, loc, 0U, a->crc, a->length);
        break;
      case FWU_AREA_BACKUP_PARTIAL:
        ok = putRecord(ops, target, &slot, FWU_REC_BACKUP_START, loc, 0U, a->crc, a->length);
        break;
      case FWU_AREA_COPY:
        ok = putRecord(ops, target, &slot, FWU_REC_BACKUP_START, loc, 0U, a->crc, a->length)
            && putRecord(ops, target, &slot, FWU_REC_BACKUP_DONE, loc, 0U, a->crc, a->length);
        break;
      default:
        break; /* empty, or the trial source, which the TRIAL record restores */
    }
  }
  if (ok && state->installPending)
  {
    /* only the area named last by INSTALL is pending: write it again so
     * replay picks the same one */
    const fwu_area_state_t *a = areaFor((fwu_state_t *) state, state->installArea);
    if (a != NULL)
    {
      ok = putRecord(ops, target, &slot, FWU_REC_INSTALL,
          (fwu_loc_t) state->installArea, 0U, a->crc, a->length);
    }
  }
  if (ok && state->trialActive)
  {
    if (state->trialSource != FWU_LOC_NONE)
    {
      ok = putRecord(ops, target, &slot, FWU_REC_INSTALL,
          (fwu_loc_t) state->trialSource, 0U, state->trialCrc, state->trialLength);
    }
    ok = ok
        && putRecord(ops, target, &slot, FWU_REC_TRIAL,
            (fwu_loc_t) state->trialSource, 0U, state->trialCrc, state->trialLength);
    if (ok && state->attempts != 0U)
    {
      ok = putRecord(ops, target, &slot, FWU_REC_ATTEMPT, FWU_LOC_APP,
          state->attempts, state->trialCrc, 0U);
    }
  }
  if (ok)
  {
    ok = putRecord(ops, target, &slot, FWU_REC_RESULT, FWU_LOC_NONE,
        state->lastResult, 0U, 0U);
  }

  /* the commit */
  if (ok)
  {
    ok = writeHeader(ops, target, store->sequence + 1U);
  }
  if (!ok)
  {
    return false;
  }

  store->page = target;
  store->sequence++;
  store->nextSlot = slot;

  if (oldPage != 0U && oldPage != target)
  {
    (void) ops->erasePage(oldPage); /* a failure here leaves a lower page, which loses */
  }
  return true;
}

bool ShimFwu_compact(const fwu_flash_ops_t *ops, fwu_store_t *store, const fwu_state_t *state)
{
  if (store->page == 0U)
  {
    /* neither page is current: either will do, page 2 if page 1 fails */
    return compactInto(ops, store, state, FWU_STATUS_PAGE1_ADDR)
        || compactInto(ops, store, state, FWU_STATUS_PAGE2_ADDR);
  }
  uint32_t other = (store->page == FWU_STATUS_PAGE1_ADDR) ? FWU_STATUS_PAGE2_ADDR :
                                                            FWU_STATUS_PAGE1_ADDR;

  if (compactInto(ops, store, state, other))
  {
    return true;
  }
  /* The header may have landed though its write reported a failure: then the
   * other page is current already, and a compaction in place would give the
   * old page the same sequence number (a tie, which page 1 wins whichever
   * page the records then go to) */
  fwu_store_t now;
  fwu_state_t replay;
  ShimFwu_scan(ops, &now, &replay);
  if (now.page == other)
  {
    uint32_t oldPage = store->page;

    *store = now;
    (void) ops->erasePage(oldPage);
    return true;
  }
  /* The other page will not take the records (a page that will not erase or
   * program): compact into the current page itself, or the records would
   * fill and stop every update for good. That has no commit: a power cut
   * between the erase and the header loses the records, and the boot stage
   * then adopts what is in the app slot, as after erasing the status pages.
   * Harmless while the confirmed firmware runs; not during a trial, whose
   * image would be adopted untried. */
  if (state->trialActive)
  {
    return false;
  }
  return compactInto(ops, store, state, store->page);
}

fwu_loc_t ShimFwu_confirmedCopy(const fwu_state_t *state)
{
  if (!state->confirmedValid)
  {
    return FWU_LOC_NONE;
  }
  for (uint8_t i = 0U; i < 2U; i++)
  {
    if (state->area[i].status == FWU_AREA_COPY && state->area[i].crc == state->confirmedCrc)
    {
      return (i == 0U) ? FWU_LOC_AREA1 : FWU_LOC_AREA2;
    }
  }
  return FWU_LOC_NONE;
}

#endif /* SHIMMER3R || SHIMMER_HOST_TEST */
