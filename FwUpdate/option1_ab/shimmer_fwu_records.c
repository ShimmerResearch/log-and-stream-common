/* DEV-1178: both DEV-699 layouts are carried on this branch until one is
 * chosen; the other is then removed. This file is layout 1, option 1 (A/B slots),
 * built only with FWU_LAYOUT=1. Copied from the DEV-699 branch as is
 * (log-and-stream-common 819c347). */
#if defined(FWU_LAYOUT) && (FWU_LAYOUT == 1)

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
_Static_assert(FWU_ENTRIES_PER_PAGE *FWU_FLASH_WRITE_SIZE == FWU_FLASH_PAGE_SIZE,
    "entries fill the page");

#define RECORD_CRC_BYTES 12U

typedef enum
{
  PAGE_BLANK,   /* header entry erased */
  PAGE_VALID,   /* header checks out */
  PAGE_INVALID, /* header entry written but not valid: an unfinished compaction */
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

static fwu_slot_state_t *slotFor(fwu_state_t *state, uint8_t slot)
{
  if (slot == FWU_SLOT_A)
  {
    return &state->slot[0];
  }
  if (slot == FWU_SLOT_B)
  {
    return &state->slot[1];
  }
  return NULL;
}

/* Everything on a status page is stored twice, in two flash writes side by
 * side. Each copy is read back: what reads back is what counts, whatever the
 * write reported. The pair has been written when either copy is right. */
static bool writePair(const fwu_flash_ops_t *ops, uint32_t addr, const void *src)
{
  bool good = false;

  for (uint32_t i = 0U; i < 2U; i++)
  {
    uint8_t back[FWU_FLASH_WRITE_SIZE];
    uint32_t at = addr + i * FWU_FLASH_WRITE_SIZE;

    (void) ops->write16(at, src);
    if (ops->read(at, back, sizeof(back)) && memcmp(back, src, sizeof(back)) == 0)
    {
      good = true;
    }
  }
  return good;
}

typedef enum
{
  PAIR_BLANK, /* both entries erased: the end of the list */
  PAIR_BAD,   /* written, and neither copy checks out: skipped */
  PAIR_GOOD,  /* *rec holds the copy that checks out */
} pair_kind_t;

static pair_kind_t readPair(const fwu_flash_ops_t *ops, uint32_t addr, fwu_record_t *rec)
{
  pair_kind_t kind = PAIR_BLANK;

  for (uint32_t i = 0U; i < 2U; i++)
  {
    bool readOk = ops->read(addr + i * FWU_FLASH_WRITE_SIZE, rec, sizeof(*rec));

    if (readOk && isErased((const uint8_t *) rec, sizeof(*rec)))
    {
      continue;
    }
    if (readOk && rec->format == FWU_RECORD_FORMAT
        && rec->recordCrc32 == ShimFwu_crc32(0U, (const uint8_t *) rec, RECORD_CRC_BYTES))
    {
      return PAIR_GOOD;
    }
    kind = PAIR_BAD; /* torn, damaged, or a format this code does not know */
  }
  return kind;
}

static page_kind_t readHeaderCopy(const fwu_flash_ops_t *ops, uint32_t addr, uint32_t *sequence)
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

/* The page header, from whichever copy checks out. Blank only if both are. */
static page_kind_t readHeader(const fwu_flash_ops_t *ops, uint32_t addr, uint32_t *sequence)
{
  page_kind_t first = readHeaderCopy(ops, addr, sequence);

  if (first == PAGE_VALID)
  {
    return first;
  }
  page_kind_t second = readHeaderCopy(ops, addr + FWU_FLASH_WRITE_SIZE, sequence);

  return (second == PAGE_VALID || first == PAGE_BLANK) ? second : first;
}

static bool writeHeader(const fwu_flash_ops_t *ops, uint32_t addr, uint32_t sequence)
{
  fwu_page_header_t hdr;

  hdr.magic = FWU_PAGE_MAGIC;
  hdr.format = FWU_RECORD_FORMAT;
  hdr.reserved = 0xFFFFU;
  hdr.sequence = sequence;
  hdr.headerCrc32 = ShimFwu_crc32(0U, (const uint8_t *) &hdr, RECORD_CRC_BYTES);
  return writePair(ops, addr, &hdr);
}

static void makeRecord(fwu_record_t *rec,
    fwu_rec_type_t type,
    fwu_slot_t slot,
    uint8_t count,
    uint32_t imageCrc,
    uint32_t imageLength)
{
  rec->type = (uint8_t) type;
  rec->format = FWU_RECORD_FORMAT;
  rec->slot = (uint8_t) slot;
  rec->count = count;
  rec->imageCrc32 = imageCrc;
  rec->imageLength = imageLength;
  rec->recordCrc32 = ShimFwu_crc32(0U, (const uint8_t *) rec, RECORD_CRC_BYTES);
}

void ShimFwu_stateInit(fwu_state_t *state)
{
  memset(state, 0, sizeof(*state));
  state->confirmedSlot = FWU_SLOT_NONE;
  state->trialSlot = FWU_SLOT_NONE;
  state->installSlot = FWU_SLOT_NONE;
  state->lastResult = FWU_RESULT_NONE;
  state->pendingRoute = FWU_ROUTE_NONE;
  state->lastRoute = FWU_ROUTE_NONE;
}

static void setSlot(fwu_slot_state_t *s, fwu_slot_status_t status, uint32_t crc, uint32_t length)
{
  s->status = (uint8_t) status;
  s->crc = crc;
  s->length = length;
}

/* The image in slot becomes the confirmed firmware, as a CONFIRM does: the
 * firmware it replaces stays in its slot as the fallback */
static void confirmSlot(fwu_state_t *state, uint8_t slot, uint32_t crc, uint32_t length)
{
  fwu_slot_state_t *t = slotFor(state, slot);
  fwu_slot_state_t *old = slotFor(state, state->confirmedSlot);

  if (t == NULL)
  {
    return;
  }
  if (old != NULL && state->confirmedSlot != slot)
  {
    old->status = FWU_SLOT_FALLBACK;
  }
  setSlot(t, FWU_SLOT_CONFIRMED, crc, length);
  state->confirmedSlot = slot;
  state->trialActive = false;
  if (state->installPending && state->installSlot == slot)
  {
    state->installPending = false;
  }
  state->lastResult = FWU_RESULT_SUCCESS;
  state->lastRoute = state->pendingRoute;
}

void ShimFwu_apply(fwu_state_t *state, const fwu_record_t *rec)
{
  fwu_slot_state_t *s = slotFor(state, rec->slot);

  switch (rec->type)
  {
    case FWU_REC_DL_START:
      if (s != NULL)
      {
        /* a download into the other slot while a trial is on record: the
         * firmware refuses Start while it runs on trial, so the trial was
         * confirmed, and its CONFIRM is the record that could not be read */
        if (state->trialActive && state->trialSlot != rec->slot)
        {
          const fwu_slot_state_t *t = slotFor(state, state->trialSlot);

          if (t != NULL)
          {
            confirmSlot(state, state->trialSlot, t->crc, t->length);
          }
        }
        setSlot(s, FWU_SLOT_DOWNLOADING, rec->imageCrc32, rec->imageLength);
        if (state->installPending && state->installSlot == rec->slot)
        {
          state->installPending = false;
        }
        if (state->confirmedSlot == rec->slot)
        {
          state->confirmedSlot = FWU_SLOT_NONE; /* never: the firmware writes the other slot */
        }
      }
      break;

    case FWU_REC_INSTALL:
      if (s != NULL)
      {
        setSlot(s, FWU_SLOT_READY, rec->imageCrc32, rec->imageLength);
        state->installPending = true;
        state->installSlot = rec->slot;
        state->pendingRoute = rec->count;
      }
      break;

    case FWU_REC_TRIAL:
      if (s != NULL)
      {
        setSlot(s, FWU_SLOT_TRIAL, rec->imageCrc32, rec->imageLength);
        state->trialActive = true;
        state->trialSlot = rec->slot;
        state->attempts = 0U;
        state->installPending = false;
        state->pendingRoute = rec->count;
      }
      break;

    case FWU_REC_ATTEMPT:
      if (state->trialActive)
      {
        state->attempts = rec->count;
      }
      break;

    case FWU_REC_CONFIRM:
    {
      fwu_slot_state_t *t = slotFor(state, state->trialSlot);

      if (state->trialActive && t != NULL && rec->imageCrc32 == t->crc)
      {
        confirmSlot(state, state->trialSlot, t->crc, t->length);
      }
      else if (!state->trialActive && s != NULL && rec->imageLength != 0U)
      {
        /* no trial on record: its TRIAL could not be read. The CONFIRM
         * names the slot, the CRC and the length, which is enough: the
         * firmware writes it only for the image it runs on trial */
        confirmSlot(state, rec->slot, rec->imageCrc32, rec->imageLength);
      }
      break;
    }

    case FWU_REC_TRIAL_FAILED:
    {
      fwu_slot_state_t *t = slotFor(state, state->trialSlot);

      if (state->trialActive && t != NULL)
      {
        t->status = FWU_SLOT_REJECTED; /* keeps its CRC: that image is never adopted */
        state->trialActive = false;
        state->lastResult = FWU_RESULT_FAILED;
      }
      break;
    }

    case FWU_REC_ADOPT:
      if (s != NULL)
      {
        fwu_slot_state_t *old = slotFor(state, state->confirmedSlot);
        if (old != NULL && state->confirmedSlot != rec->slot)
        {
          old->status = FWU_SLOT_FALLBACK;
        }
        /* a download waiting to be tried is dropped: it was made against a
         * firmware that is no longer the one running */
        for (uint8_t i = 0U; i < 2U; i++)
        {
          if (state->slot[i].status == FWU_SLOT_READY)
          {
            state->slot[i].status = FWU_SLOT_REJECTED;
          }
        }
        setSlot(s, FWU_SLOT_CONFIRMED, rec->imageCrc32, rec->imageLength);
        state->confirmedSlot = rec->slot;
        state->trialActive = false;
        state->installPending = false;
        /* a new image flashed from outside is an update too: it succeeded, and
         * its route is recorded. A fallback (count 0) is not an update. */
        if (rec->count != FWU_ROUTE_NONE)
        {
          state->lastResult = FWU_RESULT_SUCCESS;
          state->lastRoute = rec->count;
        }
      }
      break;

    case FWU_REC_REJECT:
      if (s != NULL)
      {
        setSlot(s, FWU_SLOT_REJECTED, rec->imageCrc32, rec->imageLength);
        if (state->installPending && state->installSlot == rec->slot)
        {
          state->installPending = false;
        }
        if (state->confirmedSlot == rec->slot)
        {
          state->confirmedSlot = FWU_SLOT_NONE;
        }
      }
      break;

    case FWU_REC_KNOWN:
      if (s != NULL)
      {
        setSlot(s, FWU_SLOT_FALLBACK, rec->imageCrc32, rec->imageLength);
        /* a new image kept in the confirmed slot replaces the confirmed one
         * there: until an ADOPT names one, nothing is confirmed (a compaction
         * must not write the kept image back as confirmed) */
        if (state->confirmedSlot == rec->slot)
        {
          state->confirmedSlot = FWU_SLOT_NONE;
        }
      }
      break;

    case FWU_REC_RESULT:
      state->lastResult = rec->count;
      break;

    case FWU_REC_ROUTE:
      state->lastRoute = rec->count;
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
  store->nextEntry = FWU_FIRST_RECORD_ENTRY;

  for (int i = 0; i < 2; i++)
  {
    kind[i] = readHeader(ops, pageAddr[i], &seq[i]);
    if (kind[i] == PAGE_VALID && (current < 0 || seq[i] > seq[current]))
    {
      current = i;
    }
  }
  if (current < 0)
  {
    return;
  }

  store->page = pageAddr[current];
  store->sequence = seq[current];

  uint16_t entry;
  for (entry = FWU_FIRST_RECORD_ENTRY; entry < FWU_ENTRIES_PER_PAGE; entry += 2U)
  {
    fwu_record_t rec;
    pair_kind_t pair
        = readPair(ops, store->page + (uint32_t) entry * FWU_FLASH_WRITE_SIZE, &rec);

    if (pair == PAIR_BLANK)
    {
      break;
    }
    if (pair == PAIR_GOOD)
    {
      ShimFwu_apply(state, &rec);
    }
  }
  store->nextEntry = entry;
}

bool ShimFwu_append(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    fwu_rec_type_t type,
    fwu_slot_t slot,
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
    store->nextEntry = FWU_FIRST_RECORD_ENTRY;
  }
  if (store->nextEntry >= FWU_ENTRIES_PER_PAGE)
  {
    return false;
  }

  makeRecord(&rec, type, slot, count, imageCrc, imageLength);
  uint32_t addr = store->page + (uint32_t) store->nextEntry * FWU_FLASH_WRITE_SIZE;
  if (writePair(ops, addr, &rec))
  {
    store->nextEntry += 2U;
    return true;
  }
  /* neither copy is right. A pair that is not blank is stepped over (the
   * reader skips it); a blank one, which will not program, stays where it is:
   * the reader stops at it, so nothing may be written past it */
  if (readPair(ops, addr, &rec) != PAIR_BLANK)
  {
    store->nextEntry += 2U;
  }
  return false;
}

/* Writes one record of a compaction at *entry */
static bool putRecord(const fwu_flash_ops_t *ops,
    uint32_t page,
    uint16_t *entry,
    fwu_rec_type_t type,
    fwu_slot_t slot,
    uint8_t count,
    uint32_t crc,
    uint32_t length)
{
  fwu_record_t rec;

  makeRecord(&rec, type, slot, count, crc, length);
  bool ok = writePair(ops, page + (uint32_t) (*entry) * FWU_FLASH_WRITE_SIZE, &rec);
  (*entry) += 2U;
  return ok;
}

static bool compactInto(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    const fwu_state_t *state,
    uint32_t target);

bool ShimFwu_compact(const fwu_flash_ops_t *ops, fwu_store_t *store, const fwu_state_t *state)
{
  if (store->page == 0U)
  {
    /* neither page is current: either will do, page 2 if page 1 fails */
    return compactInto(ops, store, state, FWU_STATUS_PAGE1_ADDR)
        || compactInto(ops, store, state, FWU_STATUS_PAGE2_ADDR);
  }
  return compactInto(ops, store, state,
      (store->page == FWU_STATUS_PAGE1_ADDR) ? FWU_STATUS_PAGE2_ADDR : FWU_STATUS_PAGE1_ADDR);
}

static bool
compactInto(const fwu_flash_ops_t *ops, fwu_store_t *store, const fwu_state_t *state, uint32_t target)
{
  uint32_t oldPage = store->page;
  uint16_t entry = FWU_FIRST_RECORD_ENTRY;
  bool ok;

  ok = ops->erasePage(target);

  /* The records below rebuild state when replayed in this order: the fallback
   * before the confirmed slot (ADOPT turns a confirmed slot into a fallback),
   * then the slots in progress, then the result and the route. The ADOPT here
   * carries no route, so it does not count as an update. */
  for (uint8_t i = 0U; ok && i < 2U; i++)
  {
    const fwu_slot_state_t *s = &state->slot[i];
    fwu_slot_t slot = (i == 0U) ? FWU_SLOT_A : FWU_SLOT_B;

    if (s->status == FWU_SLOT_FALLBACK)
    {
      ok = putRecord(ops, target, &entry, FWU_REC_KNOWN, slot, 0U, s->crc, s->length);
    }
  }
  if (ok && state->confirmedSlot != FWU_SLOT_NONE)
  {
    const fwu_slot_state_t *s = ShimFwu_slotState(state, (fwu_slot_t) state->confirmedSlot);
    ok = putRecord(ops, target, &entry, FWU_REC_ADOPT,
        (fwu_slot_t) state->confirmedSlot, 0U, s->crc, s->length);
  }
  for (uint8_t i = 0U; ok && i < 2U; i++)
  {
    const fwu_slot_state_t *s = &state->slot[i];
    fwu_slot_t slot = (i == 0U) ? FWU_SLOT_A : FWU_SLOT_B;

    switch (s->status)
    {
      case FWU_SLOT_REJECTED:
        ok = putRecord(ops, target, &entry, FWU_REC_REJECT, slot, 0U, s->crc, s->length);
        break;
      case FWU_SLOT_DOWNLOADING:
        ok = putRecord(ops, target, &entry, FWU_REC_DL_START, slot, 0U, s->crc, s->length);
        break;
      case FWU_SLOT_TRIAL:
        ok = putRecord(ops, target, &entry, FWU_REC_TRIAL, slot,
            state->pendingRoute, s->crc, s->length);
        if (ok && state->attempts != 0U)
        {
          ok = putRecord(ops, target, &entry, FWU_REC_ATTEMPT, slot,
              state->attempts, s->crc, 0U);
        }
        break;
      case FWU_SLOT_READY:
        ok = putRecord(ops, target, &entry, FWU_REC_INSTALL, slot,
            state->pendingRoute, s->crc, s->length);
        break;
      default:
        break; /* empty, or written above */
    }
  }
  if (ok)
  {
    ok = putRecord(ops, target, &entry, FWU_REC_RESULT, FWU_SLOT_NONE,
        state->lastResult, 0U, 0U);
  }
  if (ok && state->lastRoute != FWU_ROUTE_NONE)
  {
    ok = putRecord(ops, target, &entry, FWU_REC_ROUTE, FWU_SLOT_NONE,
        state->lastRoute, 0U, 0U);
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
  store->nextEntry = entry;
  if (oldPage != 0U)
  {
    (void) ops->erasePage(oldPage); /* a failure here leaves a lower page, which loses */
  }
  return true;
}

const fwu_slot_state_t *ShimFwu_slotState(const fwu_state_t *state, fwu_slot_t slot)
{
  return slotFor((fwu_state_t *) state, (uint8_t) slot);
}

bool ShimFwu_slotNamed(const fwu_state_t *state, fwu_slot_t slot, uint32_t crc)
{
  const fwu_slot_state_t *s = ShimFwu_slotState(state, slot);

  return s != NULL && s->status != FWU_SLOT_EMPTY && s->crc == crc;
}

#endif /* SHIMMER3R || SHIMMER_HOST_TEST */

#endif /* FWU_LAYOUT == 1 */
