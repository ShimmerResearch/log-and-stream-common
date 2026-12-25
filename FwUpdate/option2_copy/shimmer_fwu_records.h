/*
 * shimmer_fwu_records.h
 *
 * DEV-699: the update records, kept in two 8 KB flash pages
 * (FWU_STATUS_PAGE1_ADDR, FWU_STATUS_PAGE2_ADDR).
 *
 * The boot stage reads this format for the life of the product and cannot be
 * updated in the field, so once released it never changes: record type values
 * stay fixed, new types take new values, and an unknown type is skipped.
 *
 * PAGE. 512 places of 16 bytes. Everything on a page is stored twice, as two
 * flash writes side by side: the header in places 0 and 1, then up to 255
 * records, one to a pair of places (2 and 3, 4 and 5, ...). A record is
 * appended to the first pair with both places erased. Of two pages with a
 * valid header, the one with the higher sequence number is current.
 *
 * TWO COPIES. Each copy is read back after it is written, and a write has
 * succeeded when at least one copy reads back right. A reader takes whichever
 * copy checks out, so one copy that becomes unreadable (a torn write, a word
 * the chip's error check fails) loses nothing. Both copies of the same entry
 * lost is not covered: the record is then skipped, as before.
 *
 * TORN WRITES. A power cut during a write leaves a place that either fails the
 * chip's error check (the read reports an error) or fails the record's own CRC.
 * A pair with neither copy good is skipped and the record before it stands. A
 * place is only ever written once between erases.
 *
 * COMPACTION. Only the boot stage compacts, and only between starts:
 *   1. erase the other page;
 *   2. write the live state there as records;
 *   3. write that page's header with the sequence number plus one (the commit);
 *   4. erase the old page.
 * A power cut before step 3 leaves the old page current; the other page has
 * records and no header, and the next compaction erases it at step 1.
 *
 * The code here touches flash only through fwu_flash_ops_t, so the host tests
 * run it against a simulated flash that can tear any write.
 */

#ifndef SHIMMER_FWU_RECORDS_H
#define SHIMMER_FWU_RECORDS_H

#include <stdbool.h>
#include <stdint.h>

#define FWU_PAGE_MAGIC         0x31555746UL /* "FWU1" in memory order */
/* 2: every entry stored twice. Pages of format 1 (development builds before
 * 23 December 2026) are not read: to this code they hold no records. */
#define FWU_RECORD_FORMAT      2U
#define FWU_SLOTS_PER_PAGE     512U /* places; 0 and 1 hold the header */
#define FWU_SLOTS_PER_RECORD   2U   /* each record is written twice */
#define FWU_FIRST_RECORD_SLOT  2U
/* The boot stage compacts when fewer places than this are left (32 records),
 * so the firmware, which never compacts, always has room for a whole update */
#define FWU_COMPACT_BELOW_FREE 64U

/* Record types. Values are fixed for ever; 0x00 and 0xFF are never used. */
typedef enum
{
  FWU_REC_DL_START = 0x01, /* firmware: before the first erase of a download */
  FWU_REC_INSTALL = 0x02,  /* firmware: the image in a holding area is ready */
  FWU_REC_TRIAL = 0x03, /* image copied to the app slot, on trial. location = its holding area */
  FWU_REC_ATTEMPT = 0x04, /* boot stage: one start of the trial image. count = starts so far */
  FWU_REC_CONFIRM = 0x05,      /* firmware: the trial image is healthy */
  FWU_REC_TRIAL_FAILED = 0x06, /* boot stage */
  FWU_REC_ADOPT = 0x07,      /* boot stage: an image programmed from outside */
  FWU_REC_INVALIDATE = 0x08, /* a holding area's image is no longer valid */
  FWU_REC_BACKUP_START = 0x09, /* firmware: copying itself to a holding area */
  FWU_REC_BACKUP_DONE = 0x0A,  /* firmware: the copy is checked */
  FWU_REC_RESULT = 0x0B, /* outcome of the last update. count = fwu_result_t */
} fwu_rec_type_t;

typedef enum
{
  FWU_LOC_NONE = 0,
  FWU_LOC_APP = 1,
  FWU_LOC_AREA1 = 2,
  FWU_LOC_AREA2 = 3,
} fwu_loc_t;

typedef enum
{
  FWU_RESULT_NONE = 0,
  FWU_RESULT_SUCCESS = 1,
  FWU_RESULT_FAILED = 2,     /* rolled back to the previous firmware */
  FWU_RESULT_INCOMPLETE = 3, /* refused or abandoned before a trial */
} fwu_result_t;

typedef struct
{
  uint8_t type;     /* fwu_rec_type_t */
  uint8_t format;   /* FWU_RECORD_FORMAT */
  uint8_t location; /* fwu_loc_t */
  uint8_t count;    /* attempts or result, otherwise 0 */
  uint32_t imageCrc32;
  uint32_t imageLength;
  uint32_t recordCrc32; /* over the 12 bytes above */
} fwu_record_t;

typedef struct
{
  uint32_t magic; /* FWU_PAGE_MAGIC */
  uint16_t format;
  uint16_t reserved;
  uint32_t sequence;
  uint32_t headerCrc32; /* over the 12 bytes above */
} fwu_page_header_t;

/* Flash access. read returns false when the chip reports an error on the read
 * (a slot torn by a power cut). write16 writes one 16-byte slot; erasePage
 * erases the 8 KB page at addr. */
typedef struct
{
  bool (*read)(uint32_t addr, void *dst, uint32_t len);
  bool (*write16)(uint32_t addr, const void *src);
  bool (*erasePage)(uint32_t addr);
} fwu_flash_ops_t;

typedef enum
{
  FWU_AREA_EMPTY = 0,
  FWU_AREA_DOWNLOADING,    /* a download was started into it */
  FWU_AREA_READY,          /* a checked image, waiting to be installed */
  FWU_AREA_BACKUP_PARTIAL, /* the firmware's copy of itself was started */
  FWU_AREA_COPY,           /* a checked copy of the confirmed firmware */
  FWU_AREA_TRIAL_SOURCE,   /* the image now on trial came from here */
} fwu_area_status_t;

typedef struct
{
  uint8_t status; /* fwu_area_status_t */
  uint32_t crc;
  uint32_t length;
} fwu_area_state_t;

/* What the records say, replayed into one state */
typedef struct
{
  bool confirmedValid; /* the firmware that should run when no trial is on */
  uint32_t confirmedCrc;
  uint32_t confirmedLength;

  bool trialActive;
  uint32_t trialCrc;
  uint32_t trialLength;
  uint8_t trialSource; /* fwu_loc_t */
  uint8_t attempts;

  bool failedTrialValid; /* the last image that failed its trial, never adopted */
  uint32_t failedTrialCrc;

  bool installPending;
  uint8_t installArea; /* fwu_loc_t */

  fwu_area_state_t area[2]; /* [0] = FWU_LOC_AREA1, [1] = FWU_LOC_AREA2 */

  uint8_t lastResult; /* fwu_result_t */
} fwu_state_t;

/* Where records go */
typedef struct
{
  uint32_t page;     /* current page address, 0 when neither page is valid */
  uint32_t sequence; /* its sequence number */
  uint16_t nextSlot; /* first place of the next record pair; FWU_SLOTS_PER_PAGE when full */
} fwu_store_t;

/* Reads both pages and replays the current one into state. Writes nothing. */
void ShimFwu_scan(const fwu_flash_ops_t *ops, fwu_store_t *store, fwu_state_t *state);

/* Fills in the record's format and CRC, then appends it, twice. Creates the
 * first page if there is none (page 1, or page 2 if page 1 will not take one).
 * Returns true if at least one copy reads back right; false if the page is full
 * or neither copy does. A failed write still uses its pair of places (the
 * reader steps over it), unless both are still erased. */
bool ShimFwu_append(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    fwu_rec_type_t type,
    fwu_loc_t location,
    uint8_t count,
    uint32_t imageCrc,
    uint32_t imageLength);

/* Boot stage only: writes state to the other page and makes it current (with
 * no current page, page 1, else page 2). If the other page will not take it,
 * and no trial is on, the current page is compacted in place (erased and
 * rewritten, with no commit: a power cut in between loses the records).
 * Returns false if that failed too. Scan again afterwards. */
bool ShimFwu_compact(const fwu_flash_ops_t *ops, fwu_store_t *store, const fwu_state_t *state);

/* Applies one record to a state (what scan does for each slot). Exposed for
 * the tests and for the firmware, which keeps its state in step as it appends. */
void ShimFwu_apply(fwu_state_t *state, const fwu_record_t *rec);

/* A state with no records: nothing confirmed, nothing in progress */
void ShimFwu_stateInit(fwu_state_t *state);

/* The holding area that holds a checked copy of the confirmed firmware, or
 * FWU_LOC_NONE */
fwu_loc_t ShimFwu_confirmedCopy(const fwu_state_t *state);

#endif /* SHIMMER_FWU_RECORDS_H */
