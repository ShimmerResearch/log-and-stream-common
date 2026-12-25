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
 * PAGE. 512 entries of 16 bytes. Everything on the page is stored twice, in
 * two flash writes side by side: the header in entries 0 and 1, then up to 255
 * records, each in a pair of entries from entry 2 on. A record is appended to
 * the first pair with both entries erased. Of two pages with a valid header,
 * the one with the higher sequence number is current.
 *
 * COPIES. Each copy is read back as it is written, and a write has worked when
 * at least one copy reads back right. A reader uses whichever copy checks out
 * (the chip's error check and the record's own CRC), and skips a pair with
 * neither: a power cut during both writes, or both copies damaged later. A
 * single damaged or torn copy loses nothing. The list ends at the first pair
 * with both entries erased. An entry is only ever written once between
 * erases.
 *
 * COMPACTION. Only the boot stage compacts, and only between starts:
 *   1. erase the other page;
 *   2. write the live state there as records;
 *   3. write that page's header with the sequence number plus one (the commit);
 *   4. erase the old page.
 * A power cut before step 3 leaves the old page current; the other page has
 * records and no header, and the next compaction erases it at step 1.
 *
 * SLOTS. Each record that is about a firmware image names the slot it is in
 * (fwu_slot_t, shimmer_fwu_layout.h) and the image's CRC. An image in a slot
 * is "named" when the records say that slot holds that CRC; a valid image no
 * record names was programmed from outside (ST's DFU, the dock, a debug probe).
 *
 * The code here touches flash only through fwu_flash_ops_t, so the host tests
 * run it against a simulated flash that can tear any write.
 */

#ifndef SHIMMER_FWU_RECORDS_H
#define SHIMMER_FWU_RECORDS_H

#include <stdbool.h>
#include <stdint.h>

#include "shimmer_fwu_layout.h"

#define FWU_PAGE_MAGIC         0x31555746UL /* "FWU1" in memory order */
/* 2: records and header stored in pairs. Pages of format 1 (development
 * builds before that) read as invalid: no records, so the firmware found is
 * adopted. */
#define FWU_RECORD_FORMAT      2U
#define FWU_ENTRIES_PER_PAGE   512U /* entries 0 and 1 are the header */
#define FWU_FIRST_RECORD_ENTRY 2U /* records take entries in pairs from here */
/* The boot stage compacts when fewer entries than this are left (32 records),
 * so the firmware, which never compacts, always has room for a whole update */
#define FWU_COMPACT_BELOW_FREE 64U

/* Record types. Values are fixed for ever; 0x00 and 0xFF are never used, and
 * 0x09 and 0x0A are left unused. */
typedef enum
{
  FWU_REC_DL_START = 0x01, /* firmware: a download into a slot has started. Written just
                            * AFTER the slot's first page is erased (never before: a valid
                            * old image under a new name would be adopted untried) */
  FWU_REC_INSTALL = 0x02, /* firmware: the slot's image is complete and checked: start it on
                           * trial. count = fwu_route_t it arrived by (USB or Bluetooth) */
  FWU_REC_TRIAL = 0x03, /* boot stage: the slot's image is on trial. count = its fwu_route_t */
  FWU_REC_ATTEMPT = 0x04, /* boot stage: one start of the trial image. count = starts so far */
  FWU_REC_CONFIRM = 0x05,      /* firmware: the trial image is healthy */
  FWU_REC_TRIAL_FAILED = 0x06, /* boot stage: the trial image used up its starts */
  FWU_REC_ADOPT = 0x07, /* boot stage: the slot's image becomes the confirmed firmware.
                         * count = fwu_route_t of a new image flashed from outside (ST's
                         * bootloader or the dock), 0 for a fallback or a compaction */
  FWU_REC_REJECT = 0x08, /* either: the slot's image must never be started */
  FWU_REC_RESULT = 0x0B, /* outcome of the last update. count = fwu_result_t */
  FWU_REC_KNOWN = 0x0C, /* boot stage: a valid image kept in the slot as a fallback */
  FWU_REC_ROUTE = 0x0D, /* compaction: how the last successful update came. count = fwu_route_t */
} fwu_rec_type_t;

/* How a firmware image reached the unit: by the update commands over USB-C or
 * Bluetooth, or written from outside the firmware, through ST's bootloader
 * entered from the boot stage (0x09 or the button hold) or through the dock
 * (which forces ST's bootloader with BOOT0 and NRST, so the boot stage never
 * runs first). SWD is not told apart from the dock. */
typedef enum
{
  FWU_ROUTE_NONE = 0,
  FWU_ROUTE_USB = 1,       /* = FWU_LINK_USB */
  FWU_ROUTE_BLUETOOTH = 2, /* = FWU_LINK_BLUETOOTH */
  FWU_ROUTE_ST_BOOTLOADER = 3,
  FWU_ROUTE_DOCK = 4,
} fwu_route_t;

typedef enum
{
  FWU_RESULT_NONE = 0,
  FWU_RESULT_SUCCESS = 1,
  FWU_RESULT_FAILED = 2,     /* rolled back to the previous firmware */
  FWU_RESULT_INCOMPLETE = 3, /* refused or abandoned before a trial */
} fwu_result_t;

typedef struct
{
  uint8_t type;   /* fwu_rec_type_t */
  uint8_t format; /* FWU_RECORD_FORMAT */
  uint8_t slot;   /* fwu_slot_t */
  uint8_t count;  /* attempts or result, otherwise 0 */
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
 * (an entry torn by a power cut). write16 writes one 16-byte entry; erasePage
 * erases the 8 KB page at addr. */
typedef struct
{
  bool (*read)(uint32_t addr, void *dst, uint32_t len);
  bool (*write16)(uint32_t addr, const void *src);
  bool (*erasePage)(uint32_t addr);
} fwu_flash_ops_t;

/* What the records say one slot holds */
typedef enum
{
  FWU_SLOT_EMPTY = 0,   /* nothing the records know of */
  FWU_SLOT_DOWNLOADING, /* a download was started into it */
  FWU_SLOT_READY,     /* a checked image, to start on trial at the next reset */
  FWU_SLOT_TRIAL,     /* the image on trial */
  FWU_SLOT_CONFIRMED, /* the confirmed firmware */
  FWU_SLOT_FALLBACK, /* a good image that is not the confirmed one: the previous
                        firmware, or the other half of a full flash */
  FWU_SLOT_REJECTED, /* an image that must never be started: a failed trial,
                        or a download that was refused */
} fwu_slot_status_t;

typedef struct
{
  uint8_t status; /* fwu_slot_status_t */
  uint32_t crc;
  uint32_t length;
} fwu_slot_state_t;

/* What the records say, replayed into one state */
typedef struct
{
  fwu_slot_state_t slot[2]; /* [0] = FWU_SLOT_A, [1] = FWU_SLOT_B */
  uint8_t confirmedSlot; /* fwu_slot_t, FWU_SLOT_NONE when nothing is confirmed */
  bool trialActive;
  uint8_t trialSlot; /* fwu_slot_t */
  uint8_t attempts;
  bool installPending;
  uint8_t installSlot;  /* fwu_slot_t */
  uint8_t lastResult;   /* fwu_result_t */
  uint8_t pendingRoute; /* fwu_route_t of the image installed or on trial */
  uint8_t lastRoute;    /* fwu_route_t of the last successful update */
} fwu_state_t;

/* Where records go */
typedef struct
{
  uint32_t page;     /* current page address, 0 when neither page is valid */
  uint32_t sequence; /* its sequence number */
  uint16_t nextEntry; /* first entry of the first erased pair; FWU_ENTRIES_PER_PAGE when full */
} fwu_store_t;

/* Reads both pages and replays the current one into state. Writes nothing. */
void ShimFwu_scan(const fwu_flash_ops_t *ops, fwu_store_t *store, fwu_state_t *state);

/* Fills in the record's format and CRC, then appends it as a pair. Creates the
 * first page if there is none. Returns false if the page is full or neither
 * copy reads back right; a pair that failed but is not blank is stepped over
 * (a blank one is tried again, since the reader stops at it). */
bool ShimFwu_append(const fwu_flash_ops_t *ops,
    fwu_store_t *store,
    fwu_rec_type_t type,
    fwu_slot_t slot,
    uint8_t count,
    uint32_t imageCrc,
    uint32_t imageLength);

/* Boot stage only: writes state to the other page and makes it current.
 * Returns false if a write failed; the old page then stays current. */
bool ShimFwu_compact(const fwu_flash_ops_t *ops, fwu_store_t *store, const fwu_state_t *state);

/* Applies one record to a state (what scan does for each entry). Exposed for
 * the tests. */
void ShimFwu_apply(fwu_state_t *state, const fwu_record_t *rec);

/* A state with no records: nothing confirmed, nothing in progress */
void ShimFwu_stateInit(fwu_state_t *state);

/* The records' view of one slot; NULL for FWU_SLOT_NONE */
const fwu_slot_state_t *ShimFwu_slotState(const fwu_state_t *state, fwu_slot_t slot);

/* Do the records say this slot holds an image with this CRC? */
bool ShimFwu_slotNamed(const fwu_state_t *state, fwu_slot_t slot, uint32_t crc);

#endif /* SHIMMER_FWU_RECORDS_H */
