/*
 * shimmer_fwu_layout.h
 *
 * DEV-699: the Shimmer3R flash map for firmware update (A/B slots). One header,
 * read by the boot stage and by the firmware, so there is one copy of these
 * numbers. docs/SHIMMER3R_FIRMWARE_UPDATE.md describes the scheme.
 *
 *   boot stage      0x08000000  32 KB    first code after every reset
 *   slot A          0x08008000  2016 KB  a firmware build linked here (bank 1)
 *   slot B          0x08200000  2000 KB  a firmware build linked here (bank 2)
 *   status page 1   0x083F4000  8 KB     update records
 *   status page 2   0x083F6000  8 KB     update records
 *   infomem         0x083F8000  32 KB    unchanged
 *
 * A firmware runs in place from the slot it was linked for, so each release
 * holds two builds of the same source, one per slot. An image may be at most
 * 2000 KB, the size of slot B, so that every release fits both slots.
 */

#ifndef SHIMMER_FWU_LAYOUT_H
#define SHIMMER_FWU_LAYOUT_H

#include <stdint.h>

#define FWU_FLASH_PAGE_SIZE 0x2000UL /* 8 KB */
#define FWU_FLASH_WRITE_SIZE \
  16UL /* one quad-word, the unit flash is written in */

#define FWU_BOOT_STAGE_ADDR     0x08000000UL
#define FWU_BOOT_STAGE_SIZE     0x00008000UL /* 32 KB */

#define FWU_SLOT_A_ADDR         0x08008000UL /* bank 1 */
#define FWU_SLOT_A_SIZE         0x001F8000UL /* 2016 KB, to the end of bank 1 */
#define FWU_SLOT_B_ADDR         0x08200000UL /* bank 2 */
#define FWU_SLOT_B_SIZE         0x001F4000UL /* 2000 KB, up to the status pages */

#define FWU_STATUS_PAGE1_ADDR   0x083F4000UL
#define FWU_STATUS_PAGE2_ADDR   0x083F6000UL

#define FWU_INFOMEM_ADDR        0x083F8000UL

/* The largest image the scheme takes, header included: the smaller slot */
#define FWU_IMAGE_MAX_BYTES     FWU_SLOT_B_SIZE

/* Where the image header sits, counted from the start of the image. After the
 * vector table (592 bytes today), and never moved in a later release. */
#define FWU_IMAGE_HEADER_OFFSET 0x400UL

/* The two slots, as the records name them. Values are fixed for ever. */
typedef enum
{
  FWU_SLOT_NONE = 0,
  FWU_SLOT_A = 1,
  FWU_SLOT_B = 2,
} fwu_slot_t;

static inline uint32_t ShimFwu_slotAddr(fwu_slot_t slot)
{
  return (slot == FWU_SLOT_B) ? FWU_SLOT_B_ADDR : FWU_SLOT_A_ADDR;
}

static inline fwu_slot_t ShimFwu_otherSlot(fwu_slot_t slot)
{
  return (slot == FWU_SLOT_A) ? FWU_SLOT_B : FWU_SLOT_A;
}

/* The slot an image runs in, from the address it was linked for */
static inline fwu_slot_t ShimFwu_slotAt(uint32_t addr)
{
  if (addr == FWU_SLOT_A_ADDR)
  {
    return FWU_SLOT_A;
  }
  if (addr == FWU_SLOT_B_ADDR)
  {
    return FWU_SLOT_B;
  }
  return FWU_SLOT_NONE;
}

#endif /* SHIMMER_FWU_LAYOUT_H */
