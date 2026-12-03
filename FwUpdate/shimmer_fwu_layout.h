/*
 * shimmer_fwu_layout.h
 *
 * DEV-699: the Shimmer3R flash map for firmware update (copy-install). One
 * header, read by the boot stage and by the firmware, so there is one copy of
 * these numbers. docs/SHIMMER3R_FIRMWARE_UPDATE.md describes the scheme.
 *
 *   boot stage      0x08000000  32 KB    first code after every reset
 *   app slot        0x08008000  2016 KB  the firmware always runs here
 *   holding area 1  0x08200000  1000 KB  storage (bank 2)
 *   holding area 2  0x082FA000  1000 KB  storage (bank 2)
 *   status page 1   0x083F4000  8 KB     update records
 *   status page 2   0x083F6000  8 KB     update records
 *   infomem         0x083F8000  32 KB    unchanged
 *
 * The firmware image may use 1000 KB of the app slot, the size of a holding
 * area, because every image passes through one.
 */

#ifndef SHIMMER_FWU_LAYOUT_H
#define SHIMMER_FWU_LAYOUT_H

#define FWU_FLASH_PAGE_SIZE 0x2000UL /* 8 KB */
#define FWU_FLASH_WRITE_SIZE \
  16UL /* one quad-word, the unit flash is written in */

#define FWU_BOOT_STAGE_ADDR     0x08000000UL
#define FWU_BOOT_STAGE_SIZE     0x00008000UL /* 32 KB */

#define FWU_APP_ADDR            0x08008000UL
#define FWU_APP_SLOT_SIZE       0x001F8000UL /* 2016 KB, to the end of bank 1 */

#define FWU_AREA1_ADDR          0x08200000UL
#define FWU_AREA2_ADDR          0x082FA000UL
#define FWU_AREA_SIZE           0x000FA000UL /* 1000 KB, 125 pages */

#define FWU_STATUS_PAGE1_ADDR   0x083F4000UL
#define FWU_STATUS_PAGE2_ADDR   0x083F6000UL

#define FWU_INFOMEM_ADDR        0x083F8000UL

/* The largest image the scheme takes, header included */
#define FWU_IMAGE_MAX_BYTES     FWU_AREA_SIZE

/* Where the image header sits, counted from the start of the image. After the
 * vector table (592 bytes today), and never moved in a later release. */
#define FWU_IMAGE_HEADER_OFFSET 0x400UL

#endif /* SHIMMER_FWU_LAYOUT_H */
