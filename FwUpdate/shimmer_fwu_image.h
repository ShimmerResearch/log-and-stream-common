/*
 * shimmer_fwu_image.h
 *
 * DEV-699: the header every Shimmer3R firmware image carries, and the CRC that
 * checks an image. The boot stage, the firmware and every host read it, so its
 * layout is fixed: a later release may only use the reserved words.
 *
 * The CRC is the standard CRC-32 (zlib, IEEE 802.3: reflected, polynomial
 * 0xEDB88320, initial and final value 0xFFFFFFFF), so a host computes it with a
 * library call. It covers the whole image, with the header's imageCrc32 field
 * taken as 0xFFFFFFFF.
 */

#ifndef SHIMMER_FWU_IMAGE_H
#define SHIMMER_FWU_IMAGE_H

#include <stdint.h>

#define FWU_IMAGE_MAGIC       0x46523353UL /* "S3RF" in memory order */
#define FWU_IMAGE_HEADER_VER  1U
#define FWU_PRODUCT_SHIMMER3R 0x0001U

typedef struct
{
  uint32_t magic;         /* FWU_IMAGE_MAGIC */
  uint16_t headerVersion; /* FWU_IMAGE_HEADER_VER */
  uint16_t productId;     /* FWU_PRODUCT_SHIMMER3R */
  uint16_t verMajor;      /* as firmware_version_t */
  uint8_t verMinor;
  uint8_t verPatch;
  uint32_t imageLength; /* bytes from the vector table, a multiple of 16 */
  uint32_t imageCrc32;  /* see above */
  uint32_t linkAddress; /* where the image runs: FWU_SLOT_A_ADDR or FWU_SLOT_B_ADDR */
  uint32_t reserved[2]; /* 0xFFFFFFFF */
} fwu_image_header_t;

typedef enum
{
  FWU_HDR_OK = 0,
  FWU_HDR_BAD_MAGIC,
  FWU_HDR_BAD_VERSION,
  FWU_HDR_WRONG_PRODUCT,
  FWU_HDR_BAD_LENGTH,
  FWU_HDR_WRONG_LINK_ADDRESS,
} fwu_hdr_result_t;

/* Extends a CRC-32 over len bytes. Start with crc = 0 for a fresh CRC: the
 * initial and final inversions are inside, so calls chain. */
uint32_t ShimFwu_crc32(uint32_t crc, const uint8_t *data, uint32_t len);

/* Checks the header's fixed fields, not the CRC. maxLength is the largest image
 * the caller can hold. */
fwu_hdr_result_t
ShimFwu_checkHeader(const fwu_image_header_t *hdr, uint32_t maxLength, uint32_t linkAddress);

/* CRC of an image held in memory (or memory-mapped flash), with the header's
 * CRC field counted as 0xFFFFFFFF. image points at the vector table. */
uint32_t ShimFwu_imageCrc(const uint8_t *image, uint32_t length);

#endif /* SHIMMER_FWU_IMAGE_H */
