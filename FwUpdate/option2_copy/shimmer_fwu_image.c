/* DEV-1178: both DEV-699 layouts are carried on this branch until one is
 * chosen; the other is then removed. This file is layout 2, option 2
 * (copy-install), built only with FWU_LAYOUT=2. Copied from the DEV-699 branch
 * as is (log-and-stream-common 981fa20). */
#if defined(FWU_LAYOUT) && (FWU_LAYOUT == 2)

/*
 * shimmer_fwu_image.c
 *
 * See shimmer_fwu_image.h.
 */

#include "shimmer_fwu_image.h"

#if defined(SHIMMER3R) || defined(SHIMMER_HOST_TEST)

#include <stddef.h>

#include "shimmer_fwu_layout.h"

/* Bitwise, no table: 1 KB of table would cost the boot stage more flash than
 * the speed is worth. The boot stage checks images with the CRC peripheral;
 * this is the reference that peripheral setting is tested against. */
uint32_t ShimFwu_crc32(uint32_t crc, const uint8_t *data, uint32_t len)
{
  crc = ~crc;
  while (len-- != 0U)
  {
    crc ^= *data++;
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
      crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1UL)));
    }
  }
  return ~crc;
}

fwu_hdr_result_t
ShimFwu_checkHeader(const fwu_image_header_t *hdr, uint32_t maxLength, uint32_t linkAddress)
{
  if (hdr->magic != FWU_IMAGE_MAGIC)
  {
    return FWU_HDR_BAD_MAGIC;
  }
  if (hdr->headerVersion != FWU_IMAGE_HEADER_VER)
  {
    return FWU_HDR_BAD_VERSION;
  }
  if (hdr->productId != FWU_PRODUCT_SHIMMER3R)
  {
    return FWU_HDR_WRONG_PRODUCT;
  }
  if (hdr->imageLength < FWU_IMAGE_HEADER_OFFSET + sizeof(fwu_image_header_t)
      || hdr->imageLength > maxLength || (hdr->imageLength % FWU_FLASH_WRITE_SIZE) != 0U)
  {
    return FWU_HDR_BAD_LENGTH;
  }
  if (hdr->linkAddress != linkAddress)
  {
    return FWU_HDR_WRONG_LINK_ADDRESS;
  }
  return FWU_HDR_OK;
}

uint32_t ShimFwu_imageCrc(const uint8_t *image, uint32_t length)
{
  const uint32_t crcField
      = FWU_IMAGE_HEADER_OFFSET + offsetof(fwu_image_header_t, imageCrc32);
  static const uint8_t ones[4] = { 0xFFU, 0xFFU, 0xFFU, 0xFFU };
  uint32_t crc;

  crc = ShimFwu_crc32(0U, image, crcField);
  crc = ShimFwu_crc32(crc, ones, sizeof(ones));
  return ShimFwu_crc32(
      crc, image + crcField + sizeof(ones), length - crcField - sizeof(ones));
}

#endif /* SHIMMER3R || SHIMMER_HOST_TEST */

#endif /* FWU_LAYOUT == 2 */
