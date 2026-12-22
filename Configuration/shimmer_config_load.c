/*
 * shimmer_config_load.c
 *
 * See shimmer_config_load.h.
 */

#include "shimmer_config_load.h"

/* As log_and_stream_externs.h declares it; the platform provides it */
extern uint8_t InfoMem_read(uint16_t addr, uint8_t *buf, uint16_t size);

bool ShimConfigLoad_fromInfoMem(uint8_t *raw, uint16_t size, uint16_t sensors1Offset, uint16_t rateOffset)
{
  /* The two bytes that say whether InfoMem holds a configuration are checked
   * before the whole of it is read: reading all of it into a local copy first
   * made this one of the deepest stack frames in the firmware */
  uint8_t sensors1 = 0xFFU;
  uint8_t rate[2] = { 0U, 0U };

  if (InfoMem_read(sensors1Offset, &sensors1, sizeof(sensors1)) != 0U
      || InfoMem_read(rateOffset, rate, sizeof(rate)) != 0U)
  {
    return false;
  }
  if (sensors1 == 0xFFU || (rate[0] == 0U && rate[1] == 0U))
  {
    /* never written, or erased: some other app may have used InfoMem */
    return false;
  }
  /* any word of it that fails to read leaves no configuration to use */
  return InfoMem_read(0U, raw, size) == 0U;
}
