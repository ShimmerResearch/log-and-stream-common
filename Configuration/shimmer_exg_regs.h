/*
 * shimmer_exg_regs.h
 *
 * The ADS1292R CONFIG2 rule that the configuration correction pass
 * (ShimConfig_checkAndCorrectConfig) applies to each ExG chip's register image
 * (configuration bytes 11 and 21; docs/SHIMMER3_CONFIGURATION_INFOMEM.md
 * sections 5 and 10.4). Every route that writes the configuration runs that
 * pass: the boot, the SD configuration file, the dock's and SET_INFOMEM's
 * InfoMem writes, each setting command and SET_EXG_REGS.
 * Header-only and free of any platform dependency, so every value can be
 * host-tested (Test/host/test_exg_regs.c) without a new source file in either
 * firmware's build.
 *
 * Register meanings are from TI's ADS1292R datasheet, SBAS502C (revised April
 * 2020), section 8.6.1.3 "CONFIG2: Configuration Register 2 (address = 02h)",
 * Table 19:
 *
 *    bit 7  must be 1          bit 3  CLK_EN
 *    bit 6  PDB_LOFF_COMP      bit 2  must be 0
 *    bit 5  PDB_REFBUF         bit 1  INT_TEST
 *    bit 4  VREF_4V            bit 0  TEST_FREQ
 *
 * Only bits 4 and 3 are corrected here; the rest are kept as written.
 */

#ifndef LOG_AND_STREAM_COMMON_CONFIGURATION_SHIMMER_EXG_REGS_H_
#define LOG_AND_STREAM_COMMON_CONFIGURATION_SHIMMER_EXG_REGS_H_

#include <stdint.h>

/* VREF_4V: 0 selects the 2.42 V internal reference (the chip's default), 1
 * selects 4.033 V. Section 8.3.6 "Reference" allows 4.033 V only with a 5 V
 * analog supply: "When using a 3-V analog supply, the internal reference must
 * be set to 2.42 V". No Shimmer ExG board has a 5 V analog supply, so the bit
 * is always cleared, on both chips (DEV-1692). */
#define ADS1292R_CONFIG2_VREF_4V 0x10U

/* CLK_EN: the internal oscillator drives the CLK pin. Needed on chip 1 where
 * the two chips' clock lines are tied, so that chip 2 is clocked. */
#define ADS1292R_CONFIG2_CLK_EN  0x08U

/* CONFIG2 as the firmware keeps it for one chip (0 for chip 1, 1 for chip 2):
 * the reference at 2.42 V on either chip, and on chip 1 the oscillator output
 * on where clockLinesTied is set. Every other bit is returned as given. */
static inline uint8_t ShimExgRegs_correctConfig2(uint8_t config2, uint8_t chip, uint8_t clockLinesTied)
{
  config2 &= (uint8_t) ~ADS1292R_CONFIG2_VREF_4V;
  if (chip == 0U && clockLinesTied)
  {
    config2 |= ADS1292R_CONFIG2_CLK_EN;
  }
  return config2;
}

#endif /* LOG_AND_STREAM_COMMON_CONFIGURATION_SHIMMER_EXG_REGS_H_ */
