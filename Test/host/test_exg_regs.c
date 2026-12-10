/*
 * Host-side test for Configuration/shimmer_exg_regs.h.
 *
 * Each ExG chip's CONFIG2 is corrected by the configuration correction pass,
 * which every route that writes the configuration runs, SET_EXG_REGS among
 * them. Two bits are corrected and no others:
 * - bit 4 (VREF_4V) is cleared on both chips, whatever else is set, because
 *   the 4.033 V reference needs a 5 V analog supply that no Shimmer board has
 *   (DEV-1692);
 * - bit 3 (CLK_EN) is set on chip 1 alone, and only where the clock lines are
 *   tied.
 * Both are pinned here over all 256 values, for each chip, tied and not.
 *
 * The bit values are the ADS1292R's (SBAS502C, Table 19), so they are pinned
 * as numbers.
 *
 * shimmer_exg_regs.h includes nothing but <stdint.h>, so this needs no stubs.
 * Run by .github/workflows/host-tests.yml.
 *
 * WHY THE GUARD BELOW - do not remove it. Both consuming firmware projects add
 * this repository as a source-path root with no exclusions, so every .c file
 * under it is compiled into the firmware. This file defines main(). Only the
 * host-test build passes -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include "host_test.h"

#include "Configuration/shimmer_exg_regs.h"

static void test_constants(void)
{
  testCase("the bit values are the datasheet's");
  expectX("VREF_4V is CONFIG2 bit 4", ADS1292R_CONFIG2_VREF_4V, 0x10);
  expectX("CLK_EN is CONFIG2 bit 3", ADS1292R_CONFIG2_CLK_EN, 0x08);
}

static void test_reference_cleared_on_both_chips(void)
{
  unsigned v, chip, tied;

  testCase(
      "bit 4 is cleared on either chip, tied or not, whatever else is set");
  for (chip = 0; chip < 2U; chip++)
  {
    for (tied = 0; tied < 2U; tied++)
    {
      for (v = 0; v < 256U; v++)
      {
        uint8_t got = ShimExgRegs_correctConfig2((uint8_t) v, (uint8_t) chip, (uint8_t) tied);
        expectX("bit 4 clear", got & 0x10U, 0);
      }
    }
  }
}

static void test_clock_output_on_chip_1_where_tied(void)
{
  unsigned v;

  testCase("bit 3 is set on chip 1 where the clock lines are tied");
  for (v = 0; v < 256U; v++)
  {
    expectX("chip 1, tied", ShimExgRegs_correctConfig2((uint8_t) v, 0, 1) & 0x08U, 0x08);
  }

  testCase("bit 3 is kept as written on chip 1 untied, and on chip 2");
  for (v = 0; v < 256U; v++)
  {
    expectX("chip 1, untied",
        ShimExgRegs_correctConfig2((uint8_t) v, 0, 0) & 0x08U, v & 0x08U);
    expectX("chip 2, untied",
        ShimExgRegs_correctConfig2((uint8_t) v, 1, 0) & 0x08U, v & 0x08U);
    expectX("chip 2, tied", ShimExgRegs_correctConfig2((uint8_t) v, 1, 1) & 0x08U, v & 0x08U);
  }
}

static void test_other_bits_kept(void)
{
  unsigned v, chip, tied;

  testCase("bits 7-5 and 2-0 are kept as written");
  for (chip = 0; chip < 2U; chip++)
  {
    for (tied = 0; tied < 2U; tied++)
    {
      for (v = 0; v < 256U; v++)
      {
        uint8_t got = ShimExgRegs_correctConfig2((uint8_t) v, (uint8_t) chip, (uint8_t) tied);
        expectX("other bits", got & 0xE7U, v & 0xE7U);
      }
    }
  }
}

static void test_known_images(void)
{
  testCase("the firmware's own register sets are unchanged");
  /* ShimConfig_setExgConfigForEcg and ...ForTestSignal, chip 1 untied and tied */
  expectX("ECG, chip 1", ShimExgRegs_correctConfig2(0x80, 0, 0), 0x80);
  expectX("ECG, chip 1, tied", ShimExgRegs_correctConfig2(0x80, 0, 1), 0x88);
  expectX("ECG, chip 2", ShimExgRegs_correctConfig2(0x80, 1, 0), 0x80);
  expectX("test signal, chip 1", ShimExgRegs_correctConfig2(0xAB, 0, 1), 0xAB);
  expectX("test signal, chip 2", ShimExgRegs_correctConfig2(0xA3, 1, 0), 0xA3);

  testCase(
      "a register set holding the 4.033 V reference is put back to 2.42 V");
  expectX("ECG at 4.033 V, chip 1, tied", ShimExgRegs_correctConfig2(0x98, 0, 1), 0x88);
  expectX("ECG at 4.033 V, chip 2", ShimExgRegs_correctConfig2(0x90, 1, 0), 0x80);
  expectX("test signal at 4.033 V, chip 1", ShimExgRegs_correctConfig2(0xBB, 0, 1), 0xAB);
}

static void test_settles(void)
{
  unsigned v, chip, tied;

  testCase("a corrected value is corrected no further");
  for (chip = 0; chip < 2U; chip++)
  {
    for (tied = 0; tied < 2U; tied++)
    {
      for (v = 0; v < 256U; v++)
      {
        uint8_t once
            = ShimExgRegs_correctConfig2((uint8_t) v, (uint8_t) chip, (uint8_t) tied);
        expectX("twice",
            ShimExgRegs_correctConfig2(once, (uint8_t) chip, (uint8_t) tied), once);
      }
    }
  }
}

int main(void)
{
  printf("shimmer_exg_regs host tests\n\n");
  hostTestSilenceUnused();

  test_constants();
  test_reference_cleared_on_both_chips();
  test_clock_output_on_chip_1_where_tied();
  test_other_bits_kept();
  test_known_images();
  test_settles();

  return hostTestReport("shimmer_exg_regs");
}

#endif /* SHIMMER_HOST_TEST */
