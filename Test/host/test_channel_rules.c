/*
 * Host-side test for Configuration/shimmer_channel_rules.c: the sensor-enable
 * rules of the configuration correction pass (DEV-997).
 *
 * Built against the stub platform in Test/host/stubs - see stubs/README.md.
 * Run by .github/workflows/host-tests.yml.
 *
 * WHAT THIS IS FOR. GSR and an internal ADC channel read the same input
 * (INTERNAL_ADC_1 on Shimmer3, INTERNAL_ADC_3 on Shimmer3R), and so does ExG,
 * so the pass clears that ADC channel when either is on. Skin temperature and
 * the resistance amplifier are derived on the host from the same ADC channel,
 * so the pass forces it on for them. Until DEV-997 the force-on ran after the
 * exclusions and unconditionally, so it undid them: GSR (or ExG) plus skin
 * temperature stored both bits set. On Shimmer3 that streams both GSR_RAW and
 * INTERNAL_ADC_1 on one input (LogAndStream_Shimmer3/adc.c); on Shimmer3R the
 * channel builder drops the ADC channel again. And it never settled: with the
 * ADC bit set, the next pass cleared it, reported a correction, and set it
 * back, so every pass asked for the image to be written again. Nor did the
 * force-on report the change it made, so the device could hold bytes a host
 * never read back.
 *
 * test_every_combination is the one that matters: every combination of the
 * eleven bits the rules read, checked against what the rules promise. The
 * named cases above it are the same claims at the combinations people ask
 * about.
 *
 * Built TWICE, once per platform: the ADC channel each rule names differs.
 *
 * WHY THE GUARD BELOW - do not remove it. Both consuming firmware projects add
 * this repository as a source-path root with no exclusions, so every .c file
 * under it is compiled into the firmware. This file defines main(). Only the
 * host-test build passes -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "host_test.h"
#include "log_and_stream_includes.h"

/* After the aggregate: see shimmer_channel_rules.h */
#include "Configuration/shimmer_channel_rules.h"

/* The ADC channels each rule names, as lvalues. SHARED_ADC is the input GSR,
 * ExG and the skin-temperature force-on all name; EXG_ADC2 is ExG's second
 * one, which the bridge amplifier also takes; BRIDGE_ADC1 is the bridge
 * amplifier's other one. */
#if defined(SHIMMER3)
#define PLATFORM_NAME  "Shimmer3"
#define SHARED_ADC(c)  ((c).chEnIntADC1)
#define EXG_ADC2(c)    ((c).chEnIntADC14)
#define BRIDGE_ADC1(c) ((c).chEnIntADC13)
#else
#define PLATFORM_NAME  "Shimmer3R"
#define SHARED_ADC(c)  ((c).chEnIntADC3)
#define EXG_ADC2(c)    ((c).chEnIntADC2)
#define BRIDGE_ADC1(c) ((c).chEnIntADC1)
#endif

#define ANY_EXG(c) \
  ((c).chEnExg1_24Bit || (c).chEnExg1_16Bit || (c).chEnExg2_24Bit || (c).chEnExg2_16Bit)

static gConfigBytes blank(void)
{
  gConfigBytes c;
  memset(&c, 0, sizeof(c));
  return c;
}

/* ---- the reproduction in the ticket -------------------------------------- */

static void test_gsr_and_skin_temp(void)
{
  gConfigBytes c;
  uint8_t corrected;

  testCase("GSR + skin temp, ADC channel off: GSR keeps the input");
  c = blank();
  c.chEnGsr = 1;
  c.chEnSkinTemp = 1;
  corrected = ShimChannelRules_correct(&c);
  expectU("shared ADC channel", SHARED_ADC(c), 0);
  expectU("GSR", c.chEnGsr, 1);
  expectU("skin temp bit kept", c.chEnSkinTemp, 1);
  expectU("reports no change", corrected, 0);

  testCase("GSR + skin temp, ADC channel on: cleared, and reported");
  c = blank();
  c.chEnGsr = 1;
  c.chEnSkinTemp = 1;
  SHARED_ADC(c) = 1;
  corrected = ShimChannelRules_correct(&c);
  expectU("shared ADC channel", SHARED_ADC(c), 0);
  expectU("GSR", c.chEnGsr, 1);
  expectU("reports the change", corrected, 1);
  expectU("a second pass changes nothing", ShimChannelRules_correct(&c), 0);
  expectU("shared ADC channel after it", SHARED_ADC(c), 0);

  testCase("GSR + resistance amp: the same");
  c = blank();
  c.chEnGsr = 1;
  c.chEnResAmp = 1;
  SHARED_ADC(c) = 1;
  corrected = ShimChannelRules_correct(&c);
  expectU("shared ADC channel", SHARED_ADC(c), 0);
  expectU("reports the change", corrected, 1);
  expectU("a second pass changes nothing", ShimChannelRules_correct(&c), 0);
}

/* ExG holds the same input, by the firmware's own rule, so it gets the same
 * treatment as GSR - the ticket names only GSR, but the force-on undid this
 * exclusion as well */
static void test_exg_and_skin_temp(void)
{
  gConfigBytes c;

  testCase("ExG + skin temp: ExG keeps the input");
  c = blank();
  c.chEnExg1_24Bit = 1;
  c.chEnSkinTemp = 1;
  expectU("reports no change", ShimChannelRules_correct(&c), 0);
  expectU("shared ADC channel", SHARED_ADC(c), 0);

  c = blank();
  c.chEnExg2_16Bit = 1;
  c.chEnResAmp = 1;
  SHARED_ADC(c) = 1;
  expectU("reports the change", ShimChannelRules_correct(&c), 1);
  expectU("shared ADC channel", SHARED_ADC(c), 0);
  expectU("a second pass changes nothing", ShimChannelRules_correct(&c), 0);
}

/* ---- the force-on, where nothing else holds the input -------------------- */

static void test_force_on(void)
{
  gConfigBytes c;

  testCase("skin temp alone forces the ADC channel on, and reports it");
  c = blank();
  c.chEnSkinTemp = 1;
  expectU("reports the change", ShimChannelRules_correct(&c), 1);
  expectU("shared ADC channel", SHARED_ADC(c), 1);
  expectU("a second pass changes nothing", ShimChannelRules_correct(&c), 0);

  testCase("resistance amp alone: the same");
  c = blank();
  c.chEnResAmp = 1;
  expectU("reports the change", ShimChannelRules_correct(&c), 1);
  expectU("shared ADC channel", SHARED_ADC(c), 1);

  testCase("skin temp with the ADC channel already on changes nothing");
  c = blank();
  c.chEnSkinTemp = 1;
  SHARED_ADC(c) = 1;
  expectU("reports no change", ShimChannelRules_correct(&c), 0);
  expectU("shared ADC channel", SHARED_ADC(c), 1);

  testCase("the bridge amplifier does not stop the force-on");
  c = blank();
  c.chEnBridgeAmp = 1;
  c.chEnSkinTemp = 1;
  expectU("reports the change", ShimChannelRules_correct(&c), 1);
  expectU("shared ADC channel", SHARED_ADC(c), 1);
}

/* ---- the exclusions, unchanged by DEV-997 -------------------------------- */

static void test_exclusions(void)
{
  gConfigBytes c;

  testCase("GSR clears the shared ADC channel");
  c = blank();
  c.chEnGsr = 1;
  SHARED_ADC(c) = 1;
  expectU("reports the change", ShimChannelRules_correct(&c), 1);
  expectU("shared ADC channel", SHARED_ADC(c), 0);
  expectU("GSR", c.chEnGsr, 1);

  testCase("the bridge amplifier clears both its ADC channels");
  c = blank();
  c.chEnBridgeAmp = 1;
  BRIDGE_ADC1(c) = 1;
  EXG_ADC2(c) = 1;
  expectU("reports the change", ShimChannelRules_correct(&c), 1);
  expectU("bridge ADC 1", BRIDGE_ADC1(c), 0);
  expectU("bridge ADC 2", EXG_ADC2(c), 0);
  expectU("bridge", c.chEnBridgeAmp, 1);

  testCase("24-bit ExG wins over 16-bit on the same chip");
  c = blank();
  c.chEnExg1_24Bit = 1;
  c.chEnExg1_16Bit = 1;
  c.chEnExg2_24Bit = 1;
  c.chEnExg2_16Bit = 1;
  expectU("reports the change", ShimChannelRules_correct(&c), 1);
  expectU("chip 1 24-bit", c.chEnExg1_24Bit, 1);
  expectU("chip 1 16-bit", c.chEnExg1_16Bit, 0);
  expectU("chip 2 24-bit", c.chEnExg2_24Bit, 1);
  expectU("chip 2 16-bit", c.chEnExg2_16Bit, 0);

  testCase("ExG clears both its ADC channels");
  c = blank();
  c.chEnExg2_16Bit = 1;
  SHARED_ADC(c) = 1;
  EXG_ADC2(c) = 1;
  expectU("reports the change", ShimChannelRules_correct(&c), 1);
  expectU("shared ADC channel", SHARED_ADC(c), 0);
  expectU("ExG ADC 2", EXG_ADC2(c), 0);

  testCase("nothing enabled: nothing changes");
  c = blank();
  expectU("reports no change", ShimChannelRules_correct(&c), 0);
}

/* ---- every combination ---------------------------------------------------- */

enum
{
  B_GSR,
  B_SHARED_ADC,
  B_EXG_ADC2,
  B_BRIDGE_ADC1,
  B_BRIDGE,
  B_EXG1_24,
  B_EXG1_16,
  B_EXG2_24,
  B_EXG2_16,
  B_SKIN_TEMP,
  B_RES_AMP,
  B_COUNT
};

static gConfigBytes fromBits(unsigned bits)
{
  gConfigBytes c = blank();
  c.chEnGsr = (bits >> B_GSR) & 1U;
  SHARED_ADC(c) = (bits >> B_SHARED_ADC) & 1U;
  EXG_ADC2(c) = (bits >> B_EXG_ADC2) & 1U;
  BRIDGE_ADC1(c) = (bits >> B_BRIDGE_ADC1) & 1U;
  c.chEnBridgeAmp = (bits >> B_BRIDGE) & 1U;
  c.chEnExg1_24Bit = (bits >> B_EXG1_24) & 1U;
  c.chEnExg1_16Bit = (bits >> B_EXG1_16) & 1U;
  c.chEnExg2_24Bit = (bits >> B_EXG2_24) & 1U;
  c.chEnExg2_16Bit = (bits >> B_EXG2_16) & 1U;
  c.chEnSkinTemp = (bits >> B_SKIN_TEMP) & 1U;
  c.chEnResAmp = (bits >> B_RES_AMP) & 1U;
  return c;
}

/* One count per promise, so a regression names the promise it broke and the
 * first combination that broke it */
static struct
{
  const char *what;
  unsigned count;
  int first;
} promises[] = {
  { "GSR and the shared ADC channel both on", 0, -1 },
  { "ExG and one of its ADC channels both on", 0, -1 },
  { "bridge and one of its ADC channels both on", 0, -1 },
  { "24-bit and 16-bit ExG on one chip", 0, -1 },
  { "skin temp / res amp with the input free, ADC channel off", 0, -1 },
  { "return value differs from whether the bytes changed", 0, -1 },
  { "a second pass changes something (never settles)", 0, -1 },
  { "an enable other than an ADC or 16-bit ExG bit changed", 0, -1 },
};

static void broke(unsigned promise, unsigned bits)
{
  if (promises[promise].count++ == 0)
  {
    promises[promise].first = (int) bits;
  }
}

static void test_every_combination(void)
{
  unsigned bits, p;

  testCase("every combination of the eleven bits the rules read");
  for (bits = 0; bits < (1U << B_COUNT); bits++)
  {
    gConfigBytes before = fromBits(bits);
    gConfigBytes c = before;
    gConfigBytes once;
    uint8_t corrected = ShimChannelRules_correct(&c);

    if (c.chEnGsr && SHARED_ADC(c))
    {
      broke(0, bits);
    }
    if (ANY_EXG(c) && (SHARED_ADC(c) || EXG_ADC2(c)))
    {
      broke(1, bits);
    }
    if (c.chEnBridgeAmp && (BRIDGE_ADC1(c) || EXG_ADC2(c)))
    {
      broke(2, bits);
    }
    if ((c.chEnExg1_24Bit && c.chEnExg1_16Bit) || (c.chEnExg2_24Bit && c.chEnExg2_16Bit))
    {
      broke(3, bits);
    }
    if ((c.chEnSkinTemp || c.chEnResAmp) && !c.chEnGsr && !ANY_EXG(c) && !SHARED_ADC(c))
    {
      broke(4, bits);
    }
    if ((corrected != 0) != (memcmp(&before, &c, sizeof(c)) != 0))
    {
      broke(5, bits);
    }
    once = c;
    if (ShimChannelRules_correct(&c) != 0 || memcmp(&once, &c, sizeof(c)) != 0)
    {
      broke(6, bits);
    }
    if (once.chEnGsr != before.chEnGsr || once.chEnBridgeAmp != before.chEnBridgeAmp
        || once.chEnExg1_24Bit != before.chEnExg1_24Bit
        || once.chEnExg2_24Bit != before.chEnExg2_24Bit
        || once.chEnSkinTemp != before.chEnSkinTemp || once.chEnResAmp != before.chEnResAmp)
    {
      broke(7, bits);
    }
  }

  for (p = 0; p < sizeof(promises) / sizeof(promises[0]); p++)
  {
    if (promises[p].count)
    {
      printf("  first combination: 0x%03X\n", (unsigned) promises[p].first);
    }
    expectU(promises[p].what, promises[p].count, 0);
  }
}

int main(void)
{
  printf("shimmer_channel_rules host tests (" PLATFORM_NAME ")\n\n");
  hostTestSilenceUnused();

  test_gsr_and_skin_temp();
  test_exg_and_skin_temp();
  test_force_on();
  test_exclusions();
  test_every_combination();

  return hostTestReport("shimmer_channel_rules (" PLATFORM_NAME ")");
}

#endif /* SHIMMER_HOST_TEST */
