/*
 * Host-side test for Configuration/shimmer_config_load.c: whether InfoMem
 * holds a configuration ShimConfig_readRam() can use, or it takes the
 * defaults.
 *
 * DEV-699 round 2, item 6: on a Shimmer3R a settings save cut by a power cut
 * can leave a word that fails the flash error check. The S3R InfoMem_read()
 * then reports it (INFOMEM_READ_ERROR) and the bytes read as 0xFF. Only the
 * sensors byte and the sampling rate were checked before the whole page was
 * read, so a bad word anywhere else gave an all-0xFF configuration (Bluetooth
 * off, 0.5 Hz) that was then saved back. Every one of the 32 16-byte words is
 * made bad in turn here, and each must give the defaults.
 *
 * WHY THE GUARD BELOW - do not remove it. Both consuming firmware projects add
 * this repository as a source-path root with no exclusions, so every .c file
 * under it is compiled into the firmware. This file defines main(). Only the
 * host-test build passes -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include <string.h>

#include "host_test.h"

#include "Configuration/shimmer_config_load.h"

#define PAGE_BYTES  512U
#define WORD_BYTES  16U
#define SENSORS1_AT 4U
#define RATE_AT     0U
#define READ_ERROR  2U /* INFOMEM_READ_ERROR (Shimmer_Driver/hal_Infomem.h) */

static uint8_t infomem[PAGE_BYTES];
static int badWord = -1; /* the 16-byte word that fails to read, or -1 */

/* The S3R InfoMem_read(): a read that touches a bad word reads as blank and
 * says so */
uint8_t InfoMem_read(uint16_t addr, uint8_t *buf, uint16_t size)
{
  if ((uint32_t) addr + size > PAGE_BYTES)
  {
    return 1U;
  }
  if (badWord >= 0 && addr < (uint32_t) (badWord + 1) * WORD_BYTES
      && (uint32_t) addr + size > (uint32_t) badWord * WORD_BYTES)
  {
    memset(buf, 0xFF, size);
    return READ_ERROR;
  }
  memcpy(buf, &infomem[addr], size);
  return 0U;
}

static void goodPage(void)
{
  for (uint32_t i = 0U; i < PAGE_BYTES; i++)
  {
    infomem[i] = (uint8_t) (i * 7U + 3U);
  }
  infomem[SENSORS1_AT] = 0x80U; /* a sensor on */
  infomem[RATE_AT] = 0x40U;     /* 512 Hz */
  infomem[RATE_AT + 1U] = 0x00U;
  badWord = -1;
}

static bool load(uint8_t *raw)
{
  return ShimConfigLoad_fromInfoMem(raw, PAGE_BYTES, SENSORS1_AT, RATE_AT);
}

static void test_good_page_loads(void)
{
  uint8_t raw[PAGE_BYTES];

  testCase("test_good_page_loads");
  goodPage();
  expectTrue("a good page is used", load(raw));
  expectTrue("as it is", memcmp(raw, infomem, PAGE_BYTES) == 0);
}

static void test_blank_page_defaults(void)
{
  uint8_t raw[PAGE_BYTES];

  testCase("test_blank_page_defaults");
  goodPage();
  memset(infomem, 0xFF, sizeof(infomem));
  expectFalse("erased: the defaults", load(raw));
  goodPage();
  infomem[RATE_AT] = 0U;
  infomem[RATE_AT + 1U] = 0U;
  expectFalse("no sampling rate: the defaults", load(raw));
  goodPage();
  infomem[RATE_AT] = 0U;
  infomem[RATE_AT + 1U] = 1U;
  expectTrue("a rate with only its high byte set is a rate", load(raw));
}

static void test_bad_word_anywhere_defaults(void)
{
  uint8_t raw[PAGE_BYTES];

  testCase("test_bad_word_anywhere_defaults");
  for (int w = 0; w < (int) (PAGE_BYTES / WORD_BYTES); w++)
  {
    goodPage();
    badWord = w;
    expectFalse("a word that will not read: the defaults", load(raw));
  }
}

int main(void)
{
  hostTestSilenceUnused();
  test_good_page_loads();
  test_blank_page_defaults();
  test_bad_word_anywhere_defaults();
  return hostTestReport("config_load");
}

#endif /* SHIMMER_HOST_TEST */
