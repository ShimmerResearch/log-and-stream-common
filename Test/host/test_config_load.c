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

#if defined(SHIMMER3)
/* The Shimmer3 InfoMem_read() (shimmer3-firmware Shimmer_Driver/5xx_HAL/
 * hal_InfoMem.c): 1 for a good read, 0 only for an address outside InfoMem.
 * Built as test_config_load_s3: the shared loader must not take its 1 for a
 * failure, or a Shimmer3 would ignore its stored settings at every start. */
uint8_t InfoMem_read(uint16_t addr, uint8_t *buf, uint16_t size)
{
  if ((uint32_t) addr + size > PAGE_BYTES)
  {
    return 0U;
  }
  memcpy(buf, &infomem[addr], size);
  return 1U;
}
#else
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
#endif

/* the block a save cut after n blocks was writing */
static int order0(uint32_t n)
{
  return (n < 31U) ? (int) (n + 1U) : 0;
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

/* A settings save as the Shimmer3R makes it (Shimmer_Driver/hal_Infomem.c,
 * InfoMem_update()): the page erased, blocks 1-31 programmed in order, then
 * block 0 last. A power cut after any number of blocks, or inside one (a block
 * that then fails to read), must leave either the whole new configuration or
 * the defaults, never part of it. The firmware's own write order is a bench
 * check (fwu.g1.settings_cut); this pins the rule the order relies on. */
static void saveCutAfter(uint32_t blocksWritten, int tornBlock)
{
  static const uint8_t order[32] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
    14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31, 0 };
  uint8_t next[PAGE_BYTES];

  goodPage();
  memcpy(next, infomem, PAGE_BYTES);
  next[217] ^= 0x01U; /* the new configuration differs (bluetoothDisable's byte) */
  memset(infomem, 0xFF, PAGE_BYTES);
  for (uint32_t i = 0U; i < blocksWritten; i++)
  {
    memcpy(&infomem[order[i] * WORD_BYTES], &next[order[i] * WORD_BYTES], WORD_BYTES);
  }
  badWord = tornBlock;
}

static void test_save_cut_anywhere(void)
{
  uint8_t raw[PAGE_BYTES];

  testCase("test_save_cut_anywhere");
  for (uint32_t n = 0U; n < 32U; n++)
  {
    saveCutAfter(n, -1);
    expectFalse("cut between blocks: the defaults", load(raw));
    saveCutAfter(n, order0(n));
    expectFalse("cut inside a block: the defaults", load(raw));
  }
  saveCutAfter(32U, -1);
  expectTrue("a save that finished is used", load(raw));
}

int main(void)
{
  hostTestSilenceUnused();
  test_good_page_loads();
  test_blank_page_defaults();
#if defined(SHIMMER3)
  /* a Shimmer3 has no flash error check on InfoMem and its own save order:
   * only the stored settings and the blank page apply */
  (void) test_bad_word_anywhere_defaults;
  (void) test_save_cut_anywhere;
  return hostTestReport("config_load_s3");
#else
  test_bad_word_anywhere_defaults();
  test_save_cut_anywhere();
  return hostTestReport("config_load");
#endif
}

#endif /* SHIMMER_HOST_TEST */
