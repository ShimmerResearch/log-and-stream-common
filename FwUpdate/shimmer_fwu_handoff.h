/*
 * shimmer_fwu_handoff.h
 *
 * DEV-699: the few words the boot stage and the Shimmer3R firmware pass each
 * other in RAM across a reset. They sit in the top 32 bytes of SRAM4, which
 * the firmware's start-up code never clears (nothing is linked there).
 *
 * - resetCause: RCC_CSR as the boot stage found it. The boot stage clears the
 *   flags, so the firmware reads the cause from here.
 * - bootloaderRequest: set by the firmware (command 0x09) before it resets.
 *   The boot stage then enters ST's bootloader before it starts the watchdog.
 * - failedStarts: starts in a row of the confirmed firmware that did not
 *   reach the healthy point. The boot stage counts up; the firmware clears it
 *   once healthy.
 *
 * A power cut loses the block, which is what a boot-loop counter wants. Whether
 * SRAM4 keeps its contents across a system reset depends on option bytes, to be
 * read on a bench unit; if it does not, the block reads as invalid and the
 * counter simply never reaches its limit.
 */

#ifndef SHIMMER_FWU_HANDOFF_H
#define SHIMMER_FWU_HANDOFF_H

#include <stdbool.h>
#include <stdint.h>

#define FWU_HANDOFF_ADDR \
  0x28003FE0UL /* SRAM4 (16 KB at 0x28000000), last 32 bytes */
#define FWU_HANDOFF_MAGIC         0x46484453UL /* "SDHF" */
#define FWU_REQUEST_ST_BOOTLOADER 0xB0071D0FUL

typedef struct
{
  uint32_t magic;
  uint32_t resetCause;
  uint32_t bootloaderRequest;
  uint32_t failedStarts;
  uint32_t check; /* ~(magic ^ resetCause ^ bootloaderRequest ^ failedStarts) */
  uint32_t reserved[3];
} fwu_handoff_t;

#define FWU_HANDOFF ((volatile fwu_handoff_t *) FWU_HANDOFF_ADDR)

static inline uint32_t ShimFwu_handoffCheck(const volatile fwu_handoff_t *h)
{
  return ~(h->magic ^ h->resetCause ^ h->bootloaderRequest ^ h->failedStarts);
}

static inline bool ShimFwu_handoffValid(const volatile fwu_handoff_t *h)
{
  return h->magic == FWU_HANDOFF_MAGIC && h->check == ShimFwu_handoffCheck(h);
}

/* Call after changing any field */
static inline void ShimFwu_handoffSeal(volatile fwu_handoff_t *h)
{
  h->magic = FWU_HANDOFF_MAGIC;
  h->check = ShimFwu_handoffCheck(h);
}

#endif /* SHIMMER_FWU_HANDOFF_H */
