/*
 * shimmer_fwu_handoff.h
 *
 * DEV-699: the few words the boot stage and the Shimmer3R firmware pass each
 * other across a reset. They sit in the RTC backup registers 24-31
 * (TAMP_BKP24R to TAMP_BKP31R), which keep their contents across every reset
 * and for as long as the battery powers the backup domain. The firmware's own
 * backup registers are 0 and 19 (rtc.c).
 *
 * - resetCause: RCC_CSR as the boot stage found it. The boot stage clears the
 *   flags, so the firmware reads the cause from here.
 * - bootloaderRequest: set by the firmware (command 0x09) before it resets.
 *   The boot stage then enters ST's bootloader before it starts the watchdog.
 * - failedStarts: starts in a row of the confirmed firmware that did not
 *   reach the healthy point. The boot stage counts up; the firmware clears it
 *   once healthy.
 * - stBootloaderEntered: set by the boot stage just before it enters ST's
 *   bootloader (FWU_ENTERED_ST_BOOTLOADER), read and cleared at its next
 *   start. A new image found then came through ST's bootloader; a new image
 *   found without it came through the dock, which forces ST's bootloader with
 *   BOOT0 and NRST so the boot stage never runs first.
 * - compactRequest: set by the firmware when a record would not write (an
 *   entry a power cut left unwritable blocks every later append). The boot
 *   stage reads and clears it at its next start and compacts the records.
 *
 * None of it is kept for long: the boot stage clears the request as it reads
 * it and writes the reset cause at every start, and the firmware clears the
 * count once healthy. The update's own state is in the flash records, never
 * here. A backup-domain reset (the LSE recovery in main.c, DEV-866), a tamper
 * event or a flat battery clears the registers; the block then reads as
 * invalid, and the next start uses defaults.
 *
 * Reading needs the RTC APB clock, and writing needs the backup domain's write
 * protection off (PWR_DBPR.DBP). The boot stage and the firmware each turn
 * those on before they use the block.
 */

#ifndef SHIMMER_FWU_HANDOFF_H
#define SHIMMER_FWU_HANDOFF_H

#include <stdbool.h>
#include <stdint.h>

/* TAMP_BKP24R, non-secure alias: TAMP_BASE_NS (0x46007C00) + 0x160. The boot
 * stage and the firmware check it against the CMSIS definition at build time. */
#define FWU_HANDOFF_ADDR          0x46007D60UL
#define FWU_HANDOFF_MAGIC         0x46484453UL /* "SDHF" */
#define FWU_REQUEST_ST_BOOTLOADER 0xB0071D0FUL
#define FWU_ENTERED_ST_BOOTLOADER 0x57B1E7E5UL
#define FWU_REQUEST_COMPACT       0xC0A9AC75UL

typedef struct
{
  uint32_t magic;
  uint32_t resetCause;
  uint32_t bootloaderRequest;
  uint32_t failedStarts;
  uint32_t check; /* ~(magic ^ resetCause ^ bootloaderRequest ^ failedStarts) */
  uint32_t stBootloaderEntered; /* FWU_ENTERED_ST_BOOTLOADER, or anything else */
  uint32_t compactRequest;      /* FWU_REQUEST_COMPACT, or anything else */
  uint32_t reserved;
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
