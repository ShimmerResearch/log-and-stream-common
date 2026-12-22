/*
 * shimmer_fwu_flashread.h
 *
 * DEV-699: reading flash that a power cut may have torn, on the Shimmer3R
 * (Cortex-M33). The boot stage and the firmware both use it for their flagged
 * reads (docs/SHIMMER3R_FIRMWARE_UPDATE.md section 6).
 *
 * A word that fails the flash error check may raise a bus error on the load,
 * as well as the NMI. The fault handler then notes the error and steps the
 * stacked PC past the load, so the read carries on and its caller sees it
 * failed. That is only safe if the load changes nothing but its destination
 * register: every flash load here is a plain LDR with no write-back (memcpy's
 * post-indexed loads would be stepped over without moving their pointer, and
 * load the same word for ever), and no load sits in an IT block.
 *
 * Not for the host tests: ARM only.
 */

#ifndef SHIMMER_FWU_FLASHREAD_H
#define SHIMMER_FWU_FLASHREAD_H

#include <stdint.h>

#define FWU_FLASH_READ_FIRST 0x08000000UL
#define FWU_FLASH_READ_END   0x08400000UL /* 4 MB */

/* One flash word, by a plain LDR with no write-back */
static inline uint32_t ShimFwu_loadFlashWord(uint32_t addr)
{
  uint32_t w;

#if defined(SHIMMER_HOST_TEST)
  /* the host tests use the fault checks below, never a load of flash */
  (void) addr;
  w = 0U;
#else
  __asm volatile("ldr %0, [%1]" : "=r"(w) : "r"(addr) : "memory");
#endif
  return w;
}

/* len bytes from flash at addr, any alignment, one word load per byte */
static inline void ShimFwu_copyFlash(uint8_t *dst, uint32_t addr, uint32_t len)
{
  for (uint32_t i = 0U; i < len; i++)
  {
    uint32_t a = addr + i;
    uint32_t w = ShimFwu_loadFlashWord(a & ~3UL);

    dst[i] = (uint8_t) (w >> ((a & 3UL) * 8U));
  }
}

/* A bus error the fault handler may take as a flagged read's error: a precise
 * data bus error whose address is in flash */
static inline int ShimFwu_isFlashReadBusError(uint32_t cfsr, uint32_t bfar)
{
  const uint32_t precise = 1UL << 9;    /* CFSR.PRECISERR */
  const uint32_t bfarValid = 1UL << 15; /* CFSR.BFARVALID */

  return (cfsr & precise) != 0U && (cfsr & bfarValid) != 0U
      && bfar >= FWU_FLASH_READ_FIRST && bfar < FWU_FLASH_READ_END;
}

/* Steps the stacked frame past the faulting load: the PC by the instruction's
 * length (16 or 32 bits), and the IT state as the core would (ITAdvance), in
 * case the load was in an IT block after all */
static inline void ShimFwu_stepOverLoad(uint32_t *frame)
{
  uint16_t op = *(const volatile uint16_t *) (uintptr_t) frame[6];
  uint32_t xpsr = frame[7];
  uint32_t it = ((xpsr >> 25) & 0x3U) | ((xpsr >> 8) & 0xFCU);

  frame[6] += ((op & 0xF800U) >= 0xE800U) ? 4U : 2U;
  if (it != 0U)
  {
    it = ((it & 0x7U) == 0U) ? 0U : ((it & 0xE0U) | ((it << 1) & 0x1FU));
    xpsr &= ~((0x3UL << 25) | (0x3FUL << 10));
    xpsr |= ((it & 0x3UL) << 25) | ((it >> 2) << 10);
    frame[7] = xpsr;
  }
}

#endif /* SHIMMER_FWU_FLASHREAD_H */
