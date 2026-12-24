/*
 * Host-test stub for the STM32U5 UART HAL (Shimmer3R only).
 *
 * Comms/shimmer_dock_usart.c includes it, and through it the rest of the HAL,
 * for one call: HAL_GetTick(), which times the gap between received bytes. The
 * suite that links the module defines it.
 */
#ifndef HOST_TEST_STUB_STM32U5XX_HAL_UART_H
#define HOST_TEST_STUB_STM32U5XX_HAL_UART_H

#include <stdint.h>

uint32_t HAL_GetTick(void);

#endif /* HOST_TEST_STUB_STM32U5XX_HAL_UART_H */
