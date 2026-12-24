/*
 * Host-test stub for the Shimmer3 dock UART.
 *
 * Real header: shimmer3-firmware Shimmer_Driver/5xx_HAL/hal_UartA0.h.
 * Comms/shimmer_dock_usart.c sends its replies through this one function. The
 * suite that links the module defines it. Shimmer3R's is in its usart.h, which
 * stubs/shimmer_include.h stands in for.
 */
#ifndef HOST_TEST_STUB_HAL_UARTA0_H
#define HOST_TEST_STUB_HAL_UARTA0_H

#include <stdint.h>

void DockUart_writeBlocking(uint8_t *buf, uint8_t len);

#endif /* HOST_TEST_STUB_HAL_UARTA0_H */
