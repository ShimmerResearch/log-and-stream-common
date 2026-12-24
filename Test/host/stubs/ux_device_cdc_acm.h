/*
 * Host-test stub for the Shimmer3R firmware's USB serial port.
 *
 * Real header: shimmer3r-firmware
 * LogAndStream_Shimmer3R/USBX/App/ux_device_cdc_acm.h.
 * Comms/shimmer_dock_usart.c answers over it when a USB-C cable is in. The
 * suite that links the module defines both.
 */
#ifndef HOST_TEST_STUB_UX_DEVICE_CDC_ACM_H
#define HOST_TEST_STUB_UX_DEVICE_CDC_ACM_H

#include <stdint.h>

/* The real one returns an enum, usbx_cdc_acm_result_t, which the caller here
 * ignores. */
int USBX_CDC_ACM_Transmit(uint8_t *buffer, uint16_t size);
void USBX_CDC_ACM_RxBuf_Reset(void);

#endif /* HOST_TEST_STUB_UX_DEVICE_CDC_ACM_H */
