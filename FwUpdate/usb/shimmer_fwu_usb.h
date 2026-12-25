/*
 * shimmer_fwu_usb.h
 *
 * DEV-699 / DEV-1178: the firmware update over USB, Shimmer3R only. The dock
 * protocol's component 0x0C (Comms/shimmer_dock_usart.h); the parser and the
 * reply framing stay in Comms/shimmer_dock_usart.c, which calls this.
 *
 * Built only for Shimmer3R with a boot-stage layout (FWU_LAYOUT).
 */
#ifndef SHIMMER_FWU_USB_H
#define SHIMMER_FWU_USB_H

#include <stdint.h>

/* Room for the longest reply: capability 12 bytes, status 12 or 13 */
#define FWU_USB_RSP_MAX_LEN 16U

/* Process one update command: action is the dock's UART_GET or UART_SET,
 * prop the property, args and argsLen what follows the property. Returns 1
 * with the reply written to rsp and its length to rspLen (every SET is
 * answered with the status), or 0 for a command the update does not have, to
 * be answered with BAD_CMD. */
uint8_t ShimFwuUsb_processCmd(uint8_t action,
    uint8_t prop,
    const uint8_t *args,
    uint16_t argsLen,
    uint8_t *rsp,
    uint8_t *rspLen);

#endif /* SHIMMER_FWU_USB_H */
