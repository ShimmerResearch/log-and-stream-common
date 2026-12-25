/*
 * shimmer_fwu_usb.c
 *
 * DEV-699 / DEV-1178: the firmware update over USB, Shimmer3R only. Moved out
 * of Comms/shimmer_dock_usart.c unchanged; the Bluetooth side is in
 * FwUpdate/BT_OTA/.
 */
#if defined(SHIMMER3R) && defined(FWU_LAYOUT)

#include "FwUpdate/usb/shimmer_fwu_usb.h"

#include "Comms/shimmer_dock_usart.h"
#include "FwUpdate/shimmer_fwu_session.h"

_Static_assert(FWU_STATUS_REPLY_LEN <= FWU_USB_RSP_MAX_LEN
        && FWU_CAPABILITY_REPLY_LEN <= FWU_USB_RSP_MAX_LEN,
    "an update reply does not fit the USB reply buffer");

uint8_t ShimFwuUsb_processCmd(uint8_t action,
    uint8_t prop,
    const uint8_t *args,
    uint16_t argsLen,
    uint8_t *rsp,
    uint8_t *rspLen)
{
  if (action == UART_GET && prop == UART_PROP_FWU_CAPABILITY)
  {
    *rspLen = (uint8_t) ShimFwu_sessionCapability(rsp, UART_FWU_MAX_BLOCK);
  }
  else if (action == UART_GET && prop == UART_PROP_FWU_STATUS)
  {
    *rspLen = (uint8_t) ShimFwu_linkStatus(FWU_LINK_USB, rsp);
  }
  else if (action == UART_SET
      && (prop == UART_PROP_FWU_START || prop == UART_PROP_FWU_DATA
          || prop == UART_PROP_FWU_END || prop == UART_PROP_FWU_ABORT))
  {
    switch (prop)
    {
      case UART_PROP_FWU_START:
        (void) ShimFwu_sessionStart(FWU_LINK_USB, args);
        break;
      case UART_PROP_FWU_DATA:
        (void) ShimFwu_sessionData(FWU_LINK_USB, args, argsLen);
        break;
      case UART_PROP_FWU_END:
        (void) ShimFwu_sessionEnd(FWU_LINK_USB);
        break;
      default:
        (void) ShimFwu_sessionAbort(FWU_LINK_USB);
        break;
    }
    *rspLen = (uint8_t) ShimFwu_linkStatus(FWU_LINK_USB, rsp);
  }
  else
  {
    return 0U;
  }
  return 1U;
}

#endif /* SHIMMER3R && FWU_LAYOUT */
