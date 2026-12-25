/*
 * shimmer_fwu_bt.c
 *
 * DEV-1178: the firmware update over Bluetooth, Shimmer3R only.
 * docs/SHIMMER3R_FIRMWARE_UPDATE_BLUETOOTH.md is the specification; this is
 * the Bluetooth side of the update session the USB handler (FwUpdate/usb/)
 * also uses.
 */
#if defined(SHIMMER3R) && defined(FWU_LAYOUT)

#include "FwUpdate/BT_OTA/shimmer_fwu_bt.h"

#include <string.h>

#include "Comms/shimmer_bt_uart.h"
#include "FwUpdate/shimmer_fwu_session.h"
#include "Platform/platform_api.h"

_Static_assert(FWU_CAPABILITY_REPLY_LEN == FWU_BT_CAPABILITY_LEN,
    "the capability's length is part of the Bluetooth protocol");
_Static_assert(FWU_STATUS_REPLY_LEN <= FWU_BT_STATUS_LEN,
    "the session's status does not fit the Bluetooth status");

/* No result to put in place of the session's own */
#define NO_OVERRIDE 0xFFU

static uint8_t rspNack;   /* the command failed its CRC-16 */
static uint8_t rspOpcode; /* FWU_CAPABILITY_RESPONSE or FWU_STATUS_RESPONSE */
static uint8_t rspLen;
static uint8_t rsp[FWU_BT_STATUS_LEN];

/* The image length of the last start this link had accepted. FWU_DATA's
 * length field is checked against it: 48 for every block but the last. */
static uint32_t btImageLength;

static uint32_t getU32(const uint8_t *p)
{
  return (uint32_t) p[0] | ((uint32_t) p[1] << 8) | ((uint32_t) p[2] << 16)
      | ((uint32_t) p[3] << 24);
}

uint8_t ShimFwuBt_argsLen(uint8_t opcode)
{
  switch (opcode)
  {
    case FWU_GET_CAPABILITY_COMMAND:
    case FWU_END_COMMAND:
    case FWU_ABORT_COMMAND:
    case FWU_GET_STATUS_COMMAND:
      return FWU_BT_ARGS_LEN_EMPTY;
    case FWU_START_COMMAND:
      return FWU_BT_ARGS_LEN_START;
    case FWU_DATA_COMMAND:
      return FWU_BT_ARGS_LEN_DATA;
    default:
      return 0U;
  }
}

/* The CRC-16 over the opcode and every byte before the CRC, as the rest of
 * the protocol computes it (platform_crcData16: CRC_INIT seed, odd-length
 * zero pad), sent low byte first */
static uint8_t isCrcOk(uint8_t opcode, const uint8_t *args, uint8_t argsLen)
{
  uint8_t frame[1U + FWU_BT_ARGS_LEN_DATA];
  uint8_t covered = (uint8_t) (argsLen - FWU_BT_CRC_LEN); /* bytes after the opcode */
  uint16_t rx = (uint16_t) args[covered]
      | (uint16_t) ((uint16_t) args[covered + 1U] << 8);

  frame[0] = opcode;
  memcpy(&frame[1], args, covered);
  return (uint16_t) platform_crcData16(frame, (uint16_t) (1U + covered)) == rx;
}

/* FWU_DATA: offset (4), length (1), data (48). The parser always reads the
 * whole command, so the length field only says how many of the 48 bytes are
 * real: 48 for every block but the last, and what is left of the image for
 * the last. Returns FWU_BAD_LENGTH without calling the session when it is
 * anything else. */
static uint8_t dataCmd(const uint8_t *args)
{
  uint8_t block[4U + FWU_BT_BLOCK_LEN];
  uint32_t offset = getU32(args);
  uint8_t len = args[4];
  uint32_t expected = FWU_BT_BLOCK_LEN;

  if (offset < btImageLength && (btImageLength - offset) < FWU_BT_BLOCK_LEN)
  {
    expected = btImageLength - offset;
  }
  if (len != expected)
  {
    return (uint8_t) FWU_BAD_LENGTH;
  }

  /* The session takes the offset followed by the real bytes only */
  memcpy(block, args, 4U);
  memcpy(&block[4], &args[5], len);
  (void) ShimFwu_sessionData(FWU_LINK_BLUETOOTH, block, (uint16_t) (4U + len));
  return NO_OVERRIDE;
}

void ShimFwuBt_processCmd(uint8_t opcode, const uint8_t *args)
{
  uint8_t argsLen = ShimFwuBt_argsLen(opcode);
  uint8_t override = NO_OVERRIDE;

  rspNack = 0U;
  rspOpcode = FWU_STATUS_RESPONSE;

  if (argsLen == 0U)
  {
    /* Not an update command: the parser never sends one here */
    override = (uint8_t) FWU_NO_SESSION;
  }
  else if (!isCrcOk(opcode, args, argsLen))
  {
    /* Corrupted on the way: nothing reaches the session, and the host sends
     * the command again */
    rspNack = 1U;
    override = FWU_BT_RESULT_BAD_CHECK;
  }
  else
  {
    switch (opcode)
    {
      case FWU_GET_CAPABILITY_COMMAND:
        rspOpcode = FWU_CAPABILITY_RESPONSE;
        rspLen = (uint8_t) ShimFwu_sessionCapability(rsp, FWU_BT_BLOCK_LEN);
        return;
      case FWU_START_COMMAND:
        if (ShimFwu_sessionStart(FWU_LINK_BLUETOOTH, args) == FWU_OK)
        {
          btImageLength = getU32(args);
        }
        break;
      case FWU_DATA_COMMAND:
        override = dataCmd(args);
        break;
      case FWU_END_COMMAND:
        (void) ShimFwu_sessionEnd(FWU_LINK_BLUETOOTH);
        break;
      case FWU_ABORT_COMMAND:
        (void) ShimFwu_sessionAbort(FWU_LINK_BLUETOOTH);
        break;
      default: /* FWU_GET_STATUS_COMMAND */
        break;
    }
  }

  /* always FWU_BT_STATUS_LEN bytes: what the layout's session does not fill
   * stays 0 */
  memset(rsp, 0, sizeof(rsp));
  (void) ShimFwu_linkStatus(FWU_LINK_BLUETOOTH, rsp);
  rspLen = FWU_BT_STATUS_LEN;
  if (override != NO_OVERRIDE)
  {
    /* Byte 1 is the result of this command */
    rsp[1] = override;
  }
}

uint8_t ShimFwuBt_buildRsp(uint8_t *dst)
{
  uint8_t n = 0U;

  dst[n++] = rspNack ? NACK_COMMAND_PROCESSED : ACK_COMMAND_PROCESSED;
  dst[n++] = rspOpcode;
  memcpy(&dst[n], rsp, rspLen);
  n = (uint8_t) (n + rspLen);
  return n;
}

#endif /* SHIMMER3R && FWU_LAYOUT */
