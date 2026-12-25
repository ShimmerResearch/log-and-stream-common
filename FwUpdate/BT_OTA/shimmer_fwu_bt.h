/*
 * shimmer_fwu_bt.h
 *
 * DEV-1178: the firmware update over Bluetooth, Shimmer3R only.
 * docs/SHIMMER3R_FIRMWARE_UPDATE_BLUETOOTH.md is the specification.
 *
 * The Bluetooth parser (Comms/shimmer_bt_uart.c) reads each update command at
 * the fixed length ShimFwuBt_argsLen() gives and hands it here. This checks
 * the command's CRC-16 and, for data, its length field, calls the update
 * session with the Bluetooth link, and builds the reply. The opcodes are in
 * Comms/shimmer_bt_uart.h.
 *
 * Built only for Shimmer3R with a boot-stage layout (FWU_LAYOUT).
 */
#ifndef SHIMMER_FWU_BT_H
#define SHIMMER_FWU_BT_H

#include <stdint.h>

/* Data bytes in every FWU_DATA command; a shorter last block is padded */
#define FWU_BT_BLOCK_LEN        48U

/* Bytes after the opcode, CRC-16 included: every command has a fixed length */
#define FWU_BT_CRC_LEN          2U
#define FWU_BT_ARGS_LEN_EMPTY   (FWU_BT_CRC_LEN)
#define FWU_BT_ARGS_LEN_START   (13U + FWU_BT_CRC_LEN) /* as the USB start */
/* offset (4), length (1), data (48) */
#define FWU_BT_ARGS_LEN_DATA    (4U + 1U + FWU_BT_BLOCK_LEN + FWU_BT_CRC_LEN)

/* The result of a command that failed its CRC-16. It never reaches the
 * session, so it is only ever in the reply to that command. 17 follows both
 * layouts' own results (option 1 ends at 16). */
#define FWU_BT_RESULT_BAD_CHECK 17U

/* The replies' payloads. Bluetooth replies carry no length, so a host has to
 * know it: the status is 13 bytes whichever boot-stage layout is built. Option
 * 1's session gives all 13; option 2's gives 12, and the last one, how the last
 * update came, is sent as 0, "none known". */
#define FWU_BT_CAPABILITY_LEN   12U
#define FWU_BT_STATUS_LEN       13U

/* The longest reply: ACK or NACK, the response opcode, the status */
#define FWU_BT_RSP_MAX_LEN      (2U + FWU_BT_STATUS_LEN)

/* The bytes that follow an update opcode, CRC-16 included, or 0 for any
 * other opcode */
uint8_t ShimFwuBt_argsLen(uint8_t opcode);

/* Process one complete update command: args are the ShimFwuBt_argsLen()
 * bytes that followed the opcode. Leaves the reply for ShimFwuBt_buildRsp(). */
void ShimFwuBt_processCmd(uint8_t opcode, const uint8_t *args);

/* Write the reply to the last command processed: ACK (or NACK when the
 * command failed its CRC-16), the response opcode and its payload. Returns its
 * length, at most FWU_BT_RSP_MAX_LEN. The reply CRC, if the host turned it on,
 * is added by the caller as for every reply. */
uint8_t ShimFwuBt_buildRsp(uint8_t *dst);

#endif /* SHIMMER_FWU_BT_H */
