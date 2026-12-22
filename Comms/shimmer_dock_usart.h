/*
 * shimmer_dock_comms.h
 *
 *  Created on: 13 Aug 2024
 *      Author: MarkNolan
 */

#ifndef SHIMMER3_COMMON_SOURCE_DOCK_SHIMMER_DOCK_COMMS_H_
#define SHIMMER3_COMMON_SOURCE_DOCK_SHIMMER_DOCK_COMMS_H_

#include <stdint.h>

//UART COMMANDS
//================= WP uart 3.0: command names ==============
#define UART_STEP_WAIT4_CMD  4
#define UART_STEP_WAIT4_LEN  3
#define UART_STEP_WAIT4_DATA 2
#define UART_STEP_WAIT4_CRC  1
#define UART_STEP_WAIT4_NONE 0

#define UART_RXBUF_START     0
#define UART_RXBUF_CMD       1
#define UART_RXBUF_LEN       2
#define UART_RXBUF_COMP      3
#define UART_RXBUF_PROP      4 //data in rxbuf starts from byte 3
#define UART_RXBUF_DATA      5 //data in rxbuf starts from byte 3
#define UART_DATA_LEN_MAX \
  138 //max case: '$' + get + length + comp_shimmer+ prop_infomem
#define UART_RSP_PACKET_SIZE \
  138 //+ info_len + info_loc*2 + 128bytes data + crc*2 = 138

#define UART_SET                0x01
#define UART_RESPONSE           0x02
#define UART_GET                0x03
#define UART_BAD_CMD_RESPONSE   0xfc //252
#define UART_BAD_ARG_RESPONSE   0xfd //253
#define UART_BAD_CRC_RESPONSE   0xfe //254
#define UART_ACK_RESPONSE       0xff //255
//================= WP uart 3.0: components names ==============
#define UART_COMP_SHIMMER       0x01
#define UART_COMP_BAT           0x02 //this is seen as a sensor
#define UART_COMP_DAUGHTER_CARD 0x03
#define UART_COMP_D_ACCEL       0x04
#define UART_COMP_GSR           0x05
#if defined(SHIMMERGQ)
#define UART_COMP_RADIO_802154 0x09
#endif
#define UART_COMP_BT              0x0A
#define UART_COMP_TEST            0x0B
/* DEV-699: firmware update, Shimmer3R over USB only (FwUpdate/,
 * docs/SHIMMER3R_FIRMWARE_UPDATE.md section 7) */
#define UART_COMP_FW_UPDATE       0x0C
//================= WP uart 3.0: property names ==============

//component == UART_COMP_FW_UPDATE (DEV-699):
#define UART_PROP_FWU_CAPABILITY  0x00 /* GET */
#define UART_PROP_FWU_START       0x01 /* SET: length, version, CRC, flags */
#define UART_PROP_FWU_DATA        0x02 /* SET: offset, then the data */
#define UART_PROP_FWU_END         0x03 /* SET */
#define UART_PROP_FWU_ABORT       0x04 /* SET */
#define UART_PROP_FWU_STATUS      0x06 /* GET; 0x05 is reserved */
/* The largest data block a frame carries: the 138-byte frame buffer is
 * shared with Shimmer3, and the block must be a multiple of 16 */
#define UART_FWU_MAX_BLOCK        112U

//component == UART_COMP_SHIMMER:
#define UART_PROP_ENABLE          0x00 //this is for all sensors
#define UART_PROP_SAMPLE_RATE     0x01
#define UART_PROP_MAC             0x02
#define UART_PROP_VER             0x03
#define UART_PROP_RWC_CFG_TIME    0x04
#define UART_PROP_CURR_LOCAL_TIME 0x05
#define UART_PROP_INFOMEM         0x06
#if defined(SHIMMERGQ)
#define UART_PROP_LED0_STATE  0x07
#define UART_PROP_DEVICE_BOOT 0x08
#endif
#if defined(SHIMMER3R)
#define UART_PROP_ENTER_BOOTLOADER 0x09
#endif
/* GET only: the level of the dock connector's pin 10, the TTL input (P1.5 on
 * Shimmer3, PE9 on Shimmer3R), read with the input's pull-up on. One byte,
 * UART_GPIO_EXT_*. */
#define UART_PROP_GPIO_EXTERNAL 0x0A
#define UART_GPIO_EXT_LOW       0x00
#define UART_GPIO_EXT_HIGH      0x01
/* Not read: the TTL capture is armed and owns the input's pull, or the board
 * has no TTL input on pin 10 */
#define UART_GPIO_EXT_NOT_READ  0x02

/* 0x0B and 0x0C are held for the Shimmer3R production test's BUTTON and
 * LED_SET (DEV-1335). */
/* The unit's calibration dump, as it is in RAM (DEV-1826, docs/
 * SHIMMER3_DOCK_PROTOCOL.md section 4.5).
 * GET: length u8, offset u16 (length <= 128, within SHIMMER_CALIB_RAM_MAX).
 *   The reply leads with UART_CALIB_LEAD_LEN bytes, then the image's bytes:
 *   a flags byte (UART_CALIB_RAM_NEWER is its only bit), then an 8-bit count
 *   of changes to the image since boot, which wraps. Length 0 reads the two
 *   alone.
 * SET: one byte, 0, clears UART_CALIB_RAM_NEWER. Any other value is BAD_ARG. */
#define UART_PROP_CALIB_DUMP    0x0D
/* A calibration was written over Bluetooth while docked, so the image in RAM
 * is newer than the card's calibration file, and undocking writes the image
 * over the file (ShimConfig_getRamCalibFlag). */
#define UART_CALIB_RAM_NEWER    0x01
#define UART_CALIB_LEAD_LEN     2

//component == UART_COMP_BAT:
//#define UART_PROP_SAMPLE_RATE       0x01
#define UART_PROP_VALUE         0x02
//#define UART_PROP_DIVIDER           0x05

//component == UART_COMP_DAUGHTER_CARD:
#define UART_PROP_CARD_ID       0x02
#define UART_PROP_CARD_MEM      0x03

//component == UART_COMP_D_ACCEL:
//#define UART_PROP_ENABLE            0x00
//#define UART_PROP_SAMPLE_RATE       0x01
#define UART_PROP_DATA_RATE     0x02
#define UART_PROP_RANGE         0x03
#define UART_PROP_LP_MODE       0x04
#define UART_PROP_HR_MODE       0x05
#define UART_PROP_FREQ_DIVIDER  0x06
#define UART_PROP_CALIBRATION   0x07

//component == UART_COMP_GSR:
//#define UART_PROP_ENABLE            0x00
//#define UART_PROP_SAMPLE_RATE       0x01
//#define UART_PROP_RANGE             0x03
//#define UART_PROP_DIVIDER           0x05

#if defined(SHIMMERGQ)
//component == UART_COMP_RADIO_802154:
#define UART_PROP_RADIO_802154_SETTINGS \
  0x00 //channel 1; group id 2; my addr 2; window size 2;
#define UART_PROP_RADIO_802154_SEND_DATA       0x01 //

#define UART_PROP_RADIO_802154_SETTINGS_LENGTH 0x07
#endif

//== new uart ends ==
#define CBUF_SIZE          27
#define CBUF_PARAM_LEN_MAX (CBUF_SIZE - 6)
//UART OLD COMMANDS
#define UART_CMD_MAC       1
#define UART_CMD_VER       2
#define UART_CMD_BAT       3
#define UART_CMD_MEM       4
#define UART_CMD_RTC       5
#define UART_CMD_RCT       6
#define UART_CMD_RDT       7
#define UART_CMD_TIM       8

void ShimDock_resetVariables(void);
uint8_t ShimDock_rxCallback(uint8_t data);
void ShimDock_processCmd(void);
void ShimDock_sendRsp(void);
uint8_t ShimDock_uartCheckCrc(uint8_t len);

#endif /* SHIMMER3_COMMON_SOURCE_DOCK_SHIMMER_DOCK_COMMS_H_ */
