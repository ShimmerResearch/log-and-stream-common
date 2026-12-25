/*
 * shimmer_bt_comms.c
 *
 *  Created on: 22 Jun 2022
 *      Author: MarkNolan
 */

#include "shimmer_bt_uart.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(SHIMMER3)
#include "msp430.h"

#include "5xx_HAL/hal_Board.h"
#include "5xx_HAL/hal_CRC.h"
#include "5xx_HAL/hal_DMA.h"
#include "5xx_HAL/hal_RTC.h"
#include "RN4X/RN4678.h"
#include "RN4X/RN4X.h"
#include "shimmer_bt_stale_str.h"

#elif defined(SHIMMER3R) || defined(SHIMMER4_SDK)
#include "BMP3/BMP3_SensorAPI/bmp3_defs.h"
#include "hal_FactoryTest.h"
#include "hal_Infomem.h"
#include "shimmer_definitions.h"
#endif

#include "log_and_stream_externs.h"
#include "log_and_stream_includes.h"
#include "shimmer_definitions.h"
#include "version.h"
#if defined(SHIMMER3R) && defined(FWU_LAYOUT)
#include "FwUpdate/BT_OTA/shimmer_fwu_bt.h"
#include "FwUpdate/shimmer_fwu_session.h"
#endif

uint8_t unwrappedResponse[256] = { 0 };
volatile uint8_t gAction;
volatile uint8_t args[MAX_COMMAND_ARG_SIZE], waitingForArgs, waitingForArgsLength, argsSize;
/* Set when a host-supplied payload length exceeded args[] and the copy was
 * truncated, so the staged command is rejected instead of being dispatched
 * with a length byte that describes more data than args[] actually holds. */
volatile uint8_t argsPayloadTruncated;
/* Bytes of an oversized payload still to be received and dropped, and whether
 * the dropping has started. See ShimBt_armArgsPayload(). */
volatile uint8_t argsPayloadDropLen, argsPayloadDropping;

#if defined(SHIMMER3)
volatile char btRxBuffFullResponse[BT_VER_RESPONSE_LARGEST + 1U]; /* +1 to always have a null char */
uint8_t btRxBuff[MAX_COMMAND_ARG_SIZE], *btRxExp;
#endif

uint8_t *btRxBuffPtr;
volatile COMMS_CRC_MODE btCrcMode;

/* CYW20820 app=v01.04.16.16 requires size = 76 chars. Shimmer3 requires BT_VER_RESPONSE_LARGEST */
char btVerStrResponse[100U];

uint16_t numBytesInBtRxBufWhenLastProcessed = 0;
uint16_t indexOfFirstEol;
uint32_t firstProcessFailTicks = 0;

uint8_t useAckPrefixForInstreamResponses;
uint8_t sendAck, sendNack, getCmdWaitingResponse;
uint8_t infomemLength, dcMemLength, calibRamLength;
uint16_t infomemOffset, dcMemOffset, calibRamOffset;

//ExG
uint8_t exgLength, exgChip, exgStartAddr;

volatile uint8_t btDataRateTestState;

/* One-shot: armed by SET_FEATURE/FEATURE_REBOOT_ON_DISCONNECT, consumed by
 * ShimBt_handleBtRfCommStateChange() when the host disconnects. */
static uint8_t rebootOnDisconnect = 0;
/* Set by SET_FEATURE/FEATURE_LOG_START_NACK for this connection; cleared on
 * connect and disconnect (ShimBt_resetBtResponseVars and
 * ShimBt_handleBtRfCommStateChange), so a host that has not asked never gets
 * the NACK, even after a disconnect the firmware missed (DEV-1701). */
static uint8_t logStartNack = 0;
volatile uint32_t btDataRateTestCounter;
#if defined(SHIMMER3)
volatile uint32_t btDataRateTestCounterSaved;
volatile uint8_t dataRateTestBlockageCounter;
#endif

volatile uint8_t btTxInProgress;

char macIdStr[12 + 1]; //+1 for null termination
uint8_t macIdBytes[6];

//Enum for Shimmer3. Actual Baud value for Shimmer3R.
uint32_t btBaudRateToUse;

/* Buffer read / write macros                                                 */
#define RINGFIFO_RESET(ringFifo)         \
  {                                      \
    ringFifo.rdIdx = ringFifo.wrIdx = 0; \
  }
#define RINGFIFO_WR(ringFifo, dataIn, mask)            \
  {                                                    \
    ringFifo.data[mask & ringFifo.wrIdx++] = (dataIn); \
  }
#define RINGFIFO_RD(ringFifo, dataOut, mask)              \
  {                                                       \
    ringFifo.rdIdx++;                                     \
    dataOut = ringFifo.data[mask & (ringFifo.rdIdx - 1)]; \
  }
#define RINGFIFO_EMPTY(ringFifo) (ringFifo.rdIdx == ringFifo.wrIdx)
#define RINGFIFO_FULL(ringFifo, mask) \
  ((mask & ringFifo.rdIdx) == (mask & (ringFifo.wrIdx + 1)))
#define RINGFIFO_COUNT(ringFifo, mask) \
  (mask & (ringFifo.wrIdx - ringFifo.rdIdx))

RingFifoTx_t gBtTxFifo;

uint8_t bleCurrentlyEnabled = 1, btClassicCurrentlyEnabled = 1;

uint8_t sensingStateChangeFromBtCmd = 0;

void ShimBt_btCommsProtocolInit(void)
{
  ShimBt_setCrcMode(CRC_OFF);
  numBytesInBtRxBufWhenLastProcessed = 0;
  indexOfFirstEol = 0;
  firstProcessFailTicks = 0;
  memset(unwrappedResponse, 0, sizeof(unwrappedResponse));
  sensingStateChangeFromBtCmd = 0;

#if defined(SHIMMER3)
  btRxExp = BT_getExpResp();
#endif

  waitingForArgs = 0;
  waitingForArgsLength = 0;
  argsSize = 0;
  argsPayloadTruncated = 0;
  argsPayloadDropLen = 0;
  argsPayloadDropping = 0;

  ShimBt_resetBtRxBuffs();

#if defined(SHIMMER3)
  RN4678_driverInit();

  setBtRxFullResponsePtr(btRxBuffFullResponse);

  DMA2_init((uint16_t *) &UCA1RXBUF, (uint16_t *) btRxBuff, sizeof(btRxBuff));
  DMA2_transferDoneFunction(&ShimBt_dmaConversionDone);
  //DMA2SZ = 1U;
  //DMA2_enable();
#endif

  memset(btVerStrResponse, 0x00, sizeof(btVerStrResponse) / sizeof(btVerStrResponse[0]));

  ShimBt_setDataRateTestState(0);

  ShimSdFileTransfer_init();

  ShimBt_resetBtResponseVars();
  ShimBt_macIdVarsReset();

  ShimBt_clearBtTxBuf(1U);

  ShimBt_btTxInProgressSet(0);

  ShimBt_setBtMode(1, 1);
}

void ShimBt_startCommon(void)
{
  shimmerStatus.btInSyncMode = shimmerStatus.sdSyncEnabled;

  if (shimmerStatus.sdSyncEnabled || !ShimEeprom_isPresent())
  {
    /* Enable classic BT only for sync mode or older devices without EEPROM
     * (which use RN42 modules without BLE support) */
    ShimBt_setBtMode(1, 0);
  }
  else
  {
    ShimBt_setBtMode(ShimEeprom_isBtClassicEnabled(), ShimEeprom_isBleEnabled());
  }
}

void ShimBt_stopCommon(uint8_t isCalledFromMain)
{
  ShimTask_clear(TASK_BT_RESPOND);
  ShimTask_clear(TASK_RCCENTERR1);
  ShimTask_clear(TASK_RCNODER10);
#if defined(SHIMMER3)
  /* A set-up or connect step for the module being stopped */
  ShimTask_clear(TASK_BT_CMD_STEP);
#endif

  ShimBt_clearBtTxBuf(isCalledFromMain);
  ShimBt_resetBtRxBuffs();

  shimmerStatus.btConnected = 0;
  shimmerStatus.btIsInitialised = 0;
  shimmerStatus.btInSyncMode = 0;
#if defined(SHIMMER3R)
  /* Not gated on transparent mode, and there is nothing here to gate on:
   * TRANSPARANT_MODE (the platform's own spelling) was a compile-time switch
   * in hal_CYW20820.h and is gone - that header now #errors if it is defined
   * and directs callers to the runtime BT_isTransparentMode(). Either way
   * clearing the flag is correct in both modes, so this needs no mode test. */
  shimmerStatus.btFirstConnectionEstablished = 0;
#endif
}

void ShimBt_resetBtResponseVars(void)
{
  sendAck = 0;
  sendNack = 0;
  getCmdWaitingResponse = 0;
  useAckPrefixForInstreamResponses = 1;
  /* The event stream is for the host that asked for it, on this connection */
  ShimEvt_setBtStream(0);
  /* So is the log-start NACK */
  ShimBt_setLogStartNack(0);

#if defined(SHIMMER4_SDK)
  i2cvBattBtRsp = 0;
#endif
}

void ShimBt_resetBtRxVariablesOnConnect(void)
{
#if defined(SHIMMER3)
  /* A status string still being read is the module's own output, sent back to
   * back, and the parser re-arms for the next byte when it ends. Leave it to
   * finish: dropping it here would hand its remaining bytes to the command
   * parser, and its closing '%' would open a status string that swallows the
   * host's first command. This is also the state when the connect is itself
   * announced by a status string ("%RFCOMM_OPEN%", "%LCONNECT,...%"), which
   * calls here from inside the parser. */
  uint8_t isStatusStrInProgress = (gAction == RN4678_STATUS_STRING_SEPARATOR) && waitingForArgs;

  if (!isStatusStrInProgress)
#endif
  {
    /* Reset to unsupported command */
    gAction = ACK_COMMAND_PROCESSED - 1U;
    waitingForArgs = 0;
  }
  waitingForArgsLength = 0;
  /* A link can drop while an oversized payload is still being dropped, after
   * argsPayloadTruncated was raised but before its command was processed.
   * Clear both here, or the first command of the new connection is NACKed. */
  argsPayloadTruncated = 0;
  argsPayloadDropLen = 0;
  argsPayloadDropping = 0;

#if defined(SHIMMER3)
  /* Resetting the parser is not enough on its own: the DMA may still be armed
   * for the rest of a command the old link never finished, and it would keep
   * taking the new link's bytes as that command's arguments until the count
   * ran out. Re-arm it for one byte at the buffer start. Only a
   * DMA that is armed is touched; one that is off stays off, for the caller
   * to arm as before. If a transfer has just completed, the channel is off
   * and its ISR is pending, and that re-arms from the reset state itself.
   *
   * A transfer can also complete after the DMAEN test and before the disable,
   * when the module is sending as this runs - on a disconnect the connection
   * pin reports, it is often in the middle of its status strings. The
   * disable masks the channel's interrupt (DMA2_disable() clears DMAIE), so
   * that completion would never be serviced: the DMA would stay off, with CTS
   * holding the module, for good, since on an RN4678 classic link only a
   * status string on this same path announces the next connect. Unmask it
   * instead, and its ISR takes the byte from the reset state, as when the
   * byte lands before the test. */
  if (!isStatusStrInProgress && (DMA2CTL & DMAEN))
  {
    DMA2AndCtsDisable();
    if (DMA2CTL & DMAIFG)
    {
      DMA2CTL |= DMAIE;
    }
    else
    {
      DMA2_repeatTransfer((uint16_t *) &UCA1RXBUF, (uint16_t *) btRxBuff, 1U);
      setDmaWaitingForResponse(1U);
    }
  }
#endif
}

#if defined(SHIMMER3)
/* Drop a status string the module has stopped sending. One left open (see
 * shimmer_bt_stale_str.h) takes the start of the module's next status string,
 * the connect's "%RFCOMM_OPEN%" for one, or the host's next command. The rest
 * of that string is then parsed as commands, and its closing '%' opens the
 * next such string, so the parser can stay out of step with the module, and
 * the device silent, across every later connection until it is reset. The
 * receive DMA stays armed throughout, waiting for bytes that are not coming.
 *
 * Called from the 10 Hz blink timer interrupt. The module is held off with CTS
 * for the last look, so no byte lands while the string is dropped; one already
 * in flight is left in UCA1RXBUF and taken as the first byte of the re-armed
 * receive. Only status strings are dropped: a host's command arguments come
 * over the air and can pause. Returns 1 if it dropped one. */
uint8_t ShimBt_rxDropStaleStatusString(void)
{
  static ShimBtStaleStr_t watch;
  uint16_t dmaCtl = DMA2CTL;
  uint16_t remaining = DMA2SZ;
  uint8_t isOpen = (gAction == RN4678_STATUS_STRING_SEPARATOR) && waitingForArgs
      && (dmaCtl & DMAEN) && !(dmaCtl & DMAIFG) && !areBtSetupCommandsRunning();
  uint8_t wasClearToSend;

  if (!ShimBt_staleStatusStrTick(&watch, isOpen, remaining, RN4678_getStatusStrIndex()))
  {
    return 0;
  }

  wasClearToSend = BT_rxPause();
  if (DMA2SZ != remaining || (DMA2CTL & (DMAIFG | DMAEN)) != DMAEN)
  {
    /* A byte arrived after all: the string is live */
    BT_rxResume(wasClearToSend);
    return 0;
  }

  DMA2_disable();
  gAction = ACK_COMMAND_PROCESSED - 1U;
  waitingForArgs = 0;
  waitingForArgsLength = 0;
  RN4678_dropStatusString();
  DMA2_repeatTransfer((uint16_t *) &UCA1RXBUF, (uint16_t *) btRxBuff, 1U);
  setDmaWaitingForResponse(1U);
  return 1;
}
#endif

void ShimBt_resetBtRxBuffs(void)
{
#if defined(SHIMMER3)
  ShimUtil_memset_v(btRxBuffFullResponse, 0x00,
      sizeof(btRxBuffFullResponse) / sizeof(btRxBuffFullResponse[0]));
  memset(btRxBuff, 0, sizeof(btRxBuff));
#else
  resetBtRxBuff();
#endif
}

/* Arm the receive for the waitingForArgsLength-byte payload that follows a
 * command's fixed arguments. The length comes from the host and can be larger
 * than args[] has room for after those arguments. On Shimmer3 it is also
 * larger than the receive buffer itself, btRxBuff, which the DMA fills from
 * its start every time. So only the part that fits is received first; the
 * rest is received afterwards, at most a buffer at a time, and dropped (see
 * the copy in ShimBt_dmaConversionDone). The whole payload is consumed either
 * way, so the next byte is parsed as a command, and the command is NACKed
 * through argsPayloadTruncated. */
static void ShimBt_armArgsPayload(void)
{
  uint8_t fit = MAX_COMMAND_ARG_SIZE - waitingForArgs;

  if (waitingForArgsLength > fit)
  {
    argsPayloadDropLen = waitingForArgsLength - fit;
    setDmaWaitingForResponse(fit);
  }
  else
  {
    argsPayloadDropLen = 0;
    setDmaWaitingForResponse(waitingForArgsLength);
  }
  argsPayloadDropping = 0;
}

#if defined(SHIMMER3)
/* Return of 1 brings MSP out of low-power mode */
uint8_t ShimBt_dmaConversionDone(void)
{
  btRxBuffPtr = &btRxBuff[0];
#else
uint8_t ShimBt_dmaConversionDone(uint8_t *rxBuff)
{
  btRxBuffPtr = rxBuff;
#endif

#if defined(SHIMMER3)
  uint8_t bt_waitForStartCmd, bt_waitForMacAddress, bt_waitForVersion,
      bt_waitForInitialBoot, bt_waitForReturnNewLine;
  uint8_t expectedlen = 0U;

  DMA2AndCtsDisable();
  bt_waitForStartCmd = BT_getWaitForStartCmd();
  bt_waitForMacAddress = BT_getWaitForMacAddress();
  bt_waitForVersion = BT_getWaitForVersion();
  bt_waitForInitialBoot = BT_getWaitForInitialBoot();
  bt_waitForReturnNewLine = BT_getWaitForReturnNewLine();

  if (!*btRxExp
      && (areBtStatusStringsEnabled()
          || (shimmerStatus.btConnected || bt_waitForStartCmd || bt_waitForMacAddress
              || bt_waitForVersion || bt_waitForInitialBoot || bt_waitForReturnNewLine)))
  {
    if (bt_waitForStartCmd)
    {
      /* RN42 responds with "CMD\r\n" and RN4678 with "CMD> " */
      uint8_t len = strlen((char *) btRxBuffPtr);
      if (len == 5U && btRxBuffPtr[0] == 'C' && btRxBuffPtr[1] == 'M'
          && btRxBuffPtr[2] == 'D')
      {
        BT_setWaitForStartCmd(0);
        setRnCommandModeActive(1U);
        memset(btRxBuffPtr, 0, len);
        BT_setGoodCommand();
      }
    }
    else if (bt_waitForReturnNewLine)
    {
      uint8_t btOffset
          = ShimUtil_strlen_v(btRxBuffFullResponse, sizeof(btRxBuffFullResponse));
      ShimUtil_memcpy_v(btRxBuffFullResponse + btOffset, btRxBuffPtr,
          strlen((char *) btRxBuffPtr));
      memset(btRxBuffPtr, 0, strlen((char *) btRxBuffPtr));

      uint8_t responseLen
          = ShimUtil_strlen_v(btRxBuffFullResponse, sizeof(btRxBuffFullResponse));

      if (btRxBuffFullResponse[responseLen - 1U] == '\r')
      {
        /* Wait for "\n" */
        setDmaWaitingForResponse(1U);
        return 0;
      }
      //Wait for RN4678_CMD
      else if (isBtDeviceRn4678() && responseLen > RN4X_CMD_LEN
          && btRxBuffFullResponse[responseLen - 5U] == 'C'
          && btRxBuffFullResponse[responseLen - 4U] == 'M'
          && btRxBuffFullResponse[responseLen - 3U] == 'D'
          && btRxBuffFullResponse[responseLen - 2U] == '>'
          && btRxBuffFullResponse[responseLen - 1U] == ' ')
      {
        /* Return/New line received */
        BT_setWaitForReturnNewLine(0);
        BT_setGoodCommand();
      }
      else if (btRxBuffFullResponse[responseLen - 2U] == '\r'
          && btRxBuffFullResponse[responseLen - 1U] == '\n')
      {
        if (isBtDeviceRn41orRN42())
        {
          BT_setWaitForReturnNewLine(0);
          BT_setGoodCommand();
        }
        else
        {
          /* Wait for "CMD> " */
          setDmaWaitingForResponse(RN4X_CMD_LEN);
          return 0;
        }
      }
      else
      {
        /* Wait for "\r\n" */
        setDmaWaitingForResponse(2U);
        return 0;
      }
    }
    else if (bt_waitForInitialBoot)
    {
      if (isBtDeviceRn4678())
      {
        expectedlen = BT_STAT_STR_LEN_RN4678_REBOOT;
      }
      else
      {
        expectedlen = BT_STAT_STR_LEN_RN42_REBOOT;
      }
      memset(btRxBuffPtr, 0, expectedlen);
      BT_setWaitForInitialBoot(0);
      BT_setGoodCommand();
    }
    else if (bt_waitForMacAddress)
    {
      ShimBt_macIdSetFromStr(btRxBuffPtr);

      expectedlen = 14U;
      if (isBtDeviceRn4678())
      {
        expectedlen += RN4X_CMD_LEN; /* Allow for "CMD> " */
      }
      memset(btRxBuffPtr, 0, expectedlen);
      BT_setWaitForMacAddress(0);
      BT_setGoodCommand();
    }
    else if (bt_waitForVersion)
    {
      uint8_t btVerRemainingChars = 0;
      uint8_t btOffset
          = ShimUtil_strlen_v(btRxBuffFullResponse, sizeof(btRxBuffFullResponse));
      ShimUtil_memcpy_v(btRxBuffFullResponse + btOffset, btRxBuffPtr,
          strlen((char *) btRxBuffPtr));
      memset(btRxBuffPtr, 0, strlen((char *) btRxBuffPtr));

      uint8_t btVerLen
          = ShimUtil_strlen_v(btRxBuffFullResponse, sizeof(btRxBuffFullResponse));
      enum BT_FIRMWARE_VERSION btFwVerNew = BT_FW_VER_UNKNOWN;

      /* RN41 or RN42 */
      if (btRxBuffFullResponse[0U] == 'V')
      {
        /* RN41_VERSION_RESPONSE_V4_77 or RN42_VERSION_RESPONSE_V4_77 */
        if (btRxBuffFullResponse[4U] == '4' && btRxBuffFullResponse[5U] == '.')
        {
          if (btRxBuffFullResponse[9U] == 'R' && btRxBuffFullResponse[10U] == 'N')
          {
            btVerRemainingChars = RN42_VERSION_RESPONSE_LEN_V4_77;
            btFwVerNew = RN42_V4_77;
          }
          else
          {
            btVerRemainingChars = RN41_VERSION_RESPONSE_LEN_V4_77;
            btFwVerNew = RN41_V4_77;
          }
        }
        /* RN42_VERSION_RESPONSE_V6_15 */
        else if (btRxBuffFullResponse[4U] == '6' && btRxBuffFullResponse[5U] == '.'
            && btRxBuffFullResponse[6U] == '1' && btRxBuffFullResponse[7U] == '5')
        {
          btVerRemainingChars = RN42_VERSION_RESPONSE_LEN_V6_15;
          btFwVerNew = RN42_V6_15;
        }
        /* V6.30 not supported */
        else if (btRxBuffFullResponse[4U] == '6' && btRxBuffFullResponse[5U] == '.'
            && btRxBuffFullResponse[6U] == '3' && btRxBuffFullResponse[7U] == '0')
        {
          triggerShimmerErrorState();
        }
      }
      /* RN4678 */
      else if (btRxBuffFullResponse[0U] == 'R')
      {
        /* RN4678_VERSION_RESPONSE_V1_00_5 */
        if (btRxBuffFullResponse[10U] == '0' && btRxBuffFullResponse[11U] == '0')
        {
          btVerRemainingChars = RN4678_VERSION_LEN_V1_00_5;
          btFwVerNew = RN4678_V1_00_5;
        }
        /* RN4678_VERSION_RESPONSE_V1_11_0 */
        else if (btRxBuffFullResponse[10U] == '1' && btRxBuffFullResponse[11U] == '1')
        {
          btVerRemainingChars = RN4678_VERSION_LEN_V1_11_0;
          btFwVerNew = RN4678_V1_11_0;
        }
        /* RN4678_VERSION_RESPONSE_V1_13_5 */
        else if (btRxBuffFullResponse[10U] == '1' && btRxBuffFullResponse[11U] == '3')
        {
          btVerRemainingChars = RN4678_VERSION_LEN_V1_13_5;
          btFwVerNew = RN4678_V1_13_5;
        }
        /* RN4678_VERSION_RESPONSE_V1_22_0 */
        else if (btRxBuffFullResponse[10U] == '2' && btRxBuffFullResponse[11U] == '2')
        {
          btVerRemainingChars = RN4678_VERSION_LEN_V1_22_0;
          btFwVerNew = RN4678_V1_22_0;
        }
        /* RN4678_VERSION_RESPONSE_V1_23_0 */
        else if (btRxBuffFullResponse[10U] == '2' && btRxBuffFullResponse[11U] == '3')
        {
          btVerRemainingChars = RN4678_VERSION_LEN_V1_23_0;
          btFwVerNew = RN4678_V1_23_0;
        }
        /* RN4678_VERSION_RESPONSE_V1_24_0 */
        else if (btRxBuffFullResponse[10U] == '2' && btRxBuffFullResponse[11U] == '4')
        {
          btVerRemainingChars = RN4678_VERSION_LEN_V1_24_0;
          btFwVerNew = RN4678_V1_24_0;
        }
      }
      else
      {
        /* Unkown BT module - bail */
        btVerRemainingChars = btVerLen;
      }

      btVerRemainingChars -= btVerLen;

      if (btVerRemainingChars)
      {
        setDmaWaitingForResponse(btVerRemainingChars);
        return 0;
      }
      else
      {
        setBtFwVersion(btFwVerNew);

        /* When storing the BT version, ignore "CMD>" that appears at the end for the RN4678 */
        uint8_t btVerLen
            = ShimUtil_strlen_v(btRxBuffFullResponse, sizeof(btRxBuffFullResponse));
        uint8_t btVerIdx;
        //+3 here to make sure we don't go past the end of the array
        for (btVerIdx = 0; btVerIdx + 3 < btVerLen; btVerIdx++)
        {
          if ((btRxBuffFullResponse[btVerIdx] == 'C')
              && (btRxBuffFullResponse[btVerIdx + 1] == 'M')
              && (btRxBuffFullResponse[btVerIdx + 2] == 'D')
              && (btRxBuffFullResponse[btVerIdx + 3] == '>'))
          {
            btVerLen = btVerIdx;
            break;
          }
        }
        ShimUtil_memcpy_vv(btVerStrResponse, btRxBuffFullResponse, btVerLen);

        ShimUtil_memset_v(btRxBuffFullResponse, 0, strlen((char *) btRxBuffFullResponse));
        BT_setWaitForVersion(0);
        BT_setGoodCommand();
      }
    }
    else
    {
#endif
      if (waitingForArgs)
      {
        if ((!waitingForArgsLength) && (waitingForArgs == 3)
            && (gAction == SET_INFOMEM_COMMAND || gAction == SET_CALIB_DUMP_COMMAND
                || gAction == SET_DAUGHTER_CARD_MEM_COMMAND || gAction == SET_EXG_REGS_COMMAND))
        {
          args[0] = btRxBuffPtr[0];
          args[1] = btRxBuffPtr[1];
          args[2] = btRxBuffPtr[2];
          if (gAction == SET_EXG_REGS_COMMAND)
          {
            waitingForArgsLength = args[2];
          }
          else
          {
            waitingForArgsLength = args[0];
          }
          /* Only return while payload is still expected. A zero length has to
           * fall through to be dispatched, as in the groups below: arming for
           * zero bytes would leave the parser waiting for a payload that never
           * comes, and the command would get no response at all. */
          if (waitingForArgsLength)
          {
            ShimBt_armArgsPayload();
            return 0;
          }
        }
        else if ((!waitingForArgsLength) && (waitingForArgs == 2)
            && (gAction == SET_DAUGHTER_CARD_ID_COMMAND))
        {
          args[0] = btRxBuffPtr[0];
          args[1] = btRxBuffPtr[1];
          if (args[0])
          {
            waitingForArgsLength = args[0];
            ShimBt_armArgsPayload();
            /* Only return while more payload is still expected. A zero length
             * has to fall through to be dispatched, as in the name/expId
             * group below, or the parser stops without dispatching anything. */
            return 0;
          }
        }
        else if ((!waitingForArgsLength) && (waitingForArgs == 1)
            && (gAction == SET_CENTER_COMMAND || gAction == SET_CONFIGTIME_COMMAND
                || gAction == SET_EXPID_COMMAND || gAction == SET_SHIMMERNAME_COMMAND))
        {
          args[0] = btRxBuffPtr[0];
          if (args[0])
          {
            waitingForArgsLength = args[0];
            ShimBt_armArgsPayload();
            return 0;
          }
        }
#if defined(SHIMMER3R)
        /* SD file-transfer commands carry a trailing path string whose
         * length sits in the last fixed argument byte. A zero or oversized
         * length is not armed for; the command proceeds with what was
         * received and the handler reports bad-args in the response. */
        else if ((!waitingForArgsLength)
            && ((waitingForArgs == 1 && (gAction == SD_FILE_STAT_COMMAND || gAction == SD_DELETE_COMMAND))
                || (waitingForArgs == 4 && gAction == SD_LIST_DIR_COMMAND)
                || (waitingForArgs == 11 && gAction == SD_FILE_READ_COMMAND)))
        {
          uint8_t pathLen;
          memcpy((uint8_t *) &args[0], btRxBuffPtr, waitingForArgs);
          pathLen = args[waitingForArgs - 1U];
          if (pathLen && pathLen <= (MAX_COMMAND_ARG_SIZE - waitingForArgs))
          {
            waitingForArgsLength = pathLen;
            setDmaWaitingForResponse(waitingForArgsLength);
            return 0;
          }
        }
#endif

#if defined(SHIMMER3)
        else if (gAction == RN4678_STATUS_STRING_SEPARATOR)
        {
          return RN4678_parseStatusString((uint8_t *) &waitingForArgs, btRxBuffPtr);
        }
#endif

        else if (gAction == ACK_COMMAND_PROCESSED)
        {
          /* If waiting for command byte */
          if (!waitingForArgsLength)
          {
            /* Save command byte */
            args[0] = btRxBuffPtr[0];

            if (btRxBuffPtr[0] == SD_SYNC_RESPONSE)
            {
              /* Wait for flag to be received */
              waitingForArgsLength = 1U;
              setDmaWaitingForResponse(waitingForArgsLength);
              return 0;
            }
          }
        }

        if (waitingForArgsLength)
        {
          /* Clamp so a host-supplied length can never overrun args[]. The
           * in-band length byte (args[0], or args[2] for SET_EXG_REGS) is
           * deliberately left untouched: for the commands whose copy capacity
           * equals their own validation limit (SET_INFOMEM, SET_CALIB_DUMP,
           * SET_DAUGHTER_CARD_MEM all cap at 128) rewriting it to the clamped
           * value would turn a malformed oversized request into an accepted
           * partial write of config/calibration/EEPROM. Flag the truncation
           * instead and NACK the command in ShimBt_processCmd(), so no handler
           * ever sees a length longer than the payload that was copied.
           * ShimBt_armArgsPayload() received only the part that fits, so that
           * is exactly what is in the buffer now. Once it is copied, the excess
           * that follows is dropped. */
          if (!argsPayloadDropping)
          {
            uint16_t argsCopyLen = waitingForArgsLength;
            if ((uint16_t) (waitingForArgs + argsCopyLen) > MAX_COMMAND_ARG_SIZE)
            {
              argsCopyLen = MAX_COMMAND_ARG_SIZE - waitingForArgs;
              argsPayloadTruncated = 1;
            }
            memcpy((uint8_t *) &args[waitingForArgs], btRxBuffPtr, argsCopyLen);
          }
          if (argsPayloadDropLen)
          {
            uint8_t dropNow = (argsPayloadDropLen > MAX_COMMAND_ARG_SIZE) ?
                MAX_COMMAND_ARG_SIZE :
                argsPayloadDropLen;
            argsPayloadDropLen -= dropNow;
            argsPayloadDropping = 1;
            setDmaWaitingForResponse(dropNow);
            return 0;
          }
          argsPayloadDropping = 0;
        }
        else
        {
          memcpy((uint8_t *) &args[0], btRxBuffPtr, waitingForArgs);
        }

        waitingForArgsLength = 0;
        waitingForArgs = 0;
        argsSize = 0;
        setDmaWaitingForResponse(1U);
        return ShimTask_set(TASK_BT_PROCESS_CMD);
      }
      else
      {
        uint8_t data = btRxBuffPtr[0];
        uint8_t wakeupMcu = 0;

        switch (data)
        {
          case DUMMY_COMMAND:
            /* No action needed, line up the DMA to wait for the next cmd */
            setDmaWaitingForResponse(1U);
            break;
          case INQUIRY_COMMAND:
          case TEST_CONNECTION_COMMAND:
          case GET_SAMPLING_RATE_COMMAND:
          case TOGGLE_LED_COMMAND:
          case START_STREAMING_COMMAND:
          case GET_STATUS_COMMAND:
          case GET_VBATT_COMMAND:
          case GET_TRIAL_CONFIG_COMMAND:
          case START_SDBT_COMMAND:
          case GET_CONFIG_SETUP_BYTES_COMMAND:
          case STOP_STREAMING_COMMAND:
          case STOP_SDBT_COMMAND:
          case START_LOGGING_COMMAND:
          case STOP_LOGGING_COMMAND:
          case GET_LN_ACCEL_CALIBRATION_COMMAND:
          case GET_GYRO_CALIBRATION_COMMAND:
          case GET_MAG_CALIBRATION_COMMAND:
          case GET_WR_ACCEL_CALIBRATION_COMMAND:
          case GET_GSR_RANGE_COMMAND:
          case GET_ALL_CALIBRATION_COMMAND:
          case DEPRECATED_GET_DEVICE_VERSION_COMMAND:
          case GET_DEVICE_VERSION_COMMAND:
          case GET_FW_VERSION_COMMAND:
          case GET_CHARGE_STATUS_LED_COMMAND:
          case GET_BUFFER_SIZE_COMMAND:
          case GET_UNIQUE_SERIAL_COMMAND:
          case GET_WR_ACCEL_RANGE_COMMAND:
          case GET_MAG_GAIN_COMMAND:
          case GET_MAG_SAMPLING_RATE_COMMAND:
          case GET_WR_ACCEL_SAMPLING_RATE_COMMAND:
          case GET_WR_ACCEL_LPMODE_COMMAND:
          case GET_WR_ACCEL_HRMODE_COMMAND:
          case GET_GYRO_RANGE_COMMAND:
          case GET_BMP180_CALIBRATION_COEFFICIENTS_COMMAND:
          case GET_BMP280_CALIBRATION_COEFFICIENTS_COMMAND:
          case GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND:
          case GET_GYRO_SAMPLING_RATE_COMMAND:
          case GET_ALT_ACCEL_RANGE_COMMAND:
          case GET_PRESSURE_OVERSAMPLING_RATIO_COMMAND:
          case GET_INTERNAL_EXP_POWER_ENABLE_COMMAND:
          case RESET_TO_DEFAULT_CONFIGURATION_COMMAND:
          case RESET_CALIBRATION_VALUE_COMMAND:
          case GET_MPU9150_MAG_SENS_ADJ_VALS_COMMAND:
          case GET_BT_COMMS_BAUD_RATE:
          case GET_CENTER_COMMAND:
          case GET_SHIMMERNAME_COMMAND:
          case GET_EXPID_COMMAND:
          case GET_MYID_COMMAND:
          case GET_NSHIMMER_COMMAND:
          case GET_CONFIGTIME_COMMAND:
          case GET_DIR_COMMAND:
          case GET_DERIVED_CHANNEL_BYTES:
          case GET_RWC_COMMAND:
          case UPD_SDLOG_CFG_COMMAND:
          case UPD_CALIB_DUMP_COMMAND:
            //case UPD_FLASH_COMMAND:
          case GET_BT_VERSION_STR_COMMAND:
          case GET_ALT_ACCEL_CALIBRATION_COMMAND:
          case GET_ALT_ACCEL_SAMPLING_RATE_COMMAND:
          case GET_ALT_MAG_CALIBRATION_COMMAND:
          case GET_ALT_MAG_SAMPLING_RATE_COMMAND:
          case GET_EVENT_CHANNEL_STATUS_COMMAND:
          case GET_BT_TX_COUNTERS_COMMAND:
          case RESET_BT_ERROR_COUNTS:
#if defined(SHIMMER3R)
          case GET_AUDIO_STATUS_COMMAND:
          case SD_TRANSFER_ABORT_COMMAND:
          case SD_FREE_SPACE_COMMAND:
#endif
            gAction = data;
            ShimTask_set(TASK_BT_PROCESS_CMD);
            setDmaWaitingForResponse(1U);
            /* Wake-up MCU so that the get command can be processed */
            wakeupMcu = 1U;
            break;
          case SET_WR_ACCEL_RANGE_COMMAND:
          case SET_WR_ACCEL_SAMPLING_RATE_COMMAND:
          case SET_MAG_GAIN_COMMAND:
          case SET_CHARGE_STATUS_LED_COMMAND:
          case SET_MAG_SAMPLING_RATE_COMMAND:
          case SET_WR_ACCEL_LPMODE_COMMAND:
          case SET_WR_ACCEL_HRMODE_COMMAND:
          case SET_GYRO_RANGE_COMMAND:
          case SET_GYRO_SAMPLING_RATE_COMMAND:
          case SET_ALT_ACCEL_RANGE_COMMAND:
          case SET_PRESSURE_OVERSAMPLING_RATIO_COMMAND:
          case SET_INTERNAL_EXP_POWER_ENABLE_COMMAND:
          case SET_GSR_RANGE_COMMAND:
          case SET_BT_COMMS_BAUD_RATE:
          case SET_CENTER_COMMAND:
          case SET_SHIMMERNAME_COMMAND:
          case SET_EXPID_COMMAND:
          case SET_MYID_COMMAND:
          case SET_NSHIMMER_COMMAND:
          case SET_CONFIGTIME_COMMAND:
          case SET_CRC_COMMAND:
          case SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE:
          case SET_DATA_RATE_TEST:
          case SET_FACTORY_TEST:
          case SET_ALT_ACCEL_SAMPLING_RATE_COMMAND:
          case SET_ALT_MAG_SAMPLING_RATE_COMMAND:
#if defined(SHIMMER3R)
          case SD_FILE_STAT_COMMAND:
          case SD_DELETE_COMMAND:
#endif
            gAction = data;
            waitingForArgs = 1U;
            break;
          case SET_SAMPLING_RATE_COMMAND:
          case GET_DAUGHTER_CARD_ID_COMMAND:
          case SET_DAUGHTER_CARD_ID_COMMAND:
          case SET_FEATURE:
            gAction = data;
            waitingForArgs = 2U;
            break;
          case SET_SENSORS_COMMAND:
          case GET_EXG_REGS_COMMAND:
          case SET_EXG_REGS_COMMAND:
          case GET_DAUGHTER_CARD_MEM_COMMAND:
          case SET_DAUGHTER_CARD_MEM_COMMAND:
          case SET_TRIAL_CONFIG_COMMAND:
          case GET_INFOMEM_COMMAND:
          case SET_INFOMEM_COMMAND:
          case GET_CALIB_DUMP_COMMAND:
          case SET_CALIB_DUMP_COMMAND:
            gAction = data;
            waitingForArgs = 3U;
            break;
          case SET_CONFIG_SETUP_BYTES_COMMAND:
#if defined(SHIMMER3R)
          case SD_LIST_DIR_COMMAND:
#endif
            gAction = data;
            waitingForArgs = 4U;
            break;
#if defined(SHIMMER3R)
          case SD_FILE_READ_COMMAND:
            gAction = data;
            /* offset u32, windowLen u32, blockPayloadLen u16, pathLen u8 */
            waitingForArgs = 11U;
            break;
#endif
#if defined(SHIMMER3R) && defined(FWU_LAYOUT)
          /* Firmware update (DEV-1178): every command has a fixed length, its
           * CRC-16 included, so no byte from the host decides how many are
           * read (FwUpdate/BT_OTA/) */
          case FWU_GET_CAPABILITY_COMMAND:
          case FWU_START_COMMAND:
          case FWU_DATA_COMMAND:
          case FWU_END_COMMAND:
          case FWU_ABORT_COMMAND:
          case FWU_GET_STATUS_COMMAND:
            gAction = data;
            waitingForArgs = ShimFwuBt_argsLen(data);
            break;
#endif
          case SET_RWC_COMMAND:
          case SET_DERIVED_CHANNEL_BYTES:
            gAction = data;
            waitingForArgs = 8U;
            break;
          case SET_LN_ACCEL_CALIBRATION_COMMAND:
          case SET_GYRO_CALIBRATION_COMMAND:
          case SET_MAG_CALIBRATION_COMMAND:
          case SET_WR_ACCEL_CALIBRATION_COMMAND:
          case SET_ALT_ACCEL_CALIBRATION_COMMAND:
          case SET_ALT_MAG_CALIBRATION_COMMAND:
            gAction = data;
            waitingForArgs = SC_DATA_LEN_STD_IMU_CALIB;
            break;
#if defined(SHIMMER3)
          case RN4678_STATUS_STRING_SEPARATOR:
            RN4678_startOfNewStatusString();
            gAction = data;
            /* Minus 1 because we've already received 1 x RN4678_STATUS_STRING_SEPARATOR */
            waitingForArgs = BT_STAT_STR_LEN_SMALLEST - 1U;
            break;
#endif
          case ACK_COMMAND_PROCESSED:
            /* Wait for command byte */
            gAction = data;
            waitingForArgs = 1U;
            break;
          case SET_SD_SYNC_COMMAND:
            /* Store local time as early as possible after sync bytes have been received */
            ShimSdSync_saveLocalTime();

            gAction = data;
            waitingForArgs = SYNC_PACKET_PAYLOAD_SIZE + BT_SD_SYNC_CRC_MODE;
            break;
          default:
            setDmaWaitingForResponse(1U);
            break;
        }

        if (waitingForArgs)
        {
          setDmaWaitingForResponse(waitingForArgs);
        }

        return wakeupMcu;
      }
#if defined(SHIMMER3)
    }
  }
  else
  {
    uint8_t len = strlen((char *) btRxExp);
    if (!memcmp(btRxBuffPtr, btRxExp, len))
    {
      memset(btRxBuffPtr, 0, len);
      BT_setGoodCommand();
    }
    else
    {
      _NOP(); //bad command trap: reaching here = serious BT problem
    }
  }

  /* A reply above that completed a set-up or connect step has queued the next
   * step (TASK_BT_CMD_STEP) rather than running it here (DEV-1486). In this
   * interrupt the step armed the DMA for its own reply on a stopped channel
   * (disabled on entry above), and only then did the line below run. Keep that
   * order: leave the DMA off, with CTS holding the module, until the step
   * runs. Arming it here for one status-string byte would start the channel
   * first, for one byte, and the step's arm would then only rewrite DMA2SZ of
   * a running channel. Wake the main loop for the step. */
  if (ShimTask_getList() & TASK_BT_CMD_STEP)
  {
    return 1U;
  }

  setDmaWaitingForResponseIfStatusStrEnabled();
#endif
  return 0;
}

uint8_t ShimBt_isWaitingForArgs(void)
{
  return waitingForArgs;
}

uint8_t ShimBt_getBtVerStrLen(void)
{
  return strlen(btVerStrResponse);
}

char *ShimBt_getBtVerStrPtr(void)
{
  return &btVerStrResponse[0];
}

void ShimBt_processCmd(void)
{
  gConfigBytes *storedConfigPtr = ShimConfig_getStoredConfig();

  uint8_t update_sdconfig = 0, update_calib_dump_file = 0;
  uint8_t fullSyncResp[SYNC_PACKET_MAX_SIZE] = { 0 };
  uint8_t sensorCalibId;

  /* gAction always names the latest command byte, and waitingForArgs stays
   * non-zero from that byte until the command's last argument or payload
   * byte is in - including any drop of an oversized payload (see
   * ShimBt_armArgsPayload). Both places that set TASK_BT_PROCESS_CMD do so
   * with it at 0. A run that finds it non-zero is therefore one left over
   * from an earlier command, and it would process the new, incomplete one:
   * with stale argument bytes, or, for an oversized payload, by NACKing it and
   * clearing the flag the command's own run needs. That run comes when the
   * command is complete, so do nothing now. */
  if (waitingForArgs)
  {
    return;
  }

  /* Block non-sync related commands if sync is enabled. Equally, block sync commands if sync is disabled. XOR condition will sendNack if only one is true. */
  if (storedConfigPtr->syncEnable ^ ShimBt_isCmdAllowedWhileSdSyncing(gAction))
  {
    sendNack = 1;
  }
  /* Block set commands if sensing */
  else if (shimmerStatus.sensing && ShimBt_isCmdBlockedWhileSensing(gAction))
  {
    sendNack = 1;
  }
  /* Block commands whose payload did not fit in args[] (see the truncation
   * clamp in ShimBt_dmaConversionDone) - the in-band length byte would
   * describe more data than was received */
  else if (argsPayloadTruncated)
  {
    sendNack = 1;
  }
  else
  {
    switch (gAction)
    {
      case INQUIRY_COMMAND:
      case GET_SAMPLING_RATE_COMMAND:
      case GET_WR_ACCEL_RANGE_COMMAND:
      case GET_MAG_GAIN_COMMAND:
      case GET_MAG_SAMPLING_RATE_COMMAND:
      case GET_STATUS_COMMAND:
      case GET_VBATT_COMMAND:
      case GET_TRIAL_CONFIG_COMMAND:
      case GET_CENTER_COMMAND:
      case GET_SHIMMERNAME_COMMAND:
      case GET_EXPID_COMMAND:
      case GET_CONFIGTIME_COMMAND:
      case GET_DIR_COMMAND:
      case GET_NSHIMMER_COMMAND:
      case GET_MYID_COMMAND:
      case GET_WR_ACCEL_SAMPLING_RATE_COMMAND:
      case GET_WR_ACCEL_LPMODE_COMMAND:
      case GET_WR_ACCEL_HRMODE_COMMAND:
      case GET_GYRO_RANGE_COMMAND:
      case GET_BMP180_CALIBRATION_COEFFICIENTS_COMMAND:
      case GET_BMP280_CALIBRATION_COEFFICIENTS_COMMAND:
      case GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND:
      case GET_GYRO_SAMPLING_RATE_COMMAND:
      case GET_ALT_ACCEL_RANGE_COMMAND:
      case GET_PRESSURE_OVERSAMPLING_RATIO_COMMAND:
      case GET_INTERNAL_EXP_POWER_ENABLE_COMMAND:
      case GET_MPU9150_MAG_SENS_ADJ_VALS_COMMAND:
      case GET_CONFIG_SETUP_BYTES_COMMAND:
      case GET_BT_VERSION_STR_COMMAND:
      case GET_GSR_RANGE_COMMAND:

      case DEPRECATED_GET_DEVICE_VERSION_COMMAND:
      case GET_DEVICE_VERSION_COMMAND:

      case GET_FW_VERSION_COMMAND:
      case GET_CHARGE_STATUS_LED_COMMAND:
      case GET_BUFFER_SIZE_COMMAND:
      case GET_UNIQUE_SERIAL_COMMAND:
      case GET_BT_COMMS_BAUD_RATE:
      case GET_DERIVED_CHANNEL_BYTES:
      case GET_RWC_COMMAND:

      case GET_ALL_CALIBRATION_COMMAND:
      case GET_LN_ACCEL_CALIBRATION_COMMAND:
      case GET_GYRO_CALIBRATION_COMMAND:
      case GET_MAG_CALIBRATION_COMMAND:
      case GET_WR_ACCEL_CALIBRATION_COMMAND:
      case GET_ALT_ACCEL_CALIBRATION_COMMAND:
      case GET_ALT_ACCEL_SAMPLING_RATE_COMMAND:
      case GET_ALT_MAG_CALIBRATION_COMMAND:
      case GET_ALT_MAG_SAMPLING_RATE_COMMAND:
      case GET_EVENT_CHANNEL_STATUS_COMMAND:
      case GET_BT_TX_COUNTERS_COMMAND:
#if defined(SHIMMER3R)
      case GET_AUDIO_STATUS_COMMAND:
#endif
      {
        getCmdWaitingResponse = gAction;
        break;
      }
      case TEST_CONNECTION_COMMAND:
      {
        break;
      }
      case TOGGLE_LED_COMMAND:
      {
        shimmerStatus.toggleLedRedCmd ^= 1;
        break;
      }
      case START_STREAMING_COMMAND:
      {
        sensingStateChangeFromBtCmd = 1;
        ShimTask_setStartStreamingIfReady();
        break;
      }
      case START_SDBT_COMMAND:
      {
        /* Refused, not ACKed and dropped, when no log is running and none can
         * start: nothing starts, not even the stream (DEV-1431). Only for a
         * host that opted in with FEATURE_LOG_START_NACK (DEV-1701). */
        if (logStartNack && ShimSens_isLogStartRefused())
        {
          sendNack = 1;
          break;
        }
        sensingStateChangeFromBtCmd = 1;
        ShimTask_setStartStreamingAndLoggingIfReady();
        break;
      }
      case START_LOGGING_COMMAND:
      {
        if (logStartNack && ShimSens_isLogStartRefused())
        {
          sendNack = 1;
          break;
        }
        sensingStateChangeFromBtCmd = 1;
        ShimTask_setStartLoggingIfReady();
        break;
      }
      case SET_CRC_COMMAND:
      {
        ShimBt_setCrcMode((COMMS_CRC_MODE) args[0]);
        break;
      }
      case SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE:
      {
        useAckPrefixForInstreamResponses = args[0];
        break;
      }
      case STOP_STREAMING_COMMAND:
      {
        sensingStateChangeFromBtCmd = 1;
        ShimTask_setStopStreaming();
        break;
      }
      case STOP_SDBT_COMMAND:
      {
        sensingStateChangeFromBtCmd = 1;
        ShimTask_setStopSensing();
        break;
      }
      case STOP_LOGGING_COMMAND:
      {
        sensingStateChangeFromBtCmd = 1;
        ShimTask_setStopLogging();
        break;
      }
      case SET_SENSORS_COMMAND:
      {
        ShimConfig_storedConfigSet((uint8_t *) &args[0], NV_SENSORS0, 3);
        ShimBt_settingChangeCommon(NV_SENSORS0, SDH_SENSORS0, 3);
        break;
      }
#if defined(SHIMMER4_SDK)
      case GET_I2C_BATT_STATUS_COMMAND:
      {
        getCmdWaitingResponse = gAction;
        break;
      }
      case SET_I2C_BATT_STATUS_FREQ_COMMAND:
      {
        temp16 = args[0] + ((uint16_t) args[1] << 8);
        I2C_readBattSetFreq(temp16);
        break;
      }
#endif
      case SET_TRIAL_CONFIG_COMMAND:
      {
        storedConfigPtr->rawBytes[NV_SD_TRIAL_CONFIG0] = args[0];
        storedConfigPtr->rawBytes[NV_SD_TRIAL_CONFIG1] = args[1];
        storedConfigPtr->rawBytes[NV_SD_BT_INTERVAL] = args[2];

        //Save TRIAL_CONFIG0, TRIAL_CONFIG1 and BT_INTERVAL
        ShimBt_settingChangeCommon(NV_SD_TRIAL_CONFIG0, SDH_TRIAL_CONFIG0, 3);
        break;
      }
      case SET_CENTER_COMMAND:
      {
        storedConfigPtr->masterEnable = args[0] & 0x01;
        /* masterEnable is a bit in SD trial config byte 0, not in config setup
         * byte 4. Flushing byte 4 left the new setting in RAM only, so it was
         * lost at the next reboot while the RAM read-back still reported it. */
        ShimBt_settingChangeCommon(NV_SD_TRIAL_CONFIG0, SDH_TRIAL_CONFIG0, 1);
        break;
      }
      case SET_SHIMMERNAME_COMMAND:
      {
        ShimConfig_shimmerNameSet((uint8_t *) &args[1], args[0]);
        InfoMem_write(NV_SD_SHIMMER_NAME, (uint8_t *) &storedConfigPtr->shimmerName[0],
            sizeof(storedConfigPtr->shimmerName));
        update_sdconfig = 1;
        break;
      }
      case SET_EXPID_COMMAND:
      {
        ShimConfig_expIdSet((uint8_t *) &args[1], args[0]);
        InfoMem_write(NV_SD_EXP_ID_NAME, (uint8_t *) &storedConfigPtr->expIdName[0],
            sizeof(storedConfigPtr->expIdName));
        update_sdconfig = 1;
        break;
      }
      case SET_CONFIGTIME_COMMAND:
      {
        ShimConfig_configTimeSetFromStr((uint8_t *) &args[1], args[0]);
        ShimSdHead_sdHeadTextSet(&storedConfigPtr->configTime0, SDH_CONFIG_TIME_0, 4);
        InfoMem_write(NV_SD_CONFIG_TIME, &storedConfigPtr->rawBytes[NV_SD_CONFIG_TIME], 4);
        update_sdconfig = 1;
        break;
      }
      case SET_NSHIMMER_COMMAND:
      {
        storedConfigPtr->numberOfShimmers = args[0];
        ShimBt_settingChangeCommon(NV_SD_NSHIMMER, SDH_NSHIMMER, 1);
        break;
      }
      case SET_MYID_COMMAND:
      {
        storedConfigPtr->myTrialID = args[0];
        ShimBt_settingChangeCommon(NV_SD_MYTRIAL_ID, SDH_MYTRIAL_ID, 1);
        break;
      }
      case SET_WR_ACCEL_RANGE_COMMAND:
      {
        storedConfigPtr->wrAccelRange = args[0] < 4 ? (args[0] & 0x03) : 0;
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE0, SDH_CONFIG_SETUP_BYTE0, 1);
        break;
      }
      case GET_EXG_REGS_COMMAND:
      {
        if (args[0] < 2 && args[1] < 10 && args[2] < 11)
        {
          exgChip = args[0];
          exgStartAddr = args[1];
          exgLength = args[2];
        }
        else
        {
          exgLength = 0;
        }
        getCmdWaitingResponse = gAction;
        break;
      }
      case SET_WR_ACCEL_SAMPLING_RATE_COMMAND:
      {
#if defined(SHIMMER3)
        storedConfigPtr->wrAccelRate
            = (args[0] <= LSM303DLHC_ACCEL_1_344kHz) ? args[0] : LSM303DLHC_ACCEL_100HZ;
#elif defined(SHIMMER3R)
        storedConfigPtr->wrAccelRate
            = (args[0] <= LIS2DW12_XL_ODR_1k6Hz) ? args[0] : LIS2DW12_XL_ODR_100Hz;
#endif
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE0, SDH_CONFIG_SETUP_BYTE0, 1);
        break;
      }
      case SET_MAG_GAIN_COMMAND:
      {
#if defined(SHIMMER3)
        storedConfigPtr->magRange
            = (args[0] <= LSM303DLHC_MAG_8_1G) ? args[0] : LSM303DLHC_MAG_1_3G;
#elif defined(SHIMMER3R)
        storedConfigPtr->altMagRange = (args[0] <= LIS3MDL_16_GAUSS) ? args[0] : LIS3MDL_4_GAUSS;
#endif
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE2, SDH_CONFIG_SETUP_BYTE2, 1);
        break;
      }
      case SET_MAG_SAMPLING_RATE_COMMAND:
      {
        ShimConfig_configByteMagRateSet(args[0]);
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE2, SDH_CONFIG_SETUP_BYTE2, 1);
        break;
      }
      case SET_WR_ACCEL_LPMODE_COMMAND:
      {
        ShimConfig_wrAccelLpModeSet(args[0] == 1 ? 1 : 0);
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE0, SDH_CONFIG_SETUP_BYTE0, 1);
        break;
      }
      case SET_WR_ACCEL_HRMODE_COMMAND:
      {
        storedConfigPtr->wrAccelHrMode = (args[0] == 1) ? 1 : 0;
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE0, SDH_CONFIG_SETUP_BYTE0, 1);
        break;
      }
      case SET_GYRO_RANGE_COMMAND:
      {
        ShimConfig_gyroRangeSet(args[0]);
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE2, SDH_CONFIG_SETUP_BYTE2, 1);
        break;
      }
      case SET_GYRO_SAMPLING_RATE_COMMAND:
      {
        ShimConfig_gyroRateSet(args[0]);
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE1, SDH_CONFIG_SETUP_BYTE1, 1);
        break;
      }
      case SET_ALT_ACCEL_RANGE_COMMAND:
      {
#if defined(SHIMMER3)
        storedConfigPtr->altAccelRange = (args[0] <= ACCEL_16G) ? (args[0] & 0x03) : ACCEL_2G;
#elif defined(SHIMMER3R)
        storedConfigPtr->lnAccelRange
            = (args[0] <= LSM6DSV_16g) ? (args[0] & 0x03) : LSM6DSV_2g;
#endif
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE3, SDH_CONFIG_SETUP_BYTE3, 1);
        break;
      }
      case SET_PRESSURE_OVERSAMPLING_RATIO_COMMAND:
      {
        ShimConfig_configBytePressureOversamplingRatioSet(args[0]);
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE3, SDH_CONFIG_SETUP_BYTE3, 1);
        break;
      }
      case SET_INTERNAL_EXP_POWER_ENABLE_COMMAND:
      {
        storedConfigPtr->expansionBoardPower = (args[0] == 1) ? 1 : 0;
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE3, SDH_CONFIG_SETUP_BYTE3, 1);
        break;
      }
      case SET_CONFIG_SETUP_BYTES_COMMAND:
      {
        ShimConfig_storedConfigSet((uint8_t *) &args[0], NV_CONFIG_SETUP_BYTE0, 4);
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE0, SDH_CONFIG_SETUP_BYTE0, 4);
        break;
      }
      case SET_SAMPLING_RATE_COMMAND:
      {
        /* The value is a clock divider that is later divided by, so a zero
         * would give a divide-by-zero in ShimConfig_getSamplingRateHz() and a
         * zero sampling interval. Reject it instead of storing it - the boot
         * path in ShimConfig_readRam() already treats zero as unconfigured. */
        uint16_t samplingRateTicksNew = *(uint16_t *) args;
        if (samplingRateTicksNew == 0)
        {
          sendNack = 1;
        }
        else
        {
          storedConfigPtr->samplingRateTicks = samplingRateTicksNew;
          //ShimConfig_storedConfigSet(&args[0], NV_SAMPLING_RATE, 2);
          ShimBt_settingChangeCommon(NV_SAMPLING_RATE, SDH_SAMPLE_RATE_0, 2);
        }
        break;
      }
      case GET_CALIB_DUMP_COMMAND:
      {
        //usage:
        //0x9A, length, offsetLsb, offsetMsb
        calibRamLength = args[0];
        calibRamOffset = args[1] + (args[2] << 8);
        /* At most 128 bytes per read, the limit ShimCalib_ramRead() and
         * SET_CALIB_DUMP already apply. The response is built in a buffer
         * sized for that (RESPONSE_PACKET_SIZE is 133 on Shimmer3), so a
         * longer request is NACKed rather than answered. A length within the
         * limit at an offset past the dump is still answered with zeros. */
        if (calibRamLength > 128)
        {
          sendNack = 1;
        }
        else
        {
          getCmdWaitingResponse = gAction;
        }
        break;
      }
      case SET_CALIB_DUMP_COMMAND:
      {
        //usage:
        //0x98, length, offsetLsb, offsetMsb, data[0:127]
        //max length of this command = 132
        calibRamLength = args[0];
        calibRamOffset = args[1] + (args[2] << 8);
        /* ShimCalib_ramWrite() range-checks length and offset itself and
         * returns 0xFF without writing when either is out of range. Report
         * that refusal as a NACK: an ACK would tell the host the calibration
         * dump had been stored when nothing was written. */
        uint8_t calibRamWriteRes
            = ShimCalib_ramWrite((uint8_t *) &args[3], calibRamLength, calibRamOffset);
        if (calibRamWriteRes == 1)
        {
          ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(1);
          update_calib_dump_file = 1;
        }
        else if (calibRamWriteRes == 0xFF)
        {
          sendNack = 1;
        }
        break;
      }
      case UPD_CALIB_DUMP_COMMAND:
      {
        ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(1);
        update_calib_dump_file = 1;
        break;
      }
      case UPD_SDLOG_CFG_COMMAND:
      {
        ShimTask_set(TASK_SDLOG_CFG_UPDATE);
        break;
      }
        //case UPD_FLASH_COMMAND:
        //{
        //  LogAndStream_infomemUpdate();
        //  //ShimmerCalibSyncFromDumpRamAll();
        //  //update_calib_dump_file = 1;
        //  break;
        //}
      case SET_LN_ACCEL_CALIBRATION_COMMAND:
      {
#if defined(SHIMMER3)
        sensorCalibId = SC_SENSOR_ANALOG_ACCEL;
#elif defined(SHIMMER3R)
        sensorCalibId = SC_SENSOR_LSM6DSV_ACCEL;
#endif
        ShimBt_calibrationChangeCommon(NV_LN_ACCEL_CALIBRATION,
            SDH_LN_ACCEL_CALIBRATION, &storedConfigPtr->lnAccelCalib.rawBytes[0],
            (uint8_t *) &args[0], sensorCalibId);
        update_calib_dump_file = 1;
        break;
      }
      case SET_GYRO_CALIBRATION_COMMAND:
      {
#if defined(SHIMMER3)
        sensorCalibId = SC_SENSOR_MPU9X50_ICM20948_GYRO;
#elif defined(SHIMMER3R)
        sensorCalibId = SC_SENSOR_LSM6DSV_GYRO;
#endif
        ShimBt_calibrationChangeCommon(NV_GYRO_CALIBRATION, SDH_GYRO_CALIBRATION,
            &storedConfigPtr->gyroCalib.rawBytes[0], (uint8_t *) &args[0], sensorCalibId);
        update_calib_dump_file = 1;
        break;
      }
      case SET_MAG_CALIBRATION_COMMAND:
      {
#if defined(SHIMMER3)
        sensorCalibId = SC_SENSOR_LSM303_MAG;
#elif defined(SHIMMER3R)
        sensorCalibId = SC_SENSOR_LIS2MDL_MAG;
#endif
        ShimBt_calibrationChangeCommon(NV_MAG_CALIBRATION, SDH_MAG_CALIBRATION,
            &storedConfigPtr->magCalib.rawBytes[0], (uint8_t *) &args[0], sensorCalibId);
        update_calib_dump_file = 1;
        break;
      }
      case SET_WR_ACCEL_CALIBRATION_COMMAND:
      {
#if defined(SHIMMER3)
        sensorCalibId = SC_SENSOR_LSM303_ACCEL;
#elif defined(SHIMMER3R)
        sensorCalibId = SC_SENSOR_LIS2DW12_ACCEL;
#endif
        ShimBt_calibrationChangeCommon(NV_WR_ACCEL_CALIBRATION,
            SDH_WR_ACCEL_CALIBRATION, &storedConfigPtr->wrAccelCalib.rawBytes[0],
            (uint8_t *) &args[0], sensorCalibId);
        update_calib_dump_file = 1;
        break;
      }
      case SET_GSR_RANGE_COMMAND:
      {
        storedConfigPtr->gsrRange = (args[0] <= 4) ? (args[0] & 0x07) : GSR_AUTORANGE;
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE3, SDH_CONFIG_SETUP_BYTE3, 1);
        break;
      }
      case SET_EXG_REGS_COMMAND:
      {
        if (args[0] < 2 && args[1] < 10 && args[2] < 11)
        {
          exgChip = args[0];
          exgStartAddr = args[1];
          exgLength = args[2];

          uint16_t exgConfigOffset = (exgChip == 0) ? NV_EXG_ADS1292R_1_CONFIG1 :
                                                      NV_EXG_ADS1292R_2_CONFIG1;
          uint16_t exgSdHeadOffset = (exgChip == 0) ? SDH_EXG_ADS1292R_1_CONFIG1 :
                                                      SDH_EXG_ADS1292R_2_CONFIG1;

          ShimConfig_storedConfigSet(
              (uint8_t *) &args[3], exgConfigOffset + exgStartAddr, exgLength);

          /* The correction pass every other configuration write runs (the
           * SD configuration file, the dock's and SET_INFOMEM's InfoMem
           * writes, each setting command). For the ExG registers it corrects
           * each chip's CONFIG2 (Configuration/shimmer_exg_regs.h): the
           * reference held at 2.42 V on either chip, since 4.033 V needs a
           * 5 V analog supply that no Shimmer board has (DEV-1692), and on
           * chip 1 bit 3 set where the clock lines are tied
           * (ShimBrd_areADS1292RClockLinesTied), so that chip 2 is clocked.
           * One rule for every route: this command used to apply its own
           * copy of the bit-3 rule. */
          uint16_t exgConfig2Offset = exgConfigOffset + 1;
          uint8_t exgConfig2Written = storedConfigPtr->rawBytes[exgConfig2Offset];
          ShimConfig_checkAndCorrectConfig();

          /* CONFIG2 is register index 1. The writes below only cover the
           * register window the host asked to write, so commit a corrected
           * CONFIG2 on its own when it falls outside that window - otherwise
           * the correction is lost at the next reboot. */
          if (storedConfigPtr->rawBytes[exgConfig2Offset] != exgConfig2Written
              && (exgStartAddr > 1 || (uint16_t) (exgStartAddr + exgLength) <= 1))
          {
            InfoMem_write(exgConfig2Offset,
                &storedConfigPtr->rawBytes[exgConfig2Offset], 1);
            ShimSdHead_sdHeadTextSetByte(exgSdHeadOffset + 1,
                storedConfigPtr->rawBytes[exgConfig2Offset]);
          }

          InfoMem_write(exgConfigOffset + exgStartAddr,
              &storedConfigPtr->rawBytes[exgConfigOffset + exgStartAddr], exgLength);
          /* Mirror the same register window into the SD header. Without the
           * start-address offset a partial write copied the wrong registers
           * and left the requested ones stale in the header. */
          ShimSdHead_sdHeadTextSet(&storedConfigPtr->rawBytes[exgConfigOffset + exgStartAddr],
              exgSdHeadOffset + exgStartAddr, exgLength);

          update_sdconfig = 1;
        }
        break;
      }
      case SET_DATA_RATE_TEST:
      {
        /* Stop test before ACK is sent */
        if (args[0] == 0)
        {
          ShimBt_setDataRateTestState(0);
          ShimBt_clearBtTxBuf(1);
        }
        getCmdWaitingResponse = gAction;
        break;
      }
      case SET_FACTORY_TEST:
      {
        if (args[0] < FACTORY_TEST_COUNT)
        {
          ShimFactoryTest_setup(PRINT_TO_BT_UART, (factory_test_t) args[0]);
          ShimTask_set(TASK_FACTORY_TEST);
        }
        break;
      }
      case RESET_TO_DEFAULT_CONFIGURATION_COMMAND:
      {
        ShimConfig_setDefaultConfig();
        ShimSdHead_config2SdHead();
        update_sdconfig = 1;
        break;
      }
      case RESET_CALIBRATION_VALUE_COMMAND:
      {
        ShimCalib_init();
        ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(1);
        update_calib_dump_file = 1;
        break;
      }
      case GET_DAUGHTER_CARD_ID_COMMAND:
      {
        dcMemLength = args[0];
        dcMemOffset = args[1];
        if ((dcMemLength <= 16) && (dcMemOffset <= 15) && (dcMemLength + dcMemOffset <= 16))
        {
          getCmdWaitingResponse = gAction;
        }
        break;
      }
      case SET_DAUGHTER_CARD_ID_COMMAND:
      {
        dcMemLength = args[0];
        dcMemOffset = args[1];
        if ((dcMemLength <= 16) && (dcMemOffset <= 15) && (dcMemLength + dcMemOffset <= 16))
        {
          eepromWrite(dcMemOffset, dcMemLength, (uint8_t *) &args[2]);
          /* Copy new bytes to active daughter card byte array so it can be read back immediately and verified */
          ShimBrd_setDaugherCardIdMemory(
              (uint8_t) dcMemOffset, (uint8_t *) &args[2], dcMemLength);
        }
        break;
      }
      case GET_DAUGHTER_CARD_MEM_COMMAND:
      {
        dcMemLength = args[0];
        dcMemOffset = args[1] + (args[2] << 8);
        if ((dcMemLength <= 128) && (dcMemOffset <= 2031)
            && (dcMemLength + dcMemOffset <= 2032))
        {
          getCmdWaitingResponse = gAction;
        }
        break;
      }
      case SET_DAUGHTER_CARD_MEM_COMMAND:
      {
        dcMemLength = args[0];
        dcMemOffset = args[1] + (args[2] << 8);
        if (!ShimEeprom_writeDaughterCardMem(dcMemOffset, dcMemLength, (uint8_t *) &args[3]))
        {
          sendNack = 1;
        }
        break;
      }
      case SET_CHARGE_STATUS_LED_COMMAND:
      {
        /* Armed in the argument dispatcher but never implemented - there is no
         * charge-status-LED field in the stored configuration. NACK rather
         * than fall through to default: and ACK an action that never happened.
         * Note GET_CHARGE_STATUS_LED is not the inverse operation - it returns
         * the firmware's computed battery-charge band. */
        sendNack = 1;
        break;
      }
      case SET_BT_COMMS_BAUD_RATE:
      {
        /* Not supported. NACK rather than ACK a no-op: the body below is
         * commented out, so an ACK told the host a baud-rate change had taken
         * effect when nothing changed. InfoMem byte NV_BT_COMMS_BAUD_RATE
         * remains writable through SET_INFOMEM, which is the route to use. */
        sendNack = 1;
        //TODO changing BAUD rate is not going to be supported
        //if (btArgs[0] != storedConfig->btCommsBaudRate)
        //{
        //  if (args[0] <= BAUD_1000000)
        //  {
        //    changeBtBaudRate = args[0];
        //  }
        //  else
        //  {
        //    changeBtBaudRate = DEFAULT_BT_BAUD_RATE;
        //  }
        //}
        break;
      }
      case SET_DERIVED_CHANNEL_BYTES:
      {
        memcpy(&storedConfigPtr->rawBytes[NV_DERIVED_CHANNELS_0], (uint8_t *) &args[0], 3);
        memcpy(&storedConfigPtr->rawBytes[NV_DERIVED_CHANNELS_3], (uint8_t *) &args[3], 5);
        InfoMem_write(NV_DERIVED_CHANNELS_0,
            &storedConfigPtr->rawBytes[NV_DERIVED_CHANNELS_0], 3);
        InfoMem_write(NV_DERIVED_CHANNELS_3,
            &storedConfigPtr->rawBytes[NV_DERIVED_CHANNELS_3], 5);
        ShimSdHead_sdHeadTextSet(&storedConfigPtr->rawBytes[NV_DERIVED_CHANNELS_0],
            SDH_DERIVED_CHANNELS_0, 3);
        ShimSdHead_sdHeadTextSet(&storedConfigPtr->rawBytes[NV_DERIVED_CHANNELS_3],
            SDH_DERIVED_CHANNELS_3, 5);
        update_sdconfig = 1;
        break;
      }
      case GET_INFOMEM_COMMAND:
      {
        infomemLength = args[0];
        infomemOffset = args[1] + (args[2] << 8);
        if ((infomemLength <= 128) && (infomemOffset <= (NV_NUM_RWMEM_BYTES - 1))
            && (infomemLength + infomemOffset <= NV_NUM_RWMEM_BYTES))
        {
          getCmdWaitingResponse = gAction;
        }
        break;
      }
      case SET_INFOMEM_COMMAND:
      {
        infomemLength = args[0];
        infomemOffset = args[1] + (args[2] << 8);
        if ((infomemLength <= 128) && (infomemOffset <= (NV_NUM_RWMEM_BYTES - 1))
            && (infomemLength + infomemOffset <= NV_NUM_RWMEM_BYTES))
        {
          ShimConfig_storedConfigSet((uint8_t *) &args[3], infomemOffset, infomemLength);

          if (infomemOffset == (INFOMEM_SEG_C_ADDR_MSP430 - INFOMEM_OFFSET_MSP430))
          {
            /* Always overwrite MAC ID */
            memcpy(&ShimConfig_getStoredConfig()->macAddr[0],
                ShimBt_macIdBytesPtrGet(), 6);
          }

          ShimConfig_checkAndCorrectConfig();

          /* Save each calibration block this write touched, at any offset, to
           * the calib dump in memory. ShimSdHead_config2SdHead() below copies
           * the dump back over every block, so a block left out here is reset
           * to its old value (DEV-1562). Done before the InfoMem update, which
           * on Shimmer3R stores the dump too. */
          if (ShimCalib_configBytesWriteToCalibDump(infomemOffset, infomemLength, 0))
          {
            update_calib_dump_file = 1;
          }

          LogAndStream_infomemUpdate();
          //InfoMem_write(infomemOffset, &args[3], infomemLength);
          //InfoMem_read(infomemOffset, &storedConfigPtr->rawBytes[infomemOffset], infomemLength);

          ShimSdHead_config2SdHead();
          update_sdconfig = 1;
        }
        else
        {
          /* Out of range. NACK it: a bare return here exited before the
           * ACK/NACK tail below, so the host got no reply at all and could
           * not tell a refused write from a transport fault. */
          sendNack = 1;
        }
        break;
      }
      case SET_RWC_COMMAND:
      {
        /* Applied now, or when sensing stops if it arrived while sensing
         * (DEV-1539): see ShimRtc_setRwc(). ACKed either way. */
        uint64_t rwcTicks;
        memcpy((uint8_t *) &rwcTicks, (uint8_t *) &args[0], 8);
        ShimRtc_setRwc(rwcTicks, 1);
        break;
      }
      case SET_ALT_ACCEL_CALIBRATION_COMMAND:
      {
#if defined(SHIMMER3)
        sensorCalibId = SC_SENSOR_MPU9X50_ICM20948_ACCEL;
#elif defined(SHIMMER3R)
        sensorCalibId = SC_SENSOR_ADXL371_ACCEL;
#endif
        ShimBt_calibrationChangeCommon(NV_ALT_ACCEL_CALIBRATION,
            SDH_ALT_ACCEL_CALIBRATION, &storedConfigPtr->altAccelCalib.rawBytes[0],
            (uint8_t *) &args[0], sensorCalibId);
        update_calib_dump_file = 1;
        break;
      }
      case SET_ALT_MAG_CALIBRATION_COMMAND:
      {
#if defined(SHIMMER3)
        sensorCalibId = SC_SENSOR_MPU9X50_ICM20948_MAG;
#elif defined(SHIMMER3R)
        sensorCalibId = SC_SENSOR_LIS3MDL_MAG;
#endif
        ShimBt_calibrationChangeCommon(NV_ALT_MAG_CALIBRATION,
            SDH_ALT_MAG_CALIBRATION, &storedConfigPtr->altMagCalib.rawBytes[0],
            (uint8_t *) &args[0], sensorCalibId);
        update_calib_dump_file = 1;
        break;
      }
      case SET_ALT_ACCEL_SAMPLING_RATE_COMMAND:
      {
        storedConfigPtr->altAccelRate = args[0] & 0x03;
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE4, SDH_CONFIG_SETUP_BYTE4, 1);
        break;
      }
      case SET_ALT_MAG_SAMPLING_RATE_COMMAND:
      {
        ShimConfig_configByteAltMagRateSet(args[0]);
        ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE5, SDH_CONFIG_SETUP_BYTE5, 1);
        break;
      }
      case SET_SD_SYNC_COMMAND:
      {
        if (shimmerStatus.btInSyncMode && ShimSdSync_isBtSdSyncRunning())
        {
          /* Reassemble full packet so that original RcNodeR10() will work without modificiation */
          fullSyncResp[0] = gAction;
          memcpy(&fullSyncResp[1], (uint8_t *) &args[0],
              SYNC_PACKET_MAX_SIZE - SYNC_PACKET_SIZE_CMD);
          ShimSdSync_syncRespSet(&fullSyncResp[0], SYNC_PACKET_MAX_SIZE);
          ShimTask_set(TASK_RCNODER10);
        }
        else
        {
          sendNack = 1;
        }
        break;
      }
      case RESET_BT_ERROR_COUNTS:
      {
#if defined(SHIMMER3)
        if (ShimEeprom_isPresent())
        {
          ShimEeprom_resetBtErrorCounts();
          ShimEeprom_writeSensorSettingsPage();
        }
        else
        {
          sendNack = 1;
        }
#else
        sendNack = 1;
#endif
        break;
      }
      case SET_FEATURE:
      {
        if (args[0] == FEATURE_NONE)
        {
          /* "No features" means every feature this command can arm, not just
           * the LEDs. A host that armed the reboot and then changed its mind
           * would otherwise still be rebooted at disconnect, with nothing in
           * the protocol to say so - the arm is one-shot and cannot be read
           * back. Disarming through FEATURE_REBOOT_ON_DISCONNECT with a zero
           * value still works; this makes the blanket form work too. */
          ShimBt_setRebootOnDisconnect(0);
          ShimEvt_setBtStream(0);
          ShimBt_setLogStartNack(0);
#if defined(SHIMMER3)
          RN4678_setErrorLedsEnabled(0);
#endif
        }
        else if (args[0] == FEATURE_REBOOT_ON_DISCONNECT)
        {
          ShimBt_setRebootOnDisconnect(args[1]);
        }
        else if (args[0] == FEATURE_EVENT_STREAM)
        {
          ShimEvt_setBtStream(args[1]);
        }
        else if (args[0] == FEATURE_LOG_START_NACK)
        {
          ShimBt_setLogStartNack(args[1]);
        }
#if defined(SHIMMER3)
        else if (args[0] == FEATURE_RN4678_ERROR_LEDS)
        {
          if (isBtDeviceRn4678())
          {
            RN4678_setErrorLedsEnabled(args[1]);
          }
          else
          {
            //ignore command if not supported
          }
        }
#endif
        else
        {
          sendNack = 1;
        }
        break;
      }
#if defined(SHIMMER3R)
      case SD_LIST_DIR_COMMAND:
      {
        ShimSdFileTransfer_stageListDir((uint8_t *) args);
        getCmdWaitingResponse = gAction;
        break;
      }
      case SD_FILE_STAT_COMMAND:
      case SD_DELETE_COMMAND:
      {
        ShimSdFileTransfer_stagePath((uint8_t *) args);
        getCmdWaitingResponse = gAction;
        break;
      }
      case SD_FREE_SPACE_COMMAND:
      {
        getCmdWaitingResponse = gAction;
        break;
      }
      case SD_FILE_READ_COMMAND:
      {
        /* ACKed via the normal response path; the window verdict then
         * arrives asynchronously as SD_FILE_DATA/SD_FILE_STATUS frames */
        ShimSdFileTransfer_startRead((uint8_t *) args);
        break;
      }
      case SD_TRANSFER_ABORT_COMMAND:
      {
        ShimSdFileTransfer_abort(SD_FT_XFER_HOST_ABORT);
        break;
      }
#endif
#if defined(SHIMMER3R) && defined(FWU_LAYOUT)
      case FWU_GET_CAPABILITY_COMMAND:
      case FWU_START_COMMAND:
      case FWU_DATA_COMMAND:
      case FWU_END_COMMAND:
      case FWU_ABORT_COMMAND:
      case FWU_GET_STATUS_COMMAND:
      {
        /* Not on the blocked-while-sensing list: the session refuses start,
         * data and end itself while sensing, and keeps the session */
        ShimFwuBt_processCmd(gAction, (const uint8_t *) args);
        getCmdWaitingResponse = gAction;
        break;
      }
#endif
      case ACK_COMMAND_PROCESSED:
      {
        if (shimmerStatus.btInSyncMode && ShimSdSync_isBtSdSyncRunning())
        {
          /* Slave response received by Master */
          if (args[0] == SD_SYNC_RESPONSE)
          {
            /* SD Sync Center - get's into this case when the center is waiting for a 0x01 or 0xFF from a node */
            ShimSdSync_syncRespSet((uint8_t *) &args[1], 1U);
            ShimTask_set(TASK_RCCENTERR1);
          }
        }
        else
        {
          sendNack = 1;
        }
        break;
      }
      default:
      {
        break;
      }
    }
  }

  argsPayloadTruncated = 0;

  /* Send Response back for all commands except when FW has received an ACK */
  /* ACK is sent back as part of SD_SYNC_RESPONSE so no need to send it here */
  if (!(gAction == ACK_COMMAND_PROCESSED || gAction == SET_SD_SYNC_COMMAND) || sendNack)
  {
    if (sendNack == 0)
    {
      /* Send ACK back for all commands except when FW is sending a NACK */
      sendAck = 1;
    }
    ShimTask_set(TASK_BT_RESPOND);
  }

  if (update_sdconfig)
  {
    ShimConfig_setFlagWriteCfgToSd(1, 1);
  }
  if (update_calib_dump_file)
  {
    ShimBt_updateCalibDumpFile();
  }
}

void ShimBt_settingChangeCommon(uint16_t configByteIdx, uint16_t sdHeaderIdx, uint16_t len)
{
  gConfigBytes *storedConfig = ShimConfig_getStoredConfig();

  ShimConfig_checkAndCorrectConfig();
  ShimConfig_setFlagWriteCfgToSd(1, 0);

  InfoMem_write(configByteIdx, &storedConfig->rawBytes[configByteIdx], len);
  ShimSdHead_sdHeadTextSet(&storedConfig->rawBytes[configByteIdx], sdHeaderIdx, len);
}

void ShimBt_calibrationChangeCommon(uint16_t configByteIdx,
    uint16_t sdHeaderIdx,
    uint8_t *configBytePtr,
    uint8_t *newCalibPtr,
    uint8_t sensorCalibId)
{
  memcpy(configBytePtr, newCalibPtr, SC_DATA_LEN_STD_IMU_CALIB);
  InfoMem_write(configByteIdx, configBytePtr, SC_DATA_LEN_STD_IMU_CALIB);

  ShimSdHead_sdHeadTextSet(configBytePtr, sdHeaderIdx, SC_DATA_LEN_STD_IMU_CALIB);

  ShimCalib_configBytesToCalibDump(sensorCalibId, 0);
}

void ShimBt_updateCalibDumpFile(void)
{
  if (LogAndStream_checkSdInSlot() && !shimmerStatus.sdBadFile)
  {
    if (!shimmerStatus.docked)
    {
      /* The card may be off here: a Shimmer3R's SD file transfer switches it
       * off on a BT disconnect if it was the one that switched it on, and it
       * stays off until something powers it. Writing to it as it is stalls in
       * the card driver for minutes, with Bluetooth unanswered (DEV-1742).
       * ShimCalib_ram2File() holds the card, which powers it (DEV-1746). */
      ShimCalib_ram2File();
    }
    else
    {
      ShimConfig_setRamCalibFlag(1);
    }
  }
}

uint8_t ShimBt_replySingleSensorCalibCmd(uint8_t cmdWaitingResponse, uint8_t *resPacketPtr)
{
  sc_t sc1;
  gConfigBytes *storedConfig = ShimConfig_getStoredConfig();

  if (cmdWaitingResponse == GET_LN_ACCEL_CALIBRATION_COMMAND)
  {
#if defined(SHIMMER3)
    sc1.id = SC_SENSOR_ANALOG_ACCEL;
    sc1.range = SC_SENSOR_RANGE_ANALOG_ACCEL;
#elif defined(SHIMMER3R)
    sc1.id = SC_SENSOR_LSM6DSV_ACCEL;
    sc1.range = storedConfig->lnAccelRange;
#endif
  }
  else if (cmdWaitingResponse == GET_GYRO_CALIBRATION_COMMAND)
  {
#if defined(SHIMMER3)
    sc1.id = SC_SENSOR_MPU9X50_ICM20948_GYRO;
#elif defined(SHIMMER3R)
    sc1.id = SC_SENSOR_LSM6DSV_GYRO;
#endif
    sc1.range = ShimConfig_gyroRangeGet();
  }
  else if (cmdWaitingResponse == GET_MAG_CALIBRATION_COMMAND)
  {
#if defined(SHIMMER3)
    sc1.id = SC_SENSOR_LSM303_MAG;
    sc1.range = storedConfig->magRange;
#elif defined(SHIMMER3R)
    sc1.id = SC_SENSOR_LIS2MDL_MAG;
    sc1.range = SC_SENSOR_RANGE_LIS2MDL_RANGE;
#endif
  }
  else if (cmdWaitingResponse == GET_WR_ACCEL_CALIBRATION_COMMAND)
  {
#if defined(SHIMMER3)
    sc1.id = SC_SENSOR_LSM303_ACCEL;
#elif defined(SHIMMER3R)
    sc1.id = SC_SENSOR_LIS2DW12_ACCEL;
#endif
    sc1.range = storedConfig->wrAccelRange;
  }
  else if (cmdWaitingResponse == GET_ALT_ACCEL_CALIBRATION_COMMAND)
  {
#if defined(SHIMMER3)
    sc1.id = SC_SENSOR_MPU9X50_ICM20948_ACCEL;
    sc1.range = storedConfig->altAccelRange;
#elif defined(SHIMMER3R)
    sc1.id = SC_SENSOR_ADXL371_ACCEL;
    sc1.range = SC_SENSOR_RANGE_ADXL371_RANGE;
#endif
  }
  else if (cmdWaitingResponse == GET_ALT_MAG_CALIBRATION_COMMAND)
  {
#if defined(SHIMMER3)
    sc1.id = SC_SENSOR_MPU9X50_ICM20948_MAG;
    sc1.range = 0;
#elif defined(SHIMMER3R)
    sc1.id = SC_SENSOR_LIS3MDL_MAG;
    sc1.range = storedConfig->altMagRange;
#endif
  }
  else
  {
    return 0;
  }

  sc1.data_len = SC_DATA_LEN_STD_IMU_CALIB;
  ShimCalib_singleSensorRead(&sc1);

  memcpy(resPacketPtr, sc1.data.raw, sc1.data_len);
  return sc1.data_len;
}

void ShimBt_sendRsp(void)
{
  uint16_t packet_length = 0;
  //STATTypeDef * stat = GetStatus();
  uint8_t resPacket[RESPONSE_PACKET_SIZE + 2]; //+2 for CRC
  packet_length = 0;

  uint8_t *fileNamePtr;
  uint8_t bmpCalibByteLen;
  uint8_t btVerStrLen;

  gConfigBytes *storedConfig = ShimConfig_getStoredConfig();

  if (shimmerStatus.btConnected)
  {
    if (sendAck)
    {
      *(resPacket + packet_length++) = ACK_COMMAND_PROCESSED;
      sendAck = 0;
    }
    if (sendNack)
    {
      *(resPacket + packet_length++) = NACK_COMMAND_PROCESSED;
      sendNack = 0;
    }

    switch (getCmdWaitingResponse)
    {
      case 0:
      {
        break;
      }
      case INQUIRY_COMMAND:
      {
        /* Channel order/packet structure need to be assembled before sending
         * the inquiry response so that the information is correct.
         *
         * Not while sensing (DEV-1363). The running session's layout was
         * built when it started, and it is what the stream and the log carry
         * until sensing stops; Bluetooth refuses configuration writes while
         * sensing (ShimBt_isCmdBlockedWhileSensing). Rebuilding it here races
         * the gather. On Shimmer3R the gather runs in the RTC interrupt, and
         * the rebuild zeroes each bus's channel count before restoring it,
         * and clears i2c1Sens. A gather that starts in that window skips a
         * bus, and a magnetometer read in flight has its completion dropped
         * as stale. Either way the gather never completes, and the packet
         * ring's fail-safe releases it 100 ms later, losing every sample in
         * between. A host that connects to a unit that is already logging
         * sends exactly this inquiry. */
        if (!shimmerStatus.sensing)
        {
          ShimSens_configureChannels();
        }

        *(resPacket + packet_length++) = INQUIRY_RESPONSE;
        *(uint16_t *) (resPacket + packet_length) = storedConfig->samplingRateTicks; //ADC sampling rate
        packet_length += 2;

        *(resPacket + packet_length++) = storedConfig->rawBytes[NV_CONFIG_SETUP_BYTE0];
        *(resPacket + packet_length++) = storedConfig->rawBytes[NV_CONFIG_SETUP_BYTE1];
        *(resPacket + packet_length++) = storedConfig->rawBytes[NV_CONFIG_SETUP_BYTE2];
        *(resPacket + packet_length++) = storedConfig->rawBytes[NV_CONFIG_SETUP_BYTE3];
#if defined(SHIMMER3R)
        *(resPacket + packet_length++) = storedConfig->rawBytes[NV_CONFIG_SETUP_BYTE4];
        *(resPacket + packet_length++) = storedConfig->rawBytes[NV_CONFIG_SETUP_BYTE5];
        *(resPacket + packet_length++) = storedConfig->rawBytes[NV_CONFIG_SETUP_BYTE6];
#endif

        uint8_t numberOfChannels = ShimSens_getNumEnabledChannels();

        *(resPacket + packet_length++) = numberOfChannels; //number of data channels
        *(resPacket + packet_length++) = storedConfig->bufferSize; //buffer size
        memcpy((resPacket + packet_length), sensing.cc, numberOfChannels);
        packet_length += numberOfChannels;
        break;
      }
      case GET_SAMPLING_RATE_COMMAND:
      {
        *(resPacket + packet_length++) = SAMPLING_RATE_RESPONSE;
        *(uint16_t *) (resPacket + packet_length) = storedConfig->samplingRateTicks; //ADC sampling rate
        packet_length += 2;
        break;
      }
      case GET_WR_ACCEL_RANGE_COMMAND:
      {
        *(resPacket + packet_length++) = WR_ACCEL_RANGE_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->wrAccelRange;
        break;
      }
      case GET_MAG_GAIN_COMMAND:
      {
        *(resPacket + packet_length++) = MAG_GAIN_RESPONSE;
#if defined(SHIMMER3)
        *(resPacket + packet_length++) = storedConfig->magRange;
#else
        *(resPacket + packet_length++) = storedConfig->altMagRange;
#endif
        break;
      }
      case GET_MAG_SAMPLING_RATE_COMMAND:
      {
        *(resPacket + packet_length++) = MAG_SAMPLING_RATE_RESPONSE;
        *(resPacket + packet_length++) = ShimConfig_configByteMagRateGet();
        break;
      }
      case GET_STATUS_COMMAND:
      {
        *(resPacket + packet_length++) = INSTREAM_CMD_RESPONSE;
        *(resPacket + packet_length++) = STATUS_RESPONSE;
        packet_length += ShimBt_assembleStatusBytes(&resPacket[packet_length]);
        break;
      }
      case GET_VBATT_COMMAND:
      {
        manageReadBatt(1);
        *(resPacket + packet_length++) = INSTREAM_CMD_RESPONSE;
        *(resPacket + packet_length++) = VBATT_RESPONSE;
        uint8_t i = 0;
        for (i = 0; i < 3; i++)
        {
          resPacket[packet_length] = batteryStatus.battStatusRaw.rawBytes[i];
          packet_length++;
        }
        break;
      }
      case GET_TRIAL_CONFIG_COMMAND:
      {
        *(resPacket + packet_length++) = TRIAL_CONFIG_RESPONSE;
        //2 trial config bytes + 1 interval byte
        ShimConfig_storedConfigGet(&resPacket[packet_length], NV_SD_TRIAL_CONFIG0, 3);
        packet_length += 3;
        break;
      }
      case GET_CENTER_COMMAND:
      {
        *(resPacket + packet_length++) = CENTER_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->masterEnable;
        break;
      }
      case GET_SHIMMERNAME_COMMAND:
      {
        char *shimmerNameTextPtr = ShimConfig_shimmerNameParseToTxtAndPtrGet();
        uint8_t shimmer_name_len = strlen(shimmerNameTextPtr);
        *(resPacket + packet_length++) = SHIMMERNAME_RESPONSE;
        *(resPacket + packet_length++) = shimmer_name_len;
        memcpy((resPacket + packet_length), shimmerNameTextPtr, shimmer_name_len);
        packet_length += shimmer_name_len;
        break;
      }
      case GET_EXPID_COMMAND:
      {
        char *expIdTextPtr = ShimConfig_expIdParseToTxtAndPtrGet();
        uint8_t exp_id_name_len = strlen((char *) expIdTextPtr);
        *(resPacket + packet_length++) = EXPID_RESPONSE;
        *(resPacket + packet_length++) = exp_id_name_len;
        memcpy((resPacket + packet_length), expIdTextPtr, exp_id_name_len);
        packet_length += exp_id_name_len;
        break;
      }
      case GET_CONFIGTIME_COMMAND:
      {
        char *configTimeTextPtr = ShimConfig_configTimeParseToTxtAndPtrGet();
        uint8_t cfgtime_name_len = strlen(configTimeTextPtr);
        *(resPacket + packet_length++) = CONFIGTIME_RESPONSE;
        *(resPacket + packet_length++) = cfgtime_name_len;
        memcpy((resPacket + packet_length), configTimeTextPtr, cfgtime_name_len);
        packet_length += cfgtime_name_len;
        break;
      }
      case GET_DIR_COMMAND:
      {
        fileNamePtr = ShimSdDataFile_fileNamePtrGet();
        uint8_t dir_len = strlen((char *) fileNamePtr) - 3;
        *(resPacket + packet_length++) = INSTREAM_CMD_RESPONSE;
        *(resPacket + packet_length++) = DIR_RESPONSE;
        *(resPacket + packet_length++) = dir_len;
        memcpy((resPacket + packet_length), fileNamePtr, dir_len);
        packet_length += dir_len;
        break;
      }
      case GET_NSHIMMER_COMMAND:
      {
        *(resPacket + packet_length++) = NSHIMMER_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->numberOfShimmers;
        break;
      }
      case GET_MYID_COMMAND:
      {
        *(resPacket + packet_length++) = MYID_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->myTrialID;
        break;
      }
      case GET_WR_ACCEL_SAMPLING_RATE_COMMAND:
      {
        *(resPacket + packet_length++) = WR_ACCEL_SAMPLING_RATE_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->wrAccelRate;
        break;
      }
      case GET_WR_ACCEL_LPMODE_COMMAND:
      {
        *(resPacket + packet_length++) = WR_ACCEL_LPMODE_RESPONSE;
        *(resPacket + packet_length++) = ShimConfig_wrAccelLpModeGet();
        break;
      }
      case GET_WR_ACCEL_HRMODE_COMMAND:
      {
        *(resPacket + packet_length++) = WR_ACCEL_HRMODE_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->wrAccelHrMode;
        break;
      }
      case GET_GYRO_RANGE_COMMAND:
      {
        *(resPacket + packet_length++) = GYRO_RANGE_RESPONSE;
        *(resPacket + packet_length++) = ShimConfig_gyroRangeGet();
        break;
      }
      case GET_BMP180_CALIBRATION_COEFFICIENTS_COMMAND:
      {
#if defined(SHIMMER3)
        *(resPacket + packet_length++) = BMP180_CALIBRATION_COEFFICIENTS_RESPONSE;
        if (isBmp180InUse())
        {
          memcpy(resPacket + packet_length, get_bmp_calib_data_bytes(), BMP180_CALIB_DATA_SIZE);
        }
        else
        {
          //Dummy bytes sent if incorrect calibration bytes requested.
          memset(resPacket + packet_length, 0x01, BMP180_CALIB_DATA_SIZE);
        }
        packet_length += BMP180_CALIB_DATA_SIZE;
#elif defined(SHIMMER3R)
        sendNack = 1;
#endif
        break;
      }
      case GET_BMP280_CALIBRATION_COEFFICIENTS_COMMAND:
      {
#if defined(SHIMMER3)
        *(resPacket + packet_length++) = BMP280_CALIBRATION_COEFFICIENTS_RESPONSE;
        if (isBmp280InUse())
        {
          memcpy(resPacket + packet_length, get_bmp_calib_data_bytes(), BMP280_CALIB_DATA_SIZE);
        }
        else
        {
          //Dummy bytes sent if incorrect calibration bytes requested.
          memset(resPacket + packet_length, 0x01, BMP280_CALIB_DATA_SIZE);
        }
        packet_length += BMP280_CALIB_DATA_SIZE;
#elif defined(SHIMMER3R)
        sendNack = 1;
#endif
        break;
      }
      case GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND:
      {
        bmpCalibByteLen = get_bmp_calib_data_bytes_len();
#if defined(SHIMMER3R)
        /* The BMP581 outputs pre-compensated data so there are no calibration
         * coefficients - respond with just the sensor-ID byte. Sending the ID
         * in-band (rather than a NACK) lets hosts positively identify the
         * fitted sensor: a NACK is ambiguous with older firmware that lacks
         * the command. */
        if (isBmp581InUse())
        {
          bmpCalibByteLen = 0;
        }
#endif
        *(resPacket + packet_length++) = PRESSURE_CALIBRATION_COEFFICIENTS_RESPONSE;
        *(resPacket + packet_length++) = 1U + bmpCalibByteLen;
#if defined(SHIMMER3)
        if (isBmp180InUse())
        {
          *(resPacket + packet_length++) = PRESSURE_SENSOR_BMP180;
        }
        else if (isBmp280InUse())
        {
          *(resPacket + packet_length++) = PRESSURE_SENSOR_BMP280;
        }
        else
        {
          *(resPacket + packet_length++) = PRESSURE_SENSOR_BMP390;
        }
#elif defined(SHIMMER3R)
        *(resPacket + packet_length++)
            = isBmp581InUse() ? PRESSURE_SENSOR_BMP581 : PRESSURE_SENSOR_BMP390;
#endif
        memcpy(resPacket + packet_length, get_bmp_calib_data_bytes(), bmpCalibByteLen);
        packet_length += bmpCalibByteLen;
        break;
      }
      case GET_GYRO_SAMPLING_RATE_COMMAND:
      {
        *(resPacket + packet_length++) = GYRO_SAMPLING_RATE_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->gyroRate;
        break;
      }
      case GET_ALT_ACCEL_RANGE_COMMAND:
      {
#if defined(SHIMMER3)
        *(resPacket + packet_length++) = ALT_ACCEL_RANGE_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->altAccelRange;
#elif defined(SHIMMER3R)
        *(resPacket + packet_length++) = ALT_ACCEL_RANGE_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->lnAccelRange;
#endif
        break;
      }
      case GET_PRESSURE_OVERSAMPLING_RATIO_COMMAND:
      {
        *(resPacket + packet_length++) = PRESSURE_OVERSAMPLING_RATIO_RESPONSE;
        *(resPacket + packet_length++)
            = ShimConfig_configBytePressureOversamplingRatioGet();
        break;
      }
      case GET_INTERNAL_EXP_POWER_ENABLE_COMMAND:
      {
        *(resPacket + packet_length++) = INTERNAL_EXP_POWER_ENABLE_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->expansionBoardPower;
        break;
      }
      case GET_MPU9150_MAG_SENS_ADJ_VALS_COMMAND:
      {
#if defined(SHIMMER3) || defined(SHIMMER4_SDK)
        //Mag sensitivity adj feature is not present in ICM-20948
        if (ShimBrd_isGyroInUseMpu9x50())
        {
          /* The platform powers the I2C bus for the read when nothing is
           * sensing. Reading with the bus off never completes, and the unit
           * stops answering. */
          *(resPacket + packet_length++) = MPU9150_MAG_SENS_ADJ_VALS_RESPONSE;
          I2C_readMpu9150MagSensAdj(resPacket + packet_length);
          packet_length += 3;
        }
        else
        {
          /* No sensitivity-adjustment values exist on an ICM-20948. A second
           * ACK in the response body desynchronises any host that has to
           * length-frame the byte stream itself (RFCOMM or the dock UART),
           * because the stray 0xFF is indistinguishable from a real ACK. */
          sendNack = 1;
        }
#else
        /* Feature is MPU9x50-only, so never present on this platform. */
        sendNack = 1;
#endif
        break;
      }
      case GET_CONFIG_SETUP_BYTES_COMMAND:
      {
        *(resPacket + packet_length++) = CONFIG_SETUP_BYTES_RESPONSE;
        memcpy(resPacket + packet_length,
            &storedConfig->rawBytes[NV_CONFIG_SETUP_BYTE0], 4);
        packet_length += 4;
        break;
      }
      case GET_BT_VERSION_STR_COMMAND:
      {
        btVerStrLen = ShimBt_getBtVerStrLen();
        *(resPacket + packet_length++) = BT_VERSION_STR_RESPONSE;
        *(resPacket + packet_length++) = btVerStrLen;
        memcpy((resPacket + packet_length), ShimBt_getBtVerStrPtr(), btVerStrLen);
        packet_length += btVerStrLen;
        break;
      }
      case GET_GSR_RANGE_COMMAND:
      {
        *(resPacket + packet_length++) = GSR_RANGE_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->gsrRange;
        break;
      }
      case DEPRECATED_GET_DEVICE_VERSION_COMMAND:
      case GET_DEVICE_VERSION_COMMAND:
      {
        *(resPacket + packet_length++) = DEVICE_VERSION_RESPONSE;
        *(resPacket + packet_length++) = DEVICE_VER;
        break;
      }
      case GET_BT_TX_COUNTERS_COMMAND:
      {
        *(resPacket + packet_length++) = BT_TX_COUNTERS_RESPONSE;
        packet_length += ShimBt_txCountersFill(&resPacket[packet_length]);
        break;
      }
      case GET_FW_VERSION_COMMAND:
      {
        *(resPacket + packet_length++) = FW_VERSION_RESPONSE;
        *(resPacket + packet_length++) = FW_IDENTIFIER & 0xFF;
        *(resPacket + packet_length++) = (FW_IDENTIFIER & 0xFF00) >> 8;
        *(resPacket + packet_length++) = FW_VERSION_MAJOR & 0xFF;
        *(resPacket + packet_length++) = (FW_VERSION_MAJOR & 0xFF00) >> 8;
        *(resPacket + packet_length++) = FW_VERSION_MINOR;
        *(resPacket + packet_length++) = FW_VERSION_PATCH;
        break;
      }
      case GET_CHARGE_STATUS_LED_COMMAND:
      {
        *(resPacket + packet_length++) = CHARGE_STATUS_LED_RESPONSE;
        *(resPacket + packet_length++) = batteryStatus.battStat;
        break;
      }
      case GET_BUFFER_SIZE_COMMAND:
      {
        *(resPacket + packet_length++) = BUFFER_SIZE_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->bufferSize;
        break;
      }
      case GET_UNIQUE_SERIAL_COMMAND:
      {
        *(resPacket + packet_length++) = UNIQUE_SERIAL_RESPONSE;
#if defined(SHIMMER3)
        memcpy((resPacket + packet_length), HAL_GetUID(), 8);
        packet_length += 8;
#elif defined(SHIMMER3R)
        uint32_t uid[3];
        uid[0] = HAL_GetUIDw0();
        uid[1] = HAL_GetUIDw1();
        uid[2] = HAL_GetUIDw2();
        memcpy((resPacket + packet_length), (uint8_t *) &uid[0], 12);
        packet_length += 12;
#endif
        break;
      }
      case GET_BT_COMMS_BAUD_RATE:
      {
        *(resPacket + packet_length++) = BT_COMMS_BAUD_RATE_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->btCommsBaudRate;
        break;
      }
      case GET_DERIVED_CHANNEL_BYTES:
      {
        *(resPacket + packet_length++) = DERIVED_CHANNEL_BYTES_RESPONSE;
        ShimConfig_storedConfigGet(&resPacket[packet_length], NV_DERIVED_CHANNELS_0, 3);
        packet_length += 3;
        ShimConfig_storedConfigGet(&resPacket[packet_length], NV_DERIVED_CHANNELS_3, 5);
        packet_length += 5;
        break;
      }
      case GET_RWC_COMMAND:
      {
        *(resPacket + packet_length++) = RWC_RESPONSE;

        uint64_t rwc_curr_time_64 = RTC_getRwcTime();
        memcpy(resPacket + packet_length, (uint8_t *) (&rwc_curr_time_64), 8);
        packet_length += 8;

        break;
      }
      case GET_ALL_CALIBRATION_COMMAND:
      {
        *(resPacket + packet_length++) = ALL_CALIBRATION_RESPONSE;

        packet_length += ShimBt_replySingleSensorCalibCmd(
            GET_LN_ACCEL_CALIBRATION_COMMAND, &resPacket[packet_length]);

        packet_length += ShimBt_replySingleSensorCalibCmd(
            GET_GYRO_CALIBRATION_COMMAND, &resPacket[packet_length]);

        packet_length += ShimBt_replySingleSensorCalibCmd(
            GET_MAG_CALIBRATION_COMMAND, &resPacket[packet_length]);

        packet_length += ShimBt_replySingleSensorCalibCmd(
            GET_WR_ACCEL_CALIBRATION_COMMAND, &resPacket[packet_length]);

#if defined(SHIMMER3R)
        packet_length += ShimBt_replySingleSensorCalibCmd(
            GET_ALT_ACCEL_CALIBRATION_COMMAND, &resPacket[packet_length]);

        packet_length += ShimBt_replySingleSensorCalibCmd(
            GET_ALT_MAG_CALIBRATION_COMMAND, &resPacket[packet_length]);
#endif
        break;
      }
      case GET_LN_ACCEL_CALIBRATION_COMMAND:
      case GET_GYRO_CALIBRATION_COMMAND:
      case GET_MAG_CALIBRATION_COMMAND:
      case GET_WR_ACCEL_CALIBRATION_COMMAND:
      case GET_ALT_ACCEL_CALIBRATION_COMMAND:
      case GET_ALT_MAG_CALIBRATION_COMMAND:
      {
        *(resPacket + packet_length++)
            = ShimBt_getExpectedRspForGetCmd(getCmdWaitingResponse);
        packet_length += ShimBt_replySingleSensorCalibCmd(
            getCmdWaitingResponse, &resPacket[packet_length]);
        break;
      }
      case GET_ALT_ACCEL_SAMPLING_RATE_COMMAND:
      {
        *(resPacket + packet_length++) = ALT_ACCEL_SAMPLING_RATE_RESPONSE;
        *(resPacket + packet_length++) = storedConfig->altAccelRate;
        break;
      }
      case GET_ALT_MAG_SAMPLING_RATE_COMMAND:
      {
        *(resPacket + packet_length++) = ALT_MAG_SAMPLING_RATE_RESPONSE;
        *(resPacket + packet_length++) = ShimConfig_configByteAltMagRateGet();
        break;
      }
      case GET_EVENT_CHANNEL_STATUS_COMMAND:
      {
        *(resPacket + packet_length++) = EVENT_CHANNEL_STATUS_RESPONSE;
        packet_length += ShimEvt_buildStatus(resPacket + packet_length);
        break;
      }
#if defined(SHIMMER3R)
      case GET_AUDIO_STATUS_COMMAND:
      {
        *(resPacket + packet_length++) = AUDIO_STATUS_RESPONSE;
        packet_length += ShimAudio_buildStatus(resPacket + packet_length);
        break;
      }
#endif
      case GET_EXG_REGS_COMMAND:
      {
        *(resPacket + packet_length++) = EXG_REGS_RESPONSE;
        *(resPacket + packet_length++) = exgLength;
        if (exgLength)
        {
          if (exgChip)
          {
            memcpy((resPacket + packet_length),
                &storedConfig->exgADS1292rRegsCh2.rawBytes[exgStartAddr], exgLength);
          }
          else
          {
            memcpy((resPacket + packet_length),
                &storedConfig->exgADS1292rRegsCh1.rawBytes[exgStartAddr], exgLength);
          }
          packet_length += exgLength;
        }
        break;
      }
      case GET_CALIB_DUMP_COMMAND:
      {
        *(resPacket + packet_length++) = RSP_CALIB_DUMP_COMMAND;
        *(resPacket + packet_length++) = calibRamLength;
        *(resPacket + packet_length++) = calibRamOffset & 0xff;
        *(resPacket + packet_length++) = (calibRamOffset >> 8) & 0xff;
        ShimCalib_ramRead(resPacket + packet_length, calibRamLength, calibRamOffset);
        packet_length += calibRamLength;
        break;
      }
      case SET_DATA_RATE_TEST:
      {
        /* Start test after ACK is sent - this will be handled by the
         * interrupt after ACK byte is transmitted */
        if (args[0] != 0)
        {
          ShimBt_setDataRateTestState(1);
        }
        break;
      }
      case GET_DAUGHTER_CARD_ID_COMMAND:
      {
        *(resPacket + packet_length++) = DAUGHTER_CARD_ID_RESPONSE;
        *(resPacket + packet_length++) = dcMemLength;
        //Read from the cached and processed daughterCardIdPage
        memcpy(resPacket + packet_length,
            ShimBrd_getDaughtCardIdPtr() + dcMemOffset, dcMemLength);
        packet_length += dcMemLength;
        break;
      }
      case GET_DAUGHTER_CARD_MEM_COMMAND:
      {
        *(resPacket + packet_length++) = DAUGHTER_CARD_MEM_RESPONSE;
        *(resPacket + packet_length++) = dcMemLength;
        eepromRead(dcMemOffset + 16U, dcMemLength, resPacket + packet_length);
        packet_length += dcMemLength;
        break;
      }
      case GET_INFOMEM_COMMAND:
      {
        *(resPacket + packet_length++) = INFOMEM_RESPONSE;
        *(resPacket + packet_length++) = infomemLength;
        ShimConfig_storedConfigGet(&resPacket[packet_length], infomemOffset, infomemLength);
        packet_length += infomemLength;
        break;
      }
#if defined(SHIMMER4_SDK)
      case GET_I2C_BATT_STATUS_COMMAND:
      {
        *(resPacket + packet_length++) = INSTREAM_CMD_RESPONSE;
        *(resPacket + packet_length++) = RSP_I2C_BATT_STATUS_COMMAND;
        memcpy((resPacket + packet_length),
            (uint8_t *) shimmerStatus.battDigital, STC3100_DATA_LEN);
        packet_length += STC3100_DATA_LEN;
        break
      }
#endif
#if defined(SHIMMER3R)
      case SD_LIST_DIR_COMMAND:
      {
        packet_length += ShimSdFileTransfer_buildListDirRsp(resPacket + packet_length);
        break;
      }
      case SD_FILE_STAT_COMMAND:
      {
        packet_length += ShimSdFileTransfer_buildStatRsp(resPacket + packet_length);
        break;
      }
      case SD_FREE_SPACE_COMMAND:
      {
        packet_length += ShimSdFileTransfer_buildFreeSpaceRsp(resPacket + packet_length);
        break;
      }
      case SD_DELETE_COMMAND:
      {
        packet_length += ShimSdFileTransfer_buildDeleteRsp(resPacket + packet_length);
        break;
      }
#endif
#if defined(SHIMMER3R) && defined(FWU_LAYOUT)
      case FWU_GET_CAPABILITY_COMMAND:
      case FWU_START_COMMAND:
      case FWU_DATA_COMMAND:
      case FWU_END_COMMAND:
      case FWU_ABORT_COMMAND:
      case FWU_GET_STATUS_COMMAND:
      {
        /* The whole frame, from its first byte: ACK, or NACK for a command
         * that failed its CRC-16, then the response and its payload */
        packet_length = ShimFwuBt_buildRsp(resPacket);
        break;
      }
#endif

      default:
      {
        break;
      }
    }
    getCmdWaitingResponse = 0;

    /* A response case above may set sendNack (an unsupported command for the
     * fitted hardware - e.g. a BMP180/BMP280 calibration request on a
     * Shimmer3R). The ACK/NACK byte is written before the switch, so honour a
     * switch-set NACK here: overwrite the staged ACK with a NACK and drop any
     * response bytes. The payload is then the single NACK byte (CRC bytes are
     * still appended below when CRC mode is enabled). */
    if (sendNack)
    {
      resPacket[0] = NACK_COMMAND_PROCESSED;
      packet_length = 1;
      sendNack = 0;
    }

    COMMS_CRC_MODE crcMode = ShimBt_getCrcMode();
    if (crcMode != CRC_OFF)
    {
      calculateCrcAndInsert(crcMode, resPacket, packet_length);
      packet_length += crcMode;
    }
    ShimBtReply_send(resPacket, packet_length);
  }
}

uint8_t ShimBt_getExpectedRspForGetCmd(uint8_t getCmd)
{
  switch (getCmd)
  {
    case GET_LN_ACCEL_CALIBRATION_COMMAND:
      return LN_ACCEL_CALIBRATION_RESPONSE;
    case GET_GYRO_CALIBRATION_COMMAND:
      return GYRO_CALIBRATION_RESPONSE;
    case GET_MAG_CALIBRATION_COMMAND:
      return MAG_CALIBRATION_RESPONSE;
    case GET_WR_ACCEL_CALIBRATION_COMMAND:
      return WR_ACCEL_CALIBRATION_RESPONSE;
    case GET_ALT_ACCEL_CALIBRATION_COMMAND:
      return ALT_ACCEL_CALIBRATION_RESPONSE;
    case GET_ALT_MAG_CALIBRATION_COMMAND:
      return ALT_MAG_CALIBRATION_RESPONSE;
    default:
      return 0;
  }
}

void ShimBt_setCrcMode(COMMS_CRC_MODE btCrcModeNew)
{
  if (btCrcModeNew < CRC_MAX_SUPPORTED_BYTES)
  {
    btCrcMode = btCrcModeNew;
  }
  else
  {
    btCrcMode = CRC_OFF; //safe fall-back
  }
}

COMMS_CRC_MODE ShimBt_getCrcMode(void)
{
  return btCrcMode;
}

void ShimBt_macIdSetFromStr(uint8_t *macIdStrMsbOrder)
{
  ShimBt_macIdVarsReset();
  memcpy(macIdStr, macIdStrMsbOrder, 12);
  uint8_t i, pchar[3];
  pchar[2] = 0;
  for (i = 0; i < 6; i++)
  {
    pchar[0] = macIdStr[i * 2];
    pchar[1] = macIdStr[i * 2 + 1];
    macIdBytes[i] = strtoul((char *) pchar, 0, 16);
  }
}

void ShimBt_macIdSetFromBytes(uint8_t *macIdBytesLsbOrder)
{
  ShimBt_macIdVarsReset();
  memcpy(&macIdBytes[0], macIdBytesLsbOrder, sizeof(macIdBytes));

  ShimUtil_reverseArray(&macIdBytes[0], sizeof(macIdBytes));

  (void) sprintf(macIdStr, "%02X%02X%02X%02X%02X%02X", macIdBytes[0],
      macIdBytes[1], macIdBytes[2], macIdBytes[3], macIdBytes[4], macIdBytes[5]);
}

char *ShimBt_macIdStrPtrGet(void)
{
  return &macIdStr[0];
}

uint8_t *ShimBt_macIdBytesPtrGet(void)
{
  return &macIdBytes[0];
}

void ShimBt_macIdVarsReset(void)
{
  memset(macIdStr, 0x00, sizeof(macIdStr) / sizeof(macIdStr[0]));
  memset(macIdBytes, 0x00, sizeof(macIdBytes) / sizeof(macIdBytes[0]));
}

void ShimBt_instreamStatusRespSendIfNotBtCmd(void)
{
  /* If sensing state changed due to BT command (e.g., start/stop sensing),
   * don't send instream status response. Only send it if it was triggered by a
   * hardware action like dock/undock, button press, trial duration or low
   * battery. */
  if (!sensingStateChangeFromBtCmd)
  {
    ShimBt_instreamStatusRespSend();
  }
  /* Assumption: Sensing operations are processed sequentially.
   * If this changes, ensure the flag is only reset after all pending operations complete. */
  sensingStateChangeFromBtCmd = 0;
}

void ShimBt_instreamStatusRespSend(void)
{
  if (shimmerStatus.btConnected)
  {
    uint8_t i = 0;
    COMMS_CRC_MODE crcModeAndLen = ShimBt_getCrcMode();
    /* max is 7 bytes [header bytes (2 or 3), STATUS_BYTE_COUNT (1 or 2), CRC bytes (0 or 1 or 2)] */
    uint8_t selfcmd[3 + STATUS_BYTE_COUNT + CRC_MAX_SUPPORTED_BYTES];

    if (useAckPrefixForInstreamResponses)
    {
      selfcmd[i++] = ACK_COMMAND_PROCESSED;
    }
    selfcmd[i++] = INSTREAM_CMD_RESPONSE;
    selfcmd[i++] = STATUS_RESPONSE;
    i += ShimBt_assembleStatusBytes(&selfcmd[i]);

    if (crcModeAndLen != CRC_OFF)
    {
      calculateCrcAndInsert(crcModeAndLen, &selfcmd[0], i);
      i += crcModeAndLen;
    }

    ShimBtReply_send(selfcmd, i);
  }
}

void ShimBt_handleBtRfCommStateChange(uint8_t isConnected)
{
#if defined(SHIMMER3)
  shimmerStatus.btConnected = isConnected;
  BT_rst_MessageProgress();

  updateBtConnectionStatusInterruptDirection();
#endif

  if (isConnected)
  { //BT is connected
    ShimBt_resetBtRxVariablesOnConnect();
    /* Also on connect, in case the last disconnect was never seen: a host
     * that has not opted in must never receive an event frame, nor a
     * log-start NACK */
    ShimEvt_setBtStream(0);
    ShimBt_setLogStartNack(0);
#if defined(SHIMMER3)
    //Reset BT errors upon new connections
    resetLatestBtError();
    RN4678_setErrorLedsEnabled(0);
#endif

    if (shimmerStatus.sdSyncEnabled)
    {
      shimmerStatus.btstreamReady = 0;
    }
    else
    {
      shimmerStatus.btstreamReady = 1;

#if defined(SHIMMER3)
      setDmaWaitingForResponseIfStatusStrDisabled();
#endif
    }

    if (ShimSdHead_sdHeadTextGetByte(SDH_TRIAL_CONFIG0) & SDH_IAMMASTER)
    {
      //center sends sync packet and is waiting for response
      if (ShimSdSync_isBtSdSyncRunning())
      {
#if defined(SHIMMER3)
        /* Only need to charge up the DMA if status strings aren't enabled. Otherwise this is handled within the setup/DMA code. */
        setDmaWaitingForResponseIfStatusStrDisabled();
#endif
        ShimSdSync_centerT10();
      }
    }
    else
    {
      ShimSdSync_resetSyncRcNodeR10Cnt();
      //node is waiting for 1 byte ROUTINE_COMMUNICATION(0xE0)
#if defined(SHIMMER3)
      /* Only need to charge up the DMA if status strings aren't enabled. Otherwise this is handled within the setup/DMA code. */
      setDmaWaitingForResponseIfStatusStrDisabled();
#endif
    }
  }
  else
  { //BT is disconnected
#if defined(SHIMMER3)
    if (shimmerStatus.btStreaming || ShimBt_getDataRateTestState())
    {
      saveBtError(BT_ERROR_DISCONNECT_WHILE_STREAMING);
    }
#endif
    shimmerStatus.btstreamReady = 0;
    ShimTask_setStopStreaming();

    ShimBt_setDataRateTestState(0);

    /* Drop any SD file transfer silently - there is no link to report on. This
     * can be the CYW20820 UART ISR, so it only asks for the release, and the
     * task loop closes the file and powers the card down (DEV-1746). */
    ShimSdFileTransfer_onBtDisconnect();

    ShimBt_clearBtTxBuf(0);

    ShimBt_setCrcMode(CRC_OFF);
    /* Revert to default state if changed */
    ShimBt_resetBtResponseVars();

#if defined(SHIMMER3)
    setRn4678ConnectionState(RN4678_DISCONNECTED);

    /* Reset the parser here as well as on the next connect. A DMA still
     * counting out a half-received command takes every byte that arrives,
     * the module's status strings included, so on a classic link with status
     * strings, whose connect is announced only by "%RFCOMM_OPEN%" (RN4678) or
     * "%CONNECT,...," (RN42), the next connect is never seen to reset it.
     * The connection pin's interrupt reports the disconnect regardless. */
    ShimBt_resetBtRxVariablesOnConnect();
#endif

    /* Check BT module configuration after disconnection in case
     * sensor configuration (i.e., BT on vs. BT off vs. SD Sync) was changed
     *  during the last connection. */
#if defined(SHIMMER3)
    /* On Shimmer3 this handler runs in an interrupt (the connection pin and
     * the status-string DMA), and the check can stop and start the module.
     * Starting it is main-loop work there - it powers the module, resets the
     * driver and formats its names - so the check is queued. Waking the main
     * loop is the caller's job, as for the other tasks queued here: Port1_ISR
     * always leaves LPM3 after a connection change, and every
     * RN4678_parseStatusString() call site returns "bring out of sleep" to
     * DMA_ISR. */
    ShimTask_set(TASK_BT_MODE_CHECK);
#else
    ShimConfig_checkBtModeFromConfig();
#endif
  }

  if (!shimmerStatus.sensing)
  {
    ShimTask_set(TASK_SDLOG_CFG_UPDATE);
  }

  /* Fire an armed soft reboot now that the link is down and the disconnect
   * cleanup above has run. This is what lets a host apply boot-time settings -
   * such as the EEPROM brand record's advertising names - without the user
   * power-cycling the device by hand.
   *
   * Deliberately skipped while sensing so an armed reboot can never truncate
   * an active SD recording; the flag is cleared either way so that a request
   * is strictly one-shot and can never linger into a later disconnect.
   *
   * With the firmware update built, the reboot waits while an update session
   * is open: a host may drop the link and come back to the same session within
   * its 60 s, and a reset would lose the download (DEV-699, DEV-1178). Option 2
   * also waits for a trial to be healthy and for a host using the card. */
  if (!isConnected && rebootOnDisconnect)
  {
    rebootOnDisconnect = 0;
    if (!shimmerStatus.sensing)
    {
#if defined(SHIMMER3R) && defined(FWU_LAYOUT) && (FWU_LAYOUT == 1)
      if (ShimFwu_sessionActive())
      {
        ShimFwu_sessionRebootWhenIdle(); /* once the session ends */
      }
      else
      {
        platform_reset();
      }
#elif defined(SHIMMER3R) && defined(FWU_LAYOUT)
      platform_resetPlannedWhenAllowed(true);
#else
      platform_reset();
#endif
    }
  }
}

void ShimBt_setRebootOnDisconnect(uint8_t enable)
{
  rebootOnDisconnect = (enable != 0);
}

uint8_t ShimBt_isRebootOnDisconnectArmed(void)
{
  return rebootOnDisconnect;
}

void ShimBt_setLogStartNack(uint8_t enable)
{
  logStartNack = (enable != 0);
}

uint8_t ShimBt_isLogStartNackOn(void)
{
  return logStartNack;
}

volatile uint8_t *ShimBt_getBtActionPtr(void)
{
  return &gAction;
}

uint8_t *ShimBt_getBtArgsPtr(void)
{
  return (uint8_t *) &args[0];
}

void ShimBt_clearBtTxBuf(uint8_t isCalledFromMain)
{
  //uint16_t i;
  /* We don't want to be clearing the TX buffer if main is in the middle to
   * streaming bytes to it */
  if (isCalledFromMain)
  {
    /* Stop any in-flight transfer before the indices are reset. Its completion
     * callback advances rdIdx by numBytesBeingRead, which would corrupt the
     * freshly-reset ring; aborting also prevents up to BT_TX_MAX_DMA_CHUNK
     * bytes of now-stale data from still being transmitted. */
    BtTransmitAbort();
#if !defined(SHIMMER3)
    gBtTxFifo.numBytesBeingRead = 0;
#endif

    RINGFIFO_RESET(gBtTxFifo);
    /* A held reply belongs to the link being torn down or the data being
     * discarded; sending it into the next session would desynchronise that
     * host's command/reply pairing */
    ShimBtReply_reset();

    //Reset all bytes in the buffer -> only used during debugging
    //memset(gBtTxFifo.data, 0x00, sizeof(gBtTxFifo.data) /
    //sizeof(gBtTxFifo.data[0])); for(i=BT_TX_BUF_SIZE-1;i<BT_TX_BUF_SIZE;i--)
    //{
    //*(&gBtTxFifo.data[0]+i) = 0xFF;
    //}

    ShimBt_btTxInProgressSet(0);
  }
  else
  {
    ShimTask_set(TASK_BT_TX_BUF_CLEAR);
  }
}

uint8_t ShimBt_isBtTxBufEmpty(void)
{
  return RINGFIFO_EMPTY(gBtTxFifo);
}

void ShimBt_pushByteToBtTxBuf(uint8_t c)
{
  if (!RINGFIFO_FULL(gBtTxFifo, BT_TX_BUF_MASK))
  {
    RINGFIFO_WR(gBtTxFifo, c, BT_TX_BUF_MASK);
  }
}

uint8_t ShimBt_pushBytesToBtTxBuf(uint8_t *buf, uint16_t len)
{
  return ShimBt_pushBytesToBtTxBufLeaving(buf, len, 0U);
}

/* As ShimBt_pushBytesToBtTxBuf(), but refuses unless more than `leave` bytes
 * stay free afterwards. Data packets pass BT_TX_REPLY_RESERVE, to keep room
 * for command replies (Comms/shimmer_bt_reply.h). */
uint8_t ShimBt_pushBytesToBtTxBufLeaving(uint8_t *buf, uint16_t len, uint16_t leave)
{
  uint16_t wr = gBtTxFifo.wrIdx & BT_TX_BUF_MASK;

  /* Note: There must always be a space of >=1 byte within the ring buffer. */
  if (ShimBt_getSpaceInBtTxBuf() <= (uint16_t) (len + leave))
  {
    return 1; //FAIL
  }

  uint16_t spaceAfterHead = BT_TX_BUF_SIZE - wr;

  if (spaceAfterHead >= len)
  {
    /* Linear copy is enough */
    memcpy(&gBtTxFifo.data[wr], buf, len);
  }
  else
  {
    /* Copy to end of buffer */
    memcpy(&gBtTxFifo.data[wr], buf, spaceAfterHead);

    /* Copy remainder at start */
    memcpy(&gBtTxFifo.data[0], buf + spaceAfterHead, len - spaceAfterHead);
  }

  /* ---- Atomic update of wrIdx (MSP430 + STM32 safe) ---- */
#if defined(__MSP430__)
  uint16_t gie = __get_interrupt_state();
  __disable_interrupt();
  gBtTxFifo.wrIdx = (gBtTxFifo.wrIdx + len);
  __set_interrupt_state(gie);

#elif defined(__arm__) || defined(__ARM_ARCH) //STM32 GCC/Clang/ARMCC
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  gBtTxFifo.wrIdx = gBtTxFifo.wrIdx + len;
  __set_PRIMASK(primask);

#else
#error "Need atomic section implementation for this MCU"
#endif
  /* ------------------------------------------------------ */

  return 0; //SUCCESS
}

uint8_t ShimBt_popBytefromBtTxBuf(void)
{
  uint8_t txByte = 0;
  RINGFIFO_RD(gBtTxFifo, txByte, BT_TX_BUF_MASK);
  return txByte;
}

uint16_t ShimBt_getUsedSpaceInBtTxBuf(void)
{
  return RINGFIFO_COUNT(gBtTxFifo, BT_TX_BUF_MASK);
}

uint16_t ShimBt_getSpaceInBtTxBuf(void)
{
  //Minus 1 as we always need to leave 1 empty byte in the rolling buffer
  return BT_TX_BUF_SIZE - 1 - ShimBt_getUsedSpaceInBtTxBuf();
}

void ShimBt_TxCpltCallback(void)
{
#if !defined(SHIMMER3)
  /* Advance the fifo buffer read index after TX is complete */
  gBtTxFifo.rdIdx += gBtTxFifo.numBytesBeingRead;
  gBtTxFifo.numBytesBeingRead = 0;
#endif

#if defined(SHIMMER3R)
  /* Ring space has been freed: let a paused SD file transfer continue.
   * ShimTask_set() is ISR-safe; the transfer itself runs in task context. */
  ShimSdFileTransfer_txSpaceAvailableEvent();
#endif
  /* Likewise an event frame waiting for room */
  ShimEvt_btTxSpaceAvailable();

#if defined(SHIMMER3)
  /* On SHIMMER3R the next transfer is triggered by the firmware once the BT
   * module has acknowledged the previous one, not from this callback. */
  ShimBt_triggerNextTransfer();
#endif
}

void ShimBt_triggerNextTransfer(void)
{
  if (shimmerStatus.btConnected
#if defined(SHIMMER3)
      || areBtSetupCommandsRunning())
#else
  )
#endif
  {
    if (btDataRateTestState)
    {
      ShimBt_loadTxBufForDataRateTest();
    }
    else
    {
      ShimBt_sendNextChar();
    }
  }
  else
  {
    ShimBt_clearBtTxBuf(0);
  }
}

void ShimBt_sendNextCharIfNotInProgress(void)
{
#if defined(SHIMMER3)
  /* The test and the start are one step. Interrupts start the TX chain too:
   * the radio's RTS interrupt when it lowers RTS, then the TX interrupt that
   * follows. One that lands between this test and this start leaves the
   * chain started twice, and the second write to UCA1TXBUF goes over the
   * byte the chain has just put there, which is lost from the stream. */
  uint16_t gie = __get_interrupt_state();
  __disable_interrupt();
  if (!ShimBt_btTxInProgressGet())
  {
    ShimBt_sendNextChar();
  }
  __set_interrupt_state(gie);
#else
  if (!ShimBt_btTxInProgressGet() && !isPendingResponseFromBtModule())
  {
    ShimBt_sendNextChar();
  }
#endif
}

void ShimBt_sendNextChar(void)
{
  if (!ShimBt_isBtTxBufEmpty()
#if defined(SHIMMER3)
#if BT_FLUSH_TX_BUF_IF_RN4678_RTS_LOCK_DETECTED
            && (rn4678RtsLockDetected || !isBtModuleOverflowPinHigh())
#else
      && !isBtModuleOverflowPinHigh())
#endif
#else
  )
#endif
  {
    ShimBt_btTxInProgressSet(1);

#if defined(SHIMMER3)
    /* Shimmer3 sends 1 byte at a time */
    uint8_t buf = ShimBt_popBytefromBtTxBuf();
    if (BtTransmit(&buf, 1) != HAL_SHIM_OK)
    {
      /* Same reasoning as the Shimmer3R branch below - without this the TX path
       * goes mute for the rest of the power cycle.
       *
       * Roll the pop back so the byte is not lost: RINGFIFO_RD only advances
       * rdIdx (it reads the pre-increment slot) and nothing but the writer
       * touches wrIdx, so the byte is still sitting in the ring and the retry
       * re-sends it. Dropping it instead would silently corrupt the response
       * the host receives, which is worse than the stall this guard prevents. */
      gBtTxFifo.rdIdx--;
      ShimBt_btTxInProgressSet(0);
    }
#else
    HAL_StatusTypeDefShimmer ret_val;
    uint16_t numBytes;

    uint16_t rdIdx = (gBtTxFifo.rdIdx & BT_TX_BUF_MASK);
    uint16_t wrIdx = (gBtTxFifo.wrIdx & BT_TX_BUF_MASK);

    if (rdIdx < wrIdx)
    {
      numBytes = wrIdx - rdIdx;
    }
    else
    {
      numBytes = BT_TX_BUF_SIZE - rdIdx;
    }
    if (numBytes > BT_TX_MAX_DMA_CHUNK)
    {
      numBytes = BT_TX_MAX_DMA_CHUNK;
    }

    gBtTxFifo.numBytesBeingRead = numBytes;
    ret_val = BtTransmit((uint8_t *) &gBtTxFifo.data[rdIdx], numBytes);
    if (ret_val != HAL_SHIM_OK)
    {
      /* BtTransmit() is HAL_UART_Transmit_DMA(), which returns HAL_BUSY
       * whenever the UART TX state is not READY. No transfer starts in that
       * case, so ShimBt_TxCpltCallback() never fires - and in this situation
       * nothing else will clear btTxInProgress either: this function's own
       * empty-buffer branch cannot be reached (sendNextCharIfNotInProgress
       * refuses to call in while the flag is set), and ShimBt_clearBtTxBuf(1)
       * only runs on a BT disconnect. Left set, every later
       * ShimBt_sendNextCharIfNotInProgress() returns without transmitting and
       * the device goes mute for the rest of the power cycle: it still receives
       * commands, it just can never answer, and no watchdog recovers it.
       *
       * Roll the optimistic state back so the next queued response retries -
       * ShimBt_writeToTxBufAndSend() calls sendNextCharIfNotInProgress(), so
       * recovery is automatic. rdIdx is only advanced by the TX-complete
       * callback, so nothing queued is lost and the retry re-sends it.
       *
       * Deliberately no retry loop here: this function is also called from the
       * TX-complete callback (ISR context), where spinning or blocking would be
       * wrong. */
      gBtTxFifo.numBytesBeingRead = 0;
      ShimBt_btTxInProgressSet(0);
    }
#endif
  }
  else
  {
    ShimBt_btTxInProgressSet(0); //false
  }
}

void ShimBt_btTxInProgressSet(uint8_t state)
{
  btTxInProgress = state;
}

uint8_t ShimBt_btTxInProgressGet(void)
{
  return btTxInProgress;
}

void ShimBt_setDataRateTestState(uint8_t state)
{
  btDataRateTestState = state;
  btDataRateTestCounter = 0;
#if defined(SHIMMER3)
  btDataRateTestCounterSaved = 0;
  dataRateTestBlockageCounter = 0;
#endif
}

uint8_t ShimBt_getDataRateTestState(void)
{
  return btDataRateTestState;
}

void ShimBt_loadTxBufForDataRateTest(void)
{
#if defined(SHIMMER3)
  uint16_t spaceInTxBuf = ShimBt_getSpaceInBtTxBuf();
  if (spaceInTxBuf > DATA_RATE_TEST_PACKET_SIZE)
  {
    ShimBt_pushByteToBtTxBuf(DATA_RATE_TEST_RESPONSE);
    ShimBt_pushBytesToBtTxBuf(
        (uint8_t *) &btDataRateTestCounter, sizeof(btDataRateTestCounter));
    btDataRateTestCounter++;
  }
  ShimBt_sendNextChar();
#else
  /* Batch as many whole test packets as one transfer carries. Each packet is
   * still DATA_RATE_TEST_RESPONSE + incrementing uint32 counter, so the byte
   * stream the host sees is identical to single-packet sends. */
  static uint8_t dataRateTestTxBuf[DATA_RATE_TEST_BATCH_BYTES];
  uint32_t counter = btDataRateTestCounter;
  uint16_t offset = 0;

  while (offset < sizeof(dataRateTestTxBuf))
  {
    dataRateTestTxBuf[offset] = DATA_RATE_TEST_RESPONSE;
    memcpy(&dataRateTestTxBuf[offset + 1U], &counter, sizeof(counter));
    counter++;
    offset += DATA_RATE_TEST_PACKET_SIZE;
  }

  HAL_StatusTypeDefShimmer ret_val = BtTransmit(&dataRateTestTxBuf[0], offset);
  if (ret_val != HAL_SHIM_OK)
  {
    /* This path transmits straight to the UART, bypassing the ring, and the only
     * thing that re-arms it is its own TX-complete callback - so a failure here
     * breaks the chain and nothing restarts it. btTxInProgress is still set from
     * the ShimBt_sendNextChar() that kicked the test off, and TxCplt does not
     * clear it, so leaving it set would mute the device for the rest of the
     * power cycle: the host could not even get its SET_DATA_RATE_TEST 0 stop
     * command answered. Releasing it costs only the test, which stops producing
     * (the host sees a lower byte count) while the ring path stays usable.
     *
     * Note this path floods the UART as fast as it will drain, so it is the most
     * likely place to meet HAL_BUSY, not the least. */
    ShimBt_btTxInProgressSet(0);
    return;
  }
  /* Only advance for a batch that actually went out, so the host does not see
   * a phantom gap in the counter sequence. */
  btDataRateTestCounter = counter;
#endif
}

/* Bluetooth transmit counters (GET_BT_TX_COUNTERS_COMMAND).
 *
 * A streamed data packet the firmware cannot queue for the radio is dropped
 * from the stream (it is still in the SD log). These count each one, and why:
 * whether the radio module was holding RTS, its flow-control line, at the
 * time, or the queue was full, or a command reply was held. They also time
 * every span the module held RTS. A host or a test can then tell samples the
 * radio would not take from samples the firmware lost by itself.
 *
 * RTS edges reach ShimBt_txCountRts() from the platform's RTS interrupt
 * (Shimmer3). Without one (Shimmer3R) the RTS fields stay 0 and every refusal
 * is counted as full or reply. Reset when sensing starts. */
/* 8 ms: a refusal this soon after RTS falls is the hold's backlog */
#define BT_TX_RTS_TAIL_TICKS 262U
#define BT_TX_SPAN_4MS       131U
#define BT_TX_SPAN_64MS      2097U
#define BT_TX_SPAN_256MS     8389U

static struct
{
  uint32_t accepted;
  uint32_t refusedRts;
  uint32_t refusedFull;
  uint32_t refusedReply;
  uint32_t rtsRises;
  uint32_t rtsHighTicks;
  uint32_t rtsChangeTime; /* RTC_get32() at the last RTS edge */
  uint16_t rtsMaxTicks;
  uint16_t maxRunRefused;
  uint16_t runRefused;
  uint16_t rtsSpans[4]; /* < 4 ms, < 64 ms, < 256 ms, longer */
  uint8_t rtsHigh;
} btTxCounters;

void ShimBt_txCountersReset(void)
{
  uint8_t high = btTxCounters.rtsHigh;
  memset(&btTxCounters, 0, sizeof(btTxCounters));
  btTxCounters.rtsHigh = high;
  /* An RTS span already running counts from now; otherwise no backlog. */
  btTxCounters.rtsChangeTime = RTC_get32() - (high ? 0U : BT_TX_RTS_TAIL_TICKS);
}

void ShimBt_txCountAccepted(void)
{
  btTxCounters.accepted++;
  btTxCounters.runRefused = 0U;
}

void ShimBt_txCountRefused(void)
{
  if (btTxCounters.rtsHigh || (RTC_get32() - btTxCounters.rtsChangeTime) < BT_TX_RTS_TAIL_TICKS)
  {
    btTxCounters.refusedRts++;
  }
  else if (gBtReplyPendingLen != 0U)
  {
    btTxCounters.refusedReply++;
  }
  else
  {
    btTxCounters.refusedFull++;
  }
  if (++btTxCounters.runRefused > btTxCounters.maxRunRefused)
  {
    btTxCounters.maxRunRefused = btTxCounters.runRefused;
  }
}

void ShimBt_txCountRts(uint8_t high)
{
  uint32_t now, span;

  high = high ? 1U : 0U;
  if (high == btTxCounters.rtsHigh)
  {
    return; /* a repeated edge: no change of state */
  }
  now = RTC_get32();
  if (high)
  {
    btTxCounters.rtsRises++;
  }
  else
  {
    span = now - btTxCounters.rtsChangeTime;
    btTxCounters.rtsHighTicks += span;
    if (span > btTxCounters.rtsMaxTicks)
    {
      btTxCounters.rtsMaxTicks = (span > 0xFFFFU) ? 0xFFFFU : (uint16_t) span;
    }
    btTxCounters.rtsSpans[(span < BT_TX_SPAN_4MS) ? 0U :
            (span < BT_TX_SPAN_64MS)              ? 1U :
            (span < BT_TX_SPAN_256MS)             ? 2U :
                                                    3U]++;
  }
  btTxCounters.rtsHigh = high;
  btTxCounters.rtsChangeTime = now;
}

static uint8_t ShimBt_put32(uint8_t *buf, uint32_t v)
{
  buf[0] = v & 0xFF;
  buf[1] = (v >> 8) & 0xFF;
  buf[2] = (v >> 16) & 0xFF;
  buf[3] = (v >> 24) & 0xFF;
  return 4U;
}

/* BT_TX_COUNTERS_LEN bytes, little-endian: accepted, refused while RTS was
 * held, refused full, refused for a reply, RTS rises, RTS-high time in ticks
 * (uint32 each); the longest RTS-high span in ticks (saturating), the most
 * packets refused in a row (uint16 each); RTS-high spans under 4 ms, 64 ms,
 * 256 ms and longer (uint16 each). */
uint8_t ShimBt_txCountersFill(uint8_t *buf)
{
  uint8_t n = 0U, i;
  n += ShimBt_put32(&buf[n], btTxCounters.accepted);
  n += ShimBt_put32(&buf[n], btTxCounters.refusedRts);
  n += ShimBt_put32(&buf[n], btTxCounters.refusedFull);
  n += ShimBt_put32(&buf[n], btTxCounters.refusedReply);
  n += ShimBt_put32(&buf[n], btTxCounters.rtsRises);
  n += ShimBt_put32(&buf[n], btTxCounters.rtsHighTicks);
  buf[n++] = btTxCounters.rtsMaxTicks & 0xFF;
  buf[n++] = btTxCounters.rtsMaxTicks >> 8;
  buf[n++] = btTxCounters.maxRunRefused & 0xFF;
  buf[n++] = btTxCounters.maxRunRefused >> 8;
  for (i = 0U; i < 4U; i++)
  {
    buf[n++] = btTxCounters.rtsSpans[i] & 0xFF;
    buf[n++] = btTxCounters.rtsSpans[i] >> 8;
  }
  return n;
}

#if defined(SHIMMER3R)
volatile uint32_t btTxSensorDataDropped;

uint8_t ShimBt_writeToTxBufAndSend(uint8_t *buf, uint16_t len, btResponseType responseType)
{
  /* Data packets and SD file-transfer data frames stay out of the space kept
   * for replies, and out of the ring altogether while a reply is held. Their
   * callers already treat a refusal as a dropped packet or a paused transfer. */
  uint16_t leave = 0U;
  if (responseType == SENSOR_DATA)
  {
    if (gBtReplyPendingLen != 0U)
    {
      return 1; //fail
    }
    leave = BT_TX_REPLY_RESERVE;
  }

  if (ShimBt_pushBytesToBtTxBufLeaving(buf, len, leave))
  {
    return 1; //fail
  }

  ShimBt_sendNextCharIfNotInProgress();

  return 0;
}
#endif

uint8_t ShimBt_writeReplyToTxBuf(uint8_t *buf, uint16_t len)
{
  if (ShimBt_writeToTxBufAndSend(buf, len, SHIMMER_CMD))
  {
    /* The reply is about to be held, and data is refused while it is. Make
     * sure the ring is draining, or nothing would ever free the space: on
     * the Shimmer3 RN4678 paths, data can sit in the ring waiting to be
     * grouped into a larger transfer. */
    ShimBt_sendNextCharIfNotInProgress();
    return 1;
  }
  return 0;
}

void ShimBt_scheduleReplyRetry(void)
{
  ShimTask_set(TASK_BT_REPLY_RETRY);
}

uint8_t ShimBt_assembleStatusBytes(uint8_t *bufPtr)
{
  *(bufPtr) = (shimmerStatus.toggleLedRedCmd << 7) | (shimmerStatus.sdBadFile << 6)
      | (shimmerStatus.sdInserted << 5) | (shimmerStatus.btStreaming << 4)
      | (shimmerStatus.sdLogging << 3) | (RTC_isRwcTimeSet() << 2)
      | (shimmerStatus.sensing << 1) | shimmerStatus.docked;

#if defined(SHIMMER3R)
  /* Bits 1-2: audio recording and audio fault (Audio/shimmer_audio.h) */
  *(bufPtr + 1) = shimmerStatus.usbPluggedIn | ShimAudio_statusBits();
#endif /* SHIMMER3R */

  return STATUS_BYTE_COUNT;
}

uint8_t ShimBt_isCmdAllowedWhileSdSyncing(uint8_t command)
{
  return (command == SET_SD_SYNC_COMMAND || command == ACK_COMMAND_PROCESSED);
}

uint8_t ShimBt_isCmdBlockedWhileSensing(uint8_t command)
{
  switch (command)
  {
    case SET_SAMPLING_RATE_COMMAND:               //0x05
    case SET_SENSORS_COMMAND:                     //0x08
    case SET_WR_ACCEL_RANGE_COMMAND:              //0x09
    case SET_CONFIG_SETUP_BYTES_COMMAND:          //0x0E
    case SET_LN_ACCEL_CALIBRATION_COMMAND:        //0x11
    case SET_GYRO_CALIBRATION_COMMAND:            //0x14
    case SET_MAG_CALIBRATION_COMMAND:             //0x17
    case SET_WR_ACCEL_CALIBRATION_COMMAND:        //0x1A
    case SET_GSR_RANGE_COMMAND:                   //0x21
    case SET_MAG_GAIN_COMMAND:                    //0x37
    case SET_MAG_SAMPLING_RATE_COMMAND:           //0x3A
    case SET_WR_ACCEL_SAMPLING_RATE_COMMAND:      //0x40
    case SET_WR_ACCEL_LPMODE_COMMAND:             //0x43
    case SET_WR_ACCEL_HRMODE_COMMAND:             //0x46
    case SET_GYRO_RANGE_COMMAND:                  //0x49
    case SET_GYRO_SAMPLING_RATE_COMMAND:          //0x4C
    case SET_ALT_ACCEL_RANGE_COMMAND:             //0x4F
    case SET_PRESSURE_OVERSAMPLING_RATIO_COMMAND: //0x52

    case RESET_TO_DEFAULT_CONFIGURATION_COMMAND: //0x5A
    case RESET_CALIBRATION_VALUE_COMMAND:        //0x5B

    case SET_INTERNAL_EXP_POWER_ENABLE_COMMAND: //0x5E
    case SET_EXG_REGS_COMMAND:                  //0x61
    case SET_DAUGHTER_CARD_ID_COMMAND:          //0x64
    case SET_DAUGHTER_CARD_MEM_COMMAND:         //0x67
    case SET_BT_COMMS_BAUD_RATE:                //0x6A
    case SET_DERIVED_CHANNEL_BYTES:             //0x6D
    case SET_TRIAL_CONFIG_COMMAND:              //0x73
    case SET_CENTER_COMMAND:                    //0x76
    case SET_SHIMMERNAME_COMMAND:               //0x79
    case SET_EXPID_COMMAND:                     //0x7C
    case SET_MYID_COMMAND:                      //0x7F
    case SET_NSHIMMER_COMMAND:                  //0x82
    case SET_CONFIGTIME_COMMAND:                //0x85
    case SET_INFOMEM_COMMAND:                   //0x8C
    case SET_CALIB_DUMP_COMMAND:                //0x98

    case UPD_CALIB_DUMP_COMMAND: //0x9B
    case UPD_SDLOG_CFG_COMMAND:  //0x9C

    case SET_DATA_RATE_TEST:                  //0xA4
    case SET_FACTORY_TEST:                    //0xA8
    case SET_ALT_ACCEL_CALIBRATION_COMMAND:   //0xA9
    case SET_ALT_ACCEL_SAMPLING_RATE_COMMAND: //0xAC
    case SET_ALT_MAG_CALIBRATION_COMMAND:     //0xAF
    case SET_ALT_MAG_SAMPLING_RATE_COMMAND:   //0xB2

      return 1;
    default:
      return 0;
  }
}

void ShimBt_setBtBaudRateToUse(uint32_t baudRate)
{
#if defined(SHIMMER3)
  if (baudRate <= BAUD_1000000)
  {
    //RN4678 doesn't support 1200, overwrite it with the next highest value
    if (isBtDeviceRn4678() && baudRate == BAUD_1200)
    {
      btBaudRateToUse = BAUD_2400;
    }
    else
    {
      btBaudRateToUse = baudRate;
    }
  }
#else
  btBaudRateToUse = baudRate;
#endif
}

uint32_t ShimBt_getBtBaudRateToUse(void)
{
  return btBaudRateToUse;
}

void ShimBt_setBtMode(uint8_t btClassicEn, uint8_t bleEn)
{
  btClassicCurrentlyEnabled = btClassicEn;
  bleCurrentlyEnabled = bleEn;
  BT_setBtMode(btClassicEn, bleEn);
}

__weak void BtTransmitAbort(void)
{
  /* Implement in the board file on platforms that hand multi-byte transfers to
   * a DMA engine. Platforms that write one byte at a time (Shimmer3) have
   * nothing in flight to abort. */
}

__weak void BT_setBtMode(uint8_t btClassicEn, uint8_t bleEn)
{
  /* Implement in board file if needed */
  (void) btClassicEn;
  (void) bleEn;
}

uint8_t ShimBt_isBleCurrentlyEnabled(void)
{
  return bleCurrentlyEnabled;
}

uint8_t ShimBt_isBtClassicCurrentlyEnabled(void)
{
  return btClassicCurrentlyEnabled;
}

#if defined(SHIMMER3)
/**
 * @brief Checks for blockage during Bluetooth data rate testing.
 *
 * This function monitors the progress of the Bluetooth data rate test by
 * comparing the current value of btDataRateTestCounter to its value in the
 * previous call. If the counter does not increment over consecutive calls,
 * it increments dataRateTestBlockageCounter. Each call is assumed to occur
 * at 100ms intervals. If the counter has not changed for more than 2 seconds
 * (i.e., 20 consecutive calls), the function returns 1 to indicate a blockage.
 * Otherwise, it returns 0.
 *
 * The function relies on volatile variables for state tracking and should be
 * called regularly (every 100ms) during the data rate test.
 *
 * @return 1 if a blockage is detected (counter unchanged for >2s), 0 otherwise.
 */
uint8_t ShimBt_checkForBtDataRateTestBlockage(void)
{
  uint32_t btDataRateTestCounterLcl = btDataRateTestCounter;
  if (btDataRateTestState && shimmerStatus.btConnected)
  {
    if (btDataRateTestCounterLcl == btDataRateTestCounterSaved)
    {
      dataRateTestBlockageCounter++;
    }
    else
    {
      dataRateTestBlockageCounter = 0;
    }

    /* Each count is 100ms. Checking for a blockage longer than 2s */
    if (dataRateTestBlockageCounter > 20)
    {
      return 1;
    }

    btDataRateTestCounterSaved = btDataRateTestCounterLcl;
  }
  return 0;
}
#endif
