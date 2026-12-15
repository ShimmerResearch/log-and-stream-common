/*
 * Host-side test for Comms/shimmer_sd_file_transfer.c: who owns the SD card's
 * power across a Bluetooth file-transfer session (Shimmer3R only).
 *
 * Built against the stub platform in Test/host/stubs - see stubs/README.md.
 * Run by .github/workflows/host-tests.yml.
 *
 * WHAT THIS IS FOR. A Shimmer3R keeps its SD card powered and mounted from the
 * undock onwards. The file transfer used to take the card's power on its first
 * command whatever it found, and its release on the BT disconnect switched the
 * card off. The release runs in the UART ISR, so it cannot unmount: the card
 * went off with FatFs and SDMMC1 still holding it as mounted, and the next user
 * that restored only the rail - a log start on a later connection - stalled in
 * the card driver for minutes with Bluetooth unanswered (DEV-1742).
 *
 * The transfer now takes the rail only when it found the card off and powered
 * it itself, so the release puts back what the transfer found.
 * test_a_card_found_on_stays_on fails on the old code.
 *
 * The card is a fake: the transfer only asks it for its free space here, which
 * is enough to run the access check that owns the power. Board_sd2Mcu() and
 * Board_setSdPower() are counted, not run.
 *
 * WHY THE GUARD BELOW - do not remove it. Both consuming firmware projects add
 * this repository as a source-path root with no exclusions, so every .c file
 * under it is compiled into the firmware. This file defines main(). Only the
 * host-test build passes -DSHIMMER_HOST_TEST.
 */
#if defined(SHIMMER_HOST_TEST)

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "host_stubs.h"
#include "host_test.h"
#include "log_and_stream_includes.h"

#include "Comms/shimmer_bt_reply.h"
#include "Comms/shimmer_bt_uart.h"
#include "Comms/shimmer_sd_file_transfer.h"

/* ---- the card's power, counted ------------------------------------------- */

static uint32_t railOns;  /* Board_setSdPower(1) */
static uint32_t railOffs; /* Board_setSdPower(0) */
static uint32_t bringUps; /* Board_sd2Mcu() */
/* Set to have the next bring-up fail, as MX_SDMMC1_SD_Init() does when the
 * card does not identify: sdBadFile left set, sdPeripheralInit clear. */
static uint8_t bringUpFails;
/* Set to have the link drop while the next bring-up blocks, as a disconnect
 * landing in its few hundred ms of HAL_Delay does. */
static uint8_t disconnectDuringBringUp;

void Board_setSdPower(uint8_t state)
{
  if (state)
  {
    railOns++;
  }
  else
  {
    railOffs++;
  }
  shimmerStatus.sdPowerOn = state;
}

/* As the Shimmer3R's: it ends with the card powered, and reports whether it
 * identified the card through sdBadFile and sdPeripheralInit. */
void Board_sd2Mcu(void)
{
  bringUps++;
  shimmerStatus.sdPowerOn = 1;
  shimmerStatus.sdBadFile = bringUpFails;
  shimmerStatus.sdPeripheralInit = !bringUpFails;
  if (disconnectDuringBringUp)
  {
    /* The ISR's release runs now, and finds nothing taken yet */
    shimmerStatus.btConnected = 0;
    ShimSdFileTransfer_reset();
  }
}

uint8_t LogAndStream_checkSdInSlot(void)
{
  shimmerStatus.sdInserted = 1;
  return 1;
}

/* ---- the fake card: free space only -------------------------------------- */

static FATFS fakeFs;
static uint32_t getFreeCalls;

FRESULT f_getfree(const TCHAR *path, DWORD *nclst, FATFS **fatfs)
{
  (void) path;
  getFreeCalls++;
  fakeFs.csize = 64;
  fakeFs.n_fatent = 2 + 1000;
  *nclst = 500;
  *fatfs = &fakeFs;
  return FR_OK;
}

/* Reached only by paths this suite does not drive */
FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode)
{
  (void) fp;
  (void) path;
  (void) mode;
  return FR_NO_FILE;
}

FRESULT f_close(FIL *fp)
{
  (void) fp;
  return FR_OK;
}

FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br)
{
  (void) fp;
  (void) buff;
  (void) btr;
  *br = 0;
  return FR_DISK_ERR;
}

FRESULT f_lseek(FIL *fp, FSIZE_t ofs)
{
  (void) fp;
  (void) ofs;
  return FR_DISK_ERR;
}

FRESULT f_opendir(DIR *dp, const TCHAR *path)
{
  (void) dp;
  (void) path;
  return FR_NO_PATH;
}

FRESULT f_closedir(DIR *dp)
{
  (void) dp;
  return FR_OK;
}

FRESULT f_readdir(DIR *dp, FILINFO *fno)
{
  (void) dp;
  (void) fno;
  return FR_DISK_ERR;
}

FRESULT f_stat(const TCHAR *path, FILINFO *fno)
{
  (void) path;
  (void) fno;
  return FR_NO_FILE;
}

FRESULT f_unlink(const TCHAR *path)
{
  (void) path;
  return FR_DENIED;
}

/* ---- the BT side, which this suite never reaches ------------------------- */

uint16_t gBtReplyPendingLen;

uint16_t ShimBt_getSpaceInBtTxBuf(void)
{
  return 0;
}

uint8_t ShimBt_writeToTxBufAndSend(uint8_t *buf, uint16_t len, btResponseType responseType)
{
  (void) buf;
  (void) len;
  (void) responseType;
  return 0;
}

uint8_t ShimTask_NORM_set(TaskId_t task_id)
{
  (void) task_id;
  return 1;
}

uint32_t platform_crcData16(uint8_t *buf, uint16_t len)
{
  (void) buf;
  (void) len;
  return 0;
}

/* ---- helpers ------------------------------------------------------------- */

/* An undocked, idle unit with a connection open and the card as given */
static void unitIdleUndocked(uint8_t cardOn)
{
  hostStub_reset();
  shimmerStatus.sdOwner = SD_OWNER_MCU;
  shimmerStatus.sdInserted = 1;
  shimmerStatus.btConnected = 1;
  shimmerStatus.sdPowerOn = cardOn;
  shimmerStatus.sdPeripheralInit = cardOn;

  railOns = 0;
  railOffs = 0;
  bringUps = 0;
  bringUpFails = 0;
  disconnectDuringBringUp = 0;
  getFreeCalls = 0;

  ShimSdFileTransfer_init();
}

/* One SD_FREE_SPACE command; its status byte */
static uint8_t freeSpaceStatus(void)
{
  uint8_t rsp[16];
  uint16_t len = ShimSdFileTransfer_buildFreeSpaceRsp(rsp);
  expectU("free-space response length", len, 10);
  return rsp[1];
}

/* The link drops, as the CYW20820 reports it */
static void disconnect(void)
{
  shimmerStatus.btConnected = 0;
  ShimSdFileTransfer_reset();
}

/* ---- the cases ----------------------------------------------------------- */

static void test_a_card_found_on_stays_on(void)
{
  testCase("a card the undock left on stays on after a transfer session");
  unitIdleUndocked(1);

  expectU("the command is answered", freeSpaceStatus(), SD_FT_STATUS_OK);
  expectU("the card was read", getFreeCalls, 1);
  expectU("no bring-up for a card that is on", bringUps, 0);

  disconnect();
  expectU("the release left the rail alone", railOffs, 0);
  expectU("the card is still on", shimmerStatus.sdPowerOn, 1);
}

static void test_a_card_found_off_is_brought_up_and_put_back(void)
{
  testCase("a card found off gets the full bring-up, and is off again after");
  unitIdleUndocked(0);

  expectU("the command is answered", freeSpaceStatus(), SD_FT_STATUS_OK);
  expectU("one full bring-up", bringUps, 1);
  expectU("not the rail alone", railOns, 0);

  /* A second command in the same session finds the card on, and owns it */
  expectU("a second command is answered", freeSpaceStatus(), SD_FT_STATUS_OK);
  expectU("still one bring-up", bringUps, 1);

  disconnect();
  expectU("the release switched it off", railOffs, 1);
  expectU("the card is off", shimmerStatus.sdPowerOn, 0);

  /* The next session brings it up again, rather than restoring the rail */
  shimmerStatus.btConnected = 1;
  expectU("the next session's command is answered", freeSpaceStatus(), SD_FT_STATUS_OK);
  expectU("a second full bring-up", bringUps, 2);
  expectU("never the rail alone", railOns, 0);
}

static void test_a_disconnect_during_the_bring_up(void)
{
  testCase("a disconnect during the bring-up still releases the card");
  unitIdleUndocked(0);
  disconnectDuringBringUp = 1;

  expectU("the command reports the card unavailable", freeSpaceStatus(),
      SD_FT_STATUS_SD_UNAVAILABLE);
  expectU("one bring-up", bringUps, 1);
  expectU("released from the task, once", railOffs, 1);
  expectU("the card is off", shimmerStatus.sdPowerOn, 0);
  expectU("the card was not read", getFreeCalls, 0);
}

static void test_a_failed_bring_up(void)
{
  testCase("a card that does not come up is reported, and released after");
  unitIdleUndocked(0);
  bringUpFails = 1;

  expectU("the command reports the card unavailable", freeSpaceStatus(),
      SD_FT_STATUS_SD_UNAVAILABLE);
  expectU("the card was not read", getFreeCalls, 0);

  disconnect();
  expectU("the release switched it off", railOffs, 1);
}

static void test_docked_and_busy_leave_the_card_alone(void)
{
  testCase("docked, on USB or sensing: refused, and the power left alone");

  unitIdleUndocked(0);
  shimmerStatus.docked = 1;
  expectU("docked: unavailable", freeSpaceStatus(), SD_FT_STATUS_SD_UNAVAILABLE);
  disconnect();
  expectU("docked: no bring-up", bringUps, 0);
  expectU("docked: no rail switched", railOns + railOffs, 0);

  unitIdleUndocked(0);
  shimmerStatus.usbPluggedIn = 1;
  expectU("on USB: unavailable", freeSpaceStatus(), SD_FT_STATUS_SD_UNAVAILABLE);
  disconnect();
  expectU("on USB: no bring-up", bringUps, 0);
  expectU("on USB: no rail switched", railOns + railOffs, 0);

  unitIdleUndocked(1);
  shimmerStatus.sensing = 1;
  expectU("sensing: busy", freeSpaceStatus(), SD_FT_STATUS_BUSY);
  disconnect();
  expectU("sensing: no bring-up", bringUps, 0);
  expectU("sensing: no rail switched", railOns + railOffs, 0);
  expectU("sensing: the card is still on", shimmerStatus.sdPowerOn, 1);
}

int main(void)
{
  printf("SD file transfer: card power ownership (Shimmer3R)\n\n");

  test_a_card_found_on_stays_on();
  test_a_card_found_off_is_brought_up_and_put_back();
  test_a_disconnect_during_the_bring_up();
  test_a_failed_bring_up();
  test_docked_and_busy_leave_the_card_alone();

  hostTestSilenceUnused();
  return hostTestReport("sd_file_transfer");
}

#endif /* SHIMMER_HOST_TEST */
