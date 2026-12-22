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
 * The transfer now holds the card for its session (SDCard/shimmer_sd_power.h,
 * linked here as it is): the undock holds a card it left on, so the release
 * switches off only a card the session found off and powered itself.
 * test_a_card_found_on_stays_on fails on the old code.
 *
 * AND WHERE THE RELEASE RUNS (DEV-1746). The disconnect reaches the module from
 * the UART ISR, where neither FatFs nor the SDMMC HAL may run: FatFs is not
 * reentrant, and the ISR can land in the middle of the task loop's own FatFs
 * call. The ISR now only flags the release; the task loop closes the file and
 * switches the card off, unmounted and de-initialised. The fakes below record
 * any FatFs or power call made while the suite is "in the ISR".
 * test_the_disconnect_only_flags_the_release fails on the old code.
 *
 * The card is a fake: the transfer asks it for its free space, and opens and
 * reads one file, which is enough to run the access check that owns the power
 * and a window that holds the file open. Board_sd2Mcu(), Board_setSdPower()
 * and LogAndStream_sdPowerOffForMcu() are counted, not run; the holds module
 * between them and the transfer is the real one.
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

static uint32_t railOns;   /* Board_setSdPower(1) */
static uint32_t railOffs;  /* Board_setSdPower(0) */
static uint32_t bringUps;  /* Board_sd2Mcu() */
static uint32_t powerOffs; /* LogAndStream_sdPowerOffForMcu() */
/* Set to have the next bring-up fail, as MX_SDMMC1_SD_Init() does when the
 * card does not identify: sdBadFile left set, sdPeripheralInit clear. */
static uint8_t bringUpFails;
/* Set to have the link drop while the next bring-up blocks, as a disconnect
 * landing in its few hundred ms of HAL_Delay does. */
static uint8_t disconnectDuringBringUp;

/* Set while the suite plays the UART ISR's part. Every FatFs and power call
 * the fakes see while it is set is counted here, and must stay at zero. */
static uint8_t inIsr;
static uint32_t isrViolations;

/* The link drops, as the CYW20820 reports it: from the UART ISR */
static void disconnectFromIsr(void)
{
  shimmerStatus.btConnected = 0;
  inIsr = 1;
  ShimSdFileTransfer_onBtDisconnect();
  inIsr = 0;
}

void Board_setSdPower(uint8_t state)
{
  isrViolations += inIsr;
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

/* As the firmware's: unmount, SDMMC1 de-init, then the rail */
void LogAndStream_sdPowerOffForMcu(void)
{
  isrViolations += inIsr;
  powerOffs++;
  shimmerStatus.sdPowerOn = 0;
  shimmerStatus.sdPeripheralInit = 0;
}

/* As the Shimmer3R's: it ends with the card powered, and reports whether it
 * identified the card through sdBadFile and sdPeripheralInit. */
void Board_sd2Mcu(void)
{
  isrViolations += inIsr;
  bringUps++;
  shimmerStatus.sdPowerOn = 1;
  shimmerStatus.sdBadFile = bringUpFails;
  shimmerStatus.sdPeripheralInit = !bringUpFails;
  if (disconnectDuringBringUp)
  {
    disconnectDuringBringUp = 0;
    disconnectFromIsr();
  }
}

uint8_t LogAndStream_checkSdInSlot(void)
{
  shimmerStatus.sdInserted = 1;
  return 1;
}

/* ---- the fake card: free space, and one readable file -------------------- */

static FATFS fakeFs;
static uint32_t getFreeCalls;
static uint8_t fileExists;           /* f_open() finds the file */
static uint32_t fCloses;             /* f_close() */
static uint8_t disconnectDuringRead; /* the link drops during the next f_read() */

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

FRESULT f_open(FIL *fp, const TCHAR *path, BYTE mode)
{
  (void) path;
  (void) mode;
  isrViolations += inIsr;
  memset(fp, 0, sizeof(*fp));
  return fileExists ? FR_OK : FR_NO_FILE;
}

FRESULT f_close(FIL *fp)
{
  (void) fp;
  isrViolations += inIsr;
  fCloses++;
  return FR_OK;
}

/* A file longer than any window here: every read is filled */
FRESULT f_read(FIL *fp, void *buff, UINT btr, UINT *br)
{
  isrViolations += inIsr;
  memset(buff, 0x5A, btr);
  fp->fptr += btr;
  *br = btr;
  if (disconnectDuringRead)
  {
    disconnectDuringRead = 0;
    disconnectFromIsr();
  }
  return FR_OK;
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

/* ---- the BT side ---------------------------------------------------------- */

uint16_t gBtReplyPendingLen;
static uint16_t txSpace;       /* what the TX ring reports free */
static uint32_t framesPushed;  /* data and status frames sent */
static uint32_t transferTasks; /* TASK_SD_FILE_TRANSFER scheduled */

uint16_t ShimBt_getSpaceInBtTxBuf(void)
{
  return txSpace;
}

uint8_t ShimBt_writeToTxBufAndSend(uint8_t *buf, uint16_t len, btResponseType responseType)
{
  (void) buf;
  (void) len;
  (void) responseType;
  framesPushed++;
  return 0;
}

uint8_t ShimTask_NORM_set(TaskId_t task_id)
{
  if (task_id == TASK_SD_FILE_TRANSFER)
  {
    transferTasks++;
  }
  return 1;
}

uint32_t platform_crcData16(uint8_t *buf, uint16_t len)
{
  (void) buf;
  (void) len;
  return 0;
}

/* ---- helpers ------------------------------------------------------------- */

/* An undocked, idle unit with a connection open and the card as given. A card
 * that is on is one the undock brought up, and holds (SD_HOLD_UNDOCKED). One
 * that is off was inserted after the undock, or switched off by an earlier
 * session's release: nothing holds it. */
static void unitIdleUndocked(uint8_t cardOn)
{
  hostStub_reset();
  shimmerStatus.sdOwner = SD_OWNER_MCU;
  shimmerStatus.sdInserted = 1;
  shimmerStatus.btConnected = 1;
  shimmerStatus.sdPowerOn = cardOn;
  shimmerStatus.sdPeripheralInit = cardOn;
  ShimSdPower_init();
  if (cardOn)
  {
    ShimSdPower_acquire(SD_HOLD_UNDOCKED);
  }

  railOns = 0;
  railOffs = 0;
  bringUps = 0;
  powerOffs = 0;
  bringUpFails = 0;
  disconnectDuringBringUp = 0;
  inIsr = 0;
  isrViolations = 0;
  getFreeCalls = 0;
  fileExists = 0;
  fCloses = 0;
  disconnectDuringRead = 0;
  txSpace = 0;
  framesPushed = 0;
  transferTasks = 0;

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

/* The link drops, and the task loop then runs the task the ISR scheduled */
static void disconnect(void)
{
  disconnectFromIsr();
  ShimSdFileTransfer_run();
}

/* An SD_FILE_READ of a window of the given length from offset 0, then the task
 * pass it schedules. With no room in the TX ring the pass opens the file and
 * stops there, holding it open, as a window does while the host drains it. */
static void readWindow(uint32_t windowLen)
{
  static const char path[] = "/data/f.bin";
  uint8_t args[11 + sizeof(path)];

  memset(args, 0, sizeof(args));
  args[4] = (uint8_t) windowLen;
  args[5] = (uint8_t) (windowLen >> 8);
  args[6] = (uint8_t) (windowLen >> 16);
  args[7] = (uint8_t) (windowLen >> 24);
  args[10] = (uint8_t) (sizeof(path) - 1U);
  memcpy(&args[11], path, sizeof(path) - 1U);

  ShimSdFileTransfer_startRead(args);
  ShimSdFileTransfer_run();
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
  expectU("the release left the card alone", powerOffs + railOffs, 0);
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
  expectU("the release switched it off", powerOffs, 1);
  expectU("unmounted and de-initialised, not just the rail", railOffs, 0);
  expectU("the card is off", shimmerStatus.sdPowerOn, 0);
  expectU("nothing ran in the ISR", isrViolations, 0);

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
  expectU("released from the task, once", powerOffs, 1);
  expectU("the card is off", shimmerStatus.sdPowerOn, 0);
  expectU("the card was not read", getFreeCalls, 0);
  expectU("nothing ran in the ISR", isrViolations, 0);

  /* The task the disconnect scheduled finds nothing left to do */
  ShimSdFileTransfer_run();
  expectU("still released once", powerOffs, 1);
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
  expectU("the release switched it off", powerOffs, 1);
}

static void test_docked_and_busy_leave_the_card_alone(void)
{
  testCase("docked, on USB or sensing: refused, and the power left alone");

  unitIdleUndocked(0);
  shimmerStatus.docked = 1;
  expectU("docked: unavailable", freeSpaceStatus(), SD_FT_STATUS_SD_UNAVAILABLE);
  disconnect();
  expectU("docked: no bring-up", bringUps, 0);
  expectU("docked: no rail switched", railOns + railOffs + powerOffs, 0);

  unitIdleUndocked(0);
  shimmerStatus.usbPluggedIn = 1;
  expectU("on USB: unavailable", freeSpaceStatus(), SD_FT_STATUS_SD_UNAVAILABLE);
  disconnect();
  expectU("on USB: no bring-up", bringUps, 0);
  expectU("on USB: no rail switched", railOns + railOffs + powerOffs, 0);

  unitIdleUndocked(1);
  shimmerStatus.sensing = 1;
  expectU("sensing: busy", freeSpaceStatus(), SD_FT_STATUS_BUSY);
  disconnect();
  expectU("sensing: no bring-up", bringUps, 0);
  expectU("sensing: no rail switched", railOns + railOffs + powerOffs, 0);
  expectU("sensing: the card is still on", shimmerStatus.sdPowerOn, 1);
}

static void test_the_disconnect_only_flags_the_release(void)
{
  testCase("the disconnect only flags the release; the task loop does it");
  unitIdleUndocked(0);
  fileExists = 1;

  readWindow(4096);
  expectU("the window brought the card up", bringUps, 1);
  expectU("and holds the file open", fCloses, 0);

  transferTasks = 0;
  disconnectFromIsr();
  expectU("no FatFs or power call in the ISR", isrViolations, 0);
  expectU("the file is still open", fCloses, 0);
  expectU("the card is still on", shimmerStatus.sdPowerOn, 1);
  expectU("the task is scheduled to release it", transferTasks, 1);

  ShimSdFileTransfer_run();
  expectU("the task closed the file", fCloses, 1);
  expectU("and switched the card off, unmounted", powerOffs, 1);
  expectU("not just the rail", railOffs, 0);
  expectU("the card is off", shimmerStatus.sdPowerOn, 0);
}

static void test_a_waiting_release_is_done_before_the_next_session(void)
{
  testCase("a release still waiting is done before the next session's command");
  unitIdleUndocked(0);

  expectU("the command is answered", freeSpaceStatus(), SD_FT_STATUS_OK);
  disconnectFromIsr();

  /* The link is back before the task loop has run the release */
  shimmerStatus.btConnected = 1;
  expectU("the next session's command is answered", freeSpaceStatus(), SD_FT_STATUS_OK);
  expectU("the old session's card was released first", powerOffs, 1);
  expectU("and brought up again for this one", bringUps, 2);
  expectU("the card is on", shimmerStatus.sdPowerOn, 1);

  /* The release the old disconnect scheduled is spent: this session's card
   * stays on until its own link drops */
  ShimSdFileTransfer_run();
  expectU("this session's card is still on", shimmerStatus.sdPowerOn, 1);
  expectU("still one release", powerOffs, 1);

  disconnect();
  expectU("released at this session's end", powerOffs, 2);
}

static void test_no_frame_after_a_disconnect_mid_read(void)
{
  testCase("a disconnect during a read: no frame pushed after it");
  unitIdleUndocked(1);
  fileExists = 1;
  txSpace = 0xFFFF;
  disconnectDuringRead = 1;

  readWindow(4096);
  expectU("no frame pushed for a host that has gone", framesPushed, 0);
  expectU("the file is still open", fCloses, 0);
  expectU("no FatFs or power call in the ISR", isrViolations, 0);

  ShimSdFileTransfer_run();
  expectU("the task closed the file", fCloses, 1);
  expectU("a card found on stays on", shimmerStatus.sdPowerOn, 1);
  expectU("still no frame", framesPushed, 0);
}

static void test_a_recording_keeps_the_card(void)
{
  testCase(
      "logging started during a session keeps the card through the release");
  unitIdleUndocked(0);

  expectU("the command is answered", freeSpaceStatus(), SD_FT_STATUS_OK);
  expectU("the transfer powered the card", bringUps, 1);

  /* sdLogging alone: the release must not rely on sensing being set too */
  shimmerStatus.sdLogging = 1;
  disconnect();
  expectU("the card is still on", shimmerStatus.sdPowerOn, 1);
  expectU("no release of a card being written", powerOffs + railOffs, 0);
}

int main(void)
{
  printf("SD file transfer: card power ownership (Shimmer3R)\n\n");

  test_a_card_found_on_stays_on();
  test_a_card_found_off_is_brought_up_and_put_back();
  test_a_disconnect_during_the_bring_up();
  test_a_failed_bring_up();
  test_docked_and_busy_leave_the_card_alone();
  test_the_disconnect_only_flags_the_release();
  test_a_waiting_release_is_done_before_the_next_session();
  test_no_frame_after_a_disconnect_mid_read();
  test_a_recording_keeps_the_card();

  hostTestSilenceUnused();
  return hostTestReport("sd_file_transfer");
}

#endif /* SHIMMER_HOST_TEST */
