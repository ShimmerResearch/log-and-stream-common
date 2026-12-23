/*
 * shimmer_fwu_session.h
 *
 * DEV-699: the firmware's side of an update. It receives a new image into the
 * free holding area, checks it, records it for the boot stage to install, and
 * confirms a trial once the firmware has proved healthy. It knows nothing of
 * the link: the dock (USB) and Bluetooth command handlers both call it, and
 * docs/SHIMMER3R_FIRMWARE_UPDATE.md section 7 describes the commands.
 *
 * Everything it touches outside this file comes through fwu_session_platform_t,
 * so the host tests run it against a simulated flash.
 */

#ifndef SHIMMER_FWU_SESSION_H
#define SHIMMER_FWU_SESSION_H

#include <stdbool.h>
#include <stdint.h>

#include "shimmer_fwu_records.h"

#define FWU_PROTOCOL_VERSION    1U
#define FWU_LAYOUT_COPY_INSTALL 2U
#define FWU_START_ARGS_LEN \
  13U /* length 4, major 2, minor 1, patch 1, CRC 4, flags 1 */
#define FWU_DATA_HEADER_LEN      4U /* offset */
#define FWU_STATUS_REPLY_LEN     12U
#define FWU_CAPABILITY_REPLY_LEN 12U
/* a session whose link has gone quiet ends. Any command from the session's
 * own link keeps it, Status included, and so does sensing, which turns USB off
 * until it stops */
#define FWU_SESSION_TIMEOUT_S    60U
#define FWU_RESET_DELAY_S \
  2U /* after a successful End, time for the reply to go */
/* The firmware's own restarts (the one after End, the one so the boot stage
 * compacts the records) wait for a quiet unit: this long since the last update
 * command, so its reply has gone (the restart for the records, and the
 * firmware's other planned resets: ShimFwu_updateCommandRecent()) ... */
#define FWU_RESTART_QUIET_S         5U
/* ... and this long since external power came or went, so a host that has just
 * found the unit (and opens its drive) is not cut off */
#define FWU_RESTART_POWER_STABLE_S  10U
/* The reset after End waits at most this long for a host to stop using the
 * card: a host that keeps reading the drive cannot hold the update back for
 * ever. The restart for a compaction and the Bluetooth reboots have no such
 * limit. */
#define FWU_RESTART_CARD_WAIT_MAX_S 60U
/* A battery reading is trusted only this long after external power went: a
 * battery just off charge reads high */
#define FWU_BATTERY_SETTLE_S        60U
/* Install refused below this charge (percent) unless on external power, and in
 * the first FWU_BATTERY_SETTLE_S after external power went. Changeable at run
 * time with ShimFwu_sessionSetMinBatteryPercent(). The same limit holds back
 * the reset after End if external power has gone by then. */
#define FWU_MIN_BATTERY_PERCENT     40U

/* The oldest firmware these commands install, whatever the Start flags say:
 * the first release with the boot stage. A release from before it starts at
 * 0x08000000, so it cannot run from the app slot, and it is the boot stage's
 * own place it would take. ST's bootloader and the dock, the recovery routes,
 * have no such limit. v1.01.031, as decided for both layouts (22 December
 * 2026). v1.01.031 and v1.01.032 are releases without a boot stage that still
 * pass the floor; they have no image header, so End refuses them anyway. Set
 * it to the first boot-stage release's version when that release is cut, and
 * raise it if a later boot stage needs something older firmware lacks. */
#define FWU_MIN_IMAGE_VERSION_MAJOR 1U
#define FWU_MIN_IMAGE_VERSION_MINOR 1U
#define FWU_MIN_IMAGE_VERSION_PATCH 31U

/* Start flags */
#define FWU_START_FLAG_ALLOW_OLDER  0x01U /* down to FWU_MIN_IMAGE_VERSION */

/* Which link a command came in on. A session belongs to the link that started
 * it. */
typedef enum
{
  FWU_LINK_USB = 1,
  FWU_LINK_BLUETOOTH = 2,
} fwu_link_t;

/* The result of the last command, in every status reply */
typedef enum
{
  FWU_OK = 0,
  /* Start: making the backup copy, send Start again. Start or Abort after End:
   * nothing changed, the install is recorded and the unit restarts about 2 s
   * after End, once quiet (section 7.3 of the update doc) */
  FWU_BUSY = 1,
  FWU_REFUSED_SENSING = 2, /* logging or streaming */
  FWU_REFUSED_OTHER_LINK = 3,
  FWU_REFUSED_TOO_LARGE = 4,
  FWU_REFUSED_OLDER = 5,
  FWU_REFUSED_BATTERY = 6,
  FWU_REFUSED_ON_TRIAL = 7, /* the running firmware is itself on trial */
  FWU_BAD_OFFSET = 8,       /* the status reply carries the offset expected */
  FWU_BAD_LENGTH = 9,
  FWU_MISMATCH = 10, /* a repeated block differs from what was written */
  /* a flash write or erase failed: the download (or the backup) is given up.
   * Send Start again: it begins from offset 0, on freshly erased pages. Nothing
   * restarts. */
  FWU_FLASH_ERROR = 11,
  FWU_NO_SESSION = 12,
  FWU_BAD_IMAGE = 13, /* header, vectors, length or CRC check failed at End */
  /* the records need the boot stage first (nearly full, a record that would
   * not write, or a running image they do not confirm): the unit restarts for
   * it by itself once it is quiet (no command for FWU_RESTART_QUIET_S, nothing
   * sensing, the drive not in use). Start again after the restart. */
  FWU_RECORDS_FULL = 14,
  FWU_REFUSED_BELOW_FLOOR = 15, /* older than FWU_MIN_IMAGE_VERSION */
  /* 16 is option 1's (the wrong slot's build), 17 Bluetooth's (a bad command
   * check): not used here */
  /* a lasting flash fault: a holding area failed twice since this start, or
   * both did, or the boot stage could not compact the records. This unit
   * cannot be updated over this link until it is restarted (a power cycle),
   * and if the fault stays, until it is reflashed through ST's bootloader or
   * the dock. */
  FWU_FLASH_FAULT = 18,
} fwu_result_code_t;

typedef enum
{
  FWU_SESSION_IDLE = 0,
  FWU_SESSION_BACKUP = 1, /* copying the running firmware to a holding area */
  FWU_SESSION_RECEIVING = 2,
  FWU_SESSION_VERIFIED = 3, /* install recorded, reset coming */
} fwu_session_state_t;

typedef struct
{
  const fwu_flash_ops_t *flash;
  bool (*isSensing)(void);     /* logging or streaming */
  bool (*externalPower)(void); /* USB power or docked */
  uint16_t (*batteryMv)(void);
  void (*queueRun)(void); /* have ShimFwu_sessionRun() called from a task */
  void (*reset)(void);    /* restart the chip, into the boot stage */
  /* a record would not write: ask the boot stage to compact the records at
   * the next reset (the firmware never compacts them itself) */
  void (*recordWriteFailed)(void);
  /* a CONFIRM or RESULT that would not write: hand it to the boot stage, which
   * writes it after the compaction (FWU_PENDING_..., shimmer_fwu_handoff.h) */
  void (*keepRecord)(uint32_t pendingRecord);
  /* a host is using the SD card: the USB drive was read or written in the
   * last few seconds, a Bluetooth file transfer is running, or the dock owns
   * the card. The firmware's own restarts wait for it. */
  bool (*hostUsingCard)(void);
  /* the boot stage did not serve the compaction asked for before this start:
   * restarting for it again would not help (the session answers 18) */
  bool (*compactionFailed)(void);
} fwu_session_platform_t;

void ShimFwu_sessionInit(const fwu_session_platform_t *platform);

/* The commands. args point at the command's payload. Each returns the result
 * code and leaves the status reply ready for ShimFwu_sessionStatus(). */
fwu_result_code_t ShimFwu_sessionStart(fwu_link_t link, const uint8_t *args);
fwu_result_code_t ShimFwu_sessionData(fwu_link_t link, const uint8_t *args, uint16_t argsLen);
fwu_result_code_t ShimFwu_sessionEnd(fwu_link_t link);
fwu_result_code_t ShimFwu_sessionAbort(fwu_link_t link);

/* Replies, written to dst; each returns its length.
 *
 * Status (12 bytes): session state, result of the last command, next offset
 * expected (4; 0 once no download is open), result of the last update
 * (fwu_result_t; back to 0 when a new download starts, so after the restart it
 * is this update's; FWU_STATUS_INSTALL_PENDING while an install is recorded and
 * not yet done), running state (0 confirmed, 1 on trial, 2 unknown), running
 * version major (2), minor, patch. A Status from the session's own link keeps
 * the session alive.
 *
 * Capability (12 bytes): protocol version, layout (2 = copy-install), boot
 * stage version (2), largest image (4), largest data block on this link (2),
 * flags (0), reserved (0). */
uint16_t ShimFwu_sessionStatus(fwu_link_t link, uint8_t *dst);
uint16_t ShimFwu_sessionCapability(uint8_t *dst, uint16_t maxBlock);

/* Where the boot stage keeps its version: a magic word and the version, right
 * after its vector table */
#define FWU_BOOT_VERSION_ADDR      0x08000040UL
#define FWU_BOOT_VERSION_MAGIC     0x544F4F42UL /* "BOOT" */
/* Status byte 6 while an install is recorded and the boot stage has not done
 * it yet (it could not write its records at the last reset): the unit restarts
 * to do it once quiet. Not a record value. */
#define FWU_STATUS_INSTALL_PENDING 4U

/* From a task: the backup copy, a page at a time, then its check, a few pages
 * at a time */
void ShimFwu_sessionRun(void);
/* Once a second: the session timeout, the reset after End, and the restart
 * after a record would not write */
void ShimFwu_sessionTick1s(void);
/* A session is open (backup, receiving, or installed with the reset coming):
 * the firmware must not reset the chip for anything else meanwhile */
bool ShimFwu_sessionActive(void);
/* A reset now would cost the update something: a session is open, or the
 * running image is on trial and not yet healthy (every start of a trial
 * counts, so a reset could roll back a good update). The firmware's other
 * planned resets (the Bluetooth reboots) wait while this is true. */
bool ShimFwu_resetMustWait(void);
/* An update command (any but Status) came less than FWU_RESTART_QUIET_S ago,
 * so its reply may not have gone yet: the firmware's other planned resets (the
 * Bluetooth reboots) wait until this is false too. False at start-up, and long
 * before a session times out. */
bool ShimFwu_updateCommandRecent(void);
/* When the firmware reaches its healthy point: confirms a trial of this image */
void ShimFwu_sessionHealthy(void);

void ShimFwu_sessionSetMinBatteryPercent(uint8_t percent);
/* Battery voltage for a charge, by the curve the Java driver uses
 * (ShimmerBattStatusDetails.battPercentageToBattVoltage), so the limit matches
 * the percentage Consensys shows. */
uint16_t ShimFwu_batteryPercentToMv(uint8_t percent);

#endif /* SHIMMER_FWU_SESSION_H */
