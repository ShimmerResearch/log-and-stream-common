/*
 * shimmer_fwu_session.h
 *
 * DEV-699: the firmware's side of an update. It receives a new image into the
 * slot the firmware is not running from, checks it, records it for the boot
 * stage to try, and confirms a trial once the firmware has proved healthy. It
 * knows nothing of the link: the dock (USB) and Bluetooth command handlers
 * both call it, and docs/SHIMMER3R_FIRMWARE_UPDATE.md section 7 describes the
 * commands.
 *
 * Everything it touches outside this file comes through fwu_session_platform_t,
 * so the host tests run it against a simulated flash.
 */

#ifndef SHIMMER_FWU_SESSION_H
#define SHIMMER_FWU_SESSION_H

#include <stdbool.h>
#include <stdint.h>

#include "shimmer_fwu_records.h"

#define FWU_PROTOCOL_VERSION 1U
#define FWU_LAYOUT_AB_SLOTS  1U
#define FWU_START_ARGS_LEN \
  13U /* length 4, major 2, minor 1, patch 1, CRC 4, flags 1 */
#define FWU_DATA_HEADER_LEN      4U /* offset */
#define FWU_STATUS_REPLY_LEN     13U
#define FWU_CAPABILITY_REPLY_LEN 12U
#define FWU_SESSION_TIMEOUT_S    60U /* a session whose link has gone quiet ends */
#define FWU_RESET_DELAY_S \
  2U /* after a successful End, time for the reply to go */
/* the most the reset after End waits for the host to leave the USB drive
 * alone (or the dock to give back the SD card), so a PC that keeps touching
 * it cannot hold the update for ever */
#define FWU_RESET_DRIVE_WAIT_S      60U
/* the restart for the records and a held reboot wait this long after the last
 * update command, so the reply to it goes out first (the main loop sends it) */
#define FWU_RESTART_QUIET_S         5U
/* Install refused below this charge (percent) unless on external power.
 * Changeable at run time with ShimFwu_sessionSetMinBatteryPercent(). */
#define FWU_MIN_BATTERY_PERCENT     40U

/* The oldest firmware these commands install, whatever the Start flags say:
 * the first release with the boot stage. A release from before it starts at
 * 0x08000000, so it cannot run from a slot, and it is the boot stage's own
 * place it would take. ST's bootloader and the dock, the recovery routes, have
 * no such limit. Set to the version of the first boot-stage release when it is
 * cut; raise it if a later boot stage needs something older firmware lacks. */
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

/* The result of the last command, in every status reply. The values are the
 * same as the copy-install layout's, so a host reads both alike. */
typedef enum
{
  FWU_OK = 0,
  FWU_BUSY = 1, /* Start or Abort after End: nothing changed, the install is
                 * recorded and the unit restarts about 2 s after End */
  FWU_REFUSED_SENSING = 2, /* logging or streaming */
  FWU_REFUSED_OTHER_LINK = 3,
  FWU_REFUSED_TOO_LARGE = 4,
  FWU_REFUSED_OLDER = 5,
  FWU_REFUSED_BATTERY = 6,
  FWU_REFUSED_ON_TRIAL = 7, /* the running firmware is itself on trial */
  FWU_BAD_OFFSET = 8,       /* the status reply carries the offset expected */
  FWU_BAD_LENGTH = 9,
  FWU_MISMATCH = 10, /* a repeated block differs from what was written */
  FWU_FLASH_ERROR = 11,
  FWU_NO_SESSION = 12,
  FWU_BAD_IMAGE = 13, /* header, length or CRC check failed */
  FWU_RECORDS_FULL = 14,
  FWU_REFUSED_BELOW_FLOOR = 15, /* older than FWU_MIN_IMAGE_VERSION */
  FWU_REFUSED_WRONG_SLOT = 16,  /* the build for the slot the unit runs from */
} fwu_result_code_t;

typedef enum
{
  FWU_SESSION_IDLE = 0,
  FWU_SESSION_RECEIVING = 2,
  FWU_SESSION_VERIFIED = 3, /* trial recorded, reset coming */
} fwu_session_state_t;

typedef struct
{
  const fwu_flash_ops_t *flash;
  bool (*isSensing)(void);     /* logging or streaming */
  bool (*externalPower)(void); /* USB power or docked */
  uint16_t (*batteryMv)(void);
  void (*reset)(void);             /* restart the chip, into the boot stage */
  fwu_slot_t (*runningSlot)(void); /* the slot the firmware was linked for */
  /* a record would not write: ask the boot stage to compact the records at
   * the next reset (the firmware never compacts them itself) */
  void (*recordWriteFailed)(void);
  /* a CONFIRM or RESULT that would not write: hand it to the boot stage, which
   * writes it after the compaction (FWU_PENDING_..., shimmer_fwu_handoff.h) */
  void (*keepRecord)(uint32_t pendingRecord);
  /* after a record would not write, once no session is open and nothing is
   * sensing: restart, so the boot stage compacts without a power cycle. The
   * platform may decline (a compaction already failed at this start). */
  void (*restartForRecords)(void);
  /* the host has left the USB drive alone long enough (or there is no USB):
   * a reset now cuts none of its writes */
  bool (*usbDriveIdle)(void);
  /* the dock has the SD card: its PC may be writing it */
  bool (*dockHasCard)(void);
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
 * Status (13 bytes): session state, result of the last command, next offset
 * expected (4), result of the last update (fwu_result_t), running state
 * (0 confirmed, 1 on trial, 2 unknown), running version major (2), minor,
 * patch, and how the last successful update came (fwu_route_t: 1 USB, 2
 * Bluetooth, 3 ST's bootloader, 4 the dock, 0 none known).
 *
 * Capability (12 bytes): protocol version, layout (1 = A/B slots), boot stage
 * version (2), largest image (4), largest data block on this link (2), the
 * running slot (1 = A, 2 = B: the host sends the build for the other one),
 * reserved (0). */
uint16_t ShimFwu_sessionStatus(uint8_t *dst);
uint16_t ShimFwu_sessionCapability(uint8_t *dst, uint16_t maxBlock);

/* Where the boot stage keeps its version: a magic word and the version, right
 * after its vector table */
#define FWU_BOOT_VERSION_ADDR  0x08000040UL
#define FWU_BOOT_VERSION_MAGIC 0x544F4F42UL /* "BOOT" */

/* Once a second: the session timeout, the reset after End, and the restart
 * after a record would not write */
void ShimFwu_sessionTick1s(void);
/* A session is open (receiving, or installed with the reset coming): the
 * firmware must not reset the chip for anything else meanwhile */
bool ShimFwu_sessionActive(void);
/* A reboot that must not cut a session (the Bluetooth reboots): done by the
 * tick once no session is open and nothing is sensing. Safe from an
 * interrupt. */
void ShimFwu_sessionRebootWhenIdle(void);
/* When the firmware reaches its healthy point: confirms a trial of this image */
void ShimFwu_sessionHealthy(void);

void ShimFwu_sessionSetMinBatteryPercent(uint8_t percent);
/* Battery voltage for a charge, by the curve the Java driver uses
 * (ShimmerBattStatusDetails.battPercentageToBattVoltage), so the limit matches
 * the percentage Consensys shows. */
uint16_t ShimFwu_batteryPercentToMv(uint8_t percent);

#endif /* SHIMMER_FWU_SESSION_H */
