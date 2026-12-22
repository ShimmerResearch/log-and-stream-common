/*
 * shimmer_sd_power.h
 *
 * Who is using the SD card, and so whether the MCU may switch it off
 * (DEV-1746: the refcounted acquire and release DEV-966 scoped).
 *
 * Every user of the card takes a hold before it touches FatFs, and gives it
 * back when it is done. ShimSdPower_acquire() switches a card that is off on:
 * the full bring-up on a Shimmer3R, the rail on a Shimmer3
 * (LogAndStream_sdPowerOnForMcu()). ShimSdPower_release() switches the card off
 * once nothing holds it: unmounted, and on a Shimmer3R with SDMMC1
 * de-initialised (LogAndStream_sdPowerOffForMcu()).
 *
 * A HOLD IS A BIT, NOT A COUNT. Taking a hold already held, or giving back one
 * not held, changes nothing, so a repeated or missed call can never leave a
 * count that switches the card off under another user. The cost is that a user
 * cannot nest its own hold: code that calls another user's takes a bit of its
 * own, as SD_HOLD_INFO_SYNC does around the sdlog.cfg and calibration files.
 *
 * THE CARD STAYS ON WHILE UNDOCKED, as before. The undock's bring-up takes
 * SD_HOLD_UNDOCKED, and only the dock or USB-C taking the card drops it, so in
 * normal use no release switches the card off. The card is off while undocked
 * in two cases only: a card inserted after the undock, and one a Bluetooth SD
 * file transfer powered and then released. Each user switches such a card on
 * for its own use, and the last one switches it off again. Powering the card
 * on demand, DEV-966's aim, for the undocked idle current (DEV-1404), would
 * mean the undock not taking SD_HOLD_UNDOCKED.
 *
 * KEEPING THE GUARDS. A release switches nothing off while the card is not the
 * MCU's (docked; on a Shimmer3R, USB-C or another sdOwner), or while sensing or
 * logging, whatever the holds say. A user that misses its acquire can then
 * lose the card only when nothing else is going on.
 *
 * Task context only: both calls can block for hundreds of ms and reach FatFs
 * and the SDMMC HAL, neither of which is reentrant. An ISR that needs the card
 * released flags it for the task loop, as the SD file transfer's disconnect
 * does.
 */

#ifndef SHIMMER_SD_POWER_H_
#define SHIMMER_SD_POWER_H_

#include <stdint.h>

/* One bit per user. A new user takes a new bit. */
typedef enum
{
  /* From the undock's bring-up to the dock or USB-C taking the card */
  SD_HOLD_UNDOCKED = 0x0001,
  /* An SD log, from its data file's init to its close */
  SD_HOLD_LOGGING = 0x0002,
  /* A Bluetooth SD file transfer session (Shimmer3R) */
  SD_HOLD_FILE_TRANSFER = 0x0004,
  /* The sdlog.cfg and calibration file sync (undock, log stop, boot), around
   * the two below */
  SD_HOLD_INFO_SYNC = 0x0008,
  /* One sdlog.cfg read, and one write. Two bits: a read can write the file */
  SD_HOLD_CFG_READ = 0x0010,
  SD_HOLD_CFG_WRITE = 0x0020,
  /* One calibration file read or write */
  SD_HOLD_CALIB_FILE = 0x0040,
} sdHold_t;

/* Boot: nothing holds the card */
void ShimSdPower_init(void);

/* Takes the hold, then switches the card on if it is off: see
 * LogAndStream_sdPowerOnForMcu() for when it does nothing */
void ShimSdPower_acquire(sdHold_t hold);

/* Gives the hold back, then switches the card off if nothing holds it and the
 * guards allow (see above). A hold not held changes nothing. */
void ShimSdPower_release(sdHold_t hold);

/* The dock or USB-C has taken the card: every hold goes, and nothing is
 * switched. The hand-over drives the card itself, and a user still running
 * finds it gone through its own sdOwner, docked or USB checks. */
void ShimSdPower_dropAll(void);

/* The holds taken, as a mask of sdHold_t bits */
uint16_t ShimSdPower_holds(void);

#endif /* SHIMMER_SD_POWER_H_ */
