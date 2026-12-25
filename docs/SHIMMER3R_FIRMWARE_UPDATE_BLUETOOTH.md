# Shimmer3R Firmware Update over Bluetooth

Updating a Shimmer3R's firmware over Bluetooth Classic (SPP) or BLE, through
the running firmware and the boot stage, with no dock and no cable. This
document is written so that a host application, ours or a customer's, can
implement the update from it alone.

> **Shimmer3R only, and in development (DEV-1178).** This is the specification
> the firmware is being written to. The commands are not in a release yet. A
> Shimmer3 does not have them: it silently ignores the opcodes.

> **Two boot-stage layouts, one Bluetooth protocol.** The boot stage (DEV-699)
> comes in two layouts, and one will be chosen: **option 1, A/B slots**, and
> **option 2, copy-install**. The Bluetooth commands are the same for both.
> Where the two differ (which image to send, a few reply fields and results),
> this document says so, and the rows for the layout not chosen will be
> removed. The USB side of the same update is in `SHIMMER3R_FIRMWARE_UPDATE.md`
> on the DEV-699 branches, and this document is folded into it once DEV-699
> is merged.

> **Verified against** - the revisions these claims were read from. A pinned
> commit is a citation, not a claim of currency.
>
> - **Update session** (what start, data, end, abort and the replies do):
>   `FwUpdate/option1_ab/` and `FwUpdate/option2_copy/`, copied from the
>   DEV-699 branches of `log-and-stream-common` at `819c347` (option 1) and
>   `981fa20` (option 2).
> - **Bluetooth framing and CRC:** `log-and-stream-common` @ `6be6933`,
>   `Comms/shimmer_bt_uart.c`, `CRC/shimmer_swCrc.c`,
>   [SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md)
>   sections 2.3 and 3.
> - **The Bluetooth OTA commands themselves:** `log-and-stream-common` branch
>   `DEV-1178_bt_ota_fw_update`, `FwUpdate/BT_OTA/shimmer_fwu_bt.{h,c}` and the
>   cases in `Comms/shimmer_bt_uart.c`. Compiled for both layouts, not yet run.
>   See [Still unverified](#12-still-unverified).

**Source references:**

| Layer | File |
|---|---|
| Bluetooth OTA commands: framing, CRC, length check, replies | `FwUpdate/BT_OTA/shimmer_fwu_bt.{h,c}` |
| Opcodes | `Comms/shimmer_bt_uart.h` |
| Command parser and dispatcher | `Comms/shimmer_bt_uart.c` |
| The update session, shared with USB | `FwUpdate/shimmer_fwu_session.h`, selecting `FwUpdate/option1_ab/` or `FwUpdate/option2_copy/` |
| Bluetooth command framing in general | [SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) |

---

## 1. Overview

A host sends the new firmware image to the running firmware in blocks. The
firmware writes them to flash that is not in use, checks the whole image, and
records the install. It then resets, and the boot stage starts the new firmware
on trial. The new firmware confirms itself once it has run for 10 s. If it
never gets there, the boot stage goes back to the previous firmware.

Over Bluetooth this runs through the **same update session as USB**: the same
start, data, end and abort; the same checks on the image, its version and the
battery; the same replies. Only the framing differs.

What a host does, in short:

1. Read the capability (section 4.1). The reply says the update is available
   and which layout the unit has.
2. Pick the image for the unit (section 9) and send start with its length,
   version and CRC-32 (section 4.2).
3. Send the image in blocks of 48 bytes, each at the offset the unit's last
   reply asked for (section 4.3). Resend a block the unit rejects.
4. Send end (section 4.4). The unit resets about 2 s later.
5. Reconnect after about 30 to 40 s and read the status and version
   (section 8.4).

## 2. Transport

- **Classic SPP and BLE carry the same bytes.** The update runs on whichever
  link the host is connected over. Nothing in the commands depends on it.
- **One command at a time.** Send a command, wait for its whole reply, then
  send the next. The Bluetooth parser holds one command at a time, so a command
  sent before the previous one is answered can be lost
  ([protocol](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) section 3.1).
- **Every command fits in one 63-byte write.** The largest, FWU_DATA, is 56
  bytes. This matters on BLE from Windows: with IF820 module firmware
  v1.4.16.16, a write of 64 bytes or more can go unanswered (DEV-1668).
- **Send no other command during an update,** from start until the unit has come
  back after end. Set the reply CRC mode, if wanted, before the capability.
- **No framing, no receive timeout, no resync byte.** The parser reads an
  opcode and then the number of bytes that opcode takes, and waits for them
  however long they take. Only a disconnect and reconnect resets it
  ([protocol](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) section 2.3). This is why
  every update command has a fixed length (section 3), and why a host
  reconnects when a reply does not come (section 8.2).

## 3. Command frame

Every update command is an opcode, a fixed number of bytes, and a CRC-16:

```
[opcode] [fixed payload ...] [CRC low] [CRC high]
```

- **Fixed lengths.** No update command takes its length from the host, so a
  corrupted byte cannot make the parser read too few or too many bytes. The
  lengths are in section 4.
- **CRC-16 on every command,** over every byte before it, the opcode included.
  It is the CRC the rest of the protocol uses
  ([protocol](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) section 3.3): each byte
  through the step below, starting from `0xB0CA`, and **one extra `0x00` byte
  when the length is odd** (it is not sent). It goes on the wire low byte first.

```c
uint16_t crcByte(uint16_t crc, uint8_t b)
{
  crc = (uint8_t) (crc >> 8) | (crc << 8);
  crc ^= b;
  crc ^= (uint8_t) (crc & 0xff) >> 4;
  crc ^= crc << 12;
  crc ^= (crc & 0xff) << 5;
  return crc;
}
```

> `ShimSwCrc_byte` and `ShimSwCrc_calc16`, `CRC/shimmer_swCrc.c`. Check values:
> over `01 02 03 04 05 06 07 08 09`, the first byte alone gives `0x553A`, the
> first eight `0x48AA` and all nine `0x2A5D` (`CRC/shimmer_crc.c`).

The commands with no payload are therefore always the same three bytes:

| Command | Bytes |
|---|---|
| FWU_GET_CAPABILITY | `E2 DB 10` |
| FWU_END | `E5 4C 89` |
| FWU_ABORT | `E6 1F DC` |
| FWU_GET_STATUS | `E8 10 FF` |

- **Little-endian.** Every multi-byte field is little-endian.

## 4. Commands

| Opcode | Command | Bytes on the link | USB equivalent |
|---|---|---|---|
| `0xE2` | FWU_GET_CAPABILITY | 3 | property `0x00` |
| `0xE3` | FWU_START | 16 | property `0x01` |
| `0xE4` | FWU_DATA | 56 | property `0x02` |
| `0xE5` | FWU_END | 3 | property `0x03` |
| `0xE6` | FWU_ABORT | 3 | property `0x04` |
| `0xE7` | reserved (as USB `0x05`) | - | - |
| `0xE8` | FWU_GET_STATUS | 3 | property `0x06` |
| `0xE9`-`0xEB` | reserved for future commands | - | - |
| `0xEC` | FWU_CAPABILITY_RESPONSE | reply | |
| `0xED` | FWU_STATUS_RESPONSE | reply | |
| `0xEE`-`0xEF` | reserved for future replies | - | - |

Each command opcode is `0xE2` plus the USB property number. The payloads are the
USB ones, except FWU_DATA's data field, which is always 48 bytes here.

### 4.1 FWU_GET_CAPABILITY (`0xE2`)

`E2 DB 10`. Answered with FWU_CAPABILITY_RESPONSE (section 5.2). Send it first:
its reply also tells a host whether the update can run at all (section 8.1).

### 4.2 FWU_START (`0xE3`), 16 bytes

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `0xE3` |
| 1 | 4 | image length, a multiple of 16 |
| 5 | 2 | version major |
| 7 | 1 | version minor |
| 8 | 1 | version patch |
| 9 | 4 | image CRC-32 (from the image header, section 9) |
| 13 | 1 | flags: bit 0 = allow an older version |
| 14 | 2 | CRC-16 |

Starts a session for this link. Answered with FWU_STATUS_RESPONSE.

- **Option 2 only:** the first start after the unit was flashed by ST's
  bootloader or the dock is answered with result 1, busy, while the firmware
  copies itself to a holding area. Send start again until it is accepted.
- **After end,** start is answered with result 1 and changes nothing: the
  install is recorded and the reset is coming.

### 4.3 FWU_DATA (`0xE4`), 56 bytes

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `0xE4` |
| 1 | 4 | offset of this block in the image |
| 5 | 1 | length: how many of the 48 data bytes are real, 16, 32 or 48 |
| 6 | 48 | data. A shorter block is padded with `0xFF` to 48 |
| 54 | 2 | CRC-16 over bytes 0 to 53 |

- **Always 56 bytes.** The parser never uses the length field to decide how
  much to read.
- **The length is checked after the CRC.** The unit expects 48 for every block
  but the last, and the image length minus the offset for the last. Because the
  image length is a multiple of 16, that is always 16, 32 or 48. Any other value
  is refused with result 9, bad length. Only the real bytes are written; the
  padding is not.
- **Send each block at the offset the unit asks for:** the next-offset field of
  its last status reply. A block at any other offset is refused with result 8,
  bad offset, and the reply carries the offset it wants.
- **A block the unit already has is compared, not written again.** If it
  differs, the result is 10.
- **Option 1:** once the block that completes the image header (at `+0x400`)
  is in, the header is checked. The build for the slot the unit runs from is
  refused with result 16, and the session ends.

Answered with FWU_STATUS_RESPONSE.

### 4.4 FWU_END (`0xE5`), FWU_ABORT (`0xE6`), FWU_GET_STATUS (`0xE8`)

- **FWU_END, `E5 4C 89`:** checks the whole image (header, length, CRC-32,
  version) and the battery, records the install, and resets the unit about 2 s
  later, or up to about a minute later (section 7).
- **FWU_ABORT, `E6 1F DC`:** ends the session. After end it is too late: it is
  answered with result 1 and changes nothing.
- **FWU_GET_STATUS, `E8 10 FF`:** reads the status, and changes nothing.

Each is answered with FWU_STATUS_RESPONSE.

## 5. Replies

### 5.1 Frames

| Reply | Bytes |
|---|---|
| Capability | `FF EC` + 12 bytes (section 5.2) + reply CRC |
| Status | `FF ED` + 13 bytes (section 5.3) + reply CRC |
| Command failed its CRC-16 | `FE ED` + the same 13 bytes, with result 17 + reply CRC |
| Refused before it reached the update (SD sync mode) | `FE` + reply CRC |

- **Reply CRC:** whatever the host chose with `SET_CRC_COMMAND`: none, 1 byte
  or 2 bytes ([protocol](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) section 3.3),
  as for every other reply. It covers the whole frame before it.
- **Telling the two NACK replies apart:** after `FE`, a next byte of `ED`
  means the CRC-16 failed and the 13 status bytes follow. A bare NACK never
  has `ED` there: with the reply CRC off it is one byte, and with it on its
  first CRC byte is always `C5` (the CRC of `FE` is `0x56C5`).

### 5.2 Capability (12 bytes)

| Byte | Field |
|---|---|
| 0 | protocol version: 1 |
| 1 | layout: 1 = A/B slots (option 1), 2 = copy-install (option 2) |
| 2-3 | boot stage version |
| 4-7 | largest image, bytes |
| 8-9 | largest data block on this link: **48** over Bluetooth (112 over USB) |
| 10 | option 1: the running slot, 1 = A, 2 = B. Option 2: 0 |
| 11 | 0 |

### 5.3 Status (13 bytes)

Always 13 bytes over Bluetooth, for both layouts: these replies carry no length,
so a host must be able to count on one. Over USB, option 2's status is 12 bytes,
without byte 12.

| Byte | Field |
|---|---|
| 0 | session: 0 idle, 1 making the backup copy (option 2 only), 2 receiving, 3 install recorded |
| 1 | result of this command (section 6) |
| 2-5 | the next offset the unit expects. Option 2: 0 when no download is open |
| 6 | last update: 0 none, 1 succeeded, 2 failed and rolled back, 3 refused or abandoned. Option 2 also: 4 install recorded and not yet done; and back to 0 when a download starts, so after the restart it is this update's |
| 7 | running firmware: 0 confirmed, 1 on trial, 2 unknown |
| 8-9 | running version major |
| 10 | running version minor |
| 11 | running version patch |
| 12 | how the last successful update came. Option 1: 0 none known, 1 USB, 2 Bluetooth, 3 ST's bootloader, 4 the dock. Option 2: always 0 |

## 6. Results

| Result | Meaning | Host does |
|---|---|---|
| 0 | ok | carry on |
| 1 | after end: nothing changed, the install is recorded and the reset is coming. Before that (option 2 only): busy making the backup copy | after end, wait for the reset. Otherwise send start again |
| 2 | refused while logging or streaming; the session stays | ask the user to stop, then carry on |
| 3 | another link (USB) has a session (start only; data, end and abort answer 12) | wait, or update over that link |
| 4 | image too large | wrong file |
| 5 | older than the running firmware, and start did not allow it | stop, or allow it with flag bit 0 |
| 6 | battery below the limit. Option 2 also: external power went less than a minute ago, and a battery just off charge reads high | charge, or plug in USB |
| 7 | the running firmware is itself on trial | wait for it to confirm, then try again |
| 8 | bad offset | send the block at the offset in bytes 2-5 |
| 9 | bad length: the image length, the block's length field, or end before the whole image has arrived | fix it and send again |
| 10 | a repeated block differs from what was written | abort, and start again with one file |
| 11 | flash error | section 8.5 |
| 12 | no session | send start |
| 13 | bad image (header, length or CRC-32) | wrong or damaged file |
| 14 | the boot stage has to tidy the update records first | option 1: reset the unit, then start again. Option 2: section 8.5 |
| 15 | older than the floor, the first release with the boot stage | not possible over Bluetooth; use ST's bootloader or the dock |
| 16 | the build for the slot the unit runs from (option 1 only) | send the other slot's build (section 9) |
| **17** | **the command failed its CRC-16 (Bluetooth only)** | resend the same command (section 8.2) |
| 18 | a lasting flash fault (option 2 only) | stop. If it stays after a power cycle, the unit needs ST's bootloader or the dock |

Result 17 is only ever in a `FE ED` reply. The command never reached the update
session, so the session and the next offset are as they were.

## 7. Rules

- **One session at a time**, owned by the link that started it. A session with
  no command for **60 s** ends. Data, end and status keep it open, so a host
  polling status through a log does not lose it.
- **Not in SD sync mode.** While SD sync is enabled in the configuration, the
  firmware refuses every Bluetooth command but the sync command with a bare
  NACK, the update commands included. Sync mode is also Classic only (BLE is
  off). The unit has to be in the normal Bluetooth connected state.
- **Not while logging or streaming.** Start, data and end are refused with
  result 2, and the session stays, so the host carries on once sensing stops.
- **Battery:** start and end are refused below **40 %** charge (3.795 V, by the
  Java driver's curve), unless the unit is on USB power or docked. Over
  Bluetooth the unit is usually on battery, so the limit normally applies.
- **The reset after end can wait.** It normally comes about 2 s after end. It
  waits while the unit logs or streams; up to a minute while a host is using
  the unit's USB drive or the dock has the SD card (option 2: a Bluetooth file
  transfer too); and, if external power has gone by then, until the battery is
  above the limit.
- **A reboot armed for the next disconnect waits.** `SET_FEATURE` can arm a
  reboot when the link drops. With a session open the unit does not reboot
  until the session has ended, so a dropped link can still be resumed.
- **No older version** unless start sets flag bit 0. The same version is
  allowed. The version in the image's own header is checked too.
- **Never below the floor:** the first release with the boot stage, `v1.01.031`
  for now. Flag bit 0 does not lift it.
- **No update while the running firmware is itself on trial.**
- **Images are not signed.** The unit checks the header, the length, the
  CRC-32, the product, the version and, in option 1, the slot.
- **A unit that resets during a download starts again from offset 0.**

## 8. The host's side

### 8.1 The first reply

Send FWU_GET_CAPABILITY first and read what comes back:

| Reply | Meaning | Host does |
|---|---|---|
| `FF EC` + capability | the update is available | go ahead |
| `FE ED` + status, result 17 | the command was corrupted on the way | send it again |
| bare `FE` | the unit is in SD sync mode | tell the user to leave SD sync and reconnect in normal Bluetooth mode |
| nothing within the host's timeout | firmware without Bluetooth update (from before the boot stage), or a Shimmer3: unknown opcodes are dropped without a reply | update over USB, ST's bootloader or the dock |

The bare NACK can only mean SD sync mode: the parser drops an opcode it does not
know before the sync check, so firmware without these commands stays silent
instead.

### 8.2 Errors and retries

- **Result 17, the CRC-16 failed:** send the same command again.
- **No reply within the host's timeout:** disconnect and reconnect, which
  resets the parser. Read the status (FWU_GET_STATUS) and carry on from the
  offset it gives. The session survives the reconnect while it is within its
  60 s.
- **At most 3 retries of a command, all within 60 s.** After that, send
  FWU_ABORT if the link still answers, and report the update as failed. The
  firmware does not count retries; a host that disappears is cleaned up by the
  60 s timeout.

### 8.3 A dropped link

- **Within 60 s:** reconnect, read the status, and carry on from its offset.
- **After 60 s:** the session has ended. The next update the user starts begins
  again from offset 0.

### 8.4 After end

1. The unit resets about 2 s after it answers end (section 7 says when it is
   later), and the link drops.
2. The boot stage starts the new firmware on trial. The firmware confirms
   itself after 10 s of its main loop.
3. Reconnect after about 30 to 40 s, read the status, and decide in this order:
   - byte 0 not 0: the unit has not restarted yet. Wait and read again;
   - byte 6 = 4 (option 2): the install is still to do, and the unit restarts
     to do it. Wait and read again;
   - byte 7 = 1: the new firmware is on trial. Read again shortly;
   - byte 6 = 2: rolled back, the new firmware did not prove healthy;
   - byte 6 = 3: the update was given up, and the previous firmware runs;
   - byte 6 = 1, byte 7 = 0 and the version is the new one: done;
   - the old version with anything else: the update did not take, for example
     after a power cut during end. Start again. In option 1, byte 6 may still
     show an earlier update's success, so always check the version.
4. No answer by about 4 minutes: the unit needs ST's bootloader or the dock. A
   new firmware that hangs costs two watchdog starts of about 65 s each before
   the previous one is back.

### 8.5 Flash errors (11) and the update records (14)

- **Option 1, 11 to data:** the same block will fail again. Abort, then start
  again.
- **Option 1, 11 to end:** the session is over and the install was not
  recorded. The unit restarts by itself, 5 s or more later. Reconnect, then
  start again.
- **Option 1, 11 to start:** usually the update records. The unit restarts by
  itself and is back in about 30 to 40 s: reconnect, then start again. If the
  unit does not restart, send start once more. If it still answers 11, only
  ST's bootloader or the dock can rewrite the unit.
- **Option 2, 11:** the download is given up. Start again: it begins from
  offset 0. Nothing restarts.
- **Option 2, 14:** the unit restarts by itself once it is quiet. Reconnect,
  then start again.

## 9. The image to send

Each image carries a 32-byte header at offset `0x400` from its start. The host
needs three fields from it, all little-endian:

| Header offset | Size | Field |
|---|---|---|
| 8 | 2 + 1 + 1 | version major, minor, patch: for start |
| 12 | 4 | image length, a multiple of 16: for start, and how many bytes to send |
| 16 | 4 | image CRC-32: for start |

The image is the bytes from its start up to that length.

- **Option 1, A/B slots:** each release has one file holding the boot stage and
  a build for each slot. Send the build for the slot the unit is **not**
  running from (capability byte 10): the bytes from `0x08200000` (slot B) when
  slot A runs, or from `0x08008000` (slot A) when slot B runs.
- **Option 2, copy-install:** send the release's update file, the firmware on
  its own, which starts at `0x08008000`.

## 10. Transfer time

There is no target yet. It will be set from bench measurements over Classic,
BLE, and BLE from Windows (DEV-1667).

In theory, with one command at a time, a 345 KB image is about 7,360 blocks of
48 bytes, and takes about 7,360 times the round trip of one command. At an
example round trip of 15 ms that is about 110 s, and at 30 ms about 221 s; these
are examples, not measurements. Over BLE the round trip comes mostly from the
connection interval the host chooses, since the firmware does not request one.

## 11. In the firmware

- **Shimmer3R only.** The commands are compiled for the Shimmer3R. A Shimmer3
  does not have them.
- **Layout:** a build chooses the boot-stage layout with `FWU_LAYOUT` (1 or 2).
  Without it, none of the update is built.
- **One call differs between the layouts,** and `FwUpdate/shimmer_fwu_session.h`
  hides it: option 2's status asks which link is asking
  (`ShimFwu_linkStatus()`). The Bluetooth code fills the status to 13 bytes.
- **The armed reboot:** `ShimBt_handleBtRfCommStateChange()` in
  `Comms/shimmer_bt_uart.c` asks the session first (option 1), or leaves it to
  the platform's planned reset (option 2).
- **Where:** the Bluetooth parser (`Comms/shimmer_bt_uart.c`) reads each command
  at its fixed length and hands it to `FwUpdate/BT_OTA/`. That code checks the
  CRC-16 and FWU_DATA's length, calls the update session with the Bluetooth
  link, and builds the reply. The USB handler sits beside it in
  `FwUpdate/usb/`.
- **Not refused while sensing by the parser:** the update commands are left
  off the parser's "blocked while sensing" list, so the session answers result
  2 itself and keeps the session.

## 12. Still unverified

- **Everything Bluetooth-specific in this document** (sections 2 to 6 and 8)
  is in the firmware and compiles for both layouts, but has not been run: no
  host test drives the Bluetooth commands yet, and no unit has been updated
  over Bluetooth.
- **The update session** has been run in host tests, and on units over USB from
  the DEV-699 branches. It has not been run on a unit over Bluetooth.
- **Transfer times** have not been measured.
