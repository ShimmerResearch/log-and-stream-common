# Shimmer3R firmware update and recovery

**Status: in development (DEV-699). Nothing here is in a release yet.** This
document grows with the work. It covers the flash layout, the image header,
the update records and the boot stage's decision, which are in
[`FwUpdate/`](../FwUpdate/), the boot stage, and the update commands over
USB (section 7). The same commands over Bluetooth come with DEV-1178.

## 1. The scheme: one image, copy-install

A small **boot stage** runs first at every reset and is never updated in the
field. The firmware always runs from one place, the **app slot**. A new
firmware is received by the running firmware into a **holding area** in the
other flash bank, checked, and then copied into the app slot by the boot stage,
which starts it **on trial**. If the new firmware does not prove healthy, the
boot stage copies the previous firmware back from the other holding area.
ST's system bootloader is the last resort, used only when no valid firmware is
left (or when asked for), and only with external power.

The two holding areas swap roles at each confirmed update: one holds a copy of
the running firmware, the other receives the next download. So the previous
firmware is always kept until the new one is confirmed.

## 2. Flash layout

[`FwUpdate/shimmer_fwu_layout.h`](../FwUpdate/shimmer_fwu_layout.h) is the one
copy of these numbers.

| Area | Start | Size | Use |
|---|---|---|---|
| Boot stage | `0x08000000` | 32 KB | First code after every reset |
| App slot | `0x08008000` | 2016 KB | The firmware always runs here (bank 1) |
| Holding area 1 | `0x08200000` | 1000 KB | Storage (bank 2) |
| Holding area 2 | `0x082FA000` | 1000 KB | Storage (bank 2) |
| Status page 1 | `0x083F4000` | 8 KB | Update records |
| Status page 2 | `0x083F6000` | 8 KB | Update records |
| Infomem | `0x083F8000` | 32 KB | Unchanged ([InfoMem](SHIMMER3_CONFIGURATION_INFOMEM.md)) |

A firmware image may be at most **1000 KB**, the size of a holding area, header
included. The Release build of v1.01.028 is about 330 KB and the Debug build
about 490 KB.

## 3. Image header

Every image carries a 32-byte header at offset `0x400` from its start, after
the vector table. The offset never moves.
[`FwUpdate/shimmer_fwu_image.h`](../FwUpdate/shimmer_fwu_image.h).

| Offset | Size | Field | Value |
|---|---|---|---|
| 0 | 4 | magic | `"S3RF"` (`0x46523353` read as little-endian) |
| 4 | 2 | header version | 1 |
| 6 | 2 | product ID | 1 = Shimmer3R |
| 8 | 2 | version major | as `firmware_version_t` |
| 10 | 1 | version minor | |
| 11 | 1 | version patch | |
| 12 | 4 | image length | bytes from the start of the image, a multiple of 16 |
| 16 | 4 | image CRC-32 | see below |
| 20 | 4 | link address | `0x08008000` |
| 24 | 8 | reserved | `0xFF` |

All fields are little-endian. The **CRC** is the standard CRC-32 (zlib, IEEE
802.3: reflected, polynomial `0xEDB88320`, initial and final value
`0xFFFFFFFF`, check value `0xCBF43926` for `"123456789"`). It covers the whole
image, with the CRC field itself counted as `FF FF FF FF`. Any CRC-32 library
computes it: zero those four bytes to `0xFF`, run the CRC over the image.

A header is refused if the magic, header version or product ID is wrong, if the
length is shorter than the header, longer than the space it is going to, or not
a multiple of 16, or if the link address is not the app slot's.

## 4. Update records

The update state is kept as records in the two status pages.
[`FwUpdate/shimmer_fwu_records.h`](../FwUpdate/shimmer_fwu_records.h). **The
boot stage reads this format for the life of the product and cannot be
updated, so once it is released the format never changes**: type values stay
fixed, new types take new values, and a record of an unknown type is skipped.

### 4.1 Pages and slots

Each 8 KB page is 512 slots of 16 bytes, the unit the flash is written in. Slot
0 is the page header:

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic `"FWU1"` (`0x31555746`) |
| 4 | 2 | format, 1 |
| 6 | 2 | reserved, `0xFFFF` |
| 8 | 4 | sequence number |
| 12 | 4 | CRC-32 of bytes 0 to 11 |

Slots 1 to 511 hold records, appended to the first erased slot:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | type |
| 1 | 1 | format, 1 |
| 2 | 1 | location: 0 none, 1 app slot, 2 holding area 1, 3 holding area 2 |
| 3 | 1 | count: start attempts, or a result |
| 4 | 4 | image CRC-32 |
| 8 | 4 | image length |
| 12 | 4 | CRC-32 of bytes 0 to 11 |

Of two pages with a valid header, the one with the higher sequence number is
current. A slot is written once between erases.

### 4.2 Record types

| Type | Value | Written by | Meaning |
|---|---|---|---|
| `DL_START` | `0x01` | firmware | A download into a holding area has started. Written before the first erase, so the image is on record before it is in flash |
| `INSTALL` | `0x02` | firmware | The image in that holding area is complete and checked, and the battery is good enough: install it at the next reset |
| `TRIAL` | `0x03` | boot stage | The image has been copied into the app slot and checked, and is on trial. Location = the holding area it came from |
| `ATTEMPT` | `0x04` | boot stage | One start of the trial image. Count = starts so far |
| `CONFIRM` | `0x05` | firmware | The trial image reached the healthy point. It becomes the confirmed firmware, and its holding area holds its copy |
| `TRIAL_FAILED` | `0x06` | boot stage | The trial image used up its starts. The previous firmware is restored |
| `ADOPT` | `0x07` | boot stage | A valid image no record names was found in the app slot: programmed from outside (ST's DFU, the dock, a debug probe). It becomes the confirmed firmware, and every older record is superseded |
| `INVALIDATE` | `0x08` | either | A holding area's image is no longer valid |
| `BACKUP_START` | `0x09` | firmware | The firmware has started copying itself into a holding area |
| `BACKUP_DONE` | `0x0A` | firmware | That copy is checked |
| `RESULT` | `0x0B` | either | Outcome of the last update. Count: 0 none, 1 succeeded, 2 failed and rolled back, 3 refused or abandoned |

### 4.3 Power cuts

A write cut short by a power cut either fails the chip's error check on every
later read, or reads back with a wrong CRC. Either way the slot is skipped and
the record before it stands. Nothing the firmware has received is adopted
before it passes a trial: an image that a `DL_START`, `INSTALL` or `TRIAL`
record names is never taken for one programmed from outside.

### 4.4 Compaction

Only the boot stage compacts, and only when fewer than 32 slots are left, so
the firmware always has room for a whole update. It erases the other page,
writes the current state there as records, writes that page's header with the
next sequence number (this is the commit), and then erases the old page. A
power cut before the header is written leaves the old page current; a cut
after it leaves the new one current.

## 5. What the boot stage does at a reset

[`FwUpdate/shimmer_fwu_boot.c`](../FwUpdate/shimmer_fwu_boot.c) decides from
the records and four facts: whether ST's bootloader was asked for (command
`0x09` or the button hold), whether the unit has external power (USB or the
dock), whether the app slot holds a valid image, and how many times in a row the
firmware has started without reaching the healthy point. In order:

1. **ST's bootloader asked for, with external power:** enter it. On battery the
   request is ignored, because ST's bootloader never sleeps.
2. **An install pending:** copy the holding area into the app slot and check
   it. Only if the other holding area holds a copy of the confirmed firmware to
   fall back on; otherwise the install is refused.
3. **A trial on:** start the trial image again, up to **2 starts**. Every start
   counts, whatever reset the chip: the watchdog, the firmware's own reset, a
   fault, a power cut. After 2 starts without a `CONFIRM`, fail the trial.
   Each start is recorded (`ATTEMPT`) before the jump. If that record cannot be
   written, the trial image is not started: a start the records do not count
   could repeat for ever. The steps below then restore the previous firmware.
4. **A valid image in the app slot:** start it if it is the confirmed firmware.
   Adopt it if no record names it. An image the records do name (a failed
   trial) is not started, even when it is flashed again from outside: the
   records still name its CRC, and step 5 restores the previous firmware over
   it. That keeps a failed image from coming back by any route. A developer who
   wants to run that same build again changes it (any change alters the CRC) or
   erases the two status pages (`0x083F4000`-`0x083F7FFF`), after which the
   boot stage adopts whatever is in the app slot.
5. **Restore** the confirmed firmware from its copy in a holding area.
6. **Nothing valid:** ST's bootloader with external power; otherwise Stop mode
   until USB power, the dock or the button wakes the chip.

A confirmed firmware that has started **10 times in a row** without reaching the
healthy point goes to ST's bootloader, but only with external power. On battery
it keeps starting, because it may still partly work: a bad SD card or a low
battery looks the same to the boot stage as a bad firmware.

## 6. The boot stage and the images

The boot stage's source is in the firmware repository, in
`LogAndStream_Shimmer3R/BootStage/`, and the firmware project's own build makes
it: CubeIDE's generated makefile includes `LogAndStream_Shimmer3R/makefile.targets`,
which compiles `BootStage/` and this library's `FwUpdate/` files into
`BootStage/BootStage_Shimmer3R.elf` and `.hex` in the configuration's output
folder. It uses no HAL, runs on the reset clock with interrupts masked, and is
about 4.4 KB.

At a reset it reads the reset cause (and clears the flags), reads the records,
checks the app slot's header, stack pointer, reset vector and CRC (with the CRC
peripheral, after checking it against the software CRC), and acts on
`ShimFwu_decide()` (section 5). Before it starts the firmware it starts the
watchdog with a long first timeout, about 65 s, which covers the firmware's
start-up; the firmware sets its own 10 s timeout once it is up. Until then
`petWatchdog()` writes the reload key straight to the watchdog, so the long
steps of start-up that feed it (the SD card waits, and the Bluetooth retries
through the LED timer) feed the boot stage's one too.

It passes three words to the firmware in the RTC backup registers 24-31
(`FwUpdate/shimmer_fwu_handoff.h`), which keep their contents across every
reset while the battery is connected: the reset cause, a request for ST's
bootloader, and the count of starts in a row that never got healthy. None of
them lasts long:

| Word | Written | Cleared or replaced |
|---|---|---|
| Request for ST's bootloader | by the firmware on `0x09`, just before it resets | by the boot stage as soon as it reads it |
| Reset cause | by the boot stage at every start | at the next start |
| Starts that never got healthy | +1 by the boot stage at each start of the confirmed firmware | set to 0 by the firmware after 10 s of its main loop |

The update's own state (install, trial, confirm, result) is in the flash
records, never here. A backup-domain reset clears the registers: the firmware's
LSE recovery (DEV-866) forces one when the crystal will not start, and a flat
battery or a tamper event does too. The block then reads as invalid and the
next start uses defaults: no request, a count of 0. On a unit whose LSE
recovery runs at every start, the count therefore never reaches its limit.
The firmware's own backup registers are 0 and 19
([timekeeping](SHIMMER3_TIMEKEEPING.md)).

`scripts/fwu_make_images.py` (firmware repository) stamps the firmware's
header with its length and CRC and writes `LogAndStream_Shimmer3R_update.hex`
(the firmware alone) and `LogAndStream_Shimmer3R_combined.hex` (boot stage and
firmware). The build runs it when Python 3 is present, and the CI workflows
always do. [Programming](SHIMMER3_BUILD_AND_PROGRAMMING.md) section 5.2 says
which file goes where.

Not yet checked on hardware. To confirm against RM0456 and on the bench: the NMI
on a flash read error, flash writes in the reset voltage range (the boot stage
moves to range 3 first), and which Stop level keeps the wake-up lines.

## 7. Updating over USB

The update runs over the dock protocol on the USB-C port
([SHIMMER3_DOCK_PROTOCOL.md](SHIMMER3_DOCK_PROTOCOL.md)), as component
`UART_COMP_FW_UPDATE` `0x0C`. Over the dock UART the component answers
`BAD_CMD`, so the dock path is unchanged. The work is in
[`FwUpdate/shimmer_fwu_session.c`](../FwUpdate/shimmer_fwu_session.c), which
does not know the link, so Bluetooth (DEV-1178) will call the same code.

### 7.1 Commands

All values are little-endian. Every SET is answered with the status reply
(section 7.2) as a `UART_RESPONSE` for component `0x0C` and the same property.

| Property | Action | Payload | What it does |
|---|---|---|---|
| `0x00` capability | GET | none | Reply: protocol version 1, layout 2 (copy-install), boot stage version (2), largest image (4), largest data block (2: 112 over USB), 2 bytes 0 |
| `0x01` start | SET | image length (4), version major (2), minor (1), patch (1), image CRC-32 (4), flags (1: bit 0 = allow an older version) | Starts a session for this link. The first time after a flash from outside, the firmware first copies itself into a holding area and answers `BUSY` until that is done: send start again |
| `0x02` data | SET | offset (4), then 16 to 112 bytes, a multiple of 16 | Writes the block at the offset the unit expects. A block it already has is compared, not written again |
| `0x03` end | SET | none | Checks the image (header, length, CRC, version, battery), records the install, and resets about 2 s later |
| `0x04` abort | SET | none | Ends the session |
| `0x06` status | GET | none | The status reply |

`0x05` is reserved.

### 7.2 The status reply

| Byte | Field |
|---|---|
| 0 | Session: 0 idle, 1 making the backup copy, 2 receiving, 3 install recorded |
| 1 | Result of the last command (below) |
| 2-5 | The next offset the unit expects |
| 6 | Last update: 0 none, 1 succeeded, 2 failed and rolled back, 3 refused or abandoned |
| 7 | Running firmware: 0 confirmed, 1 on trial, 2 unknown |
| 8-9 | Running version major |
| 10 | Running version minor |
| 11 | Running version patch |

Results: 0 ok, 1 busy (send start again), 2 refused while logging or
streaming, 3 another link has a session, 4 too large, 5 older than the running
firmware, 6 battery below the limit, 7 the running firmware is on trial, 8 bad
offset (byte 2-5 says which), 9 bad length, 10 a repeated block differs, 11 flash
error, 12 no session, 13 bad image, 14 the records are full (reset first), 15
older than the floor (section 7.3).

### 7.3 Rules

- **One session at a time**, owned by the link that started it. A session with
  no command for 60 s ends.
- **Battery:** start and end are refused below **40 %** charge, unless the unit
  is on USB power or docked. The percentage uses the same curve as the Java
  driver (`ShimmerBattStatusDetails.battPercentageToBattVoltage`): 40 % is
  3.795 V. The limit is `FWU_MIN_BATTERY_PERCENT`, and can be changed at run
  time.
- **No older version** unless start sets bit 0. The same version is allowed.
  End checks the version in the image's own header, not only what start said.
- **Never below the floor**, `FWU_MIN_IMAGE_VERSION` in
  `FwUpdate/shimmer_fwu_session.h`: the first release with the boot stage. Bit 0
  does not lift it. Start checks the version it is given and End the image's
  own header, and both answer 15. The floor is `v1.01.028` for now, and is set
  to the first boot-stage release's version when that release is cut. It is
  raised if a later boot stage needs something older firmware lacks.
- **Not while logging or streaming:** start, data and end answer 2 and the
  session stays, so the host carries on once sensing stops. After a successful
  end, the reset waits until sensing stops.
- **No update while the running firmware is itself on trial.**
- A unit that resets during a download starts again from offset 0.

### 7.4 The host's side

1. Send capability. A unit that answers `BAD_CMD` has no boot stage yet: it
   needs the combined hex through ST's DFU or the dock first.
2. Send start, again while it answers busy.
3. Send the blocks, each at the offset the last reply gave. After a dropped
   link, read status and carry on from its offset.
4. Send end. The unit resets about 2 s later.
5. Wait about 30 to 40 s, then read the version (`UART_PROP_VER`) and the
   status. New version and confirmed: done. New version on trial: read again
   shortly. Old version and last update "failed": rolled back. No answer by
   about 2.5 minutes: the unit needs ST's bootloader or the dock.

Consensys does not need to change for this to be safe: its regular reads
(MAC, version, battery every 3 s over USB) simply see the unit come back.

**ST's bootloader and the dock take any release**, older than the floor
included: they are the recovery routes, and a unit in trouble may need an old
release that is known to work. A release from before the boot stage removes it
(section 9). A host may warn before flashing such a file to a unit that has a
boot stage, but must not refuse it:

- The unit has a boot stage if it answers the capability query.
- A file is from a release with a boot stage if it holds the image header's
  magic `S3RF` (`0x46523353`, little-endian) at `0x08008400`. Both release
  files do, the update hex and the combined hex. A combined hex also holds
  the boot stage's marker `BOOT` (`0x544F4F42`) at `0x08000040`.

### 7.5 Firmware hooks

- `Shimmer_Driver/hal_FwUpdate.c` gives the session its flash (bank 2 only,
  interrupts on), battery, sensing state and reset; starts it in `Init()`; and
  at the healthy point (10 s of main loop) clears the boot stage's failed-start
  count and confirms a trial of the running image.
- Command `0x09` and the button hold now ask the boot stage for ST's bootloader
  and reset (`JumpToBootloader()`).
- The NMI handler notes a flash read error instead of hanging.

- USB starts with or without an SD card (decided 30 November 2026). Before,
  the firmware started USB only when the card initialised, so a unit without a
  working card did not appear on USB at all. Now the CDC port, and with it
  these commands, works without a card. The drive is still there, and answers
  "not ready, medium not present" (sense key 2, ASC 0x3A) to every command
  that needs the card, the way a card reader with an empty slot does. A card
  inserted while USB-C is plugged in is not seen until the cable is unplugged
  and plugged in again, as before.
- Without the firmware, USB still reaches ST's bootloader: hold the button for
  3 s at power-on with USB plugged in. The boot stage reads the button before
  any SD card is involved.

## 8. Tests

[`Test/host/test_fwu_session.c`](../Test/host/test_fwu_session.c) runs the
update session against a simulated 4 MB flash: a whole update with the backup,
install and confirm, resume and repeated blocks, two links, every refusal, and
a corrupt image.

[`Test/host/test_fwu.c`](../Test/host/test_fwu.c) runs the records and the boot
decision against a simulated flash that can cut the power at any write or
erase, in both ways a write can tear, and that refuses to write a slot twice
between erases. It walks
a power cut at every record of an update and at every step of a compaction, and
whole updates through the decision: a good one, one that never confirms and is
rolled back, an abandoned download, a flash from outside, and 120 updates in a
row through several compactions.

## 9. Decisions and pending items

Decided 3 December 2026, from the review of this implementation:

- **A firmware start is never left uncounted** (section 5, step 3), and the
  boot stage's watchdog is fed from the start of the firmware's start-up
  (section 6).
- **Sensing is checked at every update command**, and the reset after end
  waits for it (section 7.3).
- **A failed image stays failed** when flashed again from outside (section 5,
  step 4): kept as it is, and documented.
- **Dock UART and USB both up:** the "USB only" check on `0x0C` relies on one of
  the two links being up at a time. The one way both came up (a Bluetooth
  stream stopping while docked with USB plugged in) is fixed outside this work
  by DEV-1650, which this branch takes when it next merges `main`.

Decided 30 November 2026:

- **The boot stage is not write-protected.** No option byte locks its 32 KB.
  The firmware never writes it (its flash writes are limited to bank 2), but
  ST's bootloader and the dock can, so a combined hex or an old release
  flashed that way replaces it. Revisit once the boot stage has been in the
  field for a while.
- **Healthy means 10 s of the main loop.** Bluetooth failing to start
  (DEV-1444) does not stop a trial being confirmed: it has nothing to do with
  the update unless it fails during one, and a unit with a Bluetooth fault
  could otherwise never be updated.
- **Images are not signed.** Any image with the right magic, product, link
  address and CRC is accepted. Signing would need a new header version; the
  header's two reserved words stay `0xFFFFFFFF` until then.
- **Over USB and Bluetooth, no going back below the first release with a boot
  stage; through ST's bootloader and the dock, any release.**
  - **The update commands refuse it** with the floor (section 7.3), whatever
    the Start flags say. A release from before the boot stage would also fail
    End's header check, since it has no header.
  - **ST's bootloader and the dock allow it**, because they are the recovery
    routes (section 7.4). An older release starts at `0x08000000`, so
    flashing one there removes the boot stage.
  - **When that happens**, the unit is not bricked. It works as before this
    scheme, with no trial or rollback, until the next update to a release with
    a boot stage.
    The host sends that as the combined hex, because the unit no longer
    answers the capability query, and it brings the boot stage back. The
    records left in bank 2 do no harm: the boot stage adopts the firmware it
    finds, as it does any image flashed from outside.

- **The instruction cache is invalidated** before the firmware's first read of
  flash after each write or erase in bank 2, so the image's CRC check reads what
  was written.
- **The boot stage waits in Stop 0** when nothing valid is left on battery. A
  rising edge on dock detect, the button or USB power wakes it.
- **The hand-off block is in the RTC backup registers 24-31**, not RAM, so it
  survives a reset whatever the option bytes say about SRAM (section 6).

Pending, to settle while testing:

- **Flash writes in the reset voltage range.** The boot stage moves to range 3
  before its first write; whether range 4 would do is not checked.
- **How a double flash error is raised.** The boot stage and the firmware both
  expect an NMI and skip what they read; if it arrives as a fault instead, the
  boot stage resets on a torn record.
- **An LED pattern for a rolled-back update.** Today neither the boot stage nor
  the restored firmware shows one; the host learns it from the status reply
  (last update "failed and rolled back").
