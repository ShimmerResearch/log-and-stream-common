# Shimmer3R firmware update and recovery

**Status: in development (DEV-699). Nothing here is in a release yet.** This
document grows with the work. Today it covers the flash layout, the image
header, the update records and the boot stage's decision, which are in
[`FwUpdate/`](../FwUpdate/). The update commands over USB and Bluetooth come
later and get their own section.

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
4. **A valid image in the app slot:** start it if it is the confirmed firmware.
   Adopt it if no record names it. An image the records do name (a failed
   trial) is not started.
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
start-up; the firmware sets its own 10 s timeout once it is up.

It passes three words to the firmware in the last 32 bytes of SRAM4
(`FwUpdate/shimmer_fwu_handoff.h`): the reset cause, a request for ST's
bootloader, and the count of starts in a row that never got healthy. The
firmware clears that count after 10 s of running its main loop.

`scripts/fwu_make_images.py` (firmware repository) stamps the firmware's
header with its length and CRC and writes `LogAndStream_Shimmer3R_update.hex`
(the firmware alone) and `LogAndStream_Shimmer3R_combined.hex` (boot stage and
firmware). The build runs it when Python 3 is present, and the CI workflows
always do. [Programming](SHIMMER3_BUILD_AND_PROGRAMMING.md) section 5.2 says
which file goes where.

Not yet checked on hardware. To confirm against RM0456 and on the bench: the NMI
on a flash read error, flash writes in the reset voltage range (the boot stage
moves to range 3 first), whether SRAM4 keeps its contents across a reset, and
which Stop level keeps the wake-up lines.

## 7. Tests

[`Test/host/test_fwu.c`](../Test/host/test_fwu.c) runs all of the above against
a simulated flash that can cut the power at any write or erase, in both ways a
write can tear, and that refuses to write a slot twice between erases. It walks
a power cut at every record of an update and at every step of a compaction, and
whole updates through the decision: a good one, one that never confirms and is
rolled back, an abandoned download, a flash from outside, and 120 updates in a
row through several compactions.
