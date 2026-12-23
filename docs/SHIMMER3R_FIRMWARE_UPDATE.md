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
| Status page 1 | `0x083F4000` | 8 KB | Update records, each stored twice (section 4) |
| Status page 2 | `0x083F6000` | 8 KB | Update records, each stored twice (section 4) |
| Infomem | `0x083F8000` | 32 KB | Unchanged ([InfoMem](SHIMMER3_CONFIGURATION_INFOMEM.md)) |

A firmware image may be at most **1000 KB**, the size of a holding area, header
included. The Release build of v1.01.032 is about 350 KB and the Debug build
about 520 KB.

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

### 4.1 Pages and places

Each 8 KB page is 512 places of 16 bytes, the unit the flash is written in.
**Everything on a page is stored twice**, as two flash writes side by side:
the page header in places 0 and 1, then each record in a pair of places (2 and
3, 4 and 5, ...), so a page holds up to 255 records. The page header:

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic `"FWU1"` (`0x31555746`) |
| 4 | 2 | format, 2 |
| 6 | 2 | reserved, `0xFFFF` |
| 8 | 4 | sequence number |
| 12 | 4 | CRC-32 of bytes 0 to 11 |

A record, appended to the first pair with both places erased:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | type |
| 1 | 1 | format, 2 |
| 2 | 1 | location: 0 none, 1 app slot, 2 holding area 1, 3 holding area 2 |
| 3 | 1 | count: start attempts, or a result |
| 4 | 4 | image CRC-32 |
| 8 | 4 | image length |
| 12 | 4 | CRC-32 of bytes 0 to 11 |

Of two pages with a valid header, the one with the higher sequence number is
current. A place is written once between erases.

**Two copies.** Each copy is read back after it is written (on the unit that
read reads the flash itself: the firmware drops the instruction cache's lines,
which also serve data reads of flash, after every write, and the boot stage
never turns the cache on). A write has succeeded when at least one copy reads
back right; when neither does, it has failed, as a single write would have. A
reader takes whichever copy checks out (the header: either copy valid makes the
page valid), skips a pair with neither, and stops at the first pair with both
places erased. So one copy that becomes unreadable, or that a cut or a fault
left wrong, loses nothing. Both copies of the same record lost is not covered:
the record is then skipped, and the rules in section 4.3 apply.

Format 2 is the two-copy layout. Pages of format 1 (one place a record,
development builds before 23 December 2026) are not read: to this code they
hold no records, as after erasing the status pages, and the boot stage adopts
the image in the app slot. Units that ran such a build need nothing else.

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

### 4.3 Power cuts and lost records

A write cut short by a power cut either fails the chip's error check on every
later read, or reads back with a wrong CRC. A cut in a record's first copy
loses the record (its pair is skipped, and the record before it stands); a cut
in its second copy loses nothing, since the first is whole. Nothing the firmware has received is adopted
before it passes a trial: an image that an `INSTALL` or `TRIAL` record names is
never taken for one programmed from outside. An image that only a `DL_START`
names (a download End never checked) is different: the boot stage never copies
one, so a valid image with its CRC in the app slot was flashed from outside (a
DFU of the same build), and is adopted.

A place that a cut left half written cannot be written again until its page is
erased. A pair with something written in it is used up, and the next record
goes after it; a pair that a failed write left erased in both places is tried
again, so it blocks every later append until a compaction. The firmware never compacts: when a
record will not write it asks the boot stage to, through the hand-off block
(section 6), and restarts once the unit is quiet (section 7.3). A `CONFIRM` or
`RESULT` that would not write goes with the request, and the boot stage writes
it after the compaction.

A record can also become unreadable later. With its other copy readable
nothing is lost (section 4.1). The rules below are for both copies lost: they
leave a good image to start whichever record it is.

- A `CONFIRM` names its image's CRC and length, so it confirms that image even
  when the `TRIAL` before it cannot be read.
- A `TRIAL_FAILED` names the image that failed, so it stands without its
  `TRIAL`, and that image's download is no longer pending.
- A `DL_START` while a trial is on record ends that trial: the firmware starts
  no download while the running image is on trial. Into the area the trial
  came from, the trial had failed (that area was free again), and so had a
  trial with no area on record (a compaction writes a failed trial's `TRIAL`
  without one); into the other area, it was confirmed.
- A `BACKUP_DONE` names the copy's CRC and length, so it stands without the
  `BACKUP_START` before it.
- An area that still names a copy (a copy of firmware that was confirmed
  once, whatever the records confirm now, since the `ADOPT` that superseded an
  older firmware may be the record lost; or a backup of the confirmed firmware
  whose `BACKUP_DONE` is lost) is restored from before the last resort
  below.
- An image the records name but no longer confirm (its `ADOPT` or `CONFIRM`
  lost) is taken back as the confirmed firmware (section 5, step 7).

### 4.4 Compaction

Only the boot stage compacts, at most once per reset: when fewer than 64
places are left, 32 records (so the firmware always has room for a whole
update), when the
firmware asked for it, and after a record of its own would not write. The first
two wait while the firmware keeps failing to start (two failed starts in a
row), so a bad page is not erased at every reset; the third does not, since
the boot stage cannot go on without its record. It erases the other page, writes
the current state there as records, writes that page's header with the next
sequence number (this is the commit), and then erases the old page. A power cut
before the header is written leaves the old page current; a cut after it
leaves the new one current, and if the old page's erase never happens either,
the higher sequence number still wins (of two pages with the same sequence,
page 1). Its header is written twice like everything else; the first copy
that lands is the commit. A header that lands although its write reported a failure is found by
reading the pages back, and that page is taken as current. With no current
page, page 1 is used, or page 2 if page 1 will not take a header.

**If the other page will not take the records** (a page that will not erase or
program), the current page is compacted in place: erased and written again.
Otherwise the records would fill and stop every update for good. That has no
commit: a power cut between the erase and the header loses the records, and the
boot stage then adopts what is in the app slot, as after erasing the status
pages. Harmless while the confirmed firmware runs, so it is never done during a
trial, whose image would be adopted untried.

## 5. What the boot stage does at a reset

[`FwUpdate/shimmer_fwu_boot.c`](../FwUpdate/shimmer_fwu_boot.c) decides from
the records and a few facts: whether ST's bootloader was asked for (command
`0x09` or the button hold), whether the unit has external power (USB or the
dock), whether a debugger is attached, whether the app slot holds a valid image,
and how many times in a row the firmware has started without reaching the
healthy point. `ShimFwu_bootRun()`, in the same file and run by the host tests
too, is the loop around it: it carries out each answer (a copy, the records it
calls for) and asks again until the answer starts something. In order:

1. **ST's bootloader asked for, with external power:** enter it. On battery the
   firmware does not send the request at all (`0x09` and the button hold are
   ignored there), because ST's bootloader never sleeps.
2. **A valid image in the app slot that no record names:** programmed from
   outside (ST's bootloader, the dock, a probe). Adopt it and start it, with a
   clean count of failed starts once its `ADOPT` is written: the starts so far
   were the previous firmware's. This comes before a pending install, so an
   image flashed after an update's End, before the boot stage copied the
   update, wins.
3. **An install pending:** check that the confirmed firmware's copy in the
   other holding area reads back whole, then copy the update into the app slot
   and record `TRIAL`. With no copy to fall back on (or one that does not read
   back whole, which is then invalidated), the install is refused while the
   confirmed firmware is in the app slot; when the app slot holds nothing worth
   keeping (a copy cut short, a failed trial), the download is the only image
   left, and it is installed. The copy checks its source before it erases
   anything: a download that does not read back whole is invalidated, with
   `RESULT` 3, and the app slot keeps the firmware it had. A failure writing
   the app slot is tried once more; after the second the update is given up
   (`INVALIDATE`, `RESULT` 3) and the confirmed firmware restored from its copy,
   since the app slot would fail the same way at every reset. With no copy, the
   download stays for the next reset: it is the only image there is. An update
   already copied when a reset came, before `TRIAL` was written, is not copied
   again.
4. **A trial on:** start the trial image again, up to **2 starts**. Every start
   counts, whatever reset the chip: the watchdog, the firmware's own reset, a
   fault, a power cut, the button. After 2 starts without a `CONFIRM`, fail the
   trial. Each start is recorded (`ATTEMPT`) before the jump. If that record
   cannot be written, the trial image is not started: a start the records do
   not count could repeat for ever. The steps below then restore the previous
   firmware.
5. **The confirmed firmware in the app slot:** start it. An image the records
   do name (a failed trial) is not started, even when it is flashed again from
   outside: the records still name its CRC, and step 6 restores the previous
   firmware over it. That keeps a failed image from coming back by any route. A
   developer who wants to run that same build again changes it (any change
   alters the CRC) or erases the two status pages (`0x083F4000`-`0x083F7FFF`),
   after which the boot stage adopts whatever is in the app slot.
6. **Restore** the confirmed firmware from its copy in a holding area. A copy
   that does not read back whole is invalidated and not tried again at this
   reset; a failure writing the app slot is tried once more, then left for the
   next reset.
7. **A valid image the records name but no longer confirm** (both copies of
   the `ADOPT` or `CONFIRM` that confirmed it became unreadable): taken back as the confirmed
   firmware (`ADOPT`), unless the records reject it (a failed trial, an
   unchecked download) or it is the trial image.
8. **Any valid image at all**, even one the records reject (a failed trial with
   no copy left to restore), after a restore from an area that still names a
   copy (section 4.3) unless the app slot already holds that image: it may
   still partly work, and its starts count
   towards the start limit below. It is adopted (`ADOPT`) when the records can
   be written, so it is the confirmed firmware and the unit can still be
   updated; the firmware refuses an update while the running image is not on
   record as confirmed.
9. **Nothing valid:** ST's bootloader with external power; otherwise Stop mode
   until USB power, the dock or the button wakes the chip.

**When a record will not write**, even after the compaction at this reset, the
boot stage writes nothing more until the next reset. In order: the confirmed
firmware in the app slot; a trial the firmware found healthy, whose `CONFIRM`
it handed over (section 6); an image flashed from outside whose `ADOPT` would
not write; the confirmed firmware restored from its copy (a copy writes no
record); any valid image the records do not reject (one End checked); any valid
image at all; and only with none of that, ST's bootloader or the wait. A new
image copied in whose `TRIAL` would not write is restored over, never started
untried.

A confirmed firmware that has started **10 times in a row** without reaching the
healthy point goes to ST's bootloader, but only with external power and no
debugger attached. On battery it keeps starting, because it may still partly
work: a bad SD card or a low battery looks the same to the boot stage as a bad
firmware. A reset the firmware chose (the reset after an update's End, a
Bluetooth module restart, a reboot on disconnect, the restart for a compaction)
is not counted. A start under a debugger is counted (a debugger that left its
enable bit set would otherwise stop the count for good), but never sends the
unit to ST's bootloader, so relaunching a debug session does not. The trial's
own count (step 4) counts every start.

## 6. The boot stage and the images

The boot stage's source is in the firmware repository, in
`LogAndStream_Shimmer3R/BootStage/`, and the firmware project's own build makes
it: CubeIDE's generated makefile includes `LogAndStream_Shimmer3R/makefile.targets`,
which compiles `BootStage/` and this library's `FwUpdate/` files into
`BootStage/BootStage_Shimmer3R.elf` and `.hex` in the configuration's output
folder. It uses no HAL, runs on the reset clock with interrupts masked, and is
about 7.5 KB.

It counts on the reset state. Entered any other way - ST's bootloader leaving by
Go or by a DFU leave (DEV-1316), with no reset flag set, a clock other than
MSIS, or the vector table elsewhere - it resets first, once. Not while docked:
the dock may still hold BOOT0 high, and the reset would go back into ST's
bootloader. Then, and if the state still looks wrong after that one reset, it
puts the reset state back itself: MSIS at 4 MHz as the system clock, the bus
prescalers at 1, the voltage boost off, and its own vector table, so its own
fault handlers are the ones that run.

At a reset it reads the reset cause (and clears the flags), reads the records,
checks the app slot's header, stack pointer, reset vector and CRC (with the CRC
peripheral, after checking it against the software CRC), and runs
`ShimFwu_bootRun()` (section 5). **Every read of flash it makes is a flagged
read** (`FwUpdate/shimmer_fwu_flashread.h`): a word a power cut tore - a record,
or the app slot cut mid-copy - fails the flash's error check, and the NMI or
bus fault it raises is taken as that read's error, the load stepped over. The
read stays flagged a few cycles after its last load, and checks the error flag
itself, in case the NMI comes late; long reads clear a correction (`ECCC`) as
they go, so it cannot hide a double error (`ECCD`). An NMI that still comes
after a read, for an error outside the boot stage's own code, is cleared and
ignored: what that read returned fails its own check (the record CRC, the image
CRC), and a reset would meet the same error at every start. So is an NMI that
finds `ECCD` already clear: the late or second NMI for an error a read has
already dealt with (the boot stage runs on MSIS and has no other NMI source). So a torn app slot
reads as no image, the decision runs, and `0x09` and the button still work; an
error in the boot stage itself, or any other NMI or fault, resets the chip.
Every wait on the flash, the regulator and the watchdog has a time limit; the
error flags left from before an operation are cleared before it, not counted
against it. Before it jumps it locks the flash and puts the voltage range back
to its reset value.

**The watchdog during a copy.** The boot stage's code and the app slot are both
in bank 1, so while the app slot is erased or written the CPU waits for the
flash, and the time limits cannot run: a flash operation that never ends would
hang the boot stage with the battery draining. So a copy starts the watchdog
first (about 65 s, fed as the copy goes). The watchdog cannot be stopped, so a
boot stage that started it and then has nothing to start leaves through a
reset, which stops it, and marks that reset in the hand-off block
(`FWU_REQUEST_NO_COPY`): the next start copies nothing and goes straight to ST's
bootloader or the wait. A unit whose option bytes run the watchdog in Stop mode
waits in a loop that feeds it instead of in Stop.

Before it starts the firmware it starts the watchdog with a long first
timeout, about 65 s, which covers the firmware's start-up; the firmware sets its
own 10 s timeout once it is up. Until then `petWatchdog()` writes the reload key
straight to the watchdog, so the long steps of start-up that feed it (the SD
card waits, and the Bluetooth retries through the LED timer) feed the boot
stage's one too.

It shares a block with the firmware in the RTC backup registers 24-31
(`FwUpdate/shimmer_fwu_handoff.h`), which keep their contents across every
reset while the backup domain is powered. None of it lasts long:

| Word | Written | Cleared or replaced |
|---|---|---|
| Reset cause | by the boot stage at every start | at the next start |
| Request | by the firmware just before it resets: for ST's bootloader (`0x09` or the button hold, only with external power), or marking a reset it chose; by the boot stage before its own reset after a copy (`FWU_REQUEST_NO_COPY`) | by the boot stage as soon as it reads it |
| Starts that never got healthy | +1 by the boot stage at each start that was not a chosen reset | set to 0 by the firmware after 10 s of its main loop, and by the boot stage when it starts a trial, when an `ADOPT` of a new image is written, and when it enters ST's bootloader |
| Compaction request | by the firmware when a record would not write | by the boot stage once a compaction has worked, or when there is nothing to compact |
| Pending record | a `CONFIRM` or `RESULT` the firmware could not write | by the boot stage once written, or once it no longer applies |

The update's own state (install, trial, confirm, result) is in the flash
records; the block only carries what the firmware could not write there. A
backup-domain reset clears the registers. The firmware's LSE recovery
(DEV-866) and an RTC clock change force one, and the firmware saves the block
(and backup register 18) before and puts it back after; a flat battery or a
tamper event clears it for good. Whether a switch-off clears it depends on
whether the backup domain stays powered, which is a bench check (section 9).
The block then reads as invalid and the next start uses defaults: no request, a
count of 0. The firmware's own backup registers are 0 and 19
([timekeeping](SHIMMER3_TIMEKEEPING.md)) and 18 (the Bluetooth reboot count,
DEV-1824).

`scripts/fwu_make_images.py` (firmware repository) stamps the firmware's
header with its length and CRC and writes `LogAndStream_Shimmer3R_update.hex`
(the firmware alone) and `LogAndStream_Shimmer3R_combined.hex` (boot stage and
firmware). Both carry a start address in the boot stage, so a debug session or
a programmer's start command that honours it starts where the unit does. It
refuses a hex cut short, with anything after its end record, or with
conflicting records; given the `.elf` files (the build and CI do), a hex whose
bytes are not exactly the `.elf`'s (a record missing, a tail cut at a record
boundary); and a header with the wrong magic, version, product or link address,
or a stack pointer or reset vector the boot stage would refuse. The build
deletes the images of an earlier build before it runs (and, without Python 3,
does not run it), so a failed check leaves none. CI always runs it, and also
checks the boot stage against the hash pinned for its `BOOT_STAGE_VERSION` in
`BootStage/boot_stage_hashes.txt`, so one version always means one boot stage;
a version listed twice is refused, so a later line can never replace a released
one. `scripts/test_fwu_make_images.py` tests each of these refusals. [Programming](SHIMMER3_BUILD_AND_PROGRAMMING.md)
section 5.2 says which file goes where.

## 7. Updating over USB

The update runs over the dock protocol on the USB-C port
([SHIMMER3_DOCK_PROTOCOL.md](SHIMMER3_DOCK_PROTOCOL.md)), as component
`UART_COMP_FW_UPDATE` `0x0C`, and only while USB owns the link (the SD card's
owner; DEV-1650 keeps only the owner's link up). Over the dock UART the
component answers `BAD_CMD`, so the dock path is unchanged. The work is in
[`FwUpdate/shimmer_fwu_session.c`](../FwUpdate/shimmer_fwu_session.c), which
does not know the link, so Bluetooth (DEV-1178) will call the same code.

### 7.1 Commands

All values are little-endian. Every SET of the right length is answered with
the status reply (section 7.2) as a `UART_RESPONSE` for component `0x0C` and
the same property; a SET whose payload is the wrong length is answered with the
dock protocol's `BAD_ARG` frame instead.

| Property | Action | Payload | What it does |
|---|---|---|---|
| `0x00` capability | GET | none | Reply: protocol version 1, layout 2 (copy-install), boot stage version (2), largest image (4), largest data block (2: 112 over USB), 2 bytes 0 |
| `0x01` start | SET | image length (4), version major (2), minor (1), patch (1), image CRC-32 (4), flags (1: bit 0 = allow an older version) | Starts a session for this link. The first time after a flash from outside, the firmware first copies itself into a holding area and answers `BUSY` until that is done: send start again. After End it answers `BUSY` and changes nothing |
| `0x02` data | SET | offset (4), then 16 to 112 bytes, a multiple of 16 | Writes the block at the offset the unit expects. A block it already has is compared, not written again. A write that fails gives the download up (11 or 18) |
| `0x03` end | SET | none | Checks the image (header, stack pointer and reset vector, length, CRC, version, battery), records the install, and resets about 2 s later once the unit is quiet: at most about 60 s later while a host keeps using the drive (section 7.3) |
| `0x04` abort | SET | none | Ends the session; an open download is given up (its area invalidated, last update "refused or abandoned"). After End it answers `BUSY` and changes nothing |
| `0x06` status | GET | none | The status reply |

`0x05` is reserved.

### 7.2 The status reply

| Byte | Field |
|---|---|
| 0 | Session: 0 idle, 1 making the backup copy, 2 receiving, 3 install recorded |
| 1 | Result of the last command (below) |
| 2-5 | The next offset the unit expects; 0 when no download is open |
| 6 | Last update: 0 none, 1 succeeded, 2 failed and rolled back, 3 refused or abandoned, 4 install recorded and not yet done. Back to 0 when a download starts, so after the restart it is this update's |
| 7 | Running firmware: 0 confirmed, 1 on trial, 2 unknown |
| 8-9 | Running version major |
| 10 | Running version minor |
| 11 | Running version patch |

Byte 6 reads 4 from End until the boot stage has done the install; if the unit
is running and it still reads 4, the boot stage could not write its records at
that reset, and the unit restarts once quiet to try again.

Results, with what the host does next:

| Result | Meaning | Next |
|---|---|---|
| 0 | ok | carry on |
| 1 | busy: making the backup (Start); or after End, nothing changed and the reset is coming | Start again; after End, wait for the reset |
| 2 | refused while logging or streaming | wait for sensing to stop, then the same command |
| 3 | another link has a session (Start only; Data, End and Abort from another link answer 12) | wait, or use that link |
| 4 | too large | another image |
| 5 | older than the running firmware | set Start's bit 0, or another image |
| 6 | battery below the limit, or external power went less than a minute ago (a battery just off charge reads high) | charge, or plug in |
| 7 | the running firmware is itself on trial | wait for it to be confirmed (a few seconds) |
| 8 | bad offset (bytes 2-5 say which) | send from that offset |
| 9 | bad length | fix the command |
| 10 | a repeated block differs from what was written | Start again |
| 11 | a flash write or erase failed; the download (or the backup) is given up | Start again: it begins from offset 0 on erased pages. Nothing restarts |
| 12 | no session | Start |
| 13 | bad image | another image |
| 14 | the records need the boot stage first (nearly full, a record that would not write, or a running image they do not confirm) | wait for the unit to restart by itself (once quiet), reconnect, Start again |
| 15 | older than the floor (section 7.3) | another image |
| 18 | a lasting flash fault: a holding area has failed twice since this start, or both have, or the boot stage could not compact the records | stop. A power cycle clears the count; if the fault stays, the unit needs ST's bootloader or the dock |

16 (option 1's) and 17 (Bluetooth's) are not used here.

### 7.3 Rules

- **One session at a time**, owned by the link that started it. A session with
  no command for 60 s ends, and its download is given up. Any command from the
  session's own link keeps it, status included; capability, and anything from
  another link, does not. Logging or streaming turns USB off, so the session
  waits for it to stop rather than timing out.
- **Battery:** start and end are refused below **40 %** charge, unless the unit
  is on USB power or docked. The percentage uses the same curve as the Java
  driver (`ShimmerBattStatusDetails.battPercentageToBattVoltage`): 40 % is
  3.795 V. The limit is `FWU_MIN_BATTERY_PERCENT`, and can be changed at run
  time. For a minute after external power goes (`FWU_BATTERY_SETTLE_S`) the
  battery is not trusted, since one just off charge reads high, and start and
  end answer 6. If external power has gone by the time of the reset after End,
  the reset waits until the battery reads above the limit.
- **No older version** unless start sets bit 0. The same version is allowed.
  End checks the version in the image's own header, not only what start said.
- **Never below the floor**, `FWU_MIN_IMAGE_VERSION` in
  `FwUpdate/shimmer_fwu_session.h`: the first release with the boot stage. Bit 0
  does not lift it. Start checks the version it is given and End the image's
  own header, and both answer 15. The floor is `v1.01.031` for now, as decided
  for both layouts on 22 December 2026. v1.01.031 and v1.01.032 are releases
  without a boot stage that still pass it; they have no image header, so End
  refuses them anyway. It is set to the first boot-stage release's version
  when that release is cut, and raised if a later boot stage needs something
  older firmware lacks.
- **Not while logging or streaming:** start, data and end answer 2 and the
  session stays, so the host carries on once sensing stops. The backup copy
  stops when sensing starts (start begins it again).
- **The backup copy** runs a page at a time from a task, then checks itself two
  pages at a time, so sampling is never held for long. A backup that fails
  answers 11, and the next start makes it in the holding area with fewer
  failures. A holding area that fails twice since this start is not written
  again: if it is needed (both have, or the download's has), start answers 18.
  A backup nobody polls for 60 s stops.
- **No update while the running firmware is itself on trial**, nor while the
  running image is not the one the records confirm (an outside image whose
  record would not write): that answers 14, and the restart that compacts the
  records puts it right.
- **The firmware's own restarts wait for a quiet unit**: the reset after End,
  and the restart for a compaction (after 14). Both wait while logging or
  streaming, while a host uses the SD card (the USB drive read or written in
  the last 10 s, a Bluetooth file transfer running, or the dock owning the
  card), and for 10 s after external power comes or goes
  (`FWU_RESTART_POWER_STABLE_S`: a host that has just found the unit opens its
  drive). The reset after End waits for the card at most 60 s
  (`FWU_RESTART_CARD_WAIT_MAX_S`), so a host that keeps reading the drive
  cannot hold the update back; the restart for a compaction and the Bluetooth
  reboots wait for it as long as it takes, so on a dock that owns the card
  they wait until the unit is undocked (by decision: the dock's PC may be
  writing the card, which the MCU cannot see). The restart for a compaction
  and the Bluetooth reboots also wait 5 s after the last update command other
  than Status (`FWU_RESTART_QUIET_S`), so its reply has gone (the reply that
  said 14, or an Abort's; a host polling Status does not hold them off). A
  session that timed out owes no reply, and nothing waits for it. The restart
  for a compaction does not happen at all if the boot stage could not compact
  at this start (start then answers 18).
- A unit that resets during a download starts again from offset 0.

### 7.4 The host's side

1. Send capability over USB. A unit that answers `BAD_CMD` there has no boot
   stage yet: it needs the combined hex through ST's DFU or the dock first.
   (Over the dock UART every unit answers `BAD_CMD`: the update is USB only. So
   does a unit whose USB is up while another link owns the SD card, which a
   replug of the USB-C cable sets right.)
2. Send start, again while it answers busy. On any other answer than 0, follow
   the table in section 7.2.
3. Send the blocks, each at the offset the last reply gave. After a dropped
   link, read status and carry on from its offset; on 11, start again.
4. Send end. The unit resets about 2 s later once quiet, at most about a
   minute later while a host keeps using the drive.
5. Wait about 30 to 40 s for the unit to come back, then read the status, and
   decide in this order, the version last:
   - byte 0 not 0: the session from before the restart is still open (the
     unit did not restart): wait and read again;
   - byte 6 = 4: the install is still to do (the unit restarts to do it): wait
     and read again;
   - byte 6 = 2: rolled back to the previous firmware, whatever the version
     says (it may be the same version);
   - byte 6 = 3: the update was given up before a trial (the install could not
     be written into the app slot): the previous firmware runs;
   - byte 6 = 1 and byte 7 = 0: done, the new firmware confirmed;
   - byte 7 = 1: the new firmware on trial: read again shortly;
   - then the version (`UART_PROP_VER`) for the record.

   No answer by about 4 minutes: the unit needs ST's bootloader or the dock. (A
   trial image that hangs costs two 65 s watchdog starts and the copy back,
   about 2.5 minutes, before the previous firmware answers.)

Consensys does not need to change for this to be safe: its regular reads (MAC,
version, battery every 3 s over USB) simply see the unit come back.

**ST's bootloader and the dock take any release**, older than the floor
included: they are the recovery routes, and a unit in trouble may need an old
release that is known to work. A release from before the boot stage removes it
(section 9). A host may warn before flashing such a file to a unit that has a
boot stage, but must not refuse it:

- The unit has a boot stage if it answers the capability query over USB.
- A file is from a release with a boot stage if it holds the image header's
  magic `S3RF` (`0x46523353`, little-endian) at `0x08008400`. Both release
  files do, the update hex and the combined hex. A combined hex also holds
  the boot stage's marker `BOOT` (`0x544F4F42`) at `0x08000040`.

**Through ST's bootloader or the dock, flash only a combined hex** (or a
release from before the boot stage), never the update hex: those routes erase
the chip (the dock always does, below), and an update hex has nothing at
`0x08000000`, so the unit would be left with no code to start at all. A host
must refuse a file that holds the image header but not the `BOOT` marker for
these routes. The update hex goes only to the update commands above.

**The dock route erases everything.** Consensys's dock flash (`BootStm32`,
`-e`) mass-erases the chip before writing: the configuration and calibration
in infomem, the update records and both holding areas go with it. Consensys
does not put the calibration back, and puts the configuration back only with
its "Reload" option ticked, and not in every case; the records start again from
nothing, and the boot stage adopts the firmware it finds. A unit's calibration
should be read out before a dock flash and written back after, until Consensys
does it. An update over USB never erases infomem.

### 7.5 Firmware hooks

- `Shimmer_Driver/hal_FwUpdate.c` gives the session its flash (bank 2 only,
  interrupts on), battery, sensing state, the SD card's use by a host, and
  reset; starts it in `Init()`; and at the healthy point (10 s of main loop)
  clears the boot stage's failed-start count and confirms a trial of the
  running image. A record that would not write sets the compaction request in
  the hand-off block, a `CONFIRM` or `RESULT` that would not write goes there
  too, and the session restarts the unit for the compaction once quiet (not if
  the request from before this start was not served).
- Its flash reads are flagged reads: the NMI handler, and the HardFault and
  BusFault vectors (pointed at a handler in a RAM copy of the vector table),
  take a flash error during one as that read's error, and a late NMI for an
  error in bank 2 (which holds no code) is cleared, as in the boot stage; so is
  one that finds `ECCD` already clear within 2 ms of a flagged read, unless the
  clock security system raised it. An
  error anywhere else - the running code - goes to the usual handlers. Infomem
  is read the same way: a torn settings save reports a read error, and the
  configuration falls back to its defaults
  (`Configuration/shimmer_config_load.c`), not an all-0xFF page. A settings
  save programs the page's block 0 (the sampling rate and the sensors byte)
  last, after the rest and the calibration (`InfoMem_update()`), so a save cut
  between blocks leaves block 0 erased and the defaults load, not a
  half-written configuration.
- Command `0x09` and the button hold ask the boot stage for ST's bootloader and
  reset (`JumpToBootloader()`), with external power only; on battery they are
  ignored and the firmware carries on.
- The resets the firmware chooses - after End, a Bluetooth module restart, the
  reboot when Bluetooth advertising will not start, a reboot on disconnect, the
  restart for a compaction - are marked in the hand-off block, so they are not
  failed starts. The Bluetooth reboots (`platform_resetPlannedWhenAllowed()`)
  wait while an update session is open, for 5 s after the last update command
  other than Status (so its reply, an Abort's say, goes out first), while the
  running image is on trial and not yet healthy (a reset would use up one of
  its two starts), and while a host uses the SD card; then they run, once no Bluetooth host is connected
  (one that reconnected meanwhile keeps its link). The module-restart reboot
  and the reboot on disconnect are dropped if sensing has started meanwhile;
  the reboot when advertising will not start waits for the recording to end,
  and is never run while one is on. Every Bluetooth reboot is counted
  (backup register 18, kept across the backup-domain resets), and they stop
  after two in a row until advertising starts, since the boot stage does not
  count them.
- The hand-off block is saved and put back around the backup-domain resets of
  the LSE recovery and an RTC clock change (DEV-866).
- The nBOOT0 option byte is left alone on a start where the board could not be
  identified, rather than flipped and flipped back (two option-byte resets).
- USB starts with or without an SD card (decided 30 November 2026). Before,
  the firmware started USB only when the card initialised, so a unit without a
  working card did not appear on USB at all. Now the CDC port, and with it
  these commands, works without a card. The drive is still there, and answers
  "not ready, medium not present" (sense key 2, ASC 0x3A) to every command
  that needs the card, the way a card reader with an empty slot does. A card
  inserted while USB-C is plugged in is not seen until the cable is unplugged
  and plugged in again, as before. DEV-1650's owner-only link restore keeps
  this, and a stream that a dock change stops brings the owner's link back
  (`LogAndStream_setupDock()`); the SD factory test gives the card back to the
  link that owned it.
- A send on the CDC port waits at most 2 s for the host to take it; a host
  that stays connected but stops reading no longer holds the main loop until
  the watchdog resets the unit. That reply is dropped, and later ones until the
  host reads again.
- Without the firmware, USB still reaches ST's bootloader: hold the button for
  3 s at power-on with USB plugged in. The boot stage reads the button before
  any SD card is involved.
- A long operation bracketed for the watchdog is fed for at most 300 s, so a
  hang inside one still ends in a reset. The card's power-up is bracketed both
  where the firmware takes the card (`Board_sd2Mcu()`) and where FatFs
  identifies it again at the first file access (`BSP_SD_Init()`). The factory test's Bluetooth report
  waits at most 5 s for a line; after one that never goes, the rest of the
  report is dropped until the radio takes it, so a host that disconnects
  mid-test cannot add up to a watchdog reset.

## 8. Tests

[`Test/host/test_fwu.c`](../Test/host/test_fwu.c) runs the records, the boot
decision and the boot stage's own loop (`ShimFwu_bootRun()`) against a
simulated flash that can cut the power at any write or erase, in both ways a
write can tear, and that refuses to write a place twice between erases; the app
slot and the holding areas are a model whose copies can fail or be cut. It
walks a power cut at every record of an update, at every step of a
compaction, and during the copies, and whole updates: a good one, one that
never confirms and is rolled back, an abandoned download, a flash from outside,
120 updates in a row through several compactions. It also covers copy failures
in the app slot and in either source, a record whose two places will not program,
records that cannot be written at all, a `CONFIRM` handed to the boot stage, an
outside flash before a pending install, a compaction during a trial, a dead
page 1 and two valid pages. From the second review's round 2: an app slot page
that never programs (the install given up, the old firmware restored, no copy
at later resets), a cut copy followed by a bad backup, each record of a
confirmed and of a rolled-back update made unreadable in turn (with and without
a later download erasing the backup), a dead second page through 300 updates, a
compaction header that lands but reports failure, the records blocked with an
outside image, a healthy trial, a bad backup, a `TRIAL_FAILED` that will not
write, the start limit while `ADOPT` cannot be written and under a debugger,
the reset that leaves the watchdog behind, and the rules each earlier mutation
left untested (compaction thresholds and limits, pending records, the hand-off
check word, the bus-error test of a flagged read). The tests that make a record
unreadable make both its copies so. For the two copies: a power cut in a
record's first copy and in its second; one copy, or both, that will not program
or that stores a wrong byte although its write reported success (the
read-back); either copy of the page header bad; a format 1 page, which is not
read; and, for nine update histories (confirmed, rolled back, a trial after one
start and after two, an outside image backed up, a compaction during a trial,
the same image installed again), each copy of each record and of the header
unreadable or wrong in turn, which must change nothing: the same state, and the
same six resets after it.

[`Test/host/test_fwu_session.c`](../Test/host/test_fwu_session.c) runs the
update session against a simulated 4 MB flash with fault injection: a whole
update with the backup, install and confirm, resume and repeated blocks, two
links, every refusal, a corrupt image, backup failures in one and both areas,
sensing and the timeout during a backup, abort and the commands after End,
records that cannot be written (End, the records nearly full, the `CONFIRM`),
a running image the records do not confirm, a wrapping offset and bad vectors,
the session kept alive by status and the reset held for a low battery. From
round 2: a holding area that keeps failing (11, then 18), passing faults in
each, an `INSTALL` that lands but reports failure, when the Bluetooth reboots
must wait, a same-version rollback, the restarts held for the card, for power
to settle and for the reply, a battery just off charge, another link's status,
and a host that follows section 7.4 to the letter through each fault and always
ends installed or with 18.

[`Test/host/test_config_load.c`](../Test/host/test_config_load.c): a settings
page with any one of its 32 words unreadable gives the defaults.

`scripts/test_fwu_make_images.py` (firmware repository) runs the image tool on
broken builds; `Test/hil/test_rig_offline.py` checks that a release run picks
the image `build-info.json` names.

[`Test/host/test_fwu_model.c`](../Test/host/test_fwu_model.c) is a fault
simulator: the real records, boot loop and session on a simulated flash, with
a copy of the boot stage's start-up and copy routine, and a host that follows
section 7.4. From 30 start states it runs seven update sequences and repeats
each for every single fault at every step (cuts and failed writes and erases
of each kind, resets, the hand-off block lost, sensing, a silent host, power,
an outside flash, a dead page, an unreadable word), and checks the unit ends on
the newest good firmware, never starts a failed or older image, tells the host
the truth and takes the next update. A status-page word it makes unreadable is
one copy of a record or of the header, and each place of a page's first 61 and
last 52, and four between, is tried in turn; its states include pages at and just past the point
where the boot stage compacts (place 448) and at Start's limit (496). CI runs
four states with the good and bad sequences (about 150,000 runs, under two
minutes); `test_fwu_model full` runs all of them (about 3.5 million, about 5
minutes on 12 cores). The outcomes it accepts are listed in the file,
narrowly: the only copy of an image unreadable while a bad image is on trial,
an app slot word unreadable, a dead page, the "last update" byte after the
same image is installed again, and an outside flash while End waits for its
restart (the waiting update is installed over it). No status-page word gives
any.

Mutation: of the second review's 150 changes to this code, 102 are caught and
8 survive, all of them equivalent to the code (6), the step limit's value, or
the step-over length of a faulting load (a target check); 35 no longer apply to
the rewritten code, for which 35 more were made, all caught but 2 equivalent.

The boot stage's hardware layer (`BootStage/boot_hw.c`) and the firmware's
flash and fault handling run on the unit only: the bench checks in section 9
cover them (DEV-1667).

## 9. Decisions and pending items

Decided 23 December 2026, from the last review:

- **Every record and the page header are stored twice** (section 4.1), each
  copy read back after it is written, and read from whichever copy checks out.
  The fault simulator found one unreadable record word able to lose an
  update's state in four ways (an `ADOPT`, a page header, a `TRIAL` after a
  compaction, a `CONFIRM`) and to misreport a rollback (a `TRIAL_FAILED`); the
  second copy covers them all, where separate rules covered one each. Those
  rules were taken out again. The record format is 2; the boot stage compacts
  below 64 free places and Start needs 16. Both copies of the same record lost
  is accepted.
- **Normal update: the latest successful image wins.** A new image stays on
  trial until it is healthy and is rolled back if it is not, as before. ST's
  bootloader and the dock stay a separate route that writes no records: the
  image they flash starts, adopted, with no trial.
- **The reboot when advertising will not start never cuts a recording**: held,
  it waits for the recording to end (section 7.5).

Decided 22 December 2026, from round 2 of the second review (items in
brackets), with every finding treated as real until testing shows otherwise:

- **A failed install falls back** (1): two failed copies into the app slot
  give the update up and restore the old firmware; restore has its own tries.
- **Losing a record never strands a good image** (2, 16, 17): section 4.3, and
  steps 3, 7 and 8 of section 5.
- **A late NMI for a flagged read is not a reset loop** (3); the boot stage
  checks `ECCD` itself after a read, and clears corrections as it reads (30).
- **With the records blocked, an outside image and a healthy trial start**
  (4, 5), and an unwritten `ADOPT` does not clear the start count (25).
- **A torn settings page gives the defaults** (6), and a save programs block 0
  last, so a save cut between blocks gives the defaults too.
- **The last-resort image is adopted** when the records can be written, so the
  unit can still be updated (from option 1's review).
- **The reset after End waits for the card at most 60 s**, and a dock that owns
  the card counts as using it; **the card's second power-up** (the first file
  access) is bracketed for the watchdog (from option 1's review).
- **The version floor is v1.01.031** for both layouts (decided 22
  December 2026).
- **One holding area's fault is reported as lasting** (7: 18), and 11, 14 and
  18 each say what the host does next (8, section 7.2).
- **The Bluetooth reboots wait, not drop** (9), also through a trial that is
  not yet healthy (19); every module-restart reboot is counted, and the count
  survives the backup-domain resets (18).
- **The firmware's own restarts wait for a quiet unit** (10, 28): section 7.3.
- **A copy runs under the watchdog** (11), and the boot stage leaves through a
  reset when it then has nothing to start.
- **The release run picks the image `build-info.json` names** (12); the rig
  starts a unit at `0x08000000` after a DFU flash (32).
- **The update hex is never flashed through ST's bootloader or the dock** (13),
  and the calibration is not put back by Consensys after a dock flash (14):
  section 7.4.
- **A dead second status page is compacted past in place** (15), never during
  a trial; a header that lands although its write failed is read back.
- **The host reads byte 0 and byte 6 before the version** (20, 24); status
  from another link does not keep a session (21).
- **An entry from ST's bootloader that cannot be reset** (docked) **puts the
  reset clock and vector table back itself** (22).
- **The records are read again after every compaction** (23); the flash error
  flags of an earlier operation no longer fail the next (29).
- **The SD factory test hands the card back to its owner** (27); a stream
  that a dock change stops brings the owner's link back (31); the factory
  test's Bluetooth report gives up after one line that never goes (31); a CDC
  send waits at most 2 s (30).
- **The image tool checks the hex against the `.elf`**, refuses anything after
  the end record, the wrong product, header version and vectors, and a version
  listed twice in the hash file; the build deletes old images first (32).
- **A start under a debugger is counted but never sends the unit to ST's
  bootloader** (30); a wait in Stop mode is a feeding loop where the option
  bytes keep the watchdog running in Stop (30).

Decided 22 December 2026, from round 1 of the second review of this
implementation (the findings' numbers in brackets):

- **A failure writing the app slot never costs the download or the copy** (1,
  5, 21): the copy checks its source first and reports which side failed
  (section 5).
- **Flash errors are read errors, and only in flagged reads** (2): section 6.
- **A record that will not write is compacted past** (3, 24): sections 4.3 and 5.
- **An image flashed from outside beats a pending install** (6).
- **The boot stage's waits are bounded and the watchdog is fed through a copy**
  (9); it resets first when entered without a reset (10); it locks the flash and
  restores the voltage range before the jump (11).
- **Chosen resets and starts under a debugger are not failed starts** (17, 31);
  the trial still counts every start, the button included, as decided before.
- **DEV-1650 is merged in**, with USB kept without a card (12, 13), and `0x0C`
  answers only while USB owns the link.
- **An LED during a slow install or restore (16)** stays pending with the
  rollback LED below: an install copies about 350 KB (a few seconds with the
  CRC peripheral; much longer on its software fallback) with the LEDs dark.

Decided 3 December 2026, from the first review of this implementation:

- **A firmware start is never left uncounted** (section 5, step 4), and the
  boot stage's watchdog is fed from the start of the firmware's start-up
  (section 6).
- **Sensing is checked at every update command**, and the reset after end
  waits for it (section 7.3).
- **A failed image stays failed** when flashed again from outside (section 5,
  step 5): kept as it is, and documented.

Decided 30 November 2026:

- **The boot stage is not write-protected.** No option byte locks its 32 KB.
  The firmware never writes it (its flash writes are limited to bank 2), but
  ST's bootloader and the dock can, so a combined hex or an old release
  flashed that way replaces it. Revisit once the boot stage has been in the
  field for a while.
- **Healthy means 10 s of the main loop.** Bluetooth failing to start
  (DEV-1444) does not stop a trial being confirmed: it has nothing to do with
  the update unless it fails during one, and a unit with a Bluetooth fault
  could otherwise never be updated. A crash after the healthy point is not a
  failed start: that firmware has proved it starts.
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
    a boot stage. The host sends that as the combined hex, because the unit no
    longer answers the capability query, and it brings the boot stage back. The
    records left in bank 2 do no harm: the boot stage adopts the firmware it
    finds, as it does any image flashed from outside.
- **The instruction cache is invalidated** before the firmware's first read of
  flash after each write or erase in bank 2, so the image's CRC check reads what
  was written.
- **The boot stage waits in Stop 0** when nothing valid is left on battery. A
  rising edge on dock detect, the button or USB power wakes it.
- **The hand-off block is in the RTC backup registers 24-31**, not RAM, so it
  survives a reset whatever the option bytes say about SRAM (section 6).

Pending, to settle while testing. Each is a bench check (DEV-1667), and until it
passes the code assumes the worst case:

| Check | How | Pass |
|---|---|---|
| A torn quad read as a flagged read's last word (round 2, 3) | Tear a record and the app slot's last quad with a power cut mid-write (or write a quad twice through SWD); boot, in the boot stage and in the firmware | The unit starts (or restores), no reset loop; `resetCause` in the hand-off block shows no repeated reset |
| How a double flash error is raised (NMI, bus fault, both, how late) | Same, with a breakpoint on both handlers | Either is handled; note which |
| A flash operation that never ends during a copy (round 2, 11) | Not inducible on demand: check that a copy starts the watchdog (SWD: `IWDG_SR`/`KR` writes after the first app-slot erase) and that a forced reset mid-copy (NRST) restores on the next start | The watchdog runs during the copy; the next start restores or reinstalls |
| Entry from ST's bootloader by Go, docked (round 2, 22) | Dock, `ENTER_BOOTLOADER`, then a Go to `0x08000000` from the dock route; read `VTOR`, `RCC_CFGR1`, `RCC_ICSCR1` over SWD at the boot stage's first instruction after the guard | `VTOR` is `0x08000000`, the clock is MSIS at 4 MHz, the unit starts the firmware, and ST's bootloader is not re-entered |
| The same, undocked, by DFU leave (DEV-1316) | DFU flash then leave | One reset, then a normal start |
| Flash writes in the reset voltage range | The boot stage moves to range 3 first; try range 4 on a bench unit | Note whether range 4 works; range 3 stays |
| The current in the boot stage's Stop wait (35) | PPK2 on a unit with nothing valid, on battery | Below the firmware's own idle current |
| A watchdog the option bytes keep in Stop (round 2, 30) | Set `IWDG_SW = 0`, `IWDG_STOP = 1` on a bench unit, leave nothing valid | The wait loops without resets; restore the option bytes after |
| Whether a switch-off clears the hand-off block (35) | Note the start count, switch off and on, read it | Note the result; the defaults are safe either way |
| `SWAP_BANK` never set (35) | Read `FLASH_OPTR` on every bench unit | 0 |
| The USB drive with no card in Windows, macOS and Consensys (34) | Plug a unit with no card | The drive shows no medium; the CDC port works |
| A CDC host that stops reading (round 2, 30) | Open the port and stop reading it while commands that answer keep coming (a second process on the same port, or a host that closes the port with a reply pending) | No watchdog reset; replies resume when reading resumes |
| The Bluetooth reboots held during a session and a trial (round 2, 9, 18, 19) | Force a module restart (BT reset pin) during an update session, during a trial's first 10 s, and with a dead 32 kHz crystal | The reboot happens after the session ends or the trial is confirmed; with the crystal dead, the reboots stop after two |
| The restarts held while a PC writes the drive (round 2, 10, 28) | Copy a large file to the drive, trigger 14 (fill the records) | The restart comes 10 s after the copy ends |
| The calibration across a dock flash (round 2, 14) | Dock-flash a calibrated unit with Consensys, Reload ticked and not | Record what Consensys puts back; this document says the calibration is lost |
| The image tool's start record with `STM32_Programmer_CLI -s` (round 2, 32) | Flash `_update.hex` to a unit with the boot stage through DFU with `-s` and no address | The unit starts in the boot stage (its start count moves) |
| A settings save cut between blocks or inside one (`fwu.g1.settings_cut`) | Cut the power during a settings write from Consensys at each point (or stop under a debugger after each block of `InfoMem_update()` and reset) | The unit comes back with the full new configuration or the defaults, never Bluetooth off or 0.5 Hz |
| The card identified again at the first file access with a slow card | A card that takes long to power up; start logging after boot | No watchdog reset |
| An LED during a slow install or restore (16), and for a rollback | Open | Decided by testing |

**A limit, by decision:** a flash erase or write in the app slot that never
ends is ended by the watchdog, and the copy is tried again after that reset,
and after every one, since the boot stage cannot tell a slot that hangs from a
cut. Only broken flash does that; the button hold still reaches ST's
bootloader on external power.

The boot stage's hash in `boot_stage_hashes.txt` is CI's build of it, and
changes with every change to the boot stage until version 1 is released; after
that, a changed boot stage needs a new version and a new line.
