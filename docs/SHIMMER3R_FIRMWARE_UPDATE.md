# Shimmer3R firmware update and recovery

**Status: in development (DEV-699, option 1: A/B slots). Nothing here is in a
release yet.** It covers the flash layout, the image header, the update records
and the boot stage's decision, which are in [`FwUpdate/`](../FwUpdate/), the
boot stage, and the update commands over USB (section 7). The same commands
over Bluetooth come with DEV-1178.

## 1. The scheme: A/B slots

A small **boot stage** runs first at every reset and is never updated in the
field. The firmware runs in place from one of two **slots**: slot A in bank 1,
slot B in bank 2. A build only runs at the address it was linked for, so every
release holds two builds of the same source, one per slot, in one file.

A new firmware is received by the running firmware into the slot it is not
running from, checked, and recorded. At the next reset the boot stage starts it
**on trial**. If the new firmware does not prove healthy, the boot stage starts
the previous firmware again from its slot. Nothing is ever copied: switching
firmware, and rolling back, is a choice of slot.

ST's system bootloader is the last resort, used only when no valid firmware is
left (or when asked for), and only with external power.

An update over USB (section 7) never goes through ST's bootloader: the firmware
writes the other slot and resets itself. So it is not exposed to DEV-1316, where
ST's bootloader sometimes loses the start of a new image after a DFU write. The
routes that do use ST's bootloader still are: see section 9.

## 2. Flash layout

[`FwUpdate/shimmer_fwu_layout.h`](../FwUpdate/shimmer_fwu_layout.h) is the one
copy of these numbers.

| Area | Start | Size | Use |
|---|---|---|---|
| Boot stage | `0x08000000` | 32 KB | First code after every reset |
| Slot A | `0x08008000` | 2016 KB | A firmware build linked here (bank 1) |
| Slot B | `0x08200000` | 2000 KB | A firmware build linked here (bank 2) |
| Status page 1 | `0x083F4000` | 8 KB | Update records |
| Status page 2 | `0x083F6000` | 8 KB | Update records |
| Infomem | `0x083F8000` | 32 KB | Unchanged ([InfoMem](SHIMMER3_CONFIGURATION_INFOMEM.md)) |

A firmware image may be at most **2000 KB**, the size of slot B, header
included, so that every release fits both slots. The Release build of v1.01.028
is about 345 KB and the Debug build about 510 KB.

A firmware running from slot B shares bank 2 with the status pages and infomem.
Writing either stalls its code for the length of the write; a firmware in slot A
never sees that. In practice:

- **A settings save** already runs with interrupts off (`InfoMem_update`), so
  nothing else runs during it from either slot: slot B adds nothing.
- **The update records** are a handful per update (download start, install,
  confirm, result), each two 16-byte writes with a read-back after each
  (section 4.1). From slot B each write holds off interrupts for one write. Updates are refused while logging or streaming, so no sample is
  at stake.
- **The download itself** goes into the other slot, in the other bank, so it
  never stalls the running firmware.
- **Compaction** of the records is done only by the boot stage, which runs
  from bank 1.

How long one record write holds off interrupts from slot B is to be measured
on the bench.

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
| 20 | 4 | link address | the slot the build runs in: `0x08008000` or `0x08200000` |
| 24 | 8 | reserved | `0xFF` |

All fields are little-endian. The **CRC** is the standard CRC-32 (zlib, IEEE
802.3: reflected, polynomial `0xEDB88320`, initial and final value
`0xFFFFFFFF`, check value `0xCBF43926` for `"123456789"`). It covers the whole
image, with the CRC field itself counted as `FF FF FF FF`. Any CRC-32 library
computes it: set those four bytes to `0xFF`, run the CRC over the image.

A header is refused if the magic, header version or product ID is wrong, if the
length is shorter than the header, longer than the space it is going to, or not
a multiple of 16, or if the link address is not the slot's own. The two builds
of a release are the same source, so they differ only in their link address,
their CRC and the addresses inside them.

## 4. Update records

The update state is kept as records in the two status pages.
[`FwUpdate/shimmer_fwu_records.h`](../FwUpdate/shimmer_fwu_records.h). **The
boot stage reads this format for the life of the product and cannot be
updated, so once it is released the format never changes**: type values stay
fixed, new types take new values, and a record of an unknown type is skipped.

### 4.1 Pages and entries

Each 8 KB page is 512 entries of 16 bytes, the unit the flash is written in.
**Everything on a page is stored twice**, in two flash writes side by side:
the page header in entries 0 and 1, then each record in a pair of entries
(2 and 3, 4 and 5, and so on). The header:

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic `"FWU1"` (`0x31555746`) |
| 4 | 2 | format, 2 |
| 6 | 2 | reserved, `0xFFFF` |
| 8 | 4 | sequence number |
| 12 | 4 | CRC-32 of bytes 0 to 11 |

Entries 2 to 511 hold up to 255 records, each appended to the first pair with
both entries erased:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | type |
| 1 | 1 | format, 2 |
| 2 | 1 | slot: 0 none, 1 slot A, 2 slot B |
| 3 | 1 | count: start attempts, or a result |
| 4 | 4 | image CRC-32 |
| 8 | 4 | image length |
| 12 | 4 | CRC-32 of bytes 0 to 11 |

Of two pages with a valid header, the one with the higher sequence number is
current. An entry is written once between erases.

**The two copies.** Each copy is read back as soon as it is written (from the
flash: the firmware invalidates the instruction cache, which also serves data
reads of flash, before a read that follows a write; the boot stage runs with
no cache), and a write has worked when at least one copy reads back right,
whatever the write itself reported. If neither does, the write fails as any
failed write does (section 4.4). A reader uses whichever copy checks out (the
chip's error check, then the format and the CRC) and skips a pair with
neither; the list ends at the first pair with both entries erased. So one copy
torn by a power cut, or damaged later, loses nothing. **Both copies of one
record damaged** loses that record: known and accepted.

**Format 2** is the paired layout. Pages written by development builds before
it (format 1) read as invalid: no records, so the boot stage adopts the
firmware it finds. Load the combined image onto such a unit (without a mass
erase: the dock is not needed, and its mass erase also clears calibration and
settings).

### 4.2 Record types

| Type | Value | Written by | Meaning |
|---|---|---|---|
| `DL_START` | `0x01` | firmware | A download into the slot has started. Written just after the slot's first page is erased and before any block is written, so the old image there is no longer valid and the new one is on record before it is in flash. A `DL_START` into the other slot while a trial is on record also confirms that trial: Start is refused while the firmware runs on trial, so the trial's `CONFIRM` was written, and is the record that cannot be read |
| `INSTALL` | `0x02` | firmware | The image in the slot is complete and checked, and the battery is good enough: start it on trial at the next reset. Count = the route it came by: 1 USB, 2 Bluetooth |
| `TRIAL` | `0x03` | boot stage | The slot's image is on trial. Count = its route, copied from `INSTALL` |
| `ATTEMPT` | `0x04` | boot stage | One start of the trial image. Count = starts so far |
| `CONFIRM` | `0x05` | firmware, or the boot stage for it | The trial image reached the healthy point. Applied even with no trial on record (its `TRIAL` could not be read): it names the slot, the CRC and the length. It becomes the confirmed firmware, and the slot it replaced keeps the previous firmware as the fallback. **Sets the last update to succeeded**, by the trial's route |
| `TRIAL_FAILED` | `0x06` | boot stage | The trial image used up its starts. The confirmed firmware starts again. **Sets the last update to failed and rolled back**; the route of the last successful update stays |
| `ADOPT` | `0x07` | boot stage | The slot's image becomes the confirmed firmware: an image no record names (programmed from outside: ST's DFU, the dock, a debug probe), or the fallback when the confirmed firmware is damaged. Count = the route of a new image from outside: 3 ST's bootloader, 4 the dock; such an ADOPT **sets the last update to succeeded**. Count 0 (the fallback, or a compaction) changes neither |
| `REJECT` | `0x08` | either | The slot's image must never be started: a download that was refused, or an install that could not be tried |
| `RESULT` | `0x0B` | either | Outcome of the last update. Count: 0 none, 1 succeeded, 2 failed and rolled back, 3 refused or abandoned. Written for an update that was refused or abandoned, and by compaction; a success or a rollback is set by `CONFIRM`, `TRIAL_FAILED` or `ADOPT` themselves. A `CONFIRM` or `RESULT` the firmware could not write is written for it by the boot stage after its compaction (section 4.4) |
| `KNOWN` | `0x0C` | boot stage | A valid image kept in the slot as the fallback: the other half of a full flash. If that slot was the confirmed one, nothing is confirmed until the `ADOPT` that follows |
| `ROUTE` | `0x0D` | boot stage (compaction) | How the last successful update came. Count = the route (below) |

`0x09` and `0x0A` are not used by this layout.

**How the last successful update came** (the route, in the status reply's byte
12):

| Route | Value | How the unit knows |
|---|---|---|
| USB | 1 | The update commands over USB-C: the link is in `INSTALL` |
| Bluetooth | 2 | The update commands over Bluetooth (DEV-1178): the link is in `INSTALL` |
| ST's bootloader | 3 | A new image from outside, found after the boot stage entered ST's bootloader (`0x09` or the button hold): it leaves a marker in the hand-off block first (section 6) |
| The dock | 4 | A new image from outside with no marker. The dock forces ST's bootloader with BOOT0 and NRST, so the boot stage never runs before it. SWD is not told apart from the dock: it is not a route used in the field |

The route changes only when an update succeeds. A failed trial, a refused or
abandoned download, or a tool flash that leaves no valid image changes it not.

A migration from a release without the boot stage reads as the dock (4), even
when it went through ST's DFU: the old firmware enters ST's bootloader itself,
so no marker is left. Every later update reports its real route.

### 4.3 What the records say a slot holds

Replayed in order, the records say for each slot: nothing known, a download in
progress, an image waiting to be tried, the image on trial, the confirmed
firmware, the fallback, or a rejected image, each with its CRC. An image in a
slot is **named** when the records say that slot holds that CRC.

- **A valid image no record names** was programmed from outside, and the boot
  stage adopts it.
- **An image the records name is never adopted**: a download in progress,
  one waiting to be tried, one on trial, a failed trial or a refused download.
  It becomes confirmed only by passing a trial.
- **So the same bytes flashed again stay rejected.** A failed or refused image
  is left in its slot with a valid CRC, and the records are the only way to
  tell it from a fresh flash: this is what stops a rollback undoing itself at
  the next reset. Flashing that exact image again (a debug launch of an
  identical build, or ST's DFU writing one slot) does not start it; with
  nothing else to run the unit goes to ST's bootloader or waits. A build with
  any change has a new CRC and is adopted; a mass erase, as the dock route
  does, clears the records. Decided 1 Dec 2026: kept as it is.

### 4.4 Power cuts

A write cut short by a power cut either fails the chip's error check on every
later read, or reads back with a wrong CRC. A cut during a record's first copy
means the second is never written: the pair is skipped and the record before
it stands. A cut during the second copy leaves the first, which carries the
record.

**The order at Start: the erase, then the record.** Start erases the
destination slot's first page (its vectors and header), and only then writes
`DL_START`. Until the erase the slot's old image is complete and valid, and
renaming the slot first would leave an image no record names, which the boot
stage would adopt and start untried: after a reset before the first block, an
Abort or a timeout. A cut between the erase and `DL_START` leaves the slot
empty under its old name: an empty fallback, which the boot stage skips. So a
cut at any point leaves either the old firmware confirmed or the new one on
record, and the boot stage never takes a half-made update for an outside flash.
A port of this code (the Bluetooth branch, host-core's model) must keep that
order.

A cut write might also leave an entry that reads back as erased, if only some of
its error-check cells were programmed; whether the STM32U5 can do this is not
confirmed. With both copies so, the pair reads as blank: the scan stops there,
the next write to that pair may be refused, and nothing is ever written past
it (a failed pair that is not blank is stepped over instead). The boot stage copes with any record that will not write: it compacts
once onto the other page and tries again, and if that fails too it writes
nothing more at this reset and starts the best valid image (section 5). The
firmware's own record writes then fail, so an update is refused (result 11)
rather than half recorded, and:

- until the next reset, Start answers 11 before it erases anything, so a host
  that retries costs no erases;
- the firmware asks the boot stage to compact at the next reset (a word in the
  hand-off block, section 6), and hands over a `CONFIRM` or `RESULT` that would
  not write, which the boot stage writes after the compaction. A trial that
  proved healthy is so confirmed without another counted start;
- once no session is open, nothing is sensing, the host has left the USB
  drive alone for 10 s (so no write of its is cut), the dock does not have
  the SD card (start-up would take it back from a PC writing it through the
  dock) and 5 s have passed since the last update command (so its reply, an
  11, goes out first: the main loop sends it), the firmware restarts itself (a reset keeps the hand-off block, which
  a switch-off may not), and the boot stage compacts. A Bluetooth SD file
  transfer is not waited for: the restart ends it, as a disconnect does. It does not restart again if a compaction asked for before
  its start was not done: the boot stage could not, and a restart would only
  loop.

### 4.5 Compaction

Only the boot stage compacts: when fewer than 64 entries (32 records) are
left, so the firmware always has room for a whole update (Start answers 14
with fewer than 16 entries, 8 records, left), and when the firmware asked for it
after a record would not write. The request stays until a compaction has
worked, so one cut short is tried again at the next reset. Both are skipped
while the firmware is failing to get healthy (2 or more failed starts in a
row), so a bad page is not erased at every start of a start loop. With neither
page valid, the records start on page 1, or on page 2 if page 1 will not erase
or take its header. A compaction erases the other page,
writes the current state there as records (in pairs), writes that page's header
with the next sequence number (this is the commit: its first copy is enough),
and then erases the old page. A
power cut before the header is written leaves the old page current; a cut
after it leaves the new one current.

## 5. What the boot stage does at a reset

[`FwUpdate/shimmer_fwu_boot.c`](../FwUpdate/shimmer_fwu_boot.c) decides from
the records and a few facts: whether ST's bootloader was asked for (command
`0x09` or the button hold), whether the unit has external power (USB or the
dock), whether each slot holds a valid image and which, and how many times in a
row the firmware has started without reaching the healthy point. In order:

1. **ST's bootloader asked for, with external power:** enter it. On battery the
   request is ignored, because ST's bootloader never sleeps.
2. **An install pending:** if the slot still holds that image and it is not the
   confirmed one, record it as on trial. Otherwise reject it.
3. **A trial on:** start the trial slot again, up to **2 starts**. Every start
   counts, whatever reset the chip: the watchdog, the firmware's own reset, a
   fault, a power cut. After 2 starts without a `CONFIRM`, fail the trial. If
   the start cannot be recorded, the trial is not started at this reset: an
   uncounted trial could never be rolled back. But if the boot stage's last
   start was this trial, and the firmware has cleared the failed-start count
   since (it reached the healthy point), the trial is confirmed: the boot
   stage writes the `CONFIRM` that cannot be read (section 6).
4. **A valid image no record names:** adopt it, slot A first. When both slots
   hold one (a full flash), slot B is kept as the fallback and slot A adopted.
   A new image starts with a clean count of failed starts: the count so far
   was the previous firmware's (often the crash loop the flash is meant to
   end), so the start limit below does not apply to the adoption.
5. **The confirmed firmware:** start its slot if the image there is valid.
6. **The fallback:** if the confirmed firmware is damaged, adopt and start the
   fallback.
7. **Last resort:** a valid image the records reject is adopted (with no
   route: it is not an update) and started rather than nothing, so the
   records name a confirmed slot again and the unit can still be updated. A
   good image is rejected only when both copies of a record about it could
   not be read; one
   that really fails keeps failing, and with external power the start limit
   then sends the unit to ST's bootloader. An image still downloading is
   never started this way.
8. **Nothing valid:** ST's bootloader with external power; otherwise Stop mode
   until USB power, the dock or the button wakes the chip.

**A record that will not write.** Steps 2, 3, 4 and 6 each write a record.
If one will not write, the boot stage compacts once onto the other page and
tries again. If an adoption (step 4 or 6) still will not write, the image is
started anyway and adopted again at the next reset. For any other record the
boot stage writes nothing more at this reset and starts the confirmed firmware,
else the fallback, else any valid image that the records neither reject nor
hold as a download End never checked, slot A first; only with nothing valid
does it go to ST's bootloader or wait. A trial is not restarted by step 3 then,
because its start could not be counted. But when neither the confirmed
firmware nor the fallback is valid, an image waiting for its trial or on trial
is the best left: End checked it, so it is started, uncounted.

A confirmed firmware that has started **10 times in a row** without reaching the
healthy point goes to ST's bootloader, but only with external power. On battery
it keeps starting, because it may still partly work: a bad SD card or a low
battery looks the same to the boot stage as a bad firmware.

The count covers start-up only. A firmware that fails after its healthy point
(10 s of its main loop: at its first battery alarm, say, or its first Bluetooth
connection) has confirmed its trial and cleared the count by then, so neither
the trial nor the start limit catches it, and the previous image is not used:
the fallback runs only when the confirmed image is damaged. Such a firmware
keeps restarting until it is replaced through ST's bootloader or the dock.
Accepted: catching it would need a health check the boot stage cannot make.

The loop that carries these steps out, writing the records and compacting, is
`ShimFwu_bootRun()` in the same file, so the host tests run the boot stage's
own loop, not a model of it.

**ST's bootloader has no way out but a reset.** External power is checked only
on the way in. A unit that enters it (the start limit while docked, nothing
valid, `0x09`) and is then undocked or unplugged stays in it, with no LEDs and
no answer, until it is docked again (the dock drives NRST), reset some other
way or its battery runs flat. A watchdog would not help: ST's bootloader feeds
it. Accepted.

**Started only from a reset.** The boot stage counts on the reset state (the
4 MHz MSIS clock, its own vectors, nothing else running). If it was jumped to,
by ST's bootloader leaving through Go or DFU leave, it resets the chip first.
It takes a start for a jump when:

- no reset flag is set (it clears them at every start), or the clock is not
  MSIS: it resets;
- `SCB->VTOR` is not the boot address (`0x08000000`), with the flags still set
  and MSIS running. That is every unit's first move to a boot-stage release:
  the old firmware never clears the flags and enters ST's bootloader by a jump
  on MSIS, and Consensys's DFU ends with a Go. It resets, but not while docked
  (dock detect high), where the dock may still hold BOOT0 high and a reset
  would go back into ST's bootloader; it then carries on as from a reset,
  which also starts the firmware. It resets for this only once: a word kept in
  SRAM across the reset stops a loop if a real reset ever left VTOR elsewhere.

Checked on a unit on 11 December 2026 for the first case: after a Go, the
reset is taken and the boot stage then starts from it as from any reset.

## 6. The boot stage and the images

The boot stage's source is in the firmware repository, in
`LogAndStream_Shimmer3R/BootStage/`, and the firmware project's own build makes
it: CubeIDE's generated makefile includes `LogAndStream_Shimmer3R/makefile.targets`,
which compiles `BootStage/` and this library's `FwUpdate/` files into
`BootStage/BootStage_Shimmer3R.elf` and `.hex` in the configuration's output
folder. It uses no HAL, runs on the reset clock with interrupts masked, and is
about 6.1 KB.

At a reset it reads the reset cause (and clears the flags), checks each slot's
header, link address, stack pointer, reset vector and CRC (with the CRC
peripheral, after checking it against the software CRC), and runs
`ShimFwu_bootRun()` (section 5). It writes the update records and nothing
else.

Every read of a slot or of the records is flagged. While one runs, a flash
error-check failure (a word torn by a power cut) fails that read instead of
resetting the chip: any NMI then is taken as the read's error, even a second
one for the same error with the flag already cleared, and a precise bus error
at a flash address during the read (which arrives as a HardFault, interrupts
being masked) is noted and the faulting load stepped over. The reads are built
for that (`FwUpdate/shimmer_fwu_flashread.h`): every flash load is a plain
word load with no write-back and outside any IT block, so stepping over one
leaves every pointer and count right; `memcpy` and a byte-pointer CRC loop are
not used on flash that may be torn. The error flags are cleared before each flagged read and
after an error. The firmware's own flagged reads (the records, the other
slot's image and infomem) are handled the same way (section 7.5). Before it starts a slot it starts the watchdog with a long first timeout,
about 65 s, which covers the firmware's start-up; the firmware feeds it during
its long start-up steps and sets its own 10 s timeout once it is up.

It shares a few words with the firmware in the RTC backup registers 24-31
(`FwUpdate/shimmer_fwu_handoff.h`). They keep their contents across a reset
the chip makes itself (the firmware's or the boot stage's reset, the watchdog,
a pin reset) while the backup domain stays powered. A switch-off may clear
them: VBAT is taken to be the regulator rail, not a separate backup supply,
so nothing here must survive one. The words: the reset cause, a request for
ST's bootloader, the count of starts in a row that never got healthy, a marker
that the boot stage entered ST's bootloader, a request to compact the records,
and a record handed over. None of them lasts long:

| Word | Written | Cleared or replaced |
|---|---|---|
| Request for ST's bootloader | by the firmware on `0x09`, or for the 3 s button hold, just before it resets (with external power only). The boot stage also reads the button itself | by the boot stage as soon as it reads it |
| Reset cause | by the boot stage at every start | at the next start |
| Starts that never got healthy | +1 by the boot stage at every start. A trial start and a new image from outside reset it first, so they count as 1 | set to 0 by the firmware after 10 s of its main loop, and by the boot stage when it enters ST's bootloader |
| What the boot stage last started | by the boot stage: ST's bootloader (a marker, just before it enters it), or a trial and its slot, or 0 for anything else | read and replaced at its next start. After ST's bootloader, a new image found came through it (route 3). After a trial, a failed-start count of 0 means that start reached the healthy point |
| Compaction request | by the firmware when a record would not write | by the boot stage once a compaction has worked (or there was nothing to compact) |
| Record handed over | by the firmware when a `CONFIRM` or `RESULT` would not write | by the boot stage once written, or once it no longer applies |

The update's own state (install, trial, confirm, result) is in the flash
records, never here. A backup-domain reset clears the registers. The
firmware's two (the LSE recovery, DEV-866, when the crystal is slow or dead,
and the RTC clock change that forces one after an LSI start) save the block
first and put it back after, so the count and the requests survive them. A
switch-off, a flat battery or a tamper event clears it: the block then reads
as invalid and the next start uses defaults (no request, a count of 0).

The ST's-bootloader marker is set every time the boot stage enters it. If
nothing is flashed there and the unit is then flashed through the dock, the
next start reports route 3, not 4: the dock's flash also goes through ST's
bootloader. Accepted.
The firmware's own backup registers are 0 and 19
([timekeeping](SHIMMER3_TIMEKEEPING.md)).

**The two builds.** The firmware's objects are linked twice: by CubeIDE with
`STM32U5A5VJTXQ_FLASH.ld` for slot A, and again by `makefile.targets` with
`STM32U5A5VJTXQ_FLASH_SLOT_B.ld` for slot B, into `SlotB/`. `SystemInit` takes
the vector table address from the link (`g_pfnVectors`), and so does the image
header's link address, so the same objects serve both slots. The slot B link
flags are a copy of the project's; a change to the project's makefile relinks
slot B, and the image script fails the build if the two builds differ by
anything but the slot offset (`0x1F8000`) in any word.

`scripts/fwu_make_images.py` (firmware repository) stamps each build's header
with its length and CRC and writes `LogAndStream_Shimmer3R_combined.hex`: the
boot stage, the slot A build and the slot B build. It is the one release file.
The build runs it when Python 3 is present (without it, images from an earlier
build are deleted, so no launch flashes stale code), and the CI workflows
always do. It refuses a hex with no end-of-file record and an image too short
for its header. The debug images carry a start-address record with the boot
stage's reset vector, so a debug session starts in the boot stage. In CI it
also checks the boot stage against the hash recorded for its
`BOOT_STAGE_VERSION` (`BootStage/boot_stage_hashes.txt`): units updated over
USB or Bluetooth keep the boot stage they have, so one version must mean one
boot stage, and a boot stage that changes needs a new version.
[Programming](SHIMMER3_BUILD_AND_PROGRAMMING.md) section 5.2 says how it is
flashed.

Run on units on the DEV-1667 bench from 10 December 2026. Still to confirm
against RM0456 or on a unit: how a double flash error is raised (the code
copes with an NMI, a second NMI and a bus error alike), flash writes in the
reset voltage range (the boot stage moves to range 3 first and waits for the
range to be in use), and which Stop level keeps the wake-up lines.

## 7. Updating over USB

The update runs over the dock protocol on the USB-C port
([SHIMMER3_DOCK_PROTOCOL.md](SHIMMER3_DOCK_PROTOCOL.md)), as component
`UART_COMP_FW_UPDATE` `0x0C`. Over the dock UART the component answers
`BAD_CMD` (a frame of the wrong length gets `BAD_ARG` from the dock layer
first, section 7.1), so the dock path is unchanged. The work is in
[`FwUpdate/shimmer_fwu_session.c`](../FwUpdate/shimmer_fwu_session.c), which
does not know the link, so Bluetooth (DEV-1178) will call the same code.

### 7.1 Commands

All values are little-endian. Every SET is answered with the status reply
(section 7.2) as a `UART_RESPONSE` for component `0x0C` and the same property,
except one whose arguments are the wrong size: the dock layer answers that with
`BAD_ARG` before the update sees it (`Comms/shimmer_dock_args.c`). That is a
data block that is not 16 to 112 bytes or not a multiple of 16, or a start,
end, abort or GET with the wrong number of argument bytes.

| Property | Action | Payload | What it does |
|---|---|---|---|
| `0x00` capability | GET | none | Reply: protocol version 1, layout 1 (A/B slots), boot stage version (2), largest image (4), largest data block (2: 112 over USB), **running slot** (1: 1 = A, 2 = B), 1 byte 0 |
| `0x01` start | SET | image length (4), version major (2), minor (1), patch (1), image CRC-32 (4), flags (1: bit 0 = allow an older version) | Starts a session for this link, into the slot the unit is not running from |
| `0x02` data | SET | offset (4), then 16 to 112 bytes, a multiple of 16 | Writes the block at the offset the unit expects. A block it already has is compared, not written again. The block that completes the image header (at `+0x400`) is followed by the header checks: slot, length and CRC against start, version |
| `0x03` end | SET | none | Checks the image (the header checks again, the CRC of the whole image, battery), records the install, and resets about 2 s later: once the host has left the USB drive alone for 10 s and the dock does not have the SD card, for a minute at most |
| `0x04` abort | SET | none | Ends the session. After end the install is already recorded: abort, like start, then answers 1 and changes nothing |
| `0x06` status | GET | none | The status reply |

`0x05` is reserved.

### 7.2 The status reply

| Byte | Field |
|---|---|
| 0 | Session: 0 idle, 2 receiving, 3 install recorded |
| 1 | Result of the last command (below) |
| 2-5 | The next offset the unit expects |
| 6 | Last update: 0 none, 1 succeeded, 2 failed and rolled back, 3 refused or abandoned |
| 7 | Running firmware: 0 confirmed, 1 on trial, 2 unknown |
| 8-9 | Running version major |
| 10 | Running version minor |
| 11 | Running version patch |
| 12 | How the last successful update came: 0 none known, 1 USB, 2 Bluetooth, 3 ST's bootloader, 4 the dock (section 4.2) |

Results: 0 ok, 2 refused while logging or streaming, 3 another link has a
session, 4 too large, 5 older than the running firmware, 6 battery below the
limit, 7 the running firmware is on trial, 8 bad offset (bytes 2-5 say which),
9 bad length (start's image length is not a multiple of 16; a block runs past
the image length; end before the whole image has arrived), 10 a repeated block differs, 11 flash error, 12 no session,
13 bad image, 14 the records are full (reset first), 15 older than the floor
(section 7.3), 16 the build for the slot the unit runs from (section 7.3), 1
start or abort after end: nothing changed, the install is recorded and the
unit restarts about 2 s after end (later while the host writes the USB drive
or the dock has the SD card: up to a minute). What a host does on 11 is in section 7.4.

### 7.3 Rules

- **One session at a time**, owned by the link that started it. A session with
  no command for 60 s ends: Data and End from its link, and Status, each start
  the 60 s again, so a host polling End or Status through a log keeps it.
- **The build for the other slot.** The image must be the build linked for the
  slot the unit is not running from. The unit checks the header as soon as the
  block that completes it arrives, about 1 KB in, and answers 16 to the build
  for the running slot; End checks it again. A refused image ends the session
  and is rejected, so it is never started.
- **A repeated block that differs** from what was written at that offset is
  refused with 10, and the session stays open at the same offset: nothing is
  written, and End's CRC check would stop a mixed image anyway.
- **Battery:** start and end are refused below **40 %** charge, unless the unit
  is on USB power or docked. The reset after end waits for that charge too, or
  external power: a unit unplugged after end with a run-down battery does not
  start its trial until it is charged or plugged in. The percentage uses the same curve as the Java
  driver (`ShimmerBattStatusDetails.battPercentageToBattVoltage`): 40 % is
  3.795 V. The limit is `FWU_MIN_BATTERY_PERCENT`, and can be changed at run
  time.
- **Not while logging or streaming.** Start, data and end are refused while the
  unit logs or streams; the session stays, so the host carries on once it
  stops. Over USB the only sensing reachable is a Bluetooth stream (a log
  cannot start with USB in), and a stream turns USB off, so no command can
  arrive: the session does not time out while the unit streams, and its 60 s
  start again when the stream stops. A stream started after end delays the
  reset until it stops.
- **No older version** unless start sets bit 0. The same version is allowed.
  The version in the image's own header is checked too, not only what start
  said: when the header arrives, and at End.
- **Never below the floor**, `FWU_MIN_IMAGE_VERSION` in
  `FwUpdate/shimmer_fwu_session.h`: the first release with the boot stage. Bit 0
  does not lift it. Start checks the version it is given, and the header
  checks the image's own (section 7.1); both answer 15. The floor is `v1.01.031` (raised
  from `v1.01.030` on 22 December 2026), and is set to the first boot-stage
  release's version when that release is cut. It is raised if a later boot
  stage needs something older firmware lacks. Until then a start for
  `v1.01.031` or `v1.01.032`, which have no boot stage, passes the floor and is refused only at its header
  (13), after start has erased the other slot's first page and with it the
  fallback.
- **No update while the running firmware is itself on trial.**
- A unit that resets during a download starts again from offset 0.

### 7.4 The host's side

Send one frame and wait for its reply before the next: the CDC port keeps only
the first frame of a USB transfer (as before this work,
[SHIMMER3_DOCK_PROTOCOL.md](SHIMMER3_DOCK_PROTOCOL.md)). Read every reply: one
the host has not taken within 2 s is left pending, and replies sent while it
is pending are dropped, until the host reads it or the port goes. Before this,
a host that kept the port configured but stopped reading held the unit's main
loop until the watchdog reset it.

1. Over USB-C, send capability. A unit that answers `BAD_CMD` there has no
   boot stage yet: it needs the release hex through ST's DFU or the dock first
   (through ST's DFU, DEV-1316 can leave it waiting for a reset: section 9).
   Over the dock UART every unit answers `BAD_CMD`, so the check means nothing
   there. Byte 10 says the running slot.
2. From the release hex, take the build for the other slot: the bytes from
   `0x08200000` (slot B) when slot A runs, or from `0x08008000` (slot A) when
   slot B runs, up to the image length in that build's header (at `+0x400`,
   offset 12). The header's CRC (offset 16) goes in start.
3. Send start.
4. Send the blocks, each at the offset the last reply gave. After a dropped
   link, read status and carry on from its offset.
5. Send end. The unit resets about 2 s later, or once the host has left the
   USB drive alone for 10 s and the dock does not have the SD card: a PC
   writing the drive (or the card, through a dock the unit was put on while it
   waited for a charge) delays it, for a minute at most.
6. Wait about 30 to 40 s, then read the version (`UART_PROP_VER`) and the
   status. New version and confirmed: done. New version on trial: read again
   shortly. Old version and last update "failed": rolled back. Old version and
   any other last update (it may still show an earlier update's success): the
   update did not take, for example after a power cut during end; start
   again. No answer by about 2.5 minutes: the unit needs ST's bootloader or
   the dock.

**On 11 (flash error)**, from any command:

- **Data:** the quad-word at that offset may be half written and cannot be
  written again, so sending it again answers 11 for ever. Send abort, then
  start again.
- **End:** the install record would not write, so the image is taken back
  out of the records (as far as they still write) and the session is over:
  abort answers 12. Start answers 11 until the unit has restarted for its
  records, as below; then start again. An install record that reports a
  failure but reads back as written is taken as written, and end answers 0.
- **Start, the records:** a record would not write, or the records disagree
  with the running firmware (a trial on record for the other slot, or the
  running slot or image not the confirmed one). The unit asks its boot stage
  to compact the records, and once no session is open and nothing is sensing
  it restarts itself to have that done, 5 s or more after the command, so the
  11 reaches the host first (section 4.4): its port goes, and comes
  back about 30 to 40 s later. Wait until it answers capability again, then
  start again. Until that restart, start keeps answering 11, without erasing
  anything. If start still answers 11 after the restart, the compaction did
  not help: a flash through the dock (it mass-erases) or through ST's
  bootloader with a mass erase clears the records. Do not ask the user to
  switch the unit off for it: that may clear the request.
- **Start, the flash:** the other slot's first page would not erase, or the
  running image's header would not read. Nothing restarts. Send start once
  more; if it answers 11 again, the flash is faulty there, and only the dock
  or ST's bootloader can rewrite the unit.

Consensys does not need to change for this to be safe: its regular reads
(MAC, version, battery every 3 s over USB) simply see the unit come back.

**ST's bootloader and the dock take any release**, older than the floor
included: they are the recovery routes, and a unit in trouble may need an old
release that is known to work. The release hex is about 2.4 MB with both
slots, so a dock flash, which writes all of it at UART speed, takes far longer
than a single-slot image did (item 14; Consensys, DEV-1436). A release from
before the boot stage removes it (section 9). A host may warn before flashing
such a file to a unit that has a boot stage, but must not refuse it:

- The unit has a boot stage if it answers the capability query over USB-C.
  Over the dock UART every unit answers `BAD_CMD`, so a dock host cannot tell
  this way.
- A file is from a release with a boot stage if it holds the image header's
  magic `S3RF` (`0x46523353`, little-endian) at `0x08008400` and at
  `0x08200400`, and the boot stage's marker `BOOT` (`0x544F4F42`) at
  `0x08000040`.

### 7.5 Firmware hooks

- `Shimmer_Driver/hal_FwUpdate.c` gives the session its flash (the slot the
  firmware is not running from and the status pages only, interrupts on), the
  running slot (from the address it was linked for), battery, sensing state and
  reset; starts it in `Init()`; and at the healthy point (10 s of main loop)
  clears the boot stage's failed-start count and confirms a trial of the running
  image.
- Command `0x09` and the button hold now ask the boot stage for ST's bootloader
  and reset (`JumpToBootloader()`), but only with USB power or docked, as the
  boot stage enters it only then. On battery the request is ignored and the
  firmware carries on: `0x09` is still acknowledged, and the unit does not
  reboot.
- When a record will not write, the firmware asks the boot stage to compact the
  records at the next reset (`compactRequest` in the hand-off block), hands
  over a `CONFIRM` or `RESULT` that would not write (`pendingRecord`), and
  restarts itself once no session is open and nothing is sensing (section 4.4).
- A flash error-check failure in one of its flagged reads (the records, the
  other slot's image, infomem) fails that read instead of hanging: the NMI
  handler takes any NMI during such a read as its error, and a precise bus
  error at a flash address during it goes to a handler (from a RAM copy of the
  vector table, installed first in `Init()`) that notes it and steps over the
  load, the reads being built as in the boot stage (section 6). Torn infomem is reported
  (`InfoMem_readFailed()`), and the configuration then loads its defaults, as
  for a blank page, wherever in the page the tear is; the next save rewrites
  it, instead of a counted reset at every start. A save writes the page's
  first block (sensors1 and the sampling rate) last, so a power cut part-way
  through a save, which leaves the later blocks blank with no flash error,
  also loads the defaults rather than a half-blank configuration. Each flagged read also checks
  the error flag itself before it ends, and the second NMI the U5 may raise
  for an error a read has just dealt with is ignored.
- The Bluetooth reboots (on disconnect, after a module restart, and after a
  failed advertising start, DEV-1824) wait while an update session is open,
  and happen once it ends, nothing is sensing, the host has left the USB
  drive alone for 10 s and 5 s have passed since the last update command
  (`ShimFwu_sessionRebootWhenIdle()`), so they cut neither a flash write, a
  write to the drive nor the reply to that command, and are not lost. One held
  through a session timeout, or asked for with no update command before it, is
  not delayed further. While
  sensing they are skipped, as before. One that falls due while an installed
  update waits for a charge (section 7.3) waits with it, until the unit is
  charged, plugged in or restarted. DEV-1824's limit on advertising reboots
  applies to every reboot after a module restart, not only those during
  advertising (the count is cleared once advertising has started), and its
  count (backup register 18) is kept across the backup-domain resets like the
  hand-off block.
- The SD card's power-up, and its identification at FatFs's first access
  (`BSP_SD_Init()`), are bracketed as long operations with a 90 s limit, so
  a card that is slow to finish them stalls the unit, as before the
  watchdog, instead of resetting it or costing a trial start, and a set-up
  that never returns is still reset.
- The factory test runs as a long operation with a 300 s limit (a normal run
  is well under a minute: the LED test is 34 s), and its Bluetooth report
  stops waiting when the link drops or after 5 s, so a report sent into a
  dropped link or a pulled cable ends in a reset, not a hang.
- The hand-off block is saved and put back across the firmware's two
  backup-domain resets (DEV-866).
- `nBOOT0` is left alone at a start whose daughter card ID was not read, rather
  than flipped and flipped back at the next start (two option-byte resets,
  which a trial would count as two failed starts; prototypes only).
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
update session against a simulated 4 MB flash: a whole update from slot A to B
and the next one from B to A, as far as its install; the build for the wrong
slot (refused at the block that completes its header, and at the next block
when a write error hits that one); resume and repeated blocks; two links; the
refusals for sensing, battery (at start and at end), an older version, the
floor, size, length and a trial; a header changed in flash before end; a
corrupt image; Start's erase failing; a record that will not write (no further
erase, the restart, the records handed over); records that disagree with the
running firmware; full records; start and abort after end; the reset after end
waiting for a charge; the session timeout, and its wait while streaming; a
reboot asked for during a session waiting for its end; and the trial and
confirm.

[`Test/host/test_fwu.c`](../Test/host/test_fwu.c) runs the records and the boot
stage's own loop (`ShimFwu_bootRun()`) against a simulated flash that can cut
the power at any write or erase, in both ways a write can tear (an entry that
fails its error check, and one that reads erased but will not program), that
refuses to write an entry twice between erases, and whose pages can be made to
refuse an erase. It walks a power cut at every record of an update and at every
step of a compaction, and whole updates through the loop: a good one, one that
never confirms and is rolled back, an abandoned download, a full flash from
outside, a trial whose start cannot be recorded, 120 updates in a row through
several compactions, a new image after a crash loop, `KNOWN` on the confirmed
slot, a faulty page 1, a compaction request kept until it works, the records
handed over, two valid pages, and a `TRIAL` or `CONFIRM` whose both copies
cannot be read (with the other slot good, and erased). It also checks the
pairs: either copy of every record and of the header lost, a cut between the
two writes, a pair that will not program, and a format 1 page.

[`Test/host/test_fwu_model.c`](../Test/host/test_fwu_model.c) is a fault
simulator. It runs the real records, boot loop, image checks and session on a
simulated flash and hand-off block, with a copy of the boot stage's start-up
sequence (`BootStage/boot_main.c`: change the two together) and of the
firmware's platform hooks, and a host that updates as section 7.4 says. From
each start state (updates, a failed update, an update confirmed after a
two-start trial, abandoned and unfinished downloads, ST's bootloader with and
without a flash, the same image flashed twice through ST's bootloader, a
page filled to the tidy-up point) it repeats one more step
once for every single fault at every write, erase and hand-off step: a power
cut or failed write of each kind, a reset, or one copy of a record or one image
word becoming unreadable. It then checks that the unit ends on the newest good
firmware, never starts a failed or older image, reports the truth, and takes
the next update. CI runs bases up to length 1 (about 352,000 runs, about 2
minutes); `test_fwu_model 2` runs more history locally.

## 9. Decisions and pending items

Decided 30 November 2026 for option 2 and carried over to this layout on
1 December 2026:

- **The boot stage is not write-protected.** No option byte locks its 32 KB.
  The firmware never writes it, but ST's bootloader and the dock can, so the
  release hex or an old release flashed that way replaces it. Revisit once the
  boot stage has been in the field for a while.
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
    a boot stage. The host sends that release hex through ST's DFU or the dock,
    because the unit no longer answers the capability query, and it brings the
    boot stage back. The records left in bank 2 do no harm: the boot stage
    adopts the firmware it finds, as it does any image flashed from outside.
- **The instruction cache is invalidated** before the firmware's first read of
  flash after each write or erase, so the image's CRC check reads what was
  written.
- **The boot stage waits in Stop 0** when nothing valid is left on battery. A
  rising edge on dock detect, the button or USB power wakes it.
- **The hand-off block is in the RTC backup registers 24-31**, not RAM, so it
  survives a reset whatever the option bytes say about SRAM (section 6).

Decided 1 December 2026 for this layout:

- **One release file**, `<tag>.hex`: the boot stage and both builds. A host
  takes the build for the slot it needs out of it.
- **The slot B build is the same objects linked again**, in the project's own
  build, not a second CubeIDE configuration.
- **No trial time limit beyond the watchdog**, and **no LED pattern** for a
  rolled-back update (both as in option 2).

Known, not fixed here (11 December 2026):

- **DEV-1316 still applies wherever ST's bootloader starts the new image.**
  After a DFU write, ST's bootloader sometimes loses the Go or DFU leave: the
  unit has no USB presence at all and none of our code runs (the race and how
  to recognise it are in
  [SHIMMER3_BUILD_AND_PROGRAMMING.md](SHIMMER3_BUILD_AND_PROGRAMMING.md),
  "Sometimes the new image doesn't start after a USB DFU write"). No firmware
  can catch it. Option 1 leaves these routes exposed:
  - the first move to a release with a boot stage, which a unit without one
    takes through ST's DFU (section 7.4);
  - an image flashed from outside through ST's DFU;
  - recovery through ST's DFU after `0x09`, the button hold, or no valid
    firmware.

  A reset or power cycle recovers the unit, and the boot stage then adopts the
  written image as any image from outside (section 5). An update over USB is
  not exposed (section 1). On unit C (11 December 2026) 1 of 3 Go-only starts
  was lost, with nothing written; the lost start was told from ST's bootloader's
  normal idle by its USB registers (GAHBCFG 0 and DCTL.SDIS set, against
  GAHBCFG 1 and SDIS clear).

Pending, to settle while testing:

- **Flash writes in the reset voltage range.** The boot stage moves to range 3
  before its first write; whether range 4 would do is not checked.
- **How a double flash error is raised.** Treated as unknown: the boot stage and
  the firmware cope with an NMI, a second NMI for the same error (also one
  that arrives just after the read has ended), and a bus
  error, alike (section 6). Which of these the U5 raises is still to see on a
  unit.
- **A release hex sent whole through ST's DFU rewrites the boot stage.** If the
  cable is pulled while its 32 KB are written, only the dock (BOOT0) recovers
  the unit. The same window existed before the boot stage. A DFU file without
  the boot stage's pages would close it; not done.
- **The stall from bank 2 writes while running from slot B** (section 2): to be
  measured for a status record and a settings save.
