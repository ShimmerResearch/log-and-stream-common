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
- **The update records** are a handful of 16-byte writes per update (download
  start, install, confirm, result). From slot B each holds off interrupts for
  one write. Updates are refused while logging or streaming, so no sample is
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
Entry 0 is the page header:

| Offset | Size | Field |
|---|---|---|
| 0 | 4 | magic `"FWU1"` (`0x31555746`) |
| 4 | 2 | format, 1 |
| 6 | 2 | reserved, `0xFFFF` |
| 8 | 4 | sequence number |
| 12 | 4 | CRC-32 of bytes 0 to 11 |

Entries 1 to 511 hold records, appended to the first erased entry:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | type |
| 1 | 1 | format, 1 |
| 2 | 1 | slot: 0 none, 1 slot A, 2 slot B |
| 3 | 1 | count: start attempts, or a result |
| 4 | 4 | image CRC-32 |
| 8 | 4 | image length |
| 12 | 4 | CRC-32 of bytes 0 to 11 |

Of two pages with a valid header, the one with the higher sequence number is
current. An entry is written once between erases.

### 4.2 Record types

| Type | Value | Written by | Meaning |
|---|---|---|---|
| `DL_START` | `0x01` | firmware | A download into the slot has started. Written just after the slot's first page is erased and before any block is written, so the old image there is no longer valid and the new one is on record before it is in flash |
| `INSTALL` | `0x02` | firmware | The image in the slot is complete and checked, and the battery is good enough: start it on trial at the next reset. Count = the route it came by: 1 USB, 2 Bluetooth |
| `TRIAL` | `0x03` | boot stage | The slot's image is on trial. Count = its route, copied from `INSTALL` |
| `ATTEMPT` | `0x04` | boot stage | One start of the trial image. Count = starts so far |
| `CONFIRM` | `0x05` | firmware | The trial image reached the healthy point. It becomes the confirmed firmware, and the slot it replaced keeps the previous firmware as the fallback. **Sets the last update to succeeded**, by the trial's route |
| `TRIAL_FAILED` | `0x06` | boot stage | The trial image used up its starts. The confirmed firmware starts again. **Sets the last update to failed and rolled back**; the route of the last successful update stays |
| `ADOPT` | `0x07` | boot stage | The slot's image becomes the confirmed firmware: an image no record names (programmed from outside: ST's DFU, the dock, a debug probe), or the fallback when the confirmed firmware is damaged. Count = the route of a new image from outside: 3 ST's bootloader, 4 the dock; such an ADOPT **sets the last update to succeeded**. Count 0 (the fallback, or a compaction) changes neither |
| `REJECT` | `0x08` | either | The slot's image must never be started: a download that was refused, or an install that could not be tried |
| `RESULT` | `0x0B` | either | Outcome of the last update. Count: 0 none, 1 succeeded, 2 failed and rolled back, 3 refused or abandoned. Written for an update that was refused or abandoned, and by compaction; a success or a rollback is set by `CONFIRM`, `TRIAL_FAILED` or `ADOPT` themselves |
| `KNOWN` | `0x0C` | boot stage | A valid image kept in the slot as the fallback: the other half of a full flash |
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
later read, or reads back with a wrong CRC. Either way the entry is skipped and
the record before it stands. The download record is written before the first
erase, so a cut at any point leaves either the old firmware confirmed or the new
one on record; the boot stage never takes a half-made update for an outside
flash.

Start erases the destination slot's first page (its vectors and header) before
it writes `DL_START`. Until then the slot's old image is complete and valid,
and renaming the slot would leave an image no record names, which the boot
stage would adopt and start untried: after a reset before the first block, an
Abort or a timeout. A cut between the erase and `DL_START` leaves the slot
empty under its old name: an empty fallback, which the boot stage skips.

A cut write might also leave an entry that reads back as erased, if only some of
its error-check cells were programmed; whether the STM32U5 can do this is not
confirmed. The scan then stops there, and the next write to that entry may be
refused. The boot stage copes with any record that will not write: it compacts
once onto the other page and tries again, and if that fails too it writes
nothing more at this reset and starts the best valid image (section 5). The
firmware's own record writes then fail, so an update is refused (result 11)
rather than half recorded, and the firmware asks the boot stage to compact at
the next reset (a word in the hand-off block, section 6), which clears the
entry.

### 4.5 Compaction

Only the boot stage compacts: when fewer than 32 entries are left, so the
firmware always has room for a whole update, and when the firmware asked for it
after a record would not write. The first is skipped while the firmware is
failing to get healthy (2 or more failed starts in a row), so a bad page is not
erased at every start of a start loop. It erases the other page,
writes the current state there as records, writes that page's header with the
next sequence number (this is the commit), and then erases the old page. A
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
   uncounted trial could never be rolled back.
4. **A valid image no record names:** adopt it, slot A first. When both slots
   hold one (a full flash), slot B is kept as the fallback and slot A adopted.
5. **The confirmed firmware:** start its slot if the image there is valid.
6. **The fallback:** if the confirmed firmware is damaged, adopt and start the
   fallback.
7. **Nothing valid:** ST's bootloader with external power; otherwise Stop mode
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

**ST's bootloader has no way out but a reset.** External power is checked only
on the way in. A unit that enters it (the start limit while docked, nothing
valid, `0x09`) and is then undocked or unplugged stays in it, with no LEDs and
no answer, until it is docked again (the dock drives NRST), reset some other
way or its battery runs flat. A watchdog would not help: ST's bootloader feeds
it. Accepted.

**Started only from a reset.** The boot stage counts on the reset state (the
4 MHz MSIS clock, its own vectors, nothing else running). If it finds no reset
flag set (it clears them at every start), or a clock other than MSIS, it was
jumped to, by ST's bootloader leaving through Go or DFU leave, and it resets
the chip first. Checked on a unit on 11 December 2026: after a Go, the reset is
taken and the boot stage then starts from it as from any reset.

The test can miss one case: ST's bootloader entered by a pin reset (the dock,
with BOOT0 high) and left by Go, if the pin-reset flag is still set and the
clock is back on MSIS. The boot stage then carries on without the reset, as it
did before this test, which also starts the firmware (checked on the bench with
an earlier build). The dock route does not leave by Go: it ends with a reset
through the pins. `SCB->VTOR` is not tested as well, on purpose: a reset taken
while the dock still holds BOOT0 high would send the unit back into ST's
bootloader.

## 6. The boot stage and the images

The boot stage's source is in the firmware repository, in
`LogAndStream_Shimmer3R/BootStage/`, and the firmware project's own build makes
it: CubeIDE's generated makefile includes `LogAndStream_Shimmer3R/makefile.targets`,
which compiles `BootStage/` and this library's `FwUpdate/` files into
`BootStage/BootStage_Shimmer3R.elf` and `.hex` in the configuration's output
folder. It uses no HAL, runs on the reset clock with interrupts masked, and is
about 4.3 KB.

At a reset it reads the reset cause (and clears the flags), checks each slot's
header, link address, stack pointer, reset vector and CRC (with the CRC
peripheral, after checking it against the software CRC), reads the records, and
acts on `ShimFwu_decide()` (section 5). It writes the update records and nothing
else. Before it starts a slot it starts the watchdog with a long first timeout,
about 65 s, which covers the firmware's start-up; the firmware feeds it during
its long start-up steps and sets its own 10 s timeout once it is up.

It shares a few words with the firmware in the RTC backup registers 24-31
(`FwUpdate/shimmer_fwu_handoff.h`), which keep their contents across every
reset while the battery is connected: the reset cause, a request for ST's
bootloader, the count of starts in a row that never got healthy, a marker
that the boot stage entered ST's bootloader, and a request to compact the
records. None of them lasts long:

| Word | Written | Cleared or replaced |
|---|---|---|
| Request for ST's bootloader | by the firmware on `0x09`, just before it resets | by the boot stage as soon as it reads it |
| Reset cause | by the boot stage at every start | at the next start |
| Starts that never got healthy | +1 by the boot stage at every start (a trial start resets it first, so it counts as 1) | set to 0 by the firmware after 10 s of its main loop |
| ST's bootloader entered | by the boot stage, just before it enters ST's bootloader | read and cleared by the boot stage at its next start: a new image found then came through ST's bootloader |
| Compaction request | by the firmware when a record would not write | read and cleared by the boot stage at its next start, which then compacts the records |

The update's own state (install, trial, confirm, result) is in the flash
records, never here. A backup-domain reset clears the registers: the firmware's
LSE recovery (DEV-866) forces one when the crystal will not start, and a flat
battery or a tamper event does too. The block then reads as invalid and the
next start uses defaults: no request, a count of 0. On a unit whose LSE
recovery runs at every start, the count therefore never reaches its limit, and
a docked unit with a dead crystal and a firmware that crashes early restarts
for ever instead of entering ST's bootloader. Accepted: it is a hardware fault,
and the unit still starts.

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
header's link address, so the same objects serve both slots.

`scripts/fwu_make_images.py` (firmware repository) stamps each build's header
with its length and CRC and writes `LogAndStream_Shimmer3R_combined.hex`: the
boot stage, the slot A build and the slot B build. It is the one release file.
The build runs it when Python 3 is present, and the CI workflows always do.
[Programming](SHIMMER3_BUILD_AND_PROGRAMMING.md) section 5.2 says how it is
flashed.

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
| `0x03` end | SET | none | Checks the image (the header checks again, the CRC of the whole image, battery), records the install, and resets about 2 s later |
| `0x04` abort | SET | none | Ends the session |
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
(section 7.3), 16 the build for the slot the unit runs from (section 7.3). Result 1 (busy) is not used
by this layout.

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
  is on USB power or docked. The percentage uses the same curve as the Java
  driver (`ShimmerBattStatusDetails.battPercentageToBattVoltage`): 40 % is
  3.795 V. The limit is `FWU_MIN_BATTERY_PERCENT`, and can be changed at run
  time.
- **Not while logging or streaming.** Start, data and end are refused while the
  unit logs or streams; the session stays, so the host carries on once it
  stops. A log started after end delays the reset until it stops.
- **No older version** unless start sets bit 0. The same version is allowed.
  The version in the image's own header is checked too, not only what start
  said: when the header arrives, and at End.
- **Never below the floor**, `FWU_MIN_IMAGE_VERSION` in
  `FwUpdate/shimmer_fwu_session.h`: the first release with the boot stage. Bit 0
  does not lift it. Start checks the version it is given, and the header
  checks the image's own (section 7.1); both answer 15. The floor is `v1.01.028` for now, and is set
  to the first boot-stage release's version when that release is cut. It is
  raised if a later boot stage needs something older firmware lacks.
- **No update while the running firmware is itself on trial.**
- A unit that resets during a download starts again from offset 0.

### 7.4 The host's side

1. Send capability. A unit that answers `BAD_CMD` has no boot stage yet: it
   needs the release hex through ST's DFU or the dock first (through ST's DFU,
   DEV-1316 can leave it waiting for a reset: section 9). Byte 10 says the
   running slot.
2. From the release hex, take the build for the other slot: the bytes from
   `0x08200000` (slot B) when slot A runs, or from `0x08008000` (slot A) when
   slot B runs, up to the image length in that build's header (at `+0x400`,
   offset 12). The header's CRC (offset 16) goes in start.
3. Send start. If it answers 11 (flash error), a record would not write: the
   unit has asked its boot stage to compact the records at the next reset
   (section 4.4), and nothing on USB resets it. Ask the user to switch the
   unit off and on, wait until it answers capability again, and send start
   again. A second 11 means the record pages need clearing: a flash through
   the dock (it mass-erases) or through ST's bootloader with a mass erase.
4. Send the blocks, each at the offset the last reply gave. After a dropped
   link, read status and carry on from its offset.
5. Send end. The unit resets about 2 s later.
6. Wait about 30 to 40 s, then read the version (`UART_PROP_VER`) and the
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
  records at the next reset (`compactRequest` in the hand-off block).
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
update session against a simulated 4 MB flash: whole updates from slot A to B
and back, the build for the wrong slot (refused at the block that completes
its header), resume and repeated blocks, two links,
every refusal, logging during an update, a corrupt image, and the trial and
confirm.

[`Test/host/test_fwu.c`](../Test/host/test_fwu.c) runs the records and the boot
decision against a simulated flash that can cut the power at any write or
erase, in both ways a write can tear, and that refuses to write an entry twice
between erases. It walks a power cut at every record of an update and at every
step of a compaction, and whole updates through the decision: a good one, one
that never confirms and is rolled back, an abandoned download, a full flash from
outside, a trial whose start cannot be recorded, and 120 updates in a row
through several compactions.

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
- **How a double flash error is raised.** The boot stage and the firmware both
  expect an NMI and skip what they read; if it arrives as a fault instead, the
  boot stage resets on a torn record.
- **A release hex sent whole through ST's DFU rewrites the boot stage.** If the
  cable is pulled while its 32 KB are written, only the dock (BOOT0) recovers
  the unit. The same window existed before the boot stage. A DFU file without
  the boot stage's pages would close it; not done.
- **The stall from bank 2 writes while running from slot B** (section 2): to be
  measured for a status record and a settings save.
