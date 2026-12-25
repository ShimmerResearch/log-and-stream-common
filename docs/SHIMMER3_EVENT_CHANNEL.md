# Shimmer3 / Shimmer3R event channel

The event channel records input edges with their own timestamps, independent of
the sampling rate, in an event file beside each data file. It has two inputs:

- **The user button.** In the button modes that record presses, every press
  and release is recorded, and a double press starts and stops logging.
- **A TTL input.** It is captured in hardware by a timer, for sync pulses from
  stimulus equipment such as a PsychoPy or E-Prime PC.

A host connected over Bluetooth can also opt in to take the records live (§6).

The code:

- `Events/`: `shimmer_events.c` and `shimmer_event_record.c`;
- `Button/`: `shimmer_button.c` and `shimmer_button_gesture.c`;
- the TTL capture on each platform: `Shimmer_Driver/5xx_HAL/hal_TA0.c` on Shimmer3 and
  `Shimmer_Driver/hal_EventCapture.c` on Shimmer3R.

## 1. Turning it on

Both inputs are set in configuration byte 232
([CONFIGURATION_INFOMEM](SHIMMER3_CONFIGURATION_INFOMEM.md) §8.3). Its button
mode also says what a press does to logging:

| Button mode | A press | Recorded |
|---|---|---|
| 0 legacy, 1 disabled, 2 single press | As CONFIGURATION_INFOMEM §8.3 says | No |
| 3 double press | A double press starts and stops logging (§2.3) | No |
| 4 double press, presses recorded | A double press starts and stops logging | Every press and release |
| 5 presses recorded | Never starts or stops logging | Every press and release |

The TTL input is bit 5 of the same byte, whatever the button mode.

| Where | Button | TTL input |
|---|---|---|
| Configuration byte 232 | Bits 0-2, the button mode | Bit 5 |
| `sdlog.cfg` | `button_mode` | `ttl_input_enable` |
| SD header byte 225 | A copy of byte 232, as the firmware acted on it | The same |

Both are off by default. With neither on, nothing is written and no `events/`
directory is created. With either on, a logging session gets an event file, and
its header says which inputs it records.

The log triggers in bits 3-4 of the same byte are separate. With logging off,
no session opens, so recorded presses and edges reach no file, but they still
reach a Bluetooth host that has opted in (§6).

> **Turning the button off is button mode 1, not `userButtonEnable`.**
> `userButtonEnable` (byte 217 bit 5) applies only in button mode 0, and there,
> clearing it also makes the unit start logging whenever it leaves the dock
> with a card in the slot (`ShimSens_startLoggingIfUndockStartEnabled()`); on a
> Shimmer3R, unplugging USB-C counts as leaving the dock. Button mode 1 or 5
> with log triggers 0 turns the button's start and stop off without that.

On a Shimmer3R SR48-6-0 board, validation takes both inputs out:

- **The button.** Press recording is taken out, button mode 4 becoming 3 and 5
  becoming 1: that board's button is wired to BOOT0, whose interrupt is used
  for dock detection, so there are no button edges to record.
- **The TTL input.** Bit 5 is cleared: its expansion pins are routed
  differently, and PE9 has not been checked on it.

> **A host that writes the whole configuration must keep byte 232.** Read it,
> change it only if you mean to, and write it back. The Java driver's full
> configuration write puts 0 there.

## 2. The user button

### 2.1 From interrupt to main loop

The button interrupt only takes the edge's direction and the time
(`RTC_get64()`), and queues them in a 16-entry ring for `TASK_EVENT_CHANNEL`,
the lowest-priority task on Shimmer3 (on Shimmer3R only `TASK_AUDIO` is below
it). Everything else runs in the main loop.

| | Edge direction from | Press is |
|---|---|---|
| Shimmer3 | `P1IES`: the edge the interrupt was armed for. The opposite edge is armed before the edge is queued | falling (active low) |
| Shimmer3R | which EXTI callback ran, rising or falling | rising (active high) |

Neither reads the pin to decide which edge it was: by the time the interrupt
runs the pin may already have moved on, and reading it used to turn a quick tap
into a phantom release.

`shimmerStatus.buttonPressed`, which the lower green LED follows, is now the
debounced level, written only from the main loop.

### 2.2 Debounce

An edge less than 25 ms after the last accepted one is ignored as bounce. The
last ignored edge may still have been real - a tap shorter than 25 ms, or a
bounce that ends at the other level - so once the line has been quiet for 25 ms
the pin is checked. The 100 ms LED blink tick queues the check
(`ShimEvt_tick()` from `LogAndStream_blinkTimerCommon()`). If the pin disagrees,
the ignored edge becomes an accepted one at its own time, marked
`EVT_FLAG_SYNTHESIZED`.

An edge in the same direction as the last accepted one means the edge between
them was missed. It is put back, marked synthesized, at the time of the last
ignored edge if that went the missing way, and otherwise at the new edge's time.

### 2.3 Starting and stopping logging

| Button mode | Gesture | Rule |
|---|---|---|
| 2, and 0 with `userButtonEnable` set | single press | A release more than 0.5 s after the previous release. A press of 5 s or more does nothing |
| 3 and 4 | double press | Two presses of at most 300 ms each, released at most 400 ms apart. A third quick press starts a new pair. A single press does nothing in mode 3 and is a marker only in mode 4, so a marker cannot stop a recording |
| 1 and 5, and 0 with `userButtonEnable` clear | none | A press never starts or stops logging |

Either way, nothing happens while the device is being configured, or while SD
sync is in the middle of an exchange over Bluetooth.

> **Single press after the debounce.** A bounce on a press used to be able to
> start and stop logging in one press; it no longer can. A tap shorter than
> 25 ms still counts, but its action waits for the recheck, up to about
> 0.1 s.

## 3. The TTL input

### 3.1 Pins

| | Pin | Captured by | Count rate | Shortest pulse |
|---|---|---|---|---|
| Shimmer3 | P1.5 (`GPIO_EXTERNAL_RADIO_DD`), TA0.CCI4A | Timer_A0 CCR4, both edges, synchronised to ACLK | 32768 Hz | about 61 µs: two timer periods |
| Shimmer3R | PE9 (`GPIO_EXTERNAL`), TIM1_CH1 (AF1) | TIM1: rising edges on CC1 and falling on CC2, both from TI1, filtered over 8 samples of its 48 MHz clock | 1 MHz | about 0.2 µs |

The input is pulled down while armed, so an unconnected input reads low. On
Shimmer3 the pull works with P1.5 given to the timer: the F5437A port diagram
enables the resistor from `P1REN` and the pin direction only.

On both, the input is pin 10 of the 18-way external connector, the one the
unit docks with: `GPIO_EXTERNAL_RADIO_DD` on Shimmer3 and `GPIO_EXTERNAL` on
Shimmer3R (Tables 2-1 and 2-1R of the *Shimmer3 Developer Reference*). The two
connectors are the same part, so it is the same contact. Getting a signal to
it:

- **Shimmer3 JTAG Developer Board.** Brings P1.5 out on its J5 header, pin 2.
- **External Expansion Board.** Its user button is wired to pin 10, and its
  wire table gives the pin no pad of its own, so an outside signal has to be
  wired to the button's pads. Whether the button switches the pin to ground or
  to the supply has not been checked, so neither has whether a press makes a
  TTL edge against the pull-down. Its documentation covers Shimmer3 only.
- **Shimmer3R.** No board's documentation says it brings PE9 out.
- **Docks.** The Base6 and Base15 join every slot's pin 10 to one line their
  own MCU drives (their `SDG` command), each slot through a Schottky diode that
  conducts only towards the Base. So a Base can pull pin 10 low, in every slot
  at once, and never drives it high: released, the pin is left to the Shimmer.
  While capture is armed, the pull-down already holds the pin low, so a Base
  makes no edge on it whatever `SDG` does. Disarmed, the pin has no pull and
  floats once the Base lets go; the dock's GPIO test reads it with the pull-up
  on for that reason ([dock protocol](SHIMMER3_DOCK_PROTOCOL.md) §4.4). What the
  single-unit dock connects to pin 10 has not been checked.

> **These are MCU pins, at the board's logic level.** A 5 V TTL output must be
> level-shifted or divided down before it reaches pin 10.

### 3.2 Timing

The timer latches the time of the edge in hardware. Its interrupt reads the
capture, works out how long ago it was, and subtracts that from the RTC, so the
interrupt's own latency does not enter the time. TTL records carry
`EVT_FLAG_HW_CAPTURE`.

- **Shimmer3.** Timer_A0 and the RTC both count ACLK, so the capture's age in
  timer counts is its age in RTC ticks, exactly; the result is good to a tick.
- **Shimmer3R.** TIM1 counts the 1 MHz clock divided down from the MSI
  oscillator, which is not locked to the 32 kHz crystal. The age is rounded to
  RTC ticks, and the MSI's error of about 1% applies only to the age:
  microseconds normally. TIM1 is 16-bit, so a capture read more than 32.768 ms
  after it happened is flagged `EVT_FLAG_LATE`; past 65.5 ms its age wraps.

Times are stored in RTC ticks either way (§4.4), so Shimmer3R's 1 µs capture is
rounded to 30.5 µs in the file.

### 3.3 When it is armed

Only while the TTL input is on (byte 232 bit 5, §1) and something takes the
edges:

- **A logging session.** Capture is armed when the data file opens and disarmed
  when logging stops. An edge between the data file opening and the event file
  opening waits with the button's records.
- **A Bluetooth host that has opted in (§6).** Capture is armed from the opt-in
  until the host opts out or disconnects, logging or not. A configuration write
  that sets or clears bit 5 meanwhile arms or disarms it at once
  (`ShimEvt_onConfigChanged()`, from `ShimConfig_checkAndCorrectConfig()`).

Otherwise there is no capture, and so no waking on a TTL edge. Disarmed, the
input has no pull and floats, so its level is read only once arming has pulled
it down. The one other read is the dock's GPIO test, which is made only while
disarmed and turns the pull-up on for it, then puts the pull back
([dock protocol](SHIMMER3_DOCK_PROTOCOL.md) §4.4).

- **Shimmer3.** Timer_A0 is shared with SD sync, which uses CCR1. The timer
  runs while either one uses it (`TA0_start()` / `TA0_stop()`); it used to be
  started and stopped by SD sync alone.
- **Shimmer3R.** TIM1's clock is on only while armed. PE9 then goes back to a
  plain input ([SHIMMER3R_PERIPHERAL_ALLOCATION.md](SHIMMER3R_PERIPHERAL_ALLOCATION.md) §4).

### 3.4 Lost edges and floods

- **An edge the timer overwrote.** The timer captured again before its interrupt
  read the first capture. At the next edge's time, an overflow record (type
  0x04, TTL channel) marks the loss, and the dropped count goes up by one.
  - Shimmer3 has one capture register for both edges and infers each edge's
    direction from the one before; after a loss it takes the level from the
    input.
  - Shimmer3R knows each edge's direction from the channel that took it.
- **A flood.** More than 32 edges in one 100 ms tick - a chattering or
  mis-wired input - and the capture interrupt is switched off for a second, so
  it cannot starve everything else (`Board_evtTtlPause()`). Only the interrupt
  is switched off: the pin keeps its pull-down, and the main loop re-arms the
  input. On re-arming, an overflow record gives the input's level then, and the
  dropped count goes up by one. So the input records at most 320 edges a
  second, which is 160 pulses.

## 4. The event file

### 4.1 Where

```
/
├── data/<experimentId>_<configTime>/<shimmerName>-<NNN>/<file>
└── events/<experimentId>_<configTime>/<shimmerName>-<NNN>/<file>
```

`events/X` belongs with `data/X`: the same experiment directory, session
directory and file number, with no extension. The event file splits when the
data file does. Its header also carries the data file's initial timestamp
(§4.2), so a copied or renamed file can still be paired.

A new session's number is one past the highest this Shimmer has used under
`data/<experiment>/` or under the same path in any companion root, which today
are `events/<experiment>/` and `audio/<experiment>/` (`sdCompanionRoots`,
`ShimSdDataFile_setBasedir()`). A host that deletes only `data/`, as
Consensys' Clear SD does, leaves the event files behind, and a number counted
from `data/` alone would come round again and put the next session's event
files in among them.

The event file is the first **companion file**, and any other kind of file
written beside a data file follows the same rule:

- The companion of `data/X/NNN` is `<kind>/X/NNN`, with an extension where the
  kind needs one (`<kind>/X/NNN.EXT`).
- It splits when the data file splits.
- It says which data file it belongs with in a header, not in its name, using
  the same identifying fields as the event file's (§4.2): the hardware ID, the
  data file's initial timestamp, the config time and the firmware version.

One host routine can then pair any companion file with its data file. A new kind
also adds its root, of at most 8 characters, to two tables: the SD file
transfer's deletable roots (`sdFtDeletableRoots`,
[SD_FILE_TRANSFER](SHIMMER3R_SD_FILE_TRANSFER.md) §6), and the roots the session
number is counted under (`sdCompanionRoots`, `SDCard/shimmer_sd_data_file.c`).

Consensys reads a card only under `data/`, so it imports one unchanged and never
sees the event files. Its Clear SD deletes the data files it found and leaves
`events/` on the card. On Shimmer3R the SD file transfer can list, read and
delete event files, so a host that reads the card over Bluetooth can take them
with their session.

The longest event file path is 53 characters, within Shimmer3's 64-character
long-name limit ([SD_CARD_FORMAT](SHIMMER3_SD_CARD_FORMAT.md) §1.4).

### 4.2 Layout

A 64-byte header, then 16-byte records, all little-endian. Both are multiples of
16, so no record straddles a 512-byte sector.

Header:

| Offset | Size | Field |
|---:|---:|---|
| 0 | 4 | Magic, `SEVT` |
| 4 | 1 | Format version, 1 |
| 5 | 1 | Header length, 64 |
| 6 | 1 | Record length, 16 |
| 7 | 1 | Hardware ID: 3 Shimmer3, 10 Shimmer3R |
| 8 | 8 | File-open time: the data file's initial timestamp, all 64 bits |
| 16 | 8 | Shimmer3: the offset from boot time to real-world time, as SD header bytes 44-51. Shimmer3R: 0 |
| 24 | 4 | Config time |
| 28 | 2 | Firmware ID |
| 30 | 2 | Firmware major version |
| 32 | 1 | Firmware minor version |
| 33 | 1 | Firmware internal version |
| 34 | 2 | Sequence number of the first record |
| 36 | 1 | Why the file was opened: 1 session start, 2 split |
| 37 | 1 | Inputs recorded: bit 0 button, bit 1 TTL |
| 38 | 26 | Reserved, zero |

Readers should take the record length from byte 6 and skip any header bytes
beyond those they know, using byte 5.

Record:

| Offset | Size | Field |
|---:|---:|---|
| 0 | 1 | Type: 0x01 edge, 0x02 initial state, 0x03 heartbeat, 0x04 overflow (edges were lost just before this point, §3.4). 0x10 and up are reserved |
| 1 | 1 | Flags: bit 0 time latched by a timer, bit 1 synthesized, bit 2 late (a TTL capture read more than 32.768 ms after it happened), bit 3 state stale (reserved), bit 7 final. Bit 6 is never written |
| 2 | 2 | Sequence number. Continues across a split |
| 4 | 8 | Time, in RTC ticks at 32768 Hz |
| 12 | 1 | Channel: 0 button, 1 TTL, 0xFF none |
| 13 | 1 | State of every input after this record: bit 0 button, bit 1 TTL |
| 14 | 2 | Edges lost so far this session, stopping at 0xFFFF |

### 4.3 What is written when

The event file follows the data file but never delays it. Its open, split and
one-minute sync wait for `TASK_EVENT_CHANNEL`, the lowest-priority task apart
from Shimmer3R's `TASK_AUDIO`; only
the close at the end of a session is done at once.

- **Session start.** When the data file opens (`ShimSdDataFile_fileInit()`),
  the event file is only queued. The data file reports its start, split, sync
  and stop to every companion file through `SDCard/shimmer_sd_companion.h`;
  on Shimmer3R that includes the audio files ([SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md)). The task then writes:
  - the header;
  - kept records from at most 2 s before the data file opened - the gesture
    that started logging;
  - an initial-state record at the data file's open time;
  - anything recorded between the data file opening and now.
- **During the session.** Each debounced button edge and each TTL edge is
  written as it is processed.
- **One-minute sync.** At the data file's one-minute sync, a heartbeat is
  written if nothing else has been for 60 s, then the file is synced. A file
  that stops growing has stopped recording.
- **Split.** The old file ends with a final record, a heartbeat with the final
  flag, at the split time. The new file opens with reason 2, carries on the
  sequence numbers, and starts with an initial-state record. An edge from before
  the split that is still queued when the split happens goes in the old file.
- **Stop.** A final record, then the file is closed. That includes a Shimmer3
  that stops because it was docked: logging stops before the card is handed to
  the dock. A file with no final record was cut short, for example by a flat
  battery.
- **Errors.** A failed open or write stops the event file for the rest of the
  session. The data file is never affected.

Edges are lost in four ways, and every one is counted in each later record's
dropped field:

- the 16-entry ring is full when an interrupt comes;
- more than 8 records arrive before the event file opens. This one is lost to
  the file only, so it is not counted on the Bluetooth link (§6), which was
  sent each record as it was made;
- for the TTL input, the timer overwrites a capture;
- for the TTL input, a flood (§3.4).

### 4.4 Timing

Times are RTC ticks, 1/32768 s (about 30.5 µs), the same timeline as the data
file's samples: pair a record with the data file by subtracting the header's
file-open time, or compare it directly with an unwrapped sample time
([STREAMING_DATA_FORMAT](SHIMMER3_STREAMING_DATA_FORMAT.md) §2.1).

A button edge's time is the RTC reading in its interrupt, so it includes that
interrupt's latency: microseconds normally, longer if another interrupt or a
masked section holds it off. That is far below anything a press can resolve.
Button records leave the timer-latched flag clear. TTL records set it: their
time is the edge's own, latched by the timer (§3.2).

**Records are in the order they were processed, not always in time order.** An
edge or overflow record can be a little earlier than the record before it:

- a button edge the debounce put back (synthesized) takes the time of the edge
  it stands for, found up to about 0.1 s later (§2.2);
- a TTL edge takes the time its timer latched, and is read when its interrupt
  runs: up to 65.5 ms later on Shimmer3R, and an overflow record takes that
  edge's time too.

Every other record is later than everything before it. Sort by time where order
matters.

### 4.5 Memory

The event file uses `sdlog.cfg`'s file object (`ShimSdCfgFile_lendFil()`) for
the length of a session: Shimmer3 has no RAM for another, and `sdlog.cfg` is
never read or written while logging. While it is lent, `ShimSdCfgFile_parse()`
and `ShimSdCfgFile_generate()` leave the card alone, and `generate()` returns 0
so that a waiting write stays waiting rather than being taken as done.

The rest costs 565 bytes on Shimmer3: 564 from the link map, and one byte added
since for the configuration-write flag (§3.3).

| Item | Bytes |
|---|---:|
| The ring | 192 |
| The 8 kept records | 128 |
| The file state and path | 114 |
| The Bluetooth link: 4 queued records and its counters (§6) | 72 |
| The button's gesture state | 44 |
| The indexes, TTL state, the configuration-write flag and the Bluetooth opt-in flags | 13 |
| The shared Timer_A0's user mask and the next edge's direction | 2 |

That leaves 268 bytes of Shimmer3's RAM unallocated, measured in a Release
build once `main` was merged in on 5 Nov 2026. It was 297 before: `main` had
taken 23 bytes for the SD card identity (DEV-1405) and about 6 for the
auto-stop's rework (DEV-1417).

## 5. Worked example

A Shimmer3R on v1.01.025 with both inputs on, logging for 2.5 minutes:

- started and stopped by a double press;
- one marker press;
- two 10 ms pulses on the TTL input.

336 bytes: the header and 17 records.

```
 # | type  | flags | ch  | state | t from open (s) |
 0 | edge  | 0x00  | btn | b01   |       -0.619995 | press  - the double press
 1 | edge  | 0x00  | btn | b00   |       -0.519989 | release  that started
 2 | edge  | 0x00  | btn | b01   |       -0.359985 | press    logging
 3 | edge  | 0x00  | btn | b00   |       -0.239990 | release
 4 | init  | 0x00  | -   | b00   |       +0.000000 | state at the data file's open
 5 | edge  | 0x00  | btn | b01   |      +12.399994 | marker press
 6 | edge  | 0x00  | btn | b00   |      +12.579987 | marker release
 7 | edge  | 0x01  | ttl | b10   |      +30.000122 | TTL rising (timer-latched)
 8 | edge  | 0x01  | ttl | b00   |      +30.010132 | TTL falling
 9 | edge  | 0x01  | ttl | b10   |      +45.000488 | TTL rising
10 | edge  | 0x01  | ttl | b00   |      +45.010498 | TTL falling
11 | hbeat | 0x00  | -   | b00   |     +120.000000 | nothing for 60 s
12 | edge  | 0x00  | btn | b01   |     +150.000000 | press  - the double press
13 | edge  | 0x00  | btn | b00   |     +150.109985 | release  that stopped
14 | edge  | 0x00  | btn | b01   |     +150.299988 | press    logging
15 | edge  | 0x00  | btn | b00   |     +150.410004 | release
16 | hbeat | 0x80  | -   | b00   |     +150.809998 | final, just before the close
```

```
header
  0000  53 45 56 54 01 40 10 0A 00 20 12 37 72 35 00 00
  0010  00 00 00 00 00 00 00 00 90 5C E4 6A 03 00 01 00
  0020  01 19 00 00 01 03 00 00 00 00 00 00 00 00 00 00
  0030  00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
records:  type flags seq    time (u64)                ch st dropped
  0040  01 00   00 00  A4 D0 11 37 72 35 00 00   00 01 00 00
  0050  01 00   01 00  71 DD 11 37 72 35 00 00   00 00 00 00
  0060  01 00   02 00  EC F1 11 37 72 35 00 00   00 01 00 00
  0070  01 00   03 00  48 01 12 37 72 35 00 00   00 00 00 00
  0080  02 00   04 00  00 20 12 37 72 35 00 00   FF 00 00 00
  0090  01 00   05 00  33 53 18 37 72 35 00 00   00 01 00 00
  00A0  01 00   06 00  3D 6A 18 37 72 35 00 00   00 00 00 00
  00B0  01 01   07 00  04 20 21 37 72 35 00 00   01 02 00 00
  00C0  01 01   08 00  4C 21 21 37 72 35 00 00   01 00 00 00
  00D0  01 01   09 00  10 A0 28 37 72 35 00 00   01 02 00 00
  00E0  01 01   0A 00  58 A1 28 37 72 35 00 00   01 00 00 00
  00F0  03 00   0B 00  00 20 4E 37 72 35 00 00   FF 00 00 00
  0100  01 00   0C 00  00 20 5D 37 72 35 00 00   00 01 00 00
  0110  01 00   0D 00  14 2E 5D 37 72 35 00 00   00 00 00 00
  0120  01 00   0E 00  66 46 5D 37 72 35 00 00   00 01 00 00
  0130  01 00   0F 00  7B 54 5D 37 72 35 00 00   00 00 00 00
  0140  03 80   10 00  AE 87 5D 37 72 35 00 00   FF 00 00 00
```

- **Header.** Line 0000: `SEVT`, version 1, header length 64, record length 16,
  hardware ID 10, then the file-open time 0x357237122000 ticks, which is
  10:15:00.250 UTC on 30 Oct 2026. Line 0010: a zero RWC offset, config time
  `6AE45C90` (09:00:00 UTC), firmware ID 3, major version 1. Line 0020: minor 1,
  internal 0x19 (25), first sequence number 0, opened at session start, button
  and TTL recorded.
- **Records 0-3** come before the file-open time: the double press that started
  logging, kept and written first.

`Test/host/test_event_record.c` pins the encoder to these bytes.
`Extras/python_scripts/Shimmer_common/shimmer_event_file.py` prints a file like
this and checks it: whole records, sequence numbers without gaps, times that go
backwards only where §4.4 allows (an edge or overflow record, by at most 2 s),
a final record, and with `--data` that it pairs with the data file it was
recorded beside.

## 6. Over Bluetooth

A connected host can take the records as they are made. The protocol is in
[BT_COMMUNICATION_PROTOCOL](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) §7.15; in
short:

- **Opt in.** `SET_FEATURE` (0xB7) with feature 3, `FEATURE_EVENT_STREAM`. The
  opt-in lasts for the connection, and is cleared on connect, on disconnect and
  by `FEATURE_NONE`. Firmware without the event channel NACKs it.
- **Each record goes in its own frame.** The frame is
  `[0x8A][0xBB][0x10][record][CRC-16]`, 21 bytes, with no ACK. The record has
  the file's layout (§4.2).
- **The first frame is an initial-state record** at the opt-in time. Then every
  edge and overflow record follows, logging or not. Heartbeats and the file's
  own initial-state and final records stay in the file.
- **The link numbers its own records.** The sequence number starts at 0 at the
  opt-in, and the dropped count covers only the time since then and only edges
  lost before a record was made. A record the event file could not keep before
  it opened (§4.3) still reached the host, so it is not counted here.
- **Status.** `GET_EVENT_CHANNEL_STATUS_COMMAND` (0xB9) answers with the inputs
  enabled, whether the stream is on, whether a file is open or has failed,
  whether the TTL input is armed or throttled, each input's state, and the
  link's counters.

Opting in arms an enabled TTL input (§3.3). It does not enable an input: the
configuration still decides which ones are recorded (§1).

The link has its own small queue: 4 records on Shimmer3, 8 on Shimmer3R. A
frame waits for room in the Bluetooth transmit ring rather than take the room
kept for command replies. A record that finds the queue full is lost to the
link only: the event file still has it, and the link's sequence numbers show
the gap. Frames can arrive after data packets sampled later than their edges,
so order events by their time.

`Extras/python_scripts/Bluetooth commands/test_event_stream.py` is a bench
test for the stream:

- **A run.** It opts in and prints each record as it arrives, checking every
  frame's CRC, the link's sequence numbers and the status counters. It then
  opts out and checks that nothing more arrives.
- **`--stream`.** Streams sensor data at the same time, and reports how late
  frames ran.
- **`--reconnect-check`.** Drops the link while opted in, reconnects without
  opting in, and checks that nothing arrives.
- **`--compare`.** Matches a saved run against the event file written
  meanwhile, record for record.

## 7. Not yet

- **Getting a signal to the TTL input.** No board is documented as bringing
  PE9 out on a Shimmer3R, and what the single-unit dock connects to pin 10 and
  how the External Expansion Board's button drives it have not been checked
  (§3.1).
- **Hosts other than the web SDK.** The web SDK reads and writes byte 232 with
  the firmware's own checks, reads event files from either platform, and takes
  the Bluetooth stream from a Shimmer3R; the Shimmer Capture web app uses it.
  Consensys and the Java and C# APIs do none of these yet, and the Java driver's
  full configuration write still puts 0 in byte 232 (§1).
- **Bench testing.** The event file, the TTL capture and the Bluetooth stream
  have been tested on the host only. The release gate's steps for them are
  [SHIMMER3_TEST_PROCEDURE.md](SHIMMER3_TEST_PROCEDURE.md) §5.12: the rig
  covers byte 232, an untouched event file, the log triggers, the session
  number and the stream's opt-in, and the presses and TTL edges are a person's.
