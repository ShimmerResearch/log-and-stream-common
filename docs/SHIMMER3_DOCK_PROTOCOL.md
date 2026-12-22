# Shimmer3 / Shimmer3R Dock Protocol

The wired command-and-control protocol spoken over the dock connector's UART,
and — on Shimmer3R — over the USB-C CDC-ACM virtual serial port.

It is a **different protocol from the Bluetooth one**, with its own framing,
its own command set and its own error codes. It is not a subset or a
re-encoding: a host that speaks one does not speak the other.

> **Verified against** — the revisions these claims were read from. A pinned
> commit is a citation, not a claim of currency.
>
> - **Firmware:** `log-and-stream-common` @ `f3cf73e` —
>   `Comms/shimmer_dock_usart.{h,c}` in full. For §7, `ShimSens_startSensing`
>   and `ShimSens_stopSensing` in `Sensing/shimmer_sensing.c`, and
>   `LogAndStream_allowDockComms` in `log_and_stream_common.c`.
> - **Platform firmware:** `shimmer3-firmware` @ `2765ff4`;
>   `shimmer3r-firmware` @ `a8f105e5` — the UART and USB CDC transports that
>   feed `ShimDock_rxCallback`.
> - **On the bench:** every request in Appendix A, each error reply and the
>   framing rules of §2.1, by the HIL items `smoke.dock_protocol` (Shimmer3R
>   v1.01.022, USB CDC) and `fleet.dock_protocol` (Shimmer3 v1.01.007 with each
>   shipped radio, through a Base6), 21 Oct 2026
>   ([SHIMMER3_TEST_PROCEDURE.md](SHIMMER3_TEST_PROCEDURE.md) §10.4).

> **How to read this document.** **S3** = Shimmer3 (MSP430); **S3R** =
> Shimmer3R (STM32U5). LogAndStream only. The protocol is referred to in the
> source as "WP uart 3.0".

**Source references:**

| Layer | File |
|---|---|
| Framing, commands, components, properties | `Comms/shimmer_dock_usart.h` |
| RX state machine and command dispatch | `Comms/shimmer_dock_usart.c` |
| Configuration byte meanings | [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) |
| The Bluetooth protocol, for contrast | [SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) |

---

## 1. Transport

| Platform | Transport |
|---|---|
| Shimmer3 | Dock connector UART |
| Shimmer3R | Dock connector UART **and** USB-C CDC-ACM |

On Shimmer3R the same `ShimDock_rxCallback` serves both, so a USB-C connection
presents the dock protocol — **not** the Bluetooth one. A host connecting over
USB-C gets configuration access and no streaming.

> **The dock protocol cannot stream sensor data.** There is no data-packet
> equivalent. It is configuration, identity and diagnostics only. Streaming is
> Bluetooth-only.

`ShimDock_rxCallback` returns immediately while `shimmerStatus.booting`, so
commands sent during boot are discarded silently.

## 2. Framing

```
+-----+---------+--------+-----------+----------+-------+
| '$' | command | length | component | property | ...   |  + CRC (2 bytes)
+-----+---------+--------+-----------+----------+-------+
   0       1         2         3           4       5...
```

| Offset | Constant | Content |
|---:|---|---|
| 0 | `UART_RXBUF_START` | Literal `'$'` (0x24) |
| 1 | `UART_RXBUF_CMD` | `UART_SET` or `UART_GET` |
| 2 | `UART_RXBUF_LEN` | Number of bytes that follow, **excluding the CRC** |
| 3 | `UART_RXBUF_COMP` | Component |
| 4 | `UART_RXBUF_PROP` | Property |
| 5+ | `UART_RXBUF_DATA` | Payload |
| last 2 | — | CRC-16, LSB order |

The CRC covers `length + 3` bytes — the `'$'`, the command, the length byte
and the payload, but not the CRC itself.

| Constant | Value |
|---|---:|
| `UART_DATA_LEN_MAX` | 138 |
| `UART_RSP_PACKET_SIZE` | 138 |

138 is sized for the worst case: `'$'` + get + length + component + property +
InfoMem length + two offset bytes + 128 data bytes + two CRC bytes.

> **The CRC is always 2 bytes here.** Unlike the Bluetooth link, there is no
> negotiable CRC mode — `uartCrc2Wait = 2` is unconditional.

### 2.1 The receive state machine

`ShimDock_rxCallback` is a byte-at-a-time state machine:

| State | Constant | Waiting for |
|---:|---|---|
| 4 | `UART_STEP_WAIT4_CMD` | Command byte |
| 3 | `UART_STEP_WAIT4_LEN` | Length byte |
| 2 | `UART_STEP_WAIT4_DATA` | `length` payload bytes |
| 1 | `UART_STEP_WAIT4_CRC` | 2 CRC bytes |
| 0 | `UART_STEP_WAIT4_NONE` | A `'$'` to start a frame |

In state 0 every byte other than `'$'` is discarded, which is what
resynchronises the parser after a corrupt frame. Junk before a frame is skipped
the same way.

**A 100 ms inter-byte timeout resets the parser.** If more than 100 ms passes
between two bytes of a frame, `uartSteps` is zeroed and the partial frame is
abandoned. A host must send a frame as a contiguous burst; a slow or
character-at-a-time writer will never complete one.

> **The timeout uses a different clock on each platform.** Shimmer3 compares
> `RTC_get64()` against `TIMEOUT_100_MS`; Shimmer3R compares `HAL_GetTick()`
> against the literal 100. A `TODO` in the source notes this should be unified.

An unrecognised command byte in state 4 aborts immediately with
`UART_BAD_CMD_RESPONSE` — the parser does not wait for the rest of the frame.

A length byte of 0, or above 133, aborts the same way in state 3 with
`UART_BAD_ARG_RESPONSE`. 133 is `UART_DATA_LEN_MAX` less the five bytes around
the payload (`'$'`, command, length and the two CRC bytes), so a whole frame
always fits the receive buffer. Earlier firmware accepted any length and went on
storing bytes past the end of that buffer.

**One request at a time.** There is one receive buffer, and a complete frame is
processed later, from the main loop. A host must wait for each reply before it
sends the next request. Two requests sent in one write were answered differently
by each platform on the bench:

| Platform | Two GETs in one write |
|---|---|
| Shimmer3R, USB CDC | Only the first is answered. The CDC receive buffer is reset once a frame is complete (§5), and the rest of that USB transfer goes with it |
| Shimmer3, dock UART | It varies from run to run: both answered; only the second; or the first answered and the second given `UART_BAD_CMD_RESPONSE`. The second frame overwrites the first while it waits to be processed |

## 3. Commands and responses

| Constant | Value | Direction |
|---|---:|---|
| `UART_SET` | `0x01` | Host to device |
| `UART_RESPONSE` | `0x02` | Device to host |
| `UART_GET` | `0x03` | Host to device |
| `UART_BAD_CMD_RESPONSE` | `0xFC` | Unrecognised command byte, component or property |
| `UART_BAD_ARG_RESPONSE` | `0xFD` | A frame length of 0 or over 133, or a recognised property with the wrong length or an argument out of range |
| `UART_BAD_CRC_RESPONSE` | `0xFE` | CRC check failed |
| `UART_ACK_RESPONSE` | `0xFF` | Set accepted |

> **The three error codes are distinct and worth acting on differently.**
> `0xFE` means retry — the frame was damaged in transit. `0xFC` and `0xFD` mean
> the request itself is wrong and retrying will not help.

## 4. Components and properties

A request addresses a **component** and a **property** of it.

### 4.1 Components

| Constant | Value | Notes |
|---|---:|---|
| `UART_COMP_SHIMMER` | `0x01` | The device itself |
| `UART_COMP_BAT` | `0x02` | Battery — treated as a sensor |
| `UART_COMP_DAUGHTER_CARD` | `0x03` | Expansion board |
| `UART_COMP_D_ACCEL` | `0x04` | Digital accelerometer |
| `UART_COMP_GSR` | `0x05` | GSR |
| `UART_COMP_RADIO_802154` | `0x09` | ShimmerGQ builds only |
| `UART_COMP_BT` | `0x0A` | Bluetooth |
| `UART_COMP_TEST` | `0x0B` | Factory test |
| `UART_COMP_FW_UPDATE` | `0x0C` | Firmware update. **Shimmer3R over USB only, DEV-699, in development**: [SHIMMER3R_FIRMWARE_UPDATE.md](SHIMMER3R_FIRMWARE_UPDATE.md) §7. Answered only while USB is up and owns the link (the SD card's owner); otherwise, and over the dock UART, `BAD_CMD` |

### 4.2 `UART_COMP_SHIMMER` properties

| Constant | Value | Meaning |
|---|---:|---|
| `UART_PROP_ENABLE` | `0x00` | Generic enable, shared across sensors |
| `UART_PROP_SAMPLE_RATE` | `0x01` | |
| `UART_PROP_MAC` | `0x02` | Bluetooth MAC address |
| `UART_PROP_VER` | `0x03` | Firmware and hardware version |
| `UART_PROP_RWC_CFG_TIME` | `0x04` | Real-world clock and configuration time |
| `UART_PROP_CURR_LOCAL_TIME` | `0x05` | Current local time |
| `UART_PROP_INFOMEM` | `0x06` | Configuration bytes, paged |
| `UART_PROP_LED0_STATE` | `0x07` | ShimmerGQ only |
| `UART_PROP_DEVICE_BOOT` | `0x08` | ShimmerGQ only |
| `UART_PROP_ENTER_BOOTLOADER` | `0x09` | **Shimmer3R only** |
| `UART_PROP_GPIO_EXTERNAL` | `0x0A` | GET only: the level of the dock connector's pin 10 (§4.4) |
| `UART_PROP_CALIB_DUMP` | `0x0D` | The calibration dump in RAM, after a flags byte (undocking will write the image to the card) and a change count. A SET clears the flag (§4.5) |

> **`UART_PROP_ENTER_BOOTLOADER` exists only on Shimmer3R** and is the wired
> route into firmware update. See
> [SHIMMER3_BUILD_AND_PROGRAMMING.md](SHIMMER3_BUILD_AND_PROGRAMMING.md).
> On the DEV-699 branches the firmware no longer jumps to ST's bootloader
> itself when the timer fires: it asks the boot stage and resets, and the boot
> stage enters ST's bootloader only with USB power or docked
> ([SHIMMER3R_FIRMWARE_UPDATE.md](SHIMMER3R_FIRMWARE_UPDATE.md) §5).

### 4.3 Other components' properties

`UART_COMP_BAT`:

| Constant | Value |
|---|---:|
| `UART_PROP_VALUE` | `0x02` |

`UART_COMP_DAUGHTER_CARD`:

| Constant | Value | Meaning |
|---|---:|---|
| `UART_PROP_CARD_ID` | `0x02` | The 3-byte expansion-board identity |
| `UART_PROP_CARD_MEM` | `0x03` | Raw EEPROM access |

> **`UART_PROP_CARD_MEM` reaches the whole EEPROM**, including the brand record
> and the radio settings page. See
> [SHIMMER3_EEPROM_MEMORY_MAP.md](SHIMMER3_EEPROM_MEMORY_MAP.md) §6.

`UART_COMP_D_ACCEL`:

| Constant | Value |
|---|---:|
| `UART_PROP_DATA_RATE` | `0x02` |
| `UART_PROP_RANGE` | `0x03` |
| `UART_PROP_LP_MODE` | `0x04` |
| `UART_PROP_HR_MODE` | `0x05` |
| `UART_PROP_FREQ_DIVIDER` | `0x06` |
| `UART_PROP_CALIBRATION` | `0x07` |

None of these is handled: `ShimDock_processCmd` has no branch for
`UART_COMP_D_ACCEL`, so a request to it is answered `UART_BAD_CMD_RESPONSE`.

`UART_COMP_GSR` has no properties of its own — the header lists
`UART_PROP_ENABLE`, `UART_PROP_SAMPLE_RATE`, `UART_PROP_RANGE` and
`UART_PROP_DIVIDER` **all commented out**.

> **Property numbers are reused across components with different meanings.**
> `0x02` is `UART_PROP_MAC` on the Shimmer component, `UART_PROP_VALUE` on the
> battery, `UART_PROP_CARD_ID` on the expansion board, and
> `UART_PROP_DATA_RATE` on the accelerometer. A property number is meaningless
> without its component.

> **Several properties are declared only as commented-out lines**, which makes
> them look supported when reading the header. The GSR component in particular
> has none live.

### 4.4 Pin 10: `UART_PROP_GPIO_EXTERNAL`

A GET of `UART_PROP_GPIO_EXTERNAL` returns the level of pin 10 of the 18-way
connector the unit docks with. On both platforms that pin is the event
channel's TTL input: P1.5 (`GPIO_EXTERNAL_RADIO_DD`) on Shimmer3 and PE9
(`GPIO_EXTERNAL`) on Shimmer3R
([event channel](SHIMMER3_EVENT_CHANNEL.md) §3.1). It is there for a dock's
production test, which drives the pin and reads it back.

```
request             24 03 02 01 0A  52 66
response, low       24 02 03 01 0A 00  B7 BA
response, high      24 02 03 01 0A 01  96 AA
response, not read  24 02 03 01 0A 02  F5 9A
older firmware      24 FC  BA 82
```

| `level` | Meaning |
|---:|---|
| `0x00` | Low |
| `0x01` | High |
| `0x02` | Not read: the TTL capture is armed, or the board has no TTL input on pin 10 |

**The pull-up.** The Base6 and Base15 can only pull pin 10 low, through a diode
per slot (event channel §3.1). Released, the pin is left to the Shimmer, and
while the TTL capture is disarmed it has no pull of its own, so it floats. The
firmware therefore turns the pin's internal pull-up on for the read, waits 1 ms
for it to settle, reads the input register, and puts the pull back exactly as
it was. Nothing else about the pin changes: not its direction, its function or
its interrupt. With a Base, the level follows its `SDG` command: `SDG,O0$`
reads `0x00`; `SDG,O1$` and `SDG,I$` both read `0x01`.

**While the TTL capture is armed** (event channel §3.3), including a flood's
pause, the pin is not touched and the reply is `0x02`. The capture's pull-down
holds the pin low then, and a pull-up against it would make an edge. A Base
cannot make an edge on an armed input either: the pin is already low, and the
Base can only pull it low. A unit as it leaves the factory has the TTL input off
in configuration byte 232, so it is never armed.

**Boards without the input.** Shimmer3R's SR48-6-0 routes its expansion pins
differently, and the reply there is `0x02` too.

**Older firmware** has no such property: the request falls to the dispatcher's
default branch and is answered `UART_BAD_CMD_RESPONSE` (`0xFC`), as on every
release before it. A host can take that as "this firmware cannot be asked".

### 4.5 The calibration dump: `UART_PROP_CALIB_DUMP`

A GET of `UART_PROP_CALIB_DUMP` reads the unit's calibration dump as it is in
RAM, up to 128 bytes at a time. Every reply starts with two bytes that tell a
host whether the card's calibration file is still the unit's calibration. A
SET clears the first of them. It is on both platforms (DEV-1826).

**Why a host needs it.** While the unit is docked the card is the host's, so a
calibration written over Bluetooth cannot reach the card's file,
`/Calibration/calib_<XXXX>` ([calibration](SHIMMER3_CALIBRATION.md) §4.3).
`ShimBt_updateCalibDumpFile` sets the RAM calibration flag instead, and
undocking writes the RAM image over the file (calibration §8.4). A host that
configures a docked unit from the card's file, as Consensys does, could not
see this. It would show calibrations that are already out of date, and
undocking would overwrite whatever it wrote to the file.

**Only in a dock or a Base.** "Docked" here is the dock-detect pin
(`Board_isDocked()`), which a dock or a Base6 or Base15 slot drives. A
Shimmer3R on a USB-C cable, in neither, has `docked` = 0 while the PC has its
card over USB mass storage. There
`ShimBt_updateCalibDumpFile` writes the card's file at once
(`ShimCalib_ram2File()`), through the unit's own mount of the card rather than
the PC's, and the flag stays clear (DEV-1829). The GET still answers, and the
count still moves on each Bluetooth write. On the bench (21 Dec 2026), a
Bluetooth calibration write to a Shimmer3R on USB-C left the flag clear and
the count moved. The card's file held the new record when the card was next
read after the unit left USB, though Windows went on showing the file's old
contents while the card stayed mounted.

```
request, the two bytes alone    24 03 05 01 0D 00 00 00  57 42
request, 128 bytes from 0       24 03 05 01 0D 80 00 00  0D 79
response, flag clear, count 7   24 02 04 01 0D 00 07  01 26
response, flag set, count 9     24 02 04 01 0D 01 09  3E 32
clear the flag                  24 01 03 01 0D 00  F2 CD
its reply                       24 FF  D9 B2
older firmware                  24 FC  BA 82
```

**GET** takes `length` u8 and `offset` u16 (`LEN` 5). It needs `length ≤ 128`,
`offset ≤ SHIMMER_CALIB_RAM_MAX - 1` and
`length + offset ≤ SHIMMER_CALIB_RAM_MAX`, or the reply is `BAD_ARG`. The image
is 1024 bytes on both platforms. The reply's `LEN` is `length + 4`:

| Byte | Meaning |
|---:|---|
| 0 | Flags. Bit 0, `UART_CALIB_RAM_NEWER`: the image in RAM is newer than the card's file, and undocking will write it there. Set only in a dock or a Base (above). The other bits are 0 |
| 1 | A count of changes to the image since boot. It is 8 bits and wraps, so only whether it moved between two replies means anything |
| 2 on | `length` bytes of the image from `offset`: its 2-byte length field, the 8-byte version header, then the records ([calibration](SHIMMER3_CALIBRATION.md) §2) |

The count moves when the image changes:

- a record is written, as each of Bluetooth's per-sensor calibration writes
  does;
- a whole dump is committed (`SET_CALIB_DUMP`);
- the card's file is loaded.

**The image is the one in RAM**, because that is what undocking writes to the
card while the flag is set. The compiled-out handler this replaces read
InfoMem's calibration area instead.

**SET** takes one byte (`LEN` 3). `0` clears the flag and is answered with an
ACK. Any other value is `BAD_ARG`, and so is any other `LEN`. The image itself
is written over Bluetooth, not here: the compiled-out SET that wrote it is
gone.

**A docked host:**

1. GET with length 0. If the flag is clear, the card's file is the unit's
   calibration, and nothing more is needed.
2. If the flag is set, read the image in pages. If the count differs between
   pages, a Bluetooth write landed in between, so read the image again. Its
   records are newer than the file's.
3. Write the configuration, and the calibration file to the card.
4. SET `0`.

At undock the flag is then clear, so the firmware takes its normal path
(`LogAndStream_syncConfigAndCalibOnSd`): it loads the host's file and rebuilds
InfoMem from it. A host that clears the flag without writing the file gives up
the Bluetooth calibration, because undocking loads the card's file over it.

**Older firmware** answers `UART_BAD_CMD_RESPONSE` (`0xFC`) to both the GET
and the SET, as for any property it lacks. A host can take that as "this
firmware cannot be asked", and has to treat the card's file as it always has.

**Numbering.** `UART_PROP_CALIB_DUMP` is the name the compiled-out handlers
used, though they had no value. Appendix A used to give `0x07`, which is the
ShimmerGQ's `UART_PROP_LED0_STATE`. `0x0B` and `0x0C` are held for the
Shimmer3R production test (DEV-1335).

## 5. Command handling

`ShimDock_processCmd` runs from `TASK_DOCK_PROCESS_CMD`:

1. Verify the CRC over `length + 3` bytes. On failure, reply
   `UART_BAD_CRC_RESPONSE`.
2. Check `LEN` against the arguments of the variable-length requests
   (`ShimDock_isArgLenOk`, `Comms/shimmer_dock_args.c`; the `LEN` column in
   Appendix A). On a mismatch, reply `UART_BAD_ARG_RESPONSE` before anything
   reads them.
3. Dispatch on `UART_GET` or `UART_SET`, then on component, then on property.
4. Unknown component or property replies `UART_BAD_CMD_RESPONSE`. A known one
   with the wrong length or an argument out of range replies
   `UART_BAD_ARG_RESPONSE` (Appendix A).

A `UART_GET` returns a `UART_RESPONSE` frame; a `UART_SET` returns
`UART_ACK_RESPONSE`.

On Shimmer3R the receive buffer is reset with `USBX_CDC_ACM_RxBuf_Reset()` once
a complete frame is captured.

## 6. The legacy command set

An older, simpler protocol is still defined:

| Constant | Value | Meaning |
|---|---:|---|
| `UART_CMD_MAC` | 1 | MAC address |
| `UART_CMD_VER` | 2 | Version |
| `UART_CMD_BAT` | 3 | Battery |
| `UART_CMD_MEM` | 4 | Memory |
| `UART_CMD_RTC` | 5 | Real-time clock |
| `UART_CMD_RCT` | 6 | |
| `UART_CMD_RDT` | 7 | |
| `UART_CMD_TIM` | 8 | |

with `CBUF_SIZE` = 27 and `CBUF_PARAM_LEN_MAX` = 21.

New host code should use the `'$'`-framed protocol of §2. The legacy constants
are retained for compatibility with older dock firmware.

## 7. Interaction with sensing and logging

Docking has side effects beyond the protocol:

- `ShimSens_checkStartLoggingConditions` requires **not** docked, so logging
  cannot start while docked.
- **Any sensing takes the wired link away until it stops: a Bluetooth stream
  as well as a log.**
  - At the start, `ShimSens_startSensing()` calls `DockUart_deinit()` while
    docked. On Shimmer3R it also calls `USB_deinit()` while USB-C is plugged
    in. The MCU then has the SD card to itself.
  - At the stop, `ShimSens_stopSensing()` brings back the link that owns the
    SD card, and only that one (DEV-1650, `LogAndStream_restoreOwnerComms()`):
    `DockUart_init()` when the dock owns it, or on Shimmer3R `USB_init()`,
    with or without an SD card, when USB-C does. A stream that a dock change
    stops brings the owner's link back too (`LogAndStream_setupDock()`). A unit
    that streams and logs at once stops sensing only when both have
    stopped.
  - A dock or USB-C connection made during a Bluetooth stream is not brought
    up until the stream ends (`LogAndStream_allowDockComms`).
  - On either platform, requests over the dock UART go unanswered for the
    whole time.
- **On Shimmer3R the whole USB device goes, CDC port and drive together.**
  - The host sees a removal when sensing starts; Windows logs a surprise
    removal. At the stop it sees a fresh enumeration.
  - A host that streams over Bluetooth while the unit is plugged in must
    reopen the COM port and the drive afterwards.
  - A handle held across the stream does not work again. On the bench, a
    write on one failed with "The device does not recognize the command".
  - The COM port can be back before the drive has mounted. The HIL suite
    waits for both before its first dock command
    ([SHIMMER3_TEST_PROCEDURE.md](SHIMMER3_TEST_PROCEDURE.md) §10.4).
- `ShimCalib_ram2File` is deferred while docked, because the card may be
  presented to the host as mass storage. See
  [SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md) §8.4. A host can see that
  a write is pending, and read it, through `UART_PROP_CALIB_DUMP` (§4.5).
- The battery sampling interval drops from 60 s to 2 s while docked. See
  [SHIMMER3_BATTERY_AND_CHARGING.md](SHIMMER3_BATTERY_AND_CHARGING.md) §4.1.

## Appendix A. Property payload layouts

From `ShimDock_processCmd` (request validation) and `ShimDock_sendRsp`
(response construction) at the pinned revision. Every frame is
`'$'`, command, `LEN`, component, property, value bytes, CRC-16 LE. `LEN`
counts component + property + value. Multi-byte integers are little-endian.

### GET requests and their responses

| Component | Property | Request value bytes | Response value bytes |
|---|---|---|---|
| `SHIMMER` `0x01` | `MAC` `0x02` | none (`LEN` must be 2) | 6 bytes MAC (`LEN` 8) |
| `SHIMMER` | `VER` `0x03` | none (`LEN` 2) | `DEVICE_VER`, `FW_IDENTIFIER` u16, `FW_VERSION_MAJOR` u16, `FW_VERSION_MINOR`, `FW_VERSION_PATCH` (`LEN` 9) |
| `SHIMMER` | `RWC_CFG_TIME` `0x04` | none (`LEN` 2) | 8 bytes: the 64-bit tick value the clock was last set to (`LEN` 10) |
| `SHIMMER` | `CURR_LOCAL_TIME` `0x05` | none (`LEN` 2) | 8 bytes: current 64-bit real-world-clock ticks (`LEN` 10) |
| `SHIMMER` | `INFOMEM` `0x06` | `length` u8, `offset` u16 (`LEN` must be 5) — `length ≤ 128`, `offset ≤ 0x1FF`, `length + offset ≤ 0x200` | `length` bytes of InfoMem from `offset` (`LEN` = length + 2) |
| `SHIMMER` | `GPIO_EXTERNAL` `0x0A` | none (`LEN` 2) | 1 byte: pin 10 low `0x00`, high `0x01`, not read `0x02` (`LEN` 3, §4.4). A SET of it is `BAD_CMD` |
| `SHIMMER` | `CALIB_DUMP` `0x0D` | `length` u8, `offset` u16 (`LEN` must be 5) — `length ≤ 128`, within `SHIMMER_CALIB_RAM_MAX` (1024) | the flags, the change count, then `length` bytes of the calibration image in RAM (`LEN` = length + 4, §4.5) |
| `BAT` `0x02` | `VALUE` `0x02` | none (`LEN` 2) | 3 bytes `battStatusRaw` — ADC LSB, ADC MSB, charger status (`LEN` 5) |
| `DAUGHTER_CARD` `0x03` | `CARD_ID` `0x02` | `length` u8, `offset` u8 (`LEN` 4; 5 is accepted too, see below) — `length ≤ 16`, `offset ≤ 15`, sum `≤ 16` | `length` bytes of the 16-byte daughter-card ID |
| `DAUGHTER_CARD` | `CARD_MEM` `0x03` | `length` u8, `offset` u16 (`LEN` 5) — `length ≤ 128`, `offset ≤ 2031`, sum `≤ 2032` | `length` bytes of EEPROM read from `offset + 16` |
| `BT` `0x0A` | `VER` `0x03` | none (`LEN` 2) | the module's version string, as many bytes as it has (`LEN` = 2 + strlen) |

### SET requests (all answered with `UART_ACK_RESPONSE` `0xFF` on success)

| Component | Property | Value bytes | Effect |
|---|---|---|---|
| `SHIMMER` | `RWC_CFG_TIME` `0x04` | 8 bytes, 64-bit ticks (`LEN` must be 10) | `RTC_setTimeFromTicksPtr`, clears `rtcSetByBt` through `ShimRtc_setRtcSetByBt(0)` (which writes InfoMem byte `NV_SD_TRIAL_CONFIG0` only if the bit was set; later than the pin, see [Still unverified](#still-unverified--not-found-in-code)), and updates the SD header. While the device is sensing, all of it waits until streaming and logging have both stopped, as Bluetooth's `SET_RWC_COMMAND` does ([BT protocol §7.7](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md#77-sd-logging-and-trial-configuration)); still ACKed |
| `SHIMMER` | `INFOMEM` `0x06` | `length` u8, `offset` u16, then `length` bytes (`LEN` must be 5 + length) — bounded by `STOREDCONFIG_SIZE` | `ShimConfig_storedConfigSet`, `ShimConfig_checkAndCorrectConfig`, flags the SD config file for rewrite, `LogAndStream_infomemUpdate` |
| `SHIMMER` | `CALIB_DUMP` `0x0D` | 1 byte, `0` (`LEN` must be 3); any other value is `BAD_ARG` | `ShimConfig_setRamCalibFlag(0)`: undocking loads the card's file rather than writing the RAM image over it (§4.5) |
| `SHIMMER` | `ENTER_BOOTLOADER` `0x09` (Shimmer3R only) | 1 byte: seconds until reboot; `0` cancels (`LEN` 3) | arms `RTC_setAlarmRebootToBootloader`, sets `bslRebootPending` |
| `DAUGHTER_CARD` | `CARD_ID` `0x02` | `length` u8, `offset` u8, then `length` bytes (`LEN` 4 + length) — `length ≤ 16`, `offset ≤ 15`, sum `≤ 16` (earlier firmware did not check the sum, so a write could run past byte 15 into the daughter-card memory) | writes EEPROM bytes 0-15 and refreshes the in-RAM daughter-card ID |
| `DAUGHTER_CARD` | `CARD_MEM` `0x03` | `length` u8, `offset` u16, then `length` bytes (`LEN` 5 + length) | `ShimEeprom_writeDaughterCardMem` — writes at `offset + 16`; rejects zero length, over-long or out-of-range writes with `BAD_ARG` |
| `TEST` `0x0B` | *suite index* | none (`LEN` 2) | property byte `< FACTORY_TEST_COUNT` → `ShimFactoryTest_setup(PRINT_TO_DOCK_UART, suite)` and `TASK_FACTORY_TEST`; otherwise `BAD_CMD` |

Any component/property pair not in these tables → `UART_BAD_CMD_RESPONSE`
(`0xFC`); a recognised pair with a bad `LEN` or an out-of-range argument →
`UART_BAD_ARG_RESPONSE` (`0xFD`); a CRC mismatch → `UART_BAD_CRC_RESPONSE`
(`0xFE`). Error responses are four bytes: `'$'`, code, CRC-16 (the CRC is over
the two leading bytes).

> **Every `LEN` in these tables is checked**, from the releases after Shimmer3
> v1.01.009 and Shimmer3R v1.01.025 (DEV-1279). Before them only the
> fixed-size properties were: MAC, VER, the two clock GETs, the clock SET, BAT
> and the BT version. INFOMEM, CARD_ID and CARD_MEM, and the ENTER_BOOTLOADER
> and TEST SETs, took their arguments from fixed offsets whatever `LEN` said. A
> frame shorter than its arguments was therefore not refused: its own CRC bytes,
> then whatever an earlier frame left in the buffer, were read as them. The bench
> saw a GET INFOMEM with no arguments answered with InfoMem from an offset its
> CRC chose. A host must send every argument byte, and no more.
>
> **One exception: GET CARD_ID also accepts `LEN` 5**, a 2-byte offset whose
> high byte is ignored. pyshimmer's `ShimmerDock.get_infomem()` sends it that
> way before every InfoMem read, and refusing it would break that library.

On Shimmer3R the response goes to USB-CDC when USB is plugged in and initialised,
otherwise to the dock UART; on Shimmer3 always to the dock UART.

## Still unverified / not found in code

- **`CALIB_DUMP` (§4.5).** The property is in a change later than the pin in
  **Verified against**. At the pin, a GET of `0x0D` is answered `BAD_CMD`, and
  the handlers were compiled out. Covered by the host tests
  `test_ram_change_count` (`Test/host/test_calibration.c`) and `test_calib_dump`
  (`Test/host/test_dock_args.c`), and by the dock walk's model
  (`Test/hil/test_hil_dock.py`). On the bench, the walk (`smoke.dock_protocol`,
  `fleet.dock_protocol`) passed on a Shimmer3R over USB and a Shimmer3 in a
  Base6 slot (21 Dec 2026, an experiment run with no report). It read the
  flags, the count and the whole image, sent the refused requests, and
  cleared the flag. A Bluetooth calibration write to the Shimmer3R on USB-C
  moved the count and left the flag clear, as §4.5 describes for USB-C. On
  the Shimmer3 in the Base6, the same write set the flag and moved the count.
  The walk then passed without clearing the flag, and a SET of `0` cleared it
  without moving the count. Lifted out of the Base6 with the flag set, it
  wrote the RAM image over the card's file. Then, as a host does (§4.5), a
  second Bluetooth write set the flag, the host wrote the card's file and
  sent a SET of `0`. Lifted out again, the unit loaded that file into RAM and
  rebuilt InfoMem from it. A Shimmer3R in a dock or a Base has not been
  tried.
  **Move under Verified against** once the change is on `main` and the pin is
  bumped.
- **`GPIO_EXTERNAL` (§4.4).** The property is in a change later than the pin
  in **Verified against**; at the pin a GET of `0x0A` is `BAD_CMD`. Covered by
  the host tests `test_dock_gpio_read_while_disarmed`,
  `test_dock_gpio_not_read_while_armed` and
  `test_dock_gpio_not_read_without_the_input` (`Test/host/test_events.c`), and
  on the bench by `fleet.dock_gpio_external`. **Move under Verified against**
  once the change is on `main` and the pin is bumped.
- **`RWC_CFG_TIME` waits for the end of sensing.** The deferral
  (`ShimRtc_setRwc`, `RTC/shimmer_rtc.c`, DEV-1539) is in a change later than
  the pin in **Verified against**. Before it, the set was applied at once.
  `ShimSens_startSensing` shuts the dock UART on both platforms, and Shimmer3R's
  USB too, until the stop. So a dock set normally cannot arrive mid-session,
  and this is a guard that gives the dock the same rule as Bluetooth. Covered
  by the host tests `test_rwc_set_deferred_while_sensing` and
  `test_rwc_latest_deferred_set_wins`. **Move under Verified against** once the
  change is on `main` and the pin is bumped.
- **`RWC_CFG_TIME` writes InfoMem only when `rtcSetByBt` changes.** The
  conditional write (`ShimRtc_setRtcSetByBt`, `RTC/shimmer_rtc.c`) is in a
  change later than the pin in **Verified against**. At the pin, every
  `RWC_CFG_TIME` set wrote the byte. Covered by the host test
  `test_rtc_set_by_bt_flush`. On the bench, a clock set over the dock clears the
  bit and changes nothing else in InfoMem (`smoke.dock_protocol`,
  `fleet.dock_protocol`). Whether the flash write is skipped when the bit is
  already clear cannot be seen over the dock. **Move under Verified against**
  once the change is on `main` and the pin is bumped.

- ~~The UART baud rate~~ — resolved: **115200** on both platforms. Shimmer3
  `hal_UartA0.c` clocks `UCA0` from a 24 MHz SMCLK with `UCBR` 13 and `UCOS16`
  (115 384 baud, 0.16 % high) and carries the comment that 1 Mbaud would divide
  more cleanly "*but Consensys is currently set to use 115200*"; Shimmer3R
  `usart.c` initialises `huart1` (the dock UART) at 115200.
- ~~The CRC polynomial and seed used here~~ — resolved: the **same CRC as the
  Bluetooth link**. `ShimDock_uartCheckCrc` and `ShimDock_sendRsp` both call
  `platform_crcData` — on Shimmer3 the MSP430 CRC16 module seeded with
  `CRC_INIT` (`0xB0CA`, `hal_CRC.c`), on Shimmer3R the shared software CRC
  (`CRC/shimmer_crc.c`, by design since DEV-1003; the STM32 CRC peripheral was
  removed rather than wired up, see `SHIMMER3_ARCHITECTURE_OVERVIEW`). The check
  covers `'$'`, the command byte, the length byte and the payload (`LEN + 3`
  bytes) and compares against the two little-endian CRC bytes that follow;
  responses append their CRC the same way.
- ~~Per-property payload layouts~~ — resolved: enumerated in the appendix
  below from `ShimDock_processCmd` and `ShimDock_sendRsp`.
- ~~`UART_PROP_ENABLE` semantics~~ — resolved: it has none in this firmware.
  There is no `case UART_PROP_ENABLE` in `ShimDock_processCmd`, so a request
  for it — like every other property of the legacy per-sensor set
  (`SAMPLE_RATE`, `DATA_RATE`, `RANGE`, `LP_MODE`, `HR_MODE`) — falls to the
  `default` branch and is answered `UART_BAD_CMD_RESPONSE` (`0xFC`). The
  header comment describes an intent that was never implemented here.
- **`UART_CMD_RCT`, `UART_CMD_RDT` and `UART_CMD_TIM`.** Legacy constants with
  no expansion of the abbreviations anywhere in the source.
- ~~Whether the legacy command set is still handled~~ — resolved: it is not.
  The receive state machine accepts only `UART_SET` (`0x01`) and `UART_GET`
  (`0x03`) as the command byte; any other value aborts the frame and queues a
  `UART_BAD_CMD_RESPONSE`. The `UART_CMD_*` constants are unreachable.
