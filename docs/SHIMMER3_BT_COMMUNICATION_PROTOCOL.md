# Shimmer3 / Shimmer3R Bluetooth Communication Protocol

This document describes the byte-level command/response protocol spoken between a
**host** (PC, phone, browser, or another Shimmer acting as a sync centre) and a
**Shimmer3** or **Shimmer3R** running **LogAndStream** firmware. The protocol is
transport-agnostic: the same byte sequences travel over classic Bluetooth SPP, over
BLE, and over the dock's serial link.

> **Verified against** — the revisions these byte-level claims were read from.
> A pinned commit is a citation, not a claim of currency: when the firmware
> moves on, this document needs re-checking against it rather than the stamp
> being wrong, and the `file:line` references throughout only resolve because
> the revision is pinned here. A reference marked `@ <sha>` is read at that
> revision instead; behaviour from before the command-handler fixes is cited at
> `6899c7a`.
>
> - **Firmware (authority for bytes):** `log-and-stream-common` @ `f3cf73e` —
>   which includes the Bluetooth command-handler fixes merged in PR #120; the
>   §5.2 deviations table and the per-command warnings below describe that
>   revision, and note the earlier behaviour where a fielded unit may differ —
>   `Comms/shimmer_bt_uart.h` (opcode `#define`s), `Comms/shimmer_bt_uart.c`
>   (`ShimBt_dmaConversionDone` argument counts, `ShimBt_processCmd` handlers,
>   `ShimBt_sendRsp` response assembly, `ShimBt_assembleStatusBytes`,
>   `ShimBt_isCmdBlockedWhileSensing`, `ShimBt_isCmdAllowedWhileSdSyncing`),
>   `Comms/shimmer_sd_file_transfer.{h,c}`, `Configuration/shimmer_config.h`,
>   `Calibration/shimmer_calibration.h`, `log_and_stream_definitions.h`.
> - **Platform firmware:** `shimmer3-firmware` @ `2765ff4`
>   (`LogAndStream_Shimmer3/`), `shimmer3r-firmware` @ `a8f105e5`
>   (`LogAndStream_Shimmer3R/`).
> - **Shimmer3R transmit ring size and sensor-data drops:**
>   `log-and-stream-common` @ `126e9fb` — `Comms/shimmer_bt_uart.h`
>   (`BT_TX_BUF_SIZE`), `Comms/shimmer_bt_uart.c` (`ShimBt_writeToTxBufAndSend`,
>   `btTxSensorDataDropped`). Only those claims were checked at this revision.
> - **SD header pressure sensor ID (offset 224):** `log-and-stream-common` @
>   `f0af855` — `SDCard/shimmer_sd_pressure_id.{h,c}`,
>   `ShimSdHead_savePressureSensorIdToSdHeader`, the `PRESSURE_SENSOR_*` registry;
>   `shimmer3-firmware` @ `510b65e` — `i2c.c` `detectI2cSlaves()`;
>   `shimmer3r-firmware` @ `2423263b` — `Shimmer_Driver/hal_pressure.c`
>   `PressureSensor_detect()`, `PressureSensor_wasIdentifiedByChipId()`. Only
>   the claims about that field were checked at these revisions; the rest of
>   this document stays pinned as above.
> - **Status-byte history ([§5.3](#53-the-status-bytes),
>   [Appendix A](#appendix-a-firmware-version-gates)):** read at the
>   `log-and-stream-common` revision each `LogAndStream_Shimmer3R_v1.00.0xx` tag
>   pins — `git ls-tree <tag> -- S3R_Production/log-and-stream-common`, the
>   submodule's path at those tags (it is `LogAndStream_Shimmer3R/` now).
> - **Link-CRC reset history ([§3.3](#33-crc-modes)):** read at every
>   `LogAndStream*` release tag in `shimmer3-firmware` and `shimmer3r-firmware`,
>   and at the `log-and-stream-common` revision each one pins. A reference marked
>   `@ <tag>` is read at that tag.
> - **Firmware-update commands ([§4.7](#47-firmware-update-shimmer3r),
>   [§7.16](#716-firmware-update-shimmer3r)):** `log-and-stream-common`
>   branch `DEV-1178_bt_ota_fw_update`, in development and not in a release:
>   `Comms/shimmer_bt_uart.{h,c}`, `FwUpdate/BT_OTA/shimmer_fwu_bt.{h,c}`.
> - **Host reference implementations:** `Shimmer-Java-Android-API` @ `edc3f7d9`
>   (v0.11.8_beta) — `driver/ShimmerObject.java`,
>   `bluetooth/ShimmerBluetooth.java`, `bluetooth/BtCommandDetails.java`,
>   `comms/wiredProtocol/CommsProtocolWiredShimmerViaDock.java`;
>   `shimmer-web-sdk` @ `8f78313` — `devices/shimmer3r/constants.ts`,
>   `devices/shimmer3/protocol.ts`, `devices/shimmer3r/sdTransfer/protocol.ts`;
>   `Extras/python_scripts/` in this repository.
> - **One later value, and one bench measurement:** the Shimmer3R transmit
>   hand-off of 300 bytes in [§2.2](#22-ble) and
>   [§3.4](#34-size-limits-and-paging) is `BT_TX_MAX_DMA_CHUNK` at
>   `log-and-stream-common` @ `9559a34`, which postdates the pin above (it is 1024
>   there). The number itself comes from a bench measurement of the Bluetooth
>   module, not from source; its method and limits are recorded under
>   [Still unverified](#still-unverified--not-found-in-code).
> - **Reply priority over data ([§6.3](#63-interleaving)):**
>   `log-and-stream-common` @ `e5f2252`, which postdates the pin above. Read
>   from `Comms/shimmer_bt_reply.{h,c}` (`BT_TX_REPLY_RESERVE`,
>   `ShimBtReply_send`, `ShimBtReply_retry`), `Comms/shimmer_bt_uart.c`
>   (`ShimBt_sendRsp`, `ShimBt_instreamStatusRespSend`,
>   `ShimBt_pushBytesToBtTxBufLeaving`, and the Shimmer3R
>   `ShimBt_writeToTxBufAndSend`) and `Comms/shimmer_sd_file_transfer.c`
>   (`sdFtEmitPendingStatusFrames`). The Shimmer3 half of the data gate is in
>   `shimmer3-firmware`'s `Shimmer_Driver/RN4X/RN4X.c`, which the
>   platform-firmware pins above predate. Treat the Shimmer3 data gate as
>   unverified here until those pins move to a revision that carries it.
> - **Short packets and the transmit-chain race ([§6.3](#63-interleaving)):**
>   the code is read at `log-and-stream-common` @ `c8605fb`, which postdates the
>   pin above — `Comms/shimmer_bt_uart.c` (`ShimBt_sendNextCharIfNotInProgress`,
>   `ShimBt_sendNextChar`) — and at `shimmer3-firmware` @ `4f90c7d` —
>   `Shimmer_Driver/RN4X/RN4X.c` (`BT_rtsInterrupt`, `BtTransmit`). Both are the
>   pull-request revisions that carry the fix. The defect is read at
>   `shimmer3-firmware` @ `LogAndStream_Shimmer3_v1.01.006` and the
>   `log-and-stream-common` revision it pins, `b43a264`. Which byte was lost,
>   and how often, is a bench measurement (19 Oct 2026), not a reading of
>   source. Until the platform half reaches a release, "fixed" describes those
>   revisions, not a released firmware.
> - **A reply costing a Shimmer3 data packet ([§6.3](#63-interleaving)):** the
>   change is read at `shimmer3-firmware` @ `8d8c8eb`, the pull-request revision
>   that carries it — `Shimmer_Driver/RN4X/RN4X.c` (`BT_write_rn4678_with_buf`,
>   `calculateClassicBtTxSampleSetBufferSize`, `updateBtWriteFunctionPtr`). The
>   defect is read at `shimmer3-firmware` @ `LogAndStream_Shimmer3_v1.01.011`
>   and the `log-and-stream-common` revision it pins, `a666403`, which has the
>   task order (`TaskList/shimmer_taskList.{h,c}`). How often a reply cost a
>   packet, before and after the change, is a bench measurement (26 Nov 2026),
>   not a reading of source. Until the platform half reaches a release, "later
>   firmware" describes that revision, not a released firmware.
> - **Status strings during a configuration write, and the receive reset
>   ([§2.1](#21-classic-bluetooth-spp), [§2.3](#23-framing-guarantees-per-transport)
>   point 4, [§8.1](#81-what-a-connect-and-a-disconnect-reset),
>   [§8.4](#84-timeouts-and-error-recovery)):** the code is read at
>   `log-and-stream-common` @ `2ca5844`, which postdates the pin above —
>   `Comms/shimmer_bt_uart.c` (`ShimBt_resetBtRxVariablesOnConnect` and its two
>   calls in `ShimBt_handleBtRfCommStateChange`) — and at `shimmer3-firmware` @
>   `2fb1d30` — `Shimmer_Driver/5xx_HAL/hal_InfoMem.c` (`InfoMem_write`,
>   `InfoMem_erase`) and `Shimmer_Driver/RN4X/RN4X.c` (`BT_rxPause`,
>   `BT_rxResume`). Both are the pull-request revisions that carry the fix. That
>   no receive timeout exists was checked at those revisions and at
>   `shimmer3r-firmware` @ `e928d4f4`: `BT_RX_COMMS_TIMEOUT_TICKS` has no user.
>   The behaviour up to v1.01.006 is read at
>   `shimmer3-firmware` @ `LogAndStream_Shimmer3_v1.01.006`. The 125-156 ms
>   write time, the failure rates and the `%CONN_PARAM%` timing are bench
>   measurements (20 Oct 2026), not readings of source. Until the platform half
>   reaches a release, "now" in those sections describes these revisions, not a
>   released firmware.

> **How to read this document.** **S3** = Shimmer3 (MSP430, LogAndStream);
> **S3R** = Shimmer3R (STM32U5). The **Gen** column in the opcode tables says
> which generation *serves* an opcode — that is, whether firmware compiled for
> that platform actually acts on it: `both` = served on both, `S3` / `S3R` =
> served only there (the code sits behind a `#if defined(SHIMMER3)` /
> `#if defined(SHIMMER3R)` guard), and `— (reserved)` = the opcode number is
> declared in the shared header but no LogAndStream code on either platform
> references it. Note that nearly every opcode `#define` itself is
> unconditional, so header visibility is not the same thing as being served.
>
> **Response payload length** counts the bytes that follow the response opcode,
> excluding both the leading `ACK` byte and any CRC bytes — the same convention
> the Java driver's `mExpectedResponseByteLength` uses. Lengths that depend on
> runtime state are given as a formula in the firmware's own terms.
>
> This document describes **LogAndStream** only. It is the single firmware lineage
> that both streams over Bluetooth and logs to SD. The historical **BtStream**
> (stream-only) and **SDLog** (log-only) firmware images share most of these
> opcodes but differ in which ones they serve and in some argument semantics;
> where that matters it is confined to the appendices, and any statement in the
> body of this document is a statement about LogAndStream.
>
> An opcode's number is protocol-wide even when only one generation serves it:
> hosts must not reuse a reserved number. Older firmware silently ignores an
> unknown command byte (`default:` in `ShimBt_dmaConversionDone`) rather than
> NACKing it, so hosts gate optional features on `GET_FW_VERSION_COMMAND`
> rather than probing.

**Source references:**

| Layer | File |
|---|---|
| Opcode definitions | `Comms/shimmer_bt_uart.h` |
| Command parsing / argument counts | `Comms/shimmer_bt_uart.c` — `ShimBt_dmaConversionDone` |
| Command handlers | `Comms/shimmer_bt_uart.c` — `ShimBt_processCmd` |
| Response assembly | `Comms/shimmer_bt_uart.c` — `ShimBt_sendRsp` |
| Status byte assembly | `Comms/shimmer_bt_uart.c` — `ShimBt_assembleStatusBytes` |
| Command gating while sensing / syncing | `Comms/shimmer_bt_uart.c` — `ShimBt_isCmdBlockedWhileSensing`, `ShimBt_isCmdAllowedWhileSdSyncing` |
| CRC modes | `CRC/shimmer_crc.{h,c}` |
| SD file transfer (Shimmer3R) | `Comms/shimmer_sd_file_transfer.{h,c}` |
| SD sync | `SDSync/shimmer_sd_sync.{h,c}` |
| Configuration byte layout | `Configuration/shimmer_config.h` — see [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) |
| Streaming packet format | `Sensing/shimmer_sensing.h` — see [SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) |
| Calibration payloads | `Calibration/shimmer_calibration.{h,c}` — see [SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md) |
| Host reference (Python) | `Extras/python_scripts/` |
| Host reference (Java) | `Shimmer-Java-Android-API` — `driver/ShimmerObject.java`, `bluetooth/ShimmerBluetooth.java` |
| Host reference (TypeScript) | `shimmer-web-sdk` — `devices/shimmer3r/constants.ts`, `devices/shimmer3/protocol.ts` |

---

## 1. Overview

The protocol is a **host-initiated request/response protocol over an unframed
byte stream**, with one asynchronous exception: once streaming or a bulk
transfer has been started, the device emits packets of its own accord.

Every exchange has the same shape. The host writes a command byte followed by
that command's arguments; the firmware stages the command, executes it, and
answers with an acknowledgement byte optionally followed by a response opcode
and its payload — all in a single transmission.

```
Host                                       Shimmer
  |                                           |
  |--- [opcode] [args...] ------------------->|
  |                                           |   ShimBt_processCmd()
  |                                           |
  |<-- [ACK] [rspOpcode] [payload] [crc?] ----|   ShimBt_sendRsp()
```

For a command with nothing to report the response is the bare acknowledgement:

```
  |--- [opcode] [args...] ------------------->|
  |<-- [ACK] ---------------------------------|
```

And for a refused command it is a bare negative acknowledgement, with no
response opcode and no payload:

```
  |--- [opcode] [args...] ------------------->|
  |<-- [NACK] --------------------------------|
```

> The pairing is structural: `ShimBt_processCmd`
> (`Comms/shimmer_bt_uart.c:825-1704`) decides what happens and sets exactly one
> of `sendAck` / `sendNack` plus, for a read, `getCmdWaitingResponse`;
> `ShimBt_sendRsp` (`:1821-2424`) then writes the acknowledgement byte first and
> switches on `getCmdWaitingResponse` to append the payload.

Once `START_STREAMING_COMMAND` or `START_SDBT_COMMAND` has been accepted, data
packets flow unsolicited and interleave with command responses on the same
stream ([§6](#6-streaming-data-flow)). Three other things also arrive
unsolicited: in-stream status pushes when the device's own state changes
([§5](#5-status-acknack-and-in-stream-responses)), data-rate test packets
([§7.12](#712-control-and-test)), and SD file-transfer frames
([§7.13](#713-sd-file-transfer-shimmer3r)). Everything else is a direct answer to
something the host sent.

**Lineage.** This document describes **LogAndStream**, the firmware that both
streams over Bluetooth and logs to SD. It is the only lineage still developed for
Shimmer3 and Shimmer3R, and the two platforms share the command implementation
from a single module (`log-and-stream-common`), which is why the great majority
of the protocol is identical between them. The differences that remain are almost
all of two kinds: a field that is wider on Shimmer3R because the newer hardware
has more of something, and an opcode whose *name* dates from a Shimmer3 part that
Shimmer3R replaced with a different one. Both kinds are called out where they
occur.

The historical **BtStream** (stream-only) and **SDLog** (log-only) images share
most of these opcode numbers but differ in which they serve and in some argument
semantics. They are out of scope; see
[Appendix B](#appendix-b-java-only-and-legacy-opcodes) for the opcodes that
survive only in host software as a result.

## 2. Transport

The same byte sequences travel over every transport. The firmware's command
parser sits behind a single UART to the Bluetooth module and cannot tell which
link a byte arrived on, so nothing in this document is transport-specific except
the framing consequences in [§2.3](#23-framing-guarantees-per-transport).

### 2.1 Classic Bluetooth SPP

Classic Bluetooth uses the Serial Port Profile, which presents a **raw
bidirectional byte stream with no framing, no message boundaries and no length
field**. RFCOMM guarantees ordering and delivery; it guarantees nothing about how
the bytes are grouped.

| Platform | Module | Notes |
|---|---|---|
| Shimmer3 | Microchip RN41 / RN42 | Classic only, no BLE. Fitted to units without an EEPROM |
| Shimmer3 | Microchip RN4678 | Dual-mode, classic + BLE |
| Shimmer3R | Infineon CYW20820 (Vela IF820 module) running EZ-Serial | Dual-mode, classic + BLE |

> Module detection and version parsing are in
> `Comms/shimmer_bt_uart.c:341-464`, which recognises RN41 v4.77, RN42 v4.77 and
> v6.15, and RN4678 v1.00.5 / v1.11.0 / v1.13.5 / v1.22.0 / v1.23.0 / v1.24.0.
> RN42 v6.30 is explicitly **not supported** and puts the device into its error
> state (`:378-383`). The version string is readable with
> `GET_BT_VERSION_STR_COMMAND` ([§7.2](#72-version-information)).

**Shimmer3R classic data path, by module firmware.** The IF820 runs one of two
classic-SPP data paths, chosen at boot from its firmware version:

| IF820 module firmware | Classic data path |
|---|---|
| below v1.4.17 (v1.4.12.12, v1.4.16.16) | Transparent UART-to-SPP bridge |
| v1.4.17.x (bench only, never fitted) | Non-transparent: one EZ-Serial `SPP_SEND` command per hand-off |
| v1.4.18.x and later | Transparent UART-to-SPP bridge |

The byte stream a host sees is the same on either path; the difference is
throughput. One reason v1.4.18.x is not on `SPP_SEND`: on those modules,
`SPP_SEND` holds back the last two frames of a burst until more data is sent.
Shimmer3R firmware does not use `SPP_SEND` on v1.4.18.x, so a host does not see
this.

**Module configuration after a module update.** Updating the IF820 over the
air keeps its stored configuration, in either direction. v1.4.18.18 changed two
defaults in it, so a module that changes version this way runs with the other
version's values:

| Update | Field | Value carried over | Effect |
|---|---|---|---|
| to v1.4.18.18 (from v1.4.16.16 or earlier) | SPP MTU | 0 | On the v1.4.18.18 public release and the earlier Infineon test builds: one byte per RFCOMM frame on classic, under 1 KB/s. None on the newest Infineon test build |
| to v1.4.18.18 (from v1.4.16.16 or earlier) | Configuration offset `0x04E`-`0x051` | `00000000` (v1.4.18.18 default `80808080`) | On the v1.4.18.18 public release and the earlier Infineon test builds: after any classic SPP connection, the module stops passing data from the sensor to a BLE connection until it restarts. Commands from the BLE host still arrive, so a BLE host sees a sensor that connects but never answers. None on the newest Infineon test build |
| back to v1.4.16.16 (from v1.4.18.18) | SPP MTU | non-zero (v1.4.18.18 default) | Classic about a third slower: about 82 KB/s instead of about 128 KB/s |

Shimmer3R firmware does not change these fields. Earlier firmware repaired
them at power-up on the module builds it recognised by boot banner. The repairs
were removed once Infineon's newest test build ran correctly with the
carried-over values. No Shimmer3R shipped with a v1.4.18.18 module, and the
shipped v1.4.16.16 modules keep their own defaults. A bench module updated from
v1.4.16.16 straight to an earlier v1.4.18.18 build is slow, with the BLE
failure above, until the fields are set by hand. The newest test build runs
correctly with the carried-over values but leaves them stored as they were.
So a module taken from v1.4.16.16 to it and back should keep v1.4.16.16's
values. That is read from its stored configuration, not measured.

> `shimmer3r-firmware` `Shimmer_Driver/CYW20820/CYW20820.c`: `BT_selectDataPath()`
> for the path. Shimmer3R firmware from early October to November 2026 carried
> the repairs (`btCfgRepairStep()`); earlier firmware has none and puts every
> v1.4.17+ module, v1.4.18.x included, on `SPP_SEND`. **Not in the pinned
> `shimmer3r-firmware` revision**: see
> [Still unverified](#still-unverified--not-found-in-code).

**Link role on classic connections.** When a host opens a classic connection,
the IF820 asks for the master role by default. The host then becomes slave in a
separate piconet for each sensor, and a host controller that allows only a few
piconets refuses further sensors. On an Intel AX201 the 4th connection was
refused with HCI status `0x09` (Connection Limit Exceeded). On module firmware
v1.4.17 and later, Shimmer3R firmware sets EZ-Serial's `SBTP` flags to `0x03`:
F=1 disables sniff mode, and F=2 asks the module to accept incoming classic
connections as slave. The host then stays master, and its controller can hold
more sensors: 6 instead of 3 on the AX201. Modules below v1.4.17 receive flags 0,
as before. Only module builds that implement F=2 change role; builds without it
(the v1.4.18.18 public release, for example) accept and store the bit but still
take the master role. The flags are written to module flash once, when they
differ from the stored value.

**Short-write latency.** Infineon's test builds of v1.4.18.18 hold a short write
from the sensor about 30 ms longer than v1.4.16.16 or the public release, to
fill a larger RFCOMM frame.
- **Replies:** every short reply to a host waits for it, 46-55 ms per command
  against about 6 ms on v1.4.16.16.
- **SD sync:** the centre's clock reaches each node that much late, so every
  node's offset comes out about 50 ms too large.

The newest test build adds `SBTP` F=4, which turns the hold off. On a Shimmer3R
it cost 17% of the classic data-rate test (154 against 128 KB/s, the same as
v1.4.16.16), and nothing on 1024 Hz streams (four sensors at once included) or
on BLE.

Shimmer3R firmware therefore sets it always, making the flags `0x07`. Like F=1
and F=2, it is stored in module flash when the stored value differs. Builds
without F=4 refuse the whole command when it is set: v1.4.16.16, the public
v1.4.18.18 release and the earlier test builds. So the firmware sends it again
without F=4 and stores `0x03` (`0x00` below v1.4.17). That also covers a module
taken back from the newest test build to an older image. The older image boots
with the stored `0x07` and works, and the firmware then stores that image's own
flags.

> `shimmer3r-firmware` `Shimmer_Driver/CYW20820/CYW20820.c`: the
> `STORE_BT_FLAGS` boot stage (`bt_set_parameters`), which also runs on a unit in
> SD sync mode, `BT_sbtpFlags()`, and the `EZS_IDX_RSP_BT_SET_PARAMETERS` handler
> for the resend. Firmware without that stage stores the flags in
> `START_BT_ADVERTISING`. Earlier Shimmer3R firmware sets the flags to 1 (sniff
> disable only) on v1.4.17+, and firmware before November 2026 never sets F=4.
> **Not in the pinned `shimmer3r-firmware` revision**: see
> [Still unverified](#still-unverified--not-found-in-code).

**Module status strings (Shimmer3).** The RN41/RN42/RN4678 modules can be
configured to announce link events in band — `%CONNECT,001BDC06A3D5%`,
`%DISCONN%`, `%REBOOT%` and so on — delimited by
`RN4678_STATUS_STRING_SEPARATOR`, the ASCII `%` character (0x25). These strings
arrive on the *same* UART as host command bytes, so the firmware's receive state
machine treats a leading `0x25` as the start of a status string and hands the
following bytes to `RN4678_parseStatusString` rather than to the command parser.

> `Comms/shimmer_bt_uart.c:537-542, 756-763`;
> `shimmer3-firmware` `Shimmer_Driver/RN4X/RN4X.h:201-240` for the separator and
> every status-string length.

`0x25` is `DEVICE_VERSION_RESPONSE` — a *response* opcode, never a command — so
no legitimate host command collides with it. It does, however, mean that on a
Shimmer3 with status strings enabled, a host that transmits arbitrary bytes while
trying to resynchronise can put the parser into status-string mode and stall it
until the expected number of bytes arrives. Up to v1.01.011 there is no receive
timeout to wait out (see [§2.3](#23-framing-guarantees-per-transport), point 4):
the parser leaves status-string mode only when it has the bytes the matched
prefix asks for, or drops the string when it would grow past the longest one the
module sends (`BT_STAT_STR_LEN_LARGEST`). Reconnecting does not reset it on an
RN4678 classic link, whose connect is announced only by a status string on this
same path ([§8.1](#81-what-a-connect-and-a-disconnect-reset)). Later firmware
drops a status string that gains no byte for about 0.2 s, so a host that pauses
that long is read from a clean state again.

**A lost byte can leave the parser out of step with the module (Shimmer3).**
A status string that loses a byte (to a UART overrun while the device is busy
logging, for one) is not recognised. The parser asks for bytes that belong to
the next string, so a string's closing `%` can be read in command position,
where it opens a status string the module never sent. That string takes the
start of the module's next real one. The real one's remaining letters are parsed
as commands, and its own closing `%` opens the next phantom. Each connection's
strings end the same way, so the module's `%RFCOMM_OPEN%` is never recognised
again and the host's bytes go into the phantom strings. The device stays silent
across reconnects and docking until it is reset: firmware up to v1.01.011 has no
way out of this. On the bench, a single byte lost from `%RFCOMM_CLOSE%` was
enough.

Later firmware recovers in two ways:
- **Re-sync.** No status string has a `%` among its first seven characters
  except the one it opens with. So a `%` found there marks where the string
  really starts, and `RN4678_parseStatusString` restarts the string at it.
- **Stale strings are dropped.** A string the module has stopped sending is
  dropped within about 0.2 s ([§2.3](#23-framing-guarantees-per-transport),
  point 4).

A string damaged in this way still costs the connection it was announcing. If
`%RFCOMM_OPEN%` itself loses a byte, that connection is not seen and its replies
are not sent, but the next connection is. The commands the host sends on it are
still carried out ([§8.4](#84-timeouts-and-error-recovery)).

**Why bytes are lost while sensing (Shimmer3).** The receive DMA is armed for one
block at a time, and CTS holds the module off only once the DMA's interrupt
runs. Until then the module keeps sending, so the second byte after a block
overruns the first in `UCA1RXBUF`. The interrupt must start within about 6 µs at
the RN4678 V1.23's 1 Mbps, and about 18 µs at the V1.00.5's 460800. While the
device samples, three interrupts run long enough to make it late:
- the sample timer's, the highest-priority maskable interrupt, which runs for
  tens of microseconds;
- the ADC completion's, served before the receive on the shared DMA vector;
- the I2C interrupt's, which polls in place for a START or STOP to go out. A
  one-byte read's START goes out with its address byte, and a board whose
  sensors are read with a one-byte status check each sample (the ICM-20948's
  magnetometer) does one every sample.

On the bench, logging at 512 Hz, 7 (V1.23) and 4 (V1.00.5) of 46 connections
lost their `%RFCOMM_OPEN%` this way. With the first two interrupts held off
(below), every overrun that remained came straight after the I2C interrupt.

Later firmware does two things about it:
- **It holds the module off with CTS while those interrupts run**
  (`BT_rxIsrHold` in `Shimmer_Driver/RN4X/RN4X.h`; for the I2C interrupt, only
  while it polls, `I2C_waitSentRxHeld` in `Shimmer_Driver/5xx_HAL/hal_I2C.c`). A
  string that arrives then waits instead of losing bytes. This applies on an
  RN4678 once the module is set up.
- **It no longer reads a `%RFCOMM_CLOSE%` that lost its `_` as an open.**
  `%RFCOMMCLOSE%` is as long as `%RFCOMM_OPEN%` and ends in `%` where that does.
  Firmware up to v1.01.011 tested only that `%`, so it took the string for an
  open and marked itself connected to a host that had gone. It now matches the
  whole `_OPEN%`, and takes `%RFCOMMCLOSE%` as the close it is.

**Status strings during a configuration write (Shimmer3).** The module sends a
status string whenever its link changes, not only in reply to the host. The
RN4678 sends `%CONN_PARAM,xxxx,xxxx,xxxx%` (27 bytes) each time the central
changes the BLE connection parameters, which Windows and Android do several
times in the first seconds of a link. Each `SET_INFOMEM_COMMAND` erases and
rewrites flash on the MSP430, which holds the CPU for about 125-156 ms with
interrupts off. The firmware now deasserts the radio's CTS for that time, so the
module holds such a string until the write is done and it arrives whole.

Firmware up to and including v1.01.006 did not. A status string that arrived in
the write lost its middle bytes to UART overruns, and only its two `%`
delimiters reached the parser. The parser then took the header and first byte of
the *next* host command as the rest of the string, and ran that command's
remaining payload as commands. The host sees an ACK, because the payload ACKs
itself, but the write did not happen and the device answers nothing until
enough bytes have arrived to finish whatever the payload left half-received. On
the bench, three `SET_INFOMEM_COMMAND`s sent back to back straight after a BLE
connect failed this way about 70% of the time with an RN4678. **A host talking
to such firmware over BLE should let the connection parameters settle, about
8 s after connecting, before its first configuration write, and read the
configuration back afterwards.** Classic links do not send
`%CONN_PARAM%`, but any status string that lands in a write has the same effect.

> `shimmer3-firmware` `Shimmer_Driver/5xx_HAL/hal_InfoMem.c`
> (`InfoMem_write`, `InfoMem_erase`) and `Shimmer_Driver/RN4X/RN4X.c`
> (`BT_rxPause`, `BT_rxResume`), after the pinned revision.

### 2.2 BLE

BLE is available on both generations, gated on the fitted module and on an EEPROM
bit — not on the platform. Shimmer3 units with an RN4678 and Shimmer3R units with
a CYW20820 both support it; Shimmer3 units with an RN41/RN42, and any unit
without an EEPROM, are classic-only.

> `ShimBt_startCommon`, `Comms/shimmer_bt_uart.c:161-175`, which enables
> classic-only for sync mode or for a unit without an EEPROM and otherwise takes
> both enables from `ShimEeprom_isBtClassicEnabled()` /
> `ShimEeprom_isBleEnabled()`. The re-check on a configuration change is
> `ShimConfig_checkBtModeFromConfig`
> (`Configuration/shimmer_config.c:637-668`), keyed on
> `ShimBrd_doesDeviceSupportBle()`.

**A Shimmer3R can't be connected to until about 8 s after power-on.** After a
power-on or a reset the firmware starts BLE advertising, and makes the classic
side discoverable and connectable, only 3.5 to 3.6 s after the Bluetooth
module's boot message. On the bench a unit became connectable 7.7 to 8.3 s after
power-on, about 2.4 s after the firmware had finished booting, so the idle blue
blink is already running by then. What a host needs to allow for:

- **Keep trying.** A host that reconnects after a reset should go on for at
  least 15 s.
- **Ignore an advert at about 4 s.** The module advertises by itself for a moment
  while it starts, until the firmware's set-up stops it. A connection attempt
  made on that advert completes only once advertising starts for good, if the
  host waits that long.

The delay avoids a fault inside the IF820. About 3.0 s after its boot message
the module stops serving a BLE link that is already up, and the link times out.
With a stream started as soon as the link was up, 9 of 10 power-ons lost it, all
within 20 ms of the same moment after the boot message (v1.4.16.16). A link made
after that moment is not affected.

If the module stops answering or restarts while advertising starts, the unit
restarts itself to set the module up again. It does so at most twice in a row,
and not during a recording.

**Firmware without the delay can be connected to about 3.5 s sooner, before that
moment.** With such firmware, wait until about 8 s after power-on before
connecting over BLE, or expect to lose the first link and connect again.

> `shimmer3r-firmware` `Shimmer_Driver/CYW20820/CYW20820.c`:
> `BT_ADV_START_DELAY_TICKS`, `BT_advStartTick()` and
> `BT_serviceDeferredAdvStart()`. **Not in the pinned
> `shimmer3r-firmware` revision**: see
> [Still unverified](#still-unverified--not-found-in-code).

The BLE link is a **cable-replacement service provided by the Bluetooth module
itself**, not by the firmware. The module terminates GATT and presents the
reassembled byte stream to the MCU over the same UART that carries classic
traffic; no firmware source here references a GATT service, characteristic
or UUID. The consequence for a host is that the byte-level protocol is
*identical* on BLE — but the packetisation is not.

On a Shimmer3R the service is the IF820's CYSPP serial service. The UUIDs are
the module's, not this firmware's; the HIL rig (`Test/hil/rig/ble.py`) uses
them, as the web SDK does:

| Role | UUID | Properties |
|---|---|---|
| CYSPP service | `65333333-a115-11e2-9e9a-0800200ca100` | |
| Data, acknowledged | `65333333-a115-11e2-9e9a-0800200ca101` | write; indicate |
| Data, unacknowledged | `65333333-a115-11e2-9e9a-0800200ca102` | write without response; notify |
| RX flow control | `65333333-a115-11e2-9e9a-0800200ca103` | indicate |

A host takes data as notifications on the unacknowledged characteristic,
which carry far more than indications do, and subscribing to RX flow tells
the module the host honours its flow control. On the bench (19 Oct 2026,
Windows 11 on an Intel AX201, module builds v1.4.16.16 and v1.4.18.18) the
link came up at ATT MTU 517, with 514 bytes per write without response;
another host may negotiate less.

On a Shimmer3 with an RN4678 the service is Microchip's transparent UART,
advertised as `S3BLE-` and the last four digits of the MAC, under the classic
MAC. The HIL rig uses it (`fleet.ble_throughput`):

| Role | UUID | Properties |
|---|---|---|
| Transparent UART service | `49535343-fe7d-4ae5-8fa9-9fafd205e455` | |
| TX, module to host | `49535343-1e4d-4bd9-ba61-23c647249616` | notify (also indicate, read, write) |
| RX, host to module | `49535343-8841-43f4-a8d4-ecbe34729bb3` | write without response; write |

On the bench (19 Oct 2026, RN4678 v1.23, Windows 11) it negotiated ATT MTU
160, 157 bytes per write, which matches the firmware's `BLE_MTU_SIZE` 157.

**MTU and fragmentation.** A BLE notification carries at most one ATT MTU worth
of payload, so any response longer than that is split across notifications. The
Shimmer3 firmware's own working figure is `BLE_MTU_SIZE` 157
(`shimmer3-firmware` `Shimmer_Driver/RN4X/RN4X.h:242`). A host must therefore
**reassemble across notifications** and must not assume that one notification is
one protocol message. Conversely, it must not assume the opposite either: the
module is free to coalesce, and a single notification may contain the tail of one
message and the head of the next.

Because the transmit ring is much deeper on Shimmer3R (32768 bytes versus 256)
than a single hand-off to the UART (300 bytes, `BT_TX_MAX_DMA_CHUNK`), a
Shimmer3R response can be produced faster than the link drains it — which is the
situation the SD file transfer's 256-byte reserve exists to protect.

The Shimmer3R ring is that deep (it was 4096) for stream + log. An SD
write can hold the main loop for ~0.3–0.5 s, and when it returns the sample
ring releases the backlog at once: about 9 KB at 1024 Hz with 30-byte packets.
A sensor-data packet the ring cannot take is dropped and counted in
`btTxSensorDataDropped`; the stream shows it as a gap. A host therefore sees a
stall as delayed packets rather than missing ones — up to ~0.65 s late at
1024 Hz on the bench — as long as the link keeps up on average.

The 300-byte hand-off is set by the Bluetooth module, not by the ring. In
non-transparent SPP mode each hand-off is sent as one EZ-Serial `SPP_SEND`
command, and IF820 module firmware v1.4.18.18 rejects every `SPP_SEND` carrying
more than 300 data bytes (bench-tested: 300 accepted, 301 rejected with
`EVT_SYSTEM_ERROR 0x0209`), which stops all data. A host never sees the hand-off
size directly, since frames are reassembled from the byte stream either way, but
it bounds throughput on that path to roughly 64–75 KB/s. Only v1.4.17.x modules
use that path now (see [§2.1](#21-classic-bluetooth-spp)); on the transparent
bridge the hand-off is a plain UART transfer.

> `Comms/shimmer_bt_uart.h:25-58` @ `9559a34`, not the revision pinned at the top.
> The 300-byte limit is bench-measured; see
> [Still unverified](#still-unverified--not-found-in-code).

**Reserved first bytes on Shimmer3R.** The CYW20820's UART receive path is
demultiplexed in firmware between EZ-Serial module traffic and Shimmer command
traffic, keyed on the first byte. The EZ-Serial binary start-of-frame values are
routed to the module's parser and never reach the command parser:

| Byte | EZ-Serial meaning |
|---|---|
| `0x80` | `EZS_BINARY_TYPE_EVENT` |
| `0xC0` | `EZS_BINARY_TYPE_CMDRSP` |
| `0xD0` | `EZS_BINARY_TYPE_CMDRSP \| EZS_COMMAND_SCOPE_FLASH` |

> `shimmer3r-firmware` `Shimmer_Driver/CYW20820/hal_CYW20820.c:271-276`;
> the constants at `Shimmer_Driver/CYW20820/EZ-Serial/ezsapi.h:119-124`.

**No command opcode may take any of those three values**, which is why
`SD_LIST_DIR_COMMAND` was assigned `0xCC` rather than the `0xC0` its response
number would suggest — see the note in
[§7.13](#713-sd-file-transfer-shimmer3r). `0x80` is `MYID_RESPONSE`, a response
opcode, so it never appears as a first byte from a host. The demultiplexer is
bypassed whenever the parser is mid-command (`ShimBt_isWaitingForArgs()`), so
these values are unrestricted **inside** an argument payload.

**A module frame is never split between the two parsers.** The module signals
data mode on its CYSPP pin, and the firmware routes received bytes to the
command parser only while that pin says data mode *and* no EZ-Serial frame is
part-received. A frame that starts in command mode is finished by the module's
parser, even if the pin drops partway through it. A host therefore receives
nothing on connect until it sends a command.

> Firmware without this rule can send a host an **unsolicited ACK or NACK about
> 0.1 s after it opens the classic port with DTR/RTS raised**, the default for
> pyserial and most serial software. Seen with IF820 v1.4.16.16, not with
> v1.4.18.18. The module entered data mode while its `bt_connected` event was
> still arriving, and the rest of that frame, which is the host's own
> Bluetooth address, went to the command parser and ran as whatever command it
> spelled. On one bench host it ran `SET_GYRO_SAMPLING_RATE_COMMAND` and
> changed the stored configuration. A host that sees a byte it did not ask for
> straight after connecting should not take it as the reply to its first
> command. Opening the port with DTR/RTS low avoids it.
>
> `shimmer3r-firmware` `Shimmer_Driver/CYW20820/hal_CYW20820.c`,
> `btUartDmaRxCpltCallback()`, the `getEzsPacketLength() == 0U` guard. Not yet
> in a pinned revision; see
> [Still unverified](#still-unverified--not-found-in-code).

### 2.3 Framing guarantees per transport

**There is no framing.** No length prefix, no delimiter, no escape, no
start-of-frame byte. The receiver is a state machine that reads one command byte,
looks up how many argument bytes that opcode takes, and waits for exactly that
many.

> `ShimBt_dmaConversionDone`, `Comms/shimmer_bt_uart.c:222-808`. The fixed
> argument counts are the `switch (data)` at `:597-779`; the variable-length
> cases are handled by the `waitingForArgs` block at `:468-591`.

The implications are worth stating plainly, because they drive most of a host
implementation's error handling.

1. **Both sides must agree on every argument count.** An opcode the host thinks
   takes two arguments and the firmware thinks takes three leaves the parser
   consuming the next command byte as an argument, and every subsequent byte is
   misinterpreted. The argument counts in [§4](#4-opcode-table) are extracted
   from that switch and are the authority.
2. **An unknown command byte is silently discarded.** The `default:` case
   (`Comms/shimmer_bt_uart.c:776-778`) re-arms for the next command byte and
   returns. There is no NACK, no error and no way for a host to tell that a
   command was not understood. **Hosts must gate optional features on
   `GET_FW_VERSION_COMMAND`, never on probing.**
3. **Responses are not self-delimiting either.** A host must frame the *response*
   stream by knowing each response opcode's payload length — which is why this
   document gives an exact length or an exact formula for every one, and why an
   unexpected extra byte from the device is not a harmless anomaly but a
   permanent loss of synchronisation (see the
   `GET_MPU9150_MAG_SENS_ADJ_VALS_COMMAND` warning in
   [§5](#5-status-acknack-and-in-stream-responses)).
4. **There is no receive timeout, and no resynchronisation marker.** No byte
   the host can send forces a reset, and silence does not either: a parser left
   mid-command waits for the rest of that command's bytes however long they
   take. `BT_RX_COMMS_TIMEOUT_TICKS` (328 ticks of a 32768 Hz clock, 10 ms,
   `Comms/shimmer_bt_uart.h:255-256`) is defined but nothing uses it, in this
   library or in either platform firmware. A host that suspects
   desynchronisation should disconnect and reconnect, which resets the parser
   ([§8.1](#81-what-a-connect-and-a-disconnect-reset)), then re-establish state
   with `TEST_CONNECTION_COMMAND` or `GET_FW_VERSION_COMMAND`. On Shimmer3
   firmware up to v1.01.006 a reconnect resets the parser's state but not the
   count of bytes it is still waiting for, so the first bytes of the new
   connection are still taken as the old command's arguments. There the only
   way back is to send `GET_DEVICE_VERSION_COMMAND` (0x3F) one byte at a time
   until a response arrives - up to 131 bytes, the longest command's arguments
   (`SET_INFOMEM_COMMAND` with a 128-byte payload) - knowing that the stuck
   command then runs with those bytes as its arguments.

   One exception on Shimmer3, after v1.01.011: a module status string left
   open is dropped. Ten times a second the blink timer looks for a status
   string that has gained no byte since the last look. The module sends each
   string back to back, so it never leaves one like that
   (`ShimBt_rxDropStaleStatusString`, `Comms/shimmer_bt_stale_str.h`). The
   module is held off with CTS for a final look, then the receive is re-armed
   for one byte. A host's command arguments are never dropped this way, since
   they come over the air and can pause.
5. **`DUMMY_COMMAND` (0xB5) is the only completely inert byte.** It is consumed
   with no response and no side effect ([§7.12](#712-control-and-test)), which
   makes it the safe choice for padding. It is not a resynchronisation marker —
   if the parser is mid-command it will be consumed as an argument like any other
   byte.

A connect resets the parser, and a disconnect the firmware sees resets several
session settings; see [§8.1](#81-what-a-connect-and-a-disconnect-reset).

### 2.4 Baud rates

The `BT_BAUD_RATE` enumeration is stored in the configuration image at InfoMem 30
(`NV_BT_COMMS_BAUD_RATE`) and describes the **MCU-to-module UART**, not anything
the host can observe. Over Bluetooth the host never sees a baud rate at all;
over a wired dock link the dock's own rate applies.

| Value | Baud | Supported by |
|---|---|---|
| `0` | 115200 | all |
| `1` | 1200 | RN42 only |
| `2` | 2400 | all |
| `3` | 4800 | all |
| `4` | 9600 | all |
| `5` | 19200 | all |
| `6` | 38400 | all |
| `7` | 57600 | all |
| `8` | 230400 | RN42 only |
| `9` | 460800 | RN42 only |
| `10` | 921600 | RN42 only |
| `11` | 1000000 | RN4678 v1.23 only — v1.13.5 and v1.22 have known problems |
| `12` | 2000000 | CYW20820 only |
| `0xFF` | `BAUD_INVALID` | sentinel; triggers the default below |

> `Comms/shimmer_bt_uart.h:307-324`. The enumeration order is fixed because the
> value is persisted to EEPROM.

**Defaults.** On Shimmer3 the default is chosen at run time by
`getDefaultBaudForBtVersion()`: `BAUD_115200` while in SD sync mode — higher
rates lose module status-string bytes when logging and syncing at once — and
otherwise 1000000 if the fitted module supports it, else 460800.

> `shimmer3-firmware` `Shimmer_Driver/RN4X/RN4X.c:2430-2444`. At boot, Shimmer3
> overwrites the stored byte with the rate it is actually using whenever the two
> differ (`shimmer3-firmware` `main.c:370-377`). The `0xFF` test in
> `ShimConfig_setDefaultConfig` (`Configuration/shimmer_config.c:206-209`) never
> fires, because that function zeroes the configuration image first.

On Shimmer3R the default is `12` (2 Mbaud), and the link rate is negotiated at
boot rather than read from configuration: the firmware tries `BAUD_TO_USE`
(2000000, or 115200 on an SR48-6.0 board) and, on repeated initialisation
failure, walks a fallback ladder of 115200 → 460800 → 2000000 → 500000.

> `shimmer3r-firmware` `Core/Src/main.c:643-730, 842-845`;
> `Shimmer_Driver/CYW20820/CYW20820.h:31,56-58`.

Shimmer3 additionally overrides a stored `BAUD_1200` to `BAUD_2400` when the
fitted module is an RN4678, which does not support 1200
(`ShimBt_setBtBaudRateToUse`, `Comms/shimmer_bt_uart.c:3072-3090`).

⚠️ **`SET_BT_COMMS_BAUD_RATE` (0x6A) no longer changes anything, and now
NACKs.** Firmware before the command-handler fixes ACKed it, telling the host a
baud change had taken effect when nothing had; treat the NACK as "not
supported", not as a transport fault. The original handler body is commented out behind
`//TODO changing BAUD rate is not going to be supported`, leaving only
`sendNack = 1;` and `break;` (`Comms/shimmer_bt_uart.c:1405-1425`). Observed
behaviour:

- the command returns a NACK (a normal ACK on earlier firmware, which could
  not be told from success);
- `storedConfig->btCommsBaudRate` is not updated, so an immediately following
  `GET_BT_COMMS_BAUD_RATE` (0x6C) returns the **old** value
  (`:2221-2226`) — a read-after-write check does detect it;
- it is nonetheless listed in `ShimBt_isCmdBlockedWhileSensing` (`:3044`), so it
  is NACKed while sensing despite doing nothing.

The stored byte at InfoMem 30 is still read at startup and is still reachable
through `SET_INFOMEM_COMMAND`, so the configuration field is live even though the
dedicated command is not. The web SDK omits all three baud opcodes, which is the
right call; the Java driver names them `SET_BAUD_RATE_COMMAND` /
`BAUD_RATE_RESPONSE` / `GET_BAUD_RATE_COMMAND`
([§4.5](#45-deprecated--no-op)).

## 3. Message structure

### 3.1 Command frame

```
[opcode] [fixed args ...] [in-band length] [payload ...]
```

An opcode takes a fixed number of argument bytes, and a small number of opcodes
follow those with a variable payload whose length is one of the argument bytes.
There are exactly two shapes:

| Shape | Length byte | Opcodes |
|---|---|---|
| Length is the **first** argument | `args[0]` | `SET_INFOMEM_COMMAND` 0x8C, `SET_CALIB_DUMP_COMMAND` 0x98, `SET_DAUGHTER_CARD_MEM_COMMAND` 0x67, `SET_DAUGHTER_CARD_ID_COMMAND` 0x64, `SET_CENTER_COMMAND` 0x76, `SET_SHIMMERNAME_COMMAND` 0x79, `SET_EXPID_COMMAND` 0x7C, `SET_CONFIGTIME_COMMAND` 0x85 |
| Length is the **third** argument | `args[2]` | `SET_EXG_REGS_COMMAND` 0x61 |

> `Comms/shimmer_bt_uart.c:470-514`. The `SET_EXG_REGS_COMMAND` special case is
> the `if (gAction == SET_EXG_REGS_COMMAND) waitingForArgsLength = args[2];`
> at `:477-480`.

The Shimmer3R SD file-transfer commands are a third shape — the path length is
the **last** fixed argument byte, whichever position that is — described in
[§7.13](#713-sd-file-transfer-shimmer3r).

**`MAX_COMMAND_ARG_SIZE` is 131** (`Comms/shimmer_bt_uart.h:44-45`), sized for
the largest command in the set: a 128-byte daughter-card memory write plus its
three fixed argument bytes.

> **An oversized payload is NACKed, not truncated.** If a host-supplied length
> byte would overrun `args[]`, the copy is clamped to what fits and a
> `argsPayloadTruncated` flag is raised; `ShimBt_processCmd` then rejects the
> command outright rather than dispatching it. The in-band length byte is
> deliberately left at the host's original value, because rewriting it to the
> clamped length would turn a malformed oversized request into an **accepted
> partial write** of configuration, calibration or EEPROM.
> `Comms/shimmer_bt_uart.c:607-639` (the clamp, with its reasoning) and
> `:920-923` (the rejection).
>
> **The whole oversized payload is still consumed before the NACK.** Only the
> part that fits is received into the buffer; the rest follows in pieces of at
> most `MAX_COMMAND_ARG_SIZE` bytes and is dropped, so the byte after the
> payload is parsed as the next command on both platforms
> (`ShimBt_armArgsPayload`, `Comms/shimmer_bt_uart.c:239-263`). Earlier Shimmer3
> firmware armed its receive DMA for the full declared length, more than the
> 131-byte receive buffer holds.
>
> The command is processed once, when the last byte of its payload is in, and
> that one run sends the NACK. More generally, `ShimBt_processCmd` does nothing
> while the command in `gAction` is still receiving its arguments or payload,
> drop included: a processing run still pending from an earlier command would
> otherwise handle the new one early, with stale argument bytes, or NACK it and
> clear the flag its own run needs. The new command's own run follows when its
> last byte arrives. A host that sends a command before the previous one is
> answered still loses the previous one, as it always has: the parser keeps one
> command at a time.
>
> **A zero payload length is dispatched like any other.** For the
> length/offset group (`SET_INFOMEM`, `SET_CALIB_DUMP`, `SET_DAUGHTER_CARD_MEM`,
> `SET_EXG_REGS`) a length byte of 0 means no payload follows, and the command
> is processed straight after its three fixed bytes, as the name/expId and
> daughter-card-ID groups already were. Each handler then answers as it does
> for any other length it is given:
>
> - `SET_DAUGHTER_CARD_MEM` refuses a zero-length write with a `NACK`.
> - `SET_CALIB_DUMP` `NACK`s a zero-length start, which is shorter than the
>   2-byte length header, and a zero-length chunk with no transfer open. A
>   zero-length chunk inside an open transfer adds nothing and is `ACK`ed.
> - `SET_INFOMEM` and `SET_EXG_REGS` write nothing and `ACK`.
>
> Earlier firmware
> armed a zero-byte receive here and never dispatched the command: no response
> at all, and the host's next bytes were taken as this command's payload.

### 3.2 Response frame and ACK

```
[ACK] [rspOpcode] [payload ...] [crc ...]      success
[NACK] [crc ...]                               refusal
```

- `ACK_COMMAND_PROCESSED` is `0xFF`; `NACK_COMMAND_PROCESSED` is `0xFE`.
- The acknowledgement byte is written **first**, before the response payload, and
  the whole frame is handed to the transmit path in one call — a host will never
  see an ACK and its response separated by an unrelated command reply.
- A NACK **replaces the entire frame**. There is no response opcode and no
  payload, so a NACK is one byte (plus any CRC).

> `ShimBt_sendRsp`, `Comms/shimmer_bt_uart.c:1834-1845` (prologue) and
> `:2409-2414` (the override that collapses a frame to a single NACK when a
> response case discovers the request cannot be served on the fitted hardware).
> The single hand-off is the `ShimBt_writeToTxBufAndSend` call at `:2422`.

**`INSTREAM_CMD_RESPONSE` (0x8A) wrapping.** Responses that the firmware may also
need to emit *while data packets are flowing* are wrapped in an extra `0x8A`
byte, so that a host parsing a stream can recognise "this is a command response,
not a data packet" from the first byte after the ACK. The wrapped responses are:

| Command | Framing |
|---|---|
| `GET_STATUS_COMMAND` 0x72 | `[ACK][0x8A][0x71][status…]` |
| `GET_VBATT_COMMAND` 0x95 | `[ACK][0x8A][0x94][adc u16][chargerStatus]` |
| `GET_DIR_COMMAND` 0x89 | `[ACK][0x8A][0x88][len][name…]` |
| unsolicited status push | `[ACK?][0x8A][0x71][status…]` |
| `SD_FILE_DATA_RESPONSE` 0xC5 | `[0x8A][0xC5]…` — **no ACK** |
| `SD_FILE_STATUS_RESPONSE` 0xC6 | `[0x8A][0xC6]…` — **no ACK** |
| `EVENT_RECORD_RESPONSE` 0xBB | `[0x8A][0xBB][0x10][record][crc16]` — **no ACK**, only to a host that opted in ([§7.15](#715-event-channel)) |

Note that `DATA_PACKET` is `0x00` and every response opcode is non-zero, so the
first byte after an ACK already distinguishes the two; the `0x8A` wrapper exists
so that the *nested* opcode can be reused between the solicited and unsolicited
forms.

The leading ACK on an **unsolicited** status push is controlled by
`SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE` (0xA3) and is on by default; solicited
responses always carry it. See
[§5](#5-status-acknack-and-in-stream-responses).

### 3.3 CRC modes

`SET_CRC_COMMAND` (0x8B) selects one of three modes for the rest of the session:

| `COMMS_CRC_MODE` | Value | Bytes appended |
|---|---|---|
| `CRC_OFF` | 0 | none |
| `CRC_1BYTE_ENABLED` | 1 | 1 — the CRC's low byte |
| `CRC_2BYTES_ENABLED` | 2 | 2 — low byte then high byte |

> `CRC/shimmer_crc.h:12-18`; `ShimBt_setCrcMode` at
> `Comms/shimmer_bt_uart.c:2447-2457`, which falls back to `CRC_OFF` for any
> value of 3 or more rather than rejecting it.

**The mode resets to off at boot and on every disconnect the firmware sees —
not on connect.** `ShimBt_btCommsProtocolInit` sets `CRC_OFF` at startup
(`:116`), and the disconnect branch of `ShimBt_handleBtRfCommStateChange` sets it
again (`:2618`). The connect branch (`:2556-2599`) calls only
`ShimBt_resetBtRxVariablesOnConnect` (`:2558`), which clears the receive parser
and leaves the CRC alone (`:203-209`).

So a new link starts with the CRC off only if the firmware saw the last one go
down, or has rebooted since. A host can reconnect over a link the firmware never
saw drop ([§8.1](#81-what-a-connect-and-a-disconnect-reset)). The device then
still has the previous session's mode, and its first replies carry that mode's
CRC bytes. A host therefore cannot count on the mode being off when it connects.
That is why a reset to off is allowed before the version reads, while any other
mode waits until the version is known ([§8.2](#82-recommended-session-sequence)).
There is no way to make the setting sticky.

> No tagged release resets the mode on connect. That was checked at every
> LogAndStream release tag in both platform repositories, and at the
> shared-module revision each one pins. `LogAndStream_Shimmer3R_v1.00.049` reads
> as above (`:108`, `:2349` @ `f39be8c`, the revision it pins), and so did
> Shimmer3R before the shared module existed (`btCommsProtocolInit` and
> `HandleBtRfCommStateChange`, `shimmer3r-firmware`
> `S3R_Production/Shimmer_Driver/Bluetooth/shimmer_bt_comms.c:1068, 2543` @
> `LogAndStream_Shimmer3R_v1.00.010`). Some older releases reset it less, and
> some reset it more:
>
> - The legacy unprefixed `LogAndStream` releases, up to `LogAndStream_v0.11.0`,
>   cleared it only at boot (`crcChecksum = 0` in `Init()`, `shimmer3-firmware`
>   `LogAndStream/main.c:581` @ `LogAndStream_v0.11.0`). On those releases it
>   outlived even a disconnect the firmware saw. The disconnect reset is present
>   by `LogAndStream_Shimmer3_v0.15.000` (`LogAndStream/main.c:2218` at that
>   tag).
> - Shimmer3R releases up to `LogAndStream_Shimmer3R_v1.00.010` also turned it
>   off whenever streaming or sensing stopped, without telling the host
>   (`S4Sens_checkStartStreamingConditions` and `S4Sens_stopSensing`,
>   `shimmer3r-firmware` `S3R_Production/S4_App/s4_sensing.c:199, 206, 354` @ that
>   tag). `v1.00.011` removed it.

**What the CRC covers.** When enabled it is appended to:

- every command response and NACK assembled by `ShimBt_sendRsp` (`:2416-2421`);
- every unsolicited in-stream status push (`:2537-2541`);
- every streaming data packet (see
  [SHIMMER3_STREAMING_DATA_FORMAT.md §2](SHIMMER3_STREAMING_DATA_FORMAT.md#2-packet-layout-and-timestamp)).

It is **not** applied to data-rate test packets, and the SD file-transfer data
and status frames and the event channel's record frames carry their own
unconditional CRC-16 instead — see [§7.12](#712-control-and-test),
[§7.13](#713-sd-file-transfer-shimmer3r) and [§7.15](#715-event-channel).

**Algorithm.** A CRC-16 seeded with `CRC_INIT` = `0xB0CA`, computed over the
whole frame before the CRC bytes, with **an odd-length payload padded by one
trailing `0x00` byte**. The padding is not transmitted; it exists because the
implementation is the MSP430's hardware CRC unit, which is fed 16 bits at a
time.

The most readable statement of the algorithm is the host reference:

> `Extras/python_scripts/Shimmer_common/shimmer_crc.py` — `crc_byte()` is the
> per-byte step, `calc_crc()` seeds with `CRC_INIT` and appends the `0x00` pad
> when `length % 2 == 1`. The firmware side is
> `calculateCrcAndInsert` / `checkCrc` in `CRC/shimmer_crc.c`, over the
> platform's `platform_crcData()`; the MSP430 implementation and its odd-length
> special case are in `shimmer3-firmware`
> `Shimmer_Driver/5xx_HAL/hal_CRC.c:12-36`.

`CRC_MAX_SUPPORTED_BYTES` (3) is a validation sentinel and **must not** be sent
as a mode.

### 3.4 Size limits and paging

| Limit | Shimmer3 | Shimmer3R | Constant |
|---|---|---|---|
| Maximum response frame | **133** bytes | **1024** bytes | `RESPONSE_PACKET_SIZE` |
| Maximum command arguments | 131 | 131 | `MAX_COMMAND_ARG_SIZE` |
| Bluetooth transmit ring | 256 bytes | 32768 bytes | `BT_TX_BUF_SIZE` |
| Single UART hand-off | 256 bytes | 300 bytes | `BT_TX_MAX_DMA_CHUNK` |

> `log_and_stream_definitions.h:28-32`; `Comms/shimmer_bt_uart.h:25-45`, except
> the Shimmer3R hand-off, which is 1024 there: the 300 is
> `Comms/shimmer_bt_uart.h:25-58` @ `9559a34` ([§2.2](#22-ble)). The response
> buffer is declared as `RESPONSE_PACKET_SIZE + 2` to leave room for two CRC
> bytes (`Comms/shimmer_bt_uart.c:1825`).

**Every bulk read and write is capped at 128 bytes per command**, independently of
the response-frame limit, so that a single page fits inside Shimmer3's 133-byte
budget:

| Region | Total size | Per-command cap | Commands |
|---|---|---|---|
| Configuration (InfoMem) | 384 modelled, 512 addressable | 128 | `0x8E` / `0x8C` |
| Calibration RAM | 1024 | 128 | `0x9A` / `0x98` |
| Daughter-card memory | 2032 | 128 | `0x69` / `0x67` |
| Daughter-card identity page | 16 | 16 | `0x66` / `0x64` |

A host therefore **pages**. To read the whole configuration image it issues three
requests at offsets 0, 128 and 256, each for 128 bytes, and concatenates the
payloads — which is exactly what the Python reference does
(`Extras/python_scripts/Shimmer_common/shimmer_comms_bluetooth.py:318-338`).
The addressable window is 512 bytes even though only 384 are modelled, so offsets
384-511 are legal but describe nothing.

Paging a *write* is not symmetric with paging a read, because the firmware runs
its whole-image correction pass after each chunk and, for the calibration dump,
accumulates chunks towards a declared total. Both are covered in
[§7.5](#75-infomem) and
[§7.6](#76-calibration-dump-and-per-sensor-calibration); the short version is
**write ascending offsets, start at offset 0, and read back**.

Shimmer3R's much larger response budget is what makes the SD file transfer
possible, and its one-shot responses are nonetheless kept under about 250 bytes
so the same wire format could later be served within Shimmer3's 133-byte limit
(`Comms/shimmer_sd_file_transfer.c:30-35`;
`Comms/shimmer_sd_file_transfer.h:94-98`).

## 4. Opcode table

_The tables in this section are generated mechanically from the firmware header,
the firmware command parser and response assembler, and the two host
implementations. Do not hand-edit them._

The **Notes** column carries comparison flags, all of which are statements about
*named constants* rather than about behaviour:

| Flag | Meaning |
|---|---|
| `FW_ONLY` | No constant with this byte value exists in the Java driver. The driver may still handle the byte inline — this flags a missing *name*, not necessarily missing support. |
| `JAVA_ONLY` | The Java driver defines a constant for this byte value but the firmware header does not. Almost all are Shimmer2r-era or BtStream/SDLog-era opcodes; see [Appendix B](#appendix-b-java-only-and-legacy-opcodes). |
| `SDK_MISSING` | The TypeScript web SDK has no entry for this opcode. |
| `LEN_MISMATCH` | The Java registry's expected response payload length disagrees with the length the firmware assembles. |
| `no LogAndStream handler` | No code compiled for either platform references the opcode; the number is reserved only. |

> **Response payload lengths.** The column counts the bytes the firmware writes
> after the response opcode. Three commands write a byte inside a loop or in
> mutually exclusive branches, which a static count of the source cannot
> resolve; their lengths are curated from the firmware with a citation each
> (`GET_VBATT` 0x95, `GET_MPU9150_MAG_SENS_ADJ_VALS` 0x5D and
> `GET_PRESSURE_CALIBRATION_COEFFICIENTS` 0xA7) and the generator flags any
> further case with that shape rather than reporting a number for it.


### 4.1 Core

| Opcode | FW name | Kind | Args | Response opcode | Response payload length | Gen | Blocked while sensing | Java name (if different) | SDK name (if different) | Notes |
|---|---|---|---|---|---|---|---|---|---|---|
| `0x00` | `DATA_PACKET` | DATA | 0 |  |  | both |  |  |  |  |
| `0x01` | `INQUIRY_COMMAND` | GET | 0 | `INQUIRY_RESPONSE` | S3: 8 + numberOfChannels<br>S3R: 11 + numberOfChannels | both |  |  |  |  |
| `0x02` | `INQUIRY_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x03` | `GET_SAMPLING_RATE_COMMAND` | GET | 0 | `SAMPLING_RATE_RESPONSE` | 2 | both |  |  |  |  |
| `0x04` | `SAMPLING_RATE_RESPONSE` | RSP |  |  |  | both |  |  |  | SDK payload len 2 |
| `0x05` | `SET_SAMPLING_RATE_COMMAND` | SET | 2 |  |  | both | yes |  |  |  |
| `0x06` | `TOGGLE_LED_COMMAND` | CTRL | 0 |  |  | both |  |  |  |  |
| `0x07` | `START_STREAMING_COMMAND` | CTRL | 0 |  |  | both |  |  |  |  |
| `0x08` | `SET_SENSORS_COMMAND` | SET | 3 |  |  | both | yes |  |  |  |
| `0x09` | `SET_WR_ACCEL_RANGE_COMMAND` | SET | 1 |  |  | both | yes | `SET_ACCEL_SENSITIVITY_COMMAND` |  | Java also:  |
| `0x0A` | `WR_ACCEL_RANGE_RESPONSE` | RSP |  |  |  | both |  | `ACCEL_SENSITIVITY_RESPONSE` |  | Java also:  |
| `0x0B` | `GET_WR_ACCEL_RANGE_COMMAND` | GET | 0 | `WR_ACCEL_RANGE_RESPONSE` | 1 | both |  | `GET_ACCEL_SENSITIVITY_COMMAND` |  | Java also:  |
| `0x0E` | `SET_CONFIG_SETUP_BYTES_COMMAND` | SET | 4 |  |  | both | yes | `SET_CONFIG_BYTE0_COMMAND` |  |  |
| `0x0F` | `CONFIG_SETUP_BYTES_RESPONSE` | RSP |  |  |  | both |  | `CONFIG_BYTE0_RESPONSE` |  |  |
| `0x10` | `GET_CONFIG_SETUP_BYTES_COMMAND` | GET | 0 | `CONFIG_SETUP_BYTES_RESPONSE` | 4 | both |  | `GET_CONFIG_BYTE0_COMMAND` |  |  |
| `0x20` | `STOP_STREAMING_COMMAND` | CTRL | 0 |  |  | both |  |  |  |  |
| `0x21` | `SET_GSR_RANGE_COMMAND` | SET | 1 |  |  | both | yes |  |  |  |
| `0x22` | `GSR_RANGE_RESPONSE` | RSP |  |  |  | both |  |  |  | SDK payload len 1 |
| `0x23` | `GET_GSR_RANGE_COMMAND` | GET | 0 | `GSR_RANGE_RESPONSE` | 1 | both |  |  |  |  |
| `0x25` | `DEVICE_VERSION_RESPONSE` | RSP |  |  |  | both |  | `GET_SHIMMER_VERSION_RESPONSE` |  | SDK payload len 1 |
| `0x2E` | `GET_FW_VERSION_COMMAND` | GET | 0 | `FW_VERSION_RESPONSE` | 6 | both |  |  |  |  |
| `0x2F` | `FW_VERSION_RESPONSE` | RSP |  |  |  | both |  |  |  | SDK payload len 6 |
| `0x30` | `SET_CHARGE_STATUS_LED_COMMAND` | SET | 1 |  |  | both |  | `SET_BLINK_LED` |  |  |
| `0x31` | `CHARGE_STATUS_LED_RESPONSE` | RSP |  |  |  | both |  | `BLINK_LED_RESPONSE` |  |  |
| `0x32` | `GET_CHARGE_STATUS_LED_COMMAND` | GET | 0 | `CHARGE_STATUS_LED_RESPONSE` | 1 | both |  | `GET_BLINK_LED` |  |  |
| `0x35` | `BUFFER_SIZE_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x36` | `GET_BUFFER_SIZE_COMMAND` | GET | 0 | `BUFFER_SIZE_RESPONSE` | 1 | both |  |  |  |  |
| `0x37` | `SET_MAG_GAIN_COMMAND` | SET | 1 |  |  | both | yes |  |  |  |
| `0x38` | `MAG_GAIN_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x39` | `GET_MAG_GAIN_COMMAND` | GET | 0 | `MAG_GAIN_RESPONSE` | 1 | both |  |  |  |  |
| `0x3A` | `SET_MAG_SAMPLING_RATE_COMMAND` | SET | 1 |  |  | both | yes |  |  |  |
| `0x3B` | `MAG_SAMPLING_RATE_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x3C` | `GET_MAG_SAMPLING_RATE_COMMAND` | GET | 0 | `MAG_SAMPLING_RATE_RESPONSE` | 1 | both |  |  |  |  |
| `0x3D` | `UNIQUE_SERIAL_RESPONSE` | RSP |  |  |  | both |  |  |  | FW_ONLY |
| `0x3E` | `GET_UNIQUE_SERIAL_COMMAND` | GET | 0 | `UNIQUE_SERIAL_RESPONSE` | S3: 8<br>S3R: 12 | both |  |  |  | FW_ONLY |
| `0x3F` | `GET_DEVICE_VERSION_COMMAND` | GET | 0 | `DEVICE_VERSION_RESPONSE` | 1 | both |  | `GET_SHIMMER_VERSION_COMMAND_NEW` |  |  |
| `0x40` | `SET_WR_ACCEL_SAMPLING_RATE_COMMAND` | SET | 1 |  |  | both | yes | `SET_ACCEL_SAMPLING_RATE_COMMAND` |  | Java also:  |
| `0x41` | `WR_ACCEL_SAMPLING_RATE_RESPONSE` | RSP |  |  |  | both |  | `ACCEL_SAMPLING_RATE_RESPONSE` |  | Java also:  |
| `0x42` | `GET_WR_ACCEL_SAMPLING_RATE_COMMAND` | GET | 0 | `WR_ACCEL_SAMPLING_RATE_RESPONSE` | 1 | both |  | `GET_ACCEL_SAMPLING_RATE_COMMAND` |  | Java also:  |
| `0x43` | `SET_WR_ACCEL_LPMODE_COMMAND` | SET | 1 |  |  | both | yes | `SET_LSM303DLHC_ACCEL_LPMODE_COMMAND` |  | Java also:  |
| `0x44` | `WR_ACCEL_LPMODE_RESPONSE` | RSP |  |  |  | both |  | `LSM303DLHC_ACCEL_LPMODE_RESPONSE` |  | Java also:  |
| `0x45` | `GET_WR_ACCEL_LPMODE_COMMAND` | GET | 0 | `WR_ACCEL_LPMODE_RESPONSE` | 1 | both |  | `GET_LSM303DLHC_ACCEL_LPMODE_COMMAND` |  | Java also:  |
| `0x46` | `SET_WR_ACCEL_HRMODE_COMMAND` | SET | 1 |  |  | both | yes | `SET_LSM303DLHC_ACCEL_HRMODE_COMMAND` |  | Java also:  |
| `0x47` | `WR_ACCEL_HRMODE_RESPONSE` | RSP |  |  |  | both |  | `LSM303DLHC_ACCEL_HRMODE_RESPONSE` |  | Java also:  |
| `0x48` | `GET_WR_ACCEL_HRMODE_COMMAND` | GET | 0 | `WR_ACCEL_HRMODE_RESPONSE` | 1 | both |  | `GET_LSM303DLHC_ACCEL_HRMODE_COMMAND` |  | Java also:  |
| `0x49` | `SET_GYRO_RANGE_COMMAND` | SET | 1 |  |  | both | yes | `SET_LSM6DSV_GYRO_RANGE_COMMAND` |  | Java also: SET_MPU9150_GYRO_RANGE_COMMAND |
| `0x4A` | `GYRO_RANGE_RESPONSE` | RSP |  |  |  | both |  | `LSM6DSV_GYRO_RANGE_RESPONSE` |  | Java also: MPU9150_GYRO_RANGE_RESPONSE |
| `0x4B` | `GET_GYRO_RANGE_COMMAND` | GET | 0 | `GYRO_RANGE_RESPONSE` | 1 | both |  | `GET_LSM6DSV_GYRO_RANGE_COMMAND` |  | Java also: GET_MPU9150_GYRO_RANGE_COMMAND |
| `0x4C` | `SET_GYRO_SAMPLING_RATE_COMMAND` | SET | 1 |  |  | both | yes | `SET_LSM6DSV_SAMPLING_RATE_COMMAND` |  | Java also: SET_MPU9150_SAMPLING_RATE_COMMAND |
| `0x4D` | `GYRO_SAMPLING_RATE_RESPONSE` | RSP |  |  |  | both |  | `LSM6DSV_SAMPLING_RATE_RESPONSE` |  | Java also: MPU9150_SAMPLING_RATE_RESPONSE |
| `0x4E` | `GET_GYRO_SAMPLING_RATE_COMMAND` | GET | 0 | `GYRO_SAMPLING_RATE_RESPONSE` | 1 | both |  | `GET_LSM6DSV_SAMPLING_RATE_COMMAND` |  | Java also: GET_MPU9150_SAMPLING_RATE_COMMAND |
| `0x4F` | `SET_ALT_ACCEL_RANGE_COMMAND` | SET | 1 |  |  | both | yes |  |  |  |
| `0x50` | `ALT_ACCEL_RANGE_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x51` | `GET_ALT_ACCEL_RANGE_COMMAND` | GET | 0 | `ALT_ACCEL_RANGE_RESPONSE` | 1 | both |  |  |  |  |
| `0x52` | `SET_PRESSURE_OVERSAMPLING_RATIO_COMMAND` | SET | 1 |  |  | both | yes | `SET_BMP180_PRES_RESOLUTION_COMMAND` |  | Java also:  |
| `0x53` | `PRESSURE_OVERSAMPLING_RATIO_RESPONSE` | RSP |  |  |  | both |  | `BMP180_PRES_RESOLUTION_RESPONSE` |  | Java also:  |
| `0x54` | `GET_PRESSURE_OVERSAMPLING_RATIO_COMMAND` | GET | 0 | `PRESSURE_OVERSAMPLING_RATIO_RESPONSE` | 1 | both |  | `GET_BMP180_PRES_RESOLUTION_COMMAND` |  | Java also:  |
| `0x5A` | `RESET_TO_DEFAULT_CONFIGURATION_COMMAND` | CTRL | 0 |  |  | both | yes |  |  |  |
| `0x5E` | `SET_INTERNAL_EXP_POWER_ENABLE_COMMAND` | SET | 1 |  |  | both | yes |  |  |  |
| `0x5F` | `INTERNAL_EXP_POWER_ENABLE_RESPONSE` | RSP |  |  |  | both |  |  |  | SDK payload len 1 |
| `0x60` | `GET_INTERNAL_EXP_POWER_ENABLE_COMMAND` | GET | 0 | `INTERNAL_EXP_POWER_ENABLE_RESPONSE` | 1 | both |  |  |  |  |
| `0x61` | `SET_EXG_REGS_COMMAND` | SET | 3 + [args[2]] bytes |  |  | both | yes |  |  |  |
| `0x62` | `EXG_REGS_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x63` | `GET_EXG_REGS_COMMAND` | GET | 3 | `EXG_REGS_RESPONSE` | 1 + exgLength | both |  |  |  |  |
| `0x64` | `SET_DAUGHTER_CARD_ID_COMMAND` | SET | 2 + [args[0]] bytes |  |  | both | yes |  |  | FW_ONLY |
| `0x65` | `DAUGHTER_CARD_ID_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x66` | `GET_DAUGHTER_CARD_ID_COMMAND` | GET | 2 | `DAUGHTER_CARD_ID_RESPONSE` | 1 + dcMemLength | both |  |  |  |  |
| `0x67` | `SET_DAUGHTER_CARD_MEM_COMMAND` | SET | 3 + [args[0]] bytes |  |  | both | yes |  |  | FW_ONLY |
| `0x68` | `DAUGHTER_CARD_MEM_RESPONSE` | RSP |  |  |  | both |  |  |  | FW_ONLY |
| `0x69` | `GET_DAUGHTER_CARD_MEM_COMMAND` | GET | 3 | `DAUGHTER_CARD_MEM_RESPONSE` | 1 + dcMemLength | both |  |  |  | FW_ONLY |
| `0x6D` | `SET_DERIVED_CHANNEL_BYTES` | SET | 8 |  |  | both | yes |  |  |  |
| `0x6E` | `DERIVED_CHANNEL_BYTES_RESPONSE` | RSP |  |  |  | both |  |  |  | Java registry expects 3 payload bytes, FW emits 8 (S3); LEN_MISMATCH |
| `0x6F` | `GET_DERIVED_CHANNEL_BYTES` | GET | 0 | `DERIVED_CHANNEL_BYTES_RESPONSE` | 8 | both |  |  |  |  |
| `0x8A` | `INSTREAM_CMD_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x8B` | `SET_CRC_COMMAND` | SET | 1 |  |  | both |  |  |  |  |
| `0x8C` | `SET_INFOMEM_COMMAND` | SET | 3 + [args[0]] bytes |  |  | both | yes |  |  |  |
| `0x8D` | `INFOMEM_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x8E` | `GET_INFOMEM_COMMAND` | GET | 3 | `INFOMEM_RESPONSE` | 1 + infomemLength | both |  |  |  |  |
| `0x94` | `VBATT_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x95` | `GET_VBATT_COMMAND` | GET | 0 | `INSTREAM_CMD_RESPONSE` | 4 | both |  |  |  |  |
| `0x96` | `TEST_CONNECTION_COMMAND` | CTRL | 0 |  |  | both |  |  |  |  |
| `0xA1` | `GET_BT_VERSION_STR_COMMAND` | GET | 0 | `BT_VERSION_STR_RESPONSE` | 1 + btVerStrLen | both |  | `GET_BT_FW_VERSION_STR_COMMAND` |  |  |
| `0xA2` | `BT_VERSION_STR_RESPONSE` | RSP |  |  |  | both |  | `BT_FW_VERSION_STR_RESPONSE` |  |  |
| `0xA3` | `SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE` | SET | 1 |  |  | both |  |  |  | FW_ONLY |
| `0xA4` | `SET_DATA_RATE_TEST` | SET | 1 |  | 0 | both | yes |  |  | FW_ONLY |
| `0xA5` | `DATA_RATE_TEST_RESPONSE` | RSP |  |  |  | both |  |  |  | FW_ONLY |
| `0xA8` | `SET_FACTORY_TEST` | SET | 1 |  |  | both | yes | `SET_TEST` |  |  |
| `0xAC` | `SET_ALT_ACCEL_SAMPLING_RATE_COMMAND` | SET | 1 |  |  | both | yes |  |  |  |
| `0xAD` | `ALT_ACCEL_SAMPLING_RATE_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0xAE` | `GET_ALT_ACCEL_SAMPLING_RATE_COMMAND` | GET | 0 | `ALT_ACCEL_SAMPLING_RATE_RESPONSE` | 1 | both |  |  |  |  |
| `0xB2` | `SET_ALT_MAG_SAMPLING_RATE_COMMAND` | SET | 1 |  |  | both | yes |  |  |  |
| `0xB3` | `ALT_MAG_SAMPLING_RATE_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0xB4` | `GET_ALT_MAG_SAMPLING_RATE_COMMAND` | GET | 0 | `ALT_MAG_SAMPLING_RATE_RESPONSE` | 1 | both |  |  |  |  |
| `0xB5` | `DUMMY_COMMAND` | CTRL | 0 |  |  | both |  |  |  | FW_ONLY |
| `0xB6` | `RESET_BT_ERROR_COUNTS` | CTRL | 0 |  |  | both |  |  |  | FW_ONLY |
| `0xB7` | `SET_FEATURE` | SET | 2 |  |  | both |  |  |  |  |
| `0xB9` | `GET_EVENT_CHANNEL_STATUS_COMMAND` | GET | 0 | `EVENT_CHANNEL_STATUS_RESPONSE` | 9 | both |  |  |  | FW_ONLY |
| `0xBA` | `EVENT_CHANNEL_STATUS_RESPONSE` | RSP |  |  |  | both |  |  |  | FW_ONLY |
| `0xBB` | `EVENT_RECORD_RESPONSE` | RSP |  |  |  | both |  |  |  | FW_ONLY |
| `0xBC` | `GET_AUDIO_STATUS_COMMAND` | GET | 0 | `AUDIO_STATUS_RESPONSE` | 32 | S3R |  |  |  | FW_ONLY |
| `0xBD` | `AUDIO_STATUS_RESPONSE` | RSP |  |  |  | S3R |  |  |  | FW_ONLY |
| `0xCD` | `GET_BT_TX_COUNTERS_COMMAND` | GET | 0 | `BT_TX_COUNTERS_RESPONSE` | 36 | both |  |  |  | FW_ONLY |
| `0xCE` | `BT_TX_COUNTERS_RESPONSE` | RSP |  |  |  | both |  |  |  | FW_ONLY |
| `0xFE` | `NACK_COMMAND_PROCESSED` | ACK | 0 |  |  | both |  |  |  | FW_ONLY |
| `0xFF` | `ACK_COMMAND_PROCESSED` | ACK | 1 |  |  | both |  |  |  | permitted while SD syncing |

### 4.2 SD / trial configuration

| Opcode | FW name | Kind | Args | Response opcode | Response payload length | Gen | Blocked while sensing | Java name (if different) | SDK name (if different) | Notes |
|---|---|---|---|---|---|---|---|---|---|---|
| `0x70` | `START_SDBT_COMMAND` | CTRL | 0 |  |  | both |  |  |  |  |
| `0x71` | `STATUS_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x72` | `GET_STATUS_COMMAND` | GET | 0 | `INSTREAM_CMD_RESPONSE` | 1 + ShimBt_assembleStatusBytes() | both |  |  |  |  |
| `0x73` | `SET_TRIAL_CONFIG_COMMAND` | SET | 3 |  |  | both | yes |  |  |  |
| `0x74` | `TRIAL_CONFIG_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x75` | `GET_TRIAL_CONFIG_COMMAND` | GET | 0 | `TRIAL_CONFIG_RESPONSE` | 3 | both |  |  |  |  |
| `0x76` | `SET_CENTER_COMMAND` | SET | 1 + [args[0]] bytes |  |  | both | yes |  |  |  |
| `0x77` | `CENTER_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x78` | `GET_CENTER_COMMAND` | GET | 0 | `CENTER_RESPONSE` | 1 | both |  |  |  |  |
| `0x79` | `SET_SHIMMERNAME_COMMAND` | SET | 1 + [args[0]] bytes |  |  | both | yes |  |  |  |
| `0x7A` | `SHIMMERNAME_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x7B` | `GET_SHIMMERNAME_COMMAND` | GET | 0 | `SHIMMERNAME_RESPONSE` | 1 + shimmer_name_len | both |  |  |  |  |
| `0x7C` | `SET_EXPID_COMMAND` | SET | 1 + [args[0]] bytes |  |  | both | yes |  |  |  |
| `0x7D` | `EXPID_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x7E` | `GET_EXPID_COMMAND` | GET | 0 | `EXPID_RESPONSE` | 1 + exp_id_name_len | both |  |  |  |  |
| `0x7F` | `SET_MYID_COMMAND` | SET | 1 |  |  | both | yes |  |  |  |
| `0x80` | `MYID_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x81` | `GET_MYID_COMMAND` | GET | 0 | `MYID_RESPONSE` | 1 | both |  |  |  |  |
| `0x82` | `SET_NSHIMMER_COMMAND` | SET | 1 |  |  | both | yes |  |  |  |
| `0x83` | `NSHIMMER_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x84` | `GET_NSHIMMER_COMMAND` | GET | 0 | `NSHIMMER_RESPONSE` | 1 | both |  |  |  |  |
| `0x85` | `SET_CONFIGTIME_COMMAND` | SET | 1 + [args[0]] bytes |  |  | both | yes |  |  |  |
| `0x86` | `CONFIGTIME_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x87` | `GET_CONFIGTIME_COMMAND` | GET | 0 | `CONFIGTIME_RESPONSE` | 1 + cfgtime_name_len | both |  |  |  |  |
| `0x88` | `DIR_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x89` | `GET_DIR_COMMAND` | GET | 0 | `INSTREAM_CMD_RESPONSE` | 2 + dir_len | both |  |  |  |  |
| `0x8F` | `SET_RWC_COMMAND` | SET | 8 |  |  | both |  |  |  |  |
| `0x90` | `RWC_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x91` | `GET_RWC_COMMAND` | GET | 0 | `RWC_RESPONSE` | 8 | both |  |  |  |  |
| `0x92` | `START_LOGGING_COMMAND` | CTRL | 0 |  |  | both |  | `START_LOGGING_ONLY_COMMAND` |  |  |
| `0x93` | `STOP_LOGGING_COMMAND` | CTRL | 0 |  |  | both |  | `STOP_LOGGING_ONLY_COMMAND` |  |  |
| `0x97` | `STOP_SDBT_COMMAND` | CTRL | 0 |  |  | both |  |  |  |  |
| `0x9C` | `UPD_SDLOG_CFG_COMMAND` | CTRL | 0 |  |  | both | yes |  |  | FW aliases: SET_I2C_BATT_STATUS_FREQ_COMMAND, UPD_SDLOG_CFG_COMMAND |
| `0xE0` | `SET_SD_SYNC_COMMAND` | SET | SYNC_PACKET_PAYLOAD_SIZE + BT_SD_SYNC_CRC_MODE |  |  | both |  | `ROUTINE_COMMUNICATION` |  | permitted while SD syncing |
| `0xE1` | `SD_SYNC_RESPONSE` | RSP |  |  |  | both |  |  |  | FW_ONLY |

### 4.3 Calibration

| Opcode | FW name | Kind | Args | Response opcode | Response payload length | Gen | Blocked while sensing | Java name (if different) | SDK name (if different) | Notes |
|---|---|---|---|---|---|---|---|---|---|---|
| `0x11` | `SET_LN_ACCEL_CALIBRATION_COMMAND` | SET | SC_DATA_LEN_STD_IMU_CALIB |  |  | both | yes | `SET_ACCEL_CALIBRATION_COMMAND` |  | Java also:  |
| `0x12` | `LN_ACCEL_CALIBRATION_RESPONSE` | RSP |  |  |  | both |  | `ACCEL_CALIBRATION_RESPONSE` |  | Java also:  |
| `0x13` | `GET_LN_ACCEL_CALIBRATION_COMMAND` | GET | 0 | `(dynamic: ShimBt_getExpectedRspForGetCmd())` | ShimBt_replySingleSensorCalibCmd() | both |  | `GET_ACCEL_CALIBRATION_COMMAND` |  | Java also:  |
| `0x14` | `SET_GYRO_CALIBRATION_COMMAND` | SET | SC_DATA_LEN_STD_IMU_CALIB |  |  | both | yes |  |  |  |
| `0x15` | `GYRO_CALIBRATION_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x16` | `GET_GYRO_CALIBRATION_COMMAND` | GET | 0 | `(dynamic: ShimBt_getExpectedRspForGetCmd())` | ShimBt_replySingleSensorCalibCmd() | both |  |  |  |  |
| `0x17` | `SET_MAG_CALIBRATION_COMMAND` | SET | SC_DATA_LEN_STD_IMU_CALIB |  |  | both | yes |  |  |  |
| `0x18` | `MAG_CALIBRATION_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x19` | `GET_MAG_CALIBRATION_COMMAND` | GET | 0 | `(dynamic: ShimBt_getExpectedRspForGetCmd())` | ShimBt_replySingleSensorCalibCmd() | both |  |  |  |  |
| `0x1A` | `SET_WR_ACCEL_CALIBRATION_COMMAND` | SET | SC_DATA_LEN_STD_IMU_CALIB |  |  | both | yes | `SET_LSM303DLHC_ACCEL_CALIBRATION_COMMAND` |  | Java also:  |
| `0x1B` | `WR_ACCEL_CALIBRATION_RESPONSE` | RSP |  |  |  | both |  | `LSM303DLHC_ACCEL_CALIBRATION_RESPONSE` |  | Java also:  |
| `0x1C` | `GET_WR_ACCEL_CALIBRATION_COMMAND` | GET | 0 | `(dynamic: ShimBt_getExpectedRspForGetCmd())` | ShimBt_replySingleSensorCalibCmd() | both |  | `GET_LSM303DLHC_ACCEL_CALIBRATION_COMMAND` |  | Java also:  |
| `0x2C` | `GET_ALL_CALIBRATION_COMMAND` | GET | 0 | `ALL_CALIBRATION_RESPONSE` | S3: ShimBt_replySingleSensorCalibCmd() + ShimBt_replySingleSensorCalibCmd() + ShimBt_replySingleSensorCalibCmd() + ShimBt_replySingleSensorCalibCmd()<br>S3R: ShimBt_replySingleSensorCalibCmd() + ShimBt_replySingleSensorCalibCmd() + ShimBt_replySingleSensorCalibCmd() + ShimBt_replySingleSensorCalibCmd() + ShimBt_replySingleSensorCalibCmd() + ShimBt_replySingleSensorCalibCmd() | both |  |  |  |  |
| `0x2D` | `ALL_CALIBRATION_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0x58` | `BMP180_CALIBRATION_COEFFICIENTS_RESPONSE` | RSP |  |  |  | S3 |  |  |  |  |
| `0x59` | `GET_BMP180_CALIBRATION_COEFFICIENTS_COMMAND` | GET | 0 | `S3 only: BMP180_CALIBRATION_COEFFICIENTS_RESPONSE` | S3: BMP180_CALIB_DATA_SIZE<br>S3R: 0 (NACK on unsupported hardware) | both |  |  |  |  |
| `0x5B` | `RESET_CALIBRATION_VALUE_COMMAND` | CTRL | 0 |  |  | both | yes |  |  |  |
| `0x5C` | `MPU9150_MAG_SENS_ADJ_VALS_RESPONSE` | RSP |  |  |  | S3 |  |  |  |  |
| `0x5D` | `GET_MPU9150_MAG_SENS_ADJ_VALS_COMMAND` | GET | 0 | `S3: MPU9150_MAG_SENS_ADJ_VALS_RESPONSE<br>S3R: ACK_COMMAND_PROCESSED` | S3: 3<br>S3R: 0 | both |  |  |  |  |
| `0x98` | `SET_CALIB_DUMP_COMMAND` | SET | 3 + [args[0]] bytes |  |  | both | yes |  |  |  |
| `0x99` | `RSP_CALIB_DUMP_COMMAND` | RSP |  |  |  | both |  |  |  |  |
| `0x9A` | `GET_CALIB_DUMP_COMMAND` | GET | 3 | `RSP_CALIB_DUMP_COMMAND` | 3 + calibRamLength | both |  |  |  |  |
| `0x9B` | `UPD_CALIB_DUMP_COMMAND` | CTRL | 0 |  |  | both | yes |  |  |  |
| `0x9F` | `BMP280_CALIBRATION_COEFFICIENTS_RESPONSE` | RSP |  |  |  | S3 |  |  |  |  |
| `0xA0` | `GET_BMP280_CALIBRATION_COEFFICIENTS_COMMAND` | GET | 0 | `S3 only: BMP280_CALIBRATION_COEFFICIENTS_RESPONSE` | S3: BMP280_CALIB_DATA_SIZE<br>S3R: 0 (NACK on unsupported hardware) | both |  |  |  |  |
| `0xA6` | `PRESSURE_CALIBRATION_COEFFICIENTS_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0xA7` | `GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND` | GET | 0 | `PRESSURE_CALIBRATION_COEFFICIENTS_RESPONSE` | 2 + n | both |  |  |  |  |
| `0xA9` | `SET_ALT_ACCEL_CALIBRATION_COMMAND` | SET | SC_DATA_LEN_STD_IMU_CALIB |  |  | both | yes |  |  |  |
| `0xAA` | `ALT_ACCEL_CALIBRATION_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0xAB` | `GET_ALT_ACCEL_CALIBRATION_COMMAND` | GET | 0 | `(dynamic: ShimBt_getExpectedRspForGetCmd())` | ShimBt_replySingleSensorCalibCmd() | both |  |  |  |  |
| `0xAF` | `SET_ALT_MAG_CALIBRATION_COMMAND` | SET | SC_DATA_LEN_STD_IMU_CALIB |  |  | both | yes |  |  |  |
| `0xB0` | `ALT_MAG_CALIBRATION_RESPONSE` | RSP |  |  |  | both |  |  |  |  |
| `0xB1` | `GET_ALT_MAG_CALIBRATION_COMMAND` | GET | 0 | `(dynamic: ShimBt_getExpectedRspForGetCmd())` | ShimBt_replySingleSensorCalibCmd() | both |  |  |  |  |

### 4.4 Shimmer3R-served extensions

| Opcode | FW name | Kind | Args | Response opcode | Response payload length | Gen | Blocked while sensing | Java name (if different) | SDK name (if different) | Notes |
|---|---|---|---|---|---|---|---|---|---|---|
| `0xC1` | `SD_LIST_DIR_RESPONSE` | RSP |  |  |  | S3R |  |  |  | FW_ONLY |
| `0xC2` | `SD_FILE_STAT_COMMAND` | CTRL | 1 + path |  | ShimSdFileTransfer_buildStatRsp() | S3R |  |  |  | FW_ONLY |
| `0xC3` | `SD_FILE_STAT_RESPONSE` | RSP |  |  |  | S3R |  |  |  | FW_ONLY |
| `0xC4` | `SD_FILE_READ_COMMAND` | CTRL | 11 + path |  |  | S3R |  |  |  | FW_ONLY |
| `0xC5` | `SD_FILE_DATA_RESPONSE` | RSP |  |  |  | S3R |  |  |  | FW_ONLY |
| `0xC6` | `SD_FILE_STATUS_RESPONSE` | RSP |  |  |  | S3R |  |  |  | FW_ONLY |
| `0xC7` | `SD_TRANSFER_ABORT_COMMAND` | CTRL | 0 |  |  | S3R |  |  |  | FW_ONLY |
| `0xC8` | `SD_FREE_SPACE_COMMAND` | CTRL | 0 |  | ShimSdFileTransfer_buildFreeSpaceRsp() | S3R |  |  |  | FW_ONLY |
| `0xC9` | `SD_FREE_SPACE_RESPONSE` | RSP |  |  |  | S3R |  |  |  | FW_ONLY |
| `0xCA` | `SD_DELETE_COMMAND` | CTRL | 1 + path |  | ShimSdFileTransfer_buildDeleteRsp() | S3R |  |  |  | FW_ONLY |
| `0xCB` | `SD_DELETE_RESPONSE` | RSP |  |  |  | S3R |  |  |  | FW_ONLY |
| `0xCC` | `SD_LIST_DIR_COMMAND` | CTRL | 4 + path |  | ShimSdFileTransfer_buildListDirRsp() | S3R |  |  |  | FW_ONLY |

### 4.5 Deprecated / no-op

| Opcode | FW name | Kind | Args | Response opcode | Response payload length | Gen | Blocked while sensing | Java name (if different) | SDK name (if different) | Notes |
|---|---|---|---|---|---|---|---|---|---|---|
| `0x24` | `DEPRECATED_GET_DEVICE_VERSION_COMMAND` | CTRL | 0 | `DEVICE_VERSION_RESPONSE` | 1 | both |  | `GET_SHIMMER_VERSION_COMMAND` |  | SDK_MISSING |
| `0x6A` | `SET_BT_COMMS_BAUD_RATE` | SET | 1 |  |  | both | yes | `SET_BAUD_RATE_COMMAND` |  | SDK_MISSING |
| `0x6B` | `BT_COMMS_BAUD_RATE_RESPONSE` | RSP |  |  |  | both |  | `BAUD_RATE_RESPONSE` |  | SDK_MISSING |
| `0x6C` | `GET_BT_COMMS_BAUD_RATE` | GET | 0 | `BT_COMMS_BAUD_RATE_RESPONSE` | 1 | both |  | `GET_BAUD_RATE_COMMAND` |  | SDK_MISSING |

### 4.6 Not served by LogAndStream

| Opcode | FW name | Kind | Args | Response opcode | Response payload length | Gen | Blocked while sensing | Java name (if different) | SDK name (if different) | Notes |
|---|---|---|---|---|---|---|---|---|---|---|
| `0x0C` | — |  |  |  |  | — |  | `SET_5V_REGULATOR_COMMAND` |  | JAVA_ONLY |
| `0x0D` | — |  |  |  |  | — |  | `SET_PMUX_COMMAND` |  | JAVA_ONLY |
| `0x26` | — |  |  |  |  | — |  | `SET_EMG_CALIBRATION_COMMAND` |  | JAVA_ONLY |
| `0x27` | — |  |  |  |  | — |  | `EMG_CALIBRATION_RESPONSE` |  | JAVA_ONLY |
| `0x28` | — |  |  |  |  | — |  | `GET_EMG_CALIBRATION_COMMAND` |  | JAVA_ONLY |
| `0x29` | — |  |  |  |  | — |  | `SET_ECG_CALIBRATION_COMMAND` |  | JAVA_ONLY |
| `0x2A` | — |  |  |  |  | — |  | `ECG_CALIBRATION_RESPONSE` |  | JAVA_ONLY |
| `0x2B` | — |  |  |  |  | — |  | `GET_ECG_CALIBRATION_COMMAND` |  | JAVA_ONLY |
| `0x33` | — |  |  |  |  | — |  | `SET_GYRO_TEMP_VREF_COMMAND` |  | JAVA_ONLY |
| `0x34` | — |  |  |  |  | — |  | `SET_BUFFER_SIZE_COMMAND` |  | JAVA_ONLY |
| `0x55` | — |  |  |  |  | — |  | `SET_BMP180_PRES_CALIBRATION_COMMAND` |  | JAVA_ONLY |
| `0x56` | — |  |  |  |  | — |  | `BMP180_PRES_CALIBRATION_RESPONSE` |  | JAVA_ONLY |
| `0x57` | — |  |  |  |  | — |  | `GET_BMP180_PRES_CALIBRATION_COMMAND` |  | JAVA_ONLY |
| `0x9D` | `RSP_I2C_BATT_STATUS_COMMAND` | RSP |  |  |  | S4 only |  |  |  | no LogAndStream handler; FW_ONLY, SDK_MISSING |
| `0x9E` | `GET_I2C_BATT_STATUS_COMMAND` | GET |  |  |  | S4 only |  |  |  | no LogAndStream handler; FW_ONLY, SDK_MISSING |

### 4.7 Firmware update (Shimmer3R)

Added by hand with DEV-1178, not by the generator. Built only for Shimmer3R
with a boot-stage layout (`FWU_LAYOUT`), and in development. **Args** counts
every byte after the opcode, the command's own CRC-16 included: these are the
only commands that carry one, and every one has a fixed length. Not blocked
while sensing by the parser: the update session refuses start, data and end
itself, with result 2. See [§7.16](#716-firmware-update-shimmer3r).

| Opcode | FW name | Kind | Args | Response opcode | Response payload length | Gen | Blocked while sensing | Java name (if different) | SDK name (if different) | Notes |
|---|---|---|---|---|---|---|---|---|---|---|
| `0xE2` | `FWU_GET_CAPABILITY_COMMAND` | GET | 2 | `FWU_CAPABILITY_RESPONSE` | 12 | S3R |  |  |  | FW_ONLY, SDK_MISSING |
| `0xE3` | `FWU_START_COMMAND` | SET | 15 | `FWU_STATUS_RESPONSE` | 13 | S3R |  |  |  | FW_ONLY, SDK_MISSING |
| `0xE4` | `FWU_DATA_COMMAND` | SET | 55 | `FWU_STATUS_RESPONSE` | 13 | S3R |  |  |  | FW_ONLY, SDK_MISSING |
| `0xE5` | `FWU_END_COMMAND` | CTRL | 2 | `FWU_STATUS_RESPONSE` | 13 | S3R |  |  |  | FW_ONLY, SDK_MISSING |
| `0xE6` | `FWU_ABORT_COMMAND` | CTRL | 2 | `FWU_STATUS_RESPONSE` | 13 | S3R |  |  |  | FW_ONLY, SDK_MISSING |
| `0xE8` | `FWU_GET_STATUS_COMMAND` | GET | 2 | `FWU_STATUS_RESPONSE` | 13 | S3R |  |  |  | FW_ONLY, SDK_MISSING |
| `0xEC` | `FWU_CAPABILITY_RESPONSE` | RSP |  |  |  | S3R |  |  |  | FW_ONLY, SDK_MISSING |
| `0xED` | `FWU_STATUS_RESPONSE` | RSP |  |  |  | S3R |  |  |  | FW_ONLY, SDK_MISSING |

`0xE7`, `0xE9`-`0xEB` and `0xEE`-`0xEF` are reserved for the firmware update.

## 5. Status, ACK/NACK and in-stream responses

### 5.1 ACK and NACK

| Byte | Constant | Meaning |
|---|---|---|
| `0xFF` | `ACK_COMMAND_PROCESSED` | The command was staged, dispatched and executed |
| `0xFE` | `NACK_COMMAND_PROCESSED` | The command was refused |

`ACK` means "I ran this", not "this had the effect you wanted". Almost every
out-of-range argument in this protocol is silently clamped and then ACKed, so a
host that needs to know the resulting value must read it back. The exceptions —
the handful of commands that genuinely NACK — are listed below.

`ACK` is also the only reply for the majority of commands: a `SET` has nothing to
report, so its whole response is one byte.

### 5.2 The three NACK preconditions

Three checks run at the top of `ShimBt_processCmd`, before the command's own
handler, and any one of them replaces the response with a bare NACK.

> `Comms/shimmer_bt_uart.c:833-849`.

1. **Sync-mode exclusivity.** `storedConfig->syncEnable XOR
   ShimBt_isCmdAllowedWhileSdSyncing(gAction)`. While SD sync is enabled the only
   permitted commands are `SET_SD_SYNC_COMMAND` (0xE0) and
   `ACK_COMMAND_PROCESSED` (0xFF); while it is disabled those two are the only
   *forbidden* ones. See [§7.14](#714-sd-sync) — this is the usual explanation
   for a device that connects and then NACKs everything.
2. **Blocked while sensing.** `shimmerStatus.sensing &&
   ShimBt_isCmdBlockedWhileSensing(gAction)`. **43** commands are on that list —
   effectively every configuration and calibration write.
   `ShimBt_isCmdBlockedWhileSensing` (`:3014-3070`) is the authoritative list,
   and the **Blocked while sensing** column of the [§4](#4-opcode-table) tables
   is extracted from it.
3. **Truncated payload.** `argsPayloadTruncated` — the host declared an in-band
   length that did not fit in `args[]` ([§3.1](#31-command-frame)).

A handful of individual handlers also NACK on their own account, and those are
the only per-command refusals in the protocol:

| Command | NACKs when |
|---|---|
| `SET_DAUGHTER_CARD_MEM_COMMAND` 0x67 | The EEPROM write is out of bounds, or `len = 0` |
| `GET_CALIB_DUMP_COMMAND` 0x9A | `len` is above 128 ([§7.6](#76-calibration-dump-and-per-sensor-calibration)) |
| `SET_CALIB_DUMP_COMMAND` 0x98 | The chunk is out of range; a start is at offset 1, is shorter than the 2-byte length header, or declares a dump larger than the calibration RAM or shorter than its 8-byte version header; or a chunk at offset ≥ 2 arrives with no transfer in progress ([§7.6](#76-calibration-dump-and-per-sensor-calibration)) |
| `RESET_BT_ERROR_COUNTS` 0xB6 | Shimmer3R always; Shimmer3 without an EEPROM |
| `SET_FEATURE` 0xB7 | Unrecognised feature id |
| `START_SDBT_COMMAND` 0x70, `START_LOGGING_COMMAND` 0x92 | Only for a host that opted in with `SET_FEATURE` / `FEATURE_LOG_START_NACK`: no log is running and none can start ([§6.1](#61-the-six-startstop-commands)); nothing starts. A host that has not opted in is ACKed |
| `SET_SD_SYNC_COMMAND` 0xE0 | Not actually in a running sync session |
| `ACK_COMMAND_PROCESSED` 0xFF | Received outside a running sync session |
| `GET_BMP180_CALIBRATION_COEFFICIENTS_COMMAND` 0x59 | Shimmer3R (no such sensor) |
| `GET_BMP280_CALIBRATION_COEFFICIENTS_COMMAND` 0xA0 | Shimmer3R (no such sensor) |

The last two are set inside the *response* switch, after the ACK byte has
already been staged; an override then rewrites the frame to a single NACK and
discards the response bytes.

> `Comms/shimmer_bt_uart.c:2403-2414`, whose comment states the mechanism.

**Everything else that goes wrong produces no NACK.** Collected here because it
is the single most important thing for a host implementer to internalise:

| Situation | Observed reply |
|---|---|
| Unknown command byte | **nothing** — silently discarded ([§2.3](#23-framing-guarantees-per-transport)) |
| `DUMMY_COMMAND` 0xB5 | **nothing**, by design |
| `SET_INFOMEM_COMMAND` out of bounds | `NACK` — earlier firmware returned before the ACK tail and sent **nothing** ([§7.5](#75-infomem)) |
| `SET_DAUGHTER_CARD_ID_COMMAND` with `len = 0` | normal `ACK`, nothing written — earlier firmware sent **nothing** and left the parser mid-command ([§7.10](#710-daughter-card)) |
| `GET_INFOMEM_COMMAND` out of bounds | bare `ACK`, no `INFOMEM_RESPONSE` |
| `GET_DAUGHTER_CARD_ID`/`MEM` out of bounds | bare `ACK`, no response opcode |
| `GET_EXG_REGS_COMMAND` invalid arguments | `ACK`, `0x62`, `0x00` — a zero-length read |
| `GET_CALIB_DUMP_COMMAND` with `len > 128` | `NACK` — earlier firmware tried to answer with `len` zero bytes, more than the Shimmer3 response buffer holds ([§7.6](#76-calibration-dump-and-per-sensor-calibration)) |
| `SET_CALIB_DUMP_COMMAND` out of range | `NACK` — earlier firmware ACKed and discarded the data ([§7.6](#76-calibration-dump-and-per-sensor-calibration)) |
| Any setter given an out-of-range value | normal `ACK`, value silently clamped ([§7.8](#78-sensor-settings)) |
| `SET_BT_COMMS_BAUD_RATE` 0x6A | `NACK` — earlier firmware ACKed a no-op ([§2.4](#24-baud-rates)) |
| `SET_CHARGE_STATUS_LED_COMMAND` 0x30 | `NACK` — earlier firmware fell to `default:` and ACKed ([§7.4](#74-battery)) |
| `SET_FACTORY_TEST` 0xA8 with an out-of-range id | normal `ACK`, no test run |
| `GET_MPU9150_MAG_SENS_ADJ_VALS_COMMAND` 0x5D without an MPU-9x50 | `NACK` — earlier firmware sent `ACK` **then a second ACK**, desynchronising unframed hosts ([§7.6](#76-calibration-dump-and-per-sensor-calibration)) |
| `SET_SAMPLING_RATE_COMMAND` with a zero divider | `NACK` — a zero would divide by zero later |
| `SET_DAUGHTER_CARD_MEM_COMMAND` when the EEPROM write fails | `NACK` |
| `SET_FEATURE` with an unknown or unsupported feature id | `NACK` |
| `RESET_BT_ERROR_COUNTS` on Shimmer3R, or on Shimmer3 without an EEPROM | `NACK` |

### 5.3 The status bytes

`ShimBt_assembleStatusBytes` produces the payload used by both
`GET_STATUS_COMMAND` and the unsolicited push. **One byte on Shimmer3, two on
Shimmer3R from `LogAndStream_Shimmer3R_v1.00.024`** (LogAndStream 1.0.24,
`STATUS_BYTE_COUNT`). Earlier Shimmer3R firmware sends one.

**Byte 0** — bit field, both generations:

| Bit | Mask | Field | Meaning |
|---|---|---|---|
| 7 | `0x80` | `toggleLedRedCmd` | Red-LED toggle state, as flipped by `TOGGLE_LED_COMMAND` |
| 6 | `0x40` | `sdBadFile` | The SD card or its file is unusable |
| 5 | `0x20` | `sdInserted` | A card is present in the slot |
| 4 | `0x10` | `btStreaming` | Streaming over Bluetooth |
| 3 | `0x08` | `sdLogging` | Logging to SD |
| 2 | `0x04` | `RTC_isRwcTimeSet()` | The real-world clock has been set since it last lost its time ([SHIMMER3_TIMEKEEPING.md](SHIMMER3_TIMEKEEPING.md) §3; meaningless after a backup-domain power loss on Shimmer3R `v1.01.020` and earlier, §6) |
| 1 | `0x02` | `sensing` | Sensing (either or both of the two above) |
| 0 | `0x01` | `docked` | Sitting in a dock |

**Byte 1** — Shimmer3R only:

| Bit | Field |
|---|---|
| 0 | `usbPluggedIn` |
| 1 | Audio recording: capturing for the current log (DEV-99, [SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md) §5) |
| 2 | Audio fault: this session's audio failed or was degraded |
| 3-7 | zero |

> `Comms/shimmer_bt_uart.c:2995-3007`. Byte 1 is written inside
> `#if defined(SHIMMER3R)` at `:3002-3004`, so on Shimmer3 it is not merely zero
> — it is **not transmitted**. `STATUS_BYTE_COUNT` at
> `Comms/shimmer_bt_uart.h:260-264`. The underlying flags are the
> `STATTypeDef` bitfields at `log_and_stream_definitions.h:79-133`.
>
> `STATUS_BYTE_COUNT` is younger than the second byte: it arrived with `cbf4e6f`,
> first in `LogAndStream_Shimmer3R_v1.00.050`, and names the count that
> `ShimBt_assembleStatusBytes` had returned since `v1.00.024`
> (`Comms/shimmer_bt_uart.c:3000-3014` @ `2f21036`), so it does not mark the
> width change. That release also enlarged the unsolicited push's buffer
> (`89f40e7`, `cbf4e6f`). From `v1.00.024` to `v1.00.049` it was `selfcmd[6]`
> (`:2262` @ `f39be8c`), but a push with the ACK prefix (the default) and 2-byte
> CRC is seven bytes — `ACK`, `0x8A 0x71`, two status bytes, two CRC bytes — so
> it overran the buffer by one.

Bits 7, 6, 5 and 2, and the second byte, were added over time; the Java driver
gates each on a firmware version
(`isSupportedRedLedStateInStatus`, `isSupportedSdInfoInStatus`,
`isSupportedRtcStateInStatus`, `isSupportedUSBPluggedInStatus`). See
[Appendix A](#appendix-a-firmware-version-gates). On firmware older than a
given threshold the bit reads as zero rather than being absent — the byte count
does not change — so a host may read the bit unconditionally but must not treat
a zero as authoritative unless the version gate is satisfied. The **second byte**
is different: it is absent, not zero, on Shimmer3 and on Shimmer3R firmware
before the threshold, so a host must take its expected length from the
generation and version, not from the response.

### 5.4 In-stream responses

`INSTREAM_CMD_RESPONSE` (0x8A) is a wrapper, not a command. It marks a frame as
"a command response, on a link that may also be carrying data packets", so the
same nested response opcode can serve both the solicited and unsolicited forms of
a message. The wrapped set is listed in
[§3.2](#32-response-frame-and-ack).

**Solicited** in-stream responses are ordinary replies and always carry the
leading ACK:

```
[ACK] [0x8A] [0x71] [status ...] [crc ...]        GET_STATUS_COMMAND
```

**Unsolicited** status pushes have the same shape, but their leading ACK is
optional and controlled by `SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE` (0xA3):

```
[ACK] [0x8A] [0x71] [status ...] [crc ...]        prefix on  (default)
      [0x8A] [0x71] [status ...] [crc ...]        prefix off
```

> `ShimBt_instreamStatusRespSend`, `Comms/shimmer_bt_uart.c:2520-2545`. The
> prefix flag is `useAckPrefixForInstreamResponses`, defaulted to `1` by
> `ShimBt_resetBtResponseVars` (`:191-201`) — which runs at startup and on every
> disconnect the firmware sees (`:2620`), so **the prefix is on again after every
> reconnection that follows one**, but not after a reconnection over a link the
> firmware never saw drop ([§8.1](#81-what-a-connect-and-a-disconnect-reset)).

An unsolicited push carries the session CRC if one is enabled, exactly like a
solicited response (`:2537-2541`).

**When a push happens.** The firmware pushes status whenever its own state
changed for a reason the host did not cause:

| Trigger | Call site |
|---|---|
| Sensing started | `TASK_STARTSENSING` — `TaskList/shimmer_taskList.c:128-131` |
| Sensing stopped | `TASK_STOPSENSING` — `TaskList/shimmer_taskList.c:132-135` |
| Docked | `LogAndStream_setupDock` — `log_and_stream_common.c:538` |
| Undocked | `LogAndStream_setupUndock` — `log_and_stream_common.c:592-595` |

The two sensing triggers go through
`ShimBt_instreamStatusRespSendIfNotBtCmd`, which **suppresses the push when the
state change was caused by a Bluetooth command** — the host already knows,
because it got an ACK. A push therefore means "something happened that you did
not ask for": a button press, a dock or undock, a trial-duration expiry, or a
low-battery auto-stop.

> `Comms/shimmer_bt_uart.c:2505-2518`, whose comment enumerates exactly those
> hardware causes. The flag is `sensingStateChangeFromBtCmd`, set by each of the
> six start/stop handlers (`:918-935, 946-963`).

The dock and undock pushes call `ShimBt_instreamStatusRespSend` **directly**, so
they are not suppressed. Undock pushes unless leaving the dock queued a logging
start, in which case the push is deferred to that start. The decision is made
after sdlog.cfg has been read back from the card, since the file can change
whether leaving the dock starts logging (CONFIGURATION_INFOMEM §8.3), so the
push arrives after that read rather than at the moment of undocking.

**Normative rules for hosts.**

1. A host must be able to receive `[0xFF] 0x8A 0x71 …` at **any** time while
   connected — including between a command and its reply, and whether or not
   streaming is active.
2. Do not treat the leading `0xFF` of a push as the acknowledgement of an
   outstanding command. This is the one place where a stray-looking ACK is
   legitimate, and it is why command/response correlation must be by response
   opcode, not by counting ACKs.
3. Re-send `SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE` after every reconnect if you
   rely on the prefix being off.

## 6. Streaming data flow

### 6.1 The six start/stop commands

Two independent activities — streaming over Bluetooth and logging to SD — are
started and stopped by three pairs of commands. All six take no arguments and
answer with a bare ACK.

| Command | Opcode | Effect |
|---|---|---|
| `START_STREAMING_COMMAND` | `0x07` | Start Bluetooth streaming only |
| `STOP_STREAMING_COMMAND` | `0x20` | Stop Bluetooth streaming; leave logging running |
| `START_LOGGING_COMMAND` | `0x92` | Start SD logging only |
| `STOP_LOGGING_COMMAND` | `0x93` | Stop SD logging; leave streaming running |
| `START_SDBT_COMMAND` | `0x70` | Start **both** streaming and logging |
| `STOP_SDBT_COMMAND` | `0x97` | Stop **all** sensing — both activities |

> `Comms/shimmer_bt_uart.c:918-935, 946-963`. Each handler sets
> `sensingStateChangeFromBtCmd = 1` (so no unsolicited status push follows, see
> [§5.4](#54-in-stream-responses)) and then queues the corresponding task.

> **The start commands are conditional.** They queue
> `ShimTask_setStartStreamingIfReady()`, `ShimTask_setStartLoggingIfReady()` or
> `ShimTask_setStartStreamingAndLoggingIfReady()` — the *IfReady* is load-bearing.
>
> - **A log start that cannot be carried out is ACKed and does nothing.** When
>   no log is running and `ShimSens_checkStartLoggingConditions()` will not
>   start one (logging turned off by configuration byte 232,
>   CONFIGURATION_INFOMEM §8.3; no card; a bad file; the card not ready; or
>   docked or on USB), `START_LOGGING_COMMAND` is ACKed and nothing starts, and
>   `START_SDBT_COMMAND` is ACKed and streams alone. A host cannot take the ACK
>   as a log.
> - **A host can opt in to a NACK instead.** After `SET_FEATURE` with
>   `FEATURE_LOG_START_NACK` and a non-zero value ([§7.12](#712-control-and-test)),
>   both are NACKed and nothing starts, not even the stream for
>   `START_SDBT_COMMAND` (`ShimSens_isLogStartRefused`,
>   `Sensing/shimmer_sensing.c`). The opt-in lasts for the connection
>   ([§8.1](#81-what-a-connect-and-a-disconnect-reset)). A start sent while a
>   log is already running is ACKed either way, so `START_SDBT_COMMAND` can add
>   a stream to a log the button started. It is opt-in because host APIs without
>   the NACK handling mishandle it: an Android API without it drops the
>   connection on a refused `START_SDBT_COMMAND`, and a C# API without it gets
>   no stream and takes the unit for logging (DEV-1701).
> - **Otherwise the ACK still does not mean "started".** A stream start that
>   cannot proceed (not connected for streaming, already streaming) is ACKed and
>   does nothing. **Confirm with the status bits**: bit 4 for streaming, bit 3
>   for logging, bit 1 for sensing overall ([§5.3](#53-the-status-bytes)).
>   Because a command-initiated change suppresses the unsolicited push, the host
>   must poll `GET_STATUS_COMMAND` rather than wait for one.

The Java driver names 0x92 and 0x93 `START_LOGGING_ONLY_COMMAND` /
`STOP_LOGGING_ONLY_COMMAND` ([§4.2](#42-sd--trial-configuration)), which is a
clearer description of what they do.

Not every stop is host-initiated: a trial-duration expiry, a low-battery
auto-stop, a button press or a dock event can stop sensing on their own, and each
of those *does* produce an unsolicited status push.

### 6.2 Fixing the packet layout

`INQUIRY_COMMAND` is what determines how a data packet is to be parsed, and the
inquiry handler calls `ShimSens_configureChannels()` immediately before
assembling its reply.

> `Comms/shimmer_bt_uart.c:1853-1858`.

While the device is sensing, it does not rebuild the layout. It reports the
layout the running session started with, which is what the stream and the log
carry. Configuration writes are refused while sensing, so that layout cannot
have changed.

> **Up to Shimmer3R v1.01.024 the handler rebuilt the layout even while sensing**
> (DEV-1363). The rebuild raced the sample gather. About one inquiry in 17 sent
> during a 1024 Hz log cost ~100 ms of samples: the gather never completed, and
> the packet ring's fail-safe released it. A host that connects to a unit that
> is already logging and sends an inquiry, as the Java driver does on connect,
> could therefore leave a gap in the log.

**A host must therefore re-issue `INQUIRY_COMMAND` after any configuration
change and before starting a stream.** The channel-ID list in the response is a
snapshot of the layout at that instant; there is no notification when it changes,
and a data packet carries no description of its own contents. Concretely, the
sequence for every session is:

```
GET_DEVICE_VERSION_COMMAND      -> generation, so the inquiry payload can be parsed
GET_FW_VERSION_COMMAND          -> feature gates
… configuration writes …
INQUIRY_COMMAND                 -> channel order and count
START_STREAMING_COMMAND         -> data packets begin
```

Skipping the re-inquiry after a write is the most common cause of a stream that
decodes into plausible-looking nonsense: the widths still sum, so nothing fails
loudly, and every channel is simply attributed to the wrong signal.

### 6.3 Interleaving

Once streaming has started, the same byte stream carries data packets and command
replies. A data packet begins with `DATA_PACKET` (`0x00`); every response opcode
is non-zero, so the first byte after any frame boundary tells the host which it
is looking at.

```
[0x00] [ts u24] [channel data ...] [crc ...]     data packet
[0xFF] [rspOpcode] [payload ...]   [crc ...]     command response
[0xFF] [0x8A] [0x71] [status ...]  [crc ...]     unsolicited status push
       [0x8A] [0xBB] [0x10] [record] [crc16]     event record (§7.15)
```

The packet layout, the 3-byte timestamp and its 512-second wrap at 32768 Hz, and
every channel's encoding are in
[SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md).

**A host must keep servicing command replies throughout a stream.** Commands
remain accepted while sensing — all the `GET`s, and the 43-entry blocked list is
only writes ([§10](#10-important-boundaries)) — and their replies are queued into
the same transmit ring as data packets, so a reply appears at whatever packet
boundary the ring reaches it. The same applies during an SD file transfer, whose
data frames interleave with command replies by design
([§7.13](#713-sd-file-transfer-shimmer3r)).

There is **no host-side flow control**. If the link cannot keep up with the
stream, the device's transmit ring fills, and the firmware drops **data packets**
that will not fit rather than blocking its sampling loop. A host sees each one as
a gap in the timestamps.

Packets are dropped whole, so what is sent arrives whole: a data packet that
arrives a byte short is a defect, not flow control. Shimmer3 firmware up to and
including v1.01.006 has that defect. While the radio is applying flow control
(RTS), the task that queues a packet and the radio's RTS interrupt can both
start the UART transmit chain at once. The second start then writes over a byte
still waiting in the UART, and the host receives that packet one byte short. On
the bench it was usually a packet's second byte, the low byte of its
timestamp, and once a byte mid-packet. It was seen on an RN42 v6.15 at
1024 Hz; the code is the same for every Shimmer3 radio. Fixed by making the test and the start one step
(`ShimBt_sendNextCharIfNotInProgress()`), and by leaving the chain marked busy
while RTS pauses it (`BT_rtsInterrupt()` in `shimmer3-firmware`). A host parser
should confirm each packet boundary rather than trust the length: the next
packet's `0x00`, or the link CRC (§3.3).

**Command replies are not dropped.** ACKs, NACKs, responses and status pushes
take priority over data packets:

- **Space is reserved for replies.** A data packet is refused if it would leave
  less than `BT_TX_REPLY_RESERVE` bytes free (256 on Shimmer3R, 16 on Shimmer3),
  so a reply arriving mid-stream normally goes straight into the ring behind
  the data already queued.
- **A longer reply is held, not dropped.** A reply that still does not fit is
  held and sent once the ring has drained enough. Data packets are refused
  while it waits, so it goes out ahead of them, and replies keep their order.
  The hold buffer takes `RESPONSE_PACKET_SIZE` bytes plus CRC and a status push.
  Only a reply that overflows the hold buffer as well is lost, and the firmware
  counts it.

A reply can therefore arrive late when the link is slow, but it arrives. A host
should time out on the link, not on a single reply under load.

`GET_BT_TX_COUNTERS_COMMAND` ([§7.12](#712-control-and-test)) counts every
data packet refused, and why: the radio holding RTS, no room, or a held reply.

The SD file transfer's data frames follow the same rule as data packets
([§7.13](#713-sd-file-transfer-shimmer3r)). Its status frames wait while a reply
is held, so they cannot overtake it. Event record frames
([§7.15](#715-event-channel)) do both: they leave the reserve free and wait
behind a held reply. Each carries its own timestamp, so one may arrive after
data packets sampled later than its edge. SD sync packets are sent as before,
because they carry the time at which they were stamped and must not go out late
([SHIMMER3_SD_SYNC.md](SHIMMER3_SD_SYNC.md)).

> `Comms/shimmer_bt_reply.c`; `Comms/shimmer_bt_uart.c` (`ShimBt_writeToTxBufAndSend`
> on Shimmer3R); `Comms/shimmer_sd_file_transfer.c` (`sdFtEmitPendingStatusFrames`);
> `shimmer3-firmware` `Shimmer_Driver/RN4X/RN4X.c` (the Shimmer3 write
> functions). Pinned in "Verified against" above.

**On some Shimmer3 radios a reply could cost one data packet.** With an
RN4678, the firmware holds data packets back and hands them to the module in
groups. Over classic, at about 683 Hz and below, a group covers at least 20 ms of
sampling (see [How large a classic group is](#how-large-a-classic-group-is)
below); over BLE it is up to `BLE_MTU_SIZE` (157) bytes. A command reply is
handed over at once. This path serves every RN4678 on BLE, and on classic the
module firmware without 1 Mbps support (v1.00.5, v1.11.0 and v1.13.5). The
RN42, the RN4678 from v1.22.0 on classic and the Shimmer3R hand each packet
over as it is queued.

Firmware up to and including v1.01.011 also refused a data packet whenever a
transfer to the module was still running. A reply starts a transfer at once,
and the command task runs ahead of the task that queues data packets. So a
sample completed while a command was being handled reached the ring while the
reply was still going out, and was dropped.

- **What a host sees:** packet n, the reply, then packet n + 2. The SD log
  keeps the sample.
- **How often:** on the bench, between 5% and 8% of `GET_STATUS_COMMAND` and
  `GET_VBATT_COMMAND` replies cost a packet, on RN4678 v1.00.5 over classic at
  256 Hz. Over BLE, where a group is larger, about two replies in three did.
  Units on RN42 and on RN4678 v1.23.0 lost none.

Later firmware puts the packet in the ring behind the reply. On the bench it
lost no packet in 690 replies over classic and 690 over BLE, at 256 Hz on
RN4678 v1.00.5. A reply long enough to fill a group while it is going out, a
calibration dump for example, can still cost one.

> `shimmer3-firmware` `Shimmer_Driver/RN4X/RN4X.c`: `BT_write_rn4678_with_buf()`
> for the refusal and the grouping, `calculateClassicBtTxSampleSetBufferSize()`
> for the classic group, and `updateBtWriteFunctionPtr()` for which module takes
> which path. Read at the revisions listed for it under "Verified against"
> above.

#### How large a classic group is

At about 683 Hz and below (a divider of 48 ticks or more,
`RN4678_CLASSIC_GROUP_MAX_RATE_TICKS`), a classic group holds enough packets to
cover at least 20 ms of sampling: 655 ticks of the 32768 Hz clock,
`RN4678_CLASSIC_GROUP_MIN_TICKS`. At 256 Hz and below it holds at least two.
The group stops growing when it, one more packet and a short reply
(`BT_TX_REPLY_RESERVE`) would no longer fit in the 256-byte transmit ring. A
packet's length includes its CRC bytes. Faster than that, each packet goes out
on its own.

| Packets of 12 bytes (LN accel, 2-byte CRC) | 256 Hz | 512 Hz | 683 Hz | 1024 Hz |
|---|---|---|---|---|
| Packets per group | 6 | 11 | 14 | 1 |
| Hand-overs per second | 43 | 47 | 49 | 1024 |

At about 100 Hz and below a group is two packets, and faster than 683 Hz one,
as before.

**Why the groups are this large.** RN4678 v1.00.5 sends each hand-over as its
own RFCOMM frame. A PC carries one frame per packet without trouble. An Android
phone (Android 10, MediaTek radio) carried only about 70 to 100 frames a second
from one unit, and beyond that the module held RTS, so the firmware dropped
whatever it could not queue ([§7.12](#712-control-and-test) counts those
refusals). Firmware up to and including v1.01.014 grouped two packets at 256 Hz
and below and one above. With those groups, that phone lost:

- about 60 % of a 256 Hz stream;
- 64 to 65 % of a 512 Hz stream, and 25 to 29 % at 585 Hz;
- under 0.1 % from 618 Hz to 910 Hz, and 0.3 to 0.7 % at 993 and 1024 Hz.

With the groups above it lost nothing at 256, 512, 585 or 683 Hz, nor at
607 Hz with CRC off, and 0.3 to 0.6 % at 1024 Hz (0.4 to 0.7 % on v1.01.014
in the same sessions).

**Where single packets stop costing.** Sent one at a time, packets share a
v1.00.5 frame only while the UART is quiet for at most about 1.36 ms between
them: the sampling interval less the packet's own time at 460800 baud, 21.7 µs
a byte. Above that the loss grows with the quiet time, whatever the packet
size:

| Divider | Packet | Quiet | Lost on the phone |
|---|---|---|---|
| 53 ticks (618 Hz) | 12 bytes | 1.36 ms | 0 % (two runs) |
| 52 ticks (630 Hz) | 10 bytes (no CRC) | 1.37 ms | 2.5 % |
| 54 ticks (607 Hz) | 12 bytes | 1.39 ms | 4 to 9 % |
| 54 ticks (607 Hz) | 10 bytes (no CRC) | 1.43 ms | 28 % |
| 56 ticks (585 Hz) | 12 bytes | 1.45 ms | 25 to 29 % |

At 47 ticks, the fastest rate still sent a packet at a time, any packet of 6
bytes or more leaves at most 1.31 ms.

**Why not faster.** Grouping at 1024 Hz too (18 packets, 216 bytes) took
that phone's loss there to 0.1 to 0.3 %, but cost more on a PC. In interleaved
one-minute PC streams at 1024 Hz on an otherwise quiet link, the module held
RTS in 8 of 24 streams with 18-packet groups, against 4 of 24 with single
packets from this firmware and 0 of 24 on v1.01.014. During one of the module's
stall episodes, when it holds RTS for 0.1 to 1 s several times a minute
([§7.12](#712-control-and-test)), all three lost about the same (0.6 %).

At 683 Hz, the fastest grouped rate, the 14-packet (168-byte) groups made no
difference on a PC. In 16 interleaved one-minute streams per build, the groups
caused no RTS hold shorter than 256 ms (v1.01.014 had one). The module's long
holds, 0.4 to 1.8 s, came in 2 streams with groups and 3 without.

From a PC at 256 and 512 Hz the groups made no clear difference: those stall
episodes cost up to about a thousand samples a minute with or without them.
RN4678 v1.23 packs hundreds of bytes into each frame by itself; the RN4678 from
v1.22.0 keeps the packet-at-a-time path described above.

These figures were measured with the host keeping the link out of sniff mode
(see `DUMMY_COMMAND` in [§7.12](#712-control-and-test)).

> `shimmer3-firmware` `Shimmer_Driver/RN4X/RN4X.c`
> (`calculateClassicBtTxSampleSetBufferSize()`) and `Shimmer_Driver/RN4X/RN4X.h`
> (`RN4678_CLASSIC_GROUP_MIN_TICKS`, `RN4678_CLASSIC_GROUP_MAX_RATE_TICKS`).
> **Not in the pinned `shimmer3-firmware`
> revision**: see [Still unverified](#still-unverified--not-found-in-code).

A disconnect stops streaming unconditionally, whether or not the host asked
(`ShimBt_handleBtRfCommStateChange`, `:2608-2609`), and on Shimmer3 records a
`BT_ERROR_DISCONNECT_WHILE_STREAMING` error count (`:2602-2607`).

## 7. Command reference

### 7.1 Inquiry

`INQUIRY_COMMAND` is the only command that tells a host how to parse a data
packet. Everything else about the streaming format — channel widths, channel
order — follows from the channel-ID list this response carries.

- **Request:** `[0x01]` (no arguments)
- **Response:** `[ACK][0x02][payload]`

Before assembling the response the handler calls `ShimSens_configureChannels()`,
which recomputes the enabled-channel list and the packet length from the current
configuration.

> `Comms/shimmer_bt_uart.c:1853-1879` — `case INQUIRY_COMMAND`, with the
> `ShimSens_configureChannels()` call at `:1856`.

**Payload — Shimmer3** (8 fixed bytes, then the channel list):

| Offset | Size | Field | Encoding / Notes |
|---|---|---|---|
| 0..1 | 2 | Sampling-rate divider | `uint16_le`, InfoMem 0-1. Sample rate in Hz = `32768 / value` (`Configuration/shimmer_config.c:306`) |
| 2 | 1 | Config setup byte 0 | InfoMem 6 |
| 3 | 1 | Config setup byte 1 | InfoMem 7 |
| 4 | 1 | Config setup byte 2 | InfoMem 8 |
| 5 | 1 | Config setup byte 3 | InfoMem 9 |
| 6 | 1 | `numberOfChannels` | Number of channel-ID bytes that follow |
| 7 | 1 | `bufferSize` | InfoMem 2. Always `1` in current firmware (`ShimConfig_setDefaultConfig`, `shimmer_config.c:155`) |
| 8..8+n-1 | n | Channel IDs | One byte per channel, **in packet order** |

**Payload — Shimmer3R** (11 fixed bytes, then the channel list): identical, with
three extra configuration bytes inserted after config setup byte 3, so the
counts shift by three.

| Offset | Size | Field | Encoding / Notes |
|---|---|---|---|
| 0..1 | 2 | Sampling-rate divider | `uint16_le` |
| 2..5 | 4 | Config setup bytes 0-3 | InfoMem 6-9 |
| 6 | 1 | Config setup byte 4 | InfoMem 130 |
| 7 | 1 | Config setup byte 5 | InfoMem 131 |
| 8 | 1 | Config setup byte 6 | InfoMem 132 |
| 9 | 1 | `numberOfChannels` | |
| 10 | 1 | `bufferSize` | |
| 11..11+n-1 | n | Channel IDs | |

A host must therefore know the generation *before* it can find
`numberOfChannels`, and the only way to know the generation is
`GET_DEVICE_VERSION_COMMAND` ([§7.2](#72-version-information)). Read the version
first, then inquire.

> **Shimmer3R before v1.01.026 (DEV-99): one bogus channel with InfoMem byte 4 bit 6 set.** That
> bit (`chEnMicrophone`) added one to `numberOfChannels` without adding the
> microphone to the packet, and the IDs are copied from the firmware's channel table
> for that count, so the list ended in one entry that was not a channel and the
> packet size worked out from it was one channel too long. The firmware now clears
> the bit ([SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §10.4).

**Normative rules for hosts.**

1. Re-issue `INQUIRY_COMMAND` after **every** configuration write that could
   change the enabled-sensor set or a sensor's range. The channel list is a
   snapshot, not a subscription.
2. Take channel widths and order from this list, never from the sensor
   enable bitmap. Channel IDs `0x0D`-`0x13` mean different physical inputs on
   the two generations, and the Shimmer3 magnetometer axis order depends on
   the fitted part — see [SHIMMER3_STREAMING_DATA_FORMAT.md §3](SHIMMER3_STREAMING_DATA_FORMAT.md#3-channel-id-registry)
   and [§4 Channel order rules](SHIMMER3_STREAMING_DATA_FORMAT.md#4-channel-order-rules).
3. The configuration bytes echoed here are the same bytes readable through
   `GET_CONFIG_SETUP_BYTES_COMMAND` and `GET_INFOMEM_COMMAND`; they are
   *post-correction* values (see [§7.5](#75-infomem)), so what the inquiry
   reports may differ from what the host last wrote.

> **Caution.** `GET_CONFIG_SETUP_BYTES_COMMAND` (0x10) returns only 4 bytes
> (InfoMem 6-9) on **both** generations, while the Shimmer3R inquiry response
> carries 7. There is no dedicated command for setup bytes 4-6; read them
> through the inquiry response or `GET_INFOMEM_COMMAND`, and write them through
> `SET_INFOMEM_COMMAND` or the individual rate/range commands.
> `Comms/shimmer_bt_uart.c:2152-2159` versus `:1866-1870`.

### 7.2 Version information

Four independent identity commands. A host should issue at least the first two
before anything else: the device version selects the channel and InfoMem
vocabulary, and the firmware version gates every optional feature
([Appendix A](#appendix-a-firmware-version-gates)).

#### `GET_DEVICE_VERSION_COMMAND` (0x3F)

- **Request:** `[0x3F]`
- **Response:** `[ACK][0x25][deviceVer]` — 1 payload byte

| `deviceVer` | Hardware |
|---|---|
| `3` | Shimmer3 |
| `10` | Shimmer3R |
| `58` | Shimmer4 SDK (not covered by this document) |

> The byte is the platform's `DEVICE_VER` macro, emitted at
> `Comms/shimmer_bt_uart.c:2175-2181`. Values from
> `shimmer3-firmware` `Shimmer_Driver/shimmer_definitions.h:54` and
> `shimmer3r-firmware` `Shimmer_Driver/shimmer_definitions.h:12`. They match the
> Java driver's `ShimmerVerDetails.HW_ID` constants
> (`driverUtilities/ShimmerVerDetails.java:28,35`).

`DEPRECATED_GET_DEVICE_VERSION_COMMAND` (0x24) is served by the identical
handler and returns the identical response — the two cases fall through
together. It is deprecated only because the byte `0x24` is ASCII `$`, which the
RN42 module interprets as the start of its remote-configuration escape when
that feature is enabled; the command byte could therefore be swallowed by the
module and never reach the firmware.

> `Comms/shimmer_bt_uart.h:79-81` carries the reason in a comment;
> `Comms/shimmer_bt_uart.c:2175-2176` shows the shared handler.

**Hosts should send 0x3F.** 0x24 exists so that pre-0x3F firmware can still be
identified.

#### `GET_FW_VERSION_COMMAND` (0x2E)

- **Request:** `[0x2E]`
- **Response:** `[ACK][0x2F][payload]` — 6 payload bytes

| Offset | Size | Field | Encoding |
|---|---|---|---|
| 0..1 | 2 | Firmware identifier | `uint16_le` |
| 2..3 | 2 | Version major | `uint16_le` |
| 4 | 1 | Version minor | `uint8` |
| 5 | 1 | Version patch | `uint8` |

| Identifier | Firmware lineage |
|---|---|
| `3` | LogAndStream (both generations) |
| `12` | Shimmer4 SDK LogAndStream |

> `Comms/shimmer_bt_uart.c:2182-2192`. `FW_IDENTIFIER` is `3` on both Shimmer3
> and Shimmer3R; the Java driver's `FW_ID.LOGANDSTREAM` is likewise `3`
> (`driverUtilities/ShimmerVerDetails.java:186`). Major/minor/patch come from
> the generated `version.h`, e.g. `FW_VERSION_STRING "v1.01.006"`.

The identifier does **not** distinguish the generations — both report `3`.
Generation comes from `GET_DEVICE_VERSION_COMMAND`; the version triple is only
meaningful within a lineage. See
[Appendix A](#appendix-a-firmware-version-gates) for why the four tag lineages
are not comparable with one another.

#### `GET_UNIQUE_SERIAL_COMMAND` (0x3E)

- **Request:** `[0x3E]`
- **Response:** `[ACK][0x3D][uid]` — **8** payload bytes on Shimmer3, **12** on
  Shimmer3R

The payload is the MCU's factory-programmed unique device ID, copied verbatim:
`HAL_GetUID()` on the MSP430, the three `HAL_GetUIDw0/1/2()` words on the
STM32U5. It is not a Shimmer serial number, it has no defined text form, and
nothing in the firmware interprets it — treat it as an opaque per-unit
identifier of generation-dependent length.

> `Comms/shimmer_bt_uart.c:2205-2220`.

⚠️ **Java driver gap.** The Java driver defines no constant for either `0x3D` or
`0x3E` (flagged `FW_ONLY` in [§4.1](#41-core)), so a Java-based host cannot ask
for the unique serial without sending the raw byte. The web SDK covers it.

#### `GET_BT_VERSION_STR_COMMAND` (0xA1)

- **Request:** `[0xA1]`
- **Response:** `[ACK][0xA2][len][ascii × len]` — `1 + len` payload bytes

The string is the Bluetooth module's own firmware banner, captured during module
bring-up and cached. On Shimmer3 it is the RN41/RN42/RN4678 version response with
any trailing `CMD>` prompt stripped; on Shimmer3R it is a line the firmware
composes from the CYW20820's EZ-Serial version record:

```
CYW20820 app=v01.04.18.18, stack=0x00000000, protocol=0x0104, hardware=0xf1
```

Every v1.4.18.18 build, the public release and Infineon's test builds alike,
reports the same `app=` version. So on a test build, Shimmer3R firmware appends
the build's name from the module's boot banner, as `, build=<name>`. A public
release adds nothing. The name goes last, so a host matching the earlier fields
is unaffected.

It is **not** null-terminated on the wire — take the length
from the length byte. The buffer is 100 bytes
(`Comms/shimmer_bt_uart.c:53`), so the string is at most 99 bytes. That
covers the longest banner either module produces. On Shimmer3R the firmware
keeps the composed line within it, `build=` included.

> `Comms/shimmer_bt_uart.c:2160-2168`; the capture and `CMD>` strip are at
> `:341-464`.

This is a diagnostic string with no stable format. Hosts should display it and
log it, and must not parse it to make protocol decisions — use
`GET_FW_VERSION_COMMAND` for that.

### 7.3 Device status

#### `GET_STATUS_COMMAND` (0x72)

- **Request:** `[0x72]`
- **Response:** `[ACK][0x8A][0x71][status × STATUS_BYTE_COUNT]`

The reply is wrapped in `INSTREAM_CMD_RESPONSE` (0x8A) because the firmware also
pushes this exact frame unsolicited while streaming — see
[§5](#5-status-acknack-and-in-stream-responses) for the byte layout, the bit
field, and the unsolicited-push rules. `STATUS_BYTE_COUNT` is **1** on Shimmer3
and **2** on Shimmer3R. Shimmer3R firmware before
`LogAndStream_Shimmer3R_v1.00.024` sends **1** — see
[§5.3](#53-the-status-bytes).

> `Comms/shimmer_bt_uart.c:1909-1915`; `ShimBt_assembleStatusBytes` at
> `:2995-3007`; `STATUS_BYTE_COUNT` at `Comms/shimmer_bt_uart.h:260-264`.

#### `GET_DIR_COMMAND` (0x89)

- **Request:** `[0x89]`
- **Response:** `[ACK][0x8A][0x88][len][ascii × len]` — `2 + len` payload bytes

Returns the *directory* portion of the current SD data-file path — the firmware
takes the cached file-name pointer and subtracts 3 from its length, dropping the
per-file numeric suffix. The string is not null-terminated on the wire.

> `Comms/shimmer_bt_uart.c:1973-1983`. Note `dir_len = strlen(fileNamePtr) - 3`
> at `:1976`.

The value is only meaningful once a logging session has established a path; the
firmware does not validate that a file exists. Like `GET_STATUS_COMMAND` this
reply is `INSTREAM_CMD_RESPONSE`-wrapped, so it is safe to issue while
streaming.

#### `TEST_CONNECTION_COMMAND` (0x96)

- **Request:** `[0x96]`
- **Response:** `[ACK]` — nothing else

The handler body is empty; the command exists purely so that a host can prove
the link is alive and the firmware is answering. Use it as a keep-alive or a
post-connect handshake probe.

> `Comms/shimmer_bt_uart.c:909-912`.

`DUMMY_COMMAND` (0xB5) is the *silent* equivalent and does not even ACK — see
[§7.12](#712-control-and-test).

#### `TOGGLE_LED_COMMAND` (0x06)

- **Request:** `[0x06]`
- **Response:** `[ACK]`

Flips `shimmerStatus.toggleLedRedCmd`. This is a **toggle**, not a set: there is
no command to drive the state to a known value, so a host that needs a known
state must read it back from status bit 7 and toggle again if it guessed wrong.
The bit is reported in the status byte on firmware new enough to carry it
(`isSupportedRedLedStateInStatus`, [Appendix A](#appendix-a-firmware-version-gates)).

> `Comms/shimmer_bt_uart.c:913-917`; the status bit at `:2997`.

### 7.4 Battery

#### `GET_VBATT_COMMAND` (0x95)

- **Request:** `[0x95]`
- **Response:** `[ACK][0x8A][0x94][adcLo][adcHi][chargerStatus]`

The handler forces a fresh measurement (`manageReadBatt(1)`) before assembling
the reply, so each call costs an ADC conversion and returns current data rather
than the cached periodic sample.

| Offset | Size | Field | Encoding / Notes |
|---|---|---|---|
| 0..1 | 2 | Battery ADC value | `uint16_le`, raw ADC counts — **not** millivolts |
| 2 | 1 | Charger status | bit 6 = `STAT1`, bit 7 = `STAT2`, bits 0-5 unused |

The two charger-chip pins are **active low** — a `0` bit means the pin is
asserted:

| bit7 `STAT2` | bit6 `STAT1` | Byte value (mask `0xC0`) | Meaning |
|---|---|---|---|
| 1 | 1 | `0xC0` | Charging suspended / no charger |
| 1 | 0 | `0x80` | Pre-conditioning |
| 0 | 1 | `0x40` | Fully charged |
| 0 | 0 | `0x00` | Bad battery |

> `Comms/shimmer_bt_uart.c:1916-1928`; the `BattStatusRaw` union, the
> `STAT1`/`STAT2` bit positions and the `CHRG_CHIP_STATUS_*` values are at
> `Battery/shimmer_battery.h:39-47,60-73`.

Converting the ADC value to millivolts needs the platform's ADC reference and
divider ratio, which are outside this document — see
[SHIMMER3_STREAMING_DATA_FORMAT.md §7.2](SHIMMER3_STREAMING_DATA_FORMAT.md#72-adc-and-battery),
which describes the same conversion for the `VBATT` streaming channel. The
firmware's own thresholds are in `Battery/shimmer_battery.h:17-26`.

The three status bytes are written in a loop, so the full reply with CRC off is
`[ACK][0x8A][0x94][b0][b1][b2]` — six bytes, four of them payload after the
`0x8A` response opcode. `Comms/shimmer_bt_uart.c:1921-1926`.

#### `GET_CHARGE_STATUS_LED_COMMAND` (0x32)

- **Request:** `[0x32]`
- **Response:** `[ACK][0x31][battStat]` — 1 payload byte

`battStat` is the firmware's own coarse battery band, computed from the ADC value
with hysteresis, not a raw reading:

| Value | Constant | Meaning |
|---|---|---|
| `0x01` | `BATT_LOW` | Low |
| `0x02` | `BATT_MID` | Medium |
| `0x04` | `BATT_HIGH` | High |

> `Comms/shimmer_bt_uart.c:2193-2198`; constants at
> `Battery/shimmer_battery.h:13-20`.

#### `SET_CHARGE_STATUS_LED_COMMAND` (0x30)

- **Request:** `[0x30][value]`
- **Response:** `[NACK]`

⚠️ **This command is NACKed — there is nothing for it to set.** 0x30 is armed
for one argument byte and reaches `ShimBt_processCmd`, where an explicit `case`
now NACKs it because the stored configuration has no charge-status-LED field.
Firmware before the command-handler fixes had no `case` at all, fell to
`default:` and ACKed without effect. The following
`GET_CHARGE_STATUS_LED_COMMAND` returns the firmware's own computed band,
unchanged. The Java driver names the pair `SET_BLINK_LED` / `GET_BLINK_LED`,
which reflects its historical Shimmer2 meaning; on LogAndStream the *get* is a
battery-level read and the *set* is inert. Do not use it.

### 7.5 InfoMem

InfoMem is the non-volatile configuration image. This section covers only how it
is read and written over Bluetooth; every byte's meaning is in
[SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md).

**Sizes.** The modelled configuration image is **384** bytes
(`NV_TOTAL_NUM_CONFIG_BYTES`) inside a **512**-byte addressable window
(`NV_NUM_RWMEM_BYTES` = `STOREDCONFIG_SIZE`). Both commands validate against the
512-byte window, so offsets 384-511 are addressable even though the firmware
models nothing there.

> `Configuration/shimmer_config.h:56,64-66`.

#### `GET_INFOMEM_COMMAND` (0x8E)

- **Request:** `[0x8E][len][offsetLo][offsetHi]`
- **Response:** `[ACK][0x8D][len][data × len]` — `1 + len` payload bytes

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `len` — bytes to read, **max 128** |
| 1..2 | 2 | `offset` — `uint16_le` byte offset into the 512-byte window |

Validation is `len <= 128 && offset <= 511 && len + offset <= 512`.

> `Comms/shimmer_bt_uart.c:1441-1451` (validation),
> `:2354-2361` (response assembly).

> **Caution — a rejected read still ACKs.** When the bounds check fails the
> handler simply does not set `getCmdWaitingResponse`, so the command falls
> through to the common tail which sends a **bare ACK with no
> `INFOMEM_RESPONSE`** (`Comms/shimmer_bt_uart.c:1686-1694`). A host that waits
> for `0x8D` after seeing the ACK will hang. Validate `len` and `offset`
> host-side rather than relying on the firmware to reject them.

#### `SET_INFOMEM_COMMAND` (0x8C)

- **Request:** `[0x8C][len][offsetLo][offsetHi][data × len]`
- **Response:** `[ACK]`, or `[NACK]` when `len` / `offset` fail the bounds check

Same field layout and the same 128-byte / 512-byte validation as the read —
but **the failure reply differs**: a rejected read gives a bare ACK with no
`INFOMEM_RESPONSE`, while a rejected write NACKs. Firmware before the
command-handler fixes returned from the write handler *before* the ACK/NACK
tail, so an out-of-range write got no reply at all and could not be told from a
transport fault.

> `Comms/shimmer_bt_uart.c:1452-1499`.

Writing a chunk does considerably more than copy bytes. In order:

1. The payload is copied into the RAM configuration image at `offset`.
2. **If `offset == 128`**, the six MAC-address bytes at InfoMem 224-229 are
   overwritten with the module's real MAC, unconditionally — the firmware does
   not check whether the host's chunk even reached byte 224.
3. `ShimConfig_checkAndCorrectConfig()` runs, over the **whole** image, after
   **every** chunk. It clamps out-of-range fields and fills in defaults, so it
   can change bytes the host did not write, and it can change bytes the host
   *did* write in this very chunk. It also writes the module's MAC back into
   224-229 whenever they differ, so whatever chunk carried those bytes, the
   host's values for them are discarded.
4. **Each of the six calibration blocks the chunk covers, even in part**, is
   copied into the calibration dump under its sensor's current range
   (`ShimCalib_configBytesWriteToCalibDump`), and the on-card calibration file
   is queued for rewrite. The blocks are InfoMem 34-117 and 133-174
   ([SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §7).
   A block that spans two chunks is copied after each, so the dump holds the
   whole block once its last byte has arrived.
5. The corrected image, and on Shimmer3R the dump with it, is flushed to
   InfoMem in full (`LogAndStream_infomemUpdate()`).
6. The SD header mirror is rebuilt and the SD configuration file is queued for
   rewrite. Rebuilding it copies the dump back over **every** calibration block
   in the configuration bytes (`ShimCalib_calibDumpToConfigBytesAndSdHeaderAll`),
   so a block the chunk did not cover takes the dump's record for its current
   range.

So the chunk size is the host's choice: 64-byte chunks, as Shimmer Capture web
writes over BLE, leave the same image and the same dump as 128-byte pages.

> **Earlier firmware synced the dump only for a chunk that started at 0 or
> 128** (`Comms/shimmer_bt_uart.c:1452-1499`). A chunk at offset 0 copied the
> four blocks in bytes 0-127, and one at 128 the two in 128-255 (on Shimmer3
> since DEV-996). Step 6 then copied the stale dump back over the chunk at 64,
> so a host writing 64-byte chunks lost its calibration from byte 64 on: the
> gyro block (55-75) read back new up to byte 63 and old from 64, and the mag
> and WR-accel blocks read back old. The next write copied the mixed gyro block
> into the dump, so it stayed until a write in 128-byte pages (DEV-1562).

> The `offset == 128` test is written as
> `INFOMEM_SEG_C_ADDR_MSP430 - INFOMEM_OFFSET_MSP430` (= 128), and the earlier
> `offset == 0` one as `INFOMEM_SEG_D_ADDR_MSP430 - INFOMEM_OFFSET_MSP430`
> (= 0): the MSP430 InfoMem segment addresses that the layout is still named
> after. `shimmer3-firmware` `Shimmer_Driver/5xx_HAL/hal_InfoMem.h:57,62-63`.

> **Caution — earlier firmware answers a rejected write with silence.** Before
> the command-handler fixes, a bounds-check failure executed a bare `return`
> (`Comms/shimmer_bt_uart.c:1433-1436` @ `6899c7a`), which left
> `ShimBt_processCmd` *before* the ACK/NACK tail, so the host got **no reply at
> all** — not an ACK, not a NACK. It was the only command in the protocol that
> answered a malformed request with silence. Current firmware NACKs instead
> (`Comms/shimmer_bt_uart.c:1491-1497`), but a host that supports fielded units
> still needs a response timeout here, even on a reliable transport.

**Normative rules for hosts.**

1. Page the image in 128-byte chunks: offsets 0, 128, 256 (and 384 if you use
   the unmodelled tail). This is what both reference hosts do — the Python
   helper reads exactly `384` bytes in three 128-byte requests
   (`Extras/python_scripts/Shimmer_common/shimmer_comms_bluetooth.py:318-338`)
   and writes in the same stride (`:297-316`).
2. **Always read back after writing.** Step 3 above means the stored image is
   not necessarily what you sent, and there is no error report when it differs.
3. Write **ascending** offsets. Because the correction pass runs per chunk and
   sees a partially-updated image, a descending or interleaved write order can
   have the pass "correct" a field against bytes that have not been updated yet.
4. Do not attempt to preserve the MAC bytes across a write to offset 128;
   the firmware owns them.
5. After the last chunk, issue `UPD_SDLOG_CFG_COMMAND` (0x9C) if you want the
   SD configuration file rewritten promptly rather than at the next natural
   trigger — see [§7.7](#77-sd-logging-and-trial-configuration).

### 7.6 Calibration dump and per-sensor calibration

Two independent mechanisms reach the same calibration state: a whole-blob
transfer (the *calibration dump*), and six per-sensor 21-byte accessors. The
blob is authoritative; the per-sensor commands are a convenience path that
writes into the configuration image and then syncs the dump. The blob's internal
structure is in [SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md).

Firmware calibration RAM is **1024** bytes (`SHIMMER_CALIB_RAM_MAX`,
`Calibration/shimmer_calibration.h:17-21`; on Shimmer3R that is
`INFOMEM_CALIB_SIZE`, `shimmer3r-firmware` `Shimmer_Driver/hal_Infomem.h:122`).

#### `GET_CALIB_DUMP_COMMAND` (0x9A)

- **Request:** `[0x9A][len][offsetLo][offsetHi]`
- **Response:** `[ACK][0x99][len][offsetLo][offsetHi][data × len]` —
  `3 + len` payload bytes

The response echoes the requested length and offset before the data, so a host
can match a reply to a request without keeping its own ordering state.

**A `len` above 128 is NACKed** by the command handler, with no response: the
response is built in a buffer sized for at most 128 data bytes
(`RESPONSE_PACKET_SIZE` is 133 on Shimmer3). Earlier firmware answered it with
`len` zero bytes.

The offset is validated inside `ShimCalib_ramRead`, not in the command handler:
`offset <= 1023 && len + offset <= 1024`. On a violation the destination is
**zero-filled** rather than left unwritten, so an out-of-range read yields a
well-formed response full of zeros.

> `Comms/shimmer_bt_uart.c:1234-1254` (the length check) and `:2402-2411` (the
> response); `Calibration/shimmer_calibration.c:513-529`.

The blob's first two bytes are its own total length (`uint16_le`, excluding those
two bytes), which is how a host discovers how much to read. The Python reference
requests 128 bytes, reads the length out of the first two payload bytes, and
continues from there
(`Extras/python_scripts/Shimmer_common/shimmer_comms_bluetooth.py:260-295`).

#### `SET_CALIB_DUMP_COMMAND` (0x98)

- **Request:** `[0x98][len][offsetLo][offsetHi][data × len]`
- **Response:** `[ACK]`

⚠️ **Older firmware's usage comments are wrong on both counts.**
`Comms/shimmer_bt_uart.c:1142-1164` @ `6899c7a` documents the argument order as
`offset, offset, length` and labels the *get* case with opcode `0x98`. The code
reads `args[0]` as the **length** and `args[1..2]` as the little-endian
**offset**, and `GET_CALIB_DUMP_COMMAND` is `0x9A`; the command-handler fixes
corrected the comments to match (`Comms/shimmer_bt_uart.c:1162-1163, 1171-1173`).
The argument-count machinery agrees with the code — it arms three fixed bytes
and then takes the payload length from `args[0]`
(`Comms/shimmer_bt_uart.c:470-487`) — as do both reference hosts. The wire
format is `[opcode][len][offsetLo][offsetHi]`, matching `GET`/`SET_INFOMEM_COMMAND`
and `GET`/`SET_DAUGHTER_CARD_MEM_COMMAND`. **Never take the argument order from
the older comments.**

Writes are **accumulated**, not applied per chunk:

1. A chunk at offset 0 starts a new transfer, and must carry at least the blob's
   first two bytes, its declared total length. The firmware adds 2, stores that
   as the expected total, and clears the rest of the staging buffer so that
   nothing of the previous transfer can be committed. A start that is shorter
   than those two bytes, a chunk at offset 1, or a start declaring a total that
   would not fit the 1024-byte calibration RAM is refused: the chunk is NACKed
   and no transfer is open afterwards, as after any refused start. So is a start
   declaring fewer than 8 bytes, which is too short to hold the version header
   that follows the length field. Earlier firmware also took offset 1 as a
   start, and took a missing length byte from the previous transfer.
2. Every later chunk adds its own length to a running counter.
3. When the running counter reaches the declared total, the staging buffer is
   promoted to live calibration RAM, the version header is stamped, and the
   configuration bytes plus SD header are regenerated from the new dump.

> `Calibration/shimmer_calibration.c:432-510`. The staging-buffer semantics are
> in the function's own comment at `:468-470`: "to start a new calib_dump
> transmission, the sw must use offset = 0 to setup the correct length …
> starting with offset >= 2 is not accepted."

**Normative rules for hosts.**

1. **Start at offset 0 and write strictly forward.** A chunk at any offset ≥ 2
   with no transfer in progress (none started, the last one finished, or its
   start was refused) is NACKed. Earlier firmware "completed" such a chunk at
   once: it copied nothing, then re-applied the old dump to the configuration
   and saved it to the SD card again.
2. **Do not expect a NACK for a malformed transfer.** The handler acts only on
   the `1` return (transfer complete) and the out-of-range `0xFF`, which it
   turns into a NACK; the "still accumulating" `0` gets a normal ACK. Firmware
   before the command-handler fixes ignored the `0xFF` too, so an oversized or
   misaligned write was discarded silently after a normal ACK.
3. Chunk at 128 bytes, as the Python reference does
   (`Extras/python_scripts/Shimmer_common/shimmer_comms_bluetooth.py:240-258`).
4. Read the blob back with `GET_CALIB_DUMP_COMMAND` to confirm.

ℹ️ **`SET_CALIB_DUMP_COMMAND` validates in the callee, not in the handler.**
`SET_INFOMEM_COMMAND` checks length and offset inline before touching anything
(`Comms/shimmer_bt_uart.c:1456-1458`); `SET_CALIB_DUMP_COMMAND` passes them
straight to `ShimCalib_ramWrite` (`:1180-1181`), which applies the equivalent test
itself — `length <= 128`, `offset <= SHIMMER_CALIB_RAM_MAX - 1`,
`length + offset <= SHIMMER_CALIB_RAM_MAX`, returning `0xFF` otherwise
(`Calibration/shimmer_calibration.c:434-465`). With the 131-byte `args[]`
truncation clamp (`Comms/shimmer_bt_uart.c:607-639`) in front of both, an oversized or misaligned
write is contained on either path. The difference is where the check lives, not
whether there is one: a host reading only the handler will not find it.

#### `UPD_CALIB_DUMP_COMMAND` (0x9B)

- **Request:** `[0x9B]`
- **Response:** `[ACK]`

Re-applies the current calibration RAM to the configuration bytes and SD header,
and queues the on-card calibration file for rewrite. This is *not* required after
a normal `SET_CALIB_DUMP_COMMAND` sequence — step 3 above already does it once
the declared length is reached. Use it to force a re-apply, for example after
writing calibration bytes indirectly through `SET_INFOMEM_COMMAND`.

> `Comms/shimmer_bt_uart.c:1193-1198`.

#### Per-sensor calibration (six GET/SET pairs)

Each pair moves one 21-byte kinematic calibration block
(`SC_DATA_LEN_STD_IMU_CALIB`, `Calibration/shimmer_calibration.h:119`).

| Sensor | SET | RSP | GET | Shimmer3 part | Shimmer3R part |
|---|---|---|---|---|---|
| Low-noise accel | `0x11` | `0x12` | `0x13` | analog accel | LSM6DSV accel |
| Gyroscope | `0x14` | `0x15` | `0x16` | MPU9x50 / ICM-20948 | LSM6DSV gyro |
| Magnetometer | `0x17` | `0x18` | `0x19` | LSM303 mag | LIS2MDL mag |
| Wide-range accel | `0x1A` | `0x1B` | `0x1C` | LSM303 accel | LIS2DW12 accel |
| Alternative accel | `0xA9` | `0xAA` | `0xAB` | MPU9x50 / ICM-20948 accel | ADXL371 accel |
| Alternative mag | `0xAF` | `0xB0` | `0xB1` | MPU9x50 / ICM-20948 mag | LIS3MDL mag |

- **GET request:** `[opcode]` (no arguments)
- **GET response:** `[ACK][rspOpcode][21 bytes]`
- **SET request:** `[opcode][21 bytes]`
- **SET response:** `[ACK]`

The same opcode addresses a **different physical sensor on each generation** —
the table above is the whole story, and a host that has not read
`GET_DEVICE_VERSION_COMMAND` cannot label the block it just fetched. The read
path also stamps the block's range field from live configuration, so the reply
describes calibration *for the range currently configured*.

> Sensor-ID selection for the write path is at
> `Comms/shimmer_bt_uart.c:1211-1260` and `:1515-1540`; the read path, including
> the per-sensor range stamping, is `ShimBt_replySingleSensorCalibCmd` at
> `:1746-1819`. The response opcode is looked up by
> `ShimBt_getExpectedRspForGetCmd` (`:2426-2445`), which is why the generated
> table shows these rows as `(dynamic: ShimBt_getExpectedRspForGetCmd())`.

A SET writes through to the configuration image, flushes those 21 InfoMem bytes,
updates the SD header, syncs the block into calibration RAM, and queues the
on-card calibration file for rewrite.

> `ShimBt_calibrationChangeCommon`, `Comms/shimmer_bt_uart.c:1717-1729`.

#### `GET_ALL_CALIBRATION_COMMAND` (0x2C)

- **Request:** `[0x2C]`
- **Response:** `[ACK][0x2D][blocks]`

Concatenates the per-sensor blocks with no separators and no count:

| Generation | Blocks | Payload bytes |
|---|---|---|
| Shimmer3 | low-noise accel, gyro, mag, wide-range accel | 4 × 21 = **84** |
| Shimmer3R | the same four, then alternative accel, alternative mag | 6 × 21 = **126** |

> `Comms/shimmer_bt_uart.c:2246-2270`. The two extra calls are inside
> `#if defined(SHIMMER3R)` at `:2262-2268`.

The payload length is the only thing that distinguishes the two shapes, so a host
must know the generation before parsing. Prefer the calibration dump for a full
read: it is self-describing.

#### `RESET_CALIBRATION_VALUE_COMMAND` (0x5B)

- **Request:** `[0x5B]`
- **Response:** `[ACK]`

Re-seeds calibration RAM with the firmware's built-in defaults
(`ShimCalib_init()`), re-applies it to the configuration bytes and SD header, and
queues the on-card file for rewrite. **This discards per-unit factory
calibration** — there is no undo and no confirmation step. Blocked while
sensing.

> `Comms/shimmer_bt_uart.c:1344-1350`.

#### Pressure-sensor coefficients

The barometric sensor's calibration coefficients are read straight off the chip
and are not part of the calibration dump. Three commands expose them: one modern
sensor-agnostic command and two legacy per-part ones.

**`GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND` (0xA7)** — use this one.

- **Request:** `[0xA7]`
- **Response:** `[ACK][0xA6][1 + n][sensorId][coeffs × n]` — `2 + n` payload bytes

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | Length of what follows, i.e. `1 + n` |
| 1 | 1 | `sensorId` |
| 2..1+n | n | Raw coefficient bytes, exactly as read from the sensor |

| `sensorId` | Sensor | `n` |
|---|---|---|
| `0` | BMP180 | 22 |
| `1` | BMP280 | 24 |
| `2` | BMP390 | 21 |
| `3` | BMP581 | **0** |

> `Comms/shimmer_bt_uart.c:2058-2094`; the `PRESSURE_SENSOR_*` enumeration at
> `Comms/shimmer_bt_uart.h:280-286`. Lengths from
> `shimmer3-firmware` `Shimmer_Driver/BMPX80/bmpX80.h:99-100` (22, 24) and
> `shimmer3r-firmware` `Shimmer_Driver/BMP3/BMP3_SensorAPI/bmp3_defs.h:439`
> (`BMP3_LEN_CALIB_DATA` 21).

The BMP581 outputs pre-compensated data and therefore has no coefficients. The
firmware answers with the sensor-ID byte and **zero** coefficient bytes rather
than NACKing, deliberately: a NACK would be ambiguous with older firmware that
does not implement 0xA7 at all, whereas an in-band ID lets a host positively
identify the fitted part.

> The reasoning is in the firmware's own comment at
> `Comms/shimmer_bt_uart.c:2062-2066`.

On Shimmer3 only BMP180 and BMP280 drivers exist, so `sensorId` is 0 or 1 in
practice; the `PRESSURE_SENSOR_BMP390` fall-through is reachable but that
platform has no BMP390 driver and would report `n = 0`.

The same `PRESSURE_SENSOR_*` IDs are written into every SD data file's header at
offset 224 (`SDH_PRESSURE_SENSOR_ID`), so SD and Bluetooth hosts share one
table. The header form differs in two ways: "no sensor fitted" is `0xFE` there
rather than this command's BMP390 fall-through, and bit 7 marks an ID the
firmware inferred from the SR number instead of detecting it on the hardware.
See
[SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md) §3.4.

The payload is `2 + bmpCalibByteLen` on **both** generations: one length byte and
one sensor-ID byte ahead of the coefficients. Shimmer3 selects the ID from three
mutually exclusive branches, only one of which runs
(`Comms/shimmer_bt_uart.c:2074-2086`).

**`GET_BMP180_CALIBRATION_COEFFICIENTS_COMMAND` (0x59)** and
**`GET_BMP280_CALIBRATION_COEFFICIENTS_COMMAND` (0xA0)** — legacy, Shimmer3
only.

| Command | Response on Shimmer3 | Payload bytes | Response on Shimmer3R |
|---|---|---|---|
| `0x59` | `[ACK][0x58][coeffs]` | 22 | `[NACK]` |
| `0xA0` | `[ACK][0x9F][coeffs]` | 24 | `[NACK]` |

> `Comms/shimmer_bt_uart.c:2020-2038` (0x59), `:2039-2057` (0xA0). The Shimmer3R
> `sendNack = 1` at `:2035` and `:2054` is collapsed to a single NACK byte by the
> override at `:2409-2414`.

> **Caution.** On Shimmer3 these commands answer even when the requested part is
> **not** fitted: the payload is filled with the constant byte `0x01` repeated
> for the full length rather than being NACKed
> (`Comms/shimmer_bt_uart.c:2028-2032`, `:2047-2051`). A host cannot tell a
> genuine coefficient block from that filler except by its implausibility. Use
> `0xA7`, which reports the fitted sensor explicitly.

#### `GET_MPU9150_MAG_SENS_ADJ_VALS_COMMAND` (0x5D)

- **Request:** `[0x5D]`
- **Response, MPU-9x50 fitted (Shimmer3 only):** `[ACK][0x5C][adjX][adjY][adjZ]`
  — 3 payload bytes
- **Response, otherwise:** `[ACK][ACK]` — see the warning below

The three bytes are the AK8975 magnetometer's factory sensitivity-adjustment
values, read out of the MPU-9x50's embedded compass. The handler power-cycles the
MPU before reading them.

> `Comms/shimmer_bt_uart.c:2125-2151`.

✅ **Fixed: an idle unit now answers this command.**
- **The defect:** the read runs over I2C, which is powered off while nothing is
  sensing. On earlier firmware an idle unit sent nothing back, not even the ACK,
  and stopped answering Bluetooth and the dock until it was reset.
- **The fix:**
  - The platform (`I2C_readMpu9150MagSensAdj()`, declared in
    `log_and_stream_externs.h`) now starts the bus and its timeout timer for
    the read, then stops them again.
  - While sensing, it leaves the bus running. An MPU that was awake for the
    gyro or alt accel stays awake, and one that was asleep goes back to sleep.
- **One cost while sensing:** the read takes the compass through power-down
  and fuse-ROM mode, so one alt mag sample can be stale.

✅ **Fixed in the command-handler fixes: on a board without an MPU-9x50 this
command now NACKs.** The rest of this note describes the earlier behaviour,
which fielded units may still have and which an unframed host must still guard
against.

⚠️ **On earlier firmware, any board without an MPU-9x50 replied with a second
ACK instead of a NACK.** The feature does not exist in the ICM-20948, so on
every ICM-20948 Shimmer3 and on **every Shimmer3R** the `else` branch wrote
`ACK_COMMAND_PROCESSED` where the response opcode should be. Since `sendAck` has
already written one ACK before the switch (`Comms/shimmer_bt_uart.c:1836-1840`),
the host receives `FF FF`.

Why this matters more than it looks:

- It is neither a NACK (which would mean "unsupported") nor a well-formed
  response, so a host waiting for `MPU9150_MAG_SENS_ADJ_VALS_RESPONSE` (0x5C)
  times out with an unexplained `0xFF` sitting in its stream.
- On an unframed transport the stray byte **desynchronises the parser
  permanently**. A host that length-frames the byte stream sees a leading `0xFF`
  as a 1-byte ACK, consumes the extra byte as a phantom ACK, and every subsequent
  ACK and response is off by one command.

The neighbouring `GET_BMP180`/`GET_BMP280_CALIBRATION_COEFFICIENTS` cases handle
the same situation correctly, setting `sendNack = 1` so the frame collapses to a
single NACK byte (`:2034-2036`, `:2053-2055`).

**Host guidance:** do not send 0x5D unless
`GET_DEVICE_VERSION_COMMAND` reported Shimmer3 **and** the daughter-card or
board identity establishes an MPU-9x50. If you must send it speculatively, treat
a second `0xFF` as "unsupported" and consume it, rather than letting it fall
through to your ACK accounting.

### 7.7 SD logging and trial configuration

These commands configure an autonomous SD-logging trial: what the unit is called,
which trial it belongs to, its role in a synchronised group, and the wall-clock
time it stamps data with. All of them except the two clock commands are blocked
while sensing.

#### `GET_TRIAL_CONFIG_COMMAND` (0x75) / `SET_TRIAL_CONFIG_COMMAND` (0x73)

- **GET request:** `[0x75]`
- **GET response:** `[ACK][0x74][cfg0][cfg1][interval]` — 3 payload bytes
- **SET request:** `[0x73][cfg0][cfg1][interval]`
- **SET response:** `[ACK]`

The three bytes are InfoMem 217, 218 and 219 (`NV_SD_TRIAL_CONFIG0`,
`NV_SD_TRIAL_CONFIG1`, `NV_SD_BT_INTERVAL`) — the trial flag bytes and the
sync Bluetooth interval in seconds. Individual bit meanings are in
[SHIMMER3_CONFIGURATION_INFOMEM.md §8](SHIMMER3_CONFIGURATION_INFOMEM.md#8-sd-logging-and-trial-configuration).

The write is a straight raw-byte copy of all three, then a flush of InfoMem
217-219 and the matching SD-header field, via `ShimBt_settingChangeCommon` —
which also runs the whole-image correction pass, so read back.

> `Comms/shimmer_bt_uart.c:983-992` (set), `:1929-1936` (get),
> `:1706-1715` (`ShimBt_settingChangeCommon`).

#### `GET_CENTER_COMMAND` (0x78) / `SET_CENTER_COMMAND` (0x76)

- **GET request:** `[0x78]`
- **GET response:** `[ACK][0x77][masterEnable]` — 1 payload byte
- **SET request:** `[0x76][len][data × len]`
- **SET response:** `[ACK]`

The *set* form is variable-length — the parser arms one byte, takes it as a
length, and then collects that many more
(`Comms/shimmer_bt_uart.c:503-514`) — but the handler reads only
`args[0] & 0x01`, the master-enable bit. Send `[0x76][0x01][0x00 or 0x01]`.

✅ **Fixed in the command-handler fixes: `SET_CENTER_COMMAND` now flushes
`NV_SD_TRIAL_CONFIG0` (InfoMem 217) and survives a reboot.** Hosts that adopted
the workaround below can drop it on current firmware. The rest of this note
describes the earlier behaviour, which fielded units may still have.

⚠️ **On earlier firmware `SET_CENTER_COMMAND` did not survive a reboot.** The
handler wrote `masterEnable` into the RAM image correctly, but then asked for
the wrong InfoMem byte to be flushed:

```c
case SET_CENTER_COMMAND:
{
  storedConfigPtr->masterEnable = args[0] & 0x01;
  ShimBt_settingChangeCommon(NV_CONFIG_SETUP_BYTE4, SDH_CONFIG_SETUP_BYTE4, 1);
  break;
}
```

> `Comms/shimmer_bt_uart.c:990-995` @ `6899c7a`. `masterEnable` is bit 1 of the
> `SDTrialConfig0` bitfield group (`Configuration/shimmer_config.h:382-384`), which
> the struct layout places at InfoMem **217** (`NV_SD_TRIAL_CONFIG0`, i.e.
> `128 + 89`). The flush is directed at InfoMem **130**
> (`NV_CONFIG_SETUP_BYTE4`).

Observed consequences:

1. `GET_CENTER_COMMAND` reads back the new value for the rest of the session,
   because it reads RAM (`Comms/shimmer_bt_uart.c:1937-1942`). The command
   *appears* to work.
2. InfoMem 217 is never written, so **the setting is lost on the next boot**.
3. InfoMem 130 is flushed instead, rewriting the alternative-accel rate and the
   pressure-oversampling / low-power-mode / gyro-range MSB bits with their
   current RAM values.
4. The SD-header mirror is updated at the wrong offset for the same reason.

**Host workaround:** set the master-enable bit through
`SET_TRIAL_CONFIG_COMMAND` instead, which writes InfoMem 217 correctly
(`:983-992`) and is read back by `GET_TRIAL_CONFIG_COMMAND`. A host that must
know whether the setting persisted should verify with `GET_TRIAL_CONFIG_COMMAND`
or an InfoMem read, never with `GET_CENTER_COMMAND`.

#### `GET_SHIMMERNAME_COMMAND` (0x7B) / `SET_SHIMMERNAME_COMMAND` (0x79)

- **GET request:** `[0x7B]`
- **GET response:** `[ACK][0x7A][len][ascii × len]` — `1 + len` payload bytes
- **SET request:** `[0x79][len][ascii × len]`
- **SET response:** `[ACK]`

Stored in 12 InfoMem bytes at 187 (`NV_SD_SHIMMER_NAME`), not
null-terminated. Longer input is silently truncated to 12 bytes
(`ShimConfig_shimmerNameSet`, `Configuration/shimmer_config.c`). The read
returns the leading run of printable characters, at most 12; if the first byte is
not printable the firmware **regenerates the default name** `Shimmer_XXXX`
(where `XXXX` is the last four MAC hex digits) and returns that instead of an
empty string.

> `Comms/shimmer_bt_uart.c:1002-1009` (set), `:1943-1952` (get);
> `ShimConfig_parseShimmerNameFromConfigBytes` and
> `ShimConfig_setDefaultShimmerName` in `Configuration/shimmer_config.c:242-246,779-792`.

A zero-length write (`[0x79][0x00]`) is dispatched and blanks the field, which
means the very next read returns the regenerated default — a blank name is not
representable. Earlier firmware's regeneration also cleared the first byte of
the trial ID, which follows the name in InfoMem, so the trial ID could then read
back as its own default, `DefaultTrial`.

Unlike most setters this one writes InfoMem directly and does **not** call
`ShimBt_settingChangeCommon`, so the whole-image correction pass does not run.

#### `GET_EXPID_COMMAND` (0x7E) / `SET_EXPID_COMMAND` (0x7C)

Identical shape to the Shimmer-name pair: 12 InfoMem bytes at 199
(`NV_SD_EXP_ID_NAME`), same truncation, same printable-prefix read, default
`DefaultTrial`.

- **GET response:** `[ACK][0x7D][len][ascii × len]`
- **SET request:** `[0x7C][len][ascii × len]`

> `Comms/shimmer_bt_uart.c:1010-1017`, `:1953-1962`;
> `Configuration/shimmer_config.c:250`.

#### `GET_CONFIGTIME_COMMAND` (0x87) / `SET_CONFIGTIME_COMMAND` (0x85)

- **GET request:** `[0x87]`
- **GET response:** `[ACK][0x86][len][ascii × len]` — `1 + len` payload bytes
- **SET request:** `[0x85][len][ascii × len]`
- **SET response:** `[ACK]`

The configuration timestamp is stored as a **4-byte big-endian** integer at
InfoMem 211 (`NV_SD_CONFIG_TIME`), but crosses the wire as a **decimal ASCII
string**. The write parses it with `atol` after copying at most 10 characters;
the read formats the stored integer back to decimal ASCII. There is no
null terminator on the wire in either direction.

> `Comms/shimmer_bt_uart.c:1018-1025` (set), `:1963-1972` (get);
> `ShimConfig_configTimeSetFromStr` in `Configuration/shimmer_config.c`;
> byte order at `Configuration/shimmer_config.c:261,270`.

The value is a host-chosen epoch-seconds stamp identifying the configuration
generation. Nothing in the firmware validates it or compares it to the real-world
clock.

#### `GET_MYID_COMMAND` (0x81) / `SET_MYID_COMMAND` (0x7F)

- **GET response:** `[ACK][0x80][myTrialID]` — 1 payload byte
- **SET request:** `[0x7F][myTrialID]`

The unit's index within a synchronised trial. InfoMem 215
(`NV_SD_MYTRIAL_ID`). Stored verbatim — no range check.

> `Comms/shimmer_bt_uart.c:1032-1037`, `:1990-1995`.

#### `GET_NSHIMMER_COMMAND` (0x84) / `SET_NSHIMMER_COMMAND` (0x82)

- **GET response:** `[ACK][0x83][numberOfShimmers]` — 1 payload byte
- **SET request:** `[0x82][numberOfShimmers]`

The number of units in the trial. InfoMem 216 (`NV_SD_NSHIMMER`). Stored
verbatim.

> `Comms/shimmer_bt_uart.c:1026-1031`, `:1984-1989`.

#### `GET_RWC_COMMAND` (0x91) / `SET_RWC_COMMAND` (0x8F)

- **GET request:** `[0x91]`
- **GET response:** `[ACK][0x90][ticks × 8]` — 8 payload bytes
- **SET request:** `[0x8F][ticks × 8]`
- **SET response:** `[ACK]`

The real-world clock is a **64-bit little-endian count of 32768 Hz ticks**.
Milliseconds = ticks / 32.768.

> `Comms/shimmer_bt_uart.c:1500-1514` (set), `:2236-2245` (get). The Java driver
> encodes with `UtilShimmer.convertMilliSecondsToShimmerRtcDataBytesLSB`
> (`bluetooth/ShimmerBluetooth.java:691-696`) and decodes by reversing the eight
> bytes and dividing by 32.768 (`:1721-1731`).

Setting the clock has three side effects beyond the clock itself: it sets the
`rtcSetByBt` bit in InfoMem 217 and flushes that byte, re-runs the real-world
clock error check, and on Shimmer3R re-arms the periodic battery-read RTC alarm.
The flush happens only when the bit changes (`ShimRtc_setRtcSetByBt`), because
any InfoMem write erases flash with interrupts disabled - a 128-byte segment on
Shimmer3, an 8 KB page on Shimmer3R
([SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §1.3) -
and a repeat set while streaming would otherwise cost samples each time. This
change is later than the pinned revision; see
[Still unverified](#still-unverified--not-found-in-code).
Once set, status bit 2 reports "clock has been set" on firmware new enough to
carry it (`isSupportedRtcStateInStatus`,
[Appendix A](#appendix-a-firmware-version-gates)).

> **Caution — the epoch is a host convention, not a firmware one.** The firmware
> stores and returns whatever 64-bit tick value it was given; it has no notion of
> time zone or of UTC. Nothing in it detects or corrects a host that picks a
> different base, and nothing in a file or a stream records which base was used.
>
> **Write the plain Unix epoch.** That is what the reference host does, on both
> of its links: the Bluetooth path sends `System.currentTimeMillis()` scaled by
> 32.768 (`bluetooth/ShimmerBluetooth.java:691-696`) and the dock path sends the same
> value to `RTC_CFG_TIME`
> (`CommsProtocolWiredShimmerViaDock.writeRealWorldClockFromPcTime`), neither
> applying a zone offset. So a Shimmer3 or Shimmer3R set by the Java driver, by
> desktop Consensys or by the web SDK reads back as UTC, and the same reading
> means the same instant whichever tool set it.
>
> An earlier revision of this paragraph said host software had settled on
> **local civil time**, on the reasoning that this is what makes logged data
> split at local midnight. Both halves were wrong. Nothing splits at midnight in
> any zone — data files roll every hour of *sample* time from when logging
> started
> ([SHIMMER3_TIMEKEEPING.md](SHIMMER3_TIMEKEEPING.md) §4) — and the reference
> host writes no offset. Local civil time is the **Verisense** convention, which
> is a different platform with a different clock contract; do not carry it
> across. The dock property being named `CURR_LOCAL_TIME` is the likeliest
> source of the confusion, and it is a name, not a statement about its base.

`SET_RWC_COMMAND` is **not** blocked while sensing: it is always ACKed
([§10](#10-important-boundaries)). Its handler is deliberately reached as early
as possible after the argument bytes arrive, to minimise the delay between the
host reading its own clock and the device taking the value.

**While sensing, the set waits for the stop.** When the device is streaming,
SD logging or both, the clock is not changed:

- **What is kept:** the difference between the time sent and the device's
  clock when the command arrived.
- **When it is applied:** once streaming and logging have both stopped, to the
  clock as it then reads. The result is the time the host asked for, as if it
  had been set on arrival.
- **A later set** while still sensing replaces an earlier one.
- **The side effects above** wait with it, because the `rtcSetByBt` flush is a
  flash erase.
- **Until the stop,** `GET_RWC_COMMAND` returns the unchanged clock, and so
  does the dock's current-time read. That is the clock the session's stamps
  follow.
- **The dock's set** (`RTC_CFG_TIME`) behaves the same
  ([SHIMMER3_DOCK_PROTOCOL.md](SHIMMER3_DOCK_PROTOCOL.md)).

Firmware before this change applied the set at once. On Shimmer3R the stream
and SD sample stamps *are* the clock
([SHIMMER3_TIMEKEEPING.md](SHIMMER3_TIMEKEEPING.md) §7.1), so a mid-session set
stepped every stamp after it by the difference between the value written and
the clock it replaced. Over Bluetooth that difference is mostly the command's
transit time, which the device cannot see: one bench unit took sets 19-27 ms
after the host stamped them on an idle Classic link, and about 3.5 ms after
while streaming. A step back past a host's reorder window reads as a counter
wrap, a 512 s jump ([SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md)
§2.1). Shimmer3's stamps never stepped. A mid-session set still moved its clock
offset under a running log, so the log's later hourly files were dated on a
different clock from its earlier ones. The rule is now the same on both. This
change is later than the pinned revision; see
[Still unverified](#still-unverified--not-found-in-code).

A host that wants the device's clock right for a session sets it **before**
starting to stream or log. Once streaming and logging have both stopped, a
`GET_RWC_COMMAND` shows whether a set made during the session has been applied.

#### `UPD_SDLOG_CFG_COMMAND` (0x9C)

- **Request:** `[0x9C]`
- **Response:** `[ACK]`

Queues a rewrite of the SD card's `sdlog.cfg` from the current configuration
image (`TASK_SDLOG_CFG_UPDATE`). Blocked while sensing.

> `Comms/shimmer_bt_uart.c:1199-1203`.

Most configuration writes already queue this rewrite themselves, so an explicit
call is only needed after writes that do not — principally a sequence of
`SET_INFOMEM_COMMAND` chunks where the host wants the card updated before it
disconnects. The command number is shared with the Shimmer4 SDK's
`SET_I2C_BATT_STATUS_FREQ_COMMAND` (`Comms/shimmer_bt_uart.h:194-200`), which is
why [§4.2](#42-sd--trial-configuration) shows both names; on LogAndStream only
`UPD_SDLOG_CFG_COMMAND` exists.

### 7.8 Sensor settings

Every sensor setting is reachable two ways: through `SET_INFOMEM_COMMAND`, and
through a dedicated command. The dedicated commands are narrower — each writes
one field, clamps it, flushes one to four InfoMem bytes and mirrors them into the
SD header — but they share the InfoMem path's behaviour, because they all funnel
through `ShimBt_settingChangeCommon`, which runs the whole-image correction pass
before flushing.

> `ShimBt_settingChangeCommon`, `Comms/shimmer_bt_uart.c:1706-1715`.

#### `SET_SENSORS_COMMAND` (0x08)

- **Request:** `[0x08][sensors0][sensors1][sensors2]`
- **Response:** `[ACK]`

Three raw bitmap bytes copied to InfoMem 3-5 (`NV_SENSORS0..2`). There is no
matching *get*: read the enabled set back from the inquiry response's channel
list, which is what actually determines the packet layout, or from
`GET_INFOMEM_COMMAND`. Bit assignments are in
[SHIMMER3_CONFIGURATION_INFOMEM.md §3](SHIMMER3_CONFIGURATION_INFOMEM.md#3-sampling-rate-buffer-size-and-sensor-enables-bytes-0-5).

> `Comms/shimmer_bt_uart.c:964-969`.

Shimmer3R has two further enable bytes at InfoMem 128-129 (`NV_SENSORS3`,
`NV_SENSORS4`) which this command **cannot reach** — they are writable only
through `SET_INFOMEM_COMMAND` at offset 128.

The correction pass resolves mutually exclusive channels rather than rejecting
them: GSR wins over the internal ADC channel it shares a pin with, the bridge
amplifier wins over its two ADC channels, a 24-bit ExG enable wins over the
16-bit enable for the same chip, and skin temperature or the resistance
amplifier force their shared ADC channel on while GSR and ExG leave it free
(from DEV-997; before it, the force-on overrode the GSR and ExG rules —
[InfoMem](SHIMMER3_CONFIGURATION_INFOMEM.md) §10.2). None of this is reported
back.

> `ShimConfig_checkAndCorrectConfig`, `Configuration/shimmer_config.c:432-504`.

#### `SET_SAMPLING_RATE_COMMAND` (0x05) / `GET_SAMPLING_RATE_COMMAND` (0x03)

- **SET request:** `[0x05][divLo][divHi]`
- **GET response:** `[ACK][0x04][divLo][divHi]` — 2 payload bytes

The value is a **divider**, not a frequency: sample rate in Hz =
`32768 / divider`. Both platforms clock sampling from a nominal 32768 Hz source
(`samplingClockFreqGet()` returns `32768.0f` on each).

> `Comms/shimmer_bt_uart.c:1141-1159` (set), `:1880-1886` (get);
> `Configuration/shimmer_config.c:306,632-635`.

> **Caution.** Apart from zero, the divider is stored with **no validation** —
> `ShimConfig_checkAndCorrectConfig` does not touch the field. A divider of `0`
> is NACKed (`Comms/shimmer_bt_uart.c:1148-1151`); firmware before the
> command-handler fixes stored it with a bare
> `storedConfigPtr->samplingRateTicks = *(uint16_t *) args;` and later divided
> by it. Hosts must range-check before sending.

#### `SET_CONFIG_SETUP_BYTES_COMMAND` (0x0E) / `GET_CONFIG_SETUP_BYTES_COMMAND` (0x10)

- **SET request:** `[0x0E][b0][b1][b2][b3]`
- **GET response:** `[ACK][0x0F][b0][b1][b2][b3]` — 4 payload bytes

Bulk access to InfoMem 6-9. On both generations this is 4 bytes only; Shimmer3R's
setup bytes 4-6 (InfoMem 130-132) are not covered — see the caution in
[§7.1](#71-inquiry).

> `Comms/shimmer_bt_uart.c:1135-1140`, `:2152-2159`.

#### Per-setting triplets

Each row is a `SET` / response-opcode / `GET` triple. All the `SET`s are blocked
while sensing; none of the `GET`s are.

| Setting | SET | RSP | GET | InfoMem byte(s) flushed | Shimmer3 target | Shimmer3R target |
|---|---|---|---|---|---|---|
| Wide-range accel range | `0x09` | `0x0A` | `0x0B` | 6 | LSM303 accel range | LIS2DW12 accel range |
| Wide-range accel rate | `0x40` | `0x41` | `0x42` | 6 | LSM303DLHC ODR | LIS2DW12 ODR |
| Wide-range accel low-power mode | `0x43` | `0x44` | `0x45` | 6 | LSM303DLHC LP | LIS2DW12 LP |
| Wide-range accel high-resolution mode | `0x46` | `0x47` | `0x48` | 6 | LSM303DLHC HR | LIS2DW12 HR |
| Gyroscope rate | `0x4C` | `0x4D` | `0x4E` | 7 | MPU9x50 sample-rate divider | LSM6DSV ODR |
| Magnetometer gain / range | `0x37` | `0x38` | `0x39` | 8 | LSM303 mag range | **LIS3MDL alternative-mag range** |
| Magnetometer rate | `0x3A` | `0x3B` | `0x3C` | 8 | LSM303DLHC mag ODR | LIS2MDL ODR |
| Gyroscope range | `0x49` | `0x4A` | `0x4B` | 8 | MPU9x50 gyro range | LSM6DSV gyro range (3 bits) |
| Alternative accel range | `0x4F` | `0x50` | `0x51` | 9 | MPU9x50 accel range | **LSM6DSV low-noise accel range** |
| Pressure oversampling ratio | `0x52` | `0x53` | `0x54` | 9 | BMP180/BMP280 OSS | BMP390/BMP581 OSR (3 bits) |
| GSR range | `0x21` | `0x22` | `0x23` | 9 | | |
| Internal expansion power | `0x5E` | `0x5F` | `0x60` | 9 | | |
| Alternative accel rate | `0xAC` | `0xAD` | `0xAE` | 130 | | ADXL371 rate |
| Alternative mag rate | `0xB2` | `0xB3` | `0xB4` | 131 | *unused, forced to 0* | LIS3MDL ODR |

- **SET request:** `[setOpcode][value]` → `[ACK]`
- **GET response:** `[ACK][rspOpcode][value]` — 1 payload byte

> Handlers at `Comms/shimmer_bt_uart.c:1038-1043, 1059-1134, 1261-1266,
> 1541-1552`; responses at `:1887-1908, 1996-2019, 2095-2124, 2169-2174,
> 2284-2295`.

⚠️ **Two opcodes address a different sensor on Shimmer3R than their name
suggests.** `SET`/`GET_MAG_GAIN_COMMAND` (0x37/0x39) writes and reads
`altMagRange` — the LIS3MDL *alternative* magnetometer — not the primary LIS2MDL
(`Comms/shimmer_bt_uart.c:1071-1081`, `:1893-1902`). `SET`/`GET_ALT_ACCEL_RANGE_COMMAND`
(0x4F/0x51) writes and reads `lnAccelRange` — the LSM6DSV *low-noise* accel, the
primary one — not an alternative part (`:1112-1122`, `:2101-2111`). Both are
consistent between the set and the get, so a host that only round-trips values
will not notice; a host that labels the value for a user will mislabel it. The
Java driver preserves the legacy Shimmer3 names for these opcodes, which is why
[§4.1](#41-core) shows aliases such as `SET_LSM6DSV_GYRO_RANGE_COMMAND` for
0x49.

> **Every setter clamps silently.** Out-of-range values are replaced with a
> hard-coded fallback and then ACKed as if accepted — for example a
> wide-range-accel rate above the sensor's maximum becomes 100 Hz, a GSR range
> above 4 becomes auto-range, a gyro range above the maximum becomes 500 dps,
> and a pressure oversampling ratio above the fitted sensor's maximum becomes
> no-oversampling. There is no NACK and no indication in the ACK.
> `Configuration/shimmer_config.c:309-425` (`ShimConfig_gyroRangeSet`,
> `gyroRateSet`, `configBytePressureOversamplingRatioSet`,
> `configByteMagRateSet`, `configByteAltMagRateSet`),
> `Comms/shimmer_bt_uart.c:1040,1062-1066,1074-1077,1115-1118,1263`.
> **Always read the value back.**

#### `GET_BUFFER_SIZE_COMMAND` (0x36)

- **Request:** `[0x36]`
- **Response:** `[ACK][0x35][bufferSize]` — 1 payload byte

Returns InfoMem 2, which current firmware fixes at `1` (one sample per data
packet). There is no `SET` — the Java driver's `SET_BUFFER_SIZE_COMMAND` (0x34)
is a legacy opcode this firmware does not define, see
[Appendix B](#appendix-b-java-only-and-legacy-opcodes).

> `Comms/shimmer_bt_uart.c:2199-2204`; `Configuration/shimmer_config.c:155`.

### 7.9 ExG registers

Direct access to the two ADS1292R analogue front-end chips' register banks, ten
registers each, mirrored in InfoMem at 10-19 (chip 0) and 20-29 (chip 1).

#### `GET_EXG_REGS_COMMAND` (0x63)

- **Request:** `[0x63][chip][startAddr][len]`
- **Response:** `[ACK][0x62][len][data × len]` — `1 + len` payload bytes

| Field | Valid range |
|---|---|
| `chip` | 0 or 1 |
| `startAddr` | 0..9 |
| `len` | 0..10 |

The values are read from the InfoMem mirror, not from the chip over SPI, so they
reflect what the firmware believes it configured.

> `Comms/shimmer_bt_uart.c:1044-1058` (validation), `:2296-2315` (response).

> **Caution.** On an invalid argument triple the firmware sets `len = 0` and
> still answers, so the reply is `[ACK][0x62][0x00]` — a well-formed
> zero-length read, not an error. A host cannot distinguish "you asked for zero
> bytes" from "your arguments were rejected". Note also that `startAddr + len`
> is **not** checked against 10; `startAddr = 9, len = 10` passes validation.

#### `SET_EXG_REGS_COMMAND` (0x61)

- **Request:** `[0x61][chip][startAddr][len][data × len]`
- **Response:** `[ACK]`

Note the length byte is the **third** argument here, not the first — this is the
one variable-length command whose in-band length sits at `args[2]` rather than
`args[0]` (`Comms/shimmer_bt_uart.c:477-480`). Same validation as the read; an
invalid triple writes nothing and still ACKs.

The handler writes the requested range into the InfoMem mirror, flushes exactly
those bytes, mirrors them into the SD header, and queues the SD configuration
file for rewrite.

> `Comms/shimmer_bt_uart.c:1267-1316`.

**The SR47-4 clock-line fix.** On an EXG-unified expansion board of major
revision 4 or greater, bit 3 of chip 0's `CONFIG2` register is forced to 1 after
the host's bytes are applied, because that revision ties the ADS1292R clock
lines together and the bit is required for correct clocking.

> `Comms/shimmer_bt_uart.c:1283-1303`; the same forcing is applied on every
> correction pass by `ShimConfig_checkAndCorrectConfig`
> (`Configuration/shimmer_config.c:541-547`), keyed on
> `ShimBrd_areADS1292RClockLinesTied()`.

**The 2.42 V reference.** On either chip, bit 4 (`VREF_4V`) of `CONFIG2` is
cleared after the host's bytes are applied, so the reference stays at 2.42 V:
4.033 V needs a 5 V analog supply, which no Shimmer board has (DEV-1692; the
configuration document's §5 has the datasheet sections). Firmware before
DEV-1692 keeps bit 4 as written.

**One correction pass for every route.** From DEV-1692 the handler runs
`ShimConfig_checkAndCorrectConfig` after the host's bytes are applied, the same
pass as the SD configuration file, the dock's and `SET_INFOMEM`'s InfoMem
writes and each setting command, so both `CONFIG2` corrections follow one rule
(`ShimExgRegs_correctConfig2`, `Configuration/shimmer_exg_regs.h`). A
`CONFIG2` the pass changed outside the written range is committed on its own.
Bit 3 is then forced where `ShimBrd_areADS1292RClockLinesTied()` says the clock
lines are tied: a Shimmer3 with an EXG-unified board of major revision 4 or
greater, as above, and a Shimmer3R with any EXG-unified board. Firmware before
DEV-1692 applied the handler's own copy of the rule, keyed on the revision
alone; the two agree on every ExG board made, since a Shimmer3R's is SR47-7 or
later ([SHIMMER3_BOARD_REVISIONS.md](SHIMMER3_BOARD_REVISIONS.md)).

> **Caution — earlier firmware does not persist the forced bit.** The main flush
> writes only the host's requested range (`InfoMem_write(exgConfigOffset +
> exgStartAddr, …, exgLength)`, `Comms/shimmer_bt_uart.c:1305-1306`), so current
> firmware commits `CONFIG2` on its own when the range misses it (`:1292-1302`).
> Firmware before the command-handler fixes did not: a write to chip 0 that did
> not include `CONFIG2` (InfoMem 11, i.e. `startAddr` 1) left the forced bit
> unpersisted until some later write or correction pass flushed that byte. Hosts
> that support fielded units should write the whole 10-byte bank in one command
> — `[0x61][0x00][0x00][0x0A][…]` — and read it back.

### 7.10 Daughter card

Two windows onto the same 2048-byte CAT24C16 EEPROM on the expansion board.
Page 0 (absolute bytes 0-15) is the daughter-card identity page; the *daughter
card memory* commands address everything above it, with host offset 0 mapping to
absolute byte 16.

> `EEPROM/shimmer_eeprom.h:15-31`; `CAT24C16_TOTAL_SIZE` 2048 and
> `CAT24C16_PAGE_SIZE` 16 from `EEPROM/cat24c16.h`.
> The `+ 16` offset is applied at `Comms/shimmer_bt_uart.c:2350` (read) and
> inside `ShimEeprom_writeDaughterCardMem` (write).

#### Identity page — `GET_DAUGHTER_CARD_ID_COMMAND` (0x66) / `SET_DAUGHTER_CARD_ID_COMMAND` (0x64)

- **GET request:** `[0x66][len][offset]`
- **GET response:** `[ACK][0x65][len][data × len]` — `1 + len` payload bytes
- **SET request:** `[0x64][len][offset][data × len]`
- **SET response:** `[ACK]`

Note `offset` is a **single byte** here, not the little-endian pair the memory
commands use. Validation is `len <= 16 && offset <= 15 && len + offset <= 16` on
both directions. The read comes from the firmware's cached, parsed identity page
rather than from the EEPROM, and a write updates both the EEPROM and that cache
so a read-back immediately reflects it.

> `Comms/shimmer_bt_uart.c:1351-1373` (both handlers), `:2336-2345` (response).

The page holds the expansion-board ID, major and minor revision that the
firmware keys hardware-dependent behaviour on — including the SR47-4 ExG fix in
[§7.9](#79-exg-registers) — so writing it wrongly changes how the firmware
drives the board. Board identities are catalogued in
[SHIMMER3_BOARD_REVISIONS.md](SHIMMER3_BOARD_REVISIONS.md).

> **`len = 0` is now safe, but was not.** On current firmware the
> argument-collection branch falls through and dispatches a zero-length write,
> which the handler treats as in range: normal ACK, nothing written. On firmware
> before the command-handler fixes the branch returned without arming for more
> data **and without dispatching the command** — no response at all and a parser
> left mid-command, which consumed the next two host bytes as a fresh
> length/offset pair. A host supporting fielded units should still avoid it.
> Earlier firmware had the same shape for the length/offset group
> (`SET_INFOMEM`, `SET_CALIB_DUMP`, `SET_DAUGHTER_CARD_MEM`, `SET_EXG_REGS`); see
> [§3.1](#31-command-frame). The name/expId/configTime group has always fallen
> through and dispatched with a zero length (`:503-514`).

#### User area — `GET_DAUGHTER_CARD_MEM_COMMAND` (0x69) / `SET_DAUGHTER_CARD_MEM_COMMAND` (0x67)

- **GET request:** `[0x69][len][offsetLo][offsetHi]`
- **GET response:** `[ACK][0x68][len][data × len]` — `1 + len` payload bytes
- **SET request:** `[0x67][len][offsetLo][offsetHi][data × len]`
- **SET response:** `[ACK]` on success, `[NACK]` on a rejected write

Validation is `len <= 128 && offset <= 2031 && len + offset <= 2032`. The read
path performs the check in the command handler; the write path performs the
equivalent check inside `ShimEeprom_writeDaughterCardMem`, also rejects
`len = 0`, and — unlike almost every other rejected write in this protocol —
genuinely **NACKs** on failure. Earlier firmware ACKed a zero-length write at
offsets 1-2032.

> `Comms/shimmer_bt_uart.c:1374-1394`, `:2346-2353`;
> `EEPROM/shimmer_eeprom.c:393-409`.

A rejected *read*, by contrast, follows the usual pattern: bare ACK, no
`DAUGHTER_CARD_MEM_RESPONSE`.

**Two regions inside the user area have side effects when written.** Writing a
range that overlaps the radio-settings byte makes the firmware re-read its
sensor-settings page (which is how the classic-Bluetooth / BLE enable bits are
changed at runtime); writing a range that overlaps the 80-byte branding record at
host offset 1936 makes it re-read the branding details. Neither is re-seeded
mid-write, so a multi-chunk host write is safe, and new advertising names take
effect at the next Bluetooth initialisation — which `SET_FEATURE`'s
reboot-on-disconnect option ([§7.12](#712-control-and-test)) exists to trigger.

> `EEPROM/shimmer_eeprom.c:411-423`.

⚠️ **Java driver gap.** Three of these four opcodes (0x67, 0x68, 0x69) plus
`SET_DAUGHTER_CARD_ID_COMMAND` (0x64) have no named constant in the Java driver
— flagged `FW_ONLY` in [§4.1](#41-core). Only `GET_DAUGHTER_CARD_ID_COMMAND` and
its response are named there.

### 7.11 Derived channels

- **SET request:** `[0x6D][b0][b1][b2][b3][b4][b5][b6][b7]` — 8 fixed argument bytes
- **SET response:** `[ACK]`
- **GET request:** `[0x6F]`
- **GET response:** `[ACK][0x6E][b0..b7]` — **8** payload bytes

The eight bytes are stored in **two non-contiguous InfoMem regions**: bytes 0-2
go to InfoMem 31-33 (`NV_DERIVED_CHANNELS_0..2`) and bytes 3-7 to InfoMem 118-122
(`NV_DERIVED_CHANNELS_3..7`). The split is historical — the original three bytes
sat immediately below the calibration block, and the five later ones had to go
above it. The command hides the split: a host always sees eight contiguous
bytes.

> `Comms/shimmer_bt_uart.c:1426-1440` (set — two `memcpy`s, two `InfoMem_write`s,
> two SD-header writes), `:2227-2235` (get — two `ShimConfig_storedConfigGet`
> calls); offsets at `Configuration/shimmer_config.h:99,107`.

The firmware **only stores these bytes**. Nothing in LogAndStream reads them to
change sampling, channel selection or packet content — they are flags describing
which derived signals the *host's* processing chain should compute, carried in
the device configuration so that the recipe travels with the unit and lands in
the SD file header. Bit meanings are a host-software contract, not a firmware
one; see
[SHIMMER3_CONFIGURATION_INFOMEM.md §6](SHIMMER3_CONFIGURATION_INFOMEM.md#6-bluetooth-baud-and-derived-channels).

⚠️ **The Java registry declares the wrong response length.** `BtCommandDetails`
gives `DERIVED_CHANNEL_BYTES_RESPONSE` (0x6E) **3** payload bytes; the firmware
emits **8**. The firmware is correct — `Comms/shimmer_bt_uart.c:2227-2235` writes
3 bytes from `NV_DERIVED_CHANNELS_0` followed by 5 from `NV_DERIVED_CHANNELS_3`.
The registry length is used only by the Java driver's blocking-read path, so the
consequence is a host-side truncation that leaves five bytes in the receive
buffer, not a firmware fault. This is the **only** length disagreement between
the three sources ([§4.1](#41-core), `LEN_MISMATCH`). New hosts must expect 8.

The Java driver gates the 5-byte extension on
`isSupportedEightByteDerivedSensors` (LogAndStream 0.7.1,
[Appendix A](#appendix-a-firmware-version-gates)), so on older firmware only the
first three bytes are meaningful — but the firmware in this repository always
sends eight.

### 7.12 Control and test

#### `SET_CRC_COMMAND` (0x8B)

- **Request:** `[0x8B][mode]`
- **Response:** `[ACK]` — with the new CRC mode already applied

Sets the session CRC mode: `0` off, `1` one byte, `2` two bytes. Any value of 3
or more falls back to **off** rather than being rejected. See
[§3.3](#33-crc-modes) for the algorithm and what the CRC covers. Not blocked
while sensing.

> `Comms/shimmer_bt_uart.c:936-940`; `ShimBt_setCrcMode` at `:2447-2457`.

#### `SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE` (0xA3)

- **Request:** `[0xA3][state]`
- **Response:** `[ACK]`

Controls whether **unsolicited** in-stream status pushes carry a leading ACK
byte. Non-zero (the default) prefixes them; zero does not. It does not affect
solicited responses, which always carry an ACK. See
[§5](#5-status-acknack-and-in-stream-responses).

> `Comms/shimmer_bt_uart.c:941-945`; the flag is consumed at `:2529-2532` and
> defaulted to 1 by `ShimBt_resetBtResponseVars` (`:191-201`), which runs on
> every disconnect (`:2620`).

⚠️ **No Java constant exists for 0x A3** (`FW_ONLY`, [§4.1](#41-core)); the Java
driver's in-stream parser assumes the prefix is present. Hosts that disable the
prefix must be sure their own parser expects that.

#### `SET_DATA_RATE_TEST` (0xA4)

- **Request:** `[0xA4][enable]`
- **Response:** `[ACK]`, then a continuous stream of test packets while enabled

Test packet: `[0xA5][counter u32 LE]` — 5 bytes
(`DATA_RATE_TEST_PACKET_SIZE`), with a counter that increments once per
transmitted packet.

The ordering is deliberate and asymmetric: **stopping** takes effect *before* the
ACK is sent (and flushes the transmit buffer, so queued test packets are
discarded), while **starting** takes effect *after* the ACK has been queued, so
the host reliably sees the ACK first.

> `Comms/shimmer_bt_uart.c:1317-1327` (stop path), `:2326-2335` (start path),
> `ShimBt_loadTxBufForDataRateTest` at `:2942-2977`;
> `DATA_RATE_TEST_PACKET_SIZE` at `Comms/shimmer_bt_uart.h:258`.

Test packets are **not** ACK-prefixed, are **not** wrapped in
`INSTREAM_CMD_RESPONSE`, and carry **no CRC** regardless of the session CRC
mode. They saturate the link deliberately: on Shimmer3R the packets are written
straight to the UART, bypassing the transmit ring. Blocked while sensing. A
Shimmer3-only watchdog declares a blockage if the counter has not advanced for
more than 2 seconds (`ShimBt_checkForBtDataRateTestBlockage`, `Comms/shimmer_bt_uart.c:3145-3168`).

Send `[0xA4][0x00]` to stop. A disconnect also stops it
(`ShimBt_handleBtRfCommStateChange`, `Comms/shimmer_bt_uart.c:2611`).

#### `SET_FACTORY_TEST` (0xA8)

- **Request:** `[0xA8][testId]`
- **Response:** `[ACK]`, then **free-form human-readable text**

| `testId` | Test |
|---|---|
| `0` | `FACTORY_TEST_MAIN` |
| `1` | `FACTORY_TEST_LEDS` |
| `2` | `FACTORY_TEST_ICS` |
| `3` | `FACTORY_TEST_LED_STATES` |

> `Comms/shimmer_bt_uart.c:1328-1336`; the enum is `factory_test_t` in
> `Test/shimmer_test.h:20-27`, and `FACTORY_TEST_COUNT` (4) is the bound.

> **Caution.** The test's output is printed to the Bluetooth UART as plain text
> (`PRINT_TO_BT_UART`), **not** as protocol frames. Everything a host's command
> parser sees after the ACK is unframed diagnostic text of unpredictable length,
> which will desynchronise a state machine keyed on opcodes. Treat the link as
> text-mode until the device is reconnected. An out-of-range `testId` is
> silently ACKed with no test run and no output. Blocked while sensing.

#### `SET_FEATURE` (0xB7)

- **Request:** `[0xB7][feature][value]`
- **Response:** `[ACK]`, or `[NACK]` for an unrecognised `feature`

| `feature` | Name | Platforms | Effect |
|---|---|---|---|
| `0` | `FEATURE_NONE` | both | Disarms a pending reboot-on-disconnect and stops the event stream; on Shimmer3 also disables the RN4678 error LEDs. `value` ignored. Earlier firmware left an armed reboot armed, so on Shimmer3R this had no effect |
| `1` | `FEATURE_RN4678_ERROR_LEDS` | Shimmer3 only | Enables/disables the RN4678 error LEDs per `value`; silently ignored if the fitted module is not an RN4678 |
| `2` | `FEATURE_REBOOT_ON_DISCONNECT` | both | Arms (`value` non-zero) or disarms a one-shot soft reboot that fires when the host disconnects |
| `3` | `FEATURE_EVENT_STREAM` | both | Starts (`value` non-zero) or stops sending event channel records to this host ([§7.15](#715-event-channel)). Firmware without the event channel NACKs it |
| `4` | `FEATURE_LOG_START_NACK` | both | With `value` non-zero, a `START_LOGGING_COMMAND` or `START_SDBT_COMMAND` that cannot start a log is NACKed and starts nothing; with zero, or never set, it is ACKed ([§6.1](#61-the-six-startstop-commands)). For this connection only. Firmware without it NACKs it |

> `Comms/shimmer_bt_uart.c:1587-1624`; the enum at
> `Comms/shimmer_bt_uart.h:288-298`. On Shimmer3R, `feature = 1` reaches the
> final `else` and is **NACKed**, because the RN4678 branch is inside
> `#if defined(SHIMMER3)`.

> ⚠️ **Older firmware does not NACK it: it runs it.** `SET_FEATURE` came with
> the shared module (df58877, 2026-01-29): `LogAndStream_Shimmer3R_v1.00.052`
> and `LogAndStream_Shimmer3_v1.00.017`. Firmware before those drops the
> unknown 0xB7 byte without answering and takes each byte after it as a command
> of its own. `feature = 3` is then `GET_SAMPLING_RATE_COMMAND`, which it ACKs,
> and `value = 1` is `INQUIRY_COMMAND`. So an ACK from older firmware means
> nothing: gate `SET_FEATURE` on the firmware version before sending it.

`FEATURE_REBOOT_ON_DISCONNECT` exists so that a host can apply settings the
firmware only reads at boot — principally the EEPROM branding record's
advertising names ([§7.10](#710-daughter-card)) — without asking a user to
power-cycle the device by hand. The reboot cannot happen while the host is
connected, because the link has to drop for the Bluetooth module to re-read its
name. The request is strictly one-shot and is **skipped while sensing**, so an
armed reboot can never truncate an active recording; the flag is cleared either
way, so it never lingers into a later disconnect.

> `ShimBt_handleBtRfCommStateChange`, `Comms/shimmer_bt_uart.c:2637-2652`.

**Do not arm it for a Bluetooth module firmware update (Shimmer3R).** A host
can update the Shimmer3R's IF820 module over BLE, through the module's own OTA
firmware upgrade service; the MCU cannot reflash the module itself. Once the
module has verified a new image it resets onto it, which drops the link. With
reboot-on-disconnect armed, the MCU on the transparent data path (modules below
v1.4.17, which is every module shipped so far) sees that drop at once and
reboots. Its start-up powers the module off and on while the module is still
switching images, and the module comes back on its **old** image although the
update was accepted.

Shimmer3R firmware handles the module's restart itself instead. A module boot
after Bluetooth initialisation has finished - its boot event, its text boot
banner, or a framing error on the module UART when it comes back on another
baud - arms an RTC alarm, and the MCU reboots ten seconds after the last such
sign. That re-reads the module version, which the firmware reads only at boot,
selects the matching data path and re-provisions the module. Like
reboot-on-disconnect, the reboot is skipped while sensing. A deliberate stop or
restart of Bluetooth in the meantime (SD sync, the start-up baud retries)
supersedes it. Firmware without this keeps the old module version and
provisioning until the sensor is power-cycled.

> Shimmer3R platform code, not this repository, and **not yet at the pinned
> revision**: `shimmer3r-firmware` @ `52d8161b` — `BT_handleUnexpectedModuleBoot`,
> `BT_serviceModuleRestart` and `BT_rebootAfterModuleRestart` in
> `Shimmer_Driver/CYW20820/CYW20820.c`, the banner watcher and UART error
> callback in `Shimmer_Driver/CYW20820/hal_CYW20820.c`. Listed under
> [Still unverified](#still-unverified--not-found-in-code) until that change is
> on the firmware's `main` and pinned above.

#### `RESET_BT_ERROR_COUNTS` (0xB6)

- **Request:** `[0xB6]`
- **Response:** `[ACK]` on Shimmer3 with an EEPROM fitted, `[NACK]` otherwise

Clears the persistent Bluetooth error counters and writes the sensor-settings
page back to EEPROM. **NACKed on all Shimmer3R units** — the handler body is
`sendNack = 1` outside `#if defined(SHIMMER3)` — and on any Shimmer3 without an
EEPROM. The counters themselves are the `BT_ERROR_*` bit set at
`Comms/shimmer_bt_uart.h:326-336`.

> `Comms/shimmer_bt_uart.c:1570-1586`.

#### `RESET_TO_DEFAULT_CONFIGURATION_COMMAND` (0x5A)

- **Request:** `[0x5A]`
- **Response:** `[ACK]`

Replaces the entire configuration image with the firmware's compiled-in
defaults, flushes it to InfoMem, rebuilds the SD header and queues the SD
configuration file for rewrite. Calibration is untouched — use
`RESET_CALIBRATION_VALUE_COMMAND` ([§7.6](#76-calibration-dump-and-per-sensor-calibration))
for that. Blocked while sensing.

> `Comms/shimmer_bt_uart.c:1337-1343`; `ShimConfig_setDefaultConfig` at
> `Configuration/shimmer_config.c:151-240`, whose own
> `LogAndStream_infomemUpdate()` at `:239` is what persists the result.

The Shimmer-name default is `Shimmer_XXXX` with the last four MAC hex digits
substituted; the trial-ID default is `DefaultTrial`; the default sample rate is
51.2 Hz. Full default values are in
[SHIMMER3_CONFIGURATION_INFOMEM.md §11](SHIMMER3_CONFIGURATION_INFOMEM.md#11-defaults).

#### `DUMMY_COMMAND` (0xB5)

- **Request:** `[0xB5]`
- **Response:** **none** — not even an ACK

The receive state machine consumes the byte, re-arms for the next command byte,
and returns without scheduling any processing. It is the only command handled
entirely inside `ShimBt_dmaConversionDone`.

> `Comms/shimmer_bt_uart.c:599-602`.

Its purpose is to give a host a byte that is guaranteed to be swallowed without
side effects — useful for flushing a transport's write buffer or for padding.
Use `TEST_CONNECTION_COMMAND` ([§7.3](#73-device-status)) when you want an
answer.

Earlier firmware ran 0xB5 through the command path and ACKed it, as it did any
other command: Shimmer3 LogAndStream before v1.00.013 and Shimmer3R before
v1.00.046. Sent there while streaming, it produces a bare ACK, which a host can
take for the reply to a command of its own.

**Keeping an Android classic link out of sniff mode.** Android puts a classic
link into sniff mode, at an interval of about 0.5 s, once the phone has written
nothing to it for 5 s. Data arriving from the unit does not count. An RN4678
accepts sniff, holds the unit's data for 0.1 to 0.9 s each time, and the unit
drops samples meanwhile ([§7.12](#712-control-and-test) counts them as refused
while the radio held RTS). A host streaming over classic on Android should
write to the link more often than that:

- **0xB5** where the firmware swallows it silently;
- on earlier firmware, a command whose reply cannot be taken for an ACK, such
  as `GET_STATUS_COMMAND`. While streaming, its reply arrives as an in-stream
  response.

Two radios refuse sniff themselves and need no keep-alive:

- the RN42;
- a Shimmer3R whose IF820 module honours `SBTP` F=1
  ([§2.1](#21-classic-bluetooth-spp)). Infineon's test build 251 does, and the
  next public release is expected to.

The RN4678's own sniff setting is not a way round it. `SW,<H16>` (Microchip's
RN4678 command reference, DS50002506: §2.3.24 in revision B, §2.3.26 in
revision C) only lets the module put itself into sniff. Its default, 0000
("Disable Sniff mode"), is what the firmware leaves set, and RN4678 v1.00.5 and
v1.23 both accepted Android's sniff request at that setting.

A Windows PC with an Intel AX201 controller was not seen to put a streaming
link into sniff mode.

⚠️ **No Java constant exists for 0xB5** (`FW_ONLY`, [§4.1](#41-core)).

#### `GET_BT_TX_COUNTERS_COMMAND` (0xCD)

What happened to each streamed data packet since sensing last started. Any GET
answers this, on both platforms, while streaming or not. A data packet the
firmware cannot queue for the radio is dropped from the stream, though it is
still in the SD log ([§6.3](#63-interleaving)). These counters say why each one
was dropped, so a host or a test can tell samples the radio would not take
from samples the firmware lost by itself.

The response is `BT_TX_COUNTERS_RESPONSE` (0xCE) and 36 bytes, little-endian:

| Bytes | Type | Field |
|---|---|---|
| 0–3 | uint32 | Data packets queued for the radio |
| 4–7 | uint32 | Refused while the radio module held RTS, its flow-control line, or within 8 ms after it let go |
| 8–11 | uint32 | Refused with RTS low: no room in the queue |
| 12–15 | uint32 | Refused with RTS low: a command reply was held |
| 16–19 | uint32 | Times the module raised RTS |
| 20–23 | uint32 | Total time RTS was high, in 32768 Hz ticks |
| 24–25 | uint16 | Longest RTS-high span, in ticks, saturating at 0xFFFF (2 s) |
| 26–27 | uint16 | Most data packets refused in a row |
| 28–29 | uint16 | RTS-high spans under 4 ms |
| 30–31 | uint16 | RTS-high spans of 4–64 ms |
| 32–33 | uint16 | RTS-high spans of 64–256 ms |
| 34–35 | uint16 | RTS-high spans of 256 ms or longer |

The first four fields cover every data packet: queued plus the three kinds of
refusal is the number the firmware offered to the radio. A refusal within 8 ms
of RTS falling counts as an RTS refusal, because the queue is still full of
the hold's backlog then.

**Only Shimmer3 times RTS.** Its RTS interrupt reports each edge. Shimmer3R
has no such interrupt, so there the five RTS fields stay 0, and every refusal
counts as no room or a held reply.

All the counters reset when sensing starts, so read them after the stream
stops to cover the whole of it. A span that runs on past the read is counted
only when it ends.

> `Comms/shimmer_bt_uart.c` (`ShimBt_txCountersFill()` and the counters before
> it), `Sensing/shimmer_sensing.c` (where data packets are counted). On
> Shimmer3, `shimmer3-firmware` `Shimmer_Driver/RN4X/RN4X.c`
> (`BT_rtsInterrupt()`).

**Seen on the bench.** An RN4678 Shimmer3 drops data packets only while the
module holds RTS, and the module can hold it for 0.25–0.8 s. That is several
kilobytes at streaming rates, and no MCU queue can hold that much.

⚠️ **No Java constant exists for 0xCD or 0xCE** (`FW_ONLY`). Older firmware
ignores the command byte, so gate it on `GET_FW_VERSION_COMMAND`.

### 7.13 SD file transfer (Shimmer3R)

Eleven opcodes let a host walk the SD card and pull file content over the same
command channel. The design is deliberately **stateless on the host's behalf**:
the host walks the tree with `SD_LIST_DIR` and `SD_FILE_STAT`, then asks for
content one *window* at a time with `SD_FILE_READ`. Recovering from any
interruption is a fresh `SD_FILE_READ` from the last byte offset the host is sure
it holds. There is no session to re-establish.

> `Comms/shimmer_sd_file_transfer.h:1-22` states the design intent;
> `Comms/shimmer_sd_file_transfer.c` implements it. The host reference is
> `Extras/python_scripts/Shimmer_common/shimmer_comms_bluetooth.py:390-576`
> and `shimmer-web-sdk` `devices/shimmer3r/sdTransfer/protocol.ts`.

**Served on Shimmer3R only.** The opcodes are reserved protocol-wide, but every
handler sits behind `#if defined(SHIMMER3R)`. On Shimmer3 the command bytes fall
to the receive state machine's `default:` and are silently ignored — no ACK, no
NACK. Hosts must gate on `GET_FW_VERSION_COMMAND` and
`GET_DEVICE_VERSION_COMMAND`, not on probing.

> `Comms/shimmer_bt_uart.h:227-235`; the guarded arming cases at
> `Comms/shimmer_bt_uart.c:665-668, 701-704, 729-741`.

> **Opcode 0xCC is not a typo.** `SD_LIST_DIR_COMMAND` sits at `0xCC` while its
> response is `0xC1`, breaking the otherwise consecutive block, because the
> CYW20820's UART receive demultiplexer routes the EZ-Serial binary start-of-frame
> bytes `0x80`, `0xC0` and `0xD0` to the module's own parser rather than to the
> Shimmer command parser. `0xC0` would never have arrived. See
> [§2.3](#23-framing-guarantees-per-transport).

#### Access gate

Every command in this block is checked against the same gate before it acts, and
reports the verdict **in band** through a status byte rather than by timing out
or NACKing:

| Value | Constant | Meaning |
|---|---|---|
| `0x00` | `SD_FT_STATUS_OK` | Proceeding |
| `0x01`-`0x13` | — | Raw FatFs `FRESULT` code, passed through |
| `0xF0` | `SD_FT_STATUS_SD_UNAVAILABLE` | Docked, USB-C attached, the MCU does not own the card, no card, or a bad card |
| `0xF1` | `SD_FT_STATUS_BUSY` | Sensing, logging or streaming |
| `0xF2` | `SD_FT_STATUS_BAD_ARGS` | Path missing, empty, or longer than 96 bytes |

> `Comms/shimmer_sd_file_transfer.h:29-36`; `sdFtAccessCheck` in
> `Comms/shimmer_sd_file_transfer.c`.

The v1 policy is idle-only: transfers are served only when the device is not
sensing, logging or streaming, and the MCU owns the SD card (not docked, no
USB-C). If the card was powered down when the last Bluetooth session ended, the
gate performs a full card bring-up on first use, which costs a few hundred
milliseconds — so the first command of a session can be noticeably slower than
the rest.

#### Path arguments

Every path-bearing command carries the path length in its **last fixed argument
byte**, followed by that many ASCII bytes. Valid lengths are 1..96
(`SD_FT_MAX_PATH_LEN`). A length from 97 up to what `args[]` can still hold
(131 bytes less the fixed arguments: 130 for `SD_FILE_STAT_COMMAND` and
`SD_DELETE_COMMAND`, 127 for `SD_LIST_DIR_COMMAND`, 120 for
`SD_FILE_READ_COMMAND`) is received in full and then rejected. A zero length,
or a longer one, is not armed for: the command proceeds with whatever was
received, and any path bytes the host sends after it are parsed as commands.
Either way the handler reports `SD_FT_STATUS_BAD_ARGS` in its response — never
silence.

> `Comms/shimmer_bt_uart.c:515-534`; `sdFtCopyPathArg` in
> `Comms/shimmer_sd_file_transfer.c`.

#### `SD_LIST_DIR_COMMAND` (0xCC)

- **Request:** `[0xCC][startIdxLo][startIdxHi][maxEntries][pathLen][path × pathLen]`
- **Response:** `[ACK][0xC1][status][startIdx u16][entriesLen u16][nEntries][flags][entries…]`

`maxEntries` is clamped to 1..16 (`SD_FT_LIST_MAX_ENTRIES`); zero or oversized
becomes 16. The response header is 8 bytes including the opcode, then
`nEntries` variable-length entries:

| Offset in entry | Size | Field |
|---|---|---|
| 0 | 1 | `attr` — bit 0 `SD_FT_ATTR_DIR`, bit 1 `SD_FT_ATTR_NAME_TRUNCATED` |
| 1..4 | 4 | File size in bytes, `uint32_le` |
| 5..6 | 2 | FAT date, `uint16_le` |
| 7..8 | 2 | FAT time, `uint16_le` |
| 9 | 1 | `nameLen` |
| 10.. | `nameLen` | Name, ASCII, not null-terminated |

`flags` bit 0 means **more entries exist**: either `maxEntries` was reached or
the response hit its 240-byte budget. Page by re-issuing the command with
`startIdx` advanced by the `nEntries` already received. Names longer than 64
bytes (`SD_FT_LIST_NAME_MAX`) are truncated and flagged per entry. Dot entries
are skipped.

> `ShimSdFileTransfer_buildListDirRsp` and `ShimSdFileTransfer_stageListDir` in
> `Comms/shimmer_sd_file_transfer.c`; the 240-byte budget and its rationale at
> `Comms/shimmer_sd_file_transfer.c:30-35`, chosen so that ACK + response + 2
> CRC bytes stays under 253 and the same wire format could later serve
> Shimmer3's 133-byte response budget (`Comms/shimmer_sd_file_transfer.h:94-98`).

#### `SD_FILE_STAT_COMMAND` (0xC2)

- **Request:** `[0xC2][pathLen][path × pathLen]`
- **Response:** `[ACK][0xC3][status][size u32][fdate u16][ftime u16][attr]` — 11 payload bytes

On any failure the size, date and time fields are zero-filled and `status`
carries the reason.

#### `SD_FREE_SPACE_COMMAND` (0xC8)

- **Request:** `[0xC8]`
- **Response:** `[ACK][0xC9][status][freeKb u32][totalKb u32]` — 9 payload bytes

Both figures are in kilobytes, computed with 64-bit intermediates and saturated
at `0xFFFFFFFF` so a large exFAT card cannot overflow them. This command mounts
and interrogates the filesystem, so it can take seconds on a large card — the
Python reference allows a 20-second timeout
(`Extras/python_scripts/Shimmer_common/shimmer_comms_bluetooth.py:461`).

#### `SD_DELETE_COMMAND` (0xCA)

- **Request:** `[0xCA][pathLen][path × pathLen]`
- **Response:** `[ACK][0xCB][status]` — 1 payload byte

**Deletion is confined to the data directory.** The path must begin with
`data/` or `/data/` (case-insensitive), must name something inside it, and must
not contain `..`; anything else is `SD_FT_STATUS_BAD_ARGS`. Any cached read
handle is closed first, because FatFs with file locking enabled refuses to
unlink an open file (`FR_LOCKED`). `status` is otherwise the raw FatFs result —
`FR_OK` is `0`, which is also `SD_FT_STATUS_OK`.

> `sdFtIsDeletablePath` and `ShimSdFileTransfer_buildDeleteRsp` in
> `Comms/shimmer_sd_file_transfer.c`.

#### `SD_FILE_READ_COMMAND` (0xC4)

- **Request:** `[0xC4][offset u32][windowLen u32][blockPayloadLen u16][pathLen][path × pathLen]`
  — 11 fixed argument bytes, then the path
- **Immediate response:** `[ACK]` only

The window verdict then arrives **asynchronously**, as a run of data frames
followed by exactly one status frame. Nothing else is returned synchronously.

| Field | Meaning |
|---|---|
| `offset` | First byte of the file to send, `uint32_le` |
| `windowLen` | How many bytes to send, `uint32_le`. Saturates at the 32-bit end of the file |
| `blockPayloadLen` | Preferred payload bytes per data frame, `uint16_le` |
| `pathLen` / `path` | File to read |

`blockPayloadLen` is normalised: `0` becomes 512 (`SD_FT_BLOCK_PAYLOAD_DEFAULT`),
values below 64 become 64 (`SD_FT_BLOCK_PAYLOAD_MIN`), values above 1024 become
1024 (`SD_FT_BLOCK_PAYLOAD_MAX`), and the result is rounded **down to a multiple
of 4** so successive blocks keep the payload buffer aligned for FatFs's
whole-sector reads. The host reassembles from each frame's own length field, so
it is indifferent to the rounding.

> `ShimSdFileTransfer_startRead` in `Comms/shimmer_sd_file_transfer.c`; the
> constants at `Comms/shimmer_sd_file_transfer.h:55-57`.

Issuing a new `SD_FILE_READ_COMMAND` while a window is in flight **supersedes**
it: the old window is abandoned and a status frame with `SD_FT_XFER_SUPERSEDED`
is queued for the old session before the new one starts.

**Data frame** — `SD_FILE_DATA_RESPONSE` (0xC5):

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `0x8A` `INSTREAM_CMD_RESPONSE` |
| 1 | 1 | `0xC5` |
| 2 | 1 | `sessionId` |
| 3..4 | 2 | `seq`, `uint16_le`, zero-based within the window |
| 5..6 | 2 | `len`, `uint16_le`, payload bytes in this frame |
| 7..7+len-1 | `len` | Payload |
| 7+len | 2 | CRC-16, `uint16_le`, over bytes 0..6+len |

**Status frame** — `SD_FILE_STATUS_RESPONSE` (0xC6), 10 bytes:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `0x8A` |
| 1 | 1 | `0xC6` |
| 2 | 1 | `sessionId` |
| 3 | 1 | `SD_FT_XFER_*` status |
| 4..7 | 4 | `nextOffset`, `uint32_le` — the file offset to resume from |
| 8..9 | 2 | CRC-16, `uint16_le`, over bytes 0..7 |

| Status | Constant | Meaning |
|---|---|---|
| `0` | `SD_FT_XFER_WINDOW_COMPLETE` | The requested window was delivered in full |
| `1` | `SD_FT_XFER_EOF` | End of file reached before the window was filled |
| `2` | `SD_FT_XFER_HOST_ABORT` | `SD_TRANSFER_ABORT_COMMAND` was received |
| `3` | `SD_FT_XFER_SD_LOST` | Card became unavailable |
| `4` | `SD_FT_XFER_FS_ERROR` | Filesystem read error |
| `5` | `SD_FT_XFER_SUPERSEDED` | A newer `SD_FILE_READ_COMMAND` replaced this window |
| `6` | `SD_FT_XFER_DENIED` | Access gate refused, or the path was invalid |
| `7` | `SD_FT_XFER_NOT_FOUND` | File not found |

> `Comms/shimmer_sd_file_transfer.h:38-46,59-63` for the codes and frame lengths;
> frame assembly at `Comms/shimmer_sd_file_transfer.c:335-340` (status) and
> `:628-634` (data).

> **These frames are framed differently from every other response.** They carry
> **no leading ACK byte**, and their trailing CRC-16 is **always present and
> independent of `SET_CRC_COMMAND`** — it is computed by the transfer module
> itself, not by the response assembler, because a bulk transfer needs integrity
> checking whether or not the session negotiated a CRC. A host must therefore
> parse `0x8A 0xC5` and `0x8A 0xC6` as self-delimiting frames, using the
> `len` field, and must not apply its session-CRC expectations to them.

**Pacing and interleaving.** Data frames are pushed from a low-priority task
that copies only what fits in the Bluetooth transmit ring per pass, keeping 256
bytes (`SD_FT_TX_RESERVE`) free so command responses and status frames always
have room. Pacing is inherited from the UART transmit-complete interrupt and the
module's flow control; up to 4 blocks (`SD_FT_BLOCKS_PER_PASS`) are pushed per
task invocation before yielding. **Command responses can therefore appear
interleaved between data frames**, and a host must keep parsing command replies
throughout a transfer.

#### `SD_TRANSFER_ABORT_COMMAND` (0xC7)

- **Request:** `[0xC7]`
- **Response:** `[ACK]`, then a status frame with `SD_FT_XFER_HOST_ABORT`

Tears down the active window and queues the status frame so the host learns the
resume offset. Safe to send in any state — a no-op when no window is active,
in which case no status frame follows.

> `ShimSdFileTransfer_abort`, declared at
> `Comms/shimmer_sd_file_transfer.h:76-79`.

A Bluetooth disconnect drops the transfer **silently** — there is no link to
report on — so a reconnecting host must resume from its own last-known offset
rather than expecting a status frame
(`Comms/shimmer_bt_uart.c:2613-2614`).

### 7.14 SD sync

SD sync distributes a common time base across a group of units logging
autonomously to their own cards: one unit is the **centre**, the rest are
**nodes**, and the centre connects to each node in turn over classic Bluetooth
to hand it the centre's clock. The two opcodes below are that exchange. Full
timing behaviour is in `SDSync/shimmer_sd_sync.{h,c}` and is outside this
document's scope.

**Sync mode is exclusive.** While `syncEnable` is set in the configuration, the
firmware NACKs every command except `SET_SD_SYNC_COMMAND` and
`ACK_COMMAND_PROCESSED` — and, symmetrically, NACKs those two when
`syncEnable` is clear. The check is a single XOR at the top of
`ShimBt_processCmd`:

```c
if (storedConfigPtr->syncEnable ^ ShimBt_isCmdAllowedWhileSdSyncing(gAction))
{
  sendNack = 1;
}
```

> `Comms/shimmer_bt_uart.c:833-837`; `ShimBt_isCmdAllowedWhileSdSyncing` at
> `:3009-3012`.

A host connecting to a sync-enabled unit therefore cannot do anything at all —
not even read the firmware version. To configure such a unit, clear `syncEnable`
(InfoMem 217 bit 2) while it is not in sync mode. This is the single most
common cause of a device that "connects but NACKs everything".

#### Centre → node: `SET_SD_SYNC_COMMAND` (0xE0)

- **Request:** `[0xE0][flag][time × 8][crc × 1]` — 10 argument bytes
- **Response:** `[ACK][0xE1][flag]` from the node, assembled by the sync module

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | Status / flag byte (`SYNC_PACKET_FLG_IDX`) |
| 1..8 | 8 | Centre's clock, 32768 Hz ticks, little-endian (`SYNC_PACKET_TIME_IDX`) |
| 9 | 1 | CRC, 1 byte — **always present**, `BT_SD_SYNC_CRC_MODE` is fixed at `CRC_1BYTE_ENABLED` |

The argument count the parser arms is
`SYNC_PACKET_PAYLOAD_SIZE + BT_SD_SYNC_CRC_MODE` = 9 + 1 = 10, which is why
[§4.2](#42-sd--trial-configuration) shows it symbolically. The sync CRC is
independent of `SET_CRC_COMMAND` — this exchange is always CRC-protected.

> `Comms/shimmer_bt_uart.c:769-775` (arming, with `ShimSdSync_saveLocalTime()`
> called *before* anything else so the node's own clock is captured as close as
> possible to the moment the bytes arrived), `:1553-1569` (handler);
> `SDSync/shimmer_sd_sync.h:22,37-46`.

The handler reassembles the full packet — putting the opcode back in front of
the arguments — and hands it to the node routine. If the unit is not actually in
sync mode with a sync session running, it NACKs.

Two flag values are named: `SYNC_PACKET_RESEND` (`0x01`) and `SYNC_FINISHED`
(`0xFF`) (`SDSync/shimmer_sd_sync.h:63-64`).

Note that `SET_SD_SYNC_COMMAND` is **not** answered by the generic ACK path: the
common tail at `Comms/shimmer_bt_uart.c:1686` excludes it, because the reply is
built by the sync module instead.

#### Node → centre: `ACK_COMMAND_PROCESSED` carrying a command byte

The node's reply is an ACK **followed by a command byte and a flag** — the one
place in this protocol where `0xFF` is not a bare acknowledgement:

- **Node sends:** `[0xFF][0xE1][flag]`

The centre's receive state machine handles this by arming one argument byte after
an `0xFF`, and then, if that byte is `SD_SYNC_RESPONSE` (0xE1), arming one more
for the flag.

> `Comms/shimmer_bt_uart.c:544-560, 764-768` (the two-stage arming) and `:1657-1674`
> (the handler, which routes the flag to the centre routine). Outside sync mode
> a bare `ACK_COMMAND_PROCESSED` from the peer is NACKed (`:1669-1672`).

⚠️ **`SD_SYNC_RESPONSE` (0xE1) has no Java constant** (`FW_ONLY`,
[§4.2](#42-sd--trial-configuration)); the Java driver names `SET_SD_SYNC_COMMAND`
`ROUTINE_COMMUNICATION`, its original name. A host implementation does not
normally need either — sync is a device-to-device exchange, and a host's only
involvement is enabling or disabling it in the configuration.

### 7.15 Event channel

The event channel records the user button's and the TTL input's edges with their
own timestamps, in an event file beside each data file
([SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md)). A host can also take
the records live. It opts in for the connection, and every record is then sent
to it as well as written to the file.

**Opting in.** `SET_FEATURE` with `FEATURE_EVENT_STREAM`,
`[0xB7][0x03][value]` ([§7.12](#712-control-and-test)): a non-zero `value`
starts the stream, zero stops it. It is accepted while sensing.

- **It belongs to the connection.** It is cleared on connect, on disconnect and
  by `FEATURE_NONE`, so a host opts in again after every reconnection.
- **It does not enable an input.** The inputs are the ones configuration byte
  232 enables: button mode 4 or 5 for the button, bit 5 for the TTL input
  ([SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md) §1).
  `GET_EVENT_CHANNEL_STATUS_COMMAND` says which they are.
- **It arms the TTL input.** While a host is opted in, an enabled TTL input is
  armed whether or not anything is being logged, so a host that only streams
  still gets its edges. Button edges need no arming: in button modes 4 and 5
  they are recorded whether or not anything is being logged.

**Support.** Firmware without the event channel NACKs feature 3, since it is an
unknown feature id ([§5.2](#52-the-three-nack-preconditions)). Firmware older
than `SET_FEATURE` itself does not: it runs feature 3 as
`GET_SAMPLING_RATE_COMMAND` and ACKs it ([§7.12](#712-control-and-test)).
Neither answers `GET_EVENT_CHANNEL_STATUS_COMMAND`, an unknown byte to them.
`LogAndStream_Shimmer3R_v1.01.026` is the first Shimmer3R release with the
event channel, and no Shimmer3 release has it yet
([Appendix A](#appendix-a-firmware-version-gates)). The development builds
before a release report the previous release's version. So a host tells in two
steps:

1. The firmware version is `LogAndStream_Shimmer3R_v1.00.052` or
   `LogAndStream_Shimmer3_v1.00.017` or later, so it has `SET_FEATURE`.
   Otherwise there is no event channel, and nothing is sent.
2. An opt-out, `[0xB7][0x03][0x00]`, is ACKed. It changes nothing, since a
   connection starts opted out.

Of the hosts in [§9](#9-host-side-implementations), the web SDK's
`Shimmer3RClient` opts in, decodes the frames and asks for the status, and so
does this repository's bench script
([SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md) §6). The Java and C#
hosts do not yet.

> **Never parse these frames without opting in.** Released host parsers treat
> an `0x8A` subtype they do not know as a desync, which is why the firmware
> sends nothing unasked.

**Record frame** — `EVENT_RECORD_RESPONSE` (0xBB), 21 bytes:

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | `0x8A` `INSTREAM_CMD_RESPONSE` |
| 1 | 1 | `0xBB` |
| 2 | 1 | Record length, 16 |
| 3..18 | 16 | The record, laid out as in the event file ([SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md) §4.2) |
| 19..20 | 2 | CRC-16, `uint16_le`, over bytes 0..18 |

These frames are framed like the SD file transfer's (§7.13):

- **No leading ACK.**
- **An unconditional CRC.** It is computed the same way as the session CRC
  (seed `0xB0CA`, an odd length padded with one `0x00`, §3.3), whatever
  `SET_CRC_COMMAND` has selected, and the session CRC is not added.
- **A length.** Take the record length from byte 2, and skip any record bytes
  beyond the 16 you know.

> `ShimEvtRec_encodeBtFrame`, `Events/shimmer_event_record.c`; the CRC and the
> send in `btFlush`, `Events/shimmer_events.c`.

The record differs from the file's in two fields:

- **Sequence number.** It is the link's own: 0 at the opt-in, one more for each
  record. A gap is records the link lost because its queue was full. The event
  file still has them.
- **Dropped.** It counts the edges lost since the opt-in, not since the session
  started.

**Which records.** The first frame after an opt-in is an initial-state record
(type `0x02`, channel `0xFF`) at the opt-in time, with each input's state then.
After that, every edge (`0x01`) and overflow (`0x04`) record is sent. The
file's own initial-state, heartbeat and final records describe the file, so
they are not sent.

**Time.** A record's time is in RTC ticks, on the same clock as the data
packets: its low 24 bits line up with a packet's 3-byte timestamp
([SHIMMER3_STREAMING_DATA_FORMAT.md §2.1](SHIMMER3_STREAMING_DATA_FORMAT.md#21-the-timestamp)).

**Pacing.**

- **A frame never delays a reply.** A record is queued for the link when it is
  made and sent from `TASK_EVENT_CHANNEL`, the lowest-priority task. A frame
  goes into the transmit ring only if `BT_TX_REPLY_RESERVE` stays free and no
  reply is held ([§6.3](#63-interleaving)). Otherwise it waits for the ring's
  next transmit-complete.
- **The queue is small.** It holds 4 records on Shimmer3, where the transmit
  ring is 256 bytes and shared with the data, and 8 on Shimmer3R. Each pass of
  the task sends at most 1 frame on Shimmer3 and 8 on Shimmer3R.
- **Frames can arrive out of step with the data.** A frame can arrive after
  data packets sampled later than its edge. Order events by their time, not by
  arrival.
- **On Shimmer3 they go out as command responses, not as data.** The RN4678
  paths hold data back to group it, which would strand an event while nothing
  streams.

**Example.** The marker press from the event file's worked example
([SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md) §5), as the link's
second record:

```
8A BB 10  01 00 01 00 33 53 18 37 72 35 00 00 00 01 00 00  09 20
          type flags seq   time 0x357237185333     ch st dropped  CRC 0x2009
```

`Test/host/test_event_record.c` pins the encoder and CRC to these bytes.
`Extras/python_scripts/Bluetooth commands/test_event_stream.py` is a host that
opts in, decodes the frames and checks them on the bench
([SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md) §6).

#### `GET_EVENT_CHANNEL_STATUS_COMMAND` (0xB9)

- **Request:** `[0xB9]`
- **Response:** `[ACK][0xBA][status × 9]`

| Offset | Size | Field |
|---|---|---|
| 0 | 1 | Inputs enabled in the configuration: bit 0 button markers, bit 1 TTL |
| 1 | 1 | Bit 0: the event stream is on for this connection. Bit 1: an event file is open. Bit 2: the event file was stopped by an error, this session or the last. Bit 3: the TTL input is armed. Bit 4: the TTL input is switched off for a second after a flood |
| 2 | 1 | Each input's state now: bit 0 button, bit 1 TTL |
| 3..4 | 2 | `uint16_le`: the link's next sequence number |
| 5..6 | 2 | `uint16_le`: edges lost this session, the event file's dropped count |
| 7..8 | 2 | `uint16_le`: records the link lost since the opt-in, because its queue was full |

Bit 0 of byte 1 is the opt-in as asked for. The task applies it moments later,
so the sequence number may still be the previous link's.

> `ShimEvt_buildStatus`, `Events/shimmer_events.c`.

### 7.16 Firmware update (Shimmer3R)

Updating the firmware over Bluetooth, through the running firmware and the
boot stage. The full specification, written for host implementers, is
[SHIMMER3R_FIRMWARE_UPDATE_BLUETOOTH.md](SHIMMER3R_FIRMWARE_UPDATE_BLUETOOTH.md);
what differs from the rest of this protocol is:

- **A CRC-16 on the command.** Every update command ends in the CRC of
  [§3.3](#33-crc-modes) over the whole command, opcode included, low byte
  first. It is always there, whatever the reply CRC mode.
- **Fixed lengths.** No update command takes its length from the host
  (opcodes and lengths in [§4.7](#47-firmware-update-shimmer3r)), so a corrupted
  byte cannot leave the parser out of step ([§2.3](#23-framing-guarantees-per-transport)).
  `FWU_DATA_COMMAND` is always 56 bytes: 48 data bytes and a length field the
  unit checks after the CRC.
- **A NACK with a payload.** A command that fails its CRC-16 is answered
  `[NACK][0xED][status × 13][crc ...]`, with result 17 in the status. Every other
  update reply is `[ACK][0xEC][capability × 12][crc ...]` or
  `[ACK][0xED][status × 13][crc ...]`. A bare NACK means
  the command was refused before it reached the update: SD sync mode
  ([§5.2](#52-the-three-nack-preconditions)).

> `FwUpdate/BT_OTA/shimmer_fwu_bt.c`; the parser and dispatcher cases in
> `Comms/shimmer_bt_uart.c` (`ShimBt_dmaConversionDone`, `ShimBt_processCmd`,
> `ShimBt_sendRsp`).

## 8. Connection session workflow

### 8.1 What a connect and a disconnect reset

Several things are per-connection state, not configuration, and a host must
re-establish them every time the link comes up.

| Reset on connect | Reset on disconnect | Detail |
|---|---|---|
| Receive parser | Receive parser (Shimmer3) | `gAction` set to an unsupported value, `waitingForArgs` cleared (`ShimBt_resetBtRxVariablesOnConnect`, `Comms/shimmer_bt_uart.c:203-209`). On Shimmer3 the receive DMA is also re-armed for one byte, if it was armed, so a command the old link left half-received does not take the new link's first bytes as its arguments; firmware up to v1.01.006 left it counting. Shimmer3 also does this on a disconnect, because on a classic link with status strings the connect is announced only by a status string, which a DMA still counting would swallow. A status string the module is part-way through is left to finish, since the module sends it without a break. A byte that completes the armed transfer while the DMA is being stopped is still serviced: firmware up to v1.01.011 masked its interrupt there and left the receive off for good, which on an RN4678 classic link made the device silent to every later connection until reset |
| — | CRC mode | Forced to `CRC_OFF` (`:2618`) |
| — | ACK prefix for pushes | Back to on (`ShimBt_resetBtResponseVars`, `:2620`) |
| — | Streaming | Stopped unconditionally (`:2609`) |
| — | Data-rate test | Stopped (`:2611`) |
| — | SD file transfer | Dropped silently (`:2614`) |
| — | Transmit ring | Cleared (`:2616`) |
| Event stream opt-in | Event stream opt-in | Off, and its queue dropped (`ShimEvt_setBtStream(0)`; [§7.15](#715-event-channel)). Reset on connect too, so a link the firmware never saw drop does not carry it over |
| Log-start NACK opt-in | Log-start NACK opt-in | Off (`ShimBt_setLogStartNack(0)`; [§6.1](#61-the-six-startstop-commands)). Reset on connect too, for the same reason: a host that has not opted in must never get the NACK |

The two columns are the two branches of `ShimBt_handleBtRfCommStateChange`
(`Comms/shimmer_bt_uart.c:2547-2653`), which each platform calls when its
Bluetooth module reports the link coming up or going down. Nothing in the
configuration image is affected.

> The platform call sites are `shimmer3r-firmware` `Core/Src/main.c:746-760`
> (`setBtConnectionState`, fed by the module's connected event and its
> connection pins), and `shimmer3-firmware` `main.c:502, 510` (the connection-pin
> interrupt) and `Shimmer_Driver/RN4X/RN4678.c` (the module's status strings).

**The session settings reset on a disconnect, not on a connect.** After a
disconnect the firmware saw, nothing in the right-hand column survives, so a host
that wants a CRC must ask again. But a host can reconnect over a link the
firmware never saw drop. On iOS, `cancelPeripheralConnection` does not guarantee
that the physical link goes down, and Web Bluetooth's `disconnect()` keeps it up
while anything else on the host is using the device. In that case none of the
right-hand column has happened. The device keeps the previous session's CRC mode
and ACK prefix, and a stream or data-rate test that was running is still running.
That is why [§8.2](#82-recommended-session-sequence) allows a CRC reset before
the version reads.

### 8.2 Recommended session sequence

```
connect
  |
  +-- SET_CRC_COMMAND mode 0          0x8B   optional: clears a CRC left by an unseen drop
  +-- GET_DEVICE_VERSION_COMMAND      0x3F   generation: fixes inquiry + channel vocabulary
  +-- GET_FW_VERSION_COMMAND          0x2E   feature gates (Appendix A)
  +-- SET_CRC_COMMAND mode 1 or 2     0x8B   optional, and only after the version is known
  +-- SET_FEATURE 4, 1                0xB7   optional: NACK a refused log start (§6.1)
  |
  +-- GET_INFOMEM_COMMAND × 3         0x8E   offsets 0, 128, 256 - the whole configuration
  +-- GET_CALIB_DUMP_COMMAND × n      0x9A   from offset 0; length comes from the first 2 bytes
  +-- GET_PRESSURE_CALIBRATION_...    0xA7   fitted barometer + its coefficients
  +-- GET_DAUGHTER_CARD_ID_COMMAND    0x66   expansion board identity
  |
  +-- … configuration writes, if any …
  |
  +-- GET_INFOMEM_COMMAND × 3         0x8E   READ BACK - the firmware may have corrected you
  +-- INQUIRY_COMMAND                 0x01   channel order and count, AFTER the last write
  |
  +-- START_STREAMING_COMMAND         0x07
  +-- GET_STATUS_COMMAND              0x72   confirm bit 4 - the ACK did not mean "started"
  |
 data packets …
```

The ordering constraints, all of which have been established earlier in this
document, are:

1. **Device version before anything that depends on payload shape.** The inquiry
   response's fixed part is 8 bytes on Shimmer3 and 11 on Shimmer3R, so a host
   cannot even locate `numberOfChannels` without it ([§7.1](#71-inquiry)).
2. **Firmware version before optional features.** An unrecognised command byte
   produces no reply at all, so probing is not a viable substitute
   ([§2.3](#23-framing-guarantees-per-transport)).
3. **A CRC is turned on only after the version read**, so the version exchange
   itself is not subject to a CRC the host has not confirmed the firmware
   supports. **A reset to off (mode `0`) may go first, and a host that sends one
   should keep it.** After a link drop the firmware did not see, the device still
   has the previous session's mode
   ([§8.1](#81-what-a-connect-and-a-disconnect-reset)), and the version replies
   would carry its CRC bytes. The reset is safe before the version is known. Mode
   `0` means off in every release that has the command, and the ACK is built
   after the new mode is applied, so it is a bare `0xFF` whatever mode was in
   force ([§7.12](#712-control-and-test)). A release without the command discards
   both bytes unanswered ([§2.3](#23-framing-guarantees-per-transport)), which
   costs the host one response timeout ([§8.4](#84-timeouts-and-error-recovery)).
   Over BLE that never happens: every release without the command is either
   classic-Bluetooth-only or answers no host command at all.

   > Shimmer3 LogAndStream has served `0x8B` since 2015 (`shimmer3-firmware`
   > `392f693`), and its first BLE-capable module, the RN4678, appears in 2023
   > (`372a4de`). Shimmer3R answered no host command at all before the commit
   > that added `0x8B` (`shimmer3r-firmware` `39041ebe`).
4. **`INQUIRY_COMMAND` last, after every write** ([§6.2](#62-fixing-the-packet-layout)).
5. **Read back after every write.** The whole-image correction pass runs on each
   InfoMem chunk and each single-setting write, and every setter clamps silently
   ([§7.5](#75-infomem), [§7.8](#78-sensor-settings)).
6. **Confirm a start with the status bits**, because the start commands are
   conditional ([§6.1](#61-the-six-startstop-commands)).

For comparison, the Java driver's own connect state machine runs: a reset of its
own record of the CRC mode to off, a dummy sampling-rate read to flush the write
buffer, then
`readShimmerVersionNew()`; on the Shimmer3 path it reads the configuration bytes
and pressure coefficients if `getFirmwareVersionCode() >= 6`, else falls back to
reading each setting individually; then the LED command, and — each behind its
version gate — the status, the battery and the Bluetooth version string; then the
calibration dump; and finally either a fixed-configuration write or
`inquiry()`.

> `bluetooth/ShimmerBluetooth.java:2547-2562` (`initialize`) and `:2629-2753`
> (`initializeShimmer3` and the `initializeShimmer3or3R` it calls). The CRC step
> sends nothing to the device: `resetCurrentCrcMode` (`:5014-5016`) changes only
> what the driver expects, so the driver assumes the firmware saw the last
> disconnect. The driver sends `SET_CRC_COMMAND` only after the version read, and
> only for firmware version code 8 or later (`writeBtCommsCrcMode`, `:4964-4970`,
> called at `:2646-2647`).

Note one hardware-driven exception the Java driver encodes: it skips the
calibration-dump read on a **docked Shimmer3**, because that platform cannot
reach its SD card while docked. Shimmer3R can, so the read proceeds there.

> `bluetooth/ShimmerBluetooth.java:2723-2728`.

### 8.3 What must be re-read after a write

| After writing | Re-read |
|---|---|
| Any single setting (`0x05`, `0x08`, `0x09`, `0x0E`, `0x21`, `0x37`…) | The matching `GET`, because the value is clamped |
| Any InfoMem chunk (`0x8C`) | All three InfoMem pages, because the correction pass is whole-image |
| Anything that changes the enabled sensor set or a range | `INQUIRY_COMMAND` |
| A calibration block (`0x11`…`0xB1`) or dump chunk (`0x98`) | `GET_CALIB_DUMP_COMMAND`, or the matching per-sensor `GET` |
| `SET_CENTER_COMMAND` (`0x76`) | `GET_TRIAL_CONFIG_COMMAND`, **not** `GET_CENTER_COMMAND` ([§7.7](#77-sd-logging-and-trial-configuration)) |
| `SET_SHIMMERNAME_COMMAND` (`0x79`) with a blank value | `GET_SHIMMERNAME_COMMAND` — the firmware substitutes a default |
| Anything, before disconnecting | Consider `UPD_SDLOG_CFG_COMMAND` (`0x9C`) so the card is updated |

### 8.4 Timeouts and error recovery

- **Always use a response timeout**, even on a reliable transport. Two
  situations produce no reply at all: an unknown command byte, and an
  out-of-bounds `SET_INFOMEM_COMMAND` ([§5.2](#52-the-three-nack-preconditions)).
- **On a suspected desynchronisation**, disconnect and reconnect, discard
  everything received, then probe with `TEST_CONNECTION_COMMAND` (0x96). Waiting
  does not help: the firmware has no receive timeout
  ([§2.3](#23-framing-guarantees-per-transport), point 4, which also covers
  Shimmer3 firmware up to v1.01.006, where a reconnect is not enough). Do not
  send arbitrary filler bytes: on a Shimmer3 with module status strings enabled
  a stray `0x25` puts the parser into status-string mode.
- **Over BLE to a Shimmer3 up to v1.01.006, wait about 8 s after connecting
  before the first `SET_INFOMEM_COMMAND`, and read the configuration back
  after writing it.** A connection-parameter status string from the radio that
  arrives during the flash write desynchronises the parser
  ([§2.1](#21-classic-bluetooth-spp)).
- **A command that timed out may still have run (Shimmer3 with an RN4678).**
  A connection whose `%RFCOMM_OPEN%` the firmware missed carries out the host's
  commands but sends no replies ([§2.1](#21-classic-bluetooth-spp)). It
  happens up to v1.01.011, mostly while the device is logging. Before
  repeating a command that changes state, such as `START_LOGGING_COMMAND` or
  `STOP_LOGGING_COMMAND`, reconnect and read `GET_STATUS_COMMAND`. Opting in
  with `FEATURE_LOG_START_NACK` doesn't flag a repeat: a start that ran left a
  log running, and a start sent while a log runs is ACKed
  ([§6.1](#61-the-six-startstop-commands)).
- **Correlate replies by response opcode, not by counting ACKs.** Unsolicited
  status pushes carry a leading `0xFF` by default
  ([§5.4](#54-in-stream-responses)), and 0x5D on unsupported hardware emits a
  spurious second `0xFF` ([§7.6](#76-calibration-dump-and-per-sensor-calibration)).
- **A device that NACKs every command, including `GET_FW_VERSION_COMMAND`, is in
  SD sync mode.** Clear `syncEnable` in the configuration
  ([§7.14](#714-sd-sync)).

## 9. Host-side implementations

Four host implementations of this protocol exist. All four speak the same bytes;
they differ in coverage and in where their opcode vocabulary lives.

| Implementation | Repository | Opcode registry | Coverage |
|---|---|---|---|
| **Python** (reference) | `Extras/python_scripts/` in this repository | `Shimmer_common/shimmer_comms_bluetooth.py` — the `BtCmds` class | Configuration and calibration paging, SD file transfer, dock link. Deliberately small and readable |
| **Java / Android** | `Shimmer-Java-Android-API` | `bluetooth/ShimmerBluetooth.java` — a `BtCommandDetails` map keyed by opcode, carrying each command's expected response opcode and payload length | The most complete: full connect state machine, calibration maths, channel parsing, per-version feature gates |
| **TypeScript (web)** | `shimmer-web-sdk` | `devices/shimmer3r/constants.ts`, `devices/shimmer3/protocol.ts`, `devices/shimmer3r/sdTransfer/protocol.ts` | Web Bluetooth and Web Serial. Covers 178 of the 197 named opcodes; the gaps are deliberate ([§4.1](#41-core), `SDK_MISSING`) |
| **C# (.NET)** | separate Shimmer distribution | — | Windows desktop applications |

**Where they disagree, the firmware wins.** This document records the
disagreements as `⚠️` notes; they are:

| Disagreement | Firmware behaviour | Section |
|---|---|---|
| `DERIVED_CHANNEL_BYTES_RESPONSE` 0x6E length | 8 payload bytes; the Java registry declares 3 | [§7.11](#711-derived-channels) |
| Calibration-dump argument order | `[len][offsetLo][offsetHi]`; the firmware's *own comments* say otherwise | [§7.6](#76-calibration-dump-and-per-sensor-calibration) |
| 27 opcodes with no Java constant | Served; the driver simply never named them | [§4](#4-opcode-table) (`FW_ONLY`) |
| 13 opcodes named only by Java | Not defined by this firmware | [Appendix B](#appendix-b-java-only-and-legacy-opcodes) |
| 45 opcodes with a different Java name | Same byte, legacy name | [§4](#4-opcode-table) |

The 45 name aliases are almost entirely the pre-Shimmer3R vocabulary — the Java
driver still calls the wide-range accelerometer's range `ACCEL_SENSITIVITY`, the
configuration setup bytes `CONFIG_BYTE0`, and the generic `WR_*` commands
`LSM303DLHC_*`. The [§4](#4-opcode-table) tables carry **both** names rather than
treating either as canonical, because a host maintainer reading Java source and a
host maintainer reading firmware source both need to find the row.

## 10. Important boundaries

This document covers the **Shimmer3 / Shimmer3R LogAndStream command-and-control
protocol** over classic Bluetooth SPP, BLE and the dock serial link.

It does **not** define:

- the streaming packet and channel encodings — see
  [SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md);
- the configuration byte layout — see
  [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md);
- the calibration blob's internal structure or the calibration maths — see
  [SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md);
- the SD card's file and header format;
- the SD-sync timing algorithm (only its two opcodes,
  [§7.14](#714-sd-sync));
- the firmware update process;
- BtStream and SDLog, which share opcode numbers but differ in behaviour
  ([§1](#1-overview)).

### 10.1 What the protocol does not provide

These are absences by design, and a host implementation has to compensate for
each of them.

- **No framing.** No length prefix, no delimiter, no escape, no start-of-frame
  byte, in either direction. Both sides must agree on every argument count and
  every response length. [§2.3](#23-framing-guarantees-per-transport)
- **No negative acknowledgement of an unknown opcode.** An unrecognised command
  byte is silently discarded, so a host cannot discover capability by probing and
  must gate on `GET_FW_VERSION_COMMAND`.
  [§2.3](#23-framing-guarantees-per-transport)
- **No error reporting for a clamped value.** Out-of-range arguments are replaced
  with a hard-coded fallback and ACKed as if accepted.
  [§5.2](#52-the-three-nack-preconditions)
- **No atomic multi-byte configuration write.** The 512-byte configuration image
  is written 128 bytes at a time, and the whole-image correction pass runs after
  *each* chunk, so intermediate states are visible to the firmware's own
  validation. There is no transaction and no rollback.
  [§7.5](#75-infomem)
- **No flow control from the host.** The host cannot ask the device to pause. If
  it cannot keep up, the device's transmit ring fills and the firmware discards
  data packets that will not fit rather than stalling its sampling loop.
  Command replies are kept and sent late instead.
  [§6.3](#63-interleaving)
- **No retransmission.** CRC modes let a host *detect* corruption
  ([§3.3](#33-crc-modes)); nothing in the protocol lets it request a resend. The
  only recovery is to reissue the command. The SD file transfer is the exception
  that proves the rule: it was given an explicit resume-by-offset design
  precisely because no general mechanism exists.
  [§7.13](#713-sd-file-transfer-shimmer3r)
- **No notification when the packet layout changes.** `INQUIRY_COMMAND` returns a
  snapshot, and a data packet does not describe its own contents.
  [§6.2](#62-fixing-the-packet-layout)
- **No sequence numbers or command identifiers.** Replies are correlated by
  response opcode and by the fact that the firmware processes one command at a
  time. A host must not pipeline commands whose replies it could not tell
  apart.
- **No authentication or encryption at the protocol layer.** Link security is
  whatever the Bluetooth pairing provides.

### 10.2 Commands rejected while sensing

43 commands are NACKed whenever `shimmerStatus.sensing` is set — that is,
whenever the device is streaming, logging, or both. The list is effectively
"every write that could change what a sample means", which is exactly the
property that makes a stream parseable: the layout a host fixed with
`INQUIRY_COMMAND` cannot change under it.

Grouped by what they would have changed:

| Group | Opcodes |
|---|---|
| Sample rate and enabled sensors | `0x05`, `0x08` |
| Configuration setup bytes | `0x0E` |
| Wide-range accel | `0x09`, `0x40`, `0x43`, `0x46` |
| Gyroscope | `0x49`, `0x4C` |
| Magnetometer | `0x37`, `0x3A` |
| Alternative accel / mag | `0x4F`, `0xAC`, `0xB2` |
| Pressure, GSR, expansion power | `0x52`, `0x21`, `0x5E` |
| ExG registers | `0x61` |
| Daughter card | `0x64`, `0x67` |
| Bluetooth baud (NACKs regardless, and is also blocked here) | `0x6A` |
| Derived channels | `0x6D` |
| Trial configuration and identity | `0x73`, `0x76`, `0x79`, `0x7C`, `0x7F`, `0x82`, `0x85` |
| Whole configuration image | `0x8C` |
| Calibration writes | `0x11`, `0x14`, `0x17`, `0x1A`, `0xA9`, `0xAF`, `0x98`, `0x9B` |
| Resets | `0x5A`, `0x5B` |
| SD configuration file rewrite | `0x9C` |
| Test modes | `0xA4`, `0xA8` |

> `ShimBt_isCmdBlockedWhileSensing`, `Comms/shimmer_bt_uart.c:3014-3070`, which
> carries the opcode number beside each `case` label. The **Blocked while
> sensing** column of the [§4](#4-opcode-table) tables is extracted from the same
> function and is the authoritative per-opcode answer.

**Everything not on that list is permitted while sensing** — every `GET`, the
start/stop commands, `SET_CRC_COMMAND`, `SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE`,
`SET_FEATURE`, `SET_CHARGE_STATUS_LED_COMMAND`, `RESET_BT_ERROR_COUNTS`,
`TOGGLE_LED_COMMAND` and, notably, **`SET_RWC_COMMAND`**. A clock set is
accepted mid-recording, but it takes effect only when streaming and logging
have both stopped, so it never moves a running session's timeline
([§7.7](#77-sd-logging-and-trial-configuration)).

The Shimmer3R SD file-transfer commands are not on the blocked list either, but
they are gated separately and in band: their access check reports
`SD_FT_STATUS_BUSY` (`0xF1`) while sensing, logging or streaming
([§7.13](#713-sd-file-transfer-shimmer3r)).

## Appendix A. Firmware version gates

Host software gates optional protocol and layout features on the firmware
version reported by `GET_FW_VERSION_COMMAND`. The **host gate** column is the
normative answer for host authors: it names the Java driver predicate and the
LogAndStream version threshold it applies.

The final column is corroborating evidence only, obtained by locating the commit
that changed the corresponding firmware symbol earliest (`git log -S`) and taking
the earliest release tag per lineage that contains it. Read it with four
caveats:

- **`≤` means inconclusive.** The introducing commit predates that lineage's
  first tag, so the tag shown is merely the earliest tag that exists — the
  feature is at or before it. Old releases were tagged sparsely.
- **A symbol's earliest commit can be a rename, not the feature's birth.** Where
  the date is much later than the host threshold suggests, the symbol was
  probably renamed or moved into the shared module at that commit.
- **A symbol can also be older than the feature.** `usbPluggedIn` was set
  internally from `LogAndStream_Shimmer3R_v1.00.019` (shimmer3r-firmware
  d1f311cf, 2025-02-28), five releases before the second status byte began to
  carry it. The second-status-byte row therefore keys on
  `ShimBt_assembleStatusBytes`, the function that started sending it.
- **Tag lineages are separate product lines.** `LogAndStream_Shimmer3`,
  `LogAndStream_Shimmer3_BLE`, `LogAndStream_Shimmer3R` and the legacy
  unprefixed `LogAndStream` version numbers are not comparable with each other.

Release provenance is taken from the two platform repositories. The shared
module's own history begins when it was extracted, so its tags date the
extraction rather than the feature; it is consulted only for features that
exist nowhere else, which are exactly the ones added after the extraction.

| Area | Feature | Host gate / threshold | Firmware symbol | Earliest release tag containing the introducing commit |
|---|---|---|---|---|
| Status response | status bit 7 carries the red-LED toggle state | `isSupportedRedLedStateInStatus`<br>LogAndStream 0.7.10 | `toggleLedRedCmd` | Shimmer3: `LogAndStream_Shimmer3_BLE_v0.16.011`, `LogAndStream_Shimmer3_v1.00.003` (introducing commit c42e0f6, 2024-10-07)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 65aa6176, 2023-11-09) |
| Status response | status bits 6 and 5 carry SD bad-file / SD-inserted | `isSupportedSdInfoInStatus`<br>LogAndStream 0.7.12 | `sdBadFile` | Shimmer3: `LogAndStream_Shimmer3_BLE_v0.16.012`, `LogAndStream_Shimmer3_v1.00.003` (introducing commit ed662e8, 2024-11-05)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 42a86589, 2024-11-05) |
| Status response | status bit 2 carries "real-world clock has been set" | `isSupportedRtcStateInStatus`<br>LogAndStream 0.7.14 | `RTC_isRwcTimeSet` | Shimmer3: `LogAndStream_Shimmer3_BLE_v1.00.000`, `LogAndStream_Shimmer3_v1.00.003` (introducing commit e501346, 2025-06-30)<br>Shimmer3R: `LogAndStream_Shimmer3R_v1.00.027` (introducing commit b4964c95, 2025-06-30) |
| Status response | status byte 1 bits 1-2 carry audio recording and audio fault | _no Java predicate_; web SDK `shimmer3RRecordsAudio`<br>LogAndStream 1.1.26 (Shimmer3R); a build reporting 1.1.25 is asked with `GET_AUDIO_STATUS_COMMAND` | `ShimAudio_statusBits` | shared module: `LogAndStream_Shimmer3R_v1.01.026` (introducing commit e3cedf1, 2026-11-02) |
| Status response | a SECOND status byte carrying USB-plugged-in | `isSupportedUSBPluggedInStatus`<br>LogAndStream 1.0.24 (Shimmer3R) | `ShimBt_assembleStatusBytes` | shared module: `LogAndStream_Shimmer3R_v1.00.024` (introducing commit 8377afc, 2025-06-04) |
| Commands | GET_BT_VERSION_STR_COMMAND (Bluetooth module firmware string) | `isSupportedBtFwVerRequest`<br>_no version threshold (hardware-keyed or unconditional)_ | `GET_BT_VERSION_STR_COMMAND` | Shimmer3: ≤ `LogAndStream_Shimmer3_BLE_v0.15.003`, ≤ `LogAndStream_Shimmer3_v0.15.000` (introducing commit 372a4de, 2023-02-08)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| Commands | GET_STATUS_COMMAND | `isSupportedBtStatusRequest`<br>LogAndStream 0.5.2 (Shimmer3) | `GET_STATUS_COMMAND` | Shimmer3: ≤ `LogAndStream_Shimmer3_BLE_v0.15.003`, ≤ `LogAndStream_Shimmer3_v0.15.000`, ≤ `LogAndStream_v0.8.0` (introducing commit 8b7e616, 2014-07-22)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| Commands | GET_VBATT_COMMAND | `isSupportedBtBatteryRequest`<br>LogAndStream 0.5.9 (Shimmer3) | `GET_VBATT_COMMAND` | Shimmer3: ≤ `LogAndStream_Shimmer3_BLE_v0.15.003`, ≤ `LogAndStream_Shimmer3_v0.15.000`, ≤ `LogAndStream_v0.8.0` (introducing commit 15dd04c, 2016-02-11)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| Commands | UPD_SDLOG_CFG_COMMAND (rewrite the SD config file after an InfoMem write) | `isBtMemoryUpdateCommandSupported`<br>_no version threshold (hardware-keyed or unconditional)_ | `UPD_SDLOG_CFG_COMMAND` | Shimmer3: ≤ `LogAndStream_Shimmer3_BLE_v0.15.003`, ≤ `LogAndStream_Shimmer3_v0.15.000`, ≤ `LogAndStream_v0.8.0` (introducing commit 5eae006, 2016-09-16)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| Calibration | GET/SET/UPD_CALIB_DUMP_COMMAND and the calibration-dump blob | `isSupportedCalibDump`<br>_no version threshold (hardware-keyed or unconditional)_ | `SET_CALIB_DUMP_COMMAND` | Shimmer3: ≤ `LogAndStream_Shimmer3_BLE_v0.15.003`, ≤ `LogAndStream_Shimmer3_v0.15.000`, ≤ `LogAndStream_v0.8.0` (introducing commit 5eae006, 2016-09-16)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| Commands | SD logging commands | `isSupportedSdCardAccess`<br>_no version threshold (hardware-keyed or unconditional)_ | `START_LOGGING_COMMAND` | Shimmer3: ≤ `LogAndStream_Shimmer3_BLE_v0.15.003`, ≤ `LogAndStream_Shimmer3_v0.15.000`, ≤ `LogAndStream_v0.8.0` (introducing commit 15dd04c, 2016-02-11)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| Dock | configuration over the dock UART | `isSupportedConfigViaUart`<br>_no version threshold (hardware-keyed or unconditional)_ | — | _no firmware symbol identified_ |
| Dock | real-world clock set over the dock UART | `isSupportedRtcConfigViaUart`<br>_no version threshold (hardware-keyed or unconditional)_ | — | _no firmware symbol identified_ |
| InfoMem | the MPL/9-DoF fusion calibration block | `isSupportedMpl`<br>_no version threshold (hardware-keyed or unconditional)_ | `NV_MPL_GYRO_CALIBRATION` | Shimmer3: ≤ `LogAndStream_Shimmer3_BLE_v0.15.003`, ≤ `LogAndStream_Shimmer3_v0.15.000`, ≤ `LogAndStream_v0.8.0` (introducing commit 00425d6, 2015-03-30)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| InfoMem | derived-channel bytes 3..7 at InfoMem 118-122 (8 bytes total, not 3) | `isSupportedEightByteDerivedSensors`<br>LogAndStream 0.7.1 | `NV_DERIVED_CHANNELS_3` | Shimmer3: ≤ `LogAndStream_Shimmer3_BLE_v0.15.003`, ≤ `LogAndStream_Shimmer3_v0.15.000`, ≤ `LogAndStream_v0.8.0` (introducing commit d97bbd6, 2017-05-24)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| SD header | the expansion-board id in the SD file header | `isSupportedExpansionBrdIdInSdHeader`<br>LogAndStream 0.6.13 | — | _no firmware symbol identified_ |
| Commands | SET_FEATURE (runtime feature toggles) | — | `SET_FEATURE` | shared module: `LogAndStream_Shimmer3R_v1.00.052`, `LogAndStream_Shimmer3_v1.00.017` (introducing commit df58877, 2026-01-29). The earlier Shimmer3R match, 52bb8f0e, is the USB stack's `USB_REQ_SET_FEATURE` |
| Commands | SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE | — | `SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE` | Shimmer3: `LogAndStream_Shimmer3_BLE_v0.16.001`, `LogAndStream_Shimmer3_v0.15.004` (introducing commit 25ae95d, 2023-02-17)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| Commands | SET_CRC_COMMAND (response CRC modes) | — | `SET_CRC_COMMAND` | Shimmer3: ≤ `LogAndStream_Shimmer3_BLE_v0.15.003`, ≤ `LogAndStream_Shimmer3_v0.15.000`, ≤ `LogAndStream_v0.8.0` (introducing commit 392f693, 2015-03-30)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| Calibration | GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND (sensor-agnostic pressure coefficients) | — | `GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND` | Shimmer3: `LogAndStream_Shimmer3_BLE_v0.16.006`, `LogAndStream_Shimmer3_v1.00.003` (introducing commit a5151db, 2024-07-08)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 707d1387, 2024-07-01) |
| Calibration | alternative accel / alternative mag calibration commands | — | `SET_ALT_ACCEL_CALIBRATION_COMMAND` | Shimmer3: `LogAndStream_Shimmer3_BLE_v0.16.013`, `LogAndStream_Shimmer3_v1.00.003` (introducing commit 6459f66, 2024-12-12)<br>Shimmer3R: `LogAndStream_Shimmer3R_v1.00.005` (introducing commit 15947690, 2024-11-28) |
| SD transfer | SD file transfer over Bluetooth (Shimmer3R) | — | `SD_FILE_READ_COMMAND` | shared module: `LogAndStream_Shimmer3R_v1.01.009` (introducing commit 71d283f, 2026-08-18) |
| Commands | `FEATURE_LOG_START_NACK` (opt-in NACK for a refused log start) | — | `FEATURE_LOG_START_NACK` | shared module: _not yet released_ (DEV-1701). Older firmware with `SET_FEATURE` NACKs feature 4 |
| Event channel | `FEATURE_EVENT_STREAM`, `GET_EVENT_CHANNEL_STATUS_COMMAND` and the event record frame | — | `GET_EVENT_CHANNEL_STATUS_COMMAND` | shared module: `LogAndStream_Shimmer3R_v1.01.026` (introducing commit 692bbab, 2026-10-30)<br>Shimmer3: _not yet released_ |
| Audio | `GET_AUDIO_STATUS_COMMAND` and configuration byte 233 bits 0-3 (audio recording) | _no Java predicate_; web SDK `shimmer3RRecordsAudio`<br>LogAndStream 1.1.26 (Shimmer3R); a build reporting 1.1.25 is asked with `GET_AUDIO_STATUS_COMMAND` | `GET_AUDIO_STATUS_COMMAND` | shared module: `LogAndStream_Shimmer3R_v1.01.026` (introducing commit e3cedf1, 2026-11-02) |
| Audio | the `SOUND_LEVEL` channel (0x38), configuration byte 233 bit 4 | _no version gate_: write bit 4 and read it back ([SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md) §8) | `AUDIO_SOUND_LEVEL` | shared module: `LogAndStream_Shimmer3R_v1.01.026` (introducing commit f49ccc8, 2026-11-11) |
| InfoMem | configuration setup bytes 4-6 at InfoMem 130-132 | — | `NV_CONFIG_SETUP_BYTE4` | Shimmer3: ≤ `LogAndStream_Shimmer3_BLE_v0.15.003`, ≤ `LogAndStream_Shimmer3_v0.15.000`, ≤ `LogAndStream_v0.8.0` (introducing commit 00425d6, 2015-03-30)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| InfoMem | the Bluetooth PIN byte at InfoMem 231 | — | `NV_BT_SET_PIN` | Shimmer3: ≤ `LogAndStream_Shimmer3_BLE_v0.15.003`, ≤ `LogAndStream_Shimmer3_v0.15.000`, `LogAndStream_v0.9.0` (introducing commit 87ff27c, 2017-08-18)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit 39041ebe, 2023-11-01) |
| Commands | RESET_BT_ERROR_COUNTS | — | `RESET_BT_ERROR_COUNTS` | shared module: `LogAndStream_Shimmer3R_v1.00.049`, `LogAndStream_Shimmer3_v1.00.015` (introducing commit 039dbbd, 2025-11-27) |
| Commands | SET_DATA_RATE_TEST / DATA_RATE_TEST_RESPONSE | — | `SET_DATA_RATE_TEST` | Shimmer3: `LogAndStream_Shimmer3_BLE_v0.16.002`, `LogAndStream_Shimmer3_v1.00.003` (introducing commit 7e8558f, 2023-12-15)<br>Shimmer3R: ≤ `LogAndStream_Shimmer3R_v0.00.002` (introducing commit da26df24, 2023-12-15) |

Repository history starts: common 2025-01-28; s3 2013-10-16; s3r 2023-10-17.

## Appendix B. Java-only and legacy opcodes

Thirteen byte values are named by the Java driver but **not defined by this
firmware at all**. They are listed here so that a host maintainer looking at Java
source can tell "this firmware does not implement it" from "I have the wrong
opcode number" — and so that nobody reuses one of these numbers for something
new. They are flagged `JAVA_ONLY` in
[§4.6](#46-not-served-by-logandstream).

| Opcode | Java name | Why it is not here |
|---|---|---|
| `0x0C` | `SET_5V_REGULATOR_COMMAND` | Shimmer2 only — annotated as such in the Java source |
| `0x0D` | `SET_PMUX_COMMAND` | Shimmer2 only — annotated as such in the Java source |
| `0x26` | `SET_EMG_CALIBRATION_COMMAND` | Superseded by the calibration dump |
| `0x27` | `EMG_CALIBRATION_RESPONSE` | Superseded by the calibration dump |
| `0x28` | `GET_EMG_CALIBRATION_COMMAND` | Superseded by the calibration dump |
| `0x29` | `SET_ECG_CALIBRATION_COMMAND` | Superseded by the calibration dump |
| `0x2A` | `ECG_CALIBRATION_RESPONSE` | Superseded by the calibration dump |
| `0x2B` | `GET_ECG_CALIBRATION_COMMAND` | Superseded by the calibration dump |
| `0x33` | `SET_GYRO_TEMP_VREF_COMMAND` | No handler in any current firmware |
| `0x34` | `SET_BUFFER_SIZE_COMMAND` | Buffer size is fixed at 1; only the `GET` (0x36) survives |
| `0x55` | `SET_BMP180_PRES_CALIBRATION_COMMAND` | Superseded by `GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND` (0xA7) |
| `0x56` | `BMP180_PRES_CALIBRATION_RESPONSE` | Superseded by 0xA6 |
| `0x57` | `GET_BMP180_PRES_CALIBRATION_COMMAND` | Superseded by 0xA7 |

> The `// only Shimmer 2` annotations on 0x0C and 0x0D are in the driver's own
> registry at `bluetooth/ShimmerBluetooth.java:390-391`. All thirteen also appear
> in the generated `comms/radioProtocol/ShimmerLiteProtocolInstructionSet.java`
> enumeration, which is a superset covering every Shimmer generation.

Sending any of these to LogAndStream firmware produces **no reply at all** — the
byte falls to the receive state machine's `default:` case and is discarded
([§2.3](#23-framing-guarantees-per-transport)). Their arguments, if any, are then
interpreted as fresh command bytes, so a host that sends one will likely
desynchronise. This is the practical reason not to carry a legacy registry
forward untrimmed.

Two further categories are *not* in this appendix but are worth distinguishing
from it:

- **Served but useless.** `DEPRECATED_GET_DEVICE_VERSION_COMMAND` (0x24) and the
  three baud-rate opcodes (0x6A, 0x6B, 0x6C) are defined and reach a handler; the
  first works and is merely superseded, the others do nothing.
  [§4.5](#45-deprecated--no-op)
- **Reserved, never served.** `RSP_I2C_BATT_STATUS_COMMAND` (0x9D) and
  `GET_I2C_BATT_STATUS_COMMAND` (0x9E) exist only under `SHIMMER4_SDK`, and 0x9C
  is `SET_I2C_BATT_STATUS_FREQ_COMMAND` there rather than
  `UPD_SDLOG_CFG_COMMAND`. No LogAndStream code on either supported platform
  references them, and **hosts must not reuse the numbers**.
  [§4.6](#46-not-served-by-logandstream)

Conversely, 27 opcodes are served by this firmware but have **no named constant
in the Java driver** (`FW_ONLY`). Twelve are the Shimmer3R SD file transfer
(0xC1-0xCC), two are the Shimmer4 pair above, and `NACK_COMMAND_PROCESSED`
(0xFE) is handled inline rather than through a constant. The remaining ones are
genuinely usable commands a Java-based host has to send as raw bytes:

| Opcode | Firmware name | Section |
|---|---|---|
| `0x3D` / `0x3E` | `UNIQUE_SERIAL_RESPONSE` / `GET_UNIQUE_SERIAL_COMMAND` | [§7.2](#72-version-information) |
| `0x64` | `SET_DAUGHTER_CARD_ID_COMMAND` | [§7.10](#710-daughter-card) |
| `0x67` / `0x68` / `0x69` | daughter-card memory set / response / get | [§7.10](#710-daughter-card) |
| `0xA3` | `SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE` | [§7.12](#712-control-and-test) |
| `0xA4` / `0xA5` | `SET_DATA_RATE_TEST` / `DATA_RATE_TEST_RESPONSE` | [§7.12](#712-control-and-test) |
| `0xB5` | `DUMMY_COMMAND` | [§7.12](#712-control-and-test) |
| `0xB6` | `RESET_BT_ERROR_COUNTS` | [§7.12](#712-control-and-test) |
| `0xE1` | `SD_SYNC_RESPONSE` | [§7.14](#714-sd-sync) |

## Still unverified / not found in code

Everything above is derived from source, with four exceptions, all listed below:
the Shimmer3R 300-byte transmit hand-off in [§2.2](#22-ble), which is
bench-measured; the Shimmer3R's connection times after a power-on, also in
[§2.2](#22-ble) and bench-measured; the Shimmer3 classic group figures and the
Android sniff behaviour ([§6.3](#63-interleaving), `DUMMY_COMMAND` in
[§7.12](#712-control-and-test)), which are bench-measured; and the `SET_FEATURE` warning not to arm
reboot-on-disconnect for a Bluetooth module update
([§7.12](#712-control-and-test)), which rests on a bench reproduction and
describes Shimmer3R handling read at a revision later than the pin (listed
under **Firmware provenance**). The
following statements are either absent from the code, or present in a form that
only bench measurement can settle. They are listed so that a host author knows
where the document stops being authoritative, and so that a later pass can close
them.

**Transport and framing**

- **The Shimmer3R classic data path, module configuration and link-role and
  latency flags ([§2.1](#21-classic-bluetooth-spp)), and the Shimmer3R
  `build=` suffix of `GET_BT_VERSION_STR_COMMAND`
  ([§7.2](#72-version-information)), are not yet in a pinned revision.**
  They describe `shimmer3r-firmware` changes that were in review when written:
  `BT_selectDataPath()`, the configuration repairs that were later removed,
  `SBTP` flags `0x07` on v1.4.17+ (`0x03` where F=4 is refused), and the
  build name. None of them is present at `a8f105e5`. The behaviour was bench-tested
  on IF820 v1.4.16.16, the v1.4.18.18 release and three Infineon test builds of
  it. **To do:** once the changes are on
  `shimmer3r-firmware`'s main branch, move the **Verified against** pin to that
  commit, add line ranges to the §2.1 citations, and remove this entry.
- **The Shimmer3R's delayed advertising start ([§2.2](#22-ble)) is not yet in a
  pinned revision, and its times are bench measurements.** It describes a
  `shimmer3r-firmware` change that was in review when written. The
  times come from two units, one with IF820 v1.4.16.16 and one with v1.4.18.18.
  What the module does 3.0 s after its boot is not known, and whether a classic
  link is hit at that moment too was not tested. **To do:** once the change is on
  `shimmer3r-firmware`'s main branch, move the **Verified against** pin to that
  commit and remove the first part of this entry.
- **The Shimmer3 classic group size ([§6.3](#63-interleaving)) is not yet in a
  pinned revision, and its figures and the Android sniff behaviour
  (`DUMMY_COMMAND`, [§7.12](#712-control-and-test)) are bench measurements.**
  The group rule (`calculateClassicBtTxSampleSetBufferSize()`,
  `RN4678_CLASSIC_GROUP_MIN_TICKS`, `RN4678_CLASSIC_GROUP_MAX_RATE_TICKS`) is a
  `shimmer3-firmware` change that was in review when written. The frame rates, losses and sniff intervals come from one
  phone (Android 10, MediaTek radio) and one Windows 11 PC (Intel AX201), with
  RN4678 v1.00.5 and v1.23 units. Other phones may carry more or fewer frames a
  second. **To do:** once the change is on `shimmer3-firmware`'s main branch,
  move the **Verified against** pin and remove the group-size part of this
  entry.
- **The Shimmer3R 300-byte transmit hand-off is a measured module limit.**
  Source only records the chosen value. It was measured on IF820 module
  firmware v1.4.18.18 in October 2026, sweeping the `SPP_SEND` payload from 255
  to 400 bytes, and byte by byte from 300 to 305, while checking the data
  stream end to end. Up to 300 data bytes (308 on the wire) every frame was
  accepted; from 301 every frame was rejected with `EVT_SYSTEM_ERROR 0x0209`
  and nothing was sent. Not measured on v1.4.17, the only release that still
  uses `SPP_SEND`, which is fitted to no Shimmer3R. The module arrives on
  v1.4.12.12 and is updated to v1.4.16.16 in production, and those versions and
  v1.4.18.x all use the transparent bridge, which never sends `SPP_SEND`.
  **Needs re-measuring** before any other `SPP_SEND`-path module firmware is
  used, since a limit set even one byte too high stops all data.
- **The negotiated BLE ATT MTU from hosts other than Windows.** No firmware
  source declares a GATT service: the Bluetooth module terminates GATT itself
  and hands the firmware a reassembled byte stream ([§2.2](#22-ble)). Both
  generations are settled on the bench against Windows 11: the CYSPP UUIDs
  and ATT MTU 517 on the Shimmer3R, and the RN4678 transparent UART UUIDs and
  ATT MTU 160 on the Shimmer3 (the firmware's `BLE_MTU_SIZE` 157 plus the
  header). **Needs a capture** from another host stack.
- **Whether BLE ever coalesces two firmware messages into one notification.**
  [§2.2](#22-ble) tells hosts to assume it can, which is the safe assumption, but
  the firmware hands each response to the UART as a single write and the
  coalescing decision belongs entirely to the module. Not observable from source.
  **Needs a capture.**
- **Whether the module's classic-Bluetooth status strings can reach a host.** The
  firmware consumes them on the MCU-side UART
  ([§2.1](#21-classic-bluetooth-spp)); whether a misconfigured module could also
  emit them over RFCOMM has not been established.

**Status and in-stream responses**

- **The default state of the `SET_INSTREAM_RESPONSE_ACK_PREFIX_STATE` (0xA3)
  prefix as observed by a host.** The firmware defaults
  `useAckPrefixForInstreamResponses` to 1 and resets it on every disconnect it
  sees (`Comms/shimmer_bt_uart.c:196`, `:2620`), which is what
  [§5.4](#54-in-stream-responses) states. What has **not** been verified is
  whether any shipped host relies on the opposite.
- **How often a host reconnects over a link the firmware never saw drop.** From
  source, the disconnect resets, the CRC mode and this prefix among them, run
  only when the module reports the disconnect
  ([§8.1](#81-what-a-connect-and-a-disconnect-reset)). iOS and Web Bluetooth both
  document that a host's disconnect can leave the physical link up. Which host
  stacks do that in practice, and whether either module then reports anything to
  the firmware, has not been measured. **Needs bench observation** on both
  generations.
- **Unsolicited-push timing.** The four triggers are known
  ([§5.4](#54-in-stream-responses)); the latency between the physical event and
  the push, and whether two pushes can be queued back to back (dock immediately
  followed by a logging stop, say), are not derivable from source. **Needs bench
  observation.**
- **The event stream ([§7.15](#715-event-channel)) has not been run on
  hardware.** Its framing, pacing and resets are from source and the host tests,
  and the hosts that take it have been run only against simulated firmware.
  How late a frame arrives while a fast stream fills the transmit
  ring, on Shimmer3 above all, where the queue is 4 and the ring 256 bytes, is
  not derivable from source. **Needs bench observation.**
- **The Shimmer3R two-byte status over BLE.** The second byte is compiled in
  under `#if defined(SHIMMER3R)` and carries `usbPluggedIn`. That it survives BLE
  fragmentation intact — i.e. that no host stack truncates a 4- or 5-byte
  notification — has not been confirmed on hardware.
- **CRC behaviour on unsolicited in-stream pushes.** The code appends the session
  CRC (`Comms/shimmer_bt_uart.c:2537-2541`), so [§3.3](#33-crc-modes) states that
  it does. Whether every host implementation validates it on a *push* rather than
  only on a solicited response is unverified, and a host that does not will see
  spurious trailing bytes.
- **NACK-while-sensing over BLE.** The NACK path is transport-independent in the
  firmware, but a bare single-byte `0xFE` notification arriving among data-packet
  notifications is exactly the case most likely to be mis-attributed by a host
  reassembler. **Needs bench confirmation** on both generations.

**Hardware-keyed values**

- **The TCXO clock values.** `ShimConfig_checkAndCorrectConfig` force-clears the
  `tcxo` configuration bit behind `#if !IS_SUPPORTED_TCXO`
  (`Configuration/shimmer_config.c:519-525`), and `samplingClockFreqGet()`
  returns a flat `32768.0f` on both platforms
  (`shimmer3r-firmware` `Core/Src/main.c:837-840`). The sampling-rate divider in
  [§7.1](#71-inquiry) and [§7.8](#78-sensor-settings) therefore assumes 32768 Hz
  unconditionally, which is correct for every build in the available source:
  `IS_SUPPORTED_TCXO` is defined (as `0`) only in Shimmer3's `main.c` and not at
  all on Shimmer3R, so it is **not visible in `shimmer_config.c`'s translation
  unit on either platform** and the guard is always taken. **What a
  TCXO-equipped board would actually clock at, and whether the divider
  arithmetic would change, is therefore not established by any code path that
  currently compiles.**
- **The ADS7028 external-ADC reference voltage and bit depth.** Needed to convert
  the external ADC channels to volts; not present in this repository. See
  [SHIMMER3_STREAMING_DATA_FORMAT.md §7.2](SHIMMER3_STREAMING_DATA_FORMAT.md#72-adc-and-battery).
- **The battery ADC reference and divider ratio.** Same gap, for the
  `GET_VBATT_COMMAND` payload ([§7.4](#74-battery)) and the `VBATT` streaming
  channel.
- **RN4678 baud codes 11 and 12.** `BAUD_1000000` is annotated "Only supported in
  RN4678 v1.23 (issues with v1.13.5 & v1.22)" and `BAUD_2000000` "Only supported
  on CYW20820" (`Comms/shimmer_bt_uart.h:321-322`). Those annotations are the
  only evidence; the failure mode on v1.13.5/v1.22, and whether 12 is rejected or
  silently ignored on a Shimmer3, have not been measured. Neither is
  host-visible, so this matters only for firmware work.

**SD sync**

- **The SD-sync exchange as a whole.** [§7.14](#714-sd-sync) documents the two
  opcodes, their byte layouts, the always-on 1-byte CRC and the exclusivity rule
  — all from source. The timing, windows, retry and reschedule behaviour are now
  specified in [SHIMMER3_SD_SYNC.md](SHIMMER3_SD_SYNC.md). What remains
  unverified is the **observable behaviour of a multi-unit group** — the
  achieved accuracy and the real-world failure modes — which needs a bench run.
  A host has no role in the exchange.

**Firmware provenance**

- **`SET_INFOMEM_COMMAND` syncs every calibration block a chunk covers.** Step
  4 of [§7.5](#75-infomem) (`ShimCalib_configBytesWriteToCalibDump` in
  `Calibration/shimmer_calibration.c`, `ShimUtil_rangesOverlap` in
  `Util/shimmer_util.c`) is in a `log-and-stream-common` change later than the
  `f3cf73e` pin (DEV-1562). At the pin the dump was synced only for a chunk that
  started at 0 or 128. The mixed gyro block this caused was seen on one
  Shimmer3R on LogAndStream v1.01.027 over BLE. **Move under Verified against**
  once the change is on `main` and the pin is bumped.
- **`SET_RWC_COMMAND` waits for the end of sensing.** The deferral in
  [§7.7](#77-sd-logging-and-trial-configuration) (`ShimRtc_setRwc` and
  `ShimRtc_applyDeferredRwc` in `RTC/shimmer_rtc.c`, applied from
  `ShimSens_stopSensing`) is in a `log-and-stream-common` change later than the
  `f3cf73e` pin (DEV-1539). The dock's `RTC_CFG_TIME` set uses the same path.
  Before it, a set was applied at once, even while sensing. The transit times
  quoted there were measured on one Shimmer3R on LogAndStream v1.01.027 over
  Classic SPP. A dock set landed 14-16 ticks behind the host and held there, so
  the device's own set loses no time. **Move under Verified against** once the
  change is on `main` and the pin is bumped.
- **`SET_RWC_COMMAND` flushes `rtcSetByBt` only when it changes.** The
  conditional flush in [§7.7](#77-sd-logging-and-trial-configuration) (`ShimRtc_setRtcSetByBt`,
  `RTC/shimmer_rtc.c`) is in a `log-and-stream-common` change later than the
  `f3cf73e` pin. At the pin every `SET_RWC_COMMAND` flushed the byte. Its effect
  was bench-measured on one Shimmer3R over BLE at 256 Hz: about 4 samples lost
  per mid-stream set before, about 1 after. Shimmer3 was not measured. **Move
  under Verified against** once the change is on `main` and the pin is bumped.
- **Shimmer3R's recovery from a Bluetooth module restart.** The handling
  described under `SET_FEATURE` / reboot-on-disconnect ([§7.12](#712-control-and-test))
  — the delayed MCU reboot after a module boot event, text boot banner or UART
  framing error — was read from `shimmer3r-firmware` @ `52d8161b`, a change not
  yet merged to that repository's `main`, not from the `a8f105e5` pin in
  **Verified against**. The warning not to arm reboot-on-disconnect for a module
  update rests on a bench reproduction (SWO log, October 2026), not on source.
  **Re-check against source and move under Verified against** once that change
  is merged and the Shimmer3R pin is bumped to include it.
- **Shimmer3R never splits a module frame between the two parsers.** The rule in
  [§2.2](#22-ble) is in a `shimmer3r-firmware` change that was in review when
  written, not in the `a8f105e5` pin. The unsolicited ACK/NACK it prevents was
  reproduced on the bench in October 2026: IF820 v1.4.16.16 with LogAndStream
  v1.01.021, on every open with DTR/RTS raised (6 of 6). With the change it
  stopped (0 of 10). **Re-check against source and move under Verified
  against** once the change is merged and the Shimmer3R pin includes it.
- **The first firmware tag for several version gates.** Where
  [Appendix A](#appendix-a-firmware-version-gates) shows a `≤` marker, the
  introducing commit predates the earliest tag in that lineage, so the tag shown
  is merely the earliest one that exists. For features that live only in the
  shared module, the column could not be established at all: **the shared
  repository's history begins in January 2025**, so its tags date the extraction
  of the module rather than the introduction of the feature. Those gates predate
  the available history.
