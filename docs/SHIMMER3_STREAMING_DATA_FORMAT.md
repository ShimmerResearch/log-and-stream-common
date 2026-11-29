# Shimmer3 / Shimmer3R Streaming Data Format

This document defines the on-the-wire format of the sensor data packets a
**Shimmer3** or **Shimmer3R** running **LogAndStream** emits once streaming has
been started, and the rules a host must follow to turn those bytes back into
per-channel physical values. The same channel encodings are used for SD-card
logging, so a parser written from this document reads both.

> **Verified against** — the revisions these byte-level claims were read from.
> A pinned commit is a citation, not a claim of currency: when the firmware
> moves on, this document needs re-checking against it rather than the stamp
> being wrong, and the `file:line` references throughout only resolve because
> the revision is pinned here.
>
> - **Firmware (authority for bytes):** `log-and-stream-common` @ `ff242a6` —
>   `Sensing/shimmer_sensing.h` (packet layout `#define`s, channel-ID `#define`s
>   per platform, `MAX_NUM_CHANNELS`), `Sensing/shimmer_sensing.c`
>   (`ShimSens_configureChannels` — channel order and `dataLen` accumulation),
>   `Configuration/shimmer_config.h` (the enable bits that select channels).
> - **Platform packers (channel order and byte widths):** `shimmer3-firmware` @
>   `2765ff4` — `LogAndStream_Shimmer3/adc.c`, `i2c.c`, `spi.c` (plus
>   `Shimmer_Driver/BMPX80/bmpX80.h` for the pressure/temperature widths);
>   `shimmer3r-firmware` @ `8f800952` — `LogAndStream_Shimmer3R/Core/Src/i2c.c`,
>   `Core/Src/spi.c`, `Shimmer_Driver/hal_adc.c`.
> - **Sample spacing (§2.1):** Shimmer3 at `shimmer3-firmware` @ `8c13b48`,
>   newer than `2765ff4` — `LogAndStream_Shimmer3/main.c` (`TIMER0_B0_ISR`,
>   `TIMER0_B1_ISR`, `SampleTimerNextCompare`, `SampleTimerStart`). Shimmer3R
>   at `shimmer3r-firmware` @ `c8c69e71` — `Core/Src/rtc.c` (`RTC_wakeUpSet`,
>   `HAL_RTCEx_WakeUpTimerEventCallback`), which `Sensing/shimmer_sensing.c`
>   starts with `samplingRateTicks`. The Shimmer3R battery-alarm delay at
>   `shimmer3r-firmware` @ `cfa1193e` (v1.01.026) — `Core/Src/stm32u5xx_it.c`
>   (`RTC_IRQHandler`), `Core/Src/rtc.c` (`HAL_RTC_AlarmAEventCallback`,
>   `RTC_setNextRtcAlarmA`) — with its figures measured on that build, and the
>   fix at `cdd7b783`. The Shimmer3R SD-sync alarm delay in the same files
>   (`HAL_RTCEx_AlarmBEventCallback`, `RTC_setupAndStartSdSyncAlarm`), with
>   `SDSync/shimmer_sd_sync.c`, measured on v1.01.026 and on `cdd7b783`, and
>   fixed by DEV-1466. The figures for older Shimmer3 firmware
>   are bench measurements, not read from code: 1024 Hz streams over RN42
>   v6.15 with the link overloaded, on `shimmer3-firmware` @ `d82c9ef`, which
>   still re-armed from the counter, gave a mean of 32.0006 ticks per period
>   (about 19 ppm low); 512 Hz streams gave exactly 64. The Shimmer3 SD-sync
>   delays are bench measurements too (DEV-1482, DEV-1486): SD logs from a
>   diagnostic build that tags each late stamp with the interrupt that held it
>   up, on `shimmer3-firmware` @ `29c0f7b` with `log-and-stream-common` @
>   `be441a4`, before and with the DEV-1486 change. Both builds also carried
>   the integer millisecond tick (DEV-1482).
> - **Host reference implementations:** `Shimmer-Java-Android-API` @ `edc3f7d9`
>   (v0.11.8_beta) — `driver/Configuration.java` (`Shimmer3.Channel`,
>   `SensorBitmap`, `SENSOR_ID`), `driver/ShimmerObject.java`
>   (`interpretDataPacketFormat` — the per-ID type strings and the raw-to-physical
>   maths), `driverUtilities/UtilParseData.java` (the signed/unsigned integer
>   decoders); `shimmer-web-sdk` @ `8f78313` —
>   `devices/shimmer3r/channelFormats.ts`, `devices/shimmer3r/streamFraming.ts`.
> - **Sensor byte order (§3 Encoding column, §5.2, §5.5, §7.4):** read from the
>   register each driver starts its burst read at and how the packer copies the
>   bytes. Shimmer3 at `shimmer3-firmware` @ `ac05953` (release v1.01.009) —
>   `LogAndStream_Shimmer3/i2c.c` (`I2C_pollSensors`) and the drivers under
>   `Shimmer_Driver/` (`MPU9150`, `ICM20948`, `LSM303DLHC`, `LSM303AHTR`,
>   `BMPX80`). Shimmer3R at `shimmer3r-firmware` @ `ce1f4fc1` —
>   `Core/Src/spi.c` and `Core/Src/i2c.c` (the DMA completion copies) and the
>   `hal_*.c` drivers for the LSM6DSV, LIS2DW12, LIS2MDL, LIS3MDL, ADXL371,
>   BMP390 and BMP581. Cross-checked against the Java type strings at
>   `Shimmer-Java-Android-API` @ `dffb582c` (`ShimmerObject.java`).
> - **Held readings on Shimmer3R (§8.1):** `shimmer3r-firmware` @ `22cc6466`
>   (DEV-1561) — `Core/Src/spi.c` (`SpiSens_holdLastSample`, `SpiSens_sensorNext`)
>   and `Core/Src/i2c.c` (`lis2mdlHoldLastMag`). The v1.01.027 figures are bench
>   measurements on that release, unit 5307, wide-range accelerometer at byte 6 =
>   `0x62`: at 256 Hz a 30 s undocked BLE stream and SD log together, at 204.8
>   and 128 Hz BLE streams.
> - **The ICM-20948 magnetometer's Z sign (§5.2) and where the packet-layout
>   `#define`s live (Source references):** `shimmer3-firmware` @ `6db4fae`
>   (v1.01.013) — `LogAndStream_Shimmer3/i2c.c` (`I2C_pollSensors`, the
>   `chEnMag` branch); `log-and-stream-common` @ `e689112` —
>   `Sensing/shimmer_packet_ring.h`. The Z inversion was already there at
>   `ac05953`. Only those claims were checked at these revisions.

> **How to read this document.** **S3** = Shimmer3 (MSP430, LogAndStream);
> **S3R** = Shimmer3R (STM32U5). Channel IDs are **shared numbers with
> platform-specific meanings**: IDs `0x0D`–`0x13` are ADC channels whose physical
> pin differs between the two platforms, so the registry gives an "S3 meaning"
> and an "S3R meaning" column and a host must know which platform it is talking
> to (from `GET_DEVICE_VERSION_COMMAND`) before naming a channel.
>
> A packet carries **no per-channel identification**. The channel list from the
> most recent `INQUIRY_RESPONSE` is the only thing that says what the bytes mean,
> and the firmware recomputes that list on every configuration change — so the
> inquiry must be re-read after any `SET_*` that touches sensor enables.
>
> This document describes **LogAndStream** streaming. The SD-card file format
> shares the channel encodings but adds its own header; BtStream-era differences
> are confined to the appendix of the
> [protocol document](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md).

**Source references:**

| Layer | File |
|---|---|
| Packet layout | `Sensing/shimmer_packet_ring.h` — `PACKET_HEADER_IDX`, `PACKET_TIMESTAMP_LEN`, `FIRST_CH_BYTE_IDX` (in `Sensing/shimmer_sensing.h` up to `f3cf73e`) |
| Channel IDs | `Sensing/shimmer_sensing.h` |
| Channel order and lengths | `Sensing/shimmer_sensing.c` — `ShimSens_configureChannels` |
| ADC packing (S3) | `shimmer3-firmware` `LogAndStream_Shimmer3/adc.c` |
| I²C sensor packing (S3) | `shimmer3-firmware` `LogAndStream_Shimmer3/i2c.c` |
| SPI sensor packing (S3) | `shimmer3-firmware` `LogAndStream_Shimmer3/spi.c` |
| I²C sensor packing (S3R) | `shimmer3r-firmware` `LogAndStream_Shimmer3R/Core/Src/i2c.c` |
| SPI sensor packing (S3R) | `shimmer3r-firmware` `LogAndStream_Shimmer3R/Core/Src/spi.c` |
| ADC packing (S3R) | `shimmer3r-firmware` `LogAndStream_Shimmer3R/Shimmer_Driver/hal_adc.c` |
| Enable bits | `Configuration/shimmer_config.h` — `gConfigBytes` idx 3-5, 128-129 |
| Calibration parameters | `Calibration/shimmer_calibration.{h,c}` — see [SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md) |
| Host reference (Java) | `Shimmer-Java-Android-API` — `driver/Configuration.java`, `driver/ShimmerObject.java` |
| Host reference (TypeScript) | `shimmer-web-sdk` — `devices/shimmer3r/channelFormats.ts` |

---

## 1. Overview

While streaming, the device emits **one data packet per sample period**,
unsolicited, interleaved with command responses on the same link. There is no
request-response cycle for data: the host enables streaming and packets arrive
until it stops them.

A packet is **not self-describing**. It carries a header byte, a timestamp and
then a bare concatenation of channel samples with no channel identifiers, no
lengths and no delimiters. The host learns the layout exactly once, from the
`INQUIRY_RESPONSE`, and must apply that layout to every subsequent packet. Get
the layout wrong by a single byte and every channel after the error decodes as
garbage — silently, because there is nothing in the packet to detect it
against.

The same channel encodings are used for data logged to the SD card, so a parser
written for one works for the other; only the framing around them differs. See
[SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md).

Sampling is driven by `ShimSens_configureChannels`, which walks the enabled
sensors in a fixed order and builds both the channel list reported by the
inquiry and the byte offsets the packers write into. Because one function
produces both, the inquiry list and the packet layout cannot disagree — which
is precisely why the inquiry is authoritative and any host-side assumption
about ordering is not.

## 2. Packet layout and timestamp

```
+--------+---------------+------------------------+-----------+
| 0x00   | timestamp     | channel data           | CRC       |
| 1 byte | 3 bytes, LE   | sum of channel widths  | 0-2 bytes |
+--------+---------------+------------------------+-----------+
```

| Field | Offset | Constant | Size |
|---|---:|---|---:|
| Header / data-packet marker | 0 | `PACKET_HEADER_IDX`, `PACKET_HEADER_LEN` | 1 |
| Timestamp | 1 | `PACKET_TIMESTAMP_IDX`, `PACKET_TIMESTAMP_LEN` | 3 |
| First channel byte | 4 | `FIRST_CH_BYTE_IDX` | — |
| CRC | last | session CRC mode | 0, 1 or 2 |

The header byte is `0x00` (`DATA_PACKET`), which is what distinguishes a data
packet from a command response on the same stream.

### 2.1 The timestamp

Three bytes, **little-endian**, counting ticks of the 32768 Hz clock — the low
three bytes of a 32-bit counter read at the sampling instant
(`Sensing/shimmer_sensing.c:445-476`, both platforms).

- **Resolution** is 1/32768 s, about 30.5 µs.
- **Range** is 2^24 ticks = 16,777,216 ticks = **512 seconds exactly**, after
  which it wraps to zero.

> **Two bytes on old Shimmer3 firmware.** LogAndStream 0.5.4 widened it to
> three (`LogAndStream_Shimmer3/CHANGELOG.txt`, "3bytes ts - both log&stream",
> the release that also introduced `GET_RWC`). The equivalent rungs for the
> other two firmware families are BtStream 0.7.3 and SDLog 0.11.5, which come
> from the host version ladder rather than from a changelog in this repository:
> the Java driver widens the field at firmware version code 6
> (`ShimmerObject#updateTimestampByteLength` against `ShimmerVerObject`), and
> the web SDK's port names all three rungs
> (`devices/shimmer3/protocol.ts`, `shimmer3UsesThreeByteTimestamp`). Below
> those versions the field is 2 bytes and wraps every **2 seconds**, which no
> host can survive without unwrapping. Take the width from the firmware
> version, not from the packet.

> **A zero is a wrap only when the counter was about to wrap.** A packet is
> stamped when the sample tick starts it, and the firmware does not publish a
> packet it did not stamp. The stamp is the RTC's low 24 bits, so a tick that
> lands exactly on the wrap is stamped `0x000000`: a real sample, with the
> counter at its origin. A recording whose stamps all fall on multiples of the
> divider has one every 512 s. Any other `0x000000` is a packet that was never
> stamped. LogAndStream v1.00.x through v1.01.003 could emit one under SD write
> back-pressure on a Shimmer3 configured with no analog channels; the guards
> that prevent it are in `Sensing/shimmer_packet_ring.c`.
>
> The distinction is worth 512 seconds. Under the naive rule, a mid-range value
> followed by `0` counts as a rollover and **every later sample in the recording
> is 512 s late**. Rule 2 below rejects that record instead, leaving the
> previous value in place so the next record resumes at its true spacing. It
> keeps a `0` that follows a value within a second of the wrap.
>
> A host importing a file should apply the same rule rather than drop every
> zero-stamped record. Dropping them all loses the real sample at each wrap.

A host must unwrap it. The obvious approach — bump a rollover count whenever the
raw value falls — is wrong three times over: it double-counts on a single
out-of-order packet, it misses whole wraps across a gap, and it turns an invalid
zero-stamped record into a 512 s jump.

Classify each sample by its **modular forward distance** from the last one, with
forward motion as the default:

```
unwrap(raw, modulo, W):                    // modulo = 2^24, or 2^16; W = reorder window
  if no previous sample:      lastRaw = raw; lastUnwrapped = raw; return raw
  forward   = (raw - lastRaw) mod modulo   // 0 <= forward < modulo
  backwards = modulo - forward
  if forward == 0:            u = lastUnwrapped               // duplicate: hold
  elif backwards <= W:        u = lastUnwrapped - backwards   // 1. reordered packet
  elif modulo == 2^24 and raw == 0 and lastRaw < modulo - 32768:
                              return lastUnwrapped, invalid   // 2. never stamped; state untouched
  else:                       u = lastUnwrapped + forward     // 3. forward; a wrap iff raw < lastRaw
  lastRaw = raw; lastUnwrapped = u; return u

W(rateHz, modulo) = 0                        if the rate is unknown, NaN, infinite or <= 0
                  = min(8 * 32768 / rateHz,  otherwise
                        modulo / 8)
```

Five things about that are easy to get wrong.

**Compare modular distances, not unwrapped values.** A host that asks "is the new
unwrapped candidate below the last one?" misses a packet arriving late from
*before* a wrap boundary: the candidate is nearly a whole modulo ahead, so it is
accepted, and the next real sample is then read as a second wrap. The sequence
`16777206, 5, 16777206, 70` is the smallest case.

**Forward motion is the default.** A rollover preceded by a long dropout must
still be a rollover. Rules that treat an unexplained backward step as corruption
unless it clears some large threshold get this backwards and lose the wrap.

**Size the reorder window in sample periods, not as a fraction of the modulo.** A
reorder swaps packets adjacent in time — a handful of periods. A dropout that
spans the wrap point is most of a modulo. A window of `modulo / 8` confuses the
two: on the 2-byte counter every dropout between 1.75 s and 2.0 s reads as a
reorder and the wrap is silently lost, and that is an ordinary Bluetooth gap.
Eight periods shrinks the band where that can happen to about 16 ms. The tick
domain is the **32768 Hz real-time clock the packet counter runs on** — never a
TCXO sampling clock, which is 312500 or 255765.625 Hz on the boards that have
one. The `modulo / 8` clamp matters only at very low rates, where an unclamped
window would reach the modulo and leave no backward step large enough to be a
wrap.

**An unknown rate means no window, not an infinite one.** Deriving `32768 / 0`
gives infinity in most languages, which classifies every backward step as a
reorder and loses every wrap — a silent return to worse-than-naive behaviour.
Disable the branch instead; rejecting unstamped records does not need a rate.

**"No sample yet" must not be confusable with a sample.** The rule above keeps
`lastRaw`, but a host that instead keeps `lastUnwrapped` and a cycle count —
deriving `lastRaw = lastUnwrapped - modulo * cycle` — still needs to say
somewhere that no sample has arrived, and `(0, 0)` is the obvious encoding. It is
also a state the rule can reach: a reorder that lands exactly on the origin
produces `lastUnwrapped = 0, cycle = 0` mid stream, after which the next packet
is treated as the first one and passed through. A packet from just before the
origin is then placed a whole modulo late instead of slightly behind. Keep a
separate flag, or a value the counter cannot produce. The vector
`reorder-onto-origin-then-earlier-packet-24bit` is the smallest case, and it is
also the only one whose final cycle is negative — a real state, not an error.

Two limits are worth stating to a user rather than hiding: a packet more than
eight sample periods late is indistinguishable from a rollover and is read as
one, and a gap longer than a whole modulo cannot be recovered from the counter at
all. On a live link a host can cross-check long gaps against its own elapsed
clock and add back whole modulos; a file has no such reference, which is why the
rule above has to stand on its own.

Machine-readable vectors for all of this, including every case named here, are in
[`Test/conformance/timestamp_unwrap.json`](../Test/conformance/timestamp_unwrap.json);
[`Test/host/crosscheck_timestamp_unwrap.py`](../Test/host/crosscheck_timestamp_unwrap.py)
is the reference implementation that generates them and re-checks them in CI. Run
your port against that file.

> **Unwrapping alone never gives absolute time.** The field carries no absolute
> reference, so a gap longer than one wrap period is indistinguishable from a
> short one. A host that reconnects mid-trial cannot recover absolute time from
> the stream alone; it must re-anchor against the real-world clock. How well
> that anchor can be made differs by generation, and it is not a detail: on
> Shimmer3R these bytes **are** the low bytes of the real-world clock, so one
> `GET_RWC` fixes the timeline exactly, whereas on Shimmer3 they are a
> free-running counter whose offset from the clock never leaves the device. The
> recipe for each is in §7.7; see also
> [SHIMMER3_TIMEKEEPING.md](SHIMMER3_TIMEKEEPING.md).

> **The timestamp is the *sampling* instant, not the transmission instant.**
> Bluetooth buffering and retransmission mean packets can arrive late, in
> bursts, and with jitter that the timestamp does not show. Always plot against
> the timestamp, never against arrival time.

> **Sample spacing.** The stamp is taken in the sample interrupt, so a late
> interrupt can put one stamp a tick (about 30.5 µs) late. What that does to
> the samples after it depends on the platform and the firmware:
>
> - **Shimmer3** re-arms its sample timer from the compare that just fired, so
>   the samples sit on a fixed grid of `samplingRateTicks` and the rate is
>   exactly `32768 / samplingRateTicks`. A stamp a tick late is followed by a
>   step a tick short, so the error never accumulates. An interrupt so late
>   that the next compare is already due skips the missed slots and keeps the
>   grid. The magnetometer and pressure pre-sample compares keep their offsets
>   from it for the whole session.
> - **Shimmer3 v1.01.006 and earlier** re-armed from the counter as the
>   interrupt ran, so each tick of latency was added to that period and moved
>   the grid for good. The mean step is `samplingRateTicks` plus the mean
>   latency, so a rate measured from the timestamps reads slightly low: under
>   50 ppm in bench streams at 1024 Hz with the Bluetooth link overloaded, and
>   none at 512 Hz.
> - **Shimmer3 v1.01.009 and earlier, with SD sync on**, stamp some samples
>   several ticks late each time the radio restarts for a sync cycle, about
>   every 10 s. Each step of the radio's set-up and connect sequence ran in the
>   Bluetooth receive interrupt, and a sample due meanwhile was stamped when the
>   step finished. As with any late stamp the grid does not move, and no sample
>   was lost behind one. Measured in 8-minute sync-logging sessions at divider
>   33 on two RN4678 units: those steps made 34 and 36 stamps 2 or more ticks
>   late, up to 6 ticks (0.18 ms). An RN42 unit showed up to 9 ticks (0.27 ms)
>   from the same interrupt. Later firmware sends the steps from the main loop
>   (DEV-1486). In the same session on the same units, the worst stamp was then
>   3 ticks late, from the sync timer itself and the centre's sync packet, so a
>   stamp up to 3 ticks late still comes with SD sync.
> - **Shimmer3R** samples on the RTC wake-up timer, which the hardware reloads
>   itself, so latency has never changed its period. That timer counts at half
>   the 32768 Hz rate (`RTC_wakeUpSet`), so the period is
>   `2 × floor(samplingRateTicks / 2)` ticks and an odd `samplingRateTicks`
>   samples one tick faster than configured. Measured on a device, every step
>   was 32 ticks at a setting of 33, 64 at 65, 130 at 131, 326 at 327 and 654
>   at 655, while even settings were exact (32 at 32, 654 at 654). So a setting
>   of 33 streams at 1024 Hz by its timestamps where `32768 / 33` says 993.0 Hz,
>   and the odd settings measured ran 0.15% to 3.1% fast. `INQUIRY_RESPONSE` and
>   the SD header still report the configured value, so a host must take the
>   rate from the timestamps, or from `32768 / (2 × floor(samplingRateTicks / 2))`.
> - **Shimmer3R v1.01.026 and earlier** can stamp one sample up to 13 ticks
>   (0.4 ms) late each time the battery-read alarm fires: every 2 s docked,
>   every 60 s undocked, always on a whole second of the clock. The alarm
>   shares the sample timer's interrupt, which ran the alarm's handler first,
>   and the handler took about 13 ticks. A sample due in that time was stamped
>   when the handler finished, at about 13 ticks past the second. The grid
>   itself does not move: the next step is short by the same amount. Only a
>   grid with a sample due in those 13 ticks is affected, and the grid's place
>   against the second differs from one session to the next, so at 1024 Hz
>   most sessions show nothing and some show a late stamp at every alarm. At
>   4096 Hz every grid is affected, and the sample after the late one is lost
>   too. Measured on a docked unit on v1.01.026: steps of 41 then 23 ticks at
>   1024 Hz, and 15 then 9 at 4096 Hz, at every even second. Later firmware
>   services the sample timer first and keeps the alarm handler short
>   (DEV-1464, DEV-1369). On the same unit with that change, 4096 Hz streams
>   had no stamp off the grid in two minutes docked (60 alarms).
> - **Shimmer3R with SD sync on, v1.01.026 and earlier** can also stamp a
>   sample up to about 8 ticks (0.25 ms) late just after a whole second. SD
>   sync's one-second alarm shares the sample timer's interrupt, and its
>   handler ran the sync schedule. On the seconds where that schedule stopped
>   the radio or opened a connection, the handler took 6-8 ticks. That happens
>   every 4-7 s on the centre and every 9-11 s on a node. As with the battery
>   alarm, the grid does not move, and only a grid with a sample due in those
>   ticks is affected.
>
>   Measured while logging at 4096 Hz with sync on: four 3-minute logs per
>   build on a centre and a node.
>   - **v1.01.026:** 109 late stamps on the centre and 65 on the node, up to
>     8 ticks late.
>   - **DEV-1464's change (sample timer first):** 139 and 40, up to 5 ticks
>     late.
>   - **Later firmware (DEV-1466),** which runs the sync schedule from a task
>     and leaves the alarm's handler only to count the second: 25 and 1, each
>     1-2 ticks late, about 1 ms after the second.
>
>   The same logs with sync off had none.
>
> A step of about two or more whole periods is a missing sample, not jitter.
> The stamps alone do not say why it is missing: a slot the firmware skipped
> and a packet lost on the link leave the same gap, so a host should not read
> it as either without other evidence.

### 2.2 CRC

The trailing CRC is 0, 1 or 2 bytes according to the mode selected for the
session with `SET_CRC_COMMAND`:

| `COMMS_CRC_MODE` | Value | Trailing bytes |
|---|---:|---:|
| `CRC_OFF` | 0 | 0 |
| `CRC_1BYTE_ENABLED` | 1 | 1 |
| `CRC_2BYTES_ENABLED` | 2 | 2 |

(`CRC_MAX_SUPPORTED_BYTES` is a bounds-check sentinel, not a selectable mode.)

The algorithm is CRC-16 with initial value `CRC_INIT = 0xB0CA`; in 1-byte mode
only the low byte is transmitted. `calculateCrcAndInsert` appends it and
`checkCrc` verifies.

> **The CRC length is session state, not packet state.** Nothing in the packet
> says whether a CRC is present or how long it is. A host that loses track of
> the mode it negotiated will mis-frame every packet. Default is off; set the
> mode explicitly at session start rather than assuming.

## 3. Channel ID registry

_The table in this section is generated mechanically from the firmware channel-ID
`#define`s, the per-platform packers' byte-width accumulation, the Java channel
enum and type strings, and the TypeScript channel formats. Do not hand-edit it._

_Two columns have been corrected by hand since. Fix both in the generator
before the next run, or they will come back:_

- _**Encoding**, on the magnetometer, gyroscope, alternate accelerometer,
  alternate magnetometer, temperature and pressure rows. The generator took it
  from the web SDK's Shimmer3R table, which says nothing about Shimmer3, and
  Shimmer3 sends several of these big-endian. The corrected cells are read from
  the drivers (§5.2, §5.5)._
- _**The `0x38` row** (`SOUND_LEVEL`, DEV-1413) was added by hand. Its Java
  and SDK columns are blank until those hosts name the channel._
- _**Java type string** on the alternate-accelerometer rows is `i12*>`, as the
  driver spells it. An earlier hand edit dropped the `>` as an extractor
  artefact. It is not: `i12*>` is the driver's big-endian, left-justified
  12-bit decoder (§5.2)._

Channel IDs are shared numbers whose *meaning* can differ between the two
generations (the ADC block `0x0D`–`0x13` in particular). Byte widths are derived
from the `sensing.dataLen +=` accumulation that follows each run of channel-ID
writes in the platform packers, so they are the widths the firmware actually
emits. `SDK name` comes from the web SDK's channel-format table, and so did
`Encoding` before the corrections above. Where a row has two Java type strings,
the `r` form (`i16r`, `u16r`, `u24r`) is the driver's big-endian decoder.

> **Two generated columns describe no firmware path.** `u14` on the ADC rows is
> a Java type string with no counterpart in either platform's code: every
> analog channel is a right-aligned 12-bit conversion (§5.1), and the only
> 14-bit resolution anywhere in the tree is compiled out under `SHIMMER4_SDK`
> (`Shimmer_Driver/hal_adc.c:1036`). `u24` on the temperature row is right for
> a Shimmer3R carrying a BMP390 and wrong for one carrying a BMP581, whose
> temperature register is **signed** (§5.5) — those are the only two parts a
> Shimmer3R can report (`Comms/shimmer_bt_uart.c:2093-2095`), the BMP180 and
> BMP280 branches being Shimmer3-only (§7.4). Convert against §5 and §7, not
> against these strings.

| ID | FW name | S3 meaning | S3R meaning | Bytes | Encoding | Java type string | Java channel name | SDK name | Flags |
|---|---|---|---|---|---|---|---|---|---|
| `0x00` | `X_LN_ACCEL` | `X_LN_ACCEL` | `X_LN_ACCEL` | 2 | i16 le | i16, u12 | `XAAccel` | `LN_ACCEL_X` |  |
| `0x01` | `Y_LN_ACCEL` | `Y_LN_ACCEL` | `Y_LN_ACCEL` | 2 | i16 le | i16, u12 | `YAAccel` | `LN_ACCEL_Y` |  |
| `0x02` | `Z_LN_ACCEL` | `Z_LN_ACCEL` | `Z_LN_ACCEL` | 2 | i16 le | i16, u12 | `ZAAccel` | `LN_ACCEL_Z` |  |
| `0x03` | `VBATT` | `VBATT` | `VBATT` | 2 |  | i16, u12 | `VBatt` |  | SDK_MISSING |
| `0x04` | `X_WR_ACCEL` | `X_WR_ACCEL` | `X_WR_ACCEL` | 2 | i16 le | i16, u12 | `XDAccel` | `WR_ACCEL_X` |  |
| `0x05` | `Y_WR_ACCEL` | `Y_WR_ACCEL` | `Y_WR_ACCEL` | 2 | i16 le | i16, u12 | `YDAccel` | `WR_ACCEL_Y` |  |
| `0x06` | `Z_WR_ACCEL` | `Z_WR_ACCEL` | `Z_WR_ACCEL` | 2 | i16 le | i16 | `ZDAccel` | `WR_ACCEL_Z` |  |
| `0x07` | `X_MAG` | `X_MAG` | `X_MAG` | 2 | S3: i16 be (LSM303DLHC), i16 le (LSM303AHTR, ICM-20948)<br>S3R: i16 le | i16, i16r | `XMag` | `MAG_X` |  |
| `0x08` | `Y_MAG` | `Y_MAG` | `Y_MAG` | 2 | S3: i16 be (LSM303DLHC), i16 le (LSM303AHTR, ICM-20948)<br>S3R: i16 le | i16, i16r | `YMag` | `MAG_Y` |  |
| `0x09` | `Z_MAG` | `Z_MAG` | `Z_MAG` | 2 | S3: i16 be (LSM303DLHC), i16 le (LSM303AHTR, ICM-20948)<br>S3R: i16 le | i16, i16r, u12 | `ZMag` | `MAG_Z` |  |
| `0x0A` | `X_GYRO` | `X_GYRO` | `X_GYRO` | 2 | S3: i16 be<br>S3R: i16 le | i16, i16r, u12 | `XGyro` | `GYRO_X` |  |
| `0x0B` | `Y_GYRO` | `Y_GYRO` | `Y_GYRO` | 2 | S3: i16 be<br>S3R: i16 le | i16, i16r, u16 | `YGyro` | `GYRO_Y` |  |
| `0x0C` | `Z_GYRO` | `Z_GYRO` | `Z_GYRO` | 2 | S3: i16 be<br>S3R: i16 le | i16, i16r, u16 | `ZGyro` | `GYRO_Z` |  |
| `0x0D` | `EXTERNAL_ADC_7 / EXTERNAL_ADC_0` | `EXTERNAL_ADC_7` | `EXTERNAL_ADC_0` | 2 |  | u14, u12 | `ExtAdc7`, `ExtAdc9` |  | SDK_MISSING, MEANING_DIFFERS |
| `0x0E` | `EXTERNAL_ADC_6 / EXTERNAL_ADC_1` | `EXTERNAL_ADC_6` | `EXTERNAL_ADC_1` | 2 |  | u14, u12 | `ExtAdc6`, `ExtAdc11` |  | SDK_MISSING, MEANING_DIFFERS |
| `0x0F` | `EXTERNAL_ADC_15 / EXTERNAL_ADC_2` | `EXTERNAL_ADC_15` | `EXTERNAL_ADC_2` | 2 |  | u14, u12 | `ExtAdc15`, `ExtAdc12` |  | SDK_MISSING, MEANING_DIFFERS |
| `0x10` | `INTERNAL_ADC_1 / INTERNAL_ADC_3` | `INTERNAL_ADC_1` | `INTERNAL_ADC_3` | 2 |  | u14, u12 | `IntAdc1`, `IntAdc17` |  | SDK_MISSING, MEANING_DIFFERS |
| `0x11` | `INTERNAL_ADC_12 / INTERNAL_ADC_0` | `INTERNAL_ADC_12` | `INTERNAL_ADC_0` | 2 |  | u14, u12 | `IntAdc12`, `IntAdc10` |  | SDK_MISSING, MEANING_DIFFERS |
| `0x12` | `INTERNAL_ADC_13 / INTERNAL_ADC_1` | `INTERNAL_ADC_13` | `INTERNAL_ADC_1` | 2 | i16 le | u14, u12, u8, u16 | `IntAdc13`, `IntAdc15` | `PPG` | MEANING_DIFFERS |
| `0x13` | `INTERNAL_ADC_14 / INTERNAL_ADC_2` | `INTERNAL_ADC_14` | `INTERNAL_ADC_2` | 2 |  | u14, u12 | `IntAdc14`, `IntAdc16` |  | SDK_MISSING, MEANING_DIFFERS |
| `0x14` | `X_ALT_ACCEL` | `X_ALT_ACCEL` | `X_ALT_ACCEL` | 2 | S3: i16 be<br>S3R: i12 be, left-justified | i12*> | `XAlterAccel` | `HG_ACCEL_X` |  |
| `0x15` | `Y_ALT_ACCEL` | `Y_ALT_ACCEL` | `Y_ALT_ACCEL` | 2 | S3: i16 be<br>S3R: i12 be, left-justified | i12*> | `YAlterAccel` | `HG_ACCEL_Y` |  |
| `0x16` | `Z_ALT_ACCEL` | `Z_ALT_ACCEL` | `Z_ALT_ACCEL` | 2 | S3: i16 be<br>S3R: i12 be, left-justified | i12*> | `ZAlterAccel` | `HG_ACCEL_Z` |  |
| `0x17` | `X_ALT_MAG` | `X_ALT_MAG` | `X_ALT_MAG` | 2 | i16 le | i16 | `XAlterMag` |  | SDK_MISSING |
| `0x18` | `Y_ALT_MAG` | `Y_ALT_MAG` | `Y_ALT_MAG` | 2 | i16 le | i16 | `YAlterMag` |  | SDK_MISSING |
| `0x19` | `Z_ALT_MAG` | `Z_ALT_MAG` | `Z_ALT_MAG` | 2 | i16 le | i16 | `ZAlterMag` |  | SDK_MISSING |
| `0x1A` | `BMP_TEMPERATURE` | `BMP_TEMPERATURE` | `BMP_TEMPERATURE` | S3: 2<br>S3R: 3 | S3: u16 be<br>S3R: u24 le (i24 le on BMP581) | u16r, u24 | `Temperature` |  | SDK_MISSING |
| `0x1B` | `BMP_PRESSURE` | `BMP_PRESSURE` | `BMP_PRESSURE` | 3 | S3: u24 be<br>S3R: u24 le | u24r, u24 | `Pressure` |  | SDK_MISSING |
| `0x1C` | `GSR_RAW` | `GSR_RAW` | `GSR_RAW` | 2 | u16 le | u16 | `GsrRaw` | `GSR` |  |
| `0x1D` | `EXG_ADS1292R_1_STATUS` | `EXG_ADS1292R_1_STATUS` | `EXG_ADS1292R_1_STATUS` | 1 | u8 le | u8 | `EXG_ADS1292R_1_STATUS` | `Exg1_Status` |  |
| `0x1E` | `EXG_ADS1292R_1_CH1_24BIT` | `EXG_ADS1292R_1_CH1_24BIT` | `EXG_ADS1292R_1_CH1_24BIT` | 3 | i24 be | i24r | `EXG_ADS1292R_1_CH1_24BIT` | `Exg1_CH1_24Bit` |  |
| `0x1F` | `EXG_ADS1292R_1_CH2_24BIT` | `EXG_ADS1292R_1_CH2_24BIT` | `EXG_ADS1292R_1_CH2_24BIT` | 3 | i24 be | i24r | `EXG_ADS1292R_1_CH2_24BIT` | `Exg1_CH2_24Bit` |  |
| `0x20` | `EXG_ADS1292R_2_STATUS` | `EXG_ADS1292R_2_STATUS` | `EXG_ADS1292R_2_STATUS` | 1 | u8 le | u8 | `EXG_ADS1292R_2_STATUS` | `Exg2_Status` |  |
| `0x21` | `EXG_ADS1292R_2_CH1_24BIT` | `EXG_ADS1292R_2_CH1_24BIT` | `EXG_ADS1292R_2_CH1_24BIT` | 3 | i24 be | i24r | `EXG_ADS1292R_2_CH1_24BIT` | `Exg2_CH1_24Bit` |  |
| `0x22` | `EXG_ADS1292R_2_CH2_24BIT` | `EXG_ADS1292R_2_CH2_24BIT` | `EXG_ADS1292R_2_CH2_24BIT` | 3 | i24 be | i24r | `EXG_ADS1292R_2_CH2_24BIT` | `Exg2_CH2_24Bit` |  |
| `0x23` | `EXG_ADS1292R_1_CH1_16BIT` | `EXG_ADS1292R_1_CH1_16BIT` | `EXG_ADS1292R_1_CH1_16BIT` | 2 | i16 be | i16r | `EXG_ADS1292R_1_CH1_16BIT` | `Exg1_CH1_16Bit` |  |
| `0x24` | `EXG_ADS1292R_1_CH2_16BIT` | `EXG_ADS1292R_1_CH2_16BIT` | `EXG_ADS1292R_1_CH2_16BIT` | 2 | i16 be | i16r | `EXG_ADS1292R_1_CH2_16BIT` | `Exg1_CH2_16Bit` |  |
| `0x25` | `EXG_ADS1292R_2_CH1_16BIT` | `EXG_ADS1292R_2_CH1_16BIT` | `EXG_ADS1292R_2_CH1_16BIT` | 2 | i16 be | i16r | `EXG_ADS1292R_2_CH1_16BIT` | `Exg2_CH1_16Bit` |  |
| `0x26` | `EXG_ADS1292R_2_CH2_16BIT` | `EXG_ADS1292R_2_CH2_16BIT` | `EXG_ADS1292R_2_CH2_16BIT` | 2 | i16 be | i16r | `EXG_ADS1292R_2_CH2_16BIT` | `Exg2_CH2_16Bit` |  |
| `0x27` | `STRAIN_HIGH` | `STRAIN_HIGH` | `STRAIN_HIGH` | 2 |  | u12 | `BridgeAmpHigh` |  | SDK_MISSING |
| `0x28` | `STRAIN_LOW` | `STRAIN_LOW` | `STRAIN_LOW` | 2 |  | u12 | `BridgeAmpLow` |  | SDK_MISSING |
| `0x38` | `SOUND_LEVEL` | — | `SOUND_LEVEL` | 2 | i16 le |  |  |  | S3R only (§5.7) |

## 4. Channel order rules

**Channel order is not numeric channel-ID order.** It is the order in which
`ShimSens_configureChannels` appends entries to `sensing.cc`, which is a fixed
walk over the sensor blocks — and the two orders are genuinely different: on
Shimmer3R the magnetometer (IDs `0x07`-`0x09`) is emitted *before* the gyroscope
(`0x0A`-`0x0C`), and the low-noise accelerometer (`0x00`-`0x02`) after both.

`ShimSens_configureChannels` calls three per-bus configurators in this order:

1. `ADC_configureChannels()` — only when `ShimBrd_areMcuAdcsUsedForSensing()`
2. `I2C_configureChannels()`
3. `SPI_configureChannels()`

Each appends the channels for the sensors it owns, in its own fixed sequence,
and accumulates `sensing.dataLen`. The `INQUIRY_RESPONSE` reports exactly the
resulting list.

### 4.1 Shimmer3 order

MCU ADC channels come first on Shimmer3, because the MSP430's own ADC carries
most of the analog sensors:

| Order | Bus | Channels | Bytes |
|---:|---|---|---:|
| 1 | ADC | `X_LN_ACCEL`, `Y_LN_ACCEL`, `Z_LN_ACCEL` | 6 |
| 2 | ADC | `VBATT` | 2 |
| 3 | ADC | `EXTERNAL_ADC_7` | 2 |
| 4 | ADC | `EXTERNAL_ADC_6` | 2 |
| 5 | ADC | `EXTERNAL_ADC_15` | 2 |
| 6 | ADC | `INTERNAL_ADC_12` | 2 |
| 7 | ADC | `STRAIN_HIGH`, `STRAIN_LOW` | 4 |
| 8 | ADC | `INTERNAL_ADC_13` | 2 |
| 9 | ADC | `INTERNAL_ADC_14` | 2 |
| 10 | ADC | `GSR_RAW` **or** `INTERNAL_ADC_1` | 2 |
| 11 | I2C | `X_GYRO`, `Y_GYRO`, `Z_GYRO` | 6 |
| 12 | I2C | `X_WR_ACCEL`, `Y_WR_ACCEL`, `Z_WR_ACCEL` | 6 |
| 13 | I2C | `X_MAG`, then **`Z_MAG`, `Y_MAG`** on LSM303DLHC, else `Y_MAG`, `Z_MAG` | 6 |
| 14 | I2C | `X_ALT_ACCEL`, `Y_ALT_ACCEL`, `Z_ALT_ACCEL` | 6 |
| 15 | I2C | `X_ALT_MAG`, `Y_ALT_MAG`, `Z_ALT_MAG` | 6 |
| 16 | I2C | `BMP_TEMPERATURE`, `BMP_PRESSURE` | `BMPX80_PACKET_SIZE` |
| 17 | SPI | ExG chip 1: status, CH1, CH2 | 7 (24-bit) or 5 (16-bit) |
| 18 | SPI | ExG chip 2: status, CH1, CH2 | 7 (24-bit) or 5 (16-bit) |

> **The Shimmer3 magnetometer axis order is board-dependent.** With an
> LSM303DLHC the order is **X, Z, Y**; with the LSM303AH it is X, Y, Z. The
> firmware branches on `ShimBrd_isWrAccelInUseLsm303dlhc()`. A host that assumes
> XYZ will silently swap the Y and Z magnetometer axes on older boards. This is
> visible in the inquiry channel list — another reason to read it rather than
> assume.

> **GSR must be the last analog channel.** The source comment says so
> explicitly. `GSR_RAW` and `INTERNAL_ADC_1` are alternatives on the same input,
> which is why §10 of the InfoMem document has the firmware silently disable one
> when both are requested.

### 4.2 Shimmer3R order

Almost everything moved to SPI on Shimmer3R; only the LIS2MDL magnetometer is
on I2C, and the external ADS7028 ADC provides the analog channels at the end of
the SPI block.

| Order | Bus | Channels | Bytes |
|---:|---|---|---:|
| 1 | I2C | `X_MAG`, `Y_MAG`, `Z_MAG` (LIS2MDL) | 6 |
| 2 | SPI | `X_GYRO`, `Y_GYRO`, `Z_GYRO` | 6 |
| 3 | SPI | `X_LN_ACCEL`, `Y_LN_ACCEL`, `Z_LN_ACCEL` | 6 |
| 4 | SPI | **`BMP_PRESSURE`, `BMP_TEMPERATURE`** | 3 + 3 |
| 5 | SPI | `X_ALT_ACCEL`, `Y_ALT_ACCEL`, `Z_ALT_ACCEL` | 6 |
| 6 | SPI | `X_WR_ACCEL`, `Y_WR_ACCEL`, `Z_WR_ACCEL` | 6 |
| 7 | SPI | `X_ALT_MAG`, `Y_ALT_MAG`, `Z_ALT_MAG` | 6 |
| 8 | SPI | ExG chip 1: status, CH1, CH2 | 7 (24-bit) or 5 (16-bit) |
| 9 | SPI | ExG chip 2: status, CH1, CH2 | 7 (24-bit) or 5 (16-bit) |
| 10 | SPI (written by the firmware, no bus) | `SOUND_LEVEL`, configuration byte 233 bit 4 (§5.7) | 2 |
| 11 | SPI (ADS7028) | `INTERNAL_ADC_0` | 2 |
| 12 | SPI (ADS7028) | `STRAIN_HIGH`, `STRAIN_LOW` | 4 |
| 13 | SPI (ADS7028) | `INTERNAL_ADC_1` | 2 |
| 14 | SPI (ADS7028) | `INTERNAL_ADC_2` | 2 |
| 15 | SPI (ADS7028) | `GSR_RAW` **or** `INTERNAL_ADC_3` | 2 |
| 16 | SPI (ADS7028) | `EXTERNAL_ADC_0` | 2 |
| 17 | SPI (ADS7028) | `EXTERNAL_ADC_1` | 2 |
| 18 | SPI (ADS7028) | `EXTERNAL_ADC_2` | 2 |
| 19 | SPI (ADS7028) | `VBATT` | 2 |

The table above is the **usual** Shimmer3R layout, not the only one. Rows 11-19
exist only while `isAds7028Present()` holds — the daughter-card id must be
programmed, the hardware id must be Shimmer3R, and the board must not be an
SR48-6.0 (`Boards/shimmer_boards.c:279-283`); the block is also skipped when no
ADS7028 channel is enabled (`shimmer3r-firmware` `Core/Src/spi.c:935`).

> **On an SR48-6.0 the analog channels move to the front of the packet.** That
> board is wired to the STM32's own ADCs instead of an ADS7028
> (`ShimBrd_areMcuAdcsUsedForSensing()`, `Boards/shimmer_boards.c:305-309`), and
> `ADC_configureChannels()` runs **before** the I2C and SPI configurators
> (`Sensing/shimmer_sensing.c:94-99`). So the same analog channels appear first
> rather than last, and in a different internal order
> (`Shimmer_Driver/hal_adc.c:212-341`):
>
> | Order | Channels |
> |---:|---|
> | 1 | `VBATT` |
> | 2 | `EXTERNAL_ADC_0`, `EXTERNAL_ADC_1`, `EXTERNAL_ADC_2` |
> | 3 | `INTERNAL_ADC_0` |
> | 4 | `STRAIN_HIGH`, `STRAIN_LOW` **or** `INTERNAL_ADC_1`, `INTERNAL_ADC_2` |
> | 5 | `GSR_RAW` **or** `INTERNAL_ADC_3` |
>
> A host that has learned "VBATT is last on Shimmer3R" gets every byte offset
> wrong on this one board. Read the inquiry list.

> **An unprogrammed daughter-card id removes the analog channels entirely.**
> Both gates require `ShimBrd_isDaughterCardIdSet()`, so a Shimmer3R whose card
> id page is blank configures no ADC block at all: `VBATT`, GSR, PPG, the
> external ADCs and the bridge amplifier are absent from the inquiry list even
> though their enable bits are set, and nothing reports an error. The IMU
> channels stream normally, which makes it look like a channel-mapping bug
> rather than an unprovisioned board.

### 4.3 The differences that bite

| | Shimmer3 | Shimmer3R |
|---|---|---|
| Pressure / temperature order | **temperature, then pressure** | **pressure, then temperature** |
| Temperature width | 2 bytes | 3 bytes |
| Pressure width | 3 bytes | 3 bytes |
| First channel block | Low-noise accel (ADC) | Magnetometer (I2C) |
| `VBATT` position | Second | Last — but **first** on an SR48-6.0 (§4.2) |
| Magnetometer axis order | X, Z, Y on LSM303DLHC | X, Y, Z |
| Gyroscope byte order | **Big-endian** | Little-endian |
| Pressure and temperature byte order | **Big-endian** | Little-endian |

> **The pressure/temperature reversal is the single most damaging difference.**
> The two channels are enabled and disabled together by one configuration bit,
> so a host that hard-codes the Shimmer3 order and widths against a Shimmer3R
> mis-reads six bytes and shifts every channel after them. There is no error
> indication.

`MAX_NUM_CHANNELS` is 45 on Shimmer3 and 50 on Shimmer3R — the upper bound on
the inquiry channel list.

## 5. Per-channel encodings

Widths and encodings are in the §3 registry. The families are:

### 5.1 ADC channels — 2 bytes, unsigned, 12-bit right-aligned

`VBATT`, all `EXTERNAL_ADC_*` and `INTERNAL_ADC_*`, and the bridge-amplifier
pair. Two bytes little-endian holding an unsigned **12-bit** value in bits
11-0 — on both platforms. Shimmer3 uses the MSP430's ADC12; Shimmer3R uses
either the ADS7028, whose 12-bit result the packer right-aligns and masks with
`0x0FFF` (`shimmer3r-firmware` `Core/Src/spi.c:1415-1419`), or the STM32's own
ADC at `ADC_RESOLUTION_12B` (`Shimmer_Driver/hal_adc.c:131,729,749,785`). Bits
15-12 are emitted as zero; mask with `0x0FFF` anyway.

> **There is no 14-bit path.** The Java driver's `u14` type string for these
> channels has no counterpart in shipping firmware — the only
> `ADC_RESOLUTION_14B` in the platform code is under `SHIMMER4_SDK`
> (`Shimmer_Driver/hal_adc.c:1036`). A host dividing by 16383 reports values four times too
> small.

### 5.2 IMU channels — 2 bytes, signed

Each accelerometer, gyroscope and magnetometer axis is a signed 16-bit value
(12-bit on the Shimmer3R's ADXL371). **The byte order is the sensor's own.**
The packers copy each part's output registers into the packet unswapped,
starting from the register the driver's burst read begins at. A part whose
registers run high byte first therefore streams big-endian. On Shimmer3 that is
the gyroscope on every board and the magnetometer on first-generation boards:

| Channels | Shimmer3 part (generation, [board revisions](SHIMMER3_BOARD_REVISIONS.md)) | Byte order | Shimmer3R part | Byte order |
|---|---|---|---|---|
| Gyro `0x0A`-`0x0C` | MPU-9150 (first), MPU-9250 (second): read from `GYRO_XOUT_H` | **Big-endian** | LSM6DSV, from `OUTX_L_G` | Little-endian |
| | ICM-20948 (third): from `GYRO_XOUT_H` | **Big-endian** | | |
| Wide-range accel `0x04`-`0x06` | LSM303DLHC (first), from `OUT_X_L_A` | Little-endian | LIS2DW12, from `OUT_X_L` | Little-endian |
| | LSM303AHTR (second, third), from `OUT_X_L_A` | Little-endian | | |
| | ICM-20948 standing in for the LSM303 (third, no LSM fitted): byte-swapped to little-endian by the packer, Y sign-inverted | Little-endian. **Y offset by +255 counts in v1.01.007 and earlier** (below) | | |
| Magnetometer `0x07`-`0x09` | LSM303DLHC (first), from `OUT_X_H_M` | **Big-endian**, and axis order X, Z, Y (§4.1) | LIS2MDL, from `OUTX_L_REG` | Little-endian |
| | LSM303AHTR (second, third), from `OUTX_L_REG_M` | Little-endian | | |
| | ICM-20948's AK09916 (third, no LSM fitted), from `HXL` | Little-endian, **Z sign-inverted** by the packer to match the LSM303's placement | | |
| Alternate accel `0x14`-`0x16` | MPU-9150/9250 (first, second), ICM-20948 (third): from `ACCEL_XOUT_H` | **Big-endian** | ADXL371, from `XDATA_H` | **Big-endian**, 12-bit, left-justified |
| Alternate mag `0x17`-`0x19` | MPU-9150/9250's AK8975/AK8963, from `HXL`; ICM-20948's AK09916, from `HXL` | Little-endian | LIS3MDL, from `OUT_X_L` | Little-endian |

Which Shimmer3 part is fitted is decided at boot by
`ShimBrd_isGyroInUseMpu9x50()`, `ShimBrd_isGyroInUseIcm20948()`,
`ShimBrd_isWrAccelInUseLsm303dlhc()`, `ShimBrd_isWrAccelInUseLsm303ahtr()` and
`ShimBrd_isWrAccelInUseIcm20948()` (`Boards/shimmer_boards.c`). The packet
does not say which, so a host needs the expansion board's SR number, as the
Java driver does: its type strings are `i16r` (big-endian) for the Shimmer3
gyroscope, and for the Shimmer3 magnetometer on boards without the
second-generation IMU parts, and `i16` (little-endian) otherwise.

The Shimmer3R high-g accelerometer (`0x14`-`0x16`) carries a 12-bit value in
the top 12 bits of a big-endian word: `value = (byte0 << 4) | (byte1 >> 4)`,
then sign-extend from bit 11. That is the Java driver's `i12*>`. It is not
present on Shimmer3, where these IDs are the 9-axis chip's own accelerometer,
a plain big-endian `int16`.

> **On Shimmer3 boards where the ICM-20948 stands in for the LSM303, firmware up
> to v1.01.007 gave the wide-range accelerometer's Y axis a +255-count
> offset.** The packer inverts Y's sign to match the LSM303's placement. Up to
> v1.01.007 it assembled the value from the chip's big-endian bytes as if they
> were little-endian, negated that, and wrote the result high byte first
> (`shimmer3-firmware` `LogAndStream_Shimmer3/i2c.c`, `I2C_pollSensors`, @
> `0a6a650`). X and Z were correct.
>
> **Fixed in v1.01.009,** the first public release with the fix
> (`shimmer3-firmware` PR #129, commit `f43d6be`). The v1.01.008 release
> candidate also carries it. From then on Y is the negated reading, written
> little-endian like X and Z, at the revision pinned above.
>
> On affected firmware, what a host reads is the intended value plus 255, with
> three exceptions:
>
> - **Intended value exactly 0:** the host reads 0.
> - **Intended value from -255 to -1:** the host reads it plus 256.
> - **Intended value above 32512:** the reading wraps to negative full scale.
>
> In uncalibrated data this shows as:
>
> - a Y offset of 255 counts, about 0.016 g at ±2 g and 0.125 g at ±16 g;
> - one-sample dips of 255 counts while Y sits near 0 g;
> - a wrap close to positive full scale.
>
> **Calibration:** a calibration made on affected firmware absorbs the offset
> into its Y offset term. Such a unit needs its wide-range accelerometer
> recalibrated once it runs v1.01.009 or later.
>
> **Recovering the intended value exactly:** let `v` be the Y word read
> little-endian, and let `swap()` exchange its two bytes. The intended value is
> `-swap(-swap(v))`, with the negations in 16-bit two's complement.
>
> **Boards affected:** those `ShimBrd_isWrAccelInUseIcm20948()` selects, the
> "Third (no LSM)" rows of
> [SHIMMER3_BOARD_REVISIONS.md](SHIMMER3_BOARD_REVISIONS.md).
>
> **Checking a unit:** on these boards the alternate accelerometer
> (`0x14`-`0x16`) carries the same ICM-20948 reading, as raw big-endian words.
> Wide-range X then equals alternate X in every sample. Wide-range Y plus
> alternate Y is 255 on affected firmware (apart from the exceptions above),
> and 0 on v1.01.009 or later.

> **On Shimmer3R the magnetometer repeats its last reading when it has no new
> one.** The LIS2MDL converts at up to 100 Hz, and a packet that finds no fresh
> conversion carries the previous reading rather than zeros. The
> sample-and-hold is in `I2cSens_sensorNext()` in shimmer3r-firmware's
> `Core/Src/i2c.c`, at the pinned revision above. At packet rates above
> 100 Hz, runs of identical magnetometer samples are therefore normal: a host
> should not read them as a stuck sensor. Runs much longer than the packet rate
> divided by 100 still point to a fault.
>
> Firmware newer than the pinned revision extends this. A packet whose read
> could not start because the one before it was still on the bus also holds
> the previous reading, and a read that completes after its packet has gone is
> dropped, never written into a later packet, and counted in
> `i2cStaleCompletions`, which is readable over SWD. These two are not yet
> verified against a pinned revision (see *Still unverified* below).

### 5.3 ExG — status byte plus 24-bit or 16-bit big-endian samples

| Channel | Width | Encoding |
|---|---:|---|
| `EXG_ADS1292R_n_STATUS` | 1 | `uint8` bit flags |
| `EXG_ADS1292R_n_CHm_24BIT` | 3 | `int24`, **big-endian** |
| `EXG_ADS1292R_n_CHm_16BIT` | 2 | `int16`, **big-endian** |

ExG samples are big-endian on both platforms, because the bytes come straight
off the ADS1292R in its own order. Sign-extend from bit 23 or bit 15. They are
not the only big-endian channels: several IMU and pressure channels are too
(§5.2, §5.5).

A chip contributes 7 bytes in 24-bit mode (1 + 3 + 3) or 5 bytes in 16-bit mode
(1 + 2 + 2). The two chips are independent — one may be 24-bit while the other
is 16-bit.

### 5.4 GSR — packed range and value

`GSR_RAW` is one 16-bit little-endian word carrying **two fields**:

| Bits | Field |
|---|---|
| 15-14 | Active feedback resistor (0-3) |
| 13-0 | ADC value — 12 significant bits; bits 13-12 are always zero on both platforms (§5.1) |

`GSR_range()` packs it as `ADC_val | (current_active_resistor << 14)`. A host
must mask with `0x3FFF` before treating the low field as a measurement, and
must read the range bits **per sample**: under auto-range the firmware changes
resistor mid-stream, so the range is not a constant for the trial.

### 5.5 Pressure and temperature

| Platform | Temperature | Pressure | Byte order |
|---|---:|---:|---|
| Shimmer3 (BMP180, BMP280) | 2 bytes | 3 bytes | **Big-endian**, MSB first |
| Shimmer3R (BMP390, BMP581) | 3 bytes | 3 bytes | Little-endian, XLSB first |

As with the IMU (§5.2), the bytes are the part's own output registers, in
register order. On Shimmer3 `BMPX80_getTemp()` reads two bytes from the
temperature MSB register and `BMPX80_getPress()` three from the pressure MSB
register (`0xF6` on the BMP180; `0xFA` and `0xF7` on the BMP280), which is
why the Java driver decodes them as `u16r` and `u24r`. On the BMP280 the
temperature's XLSB register is not read at all. The Shimmer3R parts start their
data registers at the XLSB, so their fields arrive least significant byte first.

Both are raw — the compensation formula and the part's coefficient block turn
them into physical units (§7.4). Both are unsigned, with one exception: a
**Shimmer3R carrying a BMP581** streams temperature as a **signed** 24-bit
two's-complement value, because that part self-compensates and the firmware
relays its output register untouched (§7.4).

### 5.6 The width problem

**Widths are not derivable from the channel ID alone.** ID `0x1A`
(`BMP_TEMPERATURE`) is 2 bytes on Shimmer3 and 3 on Shimmer3R; the ADC block
`0x0D`-`0x13` means different physical inputs on each platform. A parser must
resolve widths against the hardware generation, which it learns from the
inquiry response, not from the channel list in isolation.

> A decoder that defaults unknown channel IDs to 2 bytes will appear to work and
> produce wrong data. Pressure at 3 bytes is the common case that exposes it:
> every channel after pressure shifts by one byte. Treat an unrecognised ID as
> fatal (§8).

### 5.7 Sound level — 2 bytes, signed, Shimmer3R only

`SOUND_LEVEL` (`0x38`) is the A-weighted level at the microphone: an int16,
little-endian, in hundredths of a dB(A) SPL. Divide by 100.
- **`-32768` (`0x8000`) is no level.** The capture is still starting, or is not
  running. It starts in the first 256-384 ms of sensing, or about a second when
  a log starts from rest. Report it as missing, not as −327.68 dB.
- **It is nominal**, not measured against a calibrated meter.
- **Each value covers 128 ms of audio** and repeats until the next one.
- **It lags its packet:** the middle of the 128 ms it describes is 64 to 192 ms
  before the packet's timestamp.

[SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md) §8 has the details. The channel is on
while configuration byte 233 bit 4 is set
([SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §8.5).
Firmware that predates it never sends `0x38`.

## 6. Configuration snapshot needed for conversion

Raw counts alone are not interpretable. To convert a packet a host must hold:

| Item | Source | Needed for |
|---|---|---|
| Hardware generation | `GET_DEVICE_VERSION` / inquiry | Channel meanings and widths |
| Channel list, in order | `INQUIRY_RESPONSE` | Slicing the packet at all |
| Sampling rate | InfoMem bytes 0-1 | Time base, filter design |
| Accel / gyro / mag ranges | InfoMem bytes 6, 8, 9, 130 (with MSB bits) | Selecting the right calibration set |
| Calibration blocks | InfoMem, or `GET_CALIB_DUMP` | Bias, sensitivity, alignment |
| GSR range | InfoMem byte 9 bits 3-1, **and the per-sample range bits** | Feedback resistor |
| Pressure oversampling | InfoMem bytes 9 and 130 | Sample timing |
| Pressure coefficients | `GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND` | Compensation |
| ExG registers | InfoMem bytes 10-29 | Gain, reference, lead-off |
| Expansion-board power | InfoMem byte 9 bit 0 | Whether GSR / PPG / bridge / skin-temp read anything at all (§8.1) |
| CRC mode | Session state | Packet framing |

> **Re-read after every configuration write.** Changing a range changes which
> calibration set applies; changing an enable bit changes the packet layout
> entirely. The firmware also silently corrects illegal combinations
> ([SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §10),
> so what the host asked for and what is in force may differ.

## 7. Raw-to-physical conversion

### 7.1 Inertial

Apply the three-parameter kinematic model:

```
C = inv(R) * inv(K) * (U - B)
```

with `B` bias, `K` the diagonal sensitivity matrix and `R` the alignment matrix.
The parameter block layout, the big-endian trap in bias and sensitivity, the
gyro sensitivity scale factor of 100, the degenerate-matrix fallback, and the
complete per-range default tables for every part on both platforms are in
[SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md) §3, §6 and §7.

Units: accelerometers m/s², gyroscopes deg/s.

The set that applies is the one matching the sensor's **currently configured
range**. Reading calibration without also reading the range gives the wrong
scale.

### 7.2 ADC and battery

Every ADC channel converts with one fixed formula, and **no per-channel
calibration for any of them is stored on the device** (§7.8):

```
mV = raw * 3000 / 4095
```

The reference is 3.0 V on both generations and on every Shimmer3R analog path,
ADS7028 and STM32 ADC alike — `VREF_EXTERNAL_SUPPLY_MV` is 3000 on product
hardware and 3300 only under `S3R_NUCLEO`
(`shimmer3r-firmware` `Shimmer_Driver/hal_Board.h:52-56`). The firmware's own
conversions are `adcValue * 3000 / 4095`
(`Shimmer_Driver/ADS7028_38/hal_ads7028_38.c:614`) and
`__HAL_ADC_CALC_DATA_TO_VOLTAGE(…, VREF_EXTERNAL_SUPPLY_MV, …)` at 12-bit
resolution (`Shimmer_Driver/hal_adc.c:1217-1219`).

`VBATT` additionally sits behind a ×2 resistive divider, on both platforms:

| Platform | Firmware's own conversion | Source |
|---|---|---|
| Shimmer3 | `((raw * 3000) >> 12) * 2` | `shimmer3-firmware` `LogAndStream_Shimmer3/adc.c` |
| Shimmer3R | `raw * 3000 / 4095 * 2` | `Shimmer_Driver/hal_adc.c:1214-1219`, `saveBatteryVoltageAndUpdateStatus` |

The two firmware formulas differ by one part in 4095, which is 2 mV at full
scale and less below it.

**The divider is 2, and the Java reference disagrees with itself about that.**
Its older monolithic packet path multiplies by 2
(`driver/ShimmerObject.java:1343`), while its newer per-sensor class multiplies
by `BATTERY_VOLTAGE_DIVIDER_RATIO` = 1.988
(`sensors/SensorBattVoltage.java:70,213-214`) — so which figure a host inherits
depends on which of the two object models it drives. Take the firmware's 2. How
the firmware then classifies the reading is in
[SHIMMER3_BATTERY_AND_CHARGING.md](SHIMMER3_BATTERY_AND_CHARGING.md) §1.

> **The ÷4 in `hal_adc.c` is not the battery.** It belongs to the STM32's
> internal `VBAT` monitor (`ADC_CHANNEL_VBAT`, a debug input). The battery
> measurement is `ADC_CHANNEL_VBATT`, through the board divider above.

An earlier revision of this section said the Java driver "applies a two-point
calibration to ADC channels where one has been stored". **There is nowhere on
the device to store one** — no InfoMem field, no calibration-dump record id, and
no length in `ShimCalib_findLength` for any analog channel (§7.8; the one
non-kinematic id with a length is BMP180's, which nothing fills). The sentence
has been removed rather than softened: it sent hosts looking for storage that
does not exist.

### 7.3 GSR

1. Split the 16-bit word: `range = w >> 14`, `adc = w & 0x3FFF` (§5.4).
2. Convert `adc` to millivolts: `mV = adc * 3000 / 4095`, on both platforms
   (§7.2). The value is 12 bits wide on both, so the auto-range thresholds
   below are 12-bit counts.
3. Apply the op-amp equation the firmware itself uses in `GSR_calcResistance`:

```
resistance_ohms = R_feedback[range] / (((mV / 1000) / 0.5) - 1.0)
```

4. Conductance in microsiemens is `1e6 / resistance_ohms`.

Feedback resistors, from `GSR_FEEDBACK_RESISTORS_OHMS`:

| Range code | Constant | Resistance |
|---:|---|---:|
| 0 | `HW_RES_40K` | 40,200 Ω |
| 1 | `HW_RES_287K` | 287,000 Ω |
| 2 | `HW_RES_1M` | 1,000,000 Ω |
| 3 | `HW_RES_3M3` | 3,300,000 Ω |
| 4 | `GSR_AUTORANGE` | Not a resistor — configuration only |

> **Range code 4 never appears in a sample.** `GSR_AUTORANGE` is a configuration
> value meaning "switch automatically"; the two bits in the sample always carry
> the *actual* resistor, 0-3. A host that sees 4 in the packed field has
> mis-parsed something.

Auto-range switching thresholds, applied by `GSR_controlRange`, are in raw ADC
counts with hysteresis:

| Current resistor | Switch down (to a larger resistor) below | Switch up (to a smaller resistor) above |
|---|---:|---:|
| `HW_RES_40K` | 1120 | — |
| `HW_RES_287K` | 1490 | 3960 |
| `HW_RES_1M` | 1630 | 3700 |
| `HW_RES_3M3` | 1125 | 3930 |

> **Auto-range transitions produce a discontinuity.** The firmware runs
> `GSR_smoothTransition` and repeats the last ADC value during the settling
> window, so consecutive identical samples around a range change are expected
> and are not a dropped-sample artefact.

### 7.4 Pressure and temperature

Four parts are supported, and the host needs the coefficient block for three of
them:

| Part | ID | Coefficient bytes | Notes |
|---|---:|---:|---|
| BMP180 | 0 | 22 | Shimmer3 |
| BMP280 | 1 | 24 | Shimmer3. Header splits them 22 + 2 |
| BMP390 | 2 | 21 | Both |
| BMP581 | 3 | **0** | Shimmer3R. Outputs pre-compensated data |

Fetch with `GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND` (0xA7). The reply is

```
[0xA6][1 + n][sensorId][coeffs × n]
```

— the length byte **counts the sensor id** (`Comms/shimmer_bt_uart.c:2064-2099`;
ids at `Comms/shimmer_bt_uart.h:297-301`). The id is sent in-band precisely so a
BMP581's empty coefficient block is distinguishable from an older firmware's
NACK. The legacy `0x59` and `0xA0` commands are Shimmer3-only and NACK on
Shimmer3R. Layout detail is in
[SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md) §5; the compensation formulae
themselves are Bosch's, in each part's datasheet — the firmware implements none
of them.

Two shifts are needed before the datasheet's algorithm sees the values, because
its `adc_T` and `adc_P` are **20-bit** and the packet does not carry the chip's
XLSB register. `raw` is the field assembled in its §5.5 byte order: big-endian
for the BMP180 and BMP280, little-endian for the BMP390.

| Part | Temperature in | Pressure in |
|---|---|---|
| BMP180 | as sent | `raw >> (8 - oss)`, `oss` being the configured oversampling |
| BMP280 | `raw << 4` | `raw >> 4` |
| BMP390 | as sent | as sent |

**BMP581 (Shimmer3R).** The six bytes are the part's own compensated output
registers, relayed as-is. The firmware reads from `TEMP_DATA_XLSB` and swaps the
two blocks so the packet keeps the BMP390 order, pressure first
(`shimmer3r-firmware` `Core/Src/spi.c:1382-1393`;
`Shimmer_Driver/BMP5/hal_bmp5.c:415-422`). Both fields are 3 bytes
little-endian:

| Channel | Encoding | Scale (Bosch API, `Shimmer_Driver/BMP5/BMP5_SensorAPI/bmp5.c:682-720`) |
|---|---|---|
| `BMP_PRESSURE` | `u24` LE | Pa = raw / 64 |
| `BMP_TEMPERATURE` | **`i24`** LE, two's complement | °C = raw / 65536 |

> **A BMP581 whose NVM trim has not loaded streams uncompensated values with no
> in-band indication.** The driver checks `STATUS.nvm_rdy`/`nvm_err`, retries
> three times and refuses to configure a part that never came up
> (`Shimmer_Driver/BMP5/hal_bmp5.c:117-126`), so a stream that starts at all is
> trustworthy — but nothing in the data itself says which case applies.

### 7.5 ExG

**24-bit mode.** Sign-extend the big-endian `int24`, then:

```
millivolts = sample * (V_REF * 1000) / (gain * (2^23 - 1))
```

**16-bit mode is not a 16-bit conversion.** The firmware builds the word from
bits **22:7** of the 24-bit result — its own driver header says so, "drops 7
least significant bits and most significant bit"
(`shimmer3r-firmware` `Shimmer_Driver/EXG/exg.h:134`; the bit-shuffle is
`Shimmer_Driver/EXG/exg.c:288-291` for chip 1 and `:261-266` for chip 2). The word is
therefore the 24-bit value over 128 with bit 22 as its sign, so:

```
millivolts = sample * (V_REF * 1000) / (2 * gain * (2^15 - 1))
```

Equivalently: treat the sample as `s24 >> 7` and use the 24-bit formula, or
double the gain — which is what the Java reference does on its live path. Using
`2^15 - 1` alone gives values **exactly twice too large**.

> **16-bit mode halves the usable input range** to ±V_REF / (2 · gain). Beyond
> that, bit 22 no longer agrees with bit 23 and the two chips wrap
> *differently* — chip 1 takes bit 22 as the sign, chip 2 keeps bit 23 and drops
> bit 22 — so a saturated CH1 reads differently on the two chips for the same
> input.

**V_REF** is `CONFIG2` bit 4, `VREF_4V`: 0 → **2.42 V**, 1 → **4.033 V**
(`Shimmer_Driver/EXG/ads1292.h:219,235-238`, which rounds them to 2.4 and 4).
The firmware's own ECG defaults write `CONFIG2 = 0x80` to both chips
(`Configuration/shimmer_config.c:1103,1113`; the test-signal preset writes
`0xAB` / `0xA3`, `:1078,1088`), so V_REF is 2.42 V unless a host has changed it.
Read the register back rather than assuming: `ShimConfig_checkAndCorrectConfig`
sets bit 3 (`CLK_EN`) on chip 1 where the ADS1292R clock lines are tied
(`Configuration/shimmer_config.c:911-917`), so the stored byte can differ from the one
written.

**Gain** comes from the PGA field of `CH1SET` / `CH2SET` in the configuration
bytes (InfoMem 10-29, see
[SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §5). The
datasheet is the authority for both encodings.

**Status byte.** One byte per chip, preceding its channel samples, carrying the
lead-off detection bits. The ADS1292R datasheet defines the bit positions; the
firmware passes the register through untouched.

### 7.6 Bridge amplifier

`STRAIN_HIGH` and `STRAIN_LOW` are a pair of ADC channels, always enabled and
disabled together, 4 bytes total. They are the two outputs of the bridge
amplifier on the SR49 expansion board; conversion is an offset and gain applied
per board revision, held in the Java driver's board configuration rather than
in the firmware.

Convert each as a 12-bit ADC channel first (§7.2); the board-specific offset
and gain then apply to millivolts.

Note that enabling the bridge amplifier forces two internal ADC channels off
(InfoMem §10.1), because they share inputs — and that it reads nothing at all
without the expansion-board power bit
([SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §10.7).

### 7.7 Timestamps

1. Unwrap the 24-bit counter (§2.1).
2. Divide by 32768 for seconds since streaming started.
3. To place samples on an absolute timeline, anchor against the real-world
   clock. The device's RWC is set by `SET_RWC_COMMAND` and read by
   `GET_RWC_COMMAND`; the offset between the free-running tick counter and the
   RWC is what converts one to the other.

> **On Shimmer3R the packet timestamp IS the low 24 bits of the real-world
> clock**, which makes an exact anchor possible from a single `GET_RWC`. The
> packet takes `RTC_get32()` (`Sensing/shimmer_sensing.c:445-476`) and the clock
> `RTC_get64()`; `RTC/shimmer_rtc.h:25-28` defines `RTC_getRwcTime` as the
> latter, and `shimmer3r-firmware` `Core/Src/rtc.c` gives the two functions
> identical bodies. So a host takes the value congruent to a sample's counter
> (mod 2^24) nearest its estimate of now, and the result is right to the tick —
> elapsed host time only has to be good to ±256 s to pick the wrap.
>
> **On Shimmer3 it is not.** That counter cannot be set: the real-world clock is
> the counter plus a stored offset, `RTC_getRwcTime()` returning
> `rwcTimeDiff64 + RTC_get64()`
> (`shimmer3-firmware` `Shimmer_Driver/5xx_HAL/hal_RTC.c:73-76`, set at `:78-86`).
> That offset **never goes over Bluetooth** — only into an SD-file header
> (`SDH_RTC_DIFF_*`) — so a Bluetooth host can only estimate where the counter
> stood when the reply was composed. The usable recipe is to take the host clock
> either side of the `GET_RWC` exchange, use the midpoint, and carry half the
> round trip as the anchor's stated uncertainty.
>
> Either way the samples' **spacing** is exact, being the device's own counter;
> it is only the constant offset that differs in quality between the two
> platforms.

> On Shimmer3 the SD header carries that offset in `SDH_RTC_DIFF_*`. On
> Shimmer3R the same eight bytes instead carry the top three bytes of the
> file's 64-bit initial timestamp, so a logged file on either generation can be
> placed on an absolute timeline — but by different arithmetic. See
> [SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md) §3.3 and
> [SHIMMER3_TIMEKEEPING.md](SHIMMER3_TIMEKEEPING.md).

### 7.8 What the device does and does not calibrate

Only the kinematic sensors have calibration stored on the device. Every other
conversion in §7 is a **fixed formula** compiled into the host, derived from the
board's components — there is nothing per-unit to fetch and nothing a
calibration procedure can adjust.

The store's own contents say so. `ShimCalib_defaultAll` seeds four sensors on
Shimmer3 and six on Shimmer3R and no others
(`Calibration/shimmer_calibration.c:388-403`), `ShimCalib_findLength` returns a
non-zero block size for exactly those ids
(`Calibration/shimmer_calibration.c:74-101`), and the InfoMem reserves a
21-byte block per kinematic sensor and for nothing else
(`Configuration/shimmer_config.h:102-105` and `:118-119`).

| Channel family | Calibration on the device | What the host applies |
|---|---|---|
| LN accel, WR accel, alt accel, gyro, mag, alt mag | **Yes** — 21-byte bias / sensitivity / alignment block per sensor **per range** | That block (§7.1). Absent or default-timestamped → the range's nominal sensitivity |
| VBATT | No | `raw × 3000 / 4095 × 2` (§7.2) |
| External and internal ADC, PPG | No | `raw × 3000 / 4095` (§7.2) |
| GSR | No | The per-range amplifier equation, range read per sample (§7.3) |
| Bridge amplifier / strain | No | The SR49 board's fixed offset and gain (§7.6) |
| ExG | No | The chip's own gain and reference registers, read back over the link (§7.5) |
| BMP pressure and temperature | No — see below | Bosch compensation with coefficients fetched from the chip (§7.4) |
| Timestamp | No | Unwrap and divide by 32768 (§7.7) |

> **The pressure coefficients are not in the calibration store, on either
> platform.** `ShimCalib_findLength` does return 22 for
> `SC_SENSOR_BMP180_PRESSURE` (id 36) under `SHIMMER3`
> (`Calibration/shimmer_calibration.h:106`, `:153`), so a host can write a
> 22-byte record under that id and read it back — but the firmware never fills
> it, never reads it, and never copies it anywhere: those two lines are the
> only mentions of the id in the whole tree. The matching InfoMem slot was
> reserved and then commented out
> (`Configuration/shimmer_config.h:136`). Fetch the coefficients from the chip
> with `GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND` (§7.4); a record found
> under id 36 in a dump is something a host put there.

> **Unrecognised ids are stored but never applied.** `SET_CALIB_DUMP_COMMAND`
> writes bytes straight into the calibration RAM blob at a host-chosen offset
> (`Comms/shimmer_bt_uart.c:1175-1190`), which is then persisted and served
> back verbatim. Only the known sensor ids are pushed on into the InfoMem
> blocks and the SD header
> (`Calibration/shimmer_calibration.c:1063-1079`). So a round trip through the
> device is not evidence that the device understands what was written: a
> mis-typed id survives the write, the read-back and a power cycle, while
> changing nothing about the data that streams.

## 8. Normative interpretation rules

A conforming parser must:

1. **Take the channel list and its order from `INQUIRY_RESPONSE`.** Never from
   the sensor-enable bitmap, never from numeric channel-ID order, never from a
   hard-coded table.
2. **Re-inquire after any configuration write.** The firmware silently corrects
   illegal combinations, so the layout after a write may not be the one
   requested.
3. **Resolve channel widths against the hardware generation.** IDs `0x0D`-`0x13`
   and `0x1A` mean different things and have different widths on the two
   platforms.
4. **Treat an unknown channel ID as fatal.** Widths are not self-describing, so
   an unrecognised ID makes every subsequent byte offset in the packet unsound.
   Do not skip it and continue; stop, or mark the whole packet untrusted. A
   decoder that guesses two bytes will produce plausible, wrong numbers.
5. **Validate the total.** The sum of the resolved channel widths plus 4 plus
   the CRC length must equal the received packet length. This is the only
   integrity check available on the layout, and it catches most width errors
   immediately.
6. **Honour the session CRC mode** — the trailing byte count is session state,
   not something the packet declares.
7. **Read the GSR range bits per sample**, not once per trial.
8. **Unwrap the timestamp**, and do not assume the host's arrival time bears any
   relation to it.

### 8.1 A well-formed packet is not a correct reading

Every check in this document — the width total of rule 5, the CRC of §2.2, the
timestamp continuity of §7.7 — validates the *transport*. All of them pass on a
packet whose sample values are stale or zero, because the packet is genuinely
well formed. Three configuration faults look exactly like this:

| What is seen | Cause |
|---|---|
| The same reading repeated across several packets, timestamps advancing normally, 0% packet loss, CRCs valid | The sensor's output rate is **below** the packet rate. The firmware reads the same conversion more than once, or, on Shimmer3R, repeats the part's last reading on a tick with nothing new (below) |
| All-zero data on every channel of one sensor, unchanged across reconnections | That sensor's output rate is set to its **power-down** code while its channels are enabled |
| Zeros, or an unpowered front end's noise, on GSR / PPG / bridge-amp / skin-temp while the IMU channels are fine; CRCs valid; unchanged across reconnections | The expansion-board power bit (InfoMem byte 9 bit 0) is off. The firmware does not derive it from the channel enables — [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §10.7 |

All three are stored-configuration faults, not streaming faults, and no
parser-side check can distinguish them from real data — a flat signal is a
legitimate reading. The rate invariant, the per-sensor rate tables, and how a
host is supposed to keep them coherent are in
[SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §10.6;
the expansion rail is §10.7 of the same document.

**On Shimmer3R, six parts are read only when they have a new sample.** The
LSM6DSV, the LIS2DW12 wide-range accelerometer, the LIS2MDL magnetometer and the
BMP390/BMP581 check their data-ready line once it is switched on, which the
driver does when the packet rate is above the part's output rate. The LIS3MDL
and the ADXL371 always check. On a tick with nothing new, the packet repeats the
part's last reading (`SpiSens_holdLastSample` in `Core/Src/spi.c`,
`lis2mdlHoldLastMag` in `Core/Src/i2c.c`). Only the first packets of a session,
before the part's first conversion, can still be zero.

**Firmware up to v1.01.027 repeated the reading for only three of them.**

- **The pressure sensor and both magnetometers** held their last reading
  (DEV-818).
- **The LSM6DSV, the LIS2DW12 and the ADXL371** left the slot unwritten, so it
  carried what the packet ring held there:
  - zero in the first 1024 packets of a session;
  - then the reading from exactly 1024 packets earlier.
- **Stream and SD log carry the same bytes.**
- **A stored configuration reaches it through the LIS2DW12 in a low-power
  mode,** which delivers 200 Hz at most. Above that packet rate, about
  1 − 200/f of packets are affected. On v1.01.027 a bench unit measured:
  - 21.2% at 256 Hz;
  - 1.6% at 204.8 Hz;
  - none at 128 Hz.
- **In motion it shows as spikes on the wide-range accelerometer alone,** while
  the low-noise accelerometer stays clean.

DEV-1561 made all six hold.

Worth knowing before investigating a "corrupt stream" report: if the packet
structure validates and only the *values* look wrong, the radio is not the place
to look.

## Still unverified / not found in code

- **The Shimmer3 sample-timer re-arm is not yet pinned to a release** (§2.1).
  It was read from `shimmer3-firmware` @ `8c13b48`, which `main` merged as
  `ebc21c2`; the first release that carries it is
  `LogAndStream_Shimmer3_v1.01.007`. Re-read it there, pin the **Verified
  against** block to it, and check this item off.
- ~~**The Shimmer3R period for an odd `samplingRateTicks`.**~~ — resolved:
  measured on a Shimmer3R running a Release build of `c8c69e71` (it reports
  v1.01.021). In seven 15 s SD logs, every step was exactly
  `2 × floor(samplingRateTicks / 2)` ticks: 32 → 32, 33 → 32, 65 → 64,
  131 → 130, 327 → 326, 654 → 654 and 655 → 654 (§2.1). The SD file's stamps
  are the same packet bytes the stream sends.
- **The Shimmer3R magnetometer's busy-bus hold and dropped late reads**
  (§5.2). They come from a shimmer3r-firmware change newer than the pinned
  `8f800952`, so they are described here but not yet verified against a pinned
  revision. The hold for no fresh conversion is verified at `8f800952`. The
  change is on `main` (`cc7f24be`; `i2cStaleCompletions` in `Core/Src/i2c.c`)
  and first released in `LogAndStream_Shimmer3R_v1.01.022`. Re-pin the
  Shimmer3R packers to a release that carries it, and check this item off.
- ~~**The Shimmer3R ADS7028 reference voltage and resolution.**~~ — resolved:
  **12-bit at 3.0 V**, on every Shimmer3R analog path. The packer masks with
  `0x0FFF` (`Core/Src/spi.c:1415-1419`), the driver's own conversion is
  `adcValue * 3000 / 4095` (`Shimmer_Driver/ADS7028_38/hal_ads7028_38.c:614`),
  the reference constant is `VREF_EXTERNAL_SUPPLY_MV` = 3000 on product hardware
  (`Shimmer_Driver/hal_Board.h:52-56`), and the STM32's own ADC runs at
  `ADC_RESOLUTION_12B`. The Java `u14` type string has no firmware counterpart:
  the only 14-bit resolution in the platform code is under `SHIMMER4_SDK`
  (`Shimmer_Driver/hal_adc.c:1036`). Both platforms' conversions are now in §7.2.
- ~~`BMPX80_PACKET_SIZE` on Shimmer3~~ — resolved: `BMPX80_TEMP_BUFF_SIZE`
  (`0x02`) + `BMPX80_PRESS_BUFF_SIZE` (`0x03`) = 5, confirming the registry's
  2-byte temperature and 3-byte pressure.
- **Channels declared but never emitted.** `X_ALT_MAG` through `Z_ALT_MAG` and
  several ADC channels appear in the ID registry with a Java channel name but no
  SDK entry (`SDK_MISSING` in §3). The alternate magnetometer is real hardware
  on Shimmer3R — the LIS3MDL on the sensing SPI bus (`CS_LIS3MDL` `PE6`,
  `LIS3MDL_DRDY` `PE2`), with `altMagRange` / `altMagRate` configuration and
  calibration commands in `common` — so the gap is on the SDK side, not the
  firmware's. Whether the ADC channels are reachable on every shipping board
  was not established.
- ~~The `i12*` encoding marker~~ — resolved from the Java reference decoder
  (`UtilParseData.java`, type `i12*>`, which the driver assigns to the
  Shimmer3R high-g channels): `(byte0 << 4) | (byte1 >> 4)`, then a 12-bit
  two's complement. The 12 significant bits are left-justified in a
  **big-endian** word, as the ADXL371 lays them out from `XDATA_H` (§5.2).
  An earlier version of this note cited the driver's `i12>` decoder, which
  reads the word little-endian; nothing assigns `i12>` to these channels.
- **Bridge-amplifier offset and gain constants.** Held in the Java driver's
  per-board configuration; not present in the firmware and not restated here.
