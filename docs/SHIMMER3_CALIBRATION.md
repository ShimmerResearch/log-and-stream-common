# Shimmer3 / Shimmer3R Sensor Calibration

Per-device kinematic calibration — bias, sensitivity and axis alignment for each
accelerometer, gyroscope and magnetometer — is stored on the device, exposed to
host software over the Bluetooth protocol in two different shapes, mirrored into
the SD-card file header, and kept as a file on the SD card so a logged trial can
be converted after the fact.

This document is the byte-level specification of those blocks, shared by the
firmware and the host SDKs.

> **Verified against** — the revisions these byte-level claims were read from.
> A pinned commit is a citation, not a claim of currency: when the firmware
> moves on, this document needs re-checking against it rather than the stamp
> being wrong, and the `file:line` references throughout only resolve because
> the revision is pinned here.
>
> - **Firmware (authority for bytes):** `log-and-stream-common` @ `ff242a6` —
>   `Calibration/shimmer_calibration.h` (`sc_t` / `sc_data_u` / `sc_default_t`,
>   the `SC_OFFSET_*` blob offsets, `SC_SENSOR_*` sensor IDs, `SC_SENSOR_RANGE_*`
>   range codes, `SC_DATA_LEN_STD_IMU_CALIB`),
>   `Calibration/shimmer_calibration.c` (blob assembly, per-sensor default seeds,
>   RAM/file persistence, config-byte synchronisation),
>   `Configuration/shimmer_config.h` (`gImuConfig` and the `NV_*_CALIBRATION`
>   offsets), `Comms/shimmer_bt_uart.c`
>   (`ShimBt_replySingleSensorCalibCmd`, `ShimBt_calibrationChangeCommon`,
>   the `GET`/`SET_CALIB_DUMP` handlers).
> - **Platform firmware:** `shimmer3-firmware` @ `2765ff4`,
>   `shimmer3r-firmware` @ `8f800952`.
> - **Pressure coefficient byte order (§5):** `shimmer3-firmware` @ `0a6a650`
>   — `LogAndStream_Shimmer3/Shimmer_Driver/BMPX80/bmpX80.{h,c}` (`BMPX80_getCalibCoeff`);
>   `shimmer3r-firmware` @ `ce1f4fc1` — `Shimmer_Driver/BMP3/hal_bmp3.c`;
>   `log-and-stream-common` @ `6f6dc5f` — `Comms/shimmer_bt_uart.c`,
>   `SDCard/shimmer_sd_header.c` (both copy `get_bmp_calib_data_bytes()`).
> - **Host reference implementations:** `Shimmer-Java-Android-API` @ `edc3f7d9`
>   (v0.11.8_beta) — the `sensors/` calibration classes
>   (`adxl371/SensorADXL371.java`, `bmpX80/SensorBMP390.java`,
>   `bmpX80/SensorBMP180.java`, `SensorBattVoltage.java`) and
>   `driver/ShimmerObject.java`; `shimmer-web-sdk` @ `8f78313`.

> **How to read this document.** **S3** = Shimmer3 (MSP430, LogAndStream);
> **S3R** = Shimmer3R (STM32U5). The **Gen** column says which generation a
> sensor ID or block applies to; the `SC_SENSOR_*` IDs are **disjoint between the
> two platforms** (S3 uses 2 and 30-36, S3R uses 37-43), so a blob identifies its
> own hardware generation by the IDs it contains.
>
> There are **two representations of the same calibration data** and it matters
> which one a host is holding: the *per-sensor 21-byte block* as it sits in the
> configuration bytes and as the six per-sensor Bluetooth commands exchange it,
> and the *calibration dump blob*, a self-describing TLV-ish container with a
> header, per-sensor headers and timestamps, which is what `GET_CALIB_DUMP` /
> `SET_CALIB_DUMP` page across and what the SD-card calibration file holds.
> The firmware keeps both in sync; §8 gives the precedence rules.
>
> This document covers **LogAndStream** only.

**Source references:**

| Layer | File |
|---|---|
| Blob format, offsets, sensor IDs | `Calibration/shimmer_calibration.h` |
| Blob assembly, defaults, persistence | `Calibration/shimmer_calibration.c` |
| 21-byte block in the config bytes | `Configuration/shimmer_config.h` — `gImuConfig`, `NV_*_CALIBRATION` |
| Bluetooth access | `Comms/shimmer_bt_uart.c` — see [SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) §7.6 |
| SD header mirror | `SDCard/shimmer_sd_header.h` — `SDH_*_CALIBRATION` |
| Calibration file on the SD card | `Calibration/shimmer_calibration.c` — `ShimCalib_ram2File` / `ShimCalib_file2Ram` |
| Pressure coefficient blocks | `Comms/shimmer_bt_uart.c` — `case GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND` |
| Applying calibration | `Shimmer-Java-Android-API` — `driver/ShimmerObject.java`, `sensors/` |
| Host reference (TypeScript) | `shimmer-web-sdk` |

---

## 1. Overview

Every Shimmer3 and Shimmer3R carries per-device kinematic calibration for its
inertial sensors. "Kinematic" here means the three-parameter model shared by
every accelerometer, gyroscope and magnetometer on both platforms: a **bias**
(offset) vector, a **sensitivity** vector, and a 3x3 **alignment** matrix. One
such parameter set exists *per sensor, per range* — changing the wide-range
accelerometer from ±2 g to ±4 g selects a different stored set, it does not
rescale the current one.

Pressure sensors are calibrated by a completely different mechanism: the part's
own factory trim coefficients, read straight out of the sensor and passed to
the host uninterpreted (§5).

> **The inertial sensors are the only ones with calibration on the device.**
> Battery voltage, the external and internal ADC channels, PPG, GSR, the bridge
> amplifier and the ExG channels have none: their conversions are fixed formulas
> derived from the board's components, and no calibration procedure adjusts
> them. `ShimCalib_defaultAll` seeds four sensors on Shimmer3 and six on
> Shimmer3R and no others (`Calibration/shimmer_calibration.c:388-403`), and
> `ShimCalib_findLength` gives a block size to those ids and, on Shimmer3, to
> one more that nothing ever fills — BMP180's, see §5 (`:74-101`). The
> family-by-family table is in
> [SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §7.8.

The same kinematic parameters exist in four places at once, and the firmware
keeps them synchronised:

| Where | Shape | Purpose |
|---|---|---|
| Configuration bytes (InfoMem) | Bare 21-byte blocks at fixed offsets | The authoritative persistent copy; survives power loss |
| Calibration dump in RAM | Self-describing blob, header + per-sensor records | What `GET`/`SET_CALIB_DUMP` page across; carries per-sensor timestamps and covers ranges that are not currently selected. On Shimmer3R, every InfoMem write also stores it in flash (§8.5) |
| SD-card file `/Calibration/calib_<mac4>` | Byte-identical copy of the RAM blob | Lets a logged trial be converted after the fact, and survives a configuration rewrite |
| SD-card data-file header | Bare 21-byte blocks at `SDH_*` offsets, plus timestamps | Stamped into each logged file so the file is self-describing |

A host can therefore read calibration in **two different shapes**, and it
matters which one it is holding:

- **Per-sensor 21-byte blocks** — what the per-sensor Bluetooth calibration
  commands exchange, and what sits in the configuration bytes and the SD
  header. These cover only the *currently configured range* of each sensor.
- **The calibration dump blob** — what `GET_CALIB_DUMP` / `SET_CALIB_DUMP`
  transfer. Self-describing, carries every range the firmware has a set for,
  and carries a timestamp per sensor.

§8 gives the precedence rules between them.

> **Not the same as the streaming data.** Calibration parameters describe how to
> convert raw ADC counts to physical units; they are never applied on-device to
> the streamed or logged samples, which are always raw. Conversion is entirely
> the host's job — see §7.

## 2. Calibration dump blob

The blob is a flat byte array: a 10-byte global header followed by a sequence of
variable-length per-sensor records. It is held in RAM as `shimmerCalib_ram[]`,
written verbatim to the SD card, and paged over Bluetooth in 128-byte chunks.

### 2.1 Global header (10 bytes)

| Offset | Name | Size | Meaning |
|---:|---|---:|---|
| 0 | `SC_OFFSET_LENGTH_L` | 2 (LE) | Blob length, **excluding these two length bytes** |
| 2 | `SC_OFFSET_VER_HW_ID_L` | 2 (LE) | `DEVICE_VER` — hardware identifier |
| 4 | `SC_OFFSET_VER_FW_ID_L` | 2 (LE) | `FW_IDENTIFIER` |
| 6 | `SC_OFFSET_VER_FW_MAJOR_L` | 2 (LE) | Firmware major version |
| 8 | `SC_OFFSET_VER_FW_MINOR_L` | 1 | Firmware minor version |
| 9 | `SC_OFFSET_VER_FW_INTER_L` | 1 | Firmware patch ("internal") version |
| 10 | `SC_OFFSET_FIRST_SENSOR` | — | First per-sensor record starts here |

> **The length field excludes itself.** A freshly initialised blob with no
> sensor records reports length **8**, not 10 — `ShimCalib_init` sets
> `shimmerCalib_ramLen = 8` while the header occupies bytes 0-9. Total bytes on
> the wire or on disk are always `length + 2`. Hosts that treat the field as the
> total will truncate the last two bytes of the final record.

> **The version fields are stamped by the device, not by the writer.** After a
> `SET_CALIB_DUMP` completes, `ShimCalib_ramWrite` calls `ShimCalib_initVer`,
> overwriting bytes 2-9 of whatever the host just uploaded with the running
> firmware's own identifiers. A host cannot forge these, and a blob read back
> will not byte-match the one written if the host supplied different version
> bytes.

### 2.2 Per-sensor record

Each record is a 12-byte header followed by `data_len` bytes of payload, laid
out to match the `sc_t` struct:

| Offset in record | Name | Size | Meaning |
|---:|---|---:|---|
| 0 | `SC_OFFSET_SENSOR_ID_L` | 2 (LE) | Sensor ID — see §2.3 |
| 2 | `SC_OFFSET_SENSOR_RANGE` | 1 | Range code this set applies to |
| 3 | `SC_OFFSET_SENSOR_LENGTH` | 1 | `data_len` — payload byte count |
| 4 | `SC_OFFSET_SENSOR_TIMESTAMP` | 8 | Calibration timestamp, RWC ticks, little-endian |
| 12 | `SC_OFFSET_SENSOR_DATA` | `data_len` | Payload — 21 bytes for every kinematic sensor |

> **`sc_t` is not declared packed, and the firmware copies it as if it were.**
> There is no `__attribute__((packed))` or `#pragma pack` on the declaration
> (`Calibration/shimmer_calibration.h:68-75`); the offsets above hold because
> the natural layout happens to have no padding — `uint16_t` at 0, two
> `uint8_t`, an eight-byte array, then a union whose widest member is
> `uint16_t`, so offset 12 is already aligned. The read and write paths
> `memcpy` straight between the blob and the struct
> (`Calibration/shimmer_calibration.c:298-301`), which is only correct while
> that coincidence holds. Treat the table above as the specification and the
> struct as an implementation that currently agrees with it: a host must parse
> the offsets, never a compiler's idea of the struct.

Records are found by linear scan from offset 10, stepping `12 + data_len` each
time; there is no index. A record is identified by the **pair** (`id`, `range`),
so the same sensor appears once per range for which a set exists.

An all-zero timestamp means "never calibrated, this is a firmware default seed"
— `ShimCalib_singleSensorToCalibDump` is called with `setCalibTsZero = 1` on the
boot path and `0` when a genuine calibration is being recorded, in which case it
stamps `RTC_getRwcTime()`. So a zero timestamp can also be a real calibration
that start-up took from the configuration bytes, which hold no time. On
Shimmer3R a record in the flash copy keeps its timestamp across a restart, unless
the configuration bytes hold a different block for that range (§8.5).

### 2.3 Sensor IDs

The IDs are **disjoint between the two platforms**, so a blob identifies its own
hardware generation by the IDs it contains.

| ID | Constant | Gen | Payload |
|---:|---|:--:|---:|
| 2 | `SC_SENSOR_ANALOG_ACCEL` | S3 | 21 |
| 30 | `SC_SENSOR_MPU9X50_ICM20948_GYRO` | S3 | 21 |
| 31 | `SC_SENSOR_LSM303_ACCEL` | S3 | 21 |
| 32 | `SC_SENSOR_LSM303_MAG` | S3 | 21 |
| 33 | `SC_SENSOR_MPU9X50_ICM20948_ACCEL` | S3 | — |
| 34 | `SC_SENSOR_MPU9X50_ICM20948_MAG` | S3 | — |
| 36 | `SC_SENSOR_BMP180_PRESSURE` | S3 | 22 |
| 37 | `SC_SENSOR_LSM6DSV_ACCEL` | S3R | 21 |
| 38 | `SC_SENSOR_LSM6DSV_GYRO` | S3R | 21 |
| 39 | `SC_SENSOR_LIS2DW12_ACCEL` | S3R | 21 |
| 40 | `SC_SENSOR_ADXL371_ACCEL` | S3R | 21 |
| 41 | `SC_SENSOR_LIS3MDL_MAG` | S3R | 21 |
| 42 | `SC_SENSOR_LIS2MDL_MAG` | S3R | 21 |
| 43 | `SC_SENSOR_BMP390_PRESSURE` | S3R | — |
| 100 | `SC_SENSOR_HOST_ECG` | both | — |
| 0xFF | `SC_SENSOR_ALL` | both | Wildcard, not a record ID |

> **IDs 33, 34, 43 and 100 are declared but never written.**
> `ShimCalib_defaultAll` seeds only 2/30/31/32 on Shimmer3 and
> 37/38/39/40/41/42 on Shimmer3R, and `ShimCalib_findLength` returns **0** for
> 33, 34, 43 and 100. A record with one of those IDs cannot round-trip: it would
> be accepted into the blob by a `SET_CALIB_DUMP` but read back with a
> zero-length payload. Pressure calibration reaches the host over a separate
> command (§5), not through the blob, despite IDs 36 and 43 existing.

### 2.4 Size limits and paging

| Constant | Value | Meaning |
|---|---:|---|
| `SHIMMER_CALIB_RAM_MAX` | 1024 | Maximum blob size, both platforms (S3R via `INFOMEM_CALIB_SIZE = 0x400`) |
| `SHIMMER_CALIB_COPY_SIZE` | 128 | Paging unit for the SD file and the Bluetooth transfer |
| `SHIMMER_CALIB_DATA_MAX` | 22 | Largest per-record payload the `sc_data_u` union can hold |

`ShimCalib_ramWrite` and `ShimCalib_ramRead` both reject any request with
`length > 128`, `offset > 1023`, or `length + offset > 1024`.

A `SET_CALIB_DUMP` transfer is **stateful and must start at offset 0**. The
first chunk is what tells the firmware the total size. It must be at offset 0
and carry at least the two length bytes; the firmware reads the length field out
of the chunk itself and sets the expected byte count to `length + 2`. A start
that is shorter, is at offset 1, or declares more than the 1024-byte RAM is
refused, and leaves no transfer open; so is a start that fails the length and
offset limits above. So is a start declaring fewer than 8 bytes: the version
header that follows the length field would lie outside the dump, and the next
appended record would land on it. Earlier firmware also took offset 1 as a
start, and a start without both length bytes took the missing one from the
previous transfer. A start also clears the rest of the staging buffer, so a byte
the transfer never writes commits as zero, not as the previous dump's. Chunks at
offset 2 or beyond only accumulate a running total, and only while a transfer is
open. With none open, such a chunk is refused and the staging buffer is not
written. That covers the time before the first transfer, after one completes,
and after a refused start. A part-way start while an earlier transfer is still
open accumulates against that transfer's expected size, and the firmware commits
the blob as soon as the running total reaches it. The total counts bytes
received, not bytes covered, so a repeated chunk can complete a transfer with a
gap in it; the gap commits as zero. On commit, `ShimCalib_ramWrite` re-stamps
the version bytes, closes the transfer, and pushes the new values out to the
configuration bytes and the SD header via
`ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(1)` — which writes InfoMem.

## 3. The 21-byte kinematic block

Every kinematic sensor uses the same 21-byte payload, identical in the
configuration bytes, in the SD header, on the wire, and inside a calibration
dump record:

| Bytes | Field | Encoding |
|---:|---|---|
| 0-1 | Bias X | `int16`, **big-endian** |
| 2-3 | Bias Y | `int16`, big-endian |
| 4-5 | Bias Z | `int16`, big-endian |
| 6-7 | Sensitivity X | `int16`, big-endian |
| 8-9 | Sensitivity Y | `int16`, big-endian |
| 10-11 | Sensitivity Z | `int16`, big-endian |
| 12 | Alignment XX | `int8`, ÷ 100 |
| 13 | Alignment XY | `int8`, ÷ 100 |
| 14 | Alignment XZ | `int8`, ÷ 100 |
| 15 | Alignment YX | `int8`, ÷ 100 |
| 16 | Alignment YY | `int8`, ÷ 100 |
| 17 | Alignment YZ | `int8`, ÷ 100 |
| 18 | Alignment ZX | `int8`, ÷ 100 |
| 19 | Alignment ZY | `int8`, ÷ 100 |
| 20 | Alignment ZZ | `int8`, ÷ 100 |

### 3.1 The byte-order trap

Bias and sensitivity are **big-endian on the wire and in storage**, but the
`sc_data_u` struct the firmware manipulates them through is native-endian
(little-endian on both MSP430 and STM32). The firmware bridges this with
`ShimCalib_reverseBiasAndSensitivityByteOrder`, which byte-swaps all six 16-bit
fields in place.

Every `ShimCalib_setDefault*Calib` function calls it immediately before
`ShimCalib_singleSensorWrite`, so the values assigned in readable decimal in the
C source are stored byte-swapped. The alignment bytes are single bytes and are
never swapped.

The practical consequence for a host: **read bias and sensitivity as big-endian
signed 16-bit**, regardless of your own platform. Getting this wrong yields
sensitivities in the tens of thousands and calibrated output off by orders of
magnitude, rather than an obvious failure.

### 3.2 Scaling

- **Bias** is in raw ADC counts. Never scaled.
- **Alignment** is always divided by 100, giving a matrix whose entries are
  normally 0 or ±1.
- **Sensitivity** is in counts per physical unit and is divided by a
  per-sensor-type scale factor: **100 for gyroscopes**, **1 for accelerometers
  and magnetometers**. This mirrors `CALIBRATION_SCALE_FACTOR` in the Java
  driver, and matches the firmware seeding gyro sensitivity as
  `sensitivity * 100` (`ShimCalib_setDefaultLsm6dsvGyroCalib`).

### 3.3 Sentinel values

An all-`0xFF` or all-`0x00` 21-byte block means **no calibration stored**. Hosts
must treat either as "keep the default" rather than as literal parameters — an
all-zero block has zero sensitivity and would divide by zero.

The firmware applies the same rule in the other direction:
`ShimCalib_singleSensorToCalibDump` scans the configuration-byte block and only
promotes it into the dump if at least one byte differs from `0xFF`.

> **Up to Shimmer3 v1.01.009 and Shimmer3R v1.01.025 that scan checked the
> wrong bytes.** The loop ran `for (byte_cnt = data_len; byte_cnt > 0; byte_cnt--)`,
> so for a 21-byte block it looked at `configBytePtr[21]` down to
> `configBytePtr[1]`. It read one byte **past** the block, the first byte of the
> next block in §4.1's table, and never looked at byte **0**. Two things followed:
>
> - An erased block followed by a written one was taken as written, and its 21
>   bytes of `0xFF` replaced the default seed in the dump. From there they
>   reached InfoMem, the SD header and the calibration file, where hosts read
>   them as "no calibration" (above).
> - A block whose only non-`0xFF` byte is its first (bias X high byte), followed
>   by an erased block, was taken as absent.
>
> The scan now covers bytes 0 to 20 and nothing else.

## 4. Where calibration blocks live

### 4.1 Configuration bytes (InfoMem)

| Sensor role | Constant | Offset | Gen |
|---|---|---:|:--:|
| Low-noise accel | `NV_LN_ACCEL_CALIBRATION` | 34 | both |
| Gyroscope | `NV_GYRO_CALIBRATION` | 55 | both |
| Magnetometer | `NV_MAG_CALIBRATION` | 76 | both |
| Wide-range accel | `NV_WR_ACCEL_CALIBRATION` | 97 | both |
| Alt. accel (ADXL371 / MPU9x50-ICM20948) | `NV_ALT_ACCEL_CALIBRATION` | 133 | both |
| Alt. mag (LIS3MDL / MPU9x50-ICM20948) | `NV_ALT_MAG_CALIBRATION` | 154 | both |

The last two rows say **both** because the offsets, the struct fields and the
Bluetooth handlers are all unconditional: `gConfigBytes` declares
`altAccelCalib` and `altMagCalib` outside any generation guard
(`Configuration/shimmer_config.h:368-369`, matching the byte map at `:118-119`),
and `SET_ALT_ACCEL_CALIBRATION_COMMAND` / `SET_ALT_MAG_CALIBRATION_COMMAND`
write them on either platform (`Comms/shimmer_bt_uart.c:1521-1545`). On
Shimmer3 they hold the MPU9x50/ICM20948 accelerometer and magnetometer.

> **On Shimmer3 up to LogAndStream v1.01.009 those two blocks are write-only.**
> The write lands in InfoMem and in the SD header, and then
> `ShimBt_calibrationChangeCommon` hands the sensor id to
> `ShimCalib_configBytesToCalibDump`, which under `SHIMMER3` had cases for the
> analog accel, gyro, LSM303 accel and LSM303 mag and **none** for
> `SC_SENSOR_MPU9X50_ICM20948_ACCEL` (33) or `_MAG` (34). Nor did
> `ShimCalib_configBytes128To255ToCalibDumpBytes` cover them: its whole body was
> Shimmer3R-only. So no record for those ids entered the dump, and the matching
> `GET` reply, built by `ShimCalib_singleSensorRead`, which zero-fills its
> buffer, was **21 zero bytes** whatever had been written. On those versions,
> read the blocks back from the configuration bytes, not from the per-sensor
> command.
>
> Later Shimmer3 firmware (DEV-996) puts both blocks in the dump: the alt
> accel under `altAccelRange` and the alt mag under range 0, which are the
> ranges the `GET` asks for (`ShimBt_replySingleSensorCalibCmd`). That happens
> on a `SET_ALT_*_CALIBRATION`, on a Bluetooth InfoMem write of the second
> 128-byte page, and at boot, so the `GET` answers the block written. The other
> direction is unchanged on Shimmer3: a record written into the dump with
> `SET_CALIB_DUMP` does not reach InfoMem or the SD header for these two (§8.2).
> On Shimmer3R both directions work.

Each occupies 21 bytes. The first four are contiguous from 34 to 117; the two
alt blocks live in the second 128-byte configuration page, which is why
the firmware splits the sync into
`ShimCalib_configBytes0To127ToCalibDumpBytes` and
`ShimCalib_configBytes128To255ToCalibDumpBytes`. A Bluetooth InfoMem write
uses neither: `ShimCalib_configBytesWriteToCalibDump` copies each block the
chunk covers, wherever the chunk starts (DEV-1562). See
[SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §7.

### 4.2 SD-card data-file header

| Sensor role | Constant | Offset | Timestamp constant | Offset |
|---|---|---:|---|---:|
| Wide-range accel | `SDH_WR_ACCEL_CALIBRATION` | 76 | `SDH_WR_ACCEL_CALIB_TS` | 182 |
| Gyroscope | `SDH_GYRO_CALIBRATION` | 97 | `SDH_GYRO_CALIB_TS` | 190 |
| Magnetometer | `SDH_MAG_CALIBRATION` | 118 | `SDH_MAG_CALIB_TS` | 198 |
| Low-noise accel | `SDH_LN_ACCEL_CALIBRATION` | 139 | `SDH_LN_ACCEL_CALIB_TS` | 206 |
| Temp/pressure | `SDH_TEMP_PRES_CALIBRATION` | 160 | — | — |
| Alt. accel | `SDH_ALT_ACCEL_CALIBRATION` | 256 | `SDH_ALT_ACCEL_CALIB_TS` | 277 |
| Alt. mag | `SDH_ALT_MAG_CALIBRATION` | 285 | `SDH_ALT_MAG_CALIB_TS` | 306 |

> **The SD-header order is not the InfoMem order.** InfoMem runs
> LN-accel, gyro, mag, WR-accel; the SD header runs WR-accel, gyro, mag,
> LN-accel. A host that assumes the two layouts are parallel will swap the
> low-noise and wide-range accelerometer calibrations. The full mapping is
> enumerated in [SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md).

Unlike the configuration bytes, the SD header also carries an 8-byte
calibration timestamp per sensor, copied from the dump record.

### 4.3 The SD-card calibration file

`ShimCalib_ram2File` writes the whole RAM blob to:

```
/Calibration/calib_<last 4 characters of the Bluetooth MAC address>
```

The directory is tried as `/Calibration` first and `/calibration` second, and is
created as `/Calibration` if neither exists. The MAC suffix comes from
`ShimBt_macIdStrPtrGet() + 8` — the last four characters of the MAC string, not
the whole address — so one card can hold calibration for several devices, and
two devices whose MACs share their last four hex digits will collide.

The file is written in 128-byte chunks and is `length + 2` bytes long: a
byte-for-byte image of the blob, with no additional framing.

`ShimCalib_file2Ram` reads it back and returns 1 (failure) if neither directory
exists or the file is absent, leaving the RAM blob as the firmware defaults. It
reads at most the 1024 bytes of calibration RAM (`SHIMMER_CALIB_RAM_MAX`). From a
longer file it keeps the dump the file's length field declares, as long as that
dump fits the RAM; anything after the dump is ignored.

If a read fails partway, the file is shorter than the dump its own length field
declares, that field declares a dump larger than the 1024-byte RAM or fewer than
the 8 bytes of its own version header (the field is checked as the file has it,
before it is clamped to the RAM), or (on Shimmer3R, which takes the file's size
from `f_stat`) `f_stat` fails, the RAM is rebuilt as at boot
(`ShimCalib_initFromFlashOrDefaults` + `ShimCalib_initFromConfigBytesAll`, §8.5)
instead of being left as read, and the function still returns 0. That matters because both
callers answer a non-zero return by writing the RAM back to the card, which here
would replace a file that may read cleanly next time.

## 5. Pressure sensor coefficient blocks

Pressure sensors are not part of the kinematic model. Their factory trim
coefficients are read out of the part and passed to the host verbatim, for the
host to feed into that part's published compensation formula.

The current command is `GET_PRESSURE_CALIBRATION_COEFFICIENTS_COMMAND`, whose
reply is:

```
PRESSURE_CALIBRATION_COEFFICIENTS_RESPONSE  [len]  [sensorId]  [coefficients...]
```

where `len` is `1 + coefficientByteCount` — it counts the sensor-ID byte.

| `sensorId` | Part | Coefficient bytes |
|---:|---|---:|
| 0 | `PRESSURE_SENSOR_BMP180` | 22 |
| 1 | `PRESSURE_SENSOR_BMP280` | 24 |
| 2 | `PRESSURE_SENSOR_BMP390` | 21 |
| 3 | `PRESSURE_SENSOR_BMP581` | **0** |

"Verbatim" here means **one burst read of the part's calibration registers, in
register order, with no byte swapping and no unpacking into named values.** So
a coefficient wider than a byte arrives in the part's own byte order. The same
bytes go into the SD file header (offsets 160-181, and 222-223 for the BMP280;
[SD card format](SHIMMER3_SD_CARD_FORMAT.md) §3.4) and into the legacy part-specific
replies below. All come from `get_bmp_calib_data_bytes()`.

| Part | Read from | Order of the block | Multi-byte coefficients |
|---|---|---|---|
| BMP180 | `0xAA` (`AC1` MSB), 22 bytes | `AC1`, `AC2`, `AC3`, `AC4`, `AC5`, `AC6`, `B1`, `B2`, `MB`, `MC`, `MD` | 16-bit, **MSB first** (big-endian). `AC4`-`AC6` are unsigned, the rest signed |
| BMP280 | `0x88` (`dig_T1` LSB), 24 bytes | `dig_T1`, `dig_T2`, `dig_T3`, `dig_P1` … `dig_P9` | 16-bit, **LSB first** (little-endian). `dig_T1` and `dig_P1` are unsigned, the rest signed |
| BMP390 | `0x31` (`NVM_PAR_T1` LSB), 21 bytes | `NVM_PAR_T1` … `NVM_PAR_P11`, as the datasheet's register map lists them | Mixed widths (8 and 16 bits) and signedness, per the datasheet. Multi-byte ones **LSB first** |

The Shimmer3 driver reads these in `BMPX80_getCalibCoeff()`
(`shimmer3-firmware` `LogAndStream_Shimmer3/Shimmer_Driver/BMPX80/bmpX80.c`), the Shimmer3R driver in
`Shimmer_Driver/BMP3/hal_bmp3.c` from `BMP3_REG_CALIB_DATA`. Widths, signs and
the scaling from register values to the compensation formula's parameters are
Bosch's, in each part's datasheet.

> **The BMP581 deliberately returns zero coefficients.** It outputs
> pre-compensated data, so there is nothing for the host to apply. The firmware
> still answers with the sensor-ID byte rather than a NACK, precisely so a host
> can positively identify the fitted part — a NACK would be ambiguous with older
> firmware that does not implement the command at all.

> **These coefficients are not stored in the calibration dump.**
> `ShimCalib_findLength` does return 22 for `SC_SENSOR_BMP180_PRESSURE` (id 36)
> under `SHIMMER3` (`Calibration/shimmer_calibration.h:106`, `:153`), so a host
> can write a record under that id and read it back, but nothing in the firmware
> fills it, reads it or copies it anywhere — those two lines are its only
> mentions in the tree, and the matching InfoMem slot was reserved and then
> commented out (`Configuration/shimmer_config.h:136`). Always fetch the
> coefficients from the part.

How to apply each part's coefficients — the register widths and signedness, the
BMP180 oversampling shift, the BMP280 temperature shift, and the BMP581's
pre-compensated scaling — is in
[SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §7.4.

Two legacy part-specific commands remain for backward compatibility:

| Command | Behaviour |
|---|---|
| `GET_BMP180_CALIBRATION_COEFFICIENTS_COMMAND` | Shimmer3 only. Returns the 22 coefficient bytes if a BMP180 is fitted, otherwise 22 bytes of `0x01` filler. **NACKed on Shimmer3R.** |
| `GET_BMP280_CALIBRATION_COEFFICIENTS_COMMAND` | Shimmer3 only. Returns the 24 coefficient bytes if a BMP280 is fitted, otherwise 24 bytes of `0x01` filler. **NACKed on Shimmer3R.** |

Both legacy commands answer with filler rather than an error when the wrong part
is fitted, which is indistinguishable from real data. New host code should use
the generic command and read the sensor ID.

## 6. Default seed values

When no calibration is stored, the firmware seeds a default set for every
sensor and every range it knows about. `ShimCalib_defaultAll` runs from
`ShimCalib_init`. On Shimmer3R it also runs after the flash copy is loaded, and
then adds only the records the copy lacks (§8.5).

That fixes the size of a factory-fresh blob, which is worth knowing because it
is what a host sees on a device that has never been calibrated:

| | Records | Length field | Blob on the wire |
|---|---:|---:|---:|
| Shimmer3 | 17 — analog accel x1, gyro x4, LSM303 accel x4, LSM303 mag x8 | 569 | **571 B** |
| Shimmer3R | 20 — LSM6DSV accel x4, gyro x6, LIS2DW12 x4, ADXL371 x1, LIS3MDL x4, LIS2MDL x1 | 668 | **670 B** |

Each record is 33 bytes (12-byte header + 21-byte payload), the header is 10
bytes, and `ShimCalib_init` starts the length field at 8 — so the field is
`8 + 33n` and the blob is two bytes longer (§2.1). The range counts come from
the seed loops' own bounds, and the two generations state them differently:
Shimmer3's loops run against the `SC_SENSOR_RANGE_MAX_*` constants
(`Calibration/shimmer_calibration.h:124-152`, all four inside
`#if defined(SHIMMER3)`), while Shimmer3R's are bare literals in the loop
headers (`Calibration/shimmer_calibration.c:654`, `:699`, `:785`, `:860`).
The 175-byte fixture in `Extras/shimmer_calib_v2.0.4/calib_36ad` is the same
arithmetic on five records: 8 + 33x5 = 173, plus 2.

Values below are shown **as written in the C source** — that is, before
`ShimCalib_reverseBiasAndSensitivityByteOrder` byte-swaps bias and sensitivity
for storage. Alignment is shown after the ÷100 scaling, as the matrix a host
actually applies.

### 6.1 Shimmer3

| Sensor | ID | Range code | Bias | Sensitivity |
|---|---:|---|---:|---:|
| Analog (Kionix) accel | 2 | 0 | 2047 | 83 |
| MPU9x50 / ICM20948 gyro | 30 | 0 (±250 dps) | 0 | 13100 |
| | | 1 (±500 dps) | 0 | 6550 |
| | | 2 (±1000 dps) | 0 | 3280 |
| | | 3 (±2000 dps) | 0 | 1640 |
| LSM303 wide-range accel, LSM303DLHC board | 31 | 0 (±2 g) | 0 | 1631 |
| | | 1 (±4 g) | 0 | 815 |
| | | 2 (±8 g) | 0 | 408 |
| | | 3 (±16 g) | 0 | 135 |
| LSM303 wide-range accel, any other board (LSM303AH) | 31 | 0 (±2 g) | 0 | 1671 |
| | | 1 (±16 g) | 0 | 209 |
| | | 2 (±4 g) | 0 | 836 |
| | | 3 (±8 g) | 0 | 418 |
| LSM303 mag | 32 | 0 (LSM303AH, ±49.152 Ga) | 0 | 667 / 667 / 667 |
| | | 1 (±1.3 Ga) | 0 | 1100 / 1100 / 980 |
| | | 2 (±1.9 Ga) | 0 | 855 / 855 / 760 |
| | | 3 (±2.5 Ga) | 0 | 670 / 670 / 600 |
| | | 4 (±4.0 Ga) | 0 | 450 / 450 / 400 |
| | | 5 (±4.7 Ga) | 0 | 400 / 400 / 355 |
| | | 6 (±5.6 Ga) | 0 | 330 / 330 / 295 |
| | | 7 (±8.1 Ga) | 0 | 230 / 230 / 205 |

Where three sensitivity values are given they are X / Y / Z. Note that the
LSM303DLHC's ±16 g accelerometer default of 135 does not follow the halving
pattern of the lower ranges.

> **The wide-range accel's range codes are different full scales on the two
> parts.** The firmware writes `wrAccelRange` into the part's own full-scale
> field as it is. The LSM303DLHC's (`CTRL_REG4_A` `FS[1:0]`) runs ±2, 4, 8, 16 g;
> the LSM303AH's (`CTRL1_A` `FS[1:0]`, datasheet §8.3) runs ±2, **16**, 4, 8 g.
> The firmware's own ICM-20948 path, which stands in for a missing LSM303AH,
> maps the codes the same way (`i2c.c` in the Shimmer3 firmware), and so does
> every host API: Java's `SensorLSM303AH.ListofLSM303AccelRangeConfigValues` is
> `{0, 2, 3, 1}` for ±2, 4, 8, 16 g. The `SC_SENSOR_RANGE_LSM303AH_ACCEL_*`
> constants name the LSM303AH's codes.
>
> The seed follows the part `detectI2cSlaves()` found at boot: the LSM303DLHC's
> records on an LSM303DLHC board, the LSM303AH's on any other, which is the same
> test that forces `magRange = 0`. The LSM303AH's sensitivities are 0.061 /
> 0.122 / 0.244 / 0.488 mg/digit at ±2 / 4 / 8 / 16 g (datasheet DocID027766
> Rev 6, §2.1 Table 3, `LA_So`, typical values), so 1671 / 836 / 418 / 209 LSB
> per m/s², as the Java driver has them. An ICM-20948 standing in for the
> LSM303AH is set to the same full scale per code, and its sensitivities
> (16384 / 8192 / 4096 / 2048 LSB/g) are within 0.1 % of those.
>
> **Up to v1.01.009 every board got the LSM303DLHC's records.** On an LSM303AH
> board, with the range codes in a different order, an uncalibrated
> wide-range accelerometer therefore read 2.4 % high at ±2 g, about a quarter of
> the true value at ±16 g (815 where 209 is right), about twice it at ±4 g (408
> for 836), and about three times it at ±8 g (135 for 418). X and Y were also
> swapped (below). The host APIs take a device's block whatever its
> timestamp, and fall back to their own defaults only for an all-`0x00` or
> all-`0xFF` block (§3.3), so they showed those values.
>
> **A unit updated from v1.01.009 or earlier keeps the old records.** Unlike
> the mag's (below), nothing repairs them. They are in InfoMem, for the range in
> use, and in the SD card's calibration file, for every range, and the firmware
> reads both back at every boot and undock (§8). So the new seed reaches only a
> fresh dump: a unit that never stored one, or one whose calibration is reset.
> `RESET_CALIBRATION_VALUE_COMMAND` does that, but it discards every sensor's
> calibration, factory calibration included
> ([BT protocol](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) §7.6). Writing the
> wide-range accel's block with `SET_WR_ACCEL_CALIBRATION_COMMAND`, or a whole
> dump with `SET_CALIB_DUMP_COMMAND`, touches only what it writes. Docked, the firmware builds its
> dump from the seed and InfoMem without reading the card, so the ranges not in
> use show the new seed there even on an updated unit.
>
> **So an updated unit's dump depends on how it last booted.** After a docked
> boot it holds the new seed for the ranges not in use and InfoMem's old block
> for the one in use; after an undocked boot, the card's old records for all
> four. Docking does not rebuild the dump, so a unit that booted undocked and
> was then docked still shows the card's. A host that reads the dump in one
> state and the unit's data in the other can see the wide-range accel's
> defaults change. `fleet.wr_accel_seeds` resets the unit through its slot
> first, so that what it reads is the seed.

> **Mag range 0 is the LSM303AH; 1 to 7 are the LSM303DLHC's gain codes.**
> `ShimConfig_checkAndCorrectConfig` forces `magRange = 0` on every Shimmer3
> whose wide-range accelerometer is **not** an LSM303DLHC, i.e. on every
> LSM303AH board (`Configuration/shimmer_config.c`). Range 0's default is the
> LSM303AH's own: 1.5 mgauss/LSB on every axis (LSM303AH datasheet DocID027766
> Rev 6, §2.1 Table 3, `M_So`, a typical value), so 667 LSB/gauss, with the
> LSM303AH's alignment below. The `magRange` clamp is cross-referenced in
> [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §10.3.
>
> **Up to v1.01.009 the seed was off by one (DEV-985, DEV-995).** The loop ran
> 0-6 against gain codes 1-7: range 0 fell into the final `else` and got
> ±8.1 Ga's 230 / 230 / 205 and the LSM303DLHC's alignment, and range 7 got no
> record. So an uncalibrated LSM303AH board read about 2.9 times high on X and
> Y and 3.25 times on Z, with X and Y swapped, and
> `GET_MAG_CALIBRATION` at ±8.1 Ga read 21 zeros. That record does not go away
> with a firmware update on its own: it reaches InfoMem and the SD card's
> calibration file, and the firmware reads both back at every boot and undock.
> So whenever a dump is rebuilt from either, `ShimCalib_repairLsm303MagDefaults`
> gives any missing range its default, and replaces a range-0 record whose 21
> bytes are exactly the old one (range 7's values). Any other record is left as
> it is, so a real calibration, or a host's own block, stays.
>
> The record's timestamp is not part of that test. `SET_INFOMEM` and
> `SET_MAG_CALIBRATION` stamp the clock on the record they copy from InfoMem,
> whatever it holds, so a unit configured over Bluetooth on older firmware
> holds the old default under a real timestamp, in its dump and in its card's
> file. No calibration produces those 21 bytes: zero offsets, 230 / 230 / 205
> and the LSM303DLHC's alignment, at a range only the LSM303AH uses. The
> replacement carries a default's zero timestamp.
>
> When the repair changes a dump read from the card, the file is rewritten. A
> default that does not fit a full dump (§2.4) is not added, and is no change,
> so the file is not rewritten for it at every boot.
>
> A host can bring the old record back too, by writing with
> `SET_CALIB_DUMP_COMMAND` a dump it saved from older firmware. So when such a
> write completes, the old range-0 record is replaced the same way before the
> dump reaches InfoMem, the SD header and the card. Ranges the host's dump
> leaves out stay out until the next boot or undock adds them.

Alignment matrices, Shimmer3:

| Sensor | Matrix (row-major) |
|---|---|
| Analog accel, gyro | `[0, -1, 0, -1, 0, 0, 0, 0, -1]` |
| LSM303 accel on an LSM303DLHC board; LSM303 mag ranges 1-7 (LSM303DLHC) | `[-1, 0, 0, 0, 1, 0, 0, 0, -1]` |
| LSM303 accel on any other board; LSM303 mag range 0 (LSM303AH) | `[0, -1, 0, 1, 0, 0, 0, 0, -1]` |

> **The LSM303AH's X and Y are the LSM303DLHC's swapped and negated.** Its
> matrix is therefore a mirror image of the LSM303DLHC's (determinant −1,
> against +1), not a turn of it, and was measured, not inferred. On two
> LSM303AH boards standing in a Base6, the wide-range accelerometer's gravity
> matched the low-noise accelerometer's through this matrix (cosine 0.97 and
> 0.98) and not through the LSM303DLHC's (0.12 and 0.20). Standing alone
> pins only one axis, so one of the boards was also tilted fore and aft and
> left and right: of the 48 ways to permute and sign the three axes, only this
> matrix fitted all three orientations (cosine 0.97, 0.95, 0.98). Its
> rotation-only twin, with the sign of the second row flipped, fell to 0.56 on
> the left-right tilt. The LSM303AH's accelerometer and magnetometer share one
> frame (datasheet Figure 2), so the measurement holds for the magnetometer,
> and the firmware takes both seeds from one place
> (`ShimCalib_lsm303Align`). It is also the Java driver's
> `SensorLSM303AH.DefaultAlignmentLSM303AH`. Applied as §7 applies it, the
> LSM303DLHC's matrix on an LSM303AH board swaps X and Y.
>
> On a board where an ICM-20948 stands in for the LSM303AH, the firmware negates
> the ICM-20948's Y axis "to match LSM303 chip placement" before packing it.
> Whether that lands in the LSM303AH's frame has not been measured; the seed
> assumes it does.

### 6.2 Shimmer3R

| Sensor | ID | Range code | Bias | Sensitivity (stored) |
|---|---:|---|---:|---:|
| LSM6DSV low-noise accel | 37 | 0 (±2 g) | 0 | 1672 |
| | | 1 (±4 g) | 0 | 836 |
| | | 2 (±8 g) | 0 | 418 |
| | | 3 (±16 g) | 0 | 209 |
| LSM6DSV gyro | 38 | 0 (±125 dps) | 0 | 22900 |
| | | 1 (±250 dps) | 0 | 11400 |
| | | 2 (±500 dps) | 0 | 5700 |
| | | 3 (±1000 dps) | 0 | 2900 |
| | | 4 (±2000 dps) | 0 | 1400 |
| | | 5 (±4000 dps) | 0 | 700 |
| LIS2DW12 wide-range accel | 39 | 0 (±2 g) | 0 | 1671 |
| | | 1 (±4 g) | 0 | 836 |
| | | 2 (±8 g) | 0 | 418 |
| | | 3 (±16 g) | 0 | 209 |
| ADXL371 alt. accel | 40 | 0 | 10 | 1 |
| LIS3MDL alt. mag | 41 | 0 (±4 Ga) | 0 | 6842 |
| | | 1 (±8 Ga) | 0 | 3421 |
| | | 2 (±12 Ga) | 0 | 2281 |
| | | 3 (±16 Ga) | 0 | 1711 |
| LIS2MDL mag | 42 | 0 | 0 | 667 |

> **The gyro sensitivities above are the stored values, already multiplied by
> 100.** The source assigns 229 / 114 / 57 / 29 / 14 / 7 and then applies
> `sensitivity = sensitivity * 100`. A host must divide by 100 again (§3.2) to
> recover counts per dps. The base values are integers, so ±125 dps resolves to
> 229 rather than the 228.6 the part's nominal 4.375 mdps/LSB would give — the
> default carries roughly 0.2 % of scale error by construction and is only a
> placeholder until a real calibration is written.

> **Range codes in the blob are configuration codes, not chip register
> values.** The LSM6DSV numbers its ±4000 dps full scale `0x0C`
> (`Shimmer_Driver/LSM6DSV/lsm6dsv-pid/lsm6dsv_reg.h:3822-3829`), but the
> configuration byte and the calibration record both use **5**; the driver call
> site does the remap (`shimmer3r-firmware` `Core/Src/spi.c:907-911`, commented
> "Shimmer config maps 0x05 to the chip's 0x0C"). A host that keys calibration
> records on the chip value finds nothing at ±4000 dps.
>
> The configuration codes have names: `GYRO_RANGE_CFG_125DPS` to
> `GYRO_RANGE_CFG_4000DPS` (0-5) in `Configuration/shimmer_config.h`, used by
> the seed loop and by `ShimConfig_gyroRangeSet`. Use those, never the chip's
> `LSM6DSV_*dps` enum, for a configuration or calibration range.
> `Test/host/test_calibration.c` checks the seed at every code, and that the
> chip's `0x0C` keys no record.
>
> Until DEV-999 the seed loop compared against the chip's enum. Its explicit
> comparisons stopped at `LSM6DSV_2000dps`, and configuration code 5 was caught
> by a bare `else` carrying the comment `//(sc1Ptr->range == LSM6DSV_4000dps)`
> (`Calibration/shimmer_calibration.c:718-725`). The stored value was right, but
> the comment was a trap: written as a condition it would never be true,
> because the loop runs over configuration codes 0-5 while `LSM6DSV_4000dps` is
> the chip's `0x0C`. The earlier comparisons worked only because the two
> numberings agree below 4000 dps.

> **The ADXL371 default is a placeholder.** Bias 10 and sensitivity 1 are
> commented in the source as "+1 g" and "100 mg/LSB which equates to
> 1.0197 LSB/m/s^2". A sensitivity of 1 count per unit will not produce sane
> physical values; this part needs a real calibration before its data is usable.

Alignment matrices, Shimmer3R:

| Sensor | Matrix (row-major) |
|---|---|
| LSM6DSV accel, LSM6DSV gyro | `[-1, 0, 0, 0, 1, 0, 0, 0, -1]` |
| LIS2DW12 accel | `[0, -1, 0, -1, 0, 0, 0, 0, -1]` |
| ADXL371 accel | `[0, 1, 0, 1, 0, 0, 0, 0, -1]` |
| LIS2MDL mag | `[-1, 0, 0, 0, -1, 0, 0, 0, -1]` |
| LIS3MDL mag | `[1, 0, 0, 0, -1, 0, 0, 0, -1]` |

All five differ. The alignment matrix is what reconciles each part's own axis
convention with the Shimmer body frame, so these are not interchangeable.

## 7. Calibration math

Raw counts are converted to physical units with the standard three-parameter
model (Ferraris, Grimaldi and Parvis, 1995):

```
C = inv(R) * inv(K) * (U - B)
```

| Term | Meaning |
|---|---|
| `U` | Raw sample, 3-vector of ADC counts |
| `B` | Bias vector, raw counts (§3, bytes 0-5) |
| `K` | Diagonal sensitivity matrix, `diag(sens_x, sens_y, sens_z)` after the §3.2 scale division |
| `R` | Alignment matrix, the nine `int8` values ÷ 100, row-major |
| `C` | Calibrated 3-vector in physical units |

Because `R` and `K` change only when calibration or range changes, both host
SDKs precompute `M = inv(R) * inv(K)` once and evaluate `C = M * (U - B)` per
sample.

Units by sensor type:

| Sensor | Calibrated unit |
|---|---|
| Accelerometer | m/s^2 |
| Gyroscope | deg/s |
| Magnetometer | counts ÷ sensitivity (see the note in *Still unverified*) |

> **This model applies to the kinematic sensors and nothing else.** It is
> tempting to read `C = inv(R) * inv(K) * (U - B)` as *the* Shimmer conversion,
> but no other channel has an `R`, a `K` or a `B` to fetch. Battery voltage, the
> ADC channels, PPG, GSR, the bridge amplifier, the ExG channels and pressure
> each have their own fixed formula, listed in
> [SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §7 with
> the family-by-family summary in §7.8 of that document.

### 7.1 Degenerate matrices

A singular alignment matrix, or a sensitivity axis of zero, makes the inverse
undefined. Both host SDKs substitute the identity for the offending inverse
rather than throwing, so calibration degrades to a pass-through instead of
producing `NaN` or crashing the stream. Hosts implementing this from scratch
should do the same: an all-zero 21-byte block is a realistic input (§3.3).

## 8. Persistence and precedence

Four copies exist and only some directions are automatic. The rules:

### 8.1 Configuration bytes to calibration dump

`ShimCalib_configBytesToCalibDump(id, setCalibTsZero)` reads the 21-byte block
out of the configuration bytes and writes it into the dump as a record tagged
with the **currently configured range** for that sensor. Two wrappers drive it:

| Function | When | Timestamp |
|---|---|---|
| `ShimCalib_initFromConfigBytesAll` | Boot | Zeroed |
| `ShimCalib_updateFromConfigBytesAll` | After a configuration change | `RTC_getRwcTime()` |

A write to InfoMem copies only the blocks it touches, through
`ShimCalib_configBytesWriteToCalibDump`, with `RTC_getRwcTime()`. Bluetooth's
`SET_INFOMEM` does this, and so does the dock's SET of `UART_PROP_INFOMEM`
(DEV-1879). Before DEV-1879 a dock write reached the configuration bytes only.
An undock with no calibration file on the card then wrote the old calibration to
a new one.

Only blocks that pass the "not all `0xFF`" test are promoted (§3.3).

Both wrappers cover all six blocks in §4.1: the first four from the first
128-byte page, the alt accel and alt mag from the second. On Shimmer3 the alt
pair is covered only after LogAndStream v1.01.009 (DEV-996).

Because the record is tagged with the *current* range, this direction cannot
populate sets for ranges that are not selected. Those come from a
`SET_CALIB_DUMP`, the card's file, the Shimmer3R's flash copy (§8.5) or the
firmware defaults.

> **On Shimmer3R the gyro's range and its block can arrive in different
> writes.** The range's low two bits are in byte 8, the block is at 55-75, and
> the range's high bit is in byte 130, past the end of a 128-byte write
> ([configuration](SHIMMER3_CONFIGURATION_INFOMEM.md) §4.1). So when a host
> moves the gyro to or from ±2000 or ±4000 dps, the block arrives while the
> range still reads as another one. The firmware files it there and keeps the
> record it replaced. If the high bit then changes the range, that record goes
> back and the block is filed under the new range. Firmware before DEV-1879 left
> the block under the wrong range, and Bluetooth then copied the new range's old
> record over it in the configuration bytes.
>
> Moving from ±2000 or ±4000 dps to ±500 or ±1000 dps leaves an extra gyro
> record in the dump, for range 6 or 7. The range reads as that for a moment
> between the two writes, and the gyro has no such range. The record holds zeros
> and hosts can ignore it. Firmware before DEV-1879 left one after a Bluetooth
> write as well, with the new calibration in it.

### 8.2 Calibration dump to configuration bytes and SD header

`ShimCalib_calibDumpToConfigBytesAndSdHeaderAll(writeToFlash)` walks every
sensor, looks up the record matching (sensor, current range), and copies its
payload into both the configuration bytes and the SD header, plus the 8-byte
timestamp into the SD header only. With `writeToFlash = 1` it also calls
`InfoMem_write` per sensor, making the change persistent.

On Shimmer3 "every sensor" is the four base sensors; the alt accel and alt mag
are not copied back. They have no default seed (§6.1), so a missing record
would zero their InfoMem blocks, and each copy rewrites a whole InfoMem segment.

> **A missing record silently zeroes the target.** `ShimCalib_singleSensorRead`
> memsets the caller's payload buffer before scanning, and returns 1 without
> restoring anything if no record matches. The caller here ignores that return
> value and copies the zeroed buffer onward. Selecting a range for which the
> dump holds no record therefore writes an all-zero calibration block into
> InfoMem and the SD header — which hosts correctly read as "no calibration"
> (§3.3), but which has also overwritten whatever was previously stored there.
> Whether that is a defect or a deliberate invalidation of a block that belonged
> to the previous range is arguable; the effect on InfoMem is the same either
> way, and a host should not expect a range change to preserve the old block.
>
> The 8-byte timestamp is zeroed too, so the SD header gets the all-zero
> timestamp that marks a default calibration (§3.3). Earlier firmware left it
> unset and copied whatever the stack held.

**A record's own length is never trusted past its slot.** The dump comes from a
host or the SD card, so `ShimCalib_singleSensorRead` copies at most the length
its caller asked for (21 bytes for the IMU blocks), whatever length byte the
record carries. It also walks only the dump itself, whose end is its declared
length plus the 2 bytes of the length field: never past the 1024-byte RAM, and
often well before it. A record whose header does not fit inside the dump is not
matched. A record whose payload runs past the dump's end is read only up to that
end; the rest of the slot reads as zero. The bytes after the dump are not part
of it. They may be the rest of an earlier, longer dump, or of a file longer than
its own length field.

`ShimCalib_singleSensorWrite` bounds its copy the same way when it updates an
existing record. It copies at most the caller's payload (`data_len`, capped at
the 22-byte `data.raw`) and stops at the dump's end, so a record longer than
either keeps its remaining bytes. It matches a record only if the header and at
least one payload byte lie inside the dump. That is one byte stricter than the
read, which also matches a record that ends exactly at the end of its header.
With no match, it appends a new record, but only if the whole record fits in the
RAM.

`Test/host/test_calibration.c` checks these bounds, and the
`ShimCalib_ramRead`/`ShimCalib_ramWrite` limits in §2.4, on both platforms. That
includes a dump whose declared end cuts a record short of the RAM end.

A sensor ID with no slot of its own is handled differently on each platform. On
Shimmer3 it falls through to the analog accelerometer's slot. On Shimmer3R it is
ignored and nothing is copied. Every caller in the firmware passes one of the
listed sensors, so neither path is reached today.

### 8.3 Precedence

1. **A completed `SET_CALIB_DUMP` wins over everything.** It replaces the RAM
   blob wholesale and immediately pushes to configuration bytes, InfoMem and the
   SD header.
2. **The configuration bytes are the persistent authority across a power
   cycle, for the ranges in use.** At boot `ShimCalib_initFromConfigBytesAll`
   puts their blocks in the RAM blob. Every other range comes from the
   Shimmer3R's flash copy (§8.5). A Shimmer3 has no such copy, so there a range
   not in use goes back to its default at reset, until the card's file is read.
3. **The SD file is a snapshot, not a live copy.** It is read only by an
   explicit `ShimCalib_file2Ram` and written only by an explicit
   `ShimCalib_ram2File`; it does not track changes made over Bluetooth on its
   own.
4. **The SD header is write-only from the firmware's point of view** — a record
   of what was in force when the file was created. Nothing ever reads
   calibration back out of it.

### 8.4 Docked deferral and undock

Writing the calibration file requires the SD card, which is not available to the
firmware while the device is docked and the card is presented to the host. The
Bluetooth layer defers the write in that case — see `ShimBt_updateCalibDumpFile`
and [SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md)
§7.6. A `SET_CALIB_DUMP` accepted while docked still updates RAM, configuration
bytes and InfoMem immediately; only the SD file lags.

**The flag, and what a host sees.** The deferral is
`ShimConfig_setRamCalibFlag(1)`. At undock, `LogAndStream_syncConfigAndCalibOnSd`
checks the flag:

- **Set:** it writes the RAM image over the card's file and clears the flag.
  InfoMem is not rebuilt from the file; it took the calibration when Bluetooth
  wrote it.
- **Clear:** it loads the file into RAM and rebuilds InfoMem from it. If the
  card has no file, it creates one from the RAM image.

**A calibration written from the dock does not set the flag** (DEV-1879). The
SET of `UART_PROP_INFOMEM` puts it in the RAM image, so a file the undock creates
holds it. But the host on the dock has the card too, and may have written the
file itself. With the flag set, undocking would replace that file. So a host that
writes InfoMem from the dock to a unit whose card already has a calibration file
has to update the file as well, or undocking loads the old one over the new
calibration.

So while the unit is docked, a host that has the card reads a file that
undocking is about to overwrite. The dock's `UART_PROP_CALIB_DUMP` (DEV-1826,
[SHIMMER3_DOCK_PROTOCOL.md](SHIMMER3_DOCK_PROTOCOL.md) §4.5) lets the host
handle that:

- it reports the flag;
- it reads the RAM image, with a count of changes to it;
- it clears the flag once the host has written the file.

**Not on USB-C.** The deferral tests `docked`, which is the dock-detect pin
that a dock or a Base6 or Base15 slot drives. A Shimmer3R on a USB-C cable, in
neither, is not docked by that test, though the PC has its card. A calibration written over Bluetooth then
goes straight to the card's file, through the unit's own mount of the card,
and the flag stays clear (DEV-1829). A Shimmer3R on USB-C showed this on the
bench on 21 Dec 2026.

### 8.5 Start-up, and the Shimmer3R's flash copy

A Shimmer3R's flash holds the RAM image straight after the configuration bytes
([configuration](SHIMMER3_CONFIGURATION_INFOMEM.md) §1.3), and every InfoMem
write programs both. A Shimmer3 stores the configuration bytes only.

`ShimConfig_loadSensorConfigAndCalib` fills the RAM image in this order. Each
step has the last word over the one before:

1. **The firmware's defaults**, for every sensor and range.
2. **The flash copy**, on Shimmer3R, if it is valid (below).
3. **The configuration bytes**, for the ranges in use.
4. **The card's calibration file**, if the unit is not docked and the card has
   one. If it has none, the file is created from the RAM image.

The first two run before the configuration is read, because start-up can write
InfoMem back while it reads or corrects the configuration, and on Shimmer3R that
write would replace the flash copy.

**Firmware before DEV-1879 never read the flash copy.** A Shimmer3R whose card
had no calibration file lost the calibration of every range not in use at each
restart, and the next undock wrote the defaults to the card in its place.

> **An update to newer firmware can't bring back what older firmware has already
> overwritten.** Start-up ends by writing the configuration's calibration blocks
> to InfoMem, so at such a restart the defaults went over the flash copy as well.
> The result is a valid copy that can't be told from a real one. The first start
> after the update finds a full copy only if the RAM image was full when the
> older firmware last wrote InfoMem: its last start read a card file, or a host
> has written the calibrations since.

**A flash copy is valid if both of these hold.** Otherwise it is not used, and
the unit starts from the defaults and the configuration bytes:

| Check | What it refuses |
|---|---|
| Its last 16 bytes are not all `0xFF` | Blank flash, and a write that power loss cut short: the pages are erased, then programmed in ascending order |
| Its length field is 8 to 1022 | A damaged header, and a copy that is all zeros. It is the rule for the card's file and for `SET_CALIB_DUMP` |

**A copy from older firmware is valid.** The version in its header is not
compared, because a record means the same whichever firmware wrote it. The header
then gets the running firmware's version, and a sensor or range the copy has no
record for gets its default. A default an older firmware stored stays as it was,
as it does in the card's file.

**A record of all zeros gets its default too**, for the sensors the firmware
seeds. Its sensitivity is zero, so it calibrates nothing. Firmware before DEV-1879
stored one for each range in use when it first started on blank flash, and it
stayed in the copy at any range the host's configuration then moved a sensor off.
At a range in use the configuration bytes still have the last word, zeros
included: a block of zeros there puts the zeros back, as on earlier firmware.

**When the copy and the configuration bytes disagree about a range in use, the
configuration bytes win.** They can be the newer of the two: a calibration set
over Bluetooth is written there first, and firmware before DEV-1879 put a dock
write only there. There are two exceptions, on Shimmer3R, where the record is
kept:

- the block equals the record, so the record keeps its timestamp;
- the block equals the record of another range of the same sensor. A range
  changed on its own, by a Bluetooth range command or an edited `sdlog.cfg`,
  leaves the old range's block in the configuration bytes.

`Test/host/test_calib_persist.c` runs these rules on both platforms: start-up,
the dock's InfoMem write and the undock, comparing every record.

## 9. Host SDK mapping

| Concept | Java (`Shimmer-Java-Android-API`) | TypeScript (`shimmer-web-sdk`) |
|---|---|---|
| 21-byte block codec | `CalibDetailsKinematic.parseCalParamByteArray` / `generateCalParamByteArray` | `parseKinematicCalibBlock` / `generateKinematicCalibBlock` |
| Calibration math | `UtilCalibration.calibrateInertialSensorData` | `calibrateVector3` |
| Matrix inverse | `UtilCalibration.matrixInverse3x3` | `matrixInverse3x3` |
| Precomputed `M` | `CalibArraysKinematic` cached product | `KinematicCalibration.m` |
| Gyro scale factor | `mSensitivityScaleFactor = ONE_HUNDRED` | `ParseKinematicOptions.sensitivityScale` |
| Dump blob codec | dump parsing in `ShimmerObject` | `devices/calibration/dump.ts` |
| Default seeds | per-sensor classes under `sensors/` | `devices/calibration/defaults.ts` |

A third implementation ships **in this repository**, and is worth knowing
about when reading old blobs: the MATLAB tooling in
`Extras/shimmer_calib_v2.0.4/`.

| File | What it is |
|---|---|
| `parse_calib_dump.m` | Reads a blob file and prints each record |
| `sc_find_size.m` | The `ShimCalib_findLength` table, in MATLAB |
| `shimmer_calibration.m` | The `SC_*` constants, in MATLAB |
| `calib_36ad` | A real 175-byte blob: 10-byte header + 5 records x 33 B |
| `changelog.txt`, `calib_dump.docx`, `calib_dump_structure.xlsx`, `calib_dump_flowchart_20160802.pptx` | The format's original write-up |

`calib_36ad` is a useful conformance fixture — its size is the arithmetic of
§2.1 and §2.2 in one file — and `sc_find_size.m` is a second opinion on the
length table. Both predate Shimmer3R and know nothing of IDs 37-43.

The same folder in the internal CCS workspace (for example
`FW_Shimmer3/LogAndStream/shimmer_calib_v2.0.4/`) additionally carries
`btCalV2Tx.py`, `btCalV2Rx.py` and `btCalv1Test.py`, which page a dump over
Bluetooth. They are not in this repository.

Two divergences are worth knowing about:

- **Java truncates, it does not round, when serialising the bias.**
  `generateCalParamByteArray` casts with `(int)`, discarding the fractional part
  toward zero, while sensitivity and alignment are rounded before their cast.
  The TypeScript SDK reproduces this deliberately (`Math.trunc` for offset,
  `Math.round` for the others) so the two agree byte-for-byte.
- **Java carries two different range-code tables for the two wide-range
  accelerometers, and both are right.** `SensorLSM303AH` and `SensorLSM303DLHC`
  both declare `ListofLSM303AccelRangeConfigValues`, with *different* values —
  `{0, 2, 3, 1}` and `{0, 1, 2, 3}` respectively, for ±2, 4, 8, 16 g. The
  firmware writes the code into each part's own full-scale field, and the two
  parts number their full scales differently (§6.1). Using the LSM303DLHC's
  table on an LSM303AH selects the wrong calibration set, wrong by up to a
  factor of four. The firmware's own seed did exactly that up to v1.01.009.

## Still unverified / not found in code

- **Magnetometer calibrated units.** The firmware and both SDKs divide counts by
  the stored sensitivity, but no source consulted states whether the intended
  output unit is Gauss, milligauss or µT. The Shimmer3 LSM303 defaults
  (1100 counts at ±1.3 Ga) and the Shimmer3R LIS3MDL defaults (6842 at ±4 Ga)
  are both consistent with counts-per-Gauss, but that is inference, not a
  statement found in the source.
- **`SC_SENSOR_HOST_ECG` (100).** Declared on both platforms, never written,
  never read, and `ShimCalib_findLength` gives it length 0. Its intended payload
  is not described anywhere in the firmware.
- **`SC_SENSOR_MPU9X50_ICM20948_ACCEL` (33) and `..._MAG` (34).** Declared but
  never seeded and never given a length. Whether these were ever populated by an
  older firmware, and therefore whether a legacy blob might contain them, is not
  determinable from the current source.
- **The flash copy at start-up, and the dock write to the dump (§8.1, §8.4,
  §8.5).** These are in a change later than the pin in **Verified against**
  (DEV-1879). At the pin nothing read the flash copy, and the dock's SET of
  `UART_PROP_INFOMEM` did not reach the dump. The host tests cover them, and a
  Shimmer3R on USB-C ran them on 24 Dec 2026: every record survived restarts,
  undocks and dock writes with no calibration file on the card. Not run on a
  unit: a flash copy that is refused, and the dock write on Shimmer3. **Move
  under Verified against** once the change is on `main` and the pin is bumped.
- ~~Shimmer3 `SC_SENSOR_BMP180_PRESSURE` (36)~~ — resolved: the firmware never
  creates one. The only reference in `Calibration/shimmer_calibration.c` is the
  `case` label that returns its length; there is no writer. A record with this
  ID in a blob came from a host, and the firmware would store and echo it
  without using it.
- ~~Shimmer3 magnetometer range code 0~~ — resolved (DEV-985, DEV-995): code 0
  is the LSM303AH's only range and 1-7 are the LSM303DLHC's gains, so both the
  loop bound and range 0's values were wrong. The seed now covers 0-7, with the
  LSM303AH's datasheet sensitivity and measured alignment at 0 — see §6.1.
- ~~Shimmer3 wide-range accel defaults on an LSM303AH board~~ — resolved: the
  seed is now the fitted part's, with the LSM303AH's range-code order — see §6.1.
  Still unmeasured: the alignment on a board where an ICM-20948 stands in for the
  LSM303AH.
