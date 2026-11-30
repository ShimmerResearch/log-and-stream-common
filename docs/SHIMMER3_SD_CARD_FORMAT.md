# Shimmer3 / Shimmer3R SD Card Format

Everything a Shimmer3 or Shimmer3R writes to, or reads from, its microSD card:
the directory layout, the binary data-file header, the sample records that
follow it, the `sdlog.cfg` text configuration file, and the calibration file.

This is the on-disk counterpart to
[SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) — the
channel encodings are identical, only the framing around them differs.

> **Verified against** — the revisions these byte-level claims were read from.
> A pinned commit is a citation, not a claim of currency: when the firmware
> moves on, this document needs re-checking against it rather than the stamp
> being wrong.
>
> - **Firmware (authority for bytes):** `log-and-stream-common` @ `f3cf73e` —
>   `SDCard/shimmer_sd_header.{h,c}` (`SD_HEAD_SIZE`, the `SDH_*` offsets,
>   `ShimSdHead_config2SdHead`, `ShimSdHead_saveBmpCalibrationToSdHeader`),
>   `SDCard/shimmer_sd_data_file.{h,c}` (directory and file naming, the write
>   buffers, file rollover, `ShimSdDataFile_writeSdHeaderToFile`),
>   `SDCard/shimmer_sd_cfg_file.c` (`sdlog.cfg` generation and parsing),
>   `SDCard/shimmer_sd.c` (mount, self-test, timestamping),
>   `Calibration/shimmer_calibration.c` (`ShimCalib_ram2File`),
>   `Sensing/shimmer_sensing.c` (what is handed to the SD writer per sample).
> - **Platform firmware:** `shimmer3-firmware` @ `2765ff4`;
>   `shimmer3r-firmware` @ `a8f105e5`.
> - **Pressure coefficient byte order (§3.4) and `sample_rate` (§5.1):**
>   `log-and-stream-common` @ `6f6dc5f` plus the change that added
>   `ShimUtil_FtoaDecimal` — `SDCard/shimmer_sd_header.c`
>   (`ShimSdHead_saveBmpCalibrationToSdHeader`), `SDCard/shimmer_sd_cfg_file.c`,
>   `Util/shimmer_util.c`; `shimmer3-firmware` @ `0a6a650` —
>   `LogAndStream_Shimmer3/Shimmer_Driver/BMPX80/bmpX80.{h,c}` (`BMPX80_getCalibCoeff`);
>   `shimmer3r-firmware` @ `ce1f4fc1` — `Shimmer_Driver/BMP3/hal_bmp3.c`.
> - **SD header pressure sensor ID (offset 224):** `log-and-stream-common` @
>   `f0af855` — `SDCard/shimmer_sd_pressure_id.{h,c}`,
>   `ShimSdHead_savePressureSensorIdToSdHeader`, the `PRESSURE_SENSOR_*` registry;
>   `shimmer3-firmware` @ `510b65e` — `i2c.c` `detectI2cSlaves()`;
>   `shimmer3r-firmware` @ `2423263b` — `Shimmer_Driver/hal_pressure.c`
>   `PressureSensor_detect()`, `PressureSensor_wasIdentifiedByChipId()`. Only
>   the claims about that field were checked at these revisions; the rest of
>   this document stays pinned as above.
> - **Write buffering and the sample ring ([§4.1](#41-buffering-sync-and-rollover)):**
>   `log-and-stream-common` @ `126e9fb` — `SDCard/shimmer_sd_write_buf.{h,c}`
>   (`NUM_SDWRBUF`, `SdWrBuf_canAccept`, `SdWrBuf_peekQueued`,
>   `SdWrBuf_writePartial`), `SDCard/shimmer_sd_data_file.c`
>   (`ShimSdDataFile_writeToCard`: `SD_WR_BATCH_BUFS`,
>   `SD_WR_BATCH_SPLIT_GUARD_TICKS`, failed-write handling),
>   `Sensing/shimmer_packet_ring.h` (`DATA_BUF_QTY`), `Sensing/shimmer_sensing.c`
>   (`ShimSens_saveData` back-pressure, `ShimSens_flushRingToSd`). Only §4.1's
>   claims about these were checked at this revision. The interrupts holding off
>   the drain during a refusal (`ShimSens_queueSaveData`,
>   `ShimSdDataFile_isRefusingRecords`) were added by DEV-99.
> - **Shimmer3 sampling while the card is busy (§4.1):** `log-and-stream-common`
>   @ `444d13e` plus the change that added
>   `ShimTask_serviceSamplingWhileSdBusy` (`TaskList/shimmer_taskList.c`) and
>   `ShimSens_saveDataWhileSdBusy` (`Sensing/shimmer_sensing.c`);
>   `shimmer3-firmware` @ `4a3022a` plus the changes that call it from
>   `wait_ready()` and `rcvr_datablock()` in
>   `LogAndStream_Shimmer3/Shimmer_Driver/FatFs/mmc.c`. Only
>   those claims were checked at these revisions.
> - **When `center=` is written:** `log-and-stream-common` @ `f573f60` —
>   `ShimSdCfgFile_generate()` in `SDCard/shimmer_sd_cfg_file.c`. Only that
>   claim was checked at this revision.
> - **FAT timestamps (§4.2) and the companion roots scanned for the session
>   number (§1.2):** `log-and-stream-common` @ `e689112` —
>   `ShimSd_setFileTimestamp` in `SDCard/shimmer_sd.c` and its callers,
>   `sdCompanionRoots` in `SDCard/shimmer_sd_data_file.c`;
>   `shimmer3-firmware` @ `6db4fae` — `get_fattime()` in
>   `LogAndStream_Shimmer3/Shimmer_Driver/FatFs/mmc.c`. Only those claims were
>   checked at these revisions.

> **How to read this document.** **S3** = Shimmer3 (MSP430, LogAndStream);
> **S3R** = Shimmer3R (STM32U5). Where the two generations differ, both are
> given. This document covers **LogAndStream** only; SDLog wrote a related but
> not identical layout.

**Source references:**

| Layer | File |
|---|---|
| Header offsets and assembly | `SDCard/shimmer_sd_header.{h,c}` |
| Directory / file naming, rollover | `SDCard/shimmer_sd_data_file.{h,c}` |
| `sdlog.cfg` | `SDCard/shimmer_sd_cfg_file.c` |
| Mount and self-test | `SDCard/shimmer_sd.c` |
| Calibration file | `Calibration/shimmer_calibration.c` |
| Channel encodings | [SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §5 |
| Configuration byte meanings | [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) |

---

## 1. Card layout

A card in service holds up to five things:

```
/
├── sdlog.cfg                          text configuration (§5)
├── Calibration/
│   └── calib_<mac4>                   calibration blob (§6)
├── data/
│   └── <experimentId>_<configTime>/    one directory per trial
│       └── <shimmerName>-<NNN>/        one directory per logging session
│           ├── 000                     binary data file
│           ├── 001
│           └── ...
└── events/                            only when presses or TTL edges are recorded (§1.5)
    └── <experimentId>_<configTime>/    the same names as under data/
        └── <shimmerName>-<NNN>/
            ├── 000                     events for data/.../000
            └── ...
└── audio/                             Shimmer3R, when byte 233 records audio (§1.6)
    └── <experimentId>_<configTime>/    the same names as under data/
        └── <shimmerName>-<NNN>/
            ├── 000.WAV                 audio for data/.../000
            └── ...
```

The `Calibration` directory is matched case-insensitively in the sense that the
firmware tries `/Calibration` first and `/calibration` second; if neither
exists it creates `/Calibration`.

### 1.1 Experiment directory

```
data/<experimentId>_<configTime>
```

- `<experimentId>` is the 12-character experiment ID from configuration bytes
  199-210, parsed to printable text.
- `<configTime>` is the 32-bit config time from bytes 211-214, rendered as
  decimal text.

Both come from `ShimConfig_expIdParseToTxtAndPtrGet()` and
`ShimConfig_configTimeParseToTxtAndPtrGet()`. Every device in a multi-device
trial that shares the same experiment ID and config time writes into a
same-named directory on its own card, which is what makes the trials line up
when the cards are collected.

### 1.2 Session directory

```
<experimentDir>/<shimmerName>-<NNN>
```

`<shimmerName>` is the 12-character device name from bytes 187-198.
`<NNN>` is a three-digit zero-padded counter. `ShimUtil_ItoaWith0` keeps only
the low three digits, so after `-999` the next name is `-000` again; that
directory already exists, and `f_mkdir` fails.

The counter is chosen by scanning the experiment directory for existing
directories whose name matches this device's name, taking the highest suffix
found and adding one. The same experiment directory is scanned under every
companion root too (`sdCompanionRoots`: `events/` and `audio/`), because a host
that deletes only `data/` leaves a session's event and audio files there
([EVENT_CHANNEL](SHIMMER3_EVENT_CHANNEL.md) §4.1,
[AUDIO](SHIMMER3R_AUDIO.md) §2). So each time logging starts, a **new** session
directory appears, and its companion files never land among an old session's;
nothing is ever appended to an existing one.

> **The scan compares with `strncmp(fname, shimmerName, strlen(fname) - 4)`** —
> the length is taken from the *directory entry*, not from the device name.
> A directory whose name is shorter than expected therefore compares fewer
> characters, and one that is longer compares beyond the device name. In
> practice the names are fixed-width so this works, but a hand-created
> directory in the experiment folder can disturb the numbering.

### 1.3 Data files

Files within a session directory are named `000`, `001`, `002`, … — three
digits, zero-padded, no extension, incrementing from zero via `fileNum++`.

> **No extension, and the name is only three digits.** Past 999 the `sprintf`
> with `%03d` simply produces four digits, so the sequence continues correctly,
> but tools that assume a fixed-width name will break. At the one-hour rollover
> of §4.1, reaching 999 takes about 41 days of continuous logging.

### 1.4 Name lengths

The names the firmware creates are short. The longest single name is the
experiment directory's `<experimentId>_<configTime>`, at 23 characters
(12 + 1 + 10). The longest path is a data file's: `data/`, that name, the
16-character session directory, then the file number. That is 49 characters
with a three-digit file number, and 51 at the five-digit maximum of `fileNum`.

Shimmer3 builds FatFs with `_MAX_LFN` 64, so it handles names of up to 64
characters. Shimmer3R's FatFs handles up to 255.

> **On Shimmer3, a longer name is seen only by its 8.3 short name.** A
> directory created on the card with a name over 64 characters reads back as
> its short name, such as `LONGNA~1`, so the session scan of §1.2 does not
> match it. Shimmer3 cannot create or open a name that long, but the firmware
> never needs to.

### 1.5 Event files

In a button mode that records presses (configuration byte 232, button mode 4
or 5), or with the TTL input on (byte 232 bit 5), each data file gets an event
file of the same name under `events/` instead of `data/`, recording button
presses and TTL input edges with their own timestamps. It has its own header
and 16-byte records, and splits when the data file does: see [SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md).
Its longest path is 53 characters.

Nothing that reads `data/` sees these files, which is why they are not beside
the data files.

### 1.6 Audio files

On a Shimmer3R whose configuration byte 233 records audio, each data file gets
audio files of the same number under `audio/`:
- `.WAV`, in the raw-audio modes 2 and 3: a 16 kHz mono 16-bit PCM WAV whose
  512-byte header pairs it with its data file and puts its first and last
  samples on the Shimmer clock. Raw audio is about 115 MB an hour.
- `.AFP`, in the fingerprint modes 1 and 2: the audio fingerprint's landmark
  hashes, 5 s of audio every 4 s, each chunk on the Shimmer clock, behind a
  512-byte header like the WAV's.

They split when the data file does. See [SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md).

## 2. Data file structure

```
+----------------------------------+
| SD header       SD_HEAD_SIZE     |   256 bytes (S3) / 384 bytes (S3R)
+----------------------------------+
| sample record 1                  |   3 + sum(channel widths)
| sample record 2                  |
| ...                              |
+----------------------------------+
```

### 2.1 Sample records

Each record is:

```
+---------------+------------------------+
| timestamp     | channel data           |
| 3 bytes, LE   | sum of channel widths  |
+---------------+------------------------+
```

The firmware writes `&dataBufferPtr[PACKET_TIMESTAMP_IDX]` for
`sensing.dataLen - 1` bytes, so relative to a Bluetooth data packet the SD
record:

- **omits the leading `0x00` data-packet header byte**, and
- **carries no CRC**, whatever the Bluetooth CRC mode is set to.

Everything else — the 3-byte little-endian 32768 Hz timestamp, the channel
order, and every channel encoding — is identical to the streamed form. See
[SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §2, §4
and §5.

> **Records are fixed-length within a file and only within a file.** The length
> is `3 + sum of the widths of the enabled channels`, which is fixed for a
> logging session because configuration cannot change while sensing. A parser
> must compute it from the header's channel information, then treat the
> remainder of the file as a flat array of that stride. There is no
> record delimiter and no record count.

> **The timestamp wraps every 512 seconds** and files roll over every hour
> (§4.1), so a file contains roughly seven wraps. Unwrap as described in the
> streaming document; the header's initial timestamp (§3.3) gives the absolute
> anchor for the first record.

> **A record's timestamp is zero only at the wrap.** Records are stamped when
> the sample tick starts them and are not written out otherwise. The stamp is
> the RTC's low 24 bits, so a tick that lands exactly on the wrap is stamped
> `00 00 00`: a real sample. A log whose stamps all fall on multiples of the
> divider has one at every wrap. On the bench that was roughly one log in N at
> divider N (Shimmer3R, 28 Oct 2026). Anywhere else, `00 00 00` marks a record
> that was never stamped, and reading it as a wrap costs the rest of the file
> 512 seconds.
>
> Rule 2 of the unwrap in
> [SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §2.1
> tells the two apart: a zero is the wrap only when the stamp before it is
> within a second of it. Do not drop every zero-stamped record, because that
> loses the real sample at each wrap.

Records are not written one at a time. They accumulate into a 512-byte buffer
which is handed to `f_write` when the next record will not fit (§4.1), so the
file after the header is a sequence of blocks. Each block holds

```
recordsPerBlock = floor((512 - syncHeadBytes) / recordLength)
blockBytes      = syncHeadBytes + recordsPerBlock * recordLength
```

where `syncHeadBytes` is 9 when SD sync is enabled for the trial and 0
otherwise. Records never straddle a block.

> **A block is not 512 bytes.** Only the bytes actually used are written, so
> `blockBytes` is 512 rounded *down* to a whole number of records — for
> example 504 for a 21-byte record with no sync head, or 500 with one. There is
> no padding between blocks, so a parser that steps 512 bytes at a time will
> drift.

Only the last block of a file is shorter still, because it is written when
logging stops, with however many records the buffer held.

> **The 9-byte sync offset leads every block, not just the file.** When the
> trial has sync enabled (`SDH_TRIAL_CONFIG0` bit `SDH_TIME_SYNC`), the node's
> current offset is written at the start of each block before its first record.
> Its layout is in [SHIMMER3_SD_SYNC.md](SHIMMER3_SD_SYNC.md) §5. A parser that
> reads the file as a flat array of records without accounting for it will
> misalign after the first block.

### 2.2 Header size differs by generation

| Platform | `SD_HEAD_SIZE` |
|---|---:|
| Shimmer3 | 256 |
| Shimmer3R | 384 |

A parser must know the generation before it can find the first sample record.
The generation is in the header itself at `SDH_SHIMMERVERSION_BYTE_0/1`
(offsets 30-31), which is within the first 256 bytes on both — so read the
first 256 bytes, determine the generation, then read the remainder if needed.

## 3. The SD header

The header is filled with `0xFF` and then populated, so **any offset not listed
here is `0xFF`**, not zero. That distinction matters: `0xFF` is also the "no
calibration" sentinel, so an unpopulated calibration block and an absent one
look the same.

Most of it is a field-by-field copy of the configuration bytes, at different
offsets. That mapping is tabulated in
[SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md)
Appendix A and is not repeated here. What follows is the header's own layout.

### 3.1 Offset map

| Offset | Constant | Size | Content |
|---:|---|---:|---|
| 0-1 | `SDH_SAMPLE_RATE_0/1` | 2 | Sampling rate divider, LE |
| 2 | `SDH_BUFFER_SIZE` | 1 | |
| 3-7 | `SDH_SENSORS0..4` | 5 | Sensor enable bitmaps |
| 8-14 | `SDH_CONFIG_SETUP_BYTE0..6` | 7 | Setup bytes |
| 15 | — | 1 | Unused (`0xFF`) |
| 16-17 | `SDH_TRIAL_CONFIG0/1` | 2 | Trial config bit flags: copies of configuration bytes 217 and 218 |
| 18 | `SDH_BROADCAST_INTERVAL` | 1 | Sync broadcast interval, seconds |
| 19 | `SDH_BT_COMMS_BAUD_RATE` | 1 | Stored, not applied |
| 20-21 | `SDH_EST_EXP_LEN_MSB/LSB` | 2 | Estimated length, **big-endian** |
| 22-23 | `SDH_MAX_EXP_LEN_MSB/LSB` | 2 | Max length, **big-endian** |
| 24-29 | `SDH_MAC_ADDR` | 6 | Read from the Bluetooth module |
| 30-31 | `SDH_SHIMMERVERSION_BYTE_0/1` | 2 | `DEVICE_VER`, **big-endian** |
| 32 | `SDH_MYTRIAL_ID` | 1 | |
| 33 | `SDH_NSHIMMER` | 1 | |
| 34-35 | `SDH_FW_VERSION_TYPE_0/1` | 2 | `FW_IDENTIFIER`, big-endian |
| 36-37 | `SDH_FW_VERSION_MAJOR_0/1` | 2 | Big-endian |
| 38 | `SDH_FW_VERSION_MINOR` | 1 | |
| 39 | `SDH_FW_VERSION_INTERNAL` | 1 | Patch version |
| 40-42 | `SDH_DERIVED_CHANNELS_0..2` | 3 | |
| 43 | — | 1 | Unused |
| 44-51 | `SDH_RTC_DIFF_0..7` | 8 | **Meaning differs by generation — see §3.3** |
| 52-55 | `SDH_CONFIG_TIME_0..3` | 4 | Config time, MSB order |
| 56-65 | `SDH_EXG_ADS1292R_1_*` | 10 | ExG chip 1 register image |
| 66-75 | `SDH_EXG_ADS1292R_2_*` | 10 | ExG chip 2 register image |
| 76-96 | `SDH_WR_ACCEL_CALIBRATION` | 21 | Wide-range accel calibration |
| 97-117 | `SDH_GYRO_CALIBRATION` | 21 | Gyroscope calibration |
| 118-138 | `SDH_MAG_CALIBRATION` | 21 | Magnetometer calibration |
| 139-159 | `SDH_LN_ACCEL_CALIBRATION` | 21 | Low-noise accel calibration |
| 160-181 | `SDH_TEMP_PRES_CALIBRATION` | 22 | Pressure coefficients |
| 182-189 | `SDH_WR_ACCEL_CALIB_TS` | 8 | Calibration timestamp |
| 190-197 | `SDH_GYRO_CALIB_TS` | 8 | |
| 198-205 | `SDH_MAG_CALIB_TS` | 8 | |
| 206-213 | `SDH_LN_ACCEL_CALIB_TS` | 8 | |
| 214-216 | `SDH_DAUGHTER_CARD_ID_BYTE0` | 3 | Expansion board ID |
| 217-221 | `SDH_DERIVED_CHANNELS_3..7` | 5 | |
| 222-223 | `SDH_TEMP_PRES_EXTRA_CALIB_BYTES` | 2 | BMP280 only |
| 224 | `SDH_PRESSURE_SENSOR_ID` | 1 | Fitted pressure sensor and how it was identified — see §3.4. `0xFF` before S3R v1.01.018 / S3 v1.01.006 |
| 225 | `SDH_BUTTON_LOG_MODE` | 1 | Button, logging and TTL input settings: configuration byte 232 as the firmware acted on it (CONFIGURATION_INFOMEM §8.3). `0xFF` from firmware before the field, which reads as 0 by the same rule |
| 226 | `SDH_AUDIO_MODE` | 1 | Shimmer3R: what the unit records from its microphone alongside this file, and in bit 4 whether its records carry the sound level. Configuration byte 233 as the firmware acted on it (CONFIGURATION_INFOMEM §8.5). `0xFF` on Shimmer3 and from firmware before the field, which reads as 0 (off) by the same rule |
| 227-250 | — | 24 | Unused (`0xFF`) |
| 251 | `SDH_INITIAL_TIMESTAMP_4` | 1 | **Most significant of the 5** |
| 252-255 | `SDH_INITIAL_TIMESTAMP_0..3` | 4 | Lower 4 bytes, LSB order |
| **256-276** | `SDH_ALT_ACCEL_CALIBRATION` | 21 | S3R only |
| **277-284** | `SDH_ALT_ACCEL_CALIB_TS` | 8 | S3R only |
| **285-305** | `SDH_ALT_MAG_CALIBRATION` | 21 | S3R only |
| **306-313** | `SDH_ALT_MAG_CALIB_TS` | 8 | S3R only |
| **314** | `SDH_NUM_ENABLED_CHANNELS` | 1 | S3R only |
| **315-364** | `SDH_CHANNEL_ID_BYTE_0` | up to 50 | S3R only — the resolved channel order |

Everything at offset 256 and above exists only in the 384-byte Shimmer3R
header.

### 3.2 The initial-timestamp field is not contiguous

The five bytes are laid out as:

| Offset | Constant | Byte of the value |
|---:|---|---|
| 251 | `SDH_INITIAL_TIMESTAMP_4` | bits 32-39 |
| 252 | `SDH_INITIAL_TIMESTAMP_0` | bits 0-7 (least significant) |
| 253 | `SDH_INITIAL_TIMESTAMP_1` | bits 8-15 |
| 254 | `SDH_INITIAL_TIMESTAMP_2` | bits 16-23 |
| 255 | `SDH_INITIAL_TIMESTAMP_3` | bits 24-31 |

The most significant of the five sits **before** the other four, not after.
Reading 251-255 as a straight little-endian 40-bit integer gives the wrong
answer. The constants are named in value order, not offset order — take the
offsets from this table.

### 3.3 `SDH_RTC_DIFF` means different things on the two platforms

This field is the single largest gotcha in the header.

**Shimmer3.** The MSP430 RTC runs as a free-running counter with no way to set
it, so the firmware keeps a 64-bit offset between that counter and real-world
time. `ShimSdHead_config2SdHead` copies `RTC_getRwcTimeDiffPtr()` into all
eight bytes, MSB order. Absolute time for a sample is
`initialTimestamp + rtcDiff + elapsedTicks`, converted at 32768 Hz.

**Shimmer3R.** The STM32 RTC can be set directly, so there is no separate
offset. The field is reused to carry the **top three bytes of the 64-bit
initial timestamp**, which does not fit in the five-byte
`SDH_INITIAL_TIMESTAMP_*` field:

| Offset | Constant | Content on S3R |
|---:|---|---|
| 44 | `SDH_RTC_DIFF_0` | Initial timestamp bits 56-63 |
| 45 | `SDH_RTC_DIFF_1` | Initial timestamp bits 48-55 |
| 46 | `SDH_RTC_DIFF_2` | Initial timestamp bits 40-47 |
| 47-51 | `SDH_RTC_DIFF_3..7` | Zero |

So on Shimmer3R the complete 64-bit initial timestamp is assembled from
**eight bytes across two non-adjacent fields**:

```
initialTs = (b[44] << 56) | (b[45] << 48) | (b[46] << 40)
          | (b[251] << 32)
          | (b[255] << 24) | (b[254] << 16) | (b[253] << 8) | b[252]
```

> **`ShimSdHead_config2SdHead` writes zeros into all eight RTC-diff bytes on
> Shimmer3R, and `ShimSdDataFile_writeSdHeaderToFile` then overwrites the top
> three at file-creation time.** Only the second of those runs when a data file
> is opened, so a written file does carry the timestamp. But the in-memory
> header between those two calls has zeros there, and anything that samples it
> in between — or any code path that writes the header without going through
> the data-file writer — will produce a file whose absolute time is 512-second
> ambiguous.

### 3.4 Calibration in the header

Four 21-byte kinematic blocks on both platforms, plus two more on Shimmer3R,
each with an 8-byte calibration timestamp except the pressure block.

> **The header's calibration order is not the InfoMem order.** The header runs
> wide-range accel, gyro, mag, low-noise accel; InfoMem runs low-noise accel,
> gyro, mag, wide-range accel. A parser that assumes they are parallel will
> swap the two accelerometers. Block layout and interpretation are in
> [SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md) §3 and §4.2.

Pressure coefficients are written by
`ShimSdHead_saveBmpCalibrationToSdHeader`:

| Part | Bytes | Where | Contents |
|---|---:|---|---|
| BMP180 | 22 | 160-181 | `AC1` … `MD`, eleven 16-bit values, each **MSB first** |
| BMP280 | 24 | 160-181 plus 222-223 — it does not fit the 22-byte field | 160-181: `dig_T1` … `dig_P8`; 222-223: `dig_P9`. Twelve 16-bit values, each **LSB first** |
| BMP390 | 21 | 160-180 | `NVM_PAR_T1` … `NVM_PAR_P11`, multi-byte values LSB first |
| BMP581 | 0 | **Nothing written — the field stays `0xFF`** | — |

The bytes are the part's calibration registers in chip register order, copied
without swapping: the firmware burst-reads the block from its first register
(`0xAA`, `AC1` MSB, on the BMP180; `0x88`, `dig_T1` LSB, on the BMP280; `0x31`
on the BMP390) and writes the result here unchanged. So each coefficient keeps
its part's byte order, which is big-endian on the BMP180 and little-endian on
the BMP280 and BMP390. A BMP280 parser joins 160-181 and 222-223 into one
24-byte block before splitting it into coefficients. The table of widths and
signs is in [SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md) §5.

A BMP581 device therefore has an all-`0xFF` pressure calibration block, which
is correct: that part outputs pre-compensated data. A parser must not treat
that as a missing-calibration error.

#### Which pressure sensor is fitted: `SDH_PRESSURE_SENSOR_ID` (offset 224)

Before this field the header did not name the pressure part, and every parser
inferred it from the expansion board's SR number — rules that drifted between
the Java, C#, Python and TypeScript hosts. The firmware detects the part at boot
regardless, so it now records the result. `ShimSdHead_savePressureSensorIdToSdHeader`
writes the byte, using `ShimSdHead_encodePressureSensorId`
(`SDCard/shimmer_sd_pressure_id.h`).

Bits 0-6 hold the sensor ID from the `PRESSURE_SENSOR_*` registry
(`Comms/shimmer_bt_uart.h`) that the 0xA7 Bluetooth reply also uses; bit 7 says
the ID was **inferred from the SR number, not detected on the hardware**.

| Value | Meaning |
|---|---|
| `0x00` / `0x01` / `0x02` / `0x03` | BMP180 / BMP280 / BMP390 / BMP581, detected on the hardware (see below for what that means per platform) |
| `0x04`-`0x7D` | Reserved for future pressure sensors — the next registry entries |
| `0x80`-`0xFD` | The same IDs, **inferred from the SR number**: detection was inconclusive |
| `0xFE` | No pressure sensor fitted |
| `0xFF` | Not recorded — firmware older than the field, whose pre-fill left it `0xFF` |

`0x7E` and `0x7F` are never allocated: with bit 7 set they would read as
`0xFE` and `0xFF`.

"Detected on the hardware" is a weaker guarantee on Shimmer3 than on Shimmer3R:

- **Shimmer3** decides by which I2C address answers (`detectI2cSlaves()`). It
  reads **no chip-ID register**, so the byte says which address responded, not
  that the part there was confirmed to be what its address implies. It never
  falls back to the SR number, so its byte is always `0x00`, `0x01` or `0xFE`.
- **Shimmer3R** reads both parts' chip-ID registers (`PressureSensor_detect()`).
  If exactly one answers, that part is used and the byte carries its bare ID.
  If neither answers, or both do, the firmware falls back to the SR rule and sets
  bit 7. That is the signature of a sensor that is damaged or not fitted — a
  recording made on such a board is identifiable from the file alone.

**Parsing.** The firmware carries no compatibility logic
([SHIMMER3_RELEASE_AND_VERSIONING.md](SHIMMER3_RELEASE_AND_VERSIONING.md) §6),
so a host gates on the version, and the version numbers of the two platforms
overlap — the gate has to check the hardware version (offsets 30-31) as well:

| Hardware | Firmware | First version that writes the byte |
|---|---|---|
| Shimmer3R (`DEVICE_VER` 10) | LogAndStream (3) | v1.01.018 |
| Shimmer3 (`DEVICE_VER` 3) | LogAndStream (3) | v1.01.006 |

Trust the byte when that gate passes and the value is not `0xFF`:

- **Known ID** — use it, in preference to the SR rule. Where the two disagree,
  the byte is right: it is what the firmware actually drove.
- **Bit 7 set** — use the ID, but warn that the part was not confirmed.
- **Unknown ID** (a sensor newer than the host) — leave the pressure and
  temperature channels uncalibrated and warn. Do **not** fall back to the SR
  rule: it only knows the older parts and would mislabel the data.
- **`0xFE`** — no sensor; any pressure channels in the file are meaningless.

Below the gate, or on `0xFF`, keep inferring from the SR number as before. The
`0xFF` pre-fill makes that safe in both directions: a release at or above the gate
that somehow lacked this change still reads as "not recorded".

### 3.5 Channel order on Shimmer3R

`SDH_NUM_ENABLED_CHANNELS` (314) and the list beginning at
`SDH_CHANNEL_ID_BYTE_0` (315) record the resolved channel order — the same
list the `INQUIRY_RESPONSE` reports, copied from `sensing.cc`.

**This makes a Shimmer3R data file self-describing.** A parser can slice the
sample records using the header alone.

> **Before DEV-99, byte 314 could be one too large.** With InfoMem byte 4 bit 6
> (`chEnMicrophone`) set, the count included the microphone, which had no bytes in
> the records. The list from byte 315 is copied from the firmware's channel table
> for that count, so it ended in one extra entry that was not a channel: whatever
> byte followed the real IDs. Files from such a unit need that last entry dropped.
> The firmware now clears the bit ([SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §10.4).

> **Shimmer3 files are not self-describing.** Those offsets do not exist in the
> 256-byte header, so channel order must be reconstructed from the sensor
> enable bitmaps at offsets 3-7 plus the fixed per-bus ordering rules in
> [SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §4.1 —
> including the LSM303DLHC X/Z/Y magnetometer order, which depends on the
> board and is not recorded anywhere in the file.

## 4. Writing behaviour

### 4.1 Buffering, sync and rollover

| Constant | Value | Meaning |
|---|---:|---|
| `SD_WRITE_BUF_SIZE` | 512 | One write buffer |
| `NUM_SDWRBUF` | 4 (Shimmer3), 32 (Shimmer3R) | Number of buffers |
| `SD_WR_BATCH_BUFS` | 16 (Shimmer3R only) | Most queued buffers one `f_write` takes |
| `BIN_FILE_SYNC_TIME_TICKS` | 32768 × 60 | `f_sync` every 60 s |
| `BIN_FILE_SPLIT_TIME_TICKS` | 32768 × 3600 | New file every 3600 s |

Samples accumulate into a 512-byte buffer. A record that does not fit the
buffer in progress closes it: the full buffer is queued for `TASK_SDWRITE`,
and the record begins the next buffer. Buffers therefore end on record
boundaries. Sensing continues into a fresh buffer while earlier ones wait for
the card.

**How the queue is written differs by platform:**
- **Shimmer3** writes one buffer per `f_write`, so a write is never more than
  512 bytes.
- **Shimmer3R** writes every queued buffer, up to `SD_WR_BATCH_BUFS`, in one
  `f_write` of up to 8 KB, packed into a word-aligned staging buffer so the SD
  driver takes its multi-block DMA path. While the card keeps up, only one
  buffer is ever queued, so writes stay 512 bytes; a write grows only with the
  backlog a slow card leaves. A busy card costs about the same time
  per write whatever its size, so this raises throughput exactly when the card
  is slow. Two limits keep it from changing anything else:
  - **Near the hourly split it writes one buffer at a time** (within
    `SD_WR_BATCH_SPLIT_GUARD_TICKS`, 4 s). The split is checked after each
    write, so a file still ends at most one buffer past the hour, as on
    Shimmer3.
  - **A failed or short write releases only what reached the file**: the
    buffers it wrote in full, and the written head of one it ended inside,
    whose unwritten tail stays queued so the next write continues the file
    exactly where this one stopped (`SdWrBuf_writePartial`). A write that moved
    nothing releases one buffer, as the one-buffer path always did, so a flush
    on a dead card still ends.

The bytes reaching the file are the same either way, sync heads included:
buffers stay 512 bytes, the unit of the file layout.

**On Shimmer3 the SD driver keeps sampling while the card is busy.** `f_write`
runs in the main loop and holds it for as long as the card takes. The read that
completes each sample from an I2C or SPI sensor (the gyro, for example) runs in
the main loop too, so on its own it would wait for the write. Instead, each pass
of the SD driver's waits on the card calls `ShimTask_serviceSamplingWhileSdBusy()`.
The platform's `mmc.c` has two: `wait_ready()`, for the card to be ready, and
`rcvr_datablock()`, for the data of a sector it reads. A log's write reads too:
FAT and directory sectors, when it takes a new cluster and when it syncs the
file each minute. While `TASK_SDWRITE` is the task running and sensing is on,
that:

- runs the queued pre-sample starts and the gather, in the task loop's order;
- drains the sample ring into the SD buffers not being written, and stops at
  the first record they would refuse, leaving it in the ring
  (`ShimSens_saveDataWhileSdBusy`).

It never touches the card, which has an SPI bus of its own, or the buffer being
written. Nothing else runs during the wait: commands, the dock and SD sync wait
for the write as before. Other card accesses (opening the file at the start of
a log, the configuration file, the flush at a stop) don't call it.

So a stall is absorbed by the three buffers not being written, less what the
one in progress already holds, plus the ring's `DATA_BUF_QTY_IN_USE` (6)
packets. With 23-byte records (256 Hz with LN accel, gyro, mag and VBatt, 22 to
a buffer) that is up to about 72 samples, 0.28 s; with 17-byte records at
1024 Hz, up to about 96 samples, 94 ms. A longer stall fills the
ring, and each tick then loses its sample (`PKT_TICK_FULL`, counted in the
ring's `diag.startsRefusedFull`).

A pass that did sampling work skips the driver's 100 µs delay, so the driver's
timeouts, which count passes (500 ms for the card to be ready, 100 ms for a
sector's data), stay about that long. At high rates, where the reads take most
of each pass, they stretch.

**Before that, a Shimmer3 stall lost samples after about one sample period.**
Nothing drained the ring during the write, so the free buffers could not fill,
and with an I2C or SPI sensor only one sample was ever in flight. With ADC
channels only, which the DMA interrupt completes, the ring held about 6 sample
periods. At 1024 Hz even six periods is under 6 ms, and the card and the file
system stall for longer than that as a matter of course. Measured on a Shimmer3 at 1024 Hz
with LN accel, gyro and VBatt (DEV-1386), on a card with 4 KB clusters:

| Stall | When | Samples lost |
| --- | --- | --- |
| The first two cluster allocations in a new FAT sector | Every 128 clusters (512 KB of data, 30 s here) | 12-14, then 7-8 |
| The minute's `f_sync` | Every 60 s | 13-16, then 5 at the next allocation |
| The card's own busy time | Card-dependent: here a run of 3-5 writes of about 100 ms each, every 300 KB or so | 250-460 per run |

The FAT-sector cost comes from FatFs R0.08b keeping one sector of the FAT in
memory: the allocation that crosses into the next sector writes the old one back
(to both FAT copies), reads the new one, then goes back for the link in the old
one, and the allocation after it crosses again. Larger clusters make it rarer: at
32 KB a crossing comes every 4 MB.

If every buffer is waiting — the card has stalled for longer than the rest take
to fill — the record is dropped and counted in `sdWrBuf.diag.putsRefusedFull`.
That counter is cleared when logging starts and never while it runs, so a bench
run can be read out afterwards. The file then shows a gap of whole sample
periods at a block boundary; it never shows a partial record.

On Shimmer3 the drain that runs during the wait never gets that far: it holds
back what the buffers would refuse, as Shimmer3R's does (below). Before it did,
a stall cost samples well before that point, and silently: a sample tick that
found the previous sample still unfinished dropped its sample (`PKT_TICK_BUSY`
in the packet ring), and no counter recorded it. After about 100 ms the ring's
fail-safe released the unfinished sample and the next tick started another,
which waited too, so a stall of more than 100 ms left a gap of a whole multiple
of 27 samples at 256 Hz (27, 81 and 189 were seen). In 75-minute logs at 256 Hz
on three units, every gap started just after the first or second record of a
512-byte block, which is when the previous buffer's write is waiting on the
card.

**On Shimmer3R the drain does not get that far.** Before handing a record on, it
asks `SdWrBuf_canAccept()`; if the buffers would refuse it, the drain stops and
leaves the packets in the sample ring, and `TASK_SDWRITE` restarts the drain
once a buffer is released. The ring, not the SD buffers, absorbs a stall there.
Until then the sampling interrupts do not queue the drain either
(`ShimSdDataFile_isRefusingRecords`). `TASK_SAVEDATA` outranks `TASK_SDWRITE`,
so queued on every sample it would be the task the main loop took on every
pass, and the write that frees a buffer would never run. That happened on the
bench once each pass outlasted a sample period, behind a card that had slowed,
and the unit then missed its dock (DEV-99).

When logging stops, the partially filled buffer is queued and every queued
buffer is written before the file is closed. On Shimmer3R the packets still in
the sample ring are written first (`ShimSens_flushRingToSd`), so a stop that
lands during a stall does not cut the end off the log.

> **Earlier Shimmer3 firmware had a single buffer**, so there was nowhere for a
> record to go between a buffer filling and its write reaching the card, and
> every record offered in that window was dropped silently. A file from that
> firmware can show a gap of several consecutive samples at roughly every block
> boundary. Those are real missing samples, not a parsing artefact.

Behind that sits the sample ring (`Sensing/shimmer_packet_ring.c`): on Shimmer3,
eight slots, six usable; on Shimmer3R, 1024 slots, 1022 usable — about 1 s at
1024 Hz, because a single blocking `f_write` was measured holding the main loop
for up to ~470 ms. One packet is filled at a time. A sample tick starts a
packet and stamps it; the platform gathers the enabled channels; a completion
closes the slot and the drain hands it to the SD and Bluetooth writers. Ticks
are refused while the ring is full or while a gather is still outstanding, so
**a slow card costs samples rather than correctness** — the gaps that leaves
are genuine, and a parser should read the timestamps rather than assume a fixed
cadence.

A gather that never completes would strand the packet, so a fail-safe releases
the slot after roughly 100 ms and lets the next tick start fresh. Three guards
keep that from producing a record nobody stamped: a gather may only run against
a slot that is in progress, a completion may only close one, and the drain
emits only completed slots. The ring keeps a counter for each refusal path,
never reset while sensing, so a bench run can be read out afterwards.

Every 60 seconds of sample time the file is `f_sync`ed, bounding data loss on
power failure to about a minute. Every 3600 seconds a new file is opened.

> **Both intervals are measured in sample ticks, not wall time**, so a file
> spans an hour *of sampling*. This matters when comparing against wall-clock
> expectations for a paused or restarted trial. The sync uses
> `sensing.latestTs`, the newest sample taken. The split uses it on Shimmer3;
> on Shimmer3R it uses the timestamp of the newest record just written, because
> the deeper ring and buffers can hold a second or more of older samples during
> a card stall. Shimmer3R also never splits after a failed or short write:
> whatever it left unwritten (a buffer's tail, or whole buffers when it stopped
> on a boundary) belongs to the file it started in, so the split waits until a
> write completes - and one that carries at least a whole record, whose
> timestamp it can read.

> **File splits are not aligned to any wall-clock boundary.** A file starts when
> logging starts and ends 3600 seconds of sample time later. Do not assume file
> boundaries fall on the hour.

### 4.2 Timestamps on the files themselves

**Shimmer3R:** `ShimSd_setFileTimestamp` sets the FAT modification timestamp
from the real-world clock on `/data`, the experiment directory, the session
directory, each data file as it is closed, `sdlog.cfg`, the calibration file,
the companion directories it creates and the event files. If the clock has not
been set those FAT timestamps are meaningless, while the in-file timestamps
remain valid.

**Shimmer3:** `ShimSd_setFileTimestamp` does nothing; its body is inside
`#if defined(SHIMMER3R)` in `SDCard/shimmer_sd.c`. FatFs stamps every file and
directory through the platform's `get_fattime()`, which returns one fixed date,
1981-09-11 04:30:00 (`Shimmer_Driver/FatFs/mmc.c`). FAT timestamps on a
Shimmer3 card therefore carry no information, whether or not the clock is set.
Use the in-file timestamps.

### 4.3 Ordering at file creation

`ShimSdDataFile_fileInit` runs: power the card, resolve the base directory,
create the session directory, **build the header from configuration**, open the
file, capture `sdFileCrTs = sdFileSyncTs = RTC_get64()`, then write the header.

The initial timestamp in the header is therefore captured *before* the header
is written but *after* the configuration snapshot — the header describes the
configuration in force at file creation, which cannot change while logging.

Opening a log's first file can take seconds. Numbering the session reads every
session folder in the trial (about 4 s for 531), and making the session folder
reads the FAT from FatFs's free-cluster hint (§7.1). Nothing drains the packet
ring while the file opens, so where `fileInit` runs against the sample timer
decides what a slow open costs:

- **A log that starts sensing** opens its file first. That covers a log started
  by command, at undock or by the button, and `START_SDBT`.
  `ShimSens_startSensing` runs `fileInit` before it starts the sample timer
  (DEV-1098), so a slow open delays the first sample and loses none. The initial
  timestamp then comes before the first record, by at least the 65 ms
  `TICKS_TO_SKIP` window: the first record is the first sample taken that long
  after the first tick. On a Shimmer3R it came 154 ms before at 1024 Hz and
  185 ms before at 51.2 Hz.
- **A log added to a sensing session that is already running**, such as a
  stream, opens its file with the timer running, as every log did before
  DEV-1098. The samples taken meanwhile wait in the ring and are written first,
  so the first records are older than the initial timestamp. If the open
  outlasts the ring (1,022 packets on Shimmer3R: 998 ms at 1024 Hz), the rest
  are lost as one gap. On Shimmer3R that gap comes `1022 - ceil(2130 /
  divider)` records into the file, 955 at 1024 Hz, because the ring filled
  before anything drained it.
- **A file opened at the hourly split** (§4.1) is stamped at the split. The
  buffers still queued for it hold records sampled before then.

So a parser must not assume either order. Place the first record's 24-bit stamp
on the wrap of the initial timestamp nearest it, not on the one before.

## 5. `sdlog.cfg`

A plain-text file at the card root that lets a device be configured by editing
a file rather than over Bluetooth.

### 5.1 Format

```
key=value\r\n
```

One setting per line, `\r\n` line endings, written with `"%s=%d\r\n"` for
integers and `"%s=%s\r\n"` for strings. No sections, no comments, no quoting,
no escaping.

Parsing matches a key only when the line **begins** with the key and the very
next character is `=` (`cfg_key_is`), and values are read with `atoi` for
integers. The exceptions are `configtime` (`atol`), `derived_channels`
(`atoll`), the names and sync addresses (copied as text), and `sample_rate`,
which is not an integer at all: see below. An unparseable value therefore
becomes 0 rather than an error, and a
line with no `=` is skipped.

#### `sample_rate`

The sampling rate is a **decimal frequency in hertz**, not the divider the
configuration bytes hold. It is read with `atof` and converted back to a
divider as `round(32768 / sample_rate)` (`ShimConfig_freqDiv`), so a hand-edited
file may give any rate, whole or fractional: `sample_rate=51.2`,
`sample_rate=100`, `sample_rate=1024`. The rate actually used is 32768 divided
by that whole divider, so it is generally not exactly the one written (and on
a Shimmer3R an odd divider runs one tick short; see
[SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §2.1). Nothing
guards a value of 0 or one `atof` cannot read: the divider is then computed from
32768 / 0.

The firmware writes the rate it is running at, `32768 / divider`, as an
integer part, a point and up to six fraction digits, zero-padded, using the
fewest digits that read back as the same value (`ShimUtil_FtoaDecimal`):
`51.2`, `50.02748`, `1024`. Every divider from 1 to 65535 survives the write and
the read back unchanged.

> **Earlier firmware wrote the fraction in hundredths without padding it**,
> so a rate whose hundredths began with a zero lost it: divider 655
> (50.0275 Hz) was written `50.3` and read back as divider 651 (50.34 Hz).
> Two decimals were also too few below about 18 Hz (dividers above 1824),
> where the rounding alone moved the divider. A card written that way sets the
> wrong rate the next time the file is parsed. Correct the value by hand, or
> set the rate again from a host once the device runs fixed firmware, which
> rewrites the file.

### 5.2 Direction of travel

| Function | Direction | When |
|---|---|---|
| `ShimSdCfgFile_generate` | configuration bytes → file | When the configuration has changed and the file needs refreshing |
| `ShimSdCfgFile_parse` | file → configuration bytes | On `ShimSdCfgFile_readSdConfiguration`: at boot and at every undock, unless a configuration change is waiting to be written to the card (`flagWriteCfgToSd`), in which case the file is generated instead |

`ShimSdCfgFile_generate` only runs when the device is **not docked**, a card is
present, and the card is not marked bad — and only when
`ShimConfig_areConfigBytesValid()` passes. Nor does it run during a logging
session, while the event file holds the file object
([EVENT_CHANNEL](SHIMMER3_EVENT_CHANNEL.md) §4.5): it then returns 0, and its
callers leave `flagWriteCfgToSd` set, so the write is done at the next sync.

`ShimSdCfgFile_parse` starts by calling `ShimConfig_createBlankConfigBytes()`,
so **the file is authoritative, not a patch**. Any setting absent from the file
takes the blank-configuration value, not the value the device previously had.
After parsing, `ShimConfig_checkBtModeFromConfig()` reconciles the Bluetooth
state.

> **A missing key silently resets that setting.** Hand-editing the file down to
> just the lines you care about will clear everything else. Edit values in
> place; do not delete lines.

If the file does not exist, parsing returns without touching the configuration.

### 5.3 Keys

Sensor enables:

`accel`, `gyro`, `mag`, `exg1_24bit`, `exg2_24bit`, `exg1_16bit`,
`exg2_16bit`, `gsr`, `br_amp`, `str`, `vbat`, `accel_d`, `accel_alt`,
`mag_alt`, `accel_mpu`, `mag_mpu`, `pres`

> **The alternative accel and mag have two names each on Shimmer3.**
> - **Written:** `ShimSdCfgFile_generate()` writes `accel_alt` and `mag_alt` on
>   both platforms.
> - **Read on Shimmer3:** both those and the older `accel_mpu` and `mag_mpu`,
>   which the C# API writes.
> - **Read on Shimmer3R:** `accel_alt` and `mag_alt` only. A Shimmer3 file's
>   `accel_mpu` and `mag_mpu` are ignored.
> - **Firmware before DEV-1326:** Shimmer3 read only `accel_mpu` and `mag_mpu`.
>   Because the parse starts from a blank configuration (§5.2), a Shimmer3
>   reading back its own file turned both sensors off.

ADC channels — note these differ by generation:

| Shimmer3 | Shimmer3R |
|---|---|
| `extch7`, `extch6`, `extch15` | `extch0`, `extch1`, `extch2` |
| `intch1`, `intch12`, `intch13`, `intch14` | `intch0`, `intch1`, `intch2`, `intch3` |

Rates and ranges:

`sample_rate` (hertz, not the divider: §5.1), `mg_internal_rate`, `mg_range`, `mag_alt_range`,
`mag_alt_rate`, `acc_internal_rate`, `acc_range`, `acc_lpm`, `acc_hrm`,
`accel_alt_range`, `accel_alt_rate`, `accel_ln_range`, `gyro_range`,
`gyro_samplingrate`, `gsr_range`, `exp_power`

Shimmer3R only: `audio_mode` and `sound_level`. `audio_mode` is configuration byte 233's mode, 0-3, and `sound_level` its bit 4, 0 or 1 (CONFIGURATION_INFOMEM §8.5). A value outside its range makes the whole byte read as 0. A file without a key leaves its part 0, so a card written by older firmware turns recording and the sound level off at the next undock.

Pressure precision — one key per part, so the applicable key depends on the
fitted sensor:

`pres_bmp180_prec`, `pres_bmp280_prec`, `pres_bmp390_prec`,
`pres_bmp581_prec`

Trial and sync:

`user_button_enable`, `button_mode`, `log_triggers`, `ttl_input_enable`,
`rtc_error_enable`, `sd_error_enable`, `iammaster`, `sync`,
`low_battery_autostop`, `interval`, `bluetoothDisabled`, `max_exp_len`,
`est_exp_len`, `node`, `center`, `myid`, `Nshimmer`, `shimmername`,
`experimentid`, `configtime`,
`derived_channels`

> **`singletouch` is neither written nor read.** The key exists
> (`CFG_KEY_SINGLETOUCH`), but both uses are inside
> `#if IS_SUPPORTED_SINGLE_TOUCH`, which is 0 in every build
> ([SD_SYNC](SHIMMER3_SD_SYNC.md) §4.2). A `singletouch=` line in a
> hand-edited file is ignored.

> **`button_mode`, `log_triggers` and `ttl_input_enable` are configuration
> byte 232** (CONFIGURATION_INFOMEM §8.3): bits 0-2, 3-4 and 5, written as
> numbers. `button_mode` takes 0-7 and `log_triggers` 0-3; a value outside
> those ranges makes the whole byte read as 0, as does a file without the keys.
> So a card written by older firmware puts the unit back to
> `user_button_enable` deciding, at the next undock.

ExG registers, twenty keys, named after the register:

`EXG_ADS1292R_1_CONFIG1` … `EXG_ADS1292R_1_RESP2`,
`EXG_ADS1292R_2_CONFIG1` … `EXG_ADS1292R_2_RESP2`

> **Key naming is inconsistent.** Most keys are lower-case with underscores,
> but `Nshimmer` is capitalised, `bluetoothDisabled` is camel-case, and the
> twenty ExG keys are upper-case. Matching is exact — `nshimmer` will not be
> recognised.

> **`node` appears once per node**, not as a list; the parser accumulates
> repeated `node=` lines into the sync node table. `center` sets the sync
> centre address. The firmware writes the `center=` line only when a centre
> address is configured, that is when configuration bytes 256–261 are not all
> `0xFF`.

## 6. The calibration file

```
/Calibration/calib_<last 4 characters of the Bluetooth MAC address>
```

A byte-for-byte image of the in-RAM calibration dump blob, `length + 2` bytes
long, written in 128-byte chunks with no additional framing. Format and
semantics are in [SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md) §2 and
§4.3.

It is neither read nor written automatically as part of logging — only by
explicit `ShimCalib_ram2File` / `ShimCalib_file2Ram` calls.

## 7. Card handling

`ShimSd_mount` manages mounting. `ShimSd_test1` and `ShimSd_test2` are the
card self-tests used by the factory-test path — see
[SHIMMER3R_FACTORY_TEST_REPORT.md](SHIMMER3R_FACTORY_TEST_REPORT.md).
`ShimSd_findError` maps a `FRESULT` to the error signalled through the LEDs
when `sdErrorEnable` is set — see
[SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md).

While the device is docked, or USB is connected on Shimmer3R, the card may be
presented to the host as mass storage instead of being owned by the firmware.
Logging cannot start in that state, and the firmware tears the USB stack down
before taking the card for logging.

### 7.1 Rewriting a file, and FatFs's free-cluster hint

`sdlog.cfg` (`ShimSdCfgFile_generate`) and the calibration file
(`ShimCalib_ram2File`) are rewritten in place. Each is opened with
`FA_OPEN_ALWAYS`, written from the start, then cut to length with
`f_truncate()`. Neither is opened with `FA_CREATE_ALWAYS` (DEV-1429). A file
that already exists must not be rewritten that way.

**Why:** FatFs looks for a free cluster by reading the FAT upward from a hint.
That hint is `last_clst` in RAM, and on FAT32 it is also saved in the FSINFO
sector. Each card read covers one 512-byte FAT sector, which is 128 clusters.
`FA_CREATE_ALWAYS` on an existing file frees the file's clusters and moves the
hint back to them. Both FatFs releases do this (R0.08b and R0.12c, "Reuse the
cluster hole" in `f_open`). These two files are among the first on a card, so
the next cluster to be allocated is found only after a read through every
cluster in use. That cluster is the next log's session directory, made as the
log opens its first file (§4.3). Before the change, every log after a
configuration write paid for this, because the configuration write rewrites
`sdlog.cfg`. The measurements below were made while the file still opened after
sampling had started, so the read cost samples. Since DEV-1098 a log that
starts sensing pays it as a later first sample instead.

Measured on Shimmer3R, 512 Hz with every sensor on (DEV-1429, 2026-11-11). The
FAT sectors read were worked out from each card's FAT, and the read cost about
0.45 ms per sector:

| Card (8 GB) | Clusters in use | FAT sectors read | File open after the first sample | Samples lost |
| --- | --- | --- | --- | --- |
| 4 KB clusters, 53% used | 1,032,000 | 8,067 | 4.02 s, against 0.42 s without the rewrite | about 1,074 |
| 4 KB clusters, 69% used | 1,342,000 | 10,483 | 5.04 s (2026-11-08) | about 1,594 |
| 32 KB clusters, 55% used | 133,000 | 1,038 | 0.84 s, against 0.35 s | none |

The cost grows with the number of clusters in use, so a well-used card
formatted with small clusters is the worst case. Shimmer3 reads the FAT over
SPI and has a smaller packet ring, and the same rewrite has not been measured
there.

A host that writes to the card while it is mass storage can also leave a low
hint, because it saves its own value in FSINFO. Windows set it to cluster 1908
of a well-used card after appending to `sdlog.cfg`, and the next log paid the
same read once (0.84 s on a 32 KB-cluster card). After creating and deleting a
file on a card with no free clusters below its used region, Windows left the
hint where it was.

A delete can cost the same. On a Shimmer3R card with 4 KB clusters, 14% used,
from which the test harness had been deleting WAV files, every log after
Windows wrote and deleted a 1 MB file opened 0.95-0.99 s later than the logs
with no write before them: 5 of 5 against none (DEV-1098, 2026-11-26). That is
the time a read of every FAT sector in use takes on that card. The hint's value
was not read.

The firmware does not guard against a host's hint. A log that starts sensing
pays for it with a later first sample, and a log added to a running stream
with lost samples (§4.3).

## Still unverified / not found in code

- ~~`BMPX80_PACKET_SIZE` on Shimmer3~~ — resolved: `BMPX80_TEMP_BUFF_SIZE`
  (`0x02`) + `BMPX80_PRESS_BUFF_SIZE` (`0x03`) = 5, matching the 2-byte
  temperature and 3-byte pressure widths.
- **Header offset 15 and offset 43.** Both fall between populated fields and
  are never written, so they remain `0xFF`. Whether they were once used is not
  determinable from the current source.
- ~~Behaviour past data file `999`~~ — resolved from the types: `fileNum` is a
  `uint16_t`, formatted with `"/%03d"` into a 7-byte buffer, so the name
  simply widens — `/1000` … `/65535` (six characters plus NUL exactly fills the
  buffer). Nothing caps it; the only wrap is the integer's, at 65536 files.
- ~~`sdlog.cfg` maximum line length~~ — resolved: the parser reads with
  `f_gets(buffer, 64, …)` into a 66-byte local, so a line longer than **63
  characters** is delivered in two pieces; the tail is parsed as a line of its
  own, matches no key and is ignored. Values are therefore truncated, not
  rejected.
- ~~Whether `ShimSdCfgFile_generate` is triggered on every configuration
  change~~ — resolved: five call sites, and none is "on every change". The
  flag is set whenever a host writes configuration (`ShimConfig_setFlagWriteCfgToSd(1, …)`)
  and the file is rewritten later, when the card is usable: (1) on undock
  (`shimmer_config.c`) if the flag is set; (2) `LogAndStream_syncConfigAndCalibOnSd`
  if the flag is set; (3) the `TASK` path (`shimmer_taskList.c`) when undocked,
  not sensing, card present and flag set; (4) on reading the card if
  `sdlog.cfg` is missing; (5) after parsing, if
  `ShimConfig_checkAndCorrectConfig` altered anything. Cases 4 and 5 ignore
  the flag.
