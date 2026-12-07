# Shimmer3 / Shimmer3R Firmware Documentation

Reference documentation for the LogAndStream firmware shared by Shimmer3
(MSP430) and Shimmer3R (STM32U5). These documents are the authoritative source
for host-side integrations — Java, JavaScript/TypeScript, Python, C#.

Every document **except this index** carries a **Verified against** block
naming the exact firmware revisions its byte-level claims were read from, and
a **Still unverified / not found in code** section listing what could not be
confirmed. This page makes no byte-level claims of its own, so it has nothing
to pin. A pinned
commit is a citation, not a claim of currency: when the firmware moves on,
a document needs re-checking against it rather than the stamp being wrong.

## Start here

| Document | What it covers |
|---|---|
| [SHIMMER3_ARCHITECTURE_OVERVIEW.md](SHIMMER3_ARCHITECTURE_OVERVIEW.md) | How the firmware is put together: the shared submodule, the platform boundary, the task scheduler, boot, and the sample path. **Read this first.** |
| [SHIMMER3_BOARD_REVISIONS.md](SHIMMER3_BOARD_REVISIONS.md) | Which hardware is which, and the firmware-relevant revision gates |

## Host integration

The documents a host application needs to talk to a device or read its data.

| Document | What it covers |
|---|---|
| [SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) | The Bluetooth command-and-control protocol: framing, opcodes, ACK/NACK, per-command reference |
| [SHIMMER3_DOCK_PROTOCOL.md](SHIMMER3_DOCK_PROTOCOL.md) | The wired protocol over the dock UART and Shimmer3R USB-C. A different protocol, not a subset |
| [SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) | Live data packets: layout, the channel registry, per-platform channel order, encodings, raw-to-physical conversion |
| [SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md) | The on-card layout: directory structure, the binary file header, sample records, `sdlog.cfg`, the calibration file |
| [SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md) | Button event markers and the TTL input: the gestures, the timer capture, and the event file recorded beside each data file |
| [SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md) | Shimmer3R audio recording while logging: the modes, the WAV and the fingerprint file beside each data file and their layouts, capture and analysis timing, the status bits and command |
| [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) | The 512-byte configuration image: full byte map, validation rules, defaults, and the InfoMem-to-SD-header mapping |
| [SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md) | Calibration in both its shapes, the 21-byte kinematic block, default seeds, and the conversion maths |
| [SHIMMER3R_SD_FILE_TRANSFER.md](SHIMMER3R_SD_FILE_TRANSFER.md) | Retrieving logged files over Bluetooth (Shimmer3R only) |
| [SHIMMER3R_FIRMWARE_UPDATE_BLUETOOTH.md](SHIMMER3R_FIRMWARE_UPDATE_BLUETOOTH.md) | Updating the firmware over Bluetooth Classic or BLE: the commands, replies, results and the host's sequence (Shimmer3R only, in development) |
| [SHIMMER3_TIMEKEEPING.md](SHIMMER3_TIMEKEEPING.md) | The three clocks, the UTC contract, and placing a recording on an absolute timeline |
| [SHIMMER3_SD_SYNC.md](SHIMMER3_SD_SYNC.md) | Multi-device synchronisation and how to apply the recorded offsets |
| [`Test/conformance/timestamp_unwrap.json`](../Test/conformance/timestamp_unwrap.json) | Machine-readable vectors for the timestamp-unwrap rule of [streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §2.1. Run your port against them; [`Test/host/crosscheck_timestamp_unwrap.py`](../Test/host/crosscheck_timestamp_unwrap.py) is the reference implementation |

## Device behaviour

| Document | What it covers |
|---|---|
| [SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) | Every LED state, the priority order, and a quick reference keyed on what the user sees |
| [SHIMMER3_BATTERY_AND_CHARGING.md](SHIMMER3_BATTERY_AND_CHARGING.md) | Charge bands and hysteresis, charger states, low-battery auto-stop |
| [SHIMMER3_POWER_MANAGEMENT.md](SHIMMER3_POWER_MANAGEMENT.md) | Switched rails, sleeping, what keeps a device awake |
| [SHIMMER3_GSR_AUTORANGE.md](SHIMMER3_GSR_AUTORANGE.md) | The four feedback resistors, auto-range switching, and the settling behaviour visible in the data |

## Hardware and production

| Document | What it covers |
|---|---|
| [SHIMMER3_EEPROM_MEMORY_MAP.md](SHIMMER3_EEPROM_MEMORY_MAP.md) | The CAT24C16 map: expansion-board identity, radio settings, the branding record |
| [SHIMMER3R_PERIPHERAL_ALLOCATION.md](SHIMMER3R_PERIPHERAL_ALLOCATION.md) | Which STM32U5 bus and peripheral instance serves which part |
| [SHIMMER3R_FACTORY_TEST_REPORT.md](SHIMMER3R_FACTORY_TEST_REPORT.md) | The self-test report format and the `S3R_TEST_nnnn` registry |

## Development

| Document | What it covers |
|---|---|
| [SHIMMER3_BUILD_AND_PROGRAMMING.md](SHIMMER3_BUILD_AND_PROGRAMMING.md) | Building both platforms, headless builds, programming routes, build-time symbols |
| [SHIMMER3_TEST_PROCEDURE.md](SHIMMER3_TEST_PROCEDURE.md) | What has to pass before a release: the host tests, the platform builds, the on-device suites, the bench matrix, and the sign-off list |
| [SHIMMER3_RELEASE_AND_VERSIONING.md](SHIMMER3_RELEASE_AND_VERSIONING.md) | Where the version lives, what a host sees, and what bumps when |

---

## Things that catch people out

A short index of the traps documented across this set, for anyone debugging
something that "should work".

| Symptom | Look at |
|---|---|
| Every channel after pressure decodes as garbage | Shimmer3 emits temperature-then-pressure; Shimmer3R emits pressure-then-temperature, and the widths differ — [streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §4.3 |
| Magnetometer Y and Z swapped | Shimmer3 with an LSM303DLHC emits X, **Z**, **Y** — [streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §4.1 |
| Calibrated values out by orders of magnitude | Bias and sensitivity are **big-endian** — [calibration](SHIMMER3_CALIBRATION.md) §3.1 |
| Gyro range reads wrong by 16x on Shimmer3R | The range's high bit is in configuration byte 130 — [InfoMem](SHIMMER3_CONFIGURATION_INFOMEM.md) §4.1 |
| Low-noise and wide-range accel calibrations swapped | The SD header order is not the InfoMem order — [calibration](SHIMMER3_CALIBRATION.md) §4.2 |
| A written configuration reads back different | The firmware silently corrects illegal combinations — [InfoMem](SHIMMER3_CONFIGURATION_INFOMEM.md) §10 |
| Device not discoverable over classic Bluetooth | The EEPROM radio-enable bits, which nothing corrects — [EEPROM](SHIMMER3_EEPROM_MEMORY_MAP.md) §4.2 |
| Timestamps wrong by the local UTC offset | The real-world clock is **UTC** — [timekeeping](SHIMMER3_TIMEKEEPING.md) |
| A recording reads minutes or hours longer than it ran, in exact multiples of 512 s | A never-stamped record (`00 00 00` away from the wrap), counted as a wrap — [streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §2.1 |
| A Bluetooth stream loses exactly 2 s after a dropout of about that length | A reorder window sized as a fraction of the modulo reads a wrap-spanning gap as a reordered packet — [streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §2.1 |
| One late packet costs 512 s, and the sample after it costs another | The rollover test compares unwrapped values instead of modular distances — [streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §2.1 |
| A Shimmer3R recording cannot be placed in absolute time | The RTC-diff bytes are repurposed on Shimmer3R — [SD card](SHIMMER3_SD_CARD_FORMAT.md) §3.3 |
| No sync offset recorded for a node | The first sync round is deliberately discarded — [SD sync](SHIMMER3_SD_SYNC.md) §4.3 |
| Repeated identical GSR samples | The 80 ms settling hold after a range change — [GSR](SHIMMER3_GSR_AUTORANGE.md) §5.1 |
| Zeros or unpowered noise on GSR / PPG / bridge / skin temp, with the IMU channels fine | The expansion-power bit is off, and no firmware rule derives it — [InfoMem](SHIMMER3_CONFIGURATION_INFOMEM.md) §10.7 |
| ExG millivolts exactly 2x too large in 16-bit mode | The 16-bit word is bits 22:7 of the 24-bit conversion, so the denominator needs a factor of 2 — [streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §7.5 |
| Shimmer3R ADC or battery millivolts 4x too small | The channel is 12-bit at 3.0 V; the div-by-four belongs to the MCU's own VBAT debug channel — [streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §7.2, [battery](SHIMMER3_BATTERY_AND_CHARGING.md) §1 |
| Skin temperature does not stream although its bit is set | GSR or ExG holds the shared ADC input, and the force-on yields to them — [InfoMem](SHIMMER3_CONFIGURATION_INFOMEM.md) §10.2 |
| Uncalibrated magnetometer reads about 3x high, X and Y swapped, on a Shimmer3 | LSM303AH boards are clamped to mag range 0, whose default seed up to v1.01.009 carries the LSM303DLHC's ±8.1 Ga values; later firmware seeds and repairs it (DEV-995) — [calibration](SHIMMER3_CALIBRATION.md) §6.1 |
| `GET_ALT_ACCEL_CALIBRATION` returns 21 zeros after a successful write | On Shimmer3 up to v1.01.009 those two blocks are write-only; later firmware answers them (DEV-996) — [calibration](SHIMMER3_CALIBRATION.md) §4.1 |
| VBATT is not the last channel on a Shimmer3R | An SR48-6.0 uses the MCU ADCs, which are configured first — [streaming](SHIMMER3_STREAMING_DATA_FORMAT.md) §4.2 |
| GSR values out by a large constant factor | The range-pin reversal flag — [GSR](SHIMMER3_GSR_AUTORANGE.md) §2 |
| Solid red LED and no battery indication | The host `TOGGLE_LED` override, which stays until the host sends it again or the device resets — [LEDs](SHIMMER3_LED_FEEDBACK.md) §4 |
| A newer command gets no response at all | Older firmware ignores unknown opcodes rather than NACKing — [versioning](SHIMMER3_RELEASE_AND_VERSIONING.md) §6 |
| `sdlog.cfg` edit reset unrelated settings | Parsing starts from a blank configuration; the file is authoritative — [SD card](SHIMMER3_SD_CARD_FORMAT.md) §5.2 |
| A Shimmer3 file is missing a run of consecutive samples at roughly every block boundary | Older Shimmer3 firmware had one SD write buffer and dropped records while it waited for the card — [SD card](SHIMMER3_SD_CARD_FORMAT.md) §4.1 |
| A Shimmer3R SD log loses one run of samples about 1 s in at 1024 Hz, often after files were deleted from the card over USB | The file opened after sampling had started, and a slow open overflowed the packet ring; a log that starts sensing now opens first (DEV-1098) — [SD card](SHIMMER3_SD_CARD_FORMAT.md) §4.3, §7.1 |
| Records decode correctly at the start of a Shimmer3 file and drift into nonsense | Blocks are not 512 bytes, and a 9-byte sync offset leads each one when the trial has sync enabled — [SD card](SHIMMER3_SD_CARD_FORMAT.md) §2.1 |
| Headless Shimmer3R build fails with `no file system for scheme: C` | `-import` needs backslashes — [build](SHIMMER3_BUILD_AND_PROGRAMMING.md) §5.1 |
| Shimmer3 Release configuration will not build | Fixed: it now matches Debug apart from its `-O2` optimisation, and releases now ship from **Release** — [build](SHIMMER3_BUILD_AND_PROGRAMMING.md) §4.2 |
| Arithmetic correct on Shimmer3R, wrong on Shimmer3 | The MSP430's `int` is 16 bits, so `uint8 * 3600` overflows where `uint8 * 32768` does not. Host tests cannot see it — [test procedure](SHIMMER3_TEST_PROCEDURE.md) §3.2 |
| A unit halts at boot flashing yellow at 5 Hz | The radio never came up: the baud ladder exhausted and the firmware parked in LPM3. Usually a radio-firmware version the bring-up does not handle — [test procedure](SHIMMER3_TEST_PROCEDURE.md) §5.1 |
| A unit boots but the radio behaves oddly under load | The module was not recognised, so it runs as `BT_FW_VER_UNKNOWN` and every version-gated decision is a guess — [test procedure](SHIMMER3_TEST_PROCEDURE.md) §5.1 |

## No Shimmer3/3R counterpart, by design

Two Verisense documents describe mechanisms this platform pair does not have.
They are listed here so nobody looks for the equivalent:

| Verisense document | Why there is no counterpart |
|---|---|
| `VERISENSE_FLASH_STORAGE_MEMORY_ALLOCATION` | Verisense manages raw NAND in banks; Shimmer3/3R use FAT on a removable SD card — see [SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md) |
| `VERISENSE_PAYLOAD_LOOKUP_TABLE` | The lookup table indexes those raw banks. FAT directory entries serve the same purpose here |

## Conventions

- **S3** means Shimmer3, **S3R** means Shimmer3R. Where a document says
  "both", the behaviour is identical on the two generations.
- Byte offsets are zero-based. Bit numbering follows the firmware structs: bit
  0 is the least-significant bit.
- Endianness is stated per field, because it is **not** consistent across this
  firmware — the sampling rate is little-endian while the configuration time
  and both experiment lengths are big-endian, in the same configuration block.
- These documents describe **LogAndStream**. BtStream and SDLog used related
  but not identical layouts.

## Contributing

- The firmware is the authority. Where the Java driver and the firmware
  disagree, the firmware wins and the disagreement is worth documenting.
- Trace every claim to a file and a symbol.
- Put anything you could not confirm under
  **Still unverified / not found in code** rather than guessing. That section
  is as valuable as the rest.
- Update the **Verified against** block when you re-check a document against a
  newer revision.
- This is a public repository: no ticket identifiers in document bodies.
  Ticket references belong in commit messages.
