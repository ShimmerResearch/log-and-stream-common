# log-and-stream-common

Shared C firmware library for Shimmer wearable sensor devices. This library provides the core logic for logging sensor data to an SD card and streaming data over Bluetooth, and is intended to be included as a submodule by platform-specific firmware projects (e.g. Shimmer3, Shimmer3R, Shimmer4 SDK).

## Overview

`log-and-stream-common` contains hardware-agnostic modules that handle the main firmware responsibilities of a Shimmer device:

- Sensor configuration, sampling, and calibration
- SD card data logging (data files, config files, headers, sync)
- Bluetooth UART streaming and dock USART communication
- Battery monitoring, LED indication, and button handling
- Real-time clock management and EEPROM access
- Task scheduling and boot sequencing
- A platform abstraction API for porting to different MCU targets

## Repository Structure

```
log_and_stream_common.c/h   – Top-level init and device lifecycle logic; defines shimmerStatus, batteryStatus
log_and_stream_definitions.h – Shared type definitions and macros
log_and_stream_globals.h     – Declares the global state (shimmerStatus, batteryStatus) for the firmwares' main.c
log_and_stream_externs.h     – External function declarations (implemented by platform)
log_and_stream_includes.h    – Convenience header that includes all modules

Audio/          – Shimmer3R audio recording files and the sound level
Battery/        – Battery voltage monitoring
Boards/         – Hardware revision detection and board-level helpers
Button/         – Button debounce and event handling
Calibration/    – Sensor calibration data management
Comms/          – Bluetooth UART and dock USART drivers
Configuration/  – Device configuration (shimmer_config)
CRC/            – CRC calculation utilities
EEPROM/         – EEPROM read/write abstraction
Events/         – Button and TTL input edges, and the event file beside each data file
GSR/            – Galvanic skin response sensor support
LEDs/           – LED state and blink management
Platform/       – Platform abstraction API (platform_api.h / platform_api.c)
RTC/            – Real-time clock access
SDCard/         – SD card management, data files, config files, and file headers
SDSync/         – SD card synchronisation over Bluetooth
Sensing/        – Peripheral sensor start/stop and polling coordination
TaskList/       – Cooperative task list for the main firmware loop
Test/           – LED state and factory test helpers; host/ host tests, hil/ the hardware-in-the-loop harness, conformance/ test vectors
Util/           – General utility functions
Extras/         – Python scripts and calibration tools
scripts/        – Firmware version management scripts
```

## Platform Abstraction

Hardware-specific behaviour is provided to the library via two mechanisms:

1. **Optional hooks** declared in `Platform/platform_api.h`, with weak default definitions in `Platform/platform_api.c`. Override the ones you need in your platform project with plain (non-weak) definitions, to supply tick counters, delays, hardware resets, GPIO setup, and peripheral initialisation checks. The weak attribute stays on the defaults only; on a prototype it would make your override weak as well.
2. **External function declarations** in `log_and_stream_externs.h` — these must be implemented by the platform firmware (e.g. board GPIO, UART drivers, RTC, ADC/I2C/SPI sensing, Bluetooth).

## Supported Platforms

The library is conditionally compiled for the following targets using preprocessor defines:

| Define | Platform |
|---|---|
| `SHIMMER3` | Shimmer3 (MSP430-based) |
| `SHIMMER3R` | Shimmer3R |
| `SHIMMER4_SDK` | Shimmer4 SDK |

## Documentation

Reference documentation lives in [`docs/`](docs/), written against the firmware
in this repository — so it is the authority for the byte layouts host software
must match, ahead of any host-side driver.

**[`docs/README.md`](docs/README.md) is the index**, and it opens with a
"things that catch people out" table that maps a symptom to the document and
section that explains it. Start there.

Twenty-three documents cover the firmware in five groups:

| Group | Documents |
|---|---|
| **Start here** | Architecture overview; board revisions |
| **Host integration** | Bluetooth protocol; dock protocol; streaming data format; SD card format; event channel; Shimmer3R audio; configuration (InfoMem); calibration; SD file transfer; timekeeping; SD sync |
| **Device behaviour** | LED feedback; battery and charging; power management; GSR range control |
| **Hardware and production** | EEPROM memory map; Shimmer3R peripheral allocation; Shimmer3R factory test report |
| **Development** | Build and programming; test procedure; release and versioning |

All but two carry a **Verified against** block naming the firmware revisions
their claims were read from; the event channel and Shimmer3R audio documents do
not have one yet. Most also carry a
**Still unverified / not found in code** section listing what could not be
confirmed from the source. Treat it as part of the content: it is where the
open questions are recorded rather than guessed at.

## Integration

Add this repository as a submodule in your firmware project:

```sh
git submodule add https://github.com/ShimmerResearch/log-and-stream-common
```

Then include `log_and_stream_includes.h` to pull in all module headers, and call `LogAndStream_init()` during your firmware boot sequence.

## Firmware Versioning

Version management is handled by the scripts in `scripts/`. See [`scripts/README_versioning.txt`](scripts/README_versioning.txt) for full details.

```sh
# Increment the patch version (default)
./scripts/increment_version.sh

# Increment minor or major
./scripts/increment_version.sh minor
./scripts/increment_version.sh major
```

## Code Style

C and H source files are formatted with **clang-format 18.1.8** (style defined in `.clang-format`, version pinned in `.clang-format-exclude`). Run `.githooks/install.sh` — or `.githooks\install.bat` on Windows — once per clone and each commit is formatted as it is made; a GitHub Actions workflow formats anything pushed without it. See `.githooks/README.md`.
