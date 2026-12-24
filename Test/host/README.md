# Host tests

Everything about this library that can be checked without an MCU.

```sh
make                 # build and run everything (~10 s)
make platform-check  # compile every host-clean module for BOTH MCUs
make test_rtc        # one suite, both platform builds
make clean
```

CI runs this same Makefile (`.github/workflows/host-tests.yml`), so a suite that
passes locally passes there, and adding a suite here adds it to CI.

The release procedure these sit inside is
[`docs/SHIMMER3_TEST_PROCEDURE.md`](../../docs/SHIMMER3_TEST_PROCEDURE.md).

## Why bother, when the device is right there

Three kinds of fault are cheap here and expensive or impossible on a bench:

- **Interleavings you cannot ask hardware for.** The DEV-1023 field fault needed
  an SD write to delay a gather past a fail-safe, in a particular order. Here it
  is a handful of function calls.
- **Inputs you do not have.** Asserting the BMP581 revision gate across its
  boundaries needs eight PCB revisions on the desk, some of which were never
  built in quantity. Here each one is three bytes.
- **Ranges too large to walk.** `test_rtc` converts every day from 2000 to 2099
  in both directions, which covers the leap-year rule and all twelve month
  lengths in a few milliseconds.

## What is here

| File | |
|---|---|
| `Makefile` | The runner. Suite lists at the top; add yours there |
| `host_test.h` | `expectU` / `expectX` / `expectStr` / `expectTrue`, and the tally |
| `host_stubs.{c,h}` | The PC "platform" — see below |
| `stubs/` | Headers the consuming firmware owns. `stubs/README.md` explains each |
| `test_*.c` | The suites |
| `crosscheck_*.py` | Comparisons against references that share no code with the firmware |
| `check_weak_decls.py` | Fails if any header declares a function weak (`make weak-decls`). `test_platform_seam.c` is the link-time half of the same rule |

Two of them are the odd ones out: they need no compiler and no binary, so they
run from a bare checkout.

`crosscheck_host_constants.py` (`make host-constants`) compares the firmware
headers against the protocol document and the Python host reference in
`Extras/` — see `docs/SHIMMER3_TEST_PROCEDURE.md` §6.

`crosscheck_timestamp_unwrap.py` (`make timestamp-unwrap`) is the reference
implementation of the host timestamp-unwrap rule
([SHIMMER3_STREAMING_DATA_FORMAT.md](../../docs/SHIMMER3_STREAMING_DATA_FORMAT.md)
§2.1), and recomputes every expectation in
`Test/conformance/timestamp_unwrap.json` from it. Nothing in the firmware
unwraps that counter — hosts do — so this is the one check here whose subject
lies outside this repository entirely. The Java, C#, Python and TypeScript APIs
all run that same vector file, which is what stops four implementations of one
wire format drifting apart again. It also regenerates the vectors (`--write`)
and emits them as a C# array (`--emit csharp`) for a host whose test project
cannot load a data file.

Between them, those two are the only automated checks in the repository that
look at host compatibility at all.

Both also run on Windows, where there may be no `make`: from this directory,
`python crosscheck_host_constants.py`. Every file the Python checks read is
UTF-8, and every read says so. Left to the locale, the same read decodes UTF-8
on Linux but the ANSI code page on Windows — cp1252 on most Western machines,
which cannot decode the protocol document. The `Makefile` therefore makes a
read that leaves the encoding to the locale an error on every platform (Python
3.10 and later), because CI's own locale is UTF-8 and would never show it.

## The platform seam

`log_and_stream_externs.h` declares what each platform firmware must implement.
Shimmer3 implements it against the MSP430 HAL, Shimmer3R against the STM32 HAL,
and `host_stubs.c` against nothing at all — **a third platform, for a PC**.

A module is host-testable exactly to the degree that it reaches the platform
through that contract. Anything that needs a new stub is telling you it reached
around the abstraction, which is worth knowing on its own.

Nothing in `stubs/` redefines a type, struct or constant from this repository.
Only the `log_and_stream_includes.h` aggregate is shadowed, and only to cut the
subsystems whose headers need firmware-side files that do not exist here. Every
struct layout a test sees is the firmware's own — a stubbed `gConfigBytes` would
drift from the real one and the tests would stay green while the device was
wrong.

## Two platforms, one library

This repository is a submodule of both `shimmer3-firmware` (MSP430) and
`shimmer3r-firmware` (STM32U5), and every change here ships to both.

The suites in the Makefile's `DUAL_PLATFORM_SUITES` (`test_rtc`,
`test_battery`, `test_boards`, `test_bt_reply`, `test_calibration`,
`test_calib_persist`, `test_platform_seam`, `test_dock_args`, `test_leds`,
`test_sd_cfg_file`, `test_sd_power` and `test_channel_rules`)
are therefore built and run **twice**, once with
`-DSHIMMER3` and once with `-DSHIMMER3R`. `make platform-check` goes further and compiles every host-clean module both ways
without running it. That is the cheapest check there is that a change has not
broken the platform you were not looking at.

## What this cannot check

**The host compiler's `int` is 32 bits. The MSP430's is 16.** An expression that
overflows on Shimmer3 is silently correct here, every time. Only the Code
Composer build catches that class of fault, which is why it is a release gate
and not something CI stands in for.

Also out of reach: peripherals, timing, power, radio, and anything that needs a
card in a slot.

## Adding a suite

1. `test_<module>.c`, wrapped in `#if defined(SHIMMER_HOST_TEST)`. **The guard
   is not optional** — both firmware projects compile every `.c` under this
   repository with no exclusions, and your file defines `main()`. Without it you
   get a duplicate-symbol link failure in the MSP430 *and* STM32 builds, which
   is a confusing thing to inflict on whoever hits it next.
2. Include `host_test.h`. Include `log_and_stream_includes.h` if the module
   needs the platform.
3. Add `SRC_test_<module>` and put the name in one of the suite lists in the
   `Makefile`. Prefer `DUAL_PLATFORM_SUITES` wherever the module contains any
   `#if defined(SHIMMER3...)`.
4. Call `hostStub_reset()` at the top of each case. The stub state and the two
   globals are file-scope and shared across a binary, so a case that does not
   reset inherits whatever the last one left — which is how a suite starts
   passing in one order and failing in another.

`docs/SHIMMER3_TEST_PROCEDURE.md` §9 lists the next modules worth covering and
what each needs first.
