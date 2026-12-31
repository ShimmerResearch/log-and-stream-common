# Shimmer3R Factory Test Report

The on-device self-test that production uses to accept or reject a board: what
it runs, what the report looks like, what each test ID means, and how to read
the result bitmask.

> **Verified against** — the revisions these claims were read from. A pinned
> commit is a citation, not a claim of currency.
>
> - **Firmware:** `log-and-stream-common` @ `f3cf73e` —
>   `Test/shimmer_test.{h,c}`, `Test/shimmer_test_leds_states.c`.
> - **Platform firmware:** `shimmer3r-firmware` @ `a8f105e5` —
>   `Shimmer_Driver/hal_FactoryTest.{h,c}` (the test bodies, the
>   `S3R_TEST_*` bitmask and the report strings).
> - **Re-read at `shimmer3r-firmware` @ `a1ca4cb9` (v1.01.029):** the report
>   line prefix and the VRef example (§2), `S3R_TEST_0028`'s report lines and
>   the `lse_meas_result_t` codes (§5.3), and the Bluetooth module version
>   check (Appendix A), from `Shimmer_Driver/hal_FactoryTest.{h,c}` and
>   `hal_Board.h`. Only these claims were checked at this revision.
> - **`S3R_TEST_0015` (§5.8) and its row in Appendix A:** read from the
>   DEV-1867 change, `Shimmer_Driver/ADS7028_38/hal_ads7028_38.c`
>   (`ads7028_factoryTest()`) and `Shimmer_Driver/hal_FactoryTest.{h,c}`.

> **Shimmer3R focus.** The shared harness in `Test/shimmer_test.c` builds for
> both generations, but the test bodies and the `S3R_TEST_*` registry are in
> the Shimmer3R platform repository. Shimmer3's equivalents were not read for
> this document, except for the SD card identity lines (§5.5) and the CAT24C16
> line (§5.7), which both print.

**Source references:**

| Layer | File |
|---|---|
| Harness, targets, truncation | `Test/shimmer_test.c` |
| Test enums and result strings | `Test/shimmer_test.h` |
| LED state walkthrough | `Test/shimmer_test_leds_states.c` |
| Test bodies and ID registry | `shimmer3r-firmware` `Shimmer_Driver/hal_FactoryTest.{h,c}` |
| SD card identity lines and model table (§5.5) | `SDCard/shimmer_sd_card_id.{h,c}` |

---

## 1. Running a test

`ShimFactoryTest_setup(target, testToRun)` then `ShimFactoryTest_run()`, driven
by `TASK_FACTORY_TEST`.

### 1.1 Test suites

| Constant | Value | Runs |
|---|---:|---|
| `FACTORY_TEST_MAIN` | 0 | The full production suite |
| `FACTORY_TEST_LEDS` | 1 | LED exercise only |
| `FACTORY_TEST_ICS` | 2 | Integrated-circuit tests only |
| `FACTORY_TEST_LED_STATES` | 3 | Walk the operational LED states |
| `FACTORY_TEST_COUNT` | 4 | Count, not a suite |

### 1.2 Output targets

| Constant | Value | Destination |
|---|---:|---|
| `PRINT_TO_DEBUGGER` | 0 | SWD / debug console |
| `PRINT_TO_DOCK_UART` | 1 | Dock connector |
| `PRINT_TO_BT_UART` | 2 | Bluetooth link |

`ShimFactoryTest_sendReportImpl` is `__weak` with an empty default body, so a
platform that does not override it produces **no output at all** while still
computing the result bitmask.

## 2. Report format

The report is **plain text**, not a structured response:

```
//**************************** TEST START ************************************//
Firmware version: <FW_VERSION_STRING>
 - S3R_TEST_0003 - PASS: <daughter card id> (SRx-y-z)
 - S3R_TEST_0007 - PASS: VRef = 3001mV (2920-3080mV)
...
Overall Result = PASS
//***************************** TEST END *************************************//
```

The firmware version is emitted first, deliberately, so a captured report
records which build produced it.

Per-line format is ` - S3R_TEST_nnnn - <PASS|FAIL|WARNING>: <detail>`, with a
leading space and dash, and where a
measurement is involved the detail carries the value **and the accepted range**,
so a marginal result is visible without consulting a spec.

The overall line appears only for `FACTORY_TEST_MAIN` and `FACTORY_TEST_ICS`:

```
Overall Result = PASS
Overall Result = FAIL (0x00A0C008)
```

The hexadecimal value is the result bitmask (§4).

### 2.1 Truncation

`MAX_TEST_REPORT_LENGTH` is **128**. `ShimFactoryTest_sendReport` truncates any
longer string, then emits it.

> **Truncation is silent and lossy.** A string over 128 characters is cut with
> no marker, and because the harness emits one string per call rather than a
> line-oriented stream, a truncated string can glue what should have been two
> lines together in the captured text. A host parsing the report must tolerate
> a line that ends mid-sentence and a line that contains two `S3R_TEST_` tokens.

## 3. Result strings

| Constant | Text |
|---|---|
| `SELF_TEST_STR_PASS` | `PASS` |
| `SELF_TEST_STR_FAIL` | `FAIL` |
| `SELF_TEST_STR_EMPTY` | *(empty)* |
| `SELF_TEST_STR_CHIP_DETECTION` | ` - Chip not detected` |
| `SELF_TEST_STR_SIGNAL_ISSUE` | ` - Signal issue` |
| `SELF_TEST_STR_TEMPERATURE_ISSUE` | ` - Temperature issue` |
| `SELF_TEST_STR_DRDY_ISSUE` | ` - DRDY/INT issue` |
| `SELF_TEST_STR_UNKNOWN` | ` - Unknown` |

The suffixes distinguish *why* a chip test failed: absent from the bus, present
but producing bad data, a self-test temperature out of range, or a
data-ready/interrupt line not toggling.

> **`- Chip not detected` and `- Signal issue` point at different faults.** The
> first is a bus or power problem; the second means the part answered and its
> data was wrong. Do not treat them as the same reject category. One test uses
> the second for a power problem too: an ADS7028 without its analog supply still
> answers, so `S3R_TEST_0015` adds what was wrong after `Signal issue` (§5.8).

### 3.1 `S3R_TEST_0018` — why the ADXL371 self-test failed

The test starts the ADXL371's own self-test, which pushes the sensing element
with an electrostatic force for about 0.26 s, and compares the z-axis over the
first and last 50 ms. It passes if the two averages differ by more than 5 LSB
(ADXL371 datasheet Rev. A, "Self Test Procedure", p. 26-27). Two good sensors
moved it by 28 to 34 LSB. When the self-test doesn't run properly, a second line
gives the reason:

```
 - S3R_TEST_0018 - FAIL: ADXL371 - Signal issue
 - ADXL371 self-test: did not start
```

| `S3R_TEST_0018` line ends | Reason line | Meaning |
|---|---|---|
| `Signal issue` | *(none)* | The self-test ran, but the z-axis moved 5 LSB or less |
| `Signal issue` | `did not start` | `ST_DONE` never cleared within 1 s of starting the self-test |
| `Signal issue` | `started but did not finish` | `ST_DONE` cleared, but was not set again within 1 s |
| `Signal issue` | `finished too early` | Fewer than 32 samples arrived before `ST_DONE` was set, too few for two separate averages. About 81 is normal |
| `DRDY/INT issue` | `no new sample (DATA_RDY stayed low)` | 50 ms passed without a new sample. The test polls the chip's status register, so this isn't about the interrupt pin |
| `Chip not detected` | *(none)* | No answer, or not an ADXL371's. No self-test was tried |

> **On firmware up to v1.01.032 the report can stop after `S3R_TEST_0017`
> instead (DEV-1869).** The firmware could take an `ST_DONE` left over from an
> earlier self-test as the end of the new one, and crash on the next step. The
> unit then drops off USB until its power is cut. It isn't a sign of a faulty
> ADXL371: run the report again, on later firmware if there is any.

> **On firmware up to v1.01.032 a PASS doesn't prove that the sensor moved
> (DEV-1870).** That firmware read the signed z-axis as unsigned, so a small
> negative reading counted as about 4095. A sensor that didn't move could pass,
> mostly when its z-axis read close to 0 g or below. To check such a unit, run
> the report again on later firmware.

> Read from the DEV-1869 and DEV-1870 changes to `shimmer3r-firmware`,
> `Shimmer_Driver/ADXL371/hal_adxl371.c` (`adxl371_self_test()`).

## 4. Test ID registry

`shimmerStatus.testResult` is a 32-bit mask. **Bit position is
`testNumber - 1`**, so `S3R_TEST_0003` is bit 2 (`0x00000004`).

| ID | Bit | Mask | Subsystem |
|---|---:|---|---|
| `S3R_TEST_0003` | 2 | `0x00000004` | Shimmer model set in EEPROM |
| `S3R_TEST_0007` | 6 | `0x00000040` | MCU VRef |
| `S3R_TEST_0008` | 7 | `0x00000080` | MCU VCore |
| `S3R_TEST_0009` | 8 | `0x00000100` | MCU VBatt pin |
| `S3R_TEST_0010` | 9 | `0x00000200` | MCU temperature |
| `S3R_TEST_0011` | 10 | `0x00000400` | Battery voltage |
| `S3R_TEST_0012` | 11 | `0x00000800` | Battery charger chip |
| `S3R_TEST_0013` | 12 | `0x00001000` | SD card |
| `S3R_TEST_0014` | 13 | `0x00002000` | Bluetooth module |
| `S3R_TEST_0015` | 14 | `0x00004000` | SPI1 — ADS7028 external ADC |
| `S3R_TEST_0016` | 15 | `0x00008000` | SPI1 — LSM6DSV |
| `S3R_TEST_0017` | 16 | `0x00010000` | SPI1 — BMP390 |
| `S3R_TEST_0018` | 17 | `0x00020000` | SPI1 — ADXL371 |
| `S3R_TEST_0019` | 18 | `0x00040000` | SPI2 — LIS3MDL |
| `S3R_TEST_0020` | 19 | `0x00080000` | SPI2 — LIS2DW12 |
| `S3R_TEST_0021` | 20 | `0x00100000` | SPI3 — ADS1292R (ExG) |
| `S3R_TEST_0022` | 21 | `0x00200000` | I2C1 — LIS2MDL |
| `S3R_TEST_0023` | 22 | `0x00400000` | I2C1 — CAT24C16 |
| `S3R_TEST_0024` | 23 | `0x00800000` | I2C4 — CAT24C16 or GSR rig |
| `S3R_TEST_0025` | 24 | `0x01000000` | GSR signal |
| `S3R_TEST_0026` | 25 | `0x02000000` | Microphone |
| *(0027)* | — | — | **LED visual check — no bit** |
| `S3R_TEST_0028` | 27 | `0x08000000` | MCU LSE crystal frequency error |

> **The numbering has gaps, and they are load-bearing.** Tests 1, 2, 4, 5 and 6
> are not defined in the current firmware, and **27 is deliberately skipped**.
> The source comment explains why: shipped reports already carry the heading
> "LED test (S3R_TEST_0027)" as a visual check with no pass/fail bit, and
> renumbering would break comparison against archived reports. **Do not close
> the gaps.** A new test takes the next unused number, not a vacated one.

> **`S3R_TEST_0027` produces a report line but never sets a bit.** A report can
> therefore say `Overall Result = PASS` while the LED check was never actually
> confirmed by anyone — it is an operator's visual judgement, not a measurement.

### 4.1 Decoding a failure mask

`Overall Result = FAIL (0x00A0C008)`:

| Bit | Mask | Test |
|---:|---|---|
| 3 | `0x00000008` | *(no test at bit 3 — see below)* |
| 14 | `0x00004000` | `S3R_TEST_0015` ADS7028 |
| 15 | `0x00008000` | `S3R_TEST_0016` LSM6DSV |
| 21 | `0x00200000` | `S3R_TEST_0022` LIS2MDL |
| 23 | `0x00800000` | `S3R_TEST_0024` I2C4 |

> Bit 3 corresponds to test 4, which is not defined. A set bit with no
> corresponding test means either an older firmware produced the report or a
> test was removed — check the firmware version line.

## 5. Notable tests

### 5.1 `S3R_TEST_0003` — model set in EEPROM

Passes when the daughter-card identity is set, failing with
`FAIL: not set` otherwise. See
[SHIMMER3_EEPROM_MEMORY_MAP.md](SHIMMER3_EEPROM_MEMORY_MAP.md) §3.

A pass prints the board's name and its SR number, revision and internal
revision, e.g. `S3R_TEST_0003 - PASS: Shimmer3R GSR+ (SR48-8-2)`. The Shimmer3R
reuses the Shimmer3's board IDs (SR48 is the GSR+ on both), so the platform
half of the name comes from the hardware ID, not the board ID. Firmware built
before that was done printed the Shimmer3 name for the same board
(`PASS: Shimmer3 GSR+ (SR48-8-2)`), so a report reading "Shimmer3" from an
older build is still a Shimmer3R: its `S3R_TEST_` numbering says so. A
Shimmer3's own report is unchanged.

An unset model makes several later tests report "not applicable for this model"
rather than failing, so **this test failing invalidates much of the rest of the
report**.

### 5.2 `S3R_TEST_0024` and `S3R_TEST_0025` — the test rig dependency

`0024` looks for a test rig on I2C4 — either a second CAT24C16 or a GSR
fixture. `0025` tests the GSR signal path through that fixture.

When no rig is detected, both fail together, with `0025` reporting
`FAIL: GSR - refer to S3R_TEST_0024`.

> **A GSR failure is very often a missing or unrecognised test rig, not a
> faulty board.** Always read `0024` before acting on `0025`. Both also report
> "not applicable for this model" on hardware without GSR, which is a pass, not
> a skip to investigate.

### 5.3 `S3R_TEST_0028` — LSE crystal frequency

Measures the 32.768 kHz low-speed external oscillator against the 16 MHz
high-speed external reference and reports the error in **tenths of a ppm**,
alongside the limit and which load-capacitor revision the board carries:

```
 - S3R_TEST_0028 - PASS: 32k LSE vs 16M HSE error = -21.4 ppm (limit +/-35.0 ppm, HSE-fixed caps rev)
```

The limit is 35.0 ppm on boards with the HSE capacitor fix ("`HSE-fixed`") and
100.0 ppm on the deployed fleet before it ("`pre-fix`"), as Appendix A lists.
The sign is always printed. When the capture had to bridge gaps, `, rec L<n>
H<n>` follows the revision word.

When the measurement cannot be made it reports a distinct failure, naming the
cause and the captures seen per channel:

```
 - S3R_TEST_0028 - FAIL: 32k LSE vs 16M HSE error not measurable (LSE not ready, L 0/<n> H <n>/<n>)
```

| Code | Meaning | Text in the report |
|---|---|---|
| `LSE_MEAS_OK` | Measured | |
| `LSE_MEAS_ERR_LSE_NOT_READY` | LSE oscillator not running | `LSE not ready` |
| `LSE_MEAS_ERR_HSE_NOT_READY` | 16 MHz reference not running | `HSE not ready` |
| `LSE_MEAS_ERR_TIMEOUT` | Capture stream never delivered | `timeout` |
| `LSE_MEAS_ERR_GAP` | Capture gap too long to reconstruct | `capture gap` |
| `LSE_MEAS_ERR_RANGE` | Implausible result, beyond ±10,000 ppm | `result out of range` |
| `LSE_MEAS_ERR_PARAM` | NULL output pointer (a firmware fault) | `bad parameter` |

> **This test exists because a real drift problem was traced to under-specified
> load capacitors**, and the report names the capacitor revision so a marginal
> result can be attributed to the board build rather than the crystal. See
> [SHIMMER3_TIMEKEEPING.md](SHIMMER3_TIMEKEEPING.md) §8.

> **"Not measurable" is not the same as "out of tolerance".** The six error
> codes distinguish a crystal that is running badly from one that is not
> running at all, or a reference that is missing — different faults with
> different fixes.

### 5.4 LED tests

`FACTORY_TEST_LED_STATES` calls `ShimLeds_testOperationalStates`, which steps
the device through the operational states so an operator can confirm each
state renders. It does not drive the LEDs itself: it sets the status flags for
each state and lets the normal state machine draw it.

`FACTORY_TEST_LEDS` is the simpler exercise: `led_test` stops the blink timer
and lights each LED colour in turn. Neither sets a result bit; both
are visual checks. See
[SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §7.

### 5.5 `S3R_TEST_0013` — SD card identity

> The lines are formatted in this repository, by `SDCard/shimmer_sd_card_id.c`,
> from the CID and sector count the platform supplies. Shimmer3R's caller is
> `sd_card_report_cid()` in `shimmer3r-firmware`
> `Shimmer_Driver/hal_FactoryTest.c`, newer than the platform revision pinned
> at the top of this document. The host tests in `Test/host/test_sd_card_id.c`
> pin the lines printed for every card in the table.

The SD card block names the card before its read/write test. As captured
from a Shimmer3R with an Integral 16 GB card:

```
SD Card:
 - Manufacturer: Integral, Manufacture Date=2025-09
 - Model: matches Integral UltimaPro 16GB INMSDH16G10-90U1
 - CID: MID=0x6F, OID=0x0303, PNM=SDABC, PRV=1.0, PSN=0xAA001102, Size=14.56GB
 - S3R_TEST_0013 - PASS: MCU read/write test
```

That card's MID, `0x6F`, is in no public list, and its OID bytes are
unprintable, so the OID prints in hex. The Manufacturer line names the brand
only because the firmware's table recognises the card.

Each line is a report write of its own and stays under 100 characters, so the
truncation of §2.1 cannot cut or join them.

**The CID line** holds the card's CID register, as defined in the SD
Association's Physical Layer specification:

| Field | Meaning |
|---|---|
| `MID` | Manufacturer ID: the SD Association's code for whoever made the card's controller or NAND |
| `OID` | OEM/application ID, 2 characters |
| `PNM` | Product name, 5 characters |
| `PRV` | Product revision, BCD `n.m` |
| `PSN` | Product serial number, 32 bits |
| `Size` | Capacity in GiB to two decimals, although it prints as `GB` |

The CID's manufacture date (MDT) is on the Manufacturer line, as year-month. An
`OID` or `PNM` with any unprintable byte prints in hex, two digits a byte:
`OID=0x0303`, `PNM=0x5344000000`. The text forms are 2 and 5 characters and the
hex forms 6 and 12, so a parser can tell them apart.

**The Manufacturer line** names the brand of a card the firmware recognises.
Otherwise it names the company the MID is assigned to, from a short list, or
prints `Unknown (0xNN)`. Its shape is the one older firmware printed, which host
parsers already read, except that v1.01.025 and earlier ran the size into the
name (`Manufacturer: SanDisk7.45GB, ...`).

**The Model line** prints `matches <brand> <part>` when the card's MID, OID,
PNM and nominal capacity equal a row of the table (`sdCardModels` in
`SDCard/shimmer_sd_card_id.c`). Otherwise it prints `not recognised`. Nominal
capacity is the smallest power of two GB (10^9 bytes) that holds the card, so a
7.95 GB card is 8.

> **The MID is not the brand.** Most microSD brands sell cards made by others,
> and those cards report the maker's MID or a code that is in no public list.
> Their CIDs can also carry placeholder names (`SDABC`, `00000`), impossible
> dates, and serials that count up from 1. Two cards of one part number, bought
> together, have carried two different MIDs. So:
> - "matches" means the ID matches the card recorded for that part, not that the
>   card is that part. A generic ID, such as Phison `PH`/`SD08G`, fits other
>   brands' cards too.
> - To confirm that a unit carries the approved card, compare `MID`, `OID`,
>   `PNM`, `PRV` and the size with the values recorded for that card, not the
>   brand text.
> - `PSN` does not identify an individual card for every model.

If the card failed to initialise (`hsd1.Instance` is NULL), the block prints
` - CID: unavailable (card not initialised)` instead, with no Manufacturer or
Model line, rather than decoding a stale CID.

A docked unit power-cycles and re-initialises the card before reading it
(`Board_sd2Mcu`). A unit on USB-C alone reads the CID from the card's last
initialisation, which is normally at boot. To read a different card, swap it
with the unit switched off.

**Shimmer3** prints the same three lines, through the same module, in its
`SD Card:` block. Its SD driver (`shimmer3-firmware`
`Shimmer_Driver/FatFs/mmc.c`) reads the CID and the card's size each time it
initialises the card, and the report prints that copy, because a docked
Shimmer3 cannot reach its card:

- **Undocked**, the lines follow the read/write test, which initialises the
  card if needed, so they are the current card's:
  ```
  SD Card:
   - PASS: SD card detected
   - Manufacturer: ..., Manufacture Date=...
   - Model: ...
   - CID: ...
   - PASS: SD card read/write test
  ```
- **Docked**, they come before the line saying the test cannot run docked, and
  they are from the card's last initialisation: at an undocked boot, or at the
  last undock. A card changed while docked shows the previous card's lines
  until the unit is undocked.
- A unit that has not been undocked since it booted docked prints
  ` - CID: unavailable (not read since boot, undock to read it)`. If the last
  initialisation, or the read, failed, it prints
  ` - CID: unavailable (card not initialised)`.

### 5.6 `S3R_TEST_0026` — microphone

The test runs the PDM microphone through the ADF at decimation 64 and gain −8
(DEV-1154) for about 0.3 s. It skips the first 64 DMA blocks while the mic
starts and the filters settle, then gives:

| Report line | Meaning |
|---|---|
| `PASS` | Samples arrived and at least one was non-zero |
| `FAIL: Test buffer is empty` | No samples after the skip, or every sample zero |
| `FAIL: <ADF error>` (overflow, RSF overrun, clock absence, saturation, DMA) | 500 or more ADF error interrupts after the skip; the line names the error flag. Several flags at once print `FAIL: Unknown Error Code` |
| `FAIL: Microphone busy recording` | Audio recording owned the microphone, so the test did not run (DEV-99) |

> **Since DEV-99 the capture goes through `Shimmer_Driver/hal_Audio.c`,** which
> also serves audio recording, one at a time. The steps and results above are
> unchanged from before. A mic test while a recording runs is refused rather
> than restarting the ADF under it.

### 5.7 `S3R_TEST_0023` — CAT24C16 EEPROM

`CAT24C16_test()` (`EEPROM/cat24c16.c`) uses EEPROM bytes 16-143 as scratch.
It backs them up, writes an incrementing pattern over them three times, offset
by the pass number so that every byte differs from the last pass's, reading
each back, then writes the backup back and reads that back too. Those bytes are host
offsets 0-127 of the daughter-card memory commands, so a host may have stored
data there. See
[SHIMMER3_EEPROM_MEMORY_MAP.md](SHIMMER3_EEPROM_MEMORY_MAP.md) §2.1.

| Report line | Meaning |
|---|---|
| `PASS: CAT24C16` | Every pass read back what it wrote, and the backup is back |
| `FAIL: CAT24C16 - Read failed` | The backup could not be read. Nothing was written |
| `FAIL: CAT24C16 - Write failed` | A test write failed. The backup is back |
| `FAIL: CAT24C16 - Read-back failed` | A read-back failed. The backup is back |
| `FAIL: CAT24C16 - Read-back mismatch` | A read-back differed from what was written. The backup is back |
| `… - bytes 16-143 not restored` | Added to any of the above, or on its own after `CAT24C16`, when the backup could not be written back in three tries. Those bytes now hold test data |

> **Before DEV-1494 a failed test returned without putting the backup back**,
> so every `FAIL` line other than `Read failed` left test data in bytes 16-143.
> A unit tested on older firmware that ever failed `0023` may still hold it.
> The old firmware also wrote the same pattern on all three passes. From
> DEV-1494 until DEV-1496 the patterns were random.

**Shimmer3** runs the same test, from DEV-1496 the same code, and from DEV-1495
prints the same lines in its `I2C:` block. The reasons come from
`CAT24C16_testFailReason()` on both. They have no test ID, because Shimmer3 has
no test registry (see the last section): ` - FAIL: CAT24C16 - Write failed`,
and so on. Before DEV-1495 it printed only
`PASS: CAT24C16` or `FAIL: CAT24C16`, and a failed test left test data in
bytes 16-143, as on Shimmer3R before DEV-1494.

### 5.8 `S3R_TEST_0015` — ADS7028 external ADC

Runs on every Shimmer3R model except SR48-6-0, which has no ADS7028. Three
checks, in order:

1. **Detection.** `SYSTEM_STATUS` reads as it does after a power-up (`0x81`),
   ignoring its brown-out flag (BOR, bit 0).
2. **Conversion.** The chip converts its channel 7 ten times over about 100 ms,
   and the MCU's own ADC reads the battery beside each one. Both inputs are the
   same buffered half-battery signal, and both ADCs use the same 3.0 V sense
   rail as their reference, so on a good board the two averages differ only by
   the ADCs' own errors. They must agree within 5 %.
3. **Power.** The test clears BOR before the conversions. Afterwards BOR must
   still be clear and the channel selection still as written: a chip whose
   supply dropped out comes back with BOR set and its registers at their
   defaults.

| Report line | Meaning |
|---|---|
| `PASS: ADS7028 (battery 4186mV, expected 4182mV)` | All three passed. The first voltage is from the ADS7028, the second from the MCU; both are battery voltages, twice what the pins see |
| `FAIL: ADS7028 - Chip not detected` | No answer, or not an ADS7028's. No conversion was tried |
| `FAIL: ADS7028 - Signal issue: analog supply/conversion (battery 4970mV, expected 4202mV)` | The chip answers, but its readings are wrong. Check its AVDD pin first: AVDD is also the reference, so an open one leaves the reference low and the chip reads **high** |
| `FAIL: ADS7028 - Signal issue: supply lost during test (battery …, expected …)` | The chip lost power or its settings part-way. The voltages are not meaningful |

> **Read `S3R_TEST_0007` and `S3R_TEST_0011` first.** The expected value is the
> MCU's own reading, so a fault in the MCU's battery path or reference fails
> `0015` as well, with a good ADS7028.

> **Disconnect the ADC test rig, the one that drives the expansion inputs,
> before running this test.** On a board whose AVDD pin is open, the rig's
> signals seem to power the chip in part, so its readings and the failure
> reported change from run to run. In ten runs on two such boards, all with
> the rig connected, two runs did not detect the chip and the other eight read
> from 46 % low to 24 % high. All ten failed, but the closest was 16 % out, and
> a run could land inside the 5 % limit and pass. This is not the rig that
> `S3R_TEST_0024` looks for (§5.2), which that test needs.

> **Before DEV-1867 this test read `SYSTEM_STATUS` once and printed only
> `PASS: ADS7028`.** A board with the ADS7028's AVDD pin open passed, because
> the chip was powered through its other pins. On the unit that showed this it
> read 18 % high. A `PASS` line without voltages says the chip answered, and
> nothing about its readings. GSR, strain and the expansion ADC channels all
> come from this chip.

> **The voltages are not labelled `VBatt`.** Host parsers name a line by the
> first test name they find in it, and look for `VBatt =` (`S3R_TEST_0011`)
> before `ADS7028`.

## 6. Host capture

Over Bluetooth the report arrives as a stream of text chunks, not one message.
A host must:

1. Accumulate chunks until the `TEST END` banner.
2. Decode as UTF-8 with a **streaming** decoder — a multi-byte sequence can
   split across chunks.
3. Tolerate lines split across chunks, and lines glued together by the
   128-character truncation of §2.1.
4. Parse `Overall Result` for the mask, and the per-line `S3R_TEST_nnnn` tokens
   for detail.
5. Match the SD card's identity lines (§5.5) by their prefixes,
   ` - Manufacturer:`, ` - Model:` and ` - CID:`. They carry no `S3R_TEST_` token.

> **Do not parse by fixed line count or fixed offsets.** Lines are conditional
> on the model, on rig presence, and on which suite was run.

## Appendix A. Acceptance limits (Shimmer3R)

Constants from `Shimmer_Driver/hal_FactoryTest.h` at the pinned revision. The
report prints the limit next to each measurement, so a captured report is
self-describing; this table is for reading the source or planning a change.

| Measurement | Lower | Upper | Notes |
|---|---|---|---|
| ADC reference (`VREF`) | `VREF_EXTERNAL_SUPPLY_MV − 80` | `+ 80` | 3000 mV on product hardware, 3300 mV on the Nucleo build (`hal_Board.h`) |
| MCU core voltage (`VCORE`) | 900 mV | 1800 mV | measured on ADC4's `VCORE` channel |
| `VBATT` pin (1.8 V regulator boards) | 1710 mV | 2200 mV | Asymmetric: healthy boards read high when warm and on USB (1924 mV seen at 36 °C), never low. Allows for the ÷4 VBAT bridge's ±5 % error (DEV-1113) |
| `VBATT` pin (SR48-6-0, 1.9 V regulator) | 1850 mV | 1950 mV | |
| MCU die temperature | 10 °C | 40 °C | |
| Battery voltage | 2980 mV | 4750 mV | |
| ADS7028 battery reading against the MCU's | −5 % | +5 % | `TEST_TOLERANCE_ADS7028_VBATT_PERCENT`, of the MCU's reading (§5.8) |
| IMU temperature | 10.0 °C | 40.0 °C | `−1.0` is the invalid marker |
| LSE (32.768 kHz) error, HSE-cap-fixed boards | | 35.0 ppm | stored ×10 (`350`) |
| LSE error, deployed-fleet boards | | 100.0 ppm | stored ×10 (`1000`); applies below the HSE-cap-fix revision |
| GSR test-rig resistors | ±7 % / ±8 % | | two tolerance bands selected per range |
| Bluetooth module firmware | `"v01.04.18.18"` (`TEST_BT_MODULE_FW`) or `"v01.04.16.16"` (`TEST_BT_MODULE_FW_LEGACY`) | | substring match (`strstr`) in the module's version string; either passes |
| LED step delay | 2000 ms | | visual check pacing, not a limit |

The GSR and alternate-EEPROM tests talk to the test rig over `I2C4`
(`hi2c4`), which is otherwise unused by the application.

## Still unverified / not found in code

- **Tests 1, 2, 4, 5 and 6.** Not defined in the current firmware. Whether they
  existed historically, and what they covered, is not determinable from the
  present source — which matters when reading an archived report whose mask has
  those bits set.
- ~~The Shimmer3 test registry~~ — resolved: Shimmer3 has **no numbered
  registry and no pass/fail mask**. `hal_run_factory_test`
  (`Shimmer_Driver/5xx_HAL/hal_FactoryTest.c`) runs a fixed free-text sequence:
  model, MCU details, SD card, Bluetooth module, I2C, SPI (for `MAIN` and
  `ICS`), then the LED sequence (for `MAIN` and `LEDS`). A Shimmer3 report is
  parsed by reading the text, not by decoding bits.
- ~~Per-test acceptance limits~~ — resolved: tabulated in the appendix below
  from `Shimmer_Driver/hal_FactoryTest.h`.
- **Whether `FACTORY_TEST_LEDS` and `FACTORY_TEST_ICS` are used in production**
  or only `FACTORY_TEST_MAIN`. The suites exist; which the production script
  invokes was not established.
- **Which suite the production script invokes.** The *mechanism* is resolved:
  over the dock, `UART_SET` with component `UART_COMP_TEST` (`0x0B`) and the
  property byte equal to the suite index (`< FACTORY_TEST_COUNT`) calls
  `ShimFactoryTest_setup(PRINT_TO_DOCK_UART, suite)`, queues
  `TASK_FACTORY_TEST` and ACKs; the Bluetooth opcode does the same with the
  Bluetooth target. Which suite index the production fixture sends is a
  process fact, not a code fact.
- ~~`micTestResult_t`~~ — resolved: `{ const char *message; uint8_t
  selfTestResult; }` — the microphone self-test result byte paired with the
  report line to print for it. A formatting helper, not a data path.
