# Shimmer3 / Shimmer3R Battery and Charging

How the firmware measures the battery, classifies its charge and charging
state, reports both to a host, drives the status LED, and stops a trial when
the cell is nearly flat.

> **Verified against** — the revisions these claims were read from. A pinned
> commit is a citation, not a claim of currency.
>
> - **Firmware:** `log-and-stream-common` @ `ff242a6` —
>   `Battery/shimmer_battery.{h,c}` in full.
> - **Platform firmware:** `shimmer3-firmware` @ `2765ff4`;
>   `shimmer3r-firmware` @ `8f800952` — the ADC sampling and charger-chip
>   pin reads that feed `ShimBatt_updateStatus`.
> - **Cell capacities:** hardware facts, not in the firmware; recorded
>   2026-09-24.
> - **Byte 2 while undocked (§1, §3):** re-read at `log-and-stream-common` @
>   `e689112` — `ShimBatt_updateStatus`. It was already so at `ff242a6`.

> **How to read this document.** **S3** = Shimmer3 (MSP430); **S3R** =
> Shimmer3R (STM32U5). LogAndStream only.

**Source references:**

| Layer | File |
|---|---|
| Thresholds, state enums, the status struct | `Battery/shimmer_battery.h` |
| Classification, LED colours, auto-stop | `Battery/shimmer_battery.c` |
| LED priority and display | [SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §4.4 |
| Reporting to a host | [SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) |
| Configuration bits | [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §8 |

### The cell

Both platforms run from one rechargeable Li-ion cell. Its capacity is a
hardware fact the firmware does not hold — everything below works in raw ADC
counts and millivolts — so it is recorded here for anyone estimating battery
life, where it is the number everything else divides into.

| Platform | Capacity |
|---|---|
| S3 | **400 mAh** |
| S3, earlier units | 450 mAh |
| S3R | **400 mAh** |

S3 moved from its original 450 mAh cell to the 400 mAh one some years ago,
because the newer cell came with the certifications required. S3R uses that
same 400 mAh cell. The date of the change is not recorded here.

---

## 1. What is measured

Three inputs, all supplied by the platform layer to `ShimBatt_updateStatus`:

| Input | Meaning |
|---|---|
| `adc_battVal` | Raw ADC counts from the battery divider |
| `battValMV` | The same reading converted to millivolts |
| `lm3658sdStat1`, `lm3658sdStat2` | Two charger-chip status pins |

These are packed into `BattStatusRaw`, a three-byte union:

| Bytes | Field |
|---|---|
| 0-1 | `adcBattVal`, `uint16` |
| 2 | bit 7 `STAT2`, bit 6 `STAT1`, bits 5-0 unused |

**Those three bytes are what a host receives** in the battery status response
and over the dock — the raw counts and the raw charger pins, not the derived
classification. A host that wants the band or the charging state must apply the
rules below itself, or read the derived LED colour.

> **Byte 2 carries the charger pins only while docked or on USB.**
> `ShimBatt_updateStatus` copies `STAT1`/`STAT2` only when
> `LogAndStream_isDockedOrUsbIn()`; on every other read it writes
> `CHRG_CHIP_STATUS_UNKNOWN` (`0xFF`). So an undocked unit that is not on USB
> always reports byte 2 as `0xFF`, which maps to `CHARGING_STATUS_UNKNOWN`
> (§3).

> **The classification thresholds are in raw ADC counts, not millivolts.** Only
> the two error bounds (§3) are expressed in mV. Comparing a stored threshold
> against a millivolt reading will be wrong by whatever the divider and
> reference happen to be.

On Shimmer3 the platform conversion is, from `adc.c`:

```c
battValMV = (((uint32_t) raw * 3000) >> 12) * 2;   /* 3.0 V ref, 12-bit, x2 divider */
```

so counts convert at about 1.465 mV each, and the millivolt column in the
tables below is derived with that integer arithmetic.

**Shimmer3R measures it the same way**, in
`saveBatteryVoltageAndUpdateStatus` (`Shimmer_Driver/hal_adc.c:1214-1219`):

```c
battValMV = raw * VREF_EXTERNAL_SUPPLY_MV / 4095 * 2;   /* 3.0 V ref, 12-bit, x2 divider */
```

with `VREF_EXTERNAL_SUPPLY_MV` = 3000 on product hardware
(`Shimmer_Driver/hal_Board.h:52-56`; 3300 only on the Nucleo build). The macro
is `data * vref / fullScale` with `fullScale` = 4095 at `ADC_RESOLUTION_12B`,
which is what makes the two comparable at all.

They differ only in `4095` against the Shimmer3 shift's `4096`: one part in
4095, which is 2 mV at the top of the range and less below it. **The millivolt
columns in this document are within 2 mV for both generations**, and the two
agree exactly at some counts and differ by 2 at others — 2500 counts is 3662 mV
on both, while full scale is 5998 mV on Shimmer3 and 6000 on Shimmer3R. Treat
the columns as Shimmer3's arithmetic, good to 2 mV on a Shimmer3R; nothing in
§2 depends on a millivolt.

> **The ÷4 in `hal_adc.c` is not the battery.** It belongs to
> `ADC_CHANNEL_VBAT`, the STM32's own internal backup-supply monitor, which is
> read once for diagnostics alongside `VREFINT` and the die temperature sensor
> and multiplied by four to undo the on-chip divider
> (`Shimmer_Driver/hal_adc.c:655,686-690`, commented *"Vbatt channel is
> internally divided by 4"*). It lands in `adcDebugInfo->vBattPinMV` and never
> in a stream or a status byte. The battery the user charges reaches the ADC
> through the **board's** ×2 divider, on a different channel. An earlier version
> of this document read that comment as describing the battery measurement,
> which would put every reading at a quarter of its true value.

## 2. State of charge

Three bands, reported through `battStat`:

| Constant | Value |
|---|---:|
| `BATT_LOW` | `0x01` |
| `BATT_MID` | `0x02` |
| `BATT_HIGH` | `0x04` |

### 2.1 Thresholds with hysteresis

`ShimBatt_rankBattUndockedVoltage` uses **different thresholds depending on the
band it is currently in**, which is what gives the display its hysteresis:

| Constant | Counts | ≈ mV (Shimmer3) |
|---|---:|---:|
| `BATT_LOW_MAX` | 2618 | 3834 |
| `BATT_MID_MIN` | 2568 | 3760 |
| `BATT_MID_MAX` | 2767 | 4052 |
| `BATT_HIGH_MIN` | 2717 | 3978 |

Currently `BATT_MID`:

| Reading | New band |
|---|---|
| `< BATT_MID_MIN` (2568) | `BATT_LOW` |
| `< BATT_MID_MAX` (2767) | `BATT_MID` |
| otherwise | `BATT_HIGH` |

Currently `BATT_LOW`:

| Reading | New band |
|---|---|
| `< BATT_LOW_MAX` (2618) | `BATT_LOW` |
| `< BATT_MID_MAX` (2767) | `BATT_MID` |
| otherwise | `BATT_HIGH` |

Currently `BATT_HIGH`:

| Reading | New band |
|---|---|
| `< BATT_MID_MIN` (2568) | `BATT_LOW` |
| `< BATT_HIGH_MIN` (2717) | `BATT_MID` |
| otherwise | `BATT_HIGH` |

The overlaps are the point: leaving `BATT_LOW` upward requires 2618, but
entering it from `BATT_MID` requires dropping below 2568 — a 50-count dead
band that stops the indication flickering at a boundary.

> **A reading between 2568 and 2618 is ambiguous by design** — it can be either
> `LOW` or `MID` depending on where the device came from. A host cannot
> reproduce the band from a single raw reading without also knowing the previous
> band. This is why the raw counts, not the band, are what gets transmitted.

> **The hysteresis is asymmetric between the upper and lower boundaries.** The
> `LOW`/`MID` band has a 50-count overlap and the `MID`/`HIGH` band also 50
> counts, but the `HIGH` branch tests `BATT_MID_MIN` for the drop to `LOW`
> rather than `BATT_LOW_MAX` — so falling from `HIGH` straight to `LOW` uses a
> different threshold than falling from `MID` to `LOW`. The two paths agree in
> this case because both use 2568, but the code does not share the constant.

### 2.2 Initial state

`ShimBatt_resetBatteryUndockedStatus` sets the band to `BATT_MID` and
recomputes the LED. Starting mid-band means the first reading resolves cleanly
in either direction rather than being biased by an arbitrary starting point.

## 3. Charging state

`ShimBatt_rankBattChargingStatus` maps the two charger-chip status pins to a
`chargingStatus_t`.

The pins are read as one byte, `STAT2` in bit 7 and `STAT1` in bit 6, and the
chip encodes its state in the pair — **a low pin means the indicator is on**:

| Byte | Constant | STAT2 | STAT1 |
|---:|---|---|---|
| `0xC0` | `CHRG_CHIP_STATUS_SUSPENDED` | high (off) | high (off) |
| `0x80` | `CHRG_CHIP_STATUS_PRECONDITIONING` | high (off) | low (on) |
| `0x40` | `CHRG_CHIP_STATUS_FULLY_CHARGED` | low (on) | high (off) |
| `0x00` | `CHRG_CHIP_STATUS_BAD_BATTERY` | low (on) | low (on) |
| `0xFF` | `CHRG_CHIP_STATUS_UNKNOWN` | — | sentinel, not a pin state |

Mapping to the reported status:

| Chip byte | `chargingStatus_t` |
|---|---|
| `CHRG_CHIP_STATUS_SUSPENDED` | `CHARGING_STATUS_SUSPENDED` |
| `CHRG_CHIP_STATUS_FULLY_CHARGED` | `CHARGING_STATUS_FULLY_CHARGED` |
| `CHRG_CHIP_STATUS_PRECONDITIONING` | `CHARGING_STATUS_CHARGING` |
| `CHRG_CHIP_STATUS_BAD_BATTERY` | `CHARGING_STATUS_BAD_BATTERY` |
| `CHRG_CHIP_STATUS_UNKNOWN` | `CHARGING_STATUS_UNKNOWN` |
| anything else | `CHARGING_STATUS_ERROR` |

> **"Preconditioning" is reported as "charging".** The chip distinguishes
> trickle-charging a deeply discharged cell from normal charging; the firmware
> does not. Both show as `CHARGING_STATUS_CHARGING` and a steady red LED.

> **`CHRG_CHIP_STATUS_UNKNOWN` is `0xFF`, which is not a reachable pin
> combination** — bits 5-0 are unused and would read zero. It is a sentinel the
> firmware writes itself: in `ShimBatt_resetBatteryChargingStatus`, to mean "not
> yet determined", and in `ShimBatt_updateStatus` on every read while the unit
> is neither docked nor on USB, when the charger pins are not read (§1).

### 3.1 The voltage override

Before consulting the pins at all:

```c
if (battValMV > BATTERY_ERROR_VOLTAGE_MAX)   // 4500 mV
    battChargingStatus = CHARGING_STATUS_CHECKING;
```

An implausibly high reading is treated as the measurement not having settled,
and reported as `CHARGING_STATUS_CHECKING` — which the LED shows as red, the
same as charging.

> **`BATTERY_ERROR_VOLTAGE_MIN` (3200 mV) turns a suspended charger into a bad
> battery.** `ShimBatt_updateStatus` (`Battery/shimmer_battery.c`) overrides the
> raw status byte to `BAD_BATTERY` when the charger reports `SUSPENDED` **and**
> the measured voltage is at or below 3200 mV, before the ranking runs. So a low
> reading is challenged, but only in combination with that one charger state —
> a low reading with any other charger status still passes through to the
> pin-based classification unchanged.

### 3.2 A bad-battery reading also forces the chip byte

`ShimBatt_updateStatus` can set `battStatusRaw.rawBytes[2]` to
`CHRG_CHIP_STATUS_BAD_BATTERY` before ranking, so the transmitted raw byte
reflects that judgement rather than only the pins.

## 4. Low-battery protection

Independent of the band display, and gated on the `lowBatteryAutoStop`
configuration bit (byte 218, bit 0). It acts only while the device is
undocked and, on Shimmer3R, off USB-C.

```c
if (lowBatteryAutoStop && !LogAndStream_isDockedOrUsbIn()
    && adcBattVal < BATT_CUTOFF_3_65VOLTS)                       // 2500 counts
{
    ShimBatt_incrementBatteryCriticalCount();
    if (ShimBatt_checkIfBatteryCritical() && sensing)
        ShimTask_setStopSensing();
}
```

`BATT_CUTOFF_3_65VOLTS` is **2500 counts**, commented as approximately 3.65 V
and roughly 10 % remaining — the Shimmer3 formula gives 3662 mV.

`ShimBatt_checkIfBatteryCritical` latches:

```c
if (battCriticalCount > 2)
    battCritical = 1;
return battCritical;
```

So it takes **three** low readings to trip — the count must exceed 2, and each
call to the update path increments it once. They need not be consecutive; see
the note below.

> **`battCritical` latches; the voltage recovering does not clear it, docking
> does.** Once tripped, `checkIfBatteryCritical` keeps returning 1 regardless of
> the current voltage. The latch is cleared in two places in
> `log_and_stream_common.c`: the count is reset when the device is docked
> (`LogAndStream_setupDock`, commented "to allow logging to begin again if
> auto-stop on low-power is enabled"), and `battCritical` itself is cleared on a
> new undock event. A dock cycle therefore resets the protection; nothing else
> does.

> **Docked, or on USB-C, nothing is counted and nothing is stopped.** The
> battery cannot run out there, and it is read every 2 s (§4.1). Without the
> docked check, a cell still under 2500 counts as it charges, or a Shimmer3R
> board with no battery, would latch within three readings of the dock. Every
> later start would then stop at the next reading, 0-2 s in. So the count reset
> at the dock holds until the device is undocked, and a latch left from before
> the dock does not stop a recording made on it. `LogAndStream_isDockedOrUsbIn()`
> follows the dock-detect pin and, on Shimmer3R, the USB VBUS pin, not the USB
> stack. A docked stream, which tears the USB device down, still counts as on USB.

> **The count is never decremented on a good reading.** It only increments,
> inside the `< 2500` branch. Three low readings spread across an entire trial
> are therefore enough to trip it, not three in a row. The word "consecutive"
> would be wrong.

> **Auto-stop is off by default.** `ShimConfig_setDefaultConfig` does not set
> `lowBatteryAutoStop`, so a factory-defaulted device logs until the hardware
> cuts out.

### 4.1 Sampling interval

| Constant | Value |
|---|---:|
| `BATT_INTERVAL_SECS_UNDOCKED` | 60 |
| `BATT_INTERVAL_SECS_DOCKED` | 2 |

Shimmer3 additionally derives tick counts at 32768 Hz
(`BATT_INTERVAL_TICKS_UNDOCKED`, `BATT_INTERVAL_TICKS_DOCKED`); Shimmer3R uses
the seconds values directly.

> **At the undocked interval, three low readings take at least two minutes.**
> The auto-stop cannot react faster than that — 60 s between samples and three
> samples needed. A trial does not stop the instant the cell crosses 3.65 V.

## 5. Indication and reporting

The lower LED shows battery and charging state whenever nothing of higher
priority is displayed. The colour mapping, the flash behaviour, and the full
priority order are in
[SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §4.

In brief: docked, or on USB on Shimmer3R, shows the charging state
continuously; otherwise the lower LED shows the charge band as a 0.1 s pulse
every 5 seconds. Both need the device switched on: switched off, it still
charges but every LED is dark
([SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §1).

`battStatLedFlash` is set **only** for `CHARGING_STATUS_BAD_BATTERY` and
`CHARGING_STATUS_ERROR`, and is cleared at the top of
`ShimBatt_determineChargingLedState` on every call.

### 5.1 Reporting to a host

The three `BattStatusRaw` bytes are what travel over Bluetooth and the dock.
See
[SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md)
for the command and reply framing.

A host receives raw counts and, while docked or on USB, raw charger pins (§1).
To present a charge band it
must implement §2 itself, including keeping the previous band for the
hysteresis — or accept a single-reading approximation that will disagree with
the device's own LED near a boundary.

> **There is no command that returns the firmware's derived
> `chargingStatus_t`.** The mapping in §3 has to be reimplemented host-side
> from the raw byte.

## 6. Diagnosing a suspicious reading

In the order to check:

1. **Solid red undocked, with no 5-second pulse** — almost always the host
   `TOGGLE_LED` override, not the battery. It hides the battery indication
   entirely and is reported in status-byte bit 7
   ([SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §4.2).
2. **The band disagrees with a voltage you measured** — the thresholds are raw
   counts, not millivolts, and the band depends on the previous band (§2.1).
   Convert before comparing: `mV = raw × 3000 / 4096 × 2` on Shimmer3,
   `mV = raw × 3000 / 4095 × 2` on Shimmer3R (§1). Do not divide by four.
3. **Logging stops on a battery that reads fine** — the auto-stop latch (§4). It
   trips on any three low readings across a trial, not three consecutive, and
   only a dock cycle clears it. It never acts while docked or on USB-C.
4. **Steady red on the dock** — charging, not a fault. *Flashing* red is the fault.
5. **Nothing lit on the dock** — charger status unknown, deliberately shown as
   nothing rather than guessed.

## Still unverified / not found in code

- ~~The Shimmer3R count-to-millivolt conversion~~ — resolved, and now stated
  in §1 alongside the Shimmer3 formula.
- **Which charger part is fitted on which board.** The status-pin naming
  (`lm3658sdStat1` / `Stat2`) points at the LM3658SD, but board-to-charger
  mapping lives in the platform repositories and the hardware documentation.
- ~~`BATTERY_ERROR_VOLTAGE_MIN`~~ — resolved: it is used, in
  `ShimBatt_updateStatus` (`Battery/shimmer_battery.c`). When the charger
  reports `SUSPENDED` and the measured voltage is at or below 3200 mV, the raw
  status byte is overridden to `BAD_BATTERY` before the ranking runs.
- ~~Whether `battStat` is transmitted anywhere~~ — resolved: yes, once.
  `GET_CHARGE_STATUS_LED_COMMAND` answers `CHARGE_STATUS_LED_RESPONSE` followed
  by the single `batteryStatus.battStat` byte (`Comms/shimmer_bt_uart.c`). The
  richer reports carry `battStatusRaw`.
