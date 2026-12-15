# Shimmer3 / Shimmer3R Power Management

Which rails the firmware switches, when it sleeps, and what makes a device draw
more or less current. The battery *measurement* side is in
[SHIMMER3_BATTERY_AND_CHARGING.md](SHIMMER3_BATTERY_AND_CHARGING.md); this
document is about consumption.

> **Verified against** — the revisions these claims were read from.
>
> - **Firmware:** `log-and-stream-common` @ `ff242a6` —
>   `Platform/platform_api.{h,c}`, `TaskList/shimmer_taskList.c`,
>   `log_and_stream_common.c`, `Configuration/shimmer_config.c`,
>   `Battery/shimmer_battery.{h,c}`, `Sensing/shimmer_sensing.c`,
>   `Comms/shimmer_sd_file_transfer.c`. The once-a-second LED phase-sync
>   wake in §2 postdates `ff242a6`. It was read from
>   `LogAndStream_blinkTimerCommon` and `TASK_LED_PHASE_SYNC`. The queued
>   disconnect check in §3 also postdates `ff242a6`. It was read from
>   `ShimBt_handleBtRfCommStateChange` and `TASK_BT_MODE_CHECK`.
> - **Masked sleep entry:** that the hook is entered with interrupts masked,
>   and how each platform's hook sleeps and unmasks, postdate `ff242a6`. They
>   were read at `log-and-stream-common` @ `e421b74`, from
>   `TaskList/shimmer_taskList.c` and `Platform/platform_api.{h,c}`, with the
>   hooks at `shimmer3-firmware` @ `a886ad7` and `shimmer3r-firmware` @
>   `38be31b`.
> - **Platform firmware:** `shimmer3-firmware` @ `2765ff4`;
>   `shimmer3r-firmware` @ `8f800952`. §3's statement that Shimmer3 keeps radio
>   start out of interrupt handlers postdates `2765ff4`. It depends on two
>   `shimmer3-firmware` changes, both read at `ac30299`: SD sync's start
>   callback becomes `ShimTask_setInitialiseBluetooth`, and
>   `msp430_clock_enable()` no longer sets GIE. A Shimmer3 build without them
>   still starts the radio from the sync timer interrupt.
> - **Re-read at `log-and-stream-common` @ `e689112`**, with
>   `shimmer3-firmware` @ `6db4fae` and `shimmer3r-firmware` @ `a1ca4cb9`:
>   dock/USB detection (§2), from shimmer3-firmware's `Port2_ISR`
>   (`P2IV_P2IFG3`) and shimmer3r-firmware's `HAL_GPIO_EXTI_*_Callback` in
>   `Core/Src/gpio.c`; the SD power call sites (§4.1), every
>   `Board_setSdPower` caller; how each platform gathers a sample (§6),
>   `platform_gatherData` in `Platform/platform_api.c` and shimmer3-firmware's
>   `main.c`; the watchdog item, `MX_IWDG_Init` in shimmer3r-firmware's
>   `Core/Src/main.c`. Each was already so at the pins above. Only those claims
>   were checked at these revisions.
> - **The SD card's clock (§4.5)** was read from `shimmer3r-firmware`'s
>   `Core/Src/sdmmc.c` and `.ioc` as changed by
>   ShimmerResearch/shimmer3r-firmware#355, and from `shimmer3-firmware` @
>   `ab81b33`, `5xx_HAL/hal_SDCard.c`. The current figures in §4.5 and §7 were
>   measured in December 2026 (DEV-1404).

> **Scope.** The shared module decides *when* rails go on and off and when the
> part may sleep; the actual low-power modes are platform code. This document
> covers the decisions, and is explicit about where the mechanism is elsewhere.

**Source references:**

| Layer | File |
|---|---|
| Sleep hook | `Platform/platform_api.{h,c}` — `platform_sleepWhenNoTask` |
| Idle detection | `TaskList/shimmer_taskList.c` |
| Rail control | `log_and_stream_externs.h` — `Board_set*Power` |
| Dock/USB transitions | `log_and_stream_common.c` |
| Auto-stop | `Battery/shimmer_battery.c` |

---

## 1. Sleeping

`ShimTask_NORM_manage` sleeps whenever the task bitmask is empty:

```c
TASK_IRQ_DISABLE();
if (taskList == 0U)
    platform_sleepWhenNoTask();   /* entered with interrupts masked */
TASK_IRQ_ENABLE();
```

> **The hook is entered with interrupts masked, and must sleep that way.** The
> check and the sleep are one step so that a task queued by an interrupt in
> between cannot be slept through. MSP430's `LPM3_bits + GIE`
> unmasks and sleeps in one instruction; Cortex-M's `WFI` wakes on an
> interrupt that is pending while masked, and the waking handler runs once
> interrupts are unmasked after it (by the hook, and in any case by
> `ShimTask_NORM_manage` when the hook returns). A hook that unmasks *before*
> sleeping brings the race back. See
> [SHIMMER3_ARCHITECTURE_OVERVIEW.md](SHIMMER3_ARCHITECTURE_OVERVIEW.md) §4.2.

> **`platform_sleepWhenNoTask` is `PLATFORM_WEAK` with an empty default body.**
> A platform that does not override it never sleeps — the main loop spins. The
> failure is silent: nothing warns, and the only symptom is current
> consumption. If a board's idle current is unexpectedly high, confirm the
> override exists before looking anywhere else.

Waking from an interrupt requires the ISR to force the main context to run.
On Shimmer3R, `ShimTask_set` does this when called from an ISR:

```c
if (__get_IPSR() != 0) {
    HAL_PWR_DisableSleepOnExit();
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
}
```

Without it the Cortex-M would return from the interrupt straight back to sleep
and the queued task would not run until something else woke the part.

> **`ShimTask_set` returns whether the device was idle when the task was
> queued** (`!taskList && !executingTask`). That return value is how a caller
> can tell it has just woken the device, and it is easy to discard by accident.

## 2. What wakes the device

Anything that keeps queuing tasks:

| Source | Cadence |
|---|---|
| Sample timer | The configured sampling rate |
| Battery read | 60 s undocked, 2 s docked |
| LED blink timer | Every 0.1 s, in the interrupt; the main loop once a second for `TASK_LED_PHASE_SYNC` |
| Bluetooth activity | Per packet |
| SD sync | Once per second while running |
| Dock/USB detection | Pin-change interrupt. Shimmer3R then debounces it for 50 ms in the main loop (`LogAndStream_dockOrUsbStateUpdate`) |

> **The LED blink timer runs continuously**, at 0.1 s, whether or not any LED is
> lit — the counters in `ShimLeds_incrementCounters` always advance. That sets a
> floor on how long the device can stay asleep, independent of sampling.

> **Docking multiplies the battery-read rate by thirty**, from 60 s to 2 s. That
> is deliberate — the charging display needs to be responsive — but it means
> docked idle behaviour is not representative of undocked idle behaviour.

## 3. Radio power

`ShimConfig_checkBtModeFromConfig` decides whether the radio should be on,
from three inputs: the `bluetoothDisable` configuration bit, the `syncEnable`
bit, and the EEPROM radio-enable bits.

```c
btSupportEnabled = configBytes->bluetoothDisable ? 0 : 1;
sdSyncEnabled    = btSupportEnabled && configBytes->syncEnable;
```

It stops the radio when it is powered but should not be, when the sync mode
disagrees with the current state, or when the EEPROM's BLE / classic enables
disagree with what is running. It starts the radio when normal log-and-stream
mode is enabled and the radio is off.

It runs whenever the configuration is re-read, from InfoMem or `sdlog.cfg`, and
after every Bluetooth disconnect. On Shimmer3 the disconnect is seen in an
interrupt, so the handler queues `TASK_BT_MODE_CHECK` and the check runs from
the main loop. Starting the radio is kept out of interrupt handlers on
Shimmer3 ([SHIMMER3_BUILD_AND_PROGRAMMING.md](SHIMMER3_BUILD_AND_PROGRAMMING.md)
§4.5).

> **In SD-sync mode the radio is cycled per node**, not left on. The centre
> starts Bluetooth, attempts one node, and stops it again before the next —
> which is the dominant cost of a sync round and the reason a round takes
> minutes. See [SHIMMER3_SD_SYNC.md](SHIMMER3_SD_SYNC.md) §6.1.

> **`bluetoothDisable` is the only configuration route to a radio-off device.**
> The EEPROM enables select *which* radio, not whether one runs. See
> [SHIMMER3_EEPROM_MEMORY_MAP.md](SHIMMER3_EEPROM_MEMORY_MAP.md) §4.2.

## 4. Switched rails and peripherals

| Function | Controls |
|---|---|
| `Board_setSdPower(state)` | SD card rail |
| `Board_setExpansionBrdPower(state)` | Expansion board rail |
| `Board_enableSensingPower(SENSE_PWR_SENSING, state)` | Sensor rails (Shimmer3R) |

### 4.1 SD card

Powered on demand rather than continuously:

| Call site | Action |
|---|---|
| `ShimSdDataFile_fileInit` | On, if not already |
| `ShimConfig_loadSensorConfigAndCalib` | On, to read configuration |
| `ShimSdCfgFile_generate` | On if it was off, then back to how it was |
| `ShimSdCfgFile_readSdConfiguration` | On, and left on |
| `LogAndStream_setupUndock` | Off, as a power cycle before the card is handed back to the MCU |
| SD file transfer release | Off |

> **The card being powered down is a state the file-transfer path has to
> recover from explicitly.** A bare rail restore is not enough — the SDMMC
> peripheral retains state from before the card lost power, so a full bring-up
> is needed. See
> [SHIMMER3R_SD_FILE_TRANSFER.md](SHIMMER3R_SD_FILE_TRANSFER.md) §2.1. This is the
> mechanism behind a device that appeared dead after a second connection.

### 4.2 Expansion board

Gated by the `expansionBoardPower` configuration bit (byte 9 bit 0), applied at
the start of sensing:

```c
if (ShimConfig_isExpansionBoardPwrEnabled())
    Board_setExpansionBrdPower(1);
```

**Default is off, and nothing derives it.** No firmware rule turns the bit on
because a channel that needs the rail was enabled — it is absent from
`ShimConfig_checkAndCorrectConfig` entirely, so a host that sets the GSR,
bridge-amplifier or ExG channels and leaves this bit clear gets a well-formed
stream of zeros or unpowered noise with valid CRCs. Which boards the bit
actually powers, and the one case where it powers nothing, are tabulated in
[SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §10.7.

### 4.3 Sensor rails (Shimmer3R)

`Board_enableSensingPower(SENSE_PWR_SENSING, 1)` is called when sensing starts,
so the sensor supplies are only up while a trial runs.

### 4.4 Microphone (Shimmer3R)

The microphone is powered only while it is in use: during a factory test, and
while an SD log records audio (configuration byte 233,
[SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md)). While audio records, the ADF, its
PLL3 kernel clock and GPDMA run continuously, with an interrupt every 128 ms.
All of that runs through Sleep. A Stop mode would halt the capture, which is one
more reason the firmware does not use one. In the fingerprint modes the CPU also
analyses the audio, about 0.9 s of work every 4 s at 48 MHz, and the main loop
does not idle while it does. The current it costs is not measured yet.

### 4.5 SD card clock

**On a Shimmer3R the card's clock runs only while the bus is busy.** SDMMC1
has clock power-save on (`ClockPowerSave`, the `PWRSAV` bit of
`SDMMC_CLKCR`, in `shimmer3r-firmware`'s `Core/Src/sdmmc.c` and `.ioc`), so
`SDMMC1_CK` stops whenever no command or data is moving. Until DEV-1404 it ran
continuously while the card was initialised, at 48 MHz once the card had
switched to High Speed. That was the largest single part of a Shimmer3R's
current. Measured on one unit, with the battery connector supplied at 3.8 V
and Bluetooth on but not connected, the mean of two to five runs of 90-120 s
each:

| State | Clock always running | Clock power-save | Card switched off |
|---|---|---|---|
| Undocked, idle | 19.6 mA | 9.9 mA | 9.4 mA |
| Logging to SD at 512 Hz | 23.5 mA | 14.2 mA | (a log holds the card) |

- **About 0.5 mA of the card's cost is left** with power-save on (9.9 against
  9.4 mA): the card's own idle current and the SDMMC peripheral. Switching the
  card off between uses would save only that, and every first access after a
  switch-off would wait for the card's full bring-up, about half a second.
- **A Shimmer3 never had this cost.** It drives its card over SPI (USCI_B1,
  `5xx_HAL/hal_SDCard.c` in `shimmer3-firmware`), and an SPI master drives
  the clock only while a byte is shifting, so its card is unclocked between
  accesses. Its card's idle current has not been measured.
- **A build that loses the setting** costs about 10 mA again with nothing else
  to show for it. The `.ioc` carries it, so CubeMX regeneration keeps it, and
  `shimmer3r-firmware`'s `scripts/check_cubemx_guards.sh` fails if
  `sdmmc.c` loses it.

## 5. Low-battery protection

Gated on `lowBatteryAutoStop` (byte 218 bit 0), which is **off by default**.
Three low readings — not necessarily consecutive — below
`BATT_CUTOFF_3_65VOLTS` (2500 counts) latch a critical state and stop sensing.

At the undocked 60 s battery interval that takes at least two minutes to
trigger. Full detail in
[SHIMMER3_BATTERY_AND_CHARGING.md](SHIMMER3_BATTERY_AND_CHARGING.md) §4.

## 6. Consumption levers

The rate is a divider of 32768 Hz
([SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) §3.1),
and the firmware refuses anything above **4096 Hz**.

Every sample wakes the device, so the sampling rate sets how often it wakes and
how much of its time it spends awake. On Shimmer3 the sample timer queues
`TASK_GATHER_DATA`, at once or after the ADC DMA completes. On Shimmer3R the
sample is gathered inside the timer interrupt and no task is queued
([ARCHITECTURE](SHIMMER3_ARCHITECTURE_OVERVIEW.md) §6). Two secondary effects:

- **Buffer size** (byte 2) sets how many samples accumulate before a Bluetooth
  packet. Raising it reduces radio wake-ups at the cost of latency.
- **SD writes** happen when a 512-byte buffer fills, so a higher rate or more
  channels means more frequent writes. On a Shimmer3R the card's clock runs
  only for the writes themselves (§4.5).

> **Enabled channel count matters as much as rate.** A part that is enabled is
> powered and read every sample period, so disabling unused channels reduces
> both bus activity and rail load — not just packet size.

## 7. Measuring idle current

A caution from experience rather than from the source:

> **An attached debugger inflates the measurement, and the inflation persists
> until a power-on reset.** A device that has been connected to SWD can hold an
> elevated draw even after the debugger is detached; only a true power cycle
> clears it. Measure on a unit that has not been debugged since its last power
> cycle, or the number is meaningless.

> **Erased or invalid configuration changes idle behaviour.** Configuration
> validity is decided by the MAC bytes alone
> ([SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md)
> §11.1), so a partially erased configuration can pass validation and leave the
> device in an unexpected state rather than falling back to defaults.

**What a Shimmer3R draws undocked** (DEV-1404, December 2026), with the
battery connector supplied at 3.8 V, Bluetooth on and not connected, on a unit
not on SWD since its last power cycle:

- **19.6 mA on v1.01.030**, the release firmware. An earlier 20.0 mA, taken on
  the same unit left on SWD, was close to this, so it showed little of the
  debugger inflation above.
- **9.9 mA with the SD card's clock stopped while idle** (§4.5).
- **The rest is not broken down yet.** The draw alternates between two levels
  about 5.5 mA apart: short steps of about 3 ms some 19 times a second, and
  longer stretches at the upper level. The pattern is the same with the card's
  clock running, stopped, or the card switched off, so the card is not the
  cause.

## Still unverified / not found in code

- ~~The actual low-power modes used~~ — resolved. **Shimmer3**:
  `__bis_SR_register(LPM3_bits + GIE)` — LPM3, ACLK (32 kHz) running, so the
  sample timer and RTC keep counting (`main.c`). **Shimmer3R**
  (`platform_sleepWhenNoTask`, `main.c`): if the USB stack is initialised and
  a host has configured the device, **no sleep at all** — the hook returns at
  once and the main loop polls USBX (DEV-192, below); if the stack is
  initialised with no host (a charging-only dock), a bare `__WFI()` (Sleep,
  SysTick running, for SOF and CDC traffic); otherwise
  `HAL_PWR_EnableSleepOnExit()` followed by `HAL_SuspendTick` +
  `HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON, PWR_SLEEPENTRY_WFI)` +
  `HAL_ResumeTick`. That is **Sleep mode with the main regulator on — never
  Stop**. `Power_StopUntilInterrupt()` exists in `hal_Power.c` but has no
  callers, and its deeper options are commented out. Sleep-on-exit means the
  core returns to sleep after any ISR that does not queue a task
  (`ShimTask_set` clears the bit). Both sleeping paths `WFI` with
  interrupts still masked and unmask straight after it; the second does so
  before `HAL_ResumeTick`, so the tick stays suspended while sleep-on-exit
  keeps the core asleep.

  > **Why a configured USB device is polled (DEV-192).** USBX runs standalone,
  > and its mass storage class needs several passes of
  > `ux_device_stack_tasks_run()` per SCSI command, some with no interrupt to
  > wake the core for: a received CBW is decoded on one pass and acted on on
  > the next, and a finished transfer is moved on only by the pass after it.
  > Sleeping after every pass left each of those to the next SysTick, about
  > 4.8 ms per command whatever its size. That held mass storage reads near
  > 6.2 MB/s and writes near 6 MB/s at High Speed; polling measured
  > 10.3-10.5 MB/s read and 7.9 MB/s write on the same unit and card. USBX is
  > up only while the unit is docked and idle (undocking, logging and
  > streaming all call `USB_deinit()`), so the polling costs current only on
  > USB power.

  The sleep-on-exit path used to call
  `Power_SleepUntilInterrupt()`, which is the same three calls, with
  interrupts unmasked.
- **Current consumption figures.** No numbers appear in the firmware. The only
  measured figures here are the Shimmer3R's SD clock (§4.5) and its undocked
  idle current (§7). Nothing else in this document quantifies consumption,
  only what drives it.
- ~~The other `SENSE_PWR_*` domains~~ — resolved (`sense_pwr_flg_t`,
  `hal_Board.h`): `SENSE_PWR_VBATT` bit 0, `SENSE_PWR_SENSING` bit 1,
  `SENSE_PWR_EEPROM` bit 2, `SENSE_PWR_FACTORY_TEST` bit 3. They are
  **requesters of one rail**, not four rails: `Board_enableSensingPower` sets
  or clears the caller's bit and switches the sensing supply only when the mask
  goes from zero to non-zero or back.
- ~~Whether sensor rails are dropped when sensing stops~~ — resolved: yes.
  `ShimSens_stopSensing` calls `Board_enableSensingPower(SENSE_PWR_SENSING, 0)`
  (`Sensing/shimmer_sensing.c`), releasing the sensing bit; the rail drops if
  no other requester holds it. Both calls are under `#if defined(SHIMMER3R)` —
  Shimmer3 has no switched sensing rail at this layer.
- ~~**Whether the independent watchdog (`hiwdg`) constrains idle** on
  Shimmer3R~~ — resolved: it does not, because it is never started. `iwdg.c`
  configures the IWDG from LSI with prescaler 8 and reload 4095, a timeout of
  about 1.0 s, but the `MX_IWDG_Init()` call in `Core/Src/main.c` is commented
  out, and nothing else calls `HAL_IWDG_Init`. The refresh wrapper only acts
  when `hiwdg.Instance` is set. If the watchdog is ever enabled, something
  must wake the core and refresh it at least once a second.
