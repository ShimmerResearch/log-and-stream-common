# Shimmer3 / Shimmer3R Firmware Architecture

How LogAndStream is put together: the shared module, the platform boundary, the
boot sequence, and the cooperative task loop that everything runs on.

This is the entry point for someone new to the codebase, and the document to
read before adding a subsystem.

> **Verified against** — the revisions these claims were read from. A pinned
> commit is a citation, not a claim of currency.
>
> - **Firmware:** `log-and-stream-common` @ `f3cf73e` —
>   `log_and_stream_common.c`, `log_and_stream_definitions.h`,
>   `log_and_stream_externs.h`, `TaskList/shimmer_taskList.{h,c}`,
>   `Platform/platform_api.c`, `Sensing/shimmer_sensing.c`. Task bit 24,
>   `TASK_LED_PHASE_SYNC`, postdates `f3cf73e`. It was read from
>   `TaskList/shimmer_taskList.{h,c}` with the LED phase lock in place. Task
>   bit 25, `TASK_BT_REPLY_RETRY`, was read at `e5f2252`, from
>   `TaskList/shimmer_taskList.{h,c}` and `Comms/shimmer_bt_reply.c`. Task
>   bit 21's `TASK_BT_MODE_CHECK`, and bit 20's use by SD sync, also postdate
>   `f3cf73e`. They were read from `TaskList/shimmer_taskList.{h,c}`,
>   `ShimBt_handleBtRfCommStateChange` and `ShimSdSync_startBtForSync`, with
>   each platform's `ShimSdSync_init` call. Task bit 5's `TASK_BT_CMD_STEP`
>   (DEV-1486) was read from `TaskList/shimmer_taskList.{h,c}`,
>   `ShimBt_dmaConversionDone` and shimmer3-firmware's
>   `Shimmer_Driver/RN4X/RN4X.c` on the DEV-1486 branches.
> - **Platform firmware:** `shimmer3-firmware` @ `2765ff4`;
>   `shimmer3r-firmware` @ `a8f105e5`. On Shimmer3, bit 20's use by SD sync
>   postdates `2765ff4`, whose `main.c` still passes `InitialiseBtAfterBoot` to
>   `ShimSdSync_init`. It was read at `shimmer3-firmware` @ `ac30299`, where
>   the callback is `ShimTask_setInitialiseBluetooth`. Shimmer3R already passes
>   that callback at `a8f105e5`.
> - **Task loop:** the masked empty check and the masked entry to
>   `platform_sleepWhenNoTask` (§4.2) postdate `f3cf73e`. They were read at
>   `log-and-stream-common` @ `e421b74`, from `TaskList/shimmer_taskList.c` and
>   `Platform/platform_api.{h,c}`, with each platform's hook at
>   `shimmer3-firmware` @ `a886ad7` and `shimmer3r-firmware` @ `38be31b`.
> - **Weak hooks:** the hook count and the rule that the weak attribute
>   sits on the default definitions only were read at `log-and-stream-common`
>   @ `f573f60`, from `Platform/platform_api.{h,c}`, `Boards/shimmer_boards.{h,c}`,
>   `Comms/shimmer_bt_uart.{h,c}`, `Sensing/shimmer_sensing.{h,c}` and
>   `Test/shimmer_test.{h,c}`.
> - **Task-list masking** (§4.3) postdates `f3cf73e`.
>   - **Source:** read at `log-and-stream-common` @ `9435d2b`, from
>     `TaskList/shimmer_taskList.c`.
>   - **Cortex-M sequences:** disassembled from a Release build of
>     `shimmer3r-firmware` @ `38be31b` with that commit (STM32CubeIDE 1.15.1).
>   - **MSP430 sequences:** cl430 21.6.1 output for the same file at -O0, -O2,
>     -O3 and -O4.
> - **Re-read at `log-and-stream-common` @ `e689112`** (`shimmer3-firmware` @
>   `6db4fae`): the `Audio/` module row (§1.1); the extern count, its platform
>   guards and where the `Board_led*` functions come from (§3), from
>   `log_and_stream_externs.h` and each platform's `hal_Board.h`; sampling
>   during the data file's card waits on Shimmer3 (§4.2), from
>   `ShimTask_serviceSamplingWhileSdBusy` in `TaskList/shimmer_taskList.c` and
>   its callers in shimmer3-firmware's `Shimmer_Driver/FatFs/mmc.c`; the init
>   order (§5), from `LogAndStream_init`. Only those claims were checked at
>   these revisions.

> **How to read this document.** **S3** = Shimmer3 (MSP430F5437A, Code
> Composer Studio); **S3R** = Shimmer3R (STM32U5, STM32CubeIDE). LogAndStream
> only.

---

## 1. Repository structure

LogAndStream is **one shared module plus two platform applications**:

```
shimmer3-firmware/                     shimmer3r-firmware/
  LogAndStream_Shimmer3/                 LogAndStream_Shimmer3R/
    adc.c  i2c.c  spi.c  main.c            Core/Src/  Shimmer_Driver/
    Shimmer_Driver/                        FATFS/  USBX/  Middlewares/
    log-and-stream-common/  <───── same submodule ─────>  log-and-stream-common/
```

`log-and-stream-common` is a git submodule pinned independently by each
platform repository. It holds everything that is not MCU-specific: the
protocol, configuration, calibration, SD handling, sync, LEDs, battery logic
and the task list.

> **The submodule pins can differ between the two platform repositories.** A
> change to `common` reaches Shimmer3 and Shimmer3R only when each platform's
> pin is bumped, so the two can be running different versions of the shared
> code at the same time. Always check both pins before concluding a behaviour
> is or is not present on a given generation.

> **Anything in `common` must compile for both platforms.** Every change needs
> building on Shimmer3 *and* Shimmer3R — see
> [SHIMMER3_BUILD_AND_PROGRAMMING.md](SHIMMER3_BUILD_AND_PROGRAMMING.md). A
> change guarded only by `#if defined(SHIMMER3R)` still has to leave the
> Shimmer3 build valid.

### 1.1 Modules

| Directory | Responsibility | Reference |
|---|---|---|
| `Audio/` | Shimmer3R microphone recording beside each data file: the audio and fingerprint files, and the sound level | [SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md) |
| `Battery/` | Charge classification, charging state | [SHIMMER3_BATTERY_AND_CHARGING.md](SHIMMER3_BATTERY_AND_CHARGING.md) |
| `Boards/` | Board and expansion-board identification | [SHIMMER3_BOARD_REVISIONS.md](SHIMMER3_BOARD_REVISIONS.md) |
| `Button/` | User button debounce and gestures | [SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md) §2 |
| `CRC/` | CRC-16 for comms and stored records | |
| `Calibration/` | Calibration blob and per-sensor blocks | [SHIMMER3_CALIBRATION.md](SHIMMER3_CALIBRATION.md) |
| `Comms/` | Bluetooth, dock UART, SD file transfer | [protocol](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md), [dock](SHIMMER3_DOCK_PROTOCOL.md) |
| `Configuration/` | The 512-byte configuration image | [SHIMMER3_CONFIGURATION_INFOMEM.md](SHIMMER3_CONFIGURATION_INFOMEM.md) |
| `Events/` | Button and TTL input edges queued from their interrupts; the event file beside each data file, and the records sent to a host that opts in over Bluetooth | [SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md) |
| `EEPROM/` | CAT24C16 map, branding, radio settings, and the CAT24C16 driver itself | [SHIMMER3_EEPROM_MEMORY_MAP.md](SHIMMER3_EEPROM_MEMORY_MAP.md) |
| `GSR/` | GSR range control | [SHIMMER3_GSR_AUTORANGE.md](SHIMMER3_GSR_AUTORANGE.md) |
| `LEDs/` | Status indication | [SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) |
| `Platform/` | The platform abstraction | §3 |
| `RTC/` | Clock conversions and validation | [SHIMMER3_TIMEKEEPING.md](SHIMMER3_TIMEKEEPING.md) |
| `SDCard/` | Card, header, data file, `sdlog.cfg` | [SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md) |
| `SDSync/` | Multi-device synchronisation | [SHIMMER3_SD_SYNC.md](SHIMMER3_SD_SYNC.md) |
| `Sensing/` | Channel configuration and the sample path | [SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) |
| `TaskList/` | The scheduler | §4 |
| `Test/` | Factory self-test | [SHIMMER3R_FACTORY_TEST_REPORT.md](SHIMMER3R_FACTORY_TEST_REPORT.md) |
| `Util/` | Shared helpers | |

## 2. Global state

One structure, `shimmerStatus` (`STATTypeDef`), is the single source of truth
for what the device is doing: `booting`, `docked`, `usbPluggedIn`, `sensing`,
`configuring`, `sdLogging`, `btStreaming`, `btConnected`, `btPowerOn`,
`sdSyncEnabled`, `buttonPressed`, `sdInserted`, `sdBadFile`, and the boot-stage
timers.

`batteryStatus` (`BattStatus`) is the equivalent for power.

Both are `extern` in `log_and_stream_externs.h` and both are declared
`volatile`, because interrupt handlers write them.

> **`shimmerStatus` is read by nearly every module and written by several.**
> It is a deliberately flat global rather than a message-passing design, which
> keeps the code small on an MSP430 but means the ordering of writes matters.
> `LogAndStream_init` clears the whole structure with `memset` after every
> module's own init has run.

## 3. Hardware and platform abstraction

`log_and_stream_externs.h` declares **81 `extern` symbols** the shared code
requires a platform to provide. That header *is* the platform contract. Two
are variables (`shimmerStatus`, `batteryStatus`) and 41 are functions both
platforms provide. The other 39 are inside platform guards: 20 under
`#if defined(SHIMMER3)` and 19 under `#if defined(SHIMMER3R)`. (There were 62
at `f3cf73e`.)

Grouped by what they cover, with the platform-guarded ones marked:

| Group | Examples |
|---|---|
| Board control | `Board_setExpansionBrdPower`, `Board_sd2Pc`, `Board_sd2Mcu`, `Board_isDocked`, `Board_isSdInserted`, `Board_isBtnPressed`, `Board_isUsbPluggedIn` (S3R) |
| Clock | `RTC_get32`, `RTC_get64`, `RTC_isRwcTimeSet`, `RTC_getRwcTimeDiffPtr` (S3), `RTC_wakeUpSet` (S3R) |
| Timers | `SampleTimerStart`, `SampleTimerStop` (S3) |
| Bluetooth | `InitialiseBtAfterBoot`, `BtStop`, `isBtModuleOverflowPinHigh` (S3), `saveBtError` (S3) |
| Dock / USB | `DockUart_init`, `DockUart_deinit`, `USB_init`, `USB_deinit`, `MX_USBX_Device_Init` (S3R) |
| Sensor buses | `ADC_configureChannels`, `I2C_configureChannels`, `SPI_configureChannels`, and their `*_startSensing` counterparts |
| Platform-specific sensors | `MPU9150_startMagMeasurement`, `BMPX80_startMeasurement` (S3) |
| Audio | `PlatAudio_sessionStart`, `PlatAudio_process`, `PlatAudio_buildStatus` (S3R) |
| Fault handling | `triggerShimmerErrorState` (S3) |

The LED primitives the shared code calls (`Board_ledOn`, `Board_ledOff`,
`Board_ledToggle`, and `Board_ledLwrSetColourRgb` on Shimmer3R) are not in
this header. Each platform declares them in its own `hal_Board.h`.

`Platform/platform_api.h` adds a second, softer boundary: thirteen hooks whose
default implementations in `platform_api.c` are `PLATFORM_WEAK`, so a platform
overrides only what it needs. `PLATFORM_WEAK` resolves to the right attribute
for GCC/Clang, IAR and ARMCC.

> **The weak attribute goes on the default definition, never on the
> prototype.** A weak prototype makes every definition that sees it weak, the
> platform's override included, and the linker then keeps whichever weak copy
> it meets first. The same holds for the library's other `__weak` hooks
> (`ShimBrd_doesDeviceSupportBle`, `BT_setBtMode`, `ADC_gatherDataStart`,
> `ShimFactoryTest_sendReportImpl` and the rest). `test_platform_seam` and
> `check_weak_decls.py` under `Test/host/` hold both halves of that rule.

> **The two boundaries fail differently.** A missing `extern` from
> `log_and_stream_externs.h` is a link error. A missing `platform_*` override
> links fine and silently uses the default — `platform_sleepWhenNoTask` does
> nothing, `platform_isUsbUartInitialised` returns false. Prefer the extern
> list for anything whose absence must be caught.

> **The boundary is a flat list of `extern` functions, not a struct of
> pointers.** Adding a platform means providing every symbol; the linker is the
> only thing that checks. A missing symbol is a link error, but a symbol with
> the right name and the wrong semantics is not caught at all.

> **Some externs exist only for one platform.**
> `MPU9150_startMagMeasurement` and `BMPX80_startMeasurement` are Shimmer3-only
> parts, and the tasks that call them are inside `#if defined(SHIMMER3)`. So are
> their declarations, like every other platform-specific extern in the header,
> so a build for one platform does not declare the other's.

## 4. The task list

The scheduler is a **32-bit bitmask**. There is no queue, no priority field and
no per-task data.

```c
uint32_t taskList;   // one bit per task
```

`TaskId_t` assigns each task a distinct bit:

| Bit | Task | Platform |
|---:|---|---|
| 0 | `TASK_SETUP_DOCK` | both |
| 1 | `TASK_BATT_READ` | both |
| 2 | `TASK_DOCK_PROCESS_CMD` | both |
| 3 | `TASK_DOCK_RESPOND` | both |
| 4 | `TASK_BT_PROCESS_CMD` | both |
| 5 | `TASK_USB_PROCESS_CMD` / `TASK_BT_CMD_STEP` | S3R / S3. On Shimmer3, the RN4x driver's next set-up or connect step (`BT_runCommandStep()`). The Bluetooth receive interrupt queues it when the module's reply arrives, instead of sending the next command itself, which held the sample timer back by up to 6 ticks on the RN4678 units measured (DEV-1486). Above the data path so that logging does not slow a radio start. At boot the task loop is not running yet, so the platform's wait for the radio runs a queued step itself (`BT_runQueuedCommandStep()` in `InitialiseBt()`). The bit was `TASK_CFGCH`, which nothing set |
| 6 | `TASK_BT_RESPOND` | both |
| 7 | `TASK_RCCENTERR1` | both |
| 8 | `TASK_RCNODER10` | both |
| 9 | `TASK_SAMPLE_MPU9150_MAG` / `TASK_AUDIO_LEVEL` | S3 / S3R. `TASK_AUDIO_LEVEL` is queued by the audio capture's DMA interrupt every 128 ms while the sound level is on, and works out the level the packets carry. It sits above the data path so that level stays current while the card is slow ([SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md) §8) |
| 10 | `TASK_SAMPLE_BMPX80_PRESS` / `TASK_SD_SYNC_TICK` | S3 / S3R. `TASK_SD_SYNC_TICK` runs SD sync's one-second schedule. RTC alarm B's interrupt only counts each tick and queues the task, because that interrupt is shared with the sample timer (DEV-1466, [SHIMMER3_SD_SYNC.md](SHIMMER3_SD_SYNC.md) §6.3). On Shimmer3 the schedule still runs in the sync timer interrupt |
| 11 | `TASK_GATHER_DATA` | both |
| 12 | `TASK_STOPSENSING` | both |
| 13 | `TASK_SDLOG_CFG_UPDATE` | both |
| 14 | `TASK_STARTSENSING` | both |
| 15 | `TASK_DOCK_OR_USB_STATE_CHANGE` | both, though only Shimmer3R's dock and USB interrupts queue it. Above the data path: the sampling interrupts queue `TASK_SAVEDATA`, so once a pass of the main loop outlasts a sample period it is pending again by the end of every pass, and a dock below it waited behind all of them (DEV-99) |
| 16 | `TASK_SAVEDATA` | both; on Shimmer3R the sampling interrupts do not queue it while the SD buffers refuse records ([SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md) §4.1) |
| 17 | `TASK_SDWRITE` | both |
| 18 | `TASK_FACTORY_TEST` | both |
| 19 | `TASK_BT_TX_BUF_CLEAR` | both |
| 20 | `TASK_BT_TURN_ON_AFTER_BOOT` | both; SD sync's start callback queues it, so the radio is started from the main loop and not from the sync tick |
| 21 | `TASK_JUMP_TO_BOOT_LOADER` / `TASK_BT_MODE_CHECK` | S3R / S3; on Shimmer3 the disconnect handler, which runs in an interrupt, queues the radio check that can stop and start the module |
| 22 | `TASK_WRITE_RADIO_DETAILS` | S3 |
| 23 | `TASK_SD_FILE_TRANSFER` | S3R |
| 24 | `TASK_LED_PHASE_SYNC` | both; queued once a second ([SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §2.1) |
| 25 | `TASK_BT_REPLY_RETRY` | both; queued only while a command reply is held because the Bluetooth TX ring is full, and re-arms itself until the reply is out ([SHIMMER3_BT_COMMUNICATION_PROTOCOL.md](SHIMMER3_BT_COMMUNICATION_PROTOCOL.md) §6.3) |
| 26 | `TASK_EVENT_CHANNEL` | both; queued by every button and TTL edge, by the blink tick while a bounced edge awaits its recheck or a throttled TTL input is due back, by the data file's start, split and one-minute sync, and by a Bluetooth opt-in and each transmit-complete while a record waits for room. Last, because edges carry their own times and the event file must never delay the data file ([SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md)) |
| 27 | `TASK_AUDIO` | S3R; queued by the audio capture's DMA interrupt every 128 ms and by the data file's start, split and one-minute sync while audio records, and kept queued while the fingerprint analyses a chunk. Last: the capture ring holds 8 s, and the main loop writes one block ahead of the task list if it ever passes half full ([SHIMMER3R_AUDIO.md](SHIMMER3R_AUDIO.md) §4) |

> **Bit 25 polls on purpose.** While a reply is held, `TASK_BT_REPLY_RETRY`
> re-arms itself each time it runs, so the main loop does not sleep until the
> reply is in the ring. That lasts milliseconds and only happens while the ring
> is full. It is lowest priority, and data packets are refused meanwhile, so
> nothing above it is starved. The retry is not driven from the TX-complete
> interrupt because, on Shimmer3, that runs once per byte sent.

> **Bits 5 and 21 mean two different things.** Bit 5 is `TASK_USB_PROCESS_CMD`
> on Shimmer3R and `TASK_BT_CMD_STEP` on Shimmer3; bit 21 is
> `TASK_JUMP_TO_BOOT_LOADER` and `TASK_BT_MODE_CHECK`. The bit numbers are not a
> stable cross-platform identifier.

### 4.1 Priority is bit order

```c
for (i = 0; i < TASK_SIZE; i++) {
    task = 1UL << i;
    if (taskList & task) { ShimTask_clear(task); return task; }
}
```

`ShimTask_popNext` scans from bit 0 upward and returns the **lowest set bit**.
So **a task's bit number is its priority**, lower being higher priority, and
the enum order is the scheduling policy.

> **This is why the enum has ordering comments.** `TASK_SD_FILE_TRANSFER` is at
> bit 23 with a comment noting it is "*deliberately below `TASK_SDWRITE` and
> `TASK_DOCK_OR_USB_STATE_CHANGE`*" — a bulk transfer must never starve the
> logging write path or a dock event. **Inserting a task in the middle
> silently reprioritises everything above it.** Add new tasks at the top of the
> numbering unless you have thought about where they belong.

> **A task can only be pending once.** Setting a bit that is already set is a
> no-op, so two events arriving before the task runs produce one execution.
> Anything that must not be coalesced needs its own counter.

### 4.2 The main loop

```c
void ShimTask_NORM_manage(void)
{
    TASK_IRQ_DISABLE();
    if (taskList == 0U)
        platform_sleepWhenNoTask();   /* entered with interrupts masked */
    TASK_IRQ_ENABLE();

    executingTask = ShimTask_popNext();
    if (executingTask != TASK_NONE)
        switch (executingTask) { /* dispatch */ }
}
```

Cooperative and run-to-completion: a task runs to the end before the next is
considered. **There is no preemption between tasks**, with one deliberate
exception on Shimmer3, below.

> **The empty check and the sleep are one step.** If an interrupt queued a task
> between them, its wake-up request would find the CPU still awake and do
> nothing, and the part would then sleep with the task pending until some
> unrelated interrupt. So the check runs with interrupts masked and
> `platform_sleepWhenNoTask` is entered with them still masked. It has to sleep
> in a way that a pending interrupt still ends: `LPM3_bits + GIE` on MSP430,
> which unmasks and sleeps in one instruction, or `WFI` on Cortex-M, which
> wakes on an interrupt that is pending while masked. **Unmasking before the
> sleep reopens the window.** Only the check is masked, not the
> `ShimTask_popNext` scan, which would otherwise hold interrupts off for tens of
> microseconds on Shimmer3. The check used to be `popNext` itself, made with
> interrupts on.

> **A long task delays everything, including sampling on Shimmer3.** There the
> sample path runs as `TASK_GATHER_DATA` (§6), so a long Bluetooth response
> pushes samples late. That is what the stuck-task watchdog in §4.4 is for.
> Shimmer3R gathers in the sample interrupt (§6), so its samples do not wait
> for a task.
>
> **The one exception is the data file's SD write on Shimmer3.** While
> `TASK_SDWRITE` runs and sensing is on, the card driver's waits
> (`wait_ready()` and `rcvr_datablock()` in shimmer3-firmware's
> `Shimmer_Driver/FatFs/mmc.c`) call `ShimTask_serviceSamplingWhileSdBusy`. It
> runs any queued `TASK_SAMPLE_MPU9150_MAG`, `TASK_SAMPLE_BMPX80_PRESS` and
> `TASK_GATHER_DATA` nested inside the write, in task-loop order, and drains
> the sample ring into free SD buffers (`ShimSens_saveDataWhileSdBusy`). So a
> card that stalls no longer holds samples back. Other card accesses (opening
> the file, `sdlog.cfg`, the flush at a stop) do not do this.
> [SD_CARD_FORMAT](SHIMMER3_SD_CARD_FORMAT.md) §4.1 has the buffer side.

### 4.3 Setting a task from an interrupt

`ShimTask_set` returns whether the device was idle when the task was queued,
and on Shimmer3R does extra work when called from an ISR:

```c
if (__get_IPSR() != 0) {
    HAL_PWR_DisableSleepOnExit();
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
}
```

Without this the Cortex-M would return from the interrupt straight back to
sleep and the task would not run until something else woke the part.

> **There is no Shimmer3 equivalent** — the MSP430's sleep exit is handled
> differently, through the return-from-interrupt status bits.

> **On Cortex-M every update of `taskList` is masked.** Main and interrupts at
> several NVIC priorities set and clear tasks, and on Cortex-M GCC does `|=` and
> `&= ~` as a load, a modify and a store. If an interrupt set a task between
> the load and the store, the store would put back the stale copy and the task
> would be lost. So `ShimTask_set`, `ShimTask_clear` and the clear in
> `ShimTask_popNext` save PRIMASK, mask, and restore it. The window is the
> update itself, plus, in `ShimTask_set`, the idle check before it. That way the
> value it reports was read from the same `taskList` the bit is ORed into. The
> `popNext` scan stays unmasked (§4.2). Restoring, rather than unmasking, keeps an ISR or an
> already-masked caller masked. **MSP430 masks nothing here:** cl430 updates
> each 16-bit half with a single `OR.W` or `AND.W` on memory, at every level
> from -O0 to -O4. Interrupts are taken only between instructions, so each half
> is atomic, and neither half's update touches the other's bits.

### 4.4 Stuck-task watchdog

| Constant | S3 | S3R |
|---|---|---|
| `TASK_STUCK_TIMEOUT_S` | 5 s | 5 s |
| `TASK_STUCK_RESET_TIMEOUT_S` | 10 s | 10 s |
| Units | 32768 Hz ticks | milliseconds |

`ShimTask_executionStart` and `ShimTask_executionEnd` bracket each dispatch when
`TEST_TASK_MONITOR` is enabled: a task still running after 5 s is considered
stuck, and 10 s triggers a reset.

> **The monitor is behind `TEST_TASK_MONITOR`.** If that is not defined in a
> given build, there is no stuck-task protection at all.

### 4.5 FreeRTOS variant

The header aliases every entry point:

```c
#if USE_FREERTOS
#define ShimTask_manage  S4_RTOS_Task_manage
...
#else
#define ShimTask_manage  ShimTask_NORM_manage
#endif
```

Neither Shimmer3 nor Shimmer3R uses it; it exists for the Shimmer4 SDK. All
behaviour described here is the `NORM` path.

## 5. Boot

`boot_stage_t` sequences startup, and the LEDs display progress and faults
([SHIMMER3_LED_FEEDBACK.md](SHIMMER3_LED_FEEDBACK.md) §5):

| Stage | Meaning |
|---|---|
| `BOOT_STAGE_START` | Entry |
| `BOOT_STAGE_I2C` | Sensor bus bring-up |
| `BOOT_STAGE_BLUETOOTH` | Radio bring-up |
| `BOOT_STAGE_BLUETOOTH_FAILURE` | Radio failed |
| `BOOT_STAGE_CONFIGURATION` | Configuration and calibration load |
| `BOOT_STAGE_END` | Normal operation |

`shimmerStatus.bootTimePerStageMs` accumulates per stage and is compared
against per-stage timeouts.

> **`BOOT_STAGE_BLUETOOTH_FAILURE` is a stage, not a flag.** It sits between
> `BLUETOOTH` and `CONFIGURATION` in the enum, and the LED code tests for it
> directly rather than testing a timeout — which is why a radio failure shows
> immediately while the other two faults wait for their timeouts.

`LogAndStream_init` initialises every module in a fixed order, then clears
`shimmerStatus`, then queues `TASK_BATT_READ` as the first work item:

```
ShimTask_init, ShimBatt_init, ShimConfig_reset, ShimSd_init,
ShimSdDataFile_init, ShimSdCfgFile_init, ShimSdHead_reset, ShimSens_init,
ShimDock_resetVariables, ShimBrd_init, ShimEeprom_init, ShimLeds_varsInit,
ShimBtn_init, ShimEvt_init, ShimRtc_init
```

> **The `memset` of `shimmerStatus` happens *after* every module init.** Any
> module that sets a status flag in its own init has that flag erased. Set
> status only from `LogAndStream_init` onwards.

## 6. The data path

1. A hardware timer fires at the configured rate.
2. The ISR calls `ShimSens_sampleTimerTriggered`, which timestamps the packet
   and hands off to `platform_gatherData` — and what happens next is the
   platform's choice, not a queued task in every case:
   - **Shimmer3R** does not override the hook, so the weak default in
     `platform_api.c` runs `ShimSens_gatherData` **inline, in the ISR**, and
     returns 0 (do not wake the MCU). `TASK_GATHER_DATA` is never queued.
   - **Shimmer3** overrides it (`main.c:899`). With MCU ADC channels enabled it
     starts the DMA conversion and returns 0, and the conversion's completion
     carries the packet on; with no analog channels it queues
     `TASK_GATHER_DATA` and returns 1 to wake the MCU.
3. `ShimSens_gatherData` collects the enabled channels into the packet buffer,
   in the fixed order `ShimSens_configureChannels` established. It first checks
   that the slot it would fill is actually a packet in progress: a gather left
   queued for a packet the fail-safe has since released must not run, or it
   fills a slot nothing has stamped.
4. If logging, `ShimSdDataFile_writeToBuff` takes the record from
   `PACKET_TIMESTAMP_IDX` for `dataLen - 1` bytes.
5. If streaming, the CRC is appended per the session mode and the packet is
   handed to the Bluetooth writer.
6. A record that does not fit the SD buffer in progress closes it: the buffer
   is queued, `TASK_SDWRITE` is set to write it, and the record begins the next
   buffer. If every buffer is already queued the record is dropped and counted.
   The buffer state machine is `SDCard/shimmer_sd_write_buf.c` — task-loop
   context only, and exercised by a host test. See
   [SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md) §4.1.

> **The ring refuses more than it used to, on purpose.** A tick whose slot is
> still being gathered is skipped; a gather queued for a released packet is
> refused; a completion that does not match a packet in progress is dropped;
> the drain emits only completed slots. Each is counted in `sensing.ring.diag`.
> The fail-safe that releases a stuck packet is a ~100 ms wall-clock timeout
> converted to a period count at `ShimSens_startSensing` — not a fixed number
> of samples, which shrank as the sample rate rose and made an ordinary SD
> write look like a hang. See
> [SHIMMER3_SD_CARD_FORMAT.md](SHIMMER3_SD_CARD_FORMAT.md) §4.1.

Channel order and encodings are in
[SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §4-5.

> **Sampling above 4096 Hz is refused.** `ShimSens_startSensing` bails out with
> a comment — "*Please don't go too fast, Thx, Best Regards.*" — leaving
> `sensing` clear. A host requesting a higher rate gets no error, just a device
> that does not start.

> **Zero enabled channels is also refused**, silently, in the same way.

## 7. Runtime coordination

On this platform the runtime-coordination problem is **who owns the SD card**.

The most intricate state machine outside sync, in `log_and_stream_common.c`:

| Function | Purpose |
|---|---|
| `LogAndStream_updateDockedStateAndCheckChanged` | Debounced dock/USB detection |
| `LogAndStream_dockOrUsbStateUpdate` | Reacts to a change |
| `LogAndStream_setupDock` / `setupUndock` | Transitions |
| `LogAndStream_assignSdToUsb` / `assignSdToDock` / `releaseSdToMcu` | Hands the card between owners |
| `LogAndStream_sdWaitAndAbort` | Waits for in-flight SD activity to finish |

The card has exactly one owner at a time: the MCU for logging, or the host as
mass storage. Handing it over requires the current owner to quiesce first,
which is what `LogAndStream_sdWaitAndAbort` does.

On Shimmer3R the owner (`shimmerStatus.sdOwner`) also decides which host link
runs, so only one of USB-C and the dock UART is up at a time:

| Rule | Where |
|---|---|
| USB-C owns: USB up, dock UART off. The dock owns: dock UART up, USB off. No owner (the MCU): both off | `assignSdToUsb`, `assignSdToDock`, `releaseSdToMcu` |
| The owner keeps the card while it stays connected; connecting the other changes nothing | `LogAndStream_setupDock` |
| When the owner is removed, whatever is still connected takes over; with both connected and no owner (power-up), USB-C | `LogAndStream_setupDock` |
| Removing both sets the owner back to the MCU, card or no card | `releaseSdToMcu` |
| Sensing turns both links off; a link connected meanwhile is not started | `ShimSens_startSensing`, `LogAndStream_allowDockComms` |
| When sensing stops, only the owner's link comes back; an owner no longer connected is settled by the dock set-up task | `LogAndStream_restoreOwnerComms` (DEV-1650) |

Both links feed one command parser (`ShimDock_rxCallback`), which does not
record where a byte came from, and replies go to USB whenever it is up. Two
links up at once would mix two hosts' commands, so the rules above must hold
after every transition.

> **A stale card state across a re-dock is a real failure mode on Shimmer3R.**
> `Board_sd2Mcu()` is what re-establishes MCU ownership, and omitting it after
> a power cycle of the card leaves the SDMMC peripheral pointing at a card that
> is no longer in the state it thinks. Anything that changes this path needs
> testing across repeated dock/undock cycles, not just one.

An undock event is deliberately delayed — `undockEvent` and
`time_newUnDockEvent` implement a settling period so a bouncing connector does
not start and stop logging repeatedly. Dock/USB state changes are debounced at
`DOCK_USB_DEBOUNCE_MS` = 50 ms, and the undock-start path waits `TIMEOUT_100_MS`
(3277 ticks, 100 ms) after a new undock event before acting.

## 8. Adding a subsystem

1. Put platform-independent logic in a new `common` directory.
2. Declare any hardware access you need in `log_and_stream_externs.h` and
   implement it in **both** platform repositories.
3. If it needs deferred work, add a `TaskId_t` — think about where in the bit
   order it belongs (§4.1) — and a `switch` case in `ShimTask_NORM_manage`.
4. Add configuration to `gConfigBytes` in the reserved ranges, and mirror to
   the SD header if a trial needs to record it.
5. Build for both platforms.
6. Add a document to `docs/` and link it from `docs/README.md`.

## Still unverified / not found in code

- ~~Which platforms override which `platform_*` weak defaults~~ — resolved by
  grepping definitions outside the submodule (`PLATFORM_WEAK` defaults
  excluded):

  | Hook | Shimmer3 | Shimmer3R | Default if not overridden |
  |---|---|---|---|
  | `platform_reset` | yes | yes | no-op |
  | `platform_delayMs` | yes | yes | no-op |
  | `platform_getTick` | yes | yes | 0 |
  | `platform_processHwRevision` | yes | **no** | no-op |
  | `platform_initGpioForRevision` | yes | yes | no-op |
  | `platform_gatherData` | yes (starts the ADC DMA, or queues `TASK_GATHER_DATA`) | **no** | calls `ShimSens_gatherData()` directly |
  | `platform_crcData` | yes (MSP430 hardware CRC16) | **no** (deliberate, see below) | software CRC (`ShimSwCrc_calc`) |
  | `platform_crcData16` | **no** | **no** | software CRC, 16-bit length (`ShimSwCrc_calc16`) |
  | `platform_isDockUartInitialised` | yes | yes | false |
  | `platform_isUsbUartInitialised` | **no** (no USB) | yes | false |
  | `platform_sleepWhenNoTask` | yes (LPM3) | yes (Sleep / WFI; none while a USB host has the device configured, DEV-192) | no-op (busy loop) |
  | `platform_ledTickElapsedRtcTicks` | yes (`main.c`) | yes (`tim.c`) | 0 |
  | `platform_ledTickShift` | yes (`main.c`) | yes (`tim.c`) | no-op |
  | `platform_watchdogLongOperationBegin`, `platform_watchdogLongOperationEnd` | **no** (no hardware watchdog) | yes (`main.c`, DEV-699) | no-op |

  The last two rows were checked at `shimmer3-firmware` @ `5e31618` and
  `shimmer3r-firmware` @ `58c29980`. Since the weak attribute moved off the
  prototypes, each override in the table is a strong symbol, and `nm` shows it
  as `T` in the platform's object.

  Two consequences worth knowing. First, **Shimmer3R runs the software CRC**
  for every Bluetooth, dock and SD-transfer checksum, and does so deliberately.
  It did not start that way: `Shimmer_Driver/hal_CRC.c` used to define
  `platform_CrcData` — capital *C* — which did not match the weak symbol, was
  never called, and left the configured CRC peripheral idle while reading as
  though it were live. DEV-1003 removed the peripheral rather than fixing the
  name, because measurement did not support keeping it: the STM32 CRC unit is
  2.8–4.6x faster per byte, but it cannot pay for its own AHB clock at any
  packet rate this firmware produces, and the software implementation sustains
  ~2.8 MB/s against a Bluetooth link that manages a small fraction of that. If
  a workload ever does need it — an OTA image check is the plausible one — the
  peripheral is a CubeMX checkbox away, and would want CRC-32 rather than the
  `0x1021`/`0xB0CA` wire configuration. Second,
  **Shimmer3R samples in interrupt context**: with `platform_gatherData` not
  overridden, the RTC wake-up-timer callback runs `ShimSens_gatherData()`
  inline and `TASK_GATHER_DATA` is never queued on that platform.
- ~~Where the sample timer ISR queues `TASK_GATHER_DATA`~~ — resolved. Both
  platforms enter through `ShimSens_sampleTimerTriggered()` (`Sensing/`), which
  stamps the packet and calls `platform_gatherData()`. **Shimmer3**:
  `TIMER0_B0_ISR` (`main.c`) → if any MCU ADC channel is enabled,
  `Dma0ConversionStart()` and the ADC-complete path in `adc.c` runs
  `GSR_range()` and then `ShimTask_set(TASK_GATHER_DATA)`; with no ADC channels
  the ISR queues the task immediately. **Shimmer3R**:
  `HAL_RTCEx_WakeUpTimerEventCallback` (`rtc.c`) → the weak default →
  `ShimSens_gatherData()` directly; the task is only ever *cleared* on
  Shimmer3R.
- ~~`TASK_CFGCH`~~ — resolved: dead. No `ShimTask_set(TASK_CFGCH)` and no
  `case` for it anywhere in `log-and-stream-common` or either platform. DEV-1486
  removed it and gave its bit to `TASK_BT_CMD_STEP`.
- ~~Whether `TEST_TASK_MONITOR` is enabled in shipping builds~~ — resolved: it
  is not per-platform. `log_and_stream_definitions.h` defines it `0`, so the
  stuck-task monitor is compiled out on both platforms.
- **The `USE_FREERTOS` path.** Aliased throughout but not built by either
  generation; the `S4_RTOS_*` implementations belong to the `SHIMMER4_SDK`
  target and were not examined.
