# Shimmer3R Peripheral Allocation

Which STM32U5 peripheral instance serves which part, so that adding a sensor or
a signal does not collide with something already there.

The Shimmer3R counterpart to a bus-allocation map. Read this before assigning a
pin, a timer channel or an EXTI line.

> **Verified against** — the revisions these claims were read from.
>
> - `shimmer3r-firmware` @ `a8f105e5` — `Core/Src/` peripheral initialisers,
>   `Core/Src/spi.c` and `Core/Src/i2c.c` channel configurators,
>   `Shimmer_Driver/hal_FactoryTest.h` (which enumerates the bus-to-part
>   mapping as test IDs).
> - `log-and-stream-common` @ `f3cf73e`.
> - **Re-read at `shimmer3r-firmware` @ `a1ca4cb9` (v1.01.029):** the GPDMA
>   channel users (`Core/Src/gpdma.c`, `linked_list.c`,
>   `Shimmer_Driver/hal_Audio.c`), the IWDG (`MX_IWDG_Init` in
>   `Core/Src/main.c`, `iwdg.c`), the initialiser list (`Core/Src/`), and the
>   pins Appendix A lacked (`LogAndStream_Shimmer3R_UBGA132_SMPS.ioc`). Only
>   these claims were checked at this revision.

> **Shimmer3R only.** The Shimmer3 equivalent is an MSP430 allocation and is
> not covered here.

**Source references:**

| Layer | File |
|---|---|
| Peripheral initialisers | `Core/Src/{spi,i2c,adc,tim,sdmmc,usart,gpdma,linked_list,gpio,rng,iwdg,mdf}.c` (`crc.c` until the hardware CRC was removed) |
| Bus-to-part mapping | `Core/Src/spi.c`, `Core/Src/i2c.c`; `Shimmer_Driver/hal_FactoryTest.h` |
| Channel ordering | [SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §4.2 |
| Test IDs | [SHIMMER3R_FACTORY_TEST_REPORT.md](SHIMMER3R_FACTORY_TEST_REPORT.md) §4 |

---

## 1. Sensor bus allocation

This is the authoritative mapping, cross-checked between the channel
configurators and the factory-test registry, which names the bus for each part:

| Bus | Parts | Factory test |
|---|---|---|
| **SPI1** | ADS7028 external ADC, LSM6DSV (low-noise accel + gyro), BMP390 / BMP581 (pressure), ADXL371 (high-g accel) | `S3R_TEST_0015` – `0018` |
| **SPI2** | LIS3MDL (alt. mag), LIS2DW12 (wide-range accel) | `S3R_TEST_0019`, `0020` |
| **SPI3** | ADS1292R (ExG) | `S3R_TEST_0021` |
| **I2C1** | LIS2MDL (mag), CAT24C16 (EEPROM) | `S3R_TEST_0022`, `0023` |
| **I2C4** | CAT24C16 on a test rig, or the GSR fixture | `S3R_TEST_0024`, `0025` |

> **SPI1 is heavily loaded and I2C1 is nearly empty.** Four sampled parts share
> SPI1, including the external ADC that carries every analog channel; I2C1
> carries one sensor and the EEPROM. A new high-rate part should go on SPI2 or
> SPI3 rather than SPI1.

> **Almost everything moved from I2C to SPI relative to Shimmer3.** On Shimmer3
> the gyro, wide-range accel, mag and pressure sensor were all on I2C. On
> Shimmer3R only the LIS2MDL magnetometer remains on I2C1. That is why the
> per-generation channel order differs so much
> ([SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §4).

> **I2C4 is a production-test bus, not a product bus** on most models. Both its
> tests report "not applicable for this model" on hardware without GSR. Do not
> assume it is available for a new part without checking the model matrix.

## 2. Peripheral instances in use

From the `Core/Src` initialisers:

| Peripheral | Instances | Purpose |
|---|---|---|
| SPI | `hspi1`, `hspi2`, `hspi3` | Sensor buses, §1 |
| I2C | `hi2c1`, `hi2c4` | Sensor bus and test bus, §1 |
| ADC | `hadc1`, `hadc2`, `hadc4` | MCU-internal measurements |
| SDMMC | `hsd1` | SD card |
| UART | `huart1`, `huart3` (`huart6` initialised, used only under `SHIMMER4_SDK`) | `huart1` dock (115200), `huart3` Bluetooth; no debug UART |
| TIM | `htim2`, `htim3`, `htim6`, `htim7`; `TIM1`, `TIM16` and `TIM17` set up register by register, outside the HAL (§3) | LED PWM and blink, delays; TTL input capture; factory-test LSE measurement |
| GPDMA | multiple | SPI, USART3 and I2C1 transfers, and ADC1 (channel 2, a linked list); channel 11 carries the microphone (ADF1) into a circular ring of linked-list nodes, one interrupt per block (DEV-99). SDMMC1 uses its own internal DMA |
| CRC | — in the firmware; the boot stage drives it register by register | **Removed from the firmware (DEV-1003).** Was configured (poly `0x1021`, init `0xB0CA`) but never called; the firmware's checksums run the shared software CRC by design. See `SHIMMER3_ARCHITECTURE_OVERVIEW` for the measurements, and for the conditions that would justify bringing it back. **The boot stage uses it (DEV-699)**: `BootStage/boot_hw.c` sets it up without the HAL for the image CRC-32 (zlib polynomial, input reversed by word, output reversed), after checking it against the software CRC on a test block, and falls back to the software CRC if they differ. See [SHIMMER3R_FIRMWARE_UPDATE.md](SHIMMER3R_FIRMWARE_UPDATE.md) §6 |
| RNG | `hrng` | Initialised, no consumer |
| IWDG | `hiwdg` | Independent watchdog, 10 s (LSI / 128, reload 2499), started by `Watchdog_start()` and fed once per main-loop pass; long operations are bracketed so the LED timer feeds it meanwhile. The boot stage starts it first with about 65 s (LSI / 512) to cover the firmware's start-up (DEV-699). See [SHIMMER3_POWER_MANAGEMENT.md](SHIMMER3_POWER_MANAGEMENT.md) |
| ADF (MDF block) | `AdfHandle0` (ADF1) | Microphone (PDM). Owned by `Shimmer_Driver/hal_Audio.c`, which serves the factory test and audio recording, one at a time (DEV-99) |

> **The microphone's interrupts sit below the sampling interrupt.** The RTC wake-up
> that drives sampling is at priority 1. GPDMA1 channel 11 (one per captured block,
> which only stamps it) is at 2, and ADF1 (error flags, counted only) at 7, both
> set in the `.ioc` and checked by `scripts/check_cubemx_guards.sh`. Before DEV-99
> they were 1 and 0, and an audio prototype that copied 4 KB per interrupt at
> priority 1 delayed sample stamps by up to 0.95 ms and lost single samples at
> 1024 Hz.

> **The MCU ADCs are not the sensor ADC.** `hadc1`, `hadc2` and `hadc4` measure
> MCU-internal quantities — reference, core voltage, battery pin, die
> temperature, which are `S3R_TEST_0007` through `0010`. Every *sensor* analog
> channel goes through the external ADS7028 on SPI1. This is why
> `ShimBrd_areMcuAdcsUsedForSensing()` gates whether `ADC_configureChannels`
> contributes any channels at all
> ([SHIMMER3_ARCHITECTURE_OVERVIEW.md](SHIMMER3_ARCHITECTURE_OVERVIEW.md) §6).

## 3. Timers

`htim2`, `htim3`, `htim6` and `htim7` are initialised by CubeMX and referenced
heavily. Three more timers are set up register by register outside the HAL,
so they appear in no `MX_*_Init` and in no `.ioc`:

| Timer | Owner | When |
|---|---|---|
| `TIM1` | The TTL input: `PE9` as `TIM1_CH1`, rising edges on CC1 and falling on CC2, both from TI1, at 1 MHz (`Shimmer_Driver/hal_EventCapture.c`, [SHIMMER3_EVENT_CHANNEL.md](SHIMMER3_EVENT_CHANNEL.md)) | Only while `ttlInputEnable` is set and a logging session or an opted-in Bluetooth host takes the edges (SHIMMER3_EVENT_CHANNEL.md §3.3) |
| `TIM16`, `TIM17` | The factory test's LSE measurement (`Shimmer_Driver/hal_FactoryTest.c`) | Only during that test |

`htim1` is not declared anywhere; its one appearance is a commented-out
`HAL_TIM_Base_MspDeInit(&htim1)` in `spi.c`.

> **Check the register-level users before claiming a timer.** CubeMX shows
> `TIM1`, `TIM16` and `TIM17` as free, and the code that uses them does not
> go through the HAL.

## 4. EXTI lines

`Core/Src/gpio.c` enables `EXTI1_IRQn` and `EXTI6_IRQn`.

> **An EXTI line is shared by pin number across every port.** `EXTI9` is
> occupied by VBUS detection, which means **PE9 cannot be used as an interrupt
> source** even though the pin itself is otherwise free. That is why the TTL
> input on PE9 is read by `TIM1` input capture instead (§3). Capture is an
> alternate-function mode, which leaves the EXTI line alone; when capture is
> disarmed PE9 goes back to a plain input, not to the EXTI mode CubeMX gives
> it, which would take `EXTI9` from `PA9`.

> **Check the EXTI line, not just the pin.** The STM32 external-interrupt
> controller multiplexes by pin number: `PA9`, `PB9`, `PC9`, `PE9` all contend
> for `EXTI9`. A free pin on a taken line is not a free interrupt.

## 5. Adding a peripheral — checklist

1. **Pick a bus with headroom.** SPI2 or SPI3 for a new sampled part; SPI1 is
   the busiest (§1).
2. **Check the pin's alternate functions** for a timer channel or bus signal
   that already claims it.
3. **Check the EXTI line, by pin number, across all ports** (§4).
4. **Check DMA channel availability** — SPI, USART3, I2C1, ADC1 and the
   microphone already consume GPDMA channels (channels 3 and 12-15 are free).
5. **Add the channel to the right configurator**, in the position you want it
   in the packet — ordering is by append order, not by channel ID
   ([SHIMMER3_STREAMING_DATA_FORMAT.md](SHIMMER3_STREAMING_DATA_FORMAT.md) §4).
6. **Add a factory test** and take the next unused ID — do not reuse a gap
   ([SHIMMER3R_FACTORY_TEST_REPORT.md](SHIMMER3R_FACTORY_TEST_REPORT.md) §4).
7. **Keep the Shimmer3 build valid** if you touched anything in `common`
   ([SHIMMER3_BUILD_AND_PROGRAMMING.md](SHIMMER3_BUILD_AND_PROGRAMMING.md) §3).

## Appendix A. Pin map (STM32U5A5QJIxQ, UBGA132)

Extracted from `LogAndStream_Shimmer3R_UBGA132_SMPS.ioc` at the pinned revision.
"Signal" is the CubeMX alternate function; a bare `GPIO_*` signal is a plain
input or output. Pins not listed are unassigned. The debug pins (PA13, PA14,
PB3) and the oscillator pins (PC14, PC15, PH0, PH1) were added from the `.ioc`
at `a1ca4cb9`; they are unchanged since the pin.

| Pin | Signal | Label | Notes |
|---|---|---|---|
| PA0 | TIM2_CH1 | LED_UPR_RD | upper LED red PWM |
| PA1 | GPIO | DOCK_DETECT | EXTI |
| PA2 | USART2_TX | BSL_TX | system-bootloader UART |
| PA3 | USART2_RX | BSL_RX | system-bootloader UART |
| PA6 | EXTI6 | USER_BTN | |
| PA8 | GPIO out | SW_MIC | microphone rail switch |
| PA9 | GPIO in / EXTI9 | USB_VBUS | `INT_LINE_USB_VBUS` |
| PA10 | GPIO out | CS_HIGH_G | high-g accelerometer chip select |
| PA11 | USB_OTG_HS_DM | | internal HS PHY |
| PA12 | USB_OTG_HS_DP | | internal HS PHY |
| PA13 | DEBUG_JTMS-SWDIO | | SWD |
| PA14 | DEBUG_JTCK-SWCLK | | SWD |
| PB1 | GPIO in | GPIO_INTERNAL3 | expansion |
| PB2 | GPIO in | GPIO_INTERNAL4 | expansion |
| PB3 | DEBUG_JTDO-SWO | | SWO trace |
| PB4 | SPI3_MISO | | EXG bus |
| PB5 | SPI3_MOSI | | EXG bus |
| PB6 | USART1_TX | DOCK_TXD | |
| PB7 | USART1_RX | DOCK_RXD | |
| PB8 | I2C1_SCL | | main sensor I2C bus |
| PB9 | I2C1_SDA | | main sensor I2C bus |
| PB10 | TIM2_CH3 | LED_UPR_GR | |
| PB11 | TIM2_CH4 | LED_UPR_BLU | |
| PB12 | EXTI12 | LIS2DW12_INT1 | |
| PB13 | SPI2_SCK | | sensing bus 2 |
| PB14 | SPI2_MISO | | sensing bus 2 |
| PB15 | SPI2_MOSI | | sensing bus 2 |
| PC0 | GPIO out | CS_ADS7028 | external ADC chip select |
| PC2 | GPIO out | CS_LSM6DSV | |
| PC3 | ADC1_IN4 / ADC2_IN4 | VBAT_SENSE | |
| PC4 | GPIO out | SW_SD_MCU_DOCK | SD card mux |
| PC5 | GPIO out | DETECT_N | |
| PC6 | GPIO | BT_CP_ROLE | |
| PC7 | GPIO out | SW_BT | Bluetooth rail switch |
| PC8-PC11 | SDMMC1_D0-D3 | | 4-bit SD bus |
| PC12 | SDMMC1_CK | | |
| PC13 | GPIO | GPIO_INTERNAL0 | EXTI |
| PC14 | RCC_OSC32_IN | | 32.768 kHz LSE crystal |
| PC15 | RCC_OSC32_OUT | | 32.768 kHz LSE crystal |
| PD0 | GPIO in | SD_DETECT_N | EXTI |
| PD1 | GPIO out | SW_FLASH | |
| PD2 | SDMMC1_CMD | | |
| PD3 | GPIO out | SW_SENSE | sensing rail switch |
| PD4 | GPIO | GPIO_INTERNAL1 | EXTI |
| PD5 | GPIO | GPIO_INTERNAL2 | |
| PD6 | GPIO out | CS_BMP390 | |
| PD7 | GPIO out | CS_LIS2DW12 | |
| PD8 | USART3_TX | BT_TXD | |
| PD9 | USART3_RX | BT_RXD | |
| PD10 | GPIO | BT_LP_MODE | |
| PD11 | USART3_CTS | BT_CTS | |
| PD12 | USART3_RTS | BT_RTS | EXTI when used as GPIO |
| PD13 | GPIO | BT_RST | |
| PD14 | GPIO | BT_CONNECTION | EXTI |
| PD15 | GPIO | BT_CYSPP | EXTI |
| PE0 | GPIO in | GPIO_INTERNAL5 | |
| PE2 | EXTI2 | LIS3MDL_DRDY | |
| PE3 | TIM3_CH1 | LED_LWR_RD | |
| PE4 | TIM3_CH2 | LED_LWR_GR | |
| PE5 | TIM3_CH3 | LED_LWR_BLU | |
| PE6 | GPIO out | CS_LIS3MDL | |
| PE7 | GPIO | LSM6DSV_INT1 | EXTI |
| PE8 | GPIO | BT_HOST_WAKE | |
| PE9 | GPIO / TIM1_CH1 | GPIO_EXTERNAL | pin 10 of the external (dock) connector; shares EXTI line 9 with `PA9`; `TIM1_CH1` (AF1) while the TTL input is armed |
| PE10 | EXTI10 | LIS2MDL_DRDY | |
| PE11 | EXTI11 | BMP390_INT | |
| PE12 | GPIO out | SW_SENSE_IO | |
| PE13 | SPI1_SCK | | sensing bus 1 |
| PE14 | SPI1_MISO | | sensing bus 1 |
| PE15 | SPI1_MOSI | | sensing bus 1 |
| PF0 | GPIO in | CHG_STAT1 | charger status |
| PF1 | GPIO in | CHG_STAT2 | charger status |
| PF3 | ADF1_CCK0 | MIC_CK | PDM microphone clock |
| PF4 | ADF1_SDI0 | MIC_SD | PDM microphone data |
| PF14 | I2C4_SCL | | factory-test rig bus |
| PF15 | I2C4_SDA | | factory-test rig bus |
| PG9 | SPI3_SCK | | EXG bus |
| PH0 | RCC_OSC_IN | | 16 MHz HSE crystal |
| PH1 | RCC_OSC_OUT | | 16 MHz HSE crystal |
| PH3 | | | BOOT0 |

Bus ownership as wired in `spi.c` / `i2c.c`: `hspi1` → `hspiSensing1`, `hspi2`
→ `hspiSensing2`, `hspi3` → `hspiExg`, `hi2c1` → `hi2cMainBus`; `hi2c4` is used
only by the factory test (GSR rig and alternate EEPROM). Which sensor sits on
which SPI bus follows from the chip-select pins above but is decided in the
per-sensor drivers, not in the pin map.

## Still unverified / not found in code

- ~~The full pin map~~ — resolved: the appendix below reproduces every pin the
  CubeMX project assigns (83 pins since the debug and oscillator pins were added, `LogAndStream_Shimmer3R_UBGA132_SMPS.ioc`,
  STM32U5A5QJIxQ).
- ~~Which GPDMA channel serves which peripheral~~ — resolved (`Core/Src`):
  `GPDMA1` channel 0 `USART3_RX`, 1 `USART3_TX`, 2 `ADC1` (linked list,
  `MX_ADCQueue_Config`), 4 `SPI1_RX`, 5 `SPI1_TX`, 6 `SPI2_RX`, 7 `SPI2_TX`,
  8 `SPI3_RX`, 9 `SPI3_TX`, 10 `I2C1_RX`, 11 `ADF1` (the microphone ring,
  `hal_Audio.c`). Channels 3 and 12-15 are free. SDMMC1 uses its own internal
  DMA. Channels 2 and 11 were already configured at `a8f105e5`.
- ~~What `htim1` currently drives~~ — resolved: no HAL handle; `TIM1` is the
  TTL input capture, set up outside the HAL (§3). The LED PWM timers are
  `TIM2` (upper RGB,
  `PA0`/`PB10`/`PB11`) and `TIM3` (lower RGB, `PE3`/`PE4`/`PE5`), both
  prescaler 48, period 255.
- ~~`hadc4`'s role~~ — resolved: `ADC4` is configured for `ADC_CHANNEL_VCORE`
  only. `ADC1` and `ADC2` both bring `PC3` (`VBAT_SENSE`) in as `IN4`;
  `hal_adc.c` uses `ADC1` as the sensing ADC (`hadcSensPtr`, which also
  sequences the `VREFINT`, `VBAT/4` and `TEMPSENSOR` debug channels) and
  `ADC2` as the battery ADC (`hadcBattPtr`).
- ~~Whether `EXTI9` is definitely VBUS~~ — resolved: `INT_LINE_USB_VBUS` is
  `EXTI9_IRQn` (`hal_Board.h`) and the pin is `PA9` `USB_VBUS` (`gpio.c`). It
  is not revision-dependent in the source; the other pin on line 9, `PE9`, is
  the `GPIO_EXTERNAL` header pin.
- ~~UART instance roles~~ — resolved (`usart.c` `setUartPeripheralPointers`):
  `huart1` = dock (`PB6` `DOCK_TXD`, `PB7` `DOCK_RXD`, 115200); `huart3` =
  Bluetooth (`PD8`/`PD9`, `CTS`/`RTS` on `PD11`/`PD12`, 1 Mbaud initial,
  retuned through `huartBt->Init.BaudRate`); `huart6` is the dock only under
  `SHIMMER4_SDK`. `USART2` on `PA2`/`PA3` is labelled `BSL_TX`/`BSL_RX` — the
  system bootloader's UART, not initialised by the application. There is no
  debug UART; the `swo.c` `huart1` route is commented out.
- ~~`hrng` usage~~ — resolved: `MX_RNG_Init()` is called from `main()` and
  nothing consumes it — no `HAL_RNG_GenerateRandomNumber` call outside the HAL
  driver. The peripheral is clocked for nothing.
