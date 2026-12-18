# System Architecture & Execution Model

This document describes the software architecture, safety-critical constraints, boot/clock initialization, memory maps, and deterministic 400 Hz execution schedule implemented across the 6-device avionics suite.

---

## 1. Four-Layer Portability Contract

The codebase is partitioned into four strict layers so `drivers/` and `core/` compile **unchanged** across `rp2040`, `rp2350`, `host_test`, and a future **STM32 + FreeRTOS** flight computer.

| Layer | Directory | Allowed Includes | Hardware Knowledge | Changes on Port to STM32 + FreeRTOS |
| :--- | :--- | :--- | :--- | :--- |
| **Layer 1: Arch** | `arch/` | MCU startup/linker/clocks, `core/app.h`, `hal/hal.h` | Startup assembly, vector table, linker map, PLL/XOSC clocks, top-level scheduler (`main.c`) | Replaced (`arch/freertos/`) |
| **Layer 2: HAL** | `hal/` | `hal/hal.h`, target `regs.h` (or host libc in `hal/host/`) | Memory-mapped registers, `SPI0/1`, `I2C0`, `UART0`, `USB CDC`, `TIMER`, GPIO/pads | Re-implemented behind `hal/hal.h` (`hal/stm32/`) |
| **Layer 3: Drivers** | `drivers/` | `hal/hal.h`, `<stdint.h>`, `<stddef.h>` | Sensor/flash register maps & fixed-point math only — **never sees GPIO pins or MCU addresses** | **Unchanged** |
| **Layer 4: Core** | `core/` | `drivers/*.h`, `core/*.h`, `hal/hal.h`, `<stdint.h>`, `<stddef.h>` | Application logic, boxcar/peak tracking, pad `P0`, CRC-16 flash logger, seqlock, SoA ring, CSV formatting — **no `main()`** | **Unchanged** |

### Link-Time HAL Polymorphism (Zero Function Pointers, Zero `#ifdef`)

Target binding happens strictly at **compile/link time** in the [Makefile](../Makefile):
- **`TARGET=rp2040`** and **`TARGET=rp2350`** compile the shared peripheral drivers in `hal/rp_common/{hal_spi.c,hal_i2c.c,hal_uart.c,hal_usb_cdc.c,hal_time.c}` and `arch/common/main.c`, while `-Ihal/$(TARGET)` selects `hal/rp2040/regs.h` or `hal/rp2350/regs.h`, paired with `arch/$(TARGET)/{clocks.c,startup.S,linker.ld}` and `boot2.S` (RP2040) or `image_def.S` (RP2350).
- **`TARGET=host_test`** compiles the identical `core/{app.c,telemetry.c,flash_log.c}` and `drivers/{bmp280.c,mpu6500.c,lis3dh.c,adxl345.c,mmc56x3.c,w25qxx.c}` sources against `hal/host/hal_sim.c` and `tests/test_main.c` using native `gcc`.

Because there are no indirect calls, the call graph is static and GCC `-fstack-usage` emits exact `static` stack bounds for every function.

---

## 2. NASA/JPL Power of 10 Compliance & Static Bounds

The firmware builds with `-std=c99 -Wall -Wextra -Wpedantic -Werror` and `-ffreestanding -fno-builtin -nostdlib` (MCU targets):
- **No recursion or `goto`:** All control flow is structured and acyclic.
- **No dynamic memory allocation:** Zero `malloc`/`free`, no heap section in linker scripts.
- **No function pointers:** Link-time HAL selection yields a fully static call graph.
- **Freestanding runtime (`core/libc_min.c`):** Provides bounded byte-loop `memcpy`, `memset`, `memmove`, and `memcmp`, built with `-fno-tree-loop-distribute-patterns` so GCC cannot transform loops back into self-recursive calls. Linked with `-lgcc` for Arm EABI 64-bit division (`__aeabi_ldivmod` in BMP280 pressure compensation on Cortex-M0+).
- **Explicit error handling:** Every fallible HAL and driver call returns `hal_status_t`.

### Compile-Time Bounded Loop Limits

Every hardware wait and buffer traversal has a fixed compile-time upper bound. Only the top-level super-loop `for (;;)` in `arch/common/main.c` and `Default_Handler` in `startup.S` are non-terminating.

| Subsystem / File | Constant / Bound | Value | Timeout / Overflow Behavior |
| :--- | :--- | ---: | :--- |
| `arch/*/clocks.c` | `XOSC_POLL_LIMIT` / `PLL_POLL_LIMIT` | `1,000,000` | Returns early without hanging |
| `arch/*/clocks.c` | `CLK_POLL_LIMIT` | `100,000` | Returns early without hanging |
| `hal/rp_common/hal_spi.c` | `RESET_POLL_LIMIT` / `SPI_POLL_LIMIT` | `200,000` | De-asserts CS high and returns `HAL_ERR_TIMEOUT` |
| `hal/rp_common/hal_spi.c` | `HAL_SPI_MAX_XFER` | `264 B` | Rejects `0` or `> 264 B` with `HAL_ERR_PARAM` |
| `hal/rp_common/hal_i2c.c` | `I2C_POLL_LIMIT` / `HAL_I2C_MAX_XFER` | `200,000` / `32 B` | Checks `TX_ABRT`; returns `HAL_ERR_DEVICE`/`BUS`/`TIMEOUT` |
| `hal/rp_common/hal_i2c.c` | Bus recovery clock pulse cap | `9` clocks | Frees stuck `SDA` at boot without hanging |
| `hal/rp_common/hal_time.c` | `DELAY_MAX_US` / `DELAY_LOOP_LIMIT` | `50,000 µs` / `20,000,000` | Clamps delay; pumps UART/USB every 256 iterations |
| `hal/rp_common/hal_uart.c` | `UART_PUMP_MAX` | `32 B` | Caps bytes pushed to PL011 FIFO per pass |
| `drivers/bmp280.c` | `IM_UPDATE_TRIES` | `10` (× 1 ms) | Returns `HAL_ERR_TIMEOUT` if NVM copy stalls |
| `core/flash_log.c` | Boot blank-page binary search | `24` steps | `O(log N)` up to 4 GB; `<= 16` SPI reads for 16 MB |
| `core/snapshot.h` | `SNAPSHOT_MAX_RETRIES` | `3` | Returns `0` (leaves caller copy untouched) |
| `core/telemetry.c` | `telem_append_str` cap | `256` chars | Truncates at `cap`; `telem_format_csv` returns `0` |
| `core/app.c` | `avionics_step_io` RX byte cap | `16 B` / pass | Bounds ground-command parsing per loop pass |

### Measured Footprint & Stack Budget

Measured via `arm-none-eabi-size` (`-O2 -Wl,--gc-sections`) and GCC `-fstack-usage`:

| Target | `.text` (Flash) | `.data` | `.bss` (Static RAM) | Total Image | UF2 Size | Heap |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: |
| **rp2040** (Pico W) | `20,080 B` (0.96%) | `16 B` | `20,304 B` (7.51%) | `40,400 B` | `40,448 B` (79 blocks) | `0 B` |
| **rp2350** (Pico 2) | `19,744 B` (0.47%) | `16 B` | `20,304 B` (3.87%) | `40,064 B` | `39,936 B` (78 blocks) | `0 B` |

- **Static RAM Breakdown (`.bss = 20,304 B`):**
  - `telem_ring_t s_ring` (`core/app.c`, 256-entry SoA history ring): `~14,860 B`
  - `hal_usb_cdc.c`: `s_ring[2048]` + `s_banner[512]` + `s_rx_ring[64]` + `s_ep0_scratch[64]` (`~2,740 B`)
  - `core/flash_log.c`: double-buffered `s_stage[2][256]` + `s_io_page[256]` + `s_line[192]` (`~1,000 B`)
  - `core/app.c`: `s_banner_buf[512]` + `s_line_buf[192]` + device structs & accumulators (`~1,150 B`)
  - `hal_uart.c`: `s_ring[512]` (`~520 B`)
- **Static Stack Usage (`build/<target>/**/*.su`):** Every compiled function reports `static` stack usage (zero `dynamic` frames):

| Function | RP2040 Frame | RP2350 Frame | Notes |
| :--- | ---: | ---: | :--- |
| `avionics_step_telem_50hz` | `296 B` | `272 B` | Largest frame (`telem_sample_t` snapshot copy) |
| `flash_log_dump_step` | `136 B` | `120 B` | Unpacks 48 B records from file-static `s_io_page` |
| `avionics_step_imu_400hz` | `72 B` | `72 B` | Local sensor sample structs |
| `mpu6500_read_sample` | `64 B` | `72 B` | 14-byte burst buffer |
| `bmp280_init` | `64 B` | `64 B` | 24-byte calibration buffer (uses scatter-gather SPI) |
| `avionics_init` | `64 B` | `48 B` | Sequential 6-device bring-up |
| `hal_usb_cdc_poll` | `48 B` | `40 B` | Polled EP0/EP2 state machine |
| `hal_spi_transfer_sg` | `40 B` | `48 B` | Zero-copy streaming transfer |
| `w25q_page_program_start` | `40 B` | `32 B` | Streams directly from static staging page |

Worst-case total call-chain stack depth stays under **1 KB** (out of 264 KB SRAM on RP2040 and 512 KB SRAM on RP2350).

---

## 3. Boot Sequence, Memory Maps & Clock Tree

### RP2040 (Pico W — Cortex-M0+)
- **Linker layout (`arch/rp2040/linker.ld`):** `FLASH` at `0x10000000` (`2048K`), `RAM` at `0x20000000` (`264K`, `__stack_top = 0x20042000`).
- `.boot2` at `0x10000000` embeds the verbatim 256-byte W25Q080 QSPI stage-2 bootloader (`arch/rp2040/boot2.S`, CRC32 `0x7a4eb274`, link-time `ASSERT(SIZEOF(.boot2) == 256)`), which enables XIP and points `VTOR` to `.vectors` at `0x10000100`.
- `arch/rp2040/startup.S` reserves `SVCall`, `PendSV`, and `SysTick` slots for future FreeRTOS use, initializes `.data`/`.bss`, calls `clocks_init()`, and branches to `main()`.

### RP2350 (Pico 2 — Cortex-M33)
- **Linker layout (`arch/rp2350/linker.ld`):** `FLASH` at `0x10000000` (`4096K`), `RAM` at `0x20000000` (`512K`, `__stack_top = 0x20080000`), plus `SCRATCH_X`/`SCRATCH_Y` (`0x20080000..0x20082000`).
- `.vectors` (512-byte aligned, full 68-entry table = 16 Cortex-M33 exceptions + 52 external IRQs, `272 B`) starts at `0x10000000`, followed immediately at `0x10000110` by `.image_def` (`arch/rp2350/image_def.S`, Arm Secure executable `0x10210142`), asserted `<= 0x10001000`.
- `arch/rp2350/startup.S` (built with `-mfloat-abi=soft -mno-unaligned-access` since all math is integer fixed-point) masks IRQs (`cpsid i`), parks Core 1 if ever entered, initializes `MSP` and clears NVIC `ICER`/`ICPR`, sets `SCB->VTOR` (`0xE000ED08`), initializes `.data`/`.bss`, calls `clocks_init()`, and enters `main()`.

### Dual-PLL Clock Tree (`arch/rp2040/clocks.c` & `arch/rp2350/clocks.c`)

```mermaid
flowchart LR
    XOSC["XOSC (12 MHz crystal)"] --> CLKREF["clk_ref (12 MHz)"]
    XOSC --> PLLSYS["PLL_SYS (12 * 125 / 6 / 2 = 125 MHz)"]
    XOSC --> PLLUSB["PLL_USB (12 * 100 / 5 / 5 = 48 MHz)"]
    XOSC --> CLKPERI["clk_peri (12 MHz, AUXSRC=XOSC)"]

    PLLSYS --> CLKSYS["clk_sys (125 MHz CPU)"]
    CLKSYS --> I2C0["I2C0 DW_apb_i2c (HCNT=125, LCNT=187 -> 400 kHz)"]
    PLLUSB --> CLKUSB["clk_usb (48 MHz USB CDC)"]
    CLKPERI --> SPI0["SPI0 Sensors (CPSDVSR=12 -> 1.0 MHz)"]
    CLKPERI --> SPI1["SPI1 NOR Flash (CPSDVSR=2 -> 6.0 MHz)"]
    CLKPERI --> UART["UART0 (IBRD=6, FBRD=33 -> 115200 baud)"]
    CLKREF --> TICK["1 us Timer Tick (/12: WATCHDOG_TICK RP2040, TICKS TIMER0 RP2350)"]
```

- **Lock-free 64-bit Microsecond Clock (`hal/rp_common/hal_time.c`):** `hal_time_now_us()` reads `TIMERAWH` (`+0x24`), `TIMERAWL` (`+0x28`), then `TIMERAWH` again, re-reading `TIMERAWL` once if the low word wrapped (~71.6 min). Constant time, zero loops, no latch side effects.

---

## 4. Deterministic 400 Hz Super-Loop & Staggered Schedule

`arch/common/main.c` calls `(void)avionics_init()` (deliberately continuing into the loop on partial sensor faults so diagnostics and 1 Hz auto-reprobing remain live) and runs a fixed-period **`2500 µs` (`400 Hz`)** deadline scheduler:

```mermaid
flowchart TD
    BOOT["Reset_Handler -> clocks_init() -> main()"] --> INIT["avionics_init() (50 ms settle, SPI0 I2C lockout, probe 6 devices, # boot banner)"]
    INIT --> LOOP["Idle Pass: avionics_step_io() (UART0 pump, USB CDC poll, RX #INFO/#DUMP/#ERASE)"]
    LOOP --> CHECK{"(int64_t)(now - next) >= 0 ?"}
    CHECK -- "No" --> LOOP
    CHECK -- "Yes" --> OVR{"(now - next) > 2500 us ?"}
    OVR -- "Yes" --> NOTE["avionics_note_overrun(); next = now"] --> ADV["next += 2500 us"]
    OVR -- "No" --> ADV
    ADV --> IMU["Every tick (400 Hz): avionics_step_imu_400hz() (MPU + LIS3DH + ADXL345)"]
    IMU --> SLOT{"slot = tick & 7"}
    SLOT -- "0" --> S0["avionics_step_baro_50hz() (BMP280)"] --> INC["tick++"]
    SLOT -- "2" --> S2["avionics_step_mag_50hz() (MMC56x3)"] --> INC
    SLOT -- "4" --> S4["avionics_step_telem_50hz() (snapshot, ring, CSV/dump, LED)"] --> INC
    SLOT -- "6" --> S6["avionics_step_flash_50hz() (async W25Qxx page write / erase)"] --> INC
    SLOT -- "1,3,5,7" --> INC
    INC --> LOOP
```

### Staggered `tick mod 8` Timing Budget (`20 ms` / 50 Hz Cycle)

Every 50 Hz peripheral runs on its own dedicated even tick (`0, 2, 4, 6`), separated by `5.0 ms`. Worst-case tick duration stays **`<= 600 µs` (`< 25%` of the `2500 µs` budget)**:

| Tick (`tick & 7`) | Phase | 400 Hz SPI0 IMUs (`~245 µs`) | Scheduled 50 Hz Task | Est. Worst-Case Tick |
| :---: | :---: | :--- | :--- | :---: |
| `0` | `0.0 ms` | `MPU` (`125 µs`) + `LIS` (`60 µs`) + `ADXL` (`60 µs`) | `avionics_step_baro_50hz()` — `BMP280` read + comp (`~75 µs`) | **`~320 µs`** |
| `1` | `2.5 ms` | `MPU` + `LIS` + `ADXL` | Completes 200 Hz IMU pair #1 | **`~260 µs`** |
| `2` | `5.0 ms` | `MPU` + `LIS` + `ADXL` | `avionics_step_mag_50hz()` — `MMC56x3` 9 B `I2C0` read (`~300 µs`) | **`~545 µs`** |
| `3` | `7.5 ms` | `MPU` + `LIS` + `ADXL` | Completes 200 Hz IMU pair #2 | **`~260 µs`** |
| `4` | `10.0 ms` | `MPU` + `LIS` + `ADXL` | `avionics_step_telem_50hz()` — snapshot, ring, CSV/dump, LED (`~60 µs`) | **`~305 µs`** |
| `5` | `12.5 ms` | `MPU` + `LIS` + `ADXL` | Completes 200 Hz IMU pair #3 | **`~260 µs`** |
| `6` | `15.0 ms` | `MPU` + `LIS` + `ADXL` | `avionics_step_flash_50hz()` — `RDSR1` (`~5 µs`), flush 256 B page (`~350 µs`) | **`~600 µs`** |
| `7` | `17.5 ms` | `MPU` + `LIS` + `ADXL` | Completes 200 Hz pair #4 + 8-sample 50 Hz boxcar & peak Z | **`~260 µs`** |
| *Idle* | *Continuous* | — | `avionics_step_io()` — `UART0` FIFO pump, `USB CDC` poll, RX command parser | — |

### Concurrency Primitives Ready for FreeRTOS
1. **Bounded Seqlock (`core/snapshot.h`):** Single-writer `snapshot_write()` + multi-reader `snapshot_read()` (`SNAPSHOT_MAX_RETRIES = 3`, `hal_memory_barrier()` = Arm `dmb`) lets future FreeRTOS `TelemetryTask` / `LoggerTask` read consistent estimator snapshots without mutexes.
2. **256-Entry SoA Ring (`core/ringbuf.h`):** `telem_ring_t` holds 5.12 s of full multi-sensor frames in power-of-two masked arrays with free-running `head`/`tail` indices.
3. **Run-to-Completion Steps (`core/app.h`):** None of the `avionics_step_*` functions block or own a thread loop, so FreeRTOS tasks can call them directly.
