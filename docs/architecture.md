# System Architecture & Execution Model

This document describes the software architecture, safety-critical constraints, boot/clock initialization, memory maps, and deterministic 400 Hz execution schedule implemented in the firmware.

---

## 1. Four-Layer Portability Contract

The codebase is partitioned into four strict layers so that `drivers/` and `core/` compile **unchanged** across `rp2040`, `rp2350`, `host_test`, and the planned Phase 2 **STM32 + FreeRTOS** flight computer.

| Layer | Directory | Allowed Includes | Hardware Knowledge | Changes on Port to STM32 + FreeRTOS |
| :--- | :--- | :--- | :--- | :--- |
| **Layer 1: Arch** | `arch/` | MCU startup/linker/clocks, `core/app.h`, `hal/hal.h` | Startup assembly, vector table, linker map, PLL/XOSC clocks, top-level scheduler (`main.c`) | Replaced (`arch/freertos/`) |
| **Layer 2: HAL** | `hal/` | `hal/hal.h`, target `regs.h` (or host libc in `hal/host/`) | Memory-mapped registers, SPI/UART/USB-CDC/timer hardware, GPIO/pads | Re-implemented behind `hal/hal.h` (`hal/stm32/`) |
| **Layer 3: Drivers** | `drivers/` | `hal/hal.h`, `<stdint.h>`, `<stddef.h>` | Sensor register maps & math only — **never sees GPIO pins or MCU addresses** | **Unchanged** |
| **Layer 4: Core** | `core/` | `drivers/*.h`, `core/*.h`, `hal/hal.h`, `<stdint.h>`, `<stddef.h>` | Application logic, boxcar/peak tracking, pad `P0`, seqlock, SoA ring, CSV formatting — **no `main()`** | **Unchanged** |

### Link-Time HAL Polymorphism (Zero Function Pointers, Zero `#ifdef`)

Rather than using runtime function-pointer vtables or `#ifdef TARGET_RP2040` conditionals inside portable modules, target binding happens exclusively at **compile/link time** in the [Makefile](../Makefile):

- **`TARGET=rp2040`** and **`TARGET=rp2350`** both compile the shared peripheral drivers in `hal/rp_common/{hal_spi.c,hal_uart.c,hal_usb_cdc.c,hal_time.c}` and `arch/common/main.c`, while `-Ihal/$(TARGET)` selects either `hal/rp2040/regs.h` or `hal/rp2350/regs.h`, paired with `arch/$(TARGET)/{clocks.c,startup.S,linker.ld}` and `boot2.S` (RP2040) or `image_def.S` (RP2350).
- **`TARGET=host_test`** compiles the identical `core/{app.c,telemetry.c}` and `drivers/{bmp280.c,adxl345.c}` sources against `hal/host/hal_sim.c` and `tests/test_main.c` using native `gcc`.

Because there are no indirect calls, the entire call graph is statically analyzable and `-fstack-usage` emits exact `static` stack frame sizes for every function.

---

## 2. NASA/JPL Power of 10 Compliance & Static Bounds

The firmware is built with `-std=c99 -Wall -Wextra -Wpedantic -Werror` and `-ffreestanding -fno-builtin -nostdlib` (MCU targets), adhering to adapted NASA/JPL Power of 10 safety rules:

- **No recursion or `goto`:** All control flow is structured and acyclic.
- **No dynamic memory allocation:** No `malloc`/`free`, no heap section in either linker script. All rings, device descriptors, and line buffers are statically allocated at link time or fixed-size stack frames.
- **No function pointers:** Link-time HAL selection keeps the call graph static.
- **Freestanding runtime (`core/libc_min.c`):** Under `-ffreestanding -nostdlib`, GCC may still synthesize calls to `memcpy`, `memset`, `memmove`, and `memcmp` for struct assignments and zero-initialization. `core/libc_min.c` supplies bounded byte-loop implementations and is compiled specifically with `-fno-tree-loop-distribute-patterns` (see [Makefile](../Makefile)) so GCC cannot turn those loops back into self-recursive library calls. Linking with `-lgcc` supplies Arm EABI helpers such as `__aeabi_ldivmod` for the 64-bit BMP280 pressure compensation divide on Cortex-M0+.
- **Explicit status checking:** Every fallible HAL and driver call returns `hal_status_t` (`HAL_OK`, `HAL_ERR_TIMEOUT`, `HAL_ERR_PARAM`, `HAL_ERR_BUS`, `HAL_ERR_DEVICE`, `HAL_ERR_NOT_READY`).

### Compile-Time Bounded Loop Limits

Every hardware wait and buffer traversal has a fixed compile-time upper bound. The only non-terminating loops are the intentional `for (;;)` super-loop in `arch/common/main.c` and the `Default_Handler` fault trap in `startup.S`.

| Subsystem / File | Constant / Bound | Value | Timeout / Overflow Behavior |
| :--- | :--- | ---: | :--- |
| `arch/*/clocks.c` | `XOSC_POLL_LIMIT` | `1,000,000` | Returns early; runs on fallback ROSC |
| `arch/*/clocks.c` | `PLL_POLL_LIMIT` | `1,000,000` | Skips switching clock source to unlocked PLL |
| `arch/*/clocks.c` | `CLK_POLL_LIMIT` | `100,000` | Returns early without hanging |
| `hal/rp_common/hal_spi.c` | `RESET_POLL_LIMIT` | `200,000` | Returns `HAL_ERR_TIMEOUT` |
| `hal/rp_common/hal_spi.c` | `SPI_POLL_LIMIT` | `200,000` | De-asserts CS high and returns `HAL_ERR_TIMEOUT` |
| `hal/rp_common/hal_spi.c` | RX FIFO drain loop | `16` | Drains 8-entry PL022 RX FIFO before asserting CS |
| `hal/rp_common/hal_spi.c` | `HAL_SPI_MAX_XFER` | `32 B` | Rejects transfers `0` or `> 32` with `HAL_ERR_PARAM` |
| `hal/rp_common/hal_time.c` | `DELAY_MAX_US` / `DELAY_LOOP_LIMIT` | `50,000 µs` / `20,000,000` | Clamps delay; pumps UART/USB every 256 iterations |
| `hal/rp_common/hal_uart.c` | `UART_PUMP_MAX` | `32 B` | Caps bytes pushed to PL011 FIFO per pump call |
| `drivers/bmp280.c` | `IM_UPDATE_TRIES` | `10` (× 1 ms) | Returns `HAL_ERR_TIMEOUT` if NVM copy stalls |
| `core/snapshot.h` | `SNAPSHOT_MAX_RETRIES` | `3` | Returns `0` (leaves caller copy untouched) |
| `core/telemetry.c` | `telem_append_str` loop cap | `128` chars | Truncates at `cap`; `telem_format_csv` returns `0` |

### Static RAM & Stack Budget

Measured via `arm-none-eabi-size` and GCC `-fstack-usage` (`build/<target>/**/*.su`):

- **Static RAM (`.bss = 9,836 B`, `.data = 12 B` on both targets):**
  - `telem_ring_t s_ring` (`core/app.c`): 256-entry Structure-of-Arrays history ring (~6,668 B)
  - `hal_usb_cdc.c`: `s_ring[2048]` (2,048 B) + `s_banner[256]` (256 B) + `s_ep0_scratch[64]` (64 B) + endpoint state
  - `hal_uart.c`: `s_ring[512]` (512 B) + head/tail indices
  - `core/app.c`: `bmp280_dev_t`, `adxl345_dev_t`, `snapshot_t`, boxcar/P0 accumulators and telemetry counters
- **Stack Usage (`-fstack-usage`):** Every single function reports `static` stack usage (zero `dynamic` frames):

| Function | RP2040 Frame | RP2350 Frame | Notes |
| :--- | ---: | ---: | :--- |
| `avionics_step_telem_50hz` | `296 B` | `288 B` | Largest frame; includes `char line[96]` + snapshot copy |
| `update_banner` | `288 B` | `288 B` | Local `char banner[256]` (boot & sensor recovery only) |
| `bmp280_init` | `112 B` | `112 B` | Local 24-byte calibration buffer + SPI transfer buffers |
| `bmp280_read_sample` | `96 B` | `88 B` | 6-byte burst buffer + SPI transfer buffers |
| `hal_usb_cdc_poll` | `48 B` | `40 B` | Polled EP0/EP2 control & bulk state machine |
| `hal_delay_us` | `48 B` | `32 B` | Calls `hal_uart_pump()` during waits |
| `telem_append_u32` | `48 B` | `40 B` | 10-digit decimal conversion scratch |
| `avionics_step_imu_400hz` | `40 B` | `40 B` | Local `adxl345_sample_t` |
| `avionics_step_baro_50hz` | `40 B` | `32 B` | Local `bmp280_sample_t` |
| `main` | `32 B` | `32 B` | Super-loop deadline state |

Worst-case total call-chain stack depth stays well below **1 KB** (out of 264 KB SRAM on RP2040 and 512 KB SRAM on RP2350).

---

## 3. Boot Sequence, Memory Maps & Clock Tree

### RP2040 (Pico W — Cortex-M0+)

- **Linker layout (`arch/rp2040/linker.ld`):**
  - `FLASH`: `0x10000000`, length `2048K` (2 MB)
  - `RAM`: `0x20000000`, length `264K` (`__stack_top = 0x20042000`)
  - `.boot2` at `0x10000000` — link-time `ASSERT(SIZEOF(.boot2) == 256)` embeds the verbatim 256-byte W25Q080 QSPI stage-2 bootloader (`arch/rp2040/boot2.S`, CRC32 `0x7a4eb274`) which configures XIP and points `VTOR` to `0x10000100`.
  - `.vectors` aligned to 256 bytes at `0x10000100` (`KEEP(*(.vectors))`), followed by `.text`/`.rodata`, `.data` (LMA in Flash, VMA in RAM), and `.bss`.
- **Startup (`arch/rp2040/startup.S`):** Vector table reserves `SVCall`, `PendSV`, and `SysTick` slots for future FreeRTOS use. `Reset_Handler` copies `.data` from `__data_load__` to `__data_start__..__data_end__`, zeroes `__bss_start__..__bss_end__`, calls `clocks_init()`, then branches to `main()`.

### RP2350 (Pico 2 — Cortex-M33 + FPU)

- **Linker layout (`arch/rp2350/linker.ld`):**
  - `FLASH`: `0x10000000`, length `4096K` (4 MB)
  - `RAM`: `0x20000000`, length `512K` (`__stack_top = 0x20080000`)
  - No `boot2` is required. `.vectors` (128-byte aligned) starts at `0x10000000`, followed immediately by `.image_def` (`arch/rp2350/image_def.S`) with link-time `ASSERT(ADDR(.image_def) + SIZEOF(.image_def) <= 0x10001000)` so the RP2350 boot ROM finds the `IMAGE_DEF` block (`0xffffded3`, Arm Secure executable `0x10210142`, end marker `0xab123579`) within the first 4 KB of flash.
- **Startup (`arch/rp2350/startup.S`):** Includes the full Cortex-M33 exception table (`MemManage`, `BusFault`, `UsageFault`, `SecureFault`, `DebugMon`, plus reserved `SVCall`, `PendSV`, `SysTick`). `Reset_Handler` explicitly sets:
  1. `SCB->VTOR` (`0xE000ED08`) = `__vectors_start__`.
  2. `SCB->CPACR` (`0xE000ED88`) bits 20–23 (`0xF << 20`) to grant full access to `CP10`/`CP11` (single-precision `fpv5-sp-d16` FPU), followed by `dsb` and `isb`.
  3. `.data` copy, `.bss` zero-fill, `clocks_init()`, and `main()`.

### Dual-PLL Clock Tree (`arch/rp2040/clocks.c` & `arch/rp2350/clocks.c`)

Both MCU targets configure an identical clock tree from the external **12 MHz crystal oscillator (`XOSC`)**:

```mermaid
flowchart LR
    XOSC["XOSC (12 MHz crystal)"] --> CLKREF["clk_ref (12 MHz)"]
    XOSC --> PLLSYS["PLL_SYS (12 * 125 / 6 / 2 = 125 MHz)"]
    XOSC --> PLLUSB["PLL_USB (12 * 100 / 5 / 5 = 48 MHz)"]
    XOSC --> CLKPERI["clk_peri (12 MHz, AUXSRC=XOSC)"]

    PLLSYS --> CLKSYS["clk_sys (125 MHz CPU)"]
    PLLUSB --> CLKUSB["clk_usb (48 MHz USB CDC)"]
    CLKPERI --> SPI["SPI0 & SPI1 (CPSDVSR=6 -> 2.0 MHz)"]
    CLKPERI --> UART["UART0 (IBRD=6, FBRD=33 -> 115200 baud)"]
    CLKREF --> TICK["1 us Timer Tick (/12: WATCHDOG_TICK on RP2040, TICKS TIMER0 on RP2350)"]
```

- Keeping `clk_peri` directly on `12 MHz XOSC` guarantees fixed, PLL-independent baud and SPI clock dividers across both chips (`115200` baud on PL011 with `IBRD=6, FBRD=33` -> ~0.08% error; `2.0 MHz` SPI on PL022 with `CPSDVSR=6, SCR=0`).
- **Lock-free 64-bit Microsecond Clock (`hal/rp_common/hal_time.c`):** `hal_time_now_us()` reads `TIMERAWH` (`+0x24`), `TIMERAWL` (`+0x28`), then `TIMERAWH` again. If the low 32-bit word wrapped between reads (~71.6 minutes), it re-reads `TIMERAWL` once. Because `TIMERAW*` registers have no latch side effects (unlike `TIMEHR`/`TIMELR`), the function is constant-time, loop-free, and safe from interrupts or debuggers.

---

## 4. Deterministic 400 Hz Super-Loop & RTOS Migration

The shared entry point in `arch/common/main.c` calls `(void)avionics_init()`—deliberately continuing into the loop even if a sensor is absent so diagnostic frames and automatic re-probing remain active—and runs a fixed-period **`2500 µs` (`400 Hz`)** deadline scheduler:

```mermaid
flowchart TD
    BOOT["Reset_Handler -> clocks_init() -> main()"] --> INIT["avionics_init() (50 ms LDO settle, probe BMP280 & ADXL345, emit # boot banner)"]
    INIT --> LOOP["Super-Loop Pass: avionics_step_io() (pump UART0 FIFO + poll USB CDC)"]
    LOOP --> CHECK{"(int64_t)(now - next) >= 0 ?"}
    CHECK -- "No" --> LOOP
    CHECK -- "Yes" --> OVR{"(now - next) > 2500 us ?"}
    OVR -- "Yes" --> NOTE["avionics_note_overrun(); next = now"] --> ADV["next += 2500 us"]
    OVR -- "No" --> ADV
    ADV --> IMU["Every tick (400 Hz): avionics_step_imu_400hz()"]
    IMU --> BARO{"(tick & 7) == 0 ? (50 Hz)"}
    BARO -- "Yes" --> BSTEP["avionics_step_baro_50hz()"] --> TELEM
    BARO -- "No" --> TELEM{"(tick & 7) == 4 ? (50 Hz, +10 ms phase)"}
    TELEM -- "Yes" --> TSTEP["avionics_step_telem_50hz()"] --> INC["tick++"]
    TELEM -- "No" --> INC
    INC --> LOOP
```

### Tick Schedule (`tick mod 8`, 20 ms Cycle)

| Tick (`tick & 7`) | Offset in 20 ms Cycle | Work Executed |
| :---: | ---: | :--- |
| `0` | `0.0 ms` | `avionics_step_imu_400hz()` (pair sample 1/2, window 1/8) + `avionics_step_baro_50hz()` (BMP280 read, `P0`/altitude) |
| `1` | `2.5 ms` | `avionics_step_imu_400hz()` (completes 200 Hz pair) |
| `2` | `5.0 ms` | `avionics_step_imu_400hz()` |
| `3` | `7.5 ms` | `avionics_step_imu_400hz()` (completes 200 Hz pair) |
| `4` | `10.0 ms` | `avionics_step_imu_400hz()` + `avionics_step_telem_50hz()` (snapshot, ring push, CSV TX, reprobe/diag, LED) |
| `5` | `12.5 ms` | `avionics_step_imu_400hz()` (completes 200 Hz pair) |
| `6` | `15.0 ms` | `avionics_step_imu_400hz()` |
| `7` | `17.5 ms` | `avionics_step_imu_400hz()` (completes 200 Hz pair + 8-sample 50 Hz window & peak Z) |
| *Idle* | *Continuous* | `avionics_step_io()` drains UART0 TX ring (up to 32 B/pass) and services USB CDC endpoints |

Staggering telemetry (`tick 4`) by **10 ms** from barometer acquisition (`tick 0`) spreads SPI and formatting load evenly across the 20 ms frame period. If any pass ever slips past `next + 2500 µs`, `avionics_note_overrun()` latches `TELEM_FLAG_OVERRUN` (`0x80`) for the next telemetry frame and resynchronizes `next = now + 2500 µs` to prevent runaway catch-up bursts.

### Concurrency Primitives Ready for Phase 2 FreeRTOS

1. **Bounded Seqlock (`core/snapshot.h`):** `snapshot_t` pairs a `volatile uint32_t seq` counter with a `telem_sample_t` payload and `hal_memory_barrier()` (`dmb` on Arm). A single writer increments `seq` to odd before copying and to even after copying; any reader retries at most `SNAPSHOT_MAX_RETRIES = 3` times before returning `0` without blocking. Under FreeRTOS, the estimator task publishes state through `snapshot_write()` and telemetry/logger tasks read consistent copies via `snapshot_read()` with **no mutexes**.
2. **256-Entry Structure-of-Arrays History Ring (`core/ringbuf.h`):** `telem_ring_t` stores 5.12 seconds of 50 Hz telemetry (`TELEM_RING_CAP = 256`, power-of-two masked) in contiguous per-field arrays (`t_us[]`, `ax[]`, `ay[]`, `az[]`, `peak_az[]`, `press_pa[]`, `temp_c100[]`, `alt_cm[]`, `flags[]`) with free-running `head`/`tail` indices and an `overwritten` counter.
3. **Run-to-Completion Step Contract (`core/app.h`):** None of the `avionics_step_*` functions block or own a thread loop, so a Phase 2 FreeRTOS `EstimatorTask` (`vTaskDelayUntil(2.5 ms)`) and `TelemetryTask` invoke the exact same functions compiled from the unchanged `core/` directory.
