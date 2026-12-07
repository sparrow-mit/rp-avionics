# Rocket Avionics — Dual-SPI Bare-Metal Firmware

Bare-metal, zero-SDK, freestanding C99 + Thumb assembly rocket avionics firmware targeting **Raspberry Pi Pico W (`rp2040`)**, **Raspberry Pi Pico 2 (`rp2350`)**, and a **native Linux host simulator (`host_test`)**.

Designed around **NASA/JPL Power of 10** safety principles—zero heap allocation, zero function pointers, bounded hardware polling loops, static stack analysis (`-fstack-usage`), and strict link-time HAL isolation—so the portable `core/` and `drivers/` layers migrate cleanly to **STM32 + FreeRTOS** in Phase 2 without code changes.

---

## Feature Status (Phase 1 vs. Phase 2 Roadmap)

| Area | Phase 1 (Implemented) | Phase 2 (Planned — see [Implementation Guide](rocket_avionics_implementation_guide.md)) |
| :--- | :--- | :--- |
| **Targets & Boot** | Bare-metal `rp2040` (Cortex-M0+, 256 B W25Q080 `boot2`) & `rp2350` (Cortex-M33 + hardware FPU, ROM `IMAGE_DEF`); `PLL_SYS = 125 MHz`, `PLL_USB = 48 MHz`, `clk_peri = 12 MHz`, 1 µs hardware timer | STM32 + FreeRTOS port (`hal/stm32`, `arch/freertos`) using the same `core/` & `drivers/` |
| **Sensors** | Dedicated dual-SPI (Mode 3, 2 MHz): **BMP280 / BME280** barometer on `SPI0` (with Goertek `SPL06-001` clone detection) + **ADXL345 / GY-291** (`±16 g` full-res, 400 Hz) accelerometer on `SPI1` | — |
| **Signal Processing** | 400 Hz IMU polling -> 2-sample (200 Hz) anti-aliasing pair + 8-sample (50 Hz) boxcar average & signed peak-`az` impulse capture; 50 Hz baro -> 64-sample Q24.8 pad `P0` lock & first-order relative altitude (`cm`) | 3-state vertical Kalman filter (`[h, v, b]`), pad tilt/variance validation (`core/calib.[ch]`) |
| **Flight Logic & Safety** | Lock-free bounded seqlock (`snapshot_t`), 256-entry SoA history ring (`telem_ring_t`), overrun detection, 1 Hz auto-reprobe hot-plug recovery, GP15 fault blink codes | Flight FSM (`BOOT_CAL` -> `PAD_IDLE` -> `BOOST` -> `COAST` -> `APOGEE` -> `DROGUE` -> `MAIN` -> `LANDED`), warm-reset scratch persistence, hardware watchdog |
| **Telemetry & Tooling** | Simultaneous non-blocking **bare-metal USB CDC (`/dev/ttyACM0`)** + **`UART0` (`115200 8N1`)** 50 Hz ASCII CSV with DTR banner replay; `tools/make_uf2.py` & `tools/live_plot.py` (`matplotlib` / `curses`) | Packed binary telemetry with COBS framing & CRC-16/CCITT for radio & SPI NOR logging |
| **Verification** | Native `host_test` simulator (`hal/host/hal_sim.c`) compiled with ASan + UBSan; Bosch datasheet §3.12 compensation & 816-tick closed-loop tests | Synthetic trajectory replay & Kalman/FSM unit tests |

---

## Architecture & Repository Layout

Every portable layer communicates through strict header boundaries. Target selection happens entirely at **link time** via the `Makefile` (no function pointers, no `#ifdef` MCU branches inside `core/` or `drivers/`).

```mermaid
flowchart TD
    subgraph Arch["Layer 1: arch/ (Boot, Clocks, Linker, Super-Loop)"]
        A1["arch/common/main.c (400 Hz super-loop)"]
        A2["arch/rp2040/ (boot2, startup, clocks, linker)"]
        A3["arch/rp2350/ (image_def, startup+FPU, clocks, linker)"]
    end

    subgraph Core["Layer 4: core/ (Portable Application & Telemetry)"]
        C1["core/app.c (step functions, boxcar, P0 lock, reprobe)"]
        C2["core/telemetry.c (bounded CSV & hex formatters)"]
        C3["core/snapshot.h (seqlock) & core/ringbuf.h (256-SoA)"]
        C4["core/libc_min.c (freestanding mem* ops)"]
    end

    subgraph Drivers["Layer 3: drivers/ (Portable Sensor Drivers)"]
        D1["drivers/bmp280.c (BMP280 / BME280 + SPL06 diag)"]
        D2["drivers/adxl345.c (ADXL345 ±16g, shift scaling)"]
    end

    subgraph HAL["Layer 2: hal/ (Link-Time Hardware Abstraction)"]
        H0["hal/hal.h (portable contract)"]
        H1["hal/rp_common/ + hal/rp2040/regs.h"]
        H2["hal/rp_common/ + hal/rp2350/regs.h"]
        H3["hal/host/hal_sim.c (ASan/UBSan simulator)"]
    end

    Arch --> Core
    Core --> Drivers
    Core --> H0
    Drivers --> H0
    H0 -. "TARGET=rp2040" .-> H1
    H0 -. "TARGET=rp2350" .-> H2
    H0 -. "TARGET=host_test" .-> H3
```

### Directory Structure

```text
.
├── Makefile                                # Multi-target build (host_test, rp2040, rp2350, flash, size)
├── README.md                               # Project overview and quick start (this file)
├── rocket_avionics_implementation_guide.md # Original Rev 2 design spec & Phase 2 roadmap
├── docs/                                   # Technical documentation for the implemented firmware
│   ├── architecture.md                     # Layering, Power-of-10 bounds, boot/clocks, 400 Hz loop
│   ├── hardware-and-drivers.md             # Wiring, silicon guardrails, regs, BMP280 & ADXL345 internals
│   ├── telemetry-and-tools.md              # USB CDC + UART0 transport, CSV/flags spec, Python tools
│   └── testing-and-api.md                  # Public C API, host simulator, tests, troubleshooting
├── arch/
│   ├── common/main.c                       # Shared deterministic 400 Hz super-loop (RP2040 & RP2350)
│   ├── rp2040/                             # boot2.S, startup.S, clocks.c, linker.ld (2 MB Flash / 264 KB RAM)
│   └── rp2350/                             # image_def.S, startup.S (FPU), clocks.c, linker.ld (4 MB / 512 KB)
├── hal/
│   ├── hal.h                               # Pure portable HAL contract (no MCU headers)
│   ├── rp2040/regs.h                       # RP2040 peripheral base addresses, RESETS, SIO, USB offsets
│   ├── rp2350/regs.h                       # RP2350 peripheral base addresses, RESETS, SIO, TICKS offsets
│   ├── rp_common/                          # Shared RP2xxx drivers: hal_spi.c, hal_uart.c, hal_usb_cdc.c, hal_time.c
│   └── host/                               # hal_sim.h, hal_sim.c (scripted SPI sensors, fake clock, UART capture)
├── drivers/
│   ├── bmp280.[ch]                         # Bosch BMP280 / BME280 SPI driver & integer compensation
│   └── adxl345.[ch]                        # ADXL345 (GY-291) SPI driver & fixed-point mg conversion
├── core/
│   ├── app.[ch]                            # Run-to-completion step engine, boxcar/peak tracking, P0 lock
│   ├── telemetry.[ch]                      # Bounded ASCII CSV & diagnostic formatting (no printf)
│   ├── snapshot.h                          # Bounded lock-free seqlock for single-writer telemetry snapshots
│   ├── ringbuf.h                           # Fixed 256-entry Structure-of-Arrays (SoA) history ring buffer
│   └── libc_min.c                          # Freestanding memcpy/memset/memmove/memcmp for MCU builds
├── tests/
│   └── test_main.c                         # Host test suite (Bosch §3.12, IDs, ADXL, 816-tick loop, faults)
└── tools/
    ├── make_uf2.py                         # Zero-dependency flat-binary to UF2 packer (RP2040 & RP2350)
    └── live_plot.py                        # Live USB CDC / UART telemetry viewer (matplotlib GUI or curses TUI)
```

---

## Hardware Wiring Quick Reference (Pico W & Pico 2)

Each sensor uses its own dedicated SPI controller (`SPI0` and `SPI1`) so traffic to the barometer can never trigger the ADXL345's always-listening I2C interface while its `CS` is high.

| Peripheral | GPIO | Pico Pin | `FUNCSEL` | Signal | Breakout Pin | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **SPI0** | `GP2` | Pin 4 | `1` (SPI) | `SCK` | BMP280 `SCL` | SPI Mode 3 (`CPOL=1, CPHA=1`), 2.0 MHz |
| **SPI0** | `GP3` | Pin 5 | `1` (SPI) | `MOSI` | BMP280 `SDA` | **6-pin BMP280/BME280 required** (`CSB` exposed) |
| **SPI0** | `GP4` | Pin 6 | `1` (SPI) | `MISO` | BMP280 `SDO` | Internal pull-up enabled |
| **SPI0** | `GP5` | Pin 7 | `5` (SIO) | `CS` | BMP280 `CSB` | Manual active-low GPIO, driven high before SPI init |
| **SPI1** | `GP10` | Pin 14 | `1` (SPI) | `SCK` | GY-291 `SCL` | SPI Mode 3, 2.0 MHz (sensor max 5 MHz) |
| **SPI1** | `GP11` | Pin 15 | `1` (SPI) | `MOSI` | GY-291 `SDA` | |
| **SPI1** | `GP12` | Pin 16 | `1` (SPI) | `MISO` | GY-291 `SDO` | Internal pull-up enabled |
| **SPI1** | `GP13` | Pin 17 | `5` (SIO) | `CS` | GY-291 `CS` | Manual active-low GPIO, driven high before SPI init |
| **UART0** | `GP0` | Pin 1 | `2` (UART) | `TX` | USB-UART `RX` | `115200 8N1` (mirrors USB CDC `/dev/ttyACM0`) |
| **UART0** | `GP1` | Pin 2 | `2` (UART) | `RX` | USB-UART `TX` | Internal pull-up enabled |
| **GPIO** | `GP15` | Pin 20 | `5` (SIO) | `LED` | External LED + resistor | Heartbeat: ~2 Hz healthy, ~8 Hz sensor fault |
| **USB** | Native | USB port | — | CDC-ACM | Host `/dev/ttyACM0` | Bare-metal Full-Speed USB (`2E8A:000A`) |

> **Electrical Guardrails:**
> - **3.3 V only.** Power both sensors from `3V3(OUT)` (pin 36) and share ground with any external USB-UART adapter.
> - **Pico W / Pico 2 W reserved pins:** `GP23`, `GP24`, `GP25`, and `GP29` belong to the CYW43 wireless chip—do not connect peripherals to them or expect an onboard LED on `GP25`.

For pad settings, RP2350 pad isolation (`ISO`), and register maps, see [docs/hardware-and-drivers.md](docs/hardware-and-drivers.md).

---

## Quick Start

### Prerequisites
- **Host tests:** `gcc` with AddressSanitizer & UndefinedBehaviorSanitizer (`libasan`, `libubsan`)
- **MCU firmware:** `arm-none-eabi-gcc`, `arm-none-eabi-objcopy`, `arm-none-eabi-size`
- **Packaging & viewing:** `python3` (zero external Python dependencies required; `matplotlib` is optional for GUI plotting; `~/pico/elf2uf2` is used automatically for `rp2040` if present, otherwise `tools/make_uf2.py` handles both targets)

### Build & Test

```bash
# Run host unit tests (ASan + UBSan), then build both rp2040 and rp2350 UF2 images
make

# Run only the host simulator test suite
make test

# Build a single MCU target
make TARGET=rp2040      # -> build/rp2040/firmware.uf2 (Pico W)
make TARGET=rp2350      # -> build/rp2350/firmware.uf2 (Pico 2)

# Print Flash/RAM footprint for both targets
make size

# Remove all build artifacts
make clean
```

### Flash Over BOOTSEL

Hold **BOOTSEL** while plugging in the Pico W (`RPI-RP2`) or Pico 2 (`RP2350`), then run:

```bash
# Auto-detect board from INFO_UF2.TXT under /run/media/$USER/{RPI-RP2,RP2350}, build & flash
make flash

# Verify mounted board matches TARGET before flashing (aborts on mismatch)
make flash TARGET=rp2040
make flash TARGET=rp2350

# Override mount path explicitly
make flash MOUNT=/mnt/pico
```

### Live Telemetry

Telemetry streams simultaneously at **50 Hz** over native **USB CDC (`/dev/ttyACM0`)** and **`UART0` (`115200 8N1`)**:

```bash
# Auto-detect /dev/ttyACM* or /dev/ttyUSB* (matplotlib GUI if installed, else curses dashboard)
python3 tools/live_plot.py

# Explicit serial device and baud rate
python3 tools/live_plot.py /dev/ttyACM0
python3 tools/live_plot.py /dev/ttyUSB0 115200
```

Opening `/dev/ttyACM0` asserts `DTR`, causing the firmware to immediately replay its boot banner and sensor probe status:

```text
# boot rp2040
# bmp280 status=0 id=0x58
# adxl345 status=0 id=0xE5
# t_us,ax_mg,ay_mg,az_mg,peak_az_mg,press_pa,temp_c100,alt_cm,flags
1280000,8,-12,1000,1012,91245,2640,0,7
```

---

## Resource Footprint

Measured with `arm-none-eabi-size` (`-O2 -Wl,--gc-sections`) and `-fstack-usage`:

| Target | `.text` (Flash) | `.data` | `.bss` (Static RAM) | Total Image | UF2 Size | Heap | Max Single Stack Frame |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **rp2040** (Pico W) | `10,092 B` (0.48%) | `12 B` | `9,836 B` (3.64%) | `19,940 B` | `20,480 B` (40 blocks) | `0 B` | `296 B` (`static`) |
| **rp2350** (Pico 2) | `9,880 B` (0.24%) | `12 B` | `9,836 B` (1.88%) | `19,728 B` | `19,968 B` (39 blocks) | `0 B` | `288 B` (`static`) |

Every compiled function emits a `static` stack bound in `build/<target>/**/*.su`; worst-case total call-chain depth is well under 1 KB.

---

## Documentation Index

- **[Architecture & Execution Model](docs/architecture.md)** — Four-layer portability rules, NASA/JPL Power-of-10 bounds, static stack & RAM breakdown, RP2040/RP2350 boot & clock trees, deterministic 400 Hz super-loop, seqlock & SoA ring design.
- **[Hardware, Peripherals & Sensor Drivers](docs/hardware-and-drivers.md)** — Complete pinout, silicon guardrails, RP2040 vs. RP2350 register comparison, BMP280/BME280/SPL06 driver internals, ADXL345 scaling & boxcar/peak impulse processing.
- **[Telemetry Protocol, Diagnostics & Tools](docs/telemetry-and-tools.md)** — Dual USB CDC + UART0 transport internals, boot banner & `# diag` fault stream, 9-column CSV & `flags` bitmask reference, `live_plot.py` & `make_uf2.py` usage.
- **[API Reference, Testing & Troubleshooting](docs/testing-and-api.md)** — Complete C API reference across all headers, host simulator (`hal_sim`) & ASan/UBSan test suite walkthrough, hardware bring-up diagnostics, and Phase 2 extension hooks.
- **[Implementation Guide (Rev 2)](rocket_avionics_implementation_guide.md)** — Original design specification and detailed Phase 2 roadmap (3-state vertical Kalman filter, flight FSM, warm-reset scratch persistence, STM32 + FreeRTOS port).
