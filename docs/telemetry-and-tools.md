# Telemetry Protocol, Diagnostics & Host Tools

This document describes the dual-output non-blocking telemetry transport (`USB CDC` + `UART0`), the ASCII CSV and diagnostic wire protocol, fault/recovery reporting, and the Python utilities under `tools/`.

---

## 1. Dual-Transport Output Architecture

Every boot banner, `# diag` status line, and 50 Hz CSV frame written via `hal_uart_write()` is **simultaneously mirrored** to two hardware transports (`hal/rp_common/hal_uart.c`):

1. **Native Full-Speed USB CDC-ACM (`/dev/ttyACM0`):** Implemented bare-metal without SDK or interrupts in `hal/rp_common/hal_usb_cdc.c`.
2. **Hardware PL011 `UART0` (`GP0` TX / `GP1` RX, `115200 8N1`):** Wired for external USB-UART adapters, radio telemetry modules, or logic analyzers.

If USB CDC is enumerated (`hal_usb_cdc_connected() != 0`), `hal_uart_write()` returns the USB enqueue status; otherwise it returns the `UART0` ring status. Both transports are **strictly non-blocking** and enforce **whole-line atomicity**: if a line does not fit in the ring buffer, the entire line is dropped (no torn/partial CSV rows) and `TELEM_FLAG_UART_DROP` (`0x40`) is reported on the next frame.

### Bare-Metal Polled USB 2.0 CDC-ACM (`hal/rp_common/hal_usb_cdc.c`)

- **No interrupts, no heap, no unbounded loops:** `hal_usb_cdc_poll()` is invoked on every super-loop pass via `hal_uart_pump()`, and also every 256 iterations inside `hal_delay_us()` so USB enumeration stays responsive even during the 50 ms boot LDO settle delay and BMP280 soft-reset wait.
- **USB Identity:**
  - `idVendor`: `0x2E8A` (Raspberry Pi), `idProduct`: `0x000A` (Pico CDC)
  - Manufacturer: `"RocketAvionics"`
  - Product: `"Pico Dual-SPI Telemetry"`
  - Serial: `"rp2040-0001"` or `"rp2350-0001"` (`TARGET_NAME "-0001"`)
  - Interface 0 (CDC Control): Subclass `0x02` (ACM), Protocol `0x00` (intentionally `0x00` rather than AT commands so Linux `ModemManager` does not probe the port with `AT` strings).
  - Endpoints: `EP0` control (64 B), `EP1 IN` interrupt notification (8 B), `EP2 OUT` bulk RX (64 B, host RX bytes discarded), `EP2 IN` bulk TX (64 B).
- **2048-Byte TX Ring & Instant Linux Flush:** Bulk IN transfers cap chunks at `USB_BULK_CHUNK_MAX = 63` bytes (`< 64 B` max packet size). Because every bulk packet is a short packet, the Linux `cdc_acm` kernel driver flushes received data to user space immediately without waiting for a separate Zero-Length Packet (ZLP).
- **Automatic Banner Replay on `DTR`:** `hal_uart_set_banner()` stores the latest boot/sensor summary (up to `256` bytes) inside the USB driver. Whenever a host terminal opens `/dev/ttyACM0` and asserts `DTR` via `SET_CONTROL_LINE_STATE` (`0x22`, `wValue & 1`), `usb_enqueue_banner()` clears stale queued bytes and immediately enqueues the current `# boot ...` banner and `# t_us,...` CSV header.

### Non-Blocking PL011 `UART0` (`hal/rp_common/hal_uart.c`)

- Clocked from `clk_peri = 12 MHz` (XOSC) with `UARTIBRD = 6`, `UARTFBRD = 33` (`115200` baud, ~0.08% error), `UARTLCR_H = 0x70` (8N1, hardware FIFO enabled).
- Static `512`-byte TX ring buffer (`UART_RING_SIZE = 512`).
- `hal_uart_pump()` drains up to `UART_PUMP_MAX = 32` bytes per call into `UARTDR` while `UARTFR.TXFF` (bit 5) is clear. At 115200 baud, a typical 50–65 byte CSV line takes ~5.5 ms on the wire (~28% link utilization at 50 Hz).

---

## 2. Wire Protocol Specification

All lines are ASCII, terminated by `\r\n`, formatted without `printf` via the bounded integer/hex builders in `core/telemetry.c`. Lines beginning with `#` are out-of-band metadata/diagnostics; all other lines are 9-column CSV frames.

### Boot Banner (`# boot ...`)

Emitted once at boot (and automatically replayed on USB CDC `DTR` assertion, or re-emitted if an offline sensor later recovers):

```text
# boot rp2040
# bmp280 status=0 id=0x58
# adxl345 status=0 id=0xE5
# t_us,ax_mg,ay_mg,az_mg,peak_az_mg,press_pa,temp_c100,alt_cm,flags
```

When BMP280 initialization returns `HAL_ERR_DEVICE` (`status=4`), the line appends the diagnostic `SPL06-001` register `0x0D` reading:

```text
# bmp280 status=4 id=0x10 spl06_id=0x10
```

### Live Fault Diagnostics, Auto-Reprobe & Heartbeat LED

If either sensor is offline at boot (or fails initialization), the firmware **does not halt**:
- **Auto-reprobe (`REPROBE_PERIOD_FRAMES = 50`, every `1.0 s`):** `avionics_step_telem_50hz()` re-runs `bmp280_init()` and/or `adxl345_init()` for any offline sensor. If a sensor comes online, it immediately emits a refreshed `# boot ...` banner and resumes normal sampling.
- **Periodic diagnostic line (`DIAG_PERIOD_FRAMES = 100`, every `2.0 s`):** While any sensor remains offline, a compact status line is emitted:
  ```text
  # diag rp2040 bmp=4:0xFF(spl=0xFF) adxl=0:0xE5
  ```
- **External Heartbeat LED (`GP15`):**
  - Both sensors online: toggles every `12` frames (~`2.08 Hz` blink at 50 Hz).
  - Either sensor offline: toggles every `3` frames (~`8.33 Hz` fast fault blink).

### 50 Hz CSV Telemetry Frame (9 Columns)

Header: `t_us,ax_mg,ay_mg,az_mg,peak_az_mg,press_pa,temp_c100,alt_cm,flags`

Example frame:
```text
1280000,8,-12,1000,1012,100653,2508,0,7
```

| Col | Field | C Type | Units / Scaling | Description |
| :-: | :--- | :--- | :--- | :--- |
| 0 | `t_us` | `uint32_t` | Microseconds (`µs`) | Lower 32 bits of `hal_time_now_us()` (wraps every ~71.6 min) |
| 1 | `ax_mg` | `int16_t` | Milligravity (`mg`) | 8-sample (50 Hz) boxcar average X acceleration (`1000 mg = 1 g`) |
| 2 | `ay_mg` | `int16_t` | Milligravity (`mg`) | 8-sample (50 Hz) boxcar average Y acceleration |
| 3 | `az_mg` | `int16_t` | Milligravity (`mg`) | 8-sample (50 Hz) boxcar average Z acceleration (`+1000 mg` flat upright) |
| 4 | `peak_az_mg` | `int16_t` | Milligravity (`mg`) | Signed Z acceleration with largest `\|az\|` across the 8-sample window |
| 5 | `press_pa` | `uint32_t` | Pascals (`Pa`) | Compensated barometric pressure (`100653 Pa = 1006.53 hPa`) |
| 6 | `temp_c100` | `int16_t` | Centi-degrees (`0.01 °C`) | Compensated temperature (`2508 = 25.08 °C`) |
| 7 | `alt_cm` | `int32_t` | Centimeters (`cm`) | Relative barometric altitude above pad `P0` (`0` until `P0` locks) |
| 8 | `flags` | `uint32_t` | Decimal bitmask | Combined health, lock, saturation, drop, and overrun flags (below) |

### Telemetry `flags` Bitmask (`core/telemetry.h`)

| Bit | Hex | Macro | Semantics |
| :-: | :---: | :--- | :--- |
| 0 | `0x01` | `TELEM_FLAG_BARO_OK` | BMP280/BME280 is online and the most recent 50 Hz read succeeded |
| 1 | `0x02` | `TELEM_FLAG_IMU_OK` | ADXL345 is online and the most recent 400 Hz read succeeded |
| 2 | `0x04` | `TELEM_FLAG_P0_LOCKED` | Pad reference pressure `P0` locked (64 valid baro samples collected, ~1.28 s) |
| 3 | `0x08` | `TELEM_FLAG_IMU_SAT` | Sticky per frame: at least one 400 Hz IMU sample clipped (`\|raw\| >= 4095`, `±16 g`) |
| 4 | `0x10` | `TELEM_FLAG_BARO_ERR` | Barometer offline or last read failed (`!BARO_OK`) |
| 5 | `0x20` | `TELEM_FLAG_IMU_ERR` | Accelerometer offline or last read failed (`!IMU_OK`) |
| 6 | `0x40` | `TELEM_FLAG_UART_DROP` | Sticky: previous telemetry frame could not fit in TX buffer and was dropped |
| 7 | `0x80` | `TELEM_FLAG_OVERRUN` | Sticky per frame: 400 Hz super-loop deadline slipped by `> 2500 µs` |

A healthy, `P0`-locked flight pad stream reports `flags = 7` (`0x07` = `BARO_OK | IMU_OK | P0_LOCKED`). Bits 3, 6, and 7 are cleared after each 50 Hz frame is assembled.

---

## 3. Host Tools (`tools/`)

### `tools/live_plot.py` — Live Telemetry Viewer & Plotter

Reads the live USB CDC or UART CSV stream directly using POSIX `termios` on Linux (**no `pyserial` installation required**), automatically asserts `DTR | RTS` via `TIOCMBIS` to trigger the firmware's USB CDC banner replay, and selects the best display backend automatically:

```bash
# Auto-detect first /dev/ttyACM* or /dev/ttyUSB* at 115200 baud
python3 tools/live_plot.py

# Explicit serial port and optional baud rate
python3 tools/live_plot.py /dev/ttyACM0
python3 tools/live_plot.py /dev/ttyUSB0 115200
```

- **GUI mode (`matplotlib` installed):** Opens an interactive 2-panel live figure plotting a rolling `400`-sample window (8 seconds at 50 Hz) of `ax`, `ay`, `az`, dotted `peak az` (top, in `mg`) and `rel alt` (bottom, in `cm`), while printing `#` comment/diagnostic lines to stdout.
- **Zero-dependency TUI mode (`matplotlib` not installed):** Automatically falls back to a `curses` terminal dashboard displaying frame count, elapsed time, live ASCII zero-centered bar gauges for `Accel X/Y/Z`, `Peak Z`, and `Rel Alt`, numeric pressure (`Pa` & `hPa`), temperature (`°C`), decoded flag names (`BARO_OK IMU_OK P0_LOCK ...`), and a rolling 6-line `#` diagnostic log. Press `q` or `Esc` to exit.
- **Third-party serial tools:** Because the output is standard ASCII CSV with `#` comments, it also works directly with `tio`, `picocom`, `minicom`, SerialPlot, and Teleplot.

### `tools/make_uf2.py` — Zero-Dependency UF2 Packer

Converts the flat flash binary (`arm-none-eabi-objcopy -O binary firmware.elf firmware.bin`) into a 512-byte-per-block UF2 file suitable for dragging onto a BOOTSEL mass-storage drive:

```bash
python3 tools/make_uf2.py --family rp2040 [--base 0x10000000] build/rp2040/firmware.bin build/rp2040/firmware.uf2
python3 tools/make_uf2.py --family rp2350 [--base 0x10000000] build/rp2350/firmware.bin build/rp2350/firmware.uf2
```

- **UF2 Block Format:** 32-byte header (`0x0A324655`, `0x9E5D5157`, `FLAG_FAMILY = 0x00002000`, target flash address, `256`-byte payload length, block index, total blocks, family ID) + 256-byte zero-padded payload + 220 zero bytes + 4-byte end magic (`0x0AB16F30`).
- **Family IDs:**
  - `rp2040`: `0xE48BFF56`
  - `rp2350`: `0xE48BFF59` (RP2350 Arm Secure)
- **Makefile integration:** For `rp2040`, the `Makefile` uses `$(PICO_DIR)/elf2uf2` if present, falling back automatically to `tools/make_uf2.py`. For `rp2350`, `tools/make_uf2.py` is always used.
