# Telemetry Protocol, Black-Box Flash Format & Host Tools

This document describes the dual-output non-blocking telemetry transport (`USB CDC` + `UART0`), the 18-column ASCII CSV and diagnostic protocol, the 256-byte CRC-16 NOR flash log format, ground commands, and the Python host tools in `tools/`.

---

## 1. Dual-Transport I/O Architecture (`hal_uart.c` + `hal_usb_cdc.c`)

Every boot banner, `# diag` status line, 50 Hz CSV frame, and `#DUMP` line written via `hal_uart_write()` is **simultaneously mirrored** to:
1. **Native Full-Speed USB CDC-ACM (`/dev/ttyACM0`):** Bare-metal polled USB 2.0 device (`VID 0x2E8A`, `PID 0x000A`, `"RocketAvionics"` / `"Pico Dual-SPI Telemetry"`, serial `"rp2040-0001"` or `"rp2350-0001"`). Protocol `0x00` prevents Linux `ModemManager` AT probing. Uses a `2048`-byte TX ring, `63`-byte max bulk IN chunks (instant Linux `cdc_acm` flush without ZLPs), a `64`-byte `EP2 OUT` RX command ring, and a `512`-byte banner buffer automatically replayed on `SET_CONTROL_LINE_STATE` `DTR` rising edges.
2. **Hardware PL011 `UART0` (`GP0` TX / `GP1` RX, `115200 8N1`):** Clocked from `12 MHz clk_peri` (`IBRD = 6, FBRD = 33`, ~0.08% error), `512`-byte static TX ring, bounded `32`-byte FIFO pump per pass.

Both transports enforce **whole-line atomicity** (no partial CSV rows; drops latch `TELEM_FLAG_UART_DROP` `0x400`). Inbound ground commands (`#INFO`, `#DUMP`, `#ERASE`) are read non-blockingly via `hal_uart_read_byte()` from either USB CDC `EP2 OUT` or `UART0` RX FIFO (up to 16 bytes per loop pass).

---

## 2. Wire Protocol Specification

All lines are ASCII terminated by `\r\n`, formatted without `printf` via `core/telemetry.c`. Lines starting with `#` are metadata, diagnostics, or flash-dump records; all other lines are live 18-column 50 Hz CSV frames.

### Boot Banner (`# boot ...`)

Emitted at boot, replayed on USB CDC `DTR` assertion, and re-emitted whenever an offline device recovers:

```text
# boot rp2040
# bmp280 status=0 id=0x58
# mpu6500 status=0 id=0x70
# lis3dh status=0 id=0x33
# adxl345 status=0 id=0xE5
# mmc56x3 status=0 id=0x10
# w25qxx status=0 jedec=0xEF4017 size_kb=8192 next_page=0
# t_us,ax_mg,ay_mg,az_mg,peak_az_mg,gx_dps10,gy_dps10,gz_dps10,lis_az_mg,adxl_az_mg,mx_mg,my_mg,mz_mg,press_pa,temp_c100,alt_cm,flash_pg,flags
```

- If ADXL345 auto-detected on `I2C0 @ 0x53`, its line reports `# adxl345(i2c) status=0 id=0xE5`.
- If BMP280 fails with `HAL_ERR_DEVICE` (`status=4`), it appends `spl06_id=0x..`.

### Fault Diagnostics, Auto-Reprobe & Heartbeat LED
- **1.0 s auto-reprobe (`50` frames):** Any offline device among all 6 is automatically re-probed; recovery emits a fresh `# boot` banner.
- **2.0 s diagnostic heartbeat (`100` frames):** While any device is offline:
  ```text
  # diag rp2040 bmp=0:0x58 mpu=0:0x70 lis=0:0x33 adxl=4:0xFF mag=0:0x10 fl=0
  ```
- **Heartbeat LED (`GP15`, plus onboard `GP25` on Pico 2):** Turns solid on in `hal_board_init()`, then toggles every `12` frames (~2.08 Hz) when all 6 devices are online, or every `3` frames (~8.33 Hz) when any device is offline. Off = firmware never reached board init (clock/boot failure); solid on = stuck before the 400 Hz loop starts.

### 50 Hz CSV Frame (18 Columns)

Header: `t_us,ax_mg,ay_mg,az_mg,peak_az_mg,gx_dps10,gy_dps10,gz_dps10,lis_az_mg,adxl_az_mg,mx_mg,my_mg,mz_mg,press_pa,temp_c100,alt_cm,flash_pg,flags`

Example (~80 bytes → ~6.9 ms at 115200 baud, ~35% `UART0` utilization at 50 Hz):
```text
1280000,8,-12,1000,1012,10,-20,5,996,1000,210,-140,415,91245,2640,0,12,127
```

| Col | Field | C Type | Units / Scaling | Description |
| :-: | :--- | :--- | :--- | :--- |
| 0 | `t_us` | `uint32_t` | `µs` | Lower 32 bits of `hal_time_now_us()` (wraps every ~71.6 min) |
| 1–3 | `ax_mg, ay_mg, az_mg` | `int16_t` | `mg` | Active primary 8-sample (50 Hz) boxcar accel (`MPU -> LIS -> ADXL`) |
| 4 | `peak_az_mg` | `int16_t` | `mg` | Signed primary Z reading with largest `\|az\|` across the 8-sample window |
| 5–7 | `gx_dps10, gy_dps10, gz_dps10` | `int16_t` | `0.1 deg/s` | MPU-9250/6500 8-sample (50 Hz) boxcar angular rate (`100 = 10.0 deg/s`) |
| 8 | `lis_az_mg` | `int16_t` | `mg` | 7Semi LIS3DH 50 Hz boxcar Z acceleration (redundant cross-check) |
| 9 | `adxl_az_mg` | `int16_t` | `mg` | ADXL345 50 Hz boxcar Z acceleration (tertiary cross-check) |
| 10–12 | `mx_mg, my_mg, mz_mg` | `int16_t` | `mG` | MMC56x3 3-axis magnetic field in milligauss (`1000 mG = 1 G = 100 µT`) |
| 13 | `press_pa` | `uint32_t` | `Pa` | BMP280/BME280 compensated pressure (`100653 Pa = 1006.53 hPa`) |
| 14 | `temp_c100` | `int16_t` | `0.01 °C` | BMP280/BME280 compensated temperature (`2508 = 25.08 °C`) |
| 15 | `alt_cm` | `int32_t` | `cm` | Relative barometric altitude above pad `P0` (`0` until `P0` locks) |
| 16 | `flash_pg` | `uint32_t` | pages | Number of 256-byte pages committed on `7Semi W25Qxx` NOR flash |
| 17 | `flags` | `uint16_t` | decimal mask | 16-bit health, cross-check, saturation, and error bitmask (below) |

### Telemetry `flags` Bitmask (`core/telemetry.h`)

| Bit | Hex | Macro | Semantics |
| :-: | :---: | :--- | :--- |
| 0 | `0x001` | `TELEM_FLAG_BARO_OK` | BMP280/BME280 online and last 50 Hz read succeeded |
| 1 | `0x002` | `TELEM_FLAG_MPU_OK` | MPU-9250/6500 online and last 400 Hz read succeeded |
| 2 | `0x004` | `TELEM_FLAG_LIS_OK` | LIS3DH online and last 400 Hz read succeeded |
| 3 | `0x008` | `TELEM_FLAG_ADXL_OK` | ADXL345 online and last 400 Hz read succeeded |
| 4 | `0x010` | `TELEM_FLAG_MAG_OK` | MMC56x3 online and last 50 Hz read succeeded |
| 5 | `0x020` | `TELEM_FLAG_FLASH_OK` | 7Semi W25Qxx NOR flash online |
| 6 | `0x040` | `TELEM_FLAG_P0_LOCKED` | Pad pressure `P0` locked (64 valid baro samples, ~1.28 s) |
| 7 | `0x080` | `TELEM_FLAG_IMU_SAT` | Sticky per frame: any active accel or gyro axis saturated |
| 8 | `0x100` | `TELEM_FLAG_ACCEL_MISMATCH` | Any two online accelerometers disagree on `az_mg` by `> 500 mg` |
| 9 | `0x200` | `TELEM_FLAG_FLASH_FULL` | NOR flash reached capacity (`next_page >= page_count`) |
| 10 | `0x400` | `TELEM_FLAG_UART_DROP` | Sticky: previous CSV frame dropped due to full TX ring |
| 11 | `0x800` | `TELEM_FLAG_OVERRUN` | Sticky per frame: 400 Hz tick slipped deadline by `> 2500 µs` |

All 6 devices healthy with `P0` locked and matching Z axes reports `flags = 127` (`0x07F`).

---

## 3. Black-Box NOR Flash Log Format & Ground Commands (`core/flash_log.[ch]`)

### 256-Byte Self-Describing Page Layout
Every 50 Hz frame is packed into a **48-byte little-endian binary record** storing **all 3 axes of all 3 accelerometers**, 3-axis gyro, 3-axis magnetometer, peak Z, pressure, temperature, relative altitude, and flags (`5` records per `256`-byte page → 1 page every `100 ms` = `2.56 KB/s` → **~53 minutes** on 8 MB `W25Q64`, **~106 minutes** on 16 MB `W25Q128`):

| Byte Offset | Size | Contents |
| :---: | :---: | :--- |
| `0..7` | `8 B` | Header: `magic` (`0x524B` `"RK"` LE), `version` (`1`), `rec_count` (`5`), `uint32_t page_seq` |
| `8..247` | `240 B` | `5 × 48 B` packed binary records (`t_us`, `mpu_mg[3]`, `gyro_dps10[3]`, `lis_mg[3]`, `adxl_mg[3]`, `mag_mgauss[3]`, `peak_az_mg`, `press_pa`, `rel_alt_cm`, `temp_c100`, `flags`) |
| `248..253` | `6 B` | Reserved (`0x00`) |
| `254..255` | `2 B` | `uint16_t crc16` (CRC-16/CCITT-FALSE, poly `0x1021`, init `0xFFFF` over bytes `0..253`) |

- **Power-cycle safety:** At boot, `flash_log_init()` runs an `O(log N)` binary search (max 24 steps) for the first blank (`0xFF`) page so resets append cleanly without overwriting earlier flights.
- **Double buffering:** Two static 256-byte staging buffers allow new records to accumulate while the previous page flushes asynchronously on `tick 6`.

### Ground Commands (USB CDC or `UART0`)

| Command | Response | Behavior |
| :--- | :--- | :--- |
| `#STATUS\n` | Full `# boot ...` banner + `# t_us,...` CSV header | Replays device init statuses and CSV header on demand |
| `#SELFTEST\n` | `# selftest_begin`, `# st_{bmp,mpu,lis,adxl,mmc,flash}`, `# selftest_end ok=N total=6` | Immediately re-probes offline devices and prints live 3-axis/JEDEC readouts |
| `#INFO\n` | `# flash mfg=0xEF type=0x40 cap=0x17 size_kb=8192 used_pages=N total_pages=M` | Instant metadata query; does not interrupt logging |
| `#DUMP\n` | `# dump_begin pages=N`, `#D,<18-col CSV>` lines, `# dump_end records=R bad_crc=B` | Pauses live CSV output and streams 1 verified page per 50 Hz tick non-blockingly |
| `#ERASE\n` | `# erase_begin sectors=K`, then `# erase_done sectors=K` | Non-blockingly erases used 4 KB sectors (one per idle cycle) and resets `next_page = 0` |

---

## 4. Host Tools (`tools/`)

- **`tools/live_plot.py`:** Zero-dependency POSIX `termios` viewer (`python3 tools/live_plot.py [port] [baud]`). Asserts `DTR | RTS` to trigger USB CDC banner replay. Opens a 3-panel `matplotlib` GUI (Accelerometers + Peak/Redundant Z, Gyroscope deg/s, Relative Altitude) if `matplotlib` is installed, or falls back to a `curses` dashboard showing all 6 devices, flash page counter, decoded 16-bit flags, and rolling `#` diagnostics.
- **`tools/flash_tool.py`:** Zero-dependency POSIX `termios` CLI for the onboard `7Semi W25Qxx` flash:
  ```bash
  python3 tools/flash_tool.py info                    # print JEDEC ID & page usage
  python3 tools/flash_tool.py dump flight.csv         # download all CRC-checked records to CSV
  python3 tools/flash_tool.py erase                   # erase used 4 KB sectors (pad only)
  python3 tools/flash_tool.py --port /dev/ttyUSB0 info
  ```
- **`tools/hw_test.py` (`make hw-test`):** Automated live bench test runner over USB CDC / UART0. Sends `#SELFTEST`, captures 2 s of 50 Hz CSV frames, verifies loop frequency (~50 Hz, zero overruns/drops), checks each device's ID and physical plausibility (pressure/temp, `~1 g` stationary accel norm, low gyro bias, Earth-range magnetic norm, live NOR flash page writes + CRC-16 dump), and prints pin hints for any offline device. Supports `--only bmp mpu lis adxl mmc flash` for incremental breadboard wiring and `--flash-erase-test` for full erase/relog round-trip testing.
- **`tools/make_uf2.py`:** Zero-dependency flat-binary to UF2 packer (`--family rp2040` `0xE48BFF56` or `--family rp2350` `0xE48BFF59` Arm Secure, 256 B payload per 512 B block at base `0x10000000`).
