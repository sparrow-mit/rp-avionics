# API Reference, Host Simulation & Troubleshooting

This document provides the public C API reference across all layers, documents the native host simulator and ASan/UBSan test suite, and includes a hardware bring-up troubleshooting guide.

---

## 1. Public C API Reference

### Layer 2: Portable HAL (`hal/hal.h`)

Status codes printed in `# boot` banners (`status=N`) and `# diag` lines:

| Value | Enum | Meaning |
| :---: | :--- | :--- |
| `0` | `HAL_OK` | Operation succeeded |
| `1` | `HAL_ERR_TIMEOUT` | Bounded hardware poll (reset, SPI/I2C FIFO, BMP280 `im_update`) expired |
| `2` | `HAL_ERR_PARAM` | Null pointer, invalid ID/address, or transfer size out of bounds |
| `3` | `HAL_ERR_BUS` | Bad calibration (`0x0000`/`0xFFFF`), read-back mismatch, or I2C data NACK/arb loss |
| `4` | `HAL_ERR_DEVICE` | Unexpected chip ID or I2C 7-bit address NACK |
| `5` | `HAL_ERR_NOT_READY` | Device offline, skipped ADC (`0x80000`), flash busy, or TX ring full |

```c
typedef enum {
    HAL_SPI_BARO  = 0,   /* BMP280/BME280 on SPI0 (1.0 MHz), CS=GP5  */
    HAL_SPI_MPU   = 1,   /* MPU-9250/6500 on SPI0 (1.0 MHz), CS=GP6  */
    HAL_SPI_LIS   = 2,   /* LIS3DH        on SPI0 (1.0 MHz), CS=GP7  */
    HAL_SPI_ADXL  = 3,   /* ADXL345       on SPI0 (1.0 MHz), CS=GP8  */
    HAL_SPI_FLASH = 4,   /* W25Qxx Flash  on SPI1 (6.0 MHz), CS=GP13 */
    HAL_SPI_COUNT
} hal_spi_id_t;

#define HAL_SPI_MAX_XFER 264u
#define HAL_I2C_MAX_XFER 32u

const char  *hal_target_name(void);
hal_status_t hal_board_init(void);
void         hal_led_set(int on);
void         hal_led_toggle(void);

hal_status_t hal_spi_transfer(hal_spi_id_t id, const uint8_t *tx, uint8_t *rx, size_t len);
hal_status_t hal_spi_transfer_sg(hal_spi_id_t id, const uint8_t *hdr, size_t hdr_len,
                                 const uint8_t *tx, uint8_t *rx, size_t data_len);

hal_status_t hal_i2c_write(uint8_t addr7, const uint8_t *tx, size_t len);
hal_status_t hal_i2c_read(uint8_t addr7, uint8_t *rx, size_t len);
hal_status_t hal_i2c_write_reg(uint8_t addr7, uint8_t reg, uint8_t val);
hal_status_t hal_i2c_read_regs(uint8_t addr7, uint8_t reg, uint8_t *rx, size_t len);

hal_status_t hal_uart_write(const uint8_t *data, size_t len);
void         hal_uart_set_banner(const uint8_t *data, size_t len);
size_t       hal_uart_tx_free(void);
void         hal_uart_pump(void);
int          hal_uart_read_byte(uint8_t *out);

uint64_t     hal_time_now_us(void);
void         hal_delay_us(uint32_t us);
void         hal_memory_barrier(void);
```

### Layer 3: Portable Drivers (`drivers/`)

- **`drivers/bmp280.h`:** `bmp280_init`, `bmp280_read_sample`, `bmp280_compensate_temp_c100`, `bmp280_compensate_press_q24_8` (`BMP280_FLAG_STALE`, `BMP280_FLAG_SKIPPED`).
- **`drivers/mpu6500.h`:** `mpu6500_init`, `mpu6500_read_sample`, `mpu6500_raw_to_mg`, `mpu6500_raw_to_dps10` (`MPU6500_FLAG_ACCEL_SAT`, `MPU6500_FLAG_GYRO_SAT`).
- **`drivers/lis3dh.h`:** `lis3dh_init`, `lis3dh_read_sample`, `lis3dh_raw16_to_mg` (`LIS3DH_FLAG_SATURATED`).
- **`drivers/adxl345.h`:** `adxl345_init` (SPI0 GP8 with automatic `I2C0 @ 0x53` fallback via `dev->on_i2c`), `adxl345_read_sample`, `adxl345_raw_to_mg` (`ADXL345_FLAG_SATURATED`).
- **`drivers/mmc56x3.h`:** `mmc56x3_init`, `mmc56x3_read_sample`, `mmc56x3_raw20_to_mgauss` (`MMC56X3_I2C_ADDR = 0x30`).
- **`drivers/w25qxx.h`:** `w25q_init`, `w25q_is_busy`, `w25q_read`, `w25q_page_program_start`, `w25q_sector_erase_start` (`W25Q_PAGE_SIZE = 256`, `W25Q_SECTOR_SIZE = 4096`).

### Layer 4: Core Application, Logger & Buffers (`core/`)

- **`core/app.h`:**
  - Step functions: `avionics_init`, `avionics_step_imu_400hz`, `avionics_step_baro_50hz`, `avionics_step_mag_50hz`, `avionics_step_telem_50hz`, `avionics_step_flash_50hz`, `avionics_step_io`, `avionics_note_overrun`.
  - Inspection & fusion hooks: `avionics_bmp_online`, `avionics_mpu_online`, `avionics_lis_online`, `avionics_adxl_online`, `avionics_mmc_online`, `avionics_flash_online`, `avionics_p0_locked`, `avionics_telem_frames`, `avionics_telem_dropped`, `avionics_flash_pages`, `avionics_ring`, `avionics_get_accel_200hz`.
- **`core/flash_log.h`:** `flash_log_init`, `flash_log_append`, `flash_log_step`, `flash_log_dump_step`, `flash_log_cmd_info`, `flash_log_cmd_dump`, `flash_log_cmd_erase`, `flash_log_crc16`, plus status getters (`online`, `full`, `busy_cmd`, `next_page`, `total_pages`, `dropped_pages`).
- **`core/telemetry.h`:** `TELEM_CSV_HEADER`, `TELEM_FLAG_*`, `telem_sample_t`, `telem_append_{str,u32,i32,hex8}`, `telem_format_csv`.
- **`core/snapshot.h` & `core/ringbuf.h`:** `snapshot_write`, `snapshot_read`, `telem_ring_{count,push,pop}`.

---

## 2. Host Simulator & ASan/UBSan Test Suite

`make test` builds the portable `core/` and `drivers/` sources against `hal/host/hal_sim.c` and `tests/test_main.c` with:

```text
gcc -std=c99 -Wall -Wextra -Wpedantic -Werror -O1 -g \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined
```

### Simulator (`hal/host/hal_sim.[ch]`)
Emulates all 5 SPI devices, `I2C0` (`0x30` MMC56x3 and optional `0x53` ADXL345), a **64 KB (`256`-page) NOR flash array** with `WREN`, `0xFF`-only bit clearing, 4 KB erase, and a 2-poll `BUSY` countdown, fake microsecond clock, 128 KB UART TX capture buffer, and UART RX command injection (`sim_uart_inject_rx()`).

### Test Coverage (`tests/test_main.c`)
Running `make test` executes 10 host test suites with per-suite `[PASS]`/`[FAIL]` check counts (filter individual suites with `make test FILTER=<name>` or list them via `./build/host_test/test_host --list`):
1. **`bmp280`:** Bosch BMP280 Datasheet §3.12 exact values (`2508` / `100653 Pa`), stale & skipped (`0x80000`) flags, BME280 (`0x60`), Goertek `SPL06-001` (`0x10`) clone diagnostic, disconnected bus.
2. **`mpu6500`:** `0x70`/`0x71`/`0x73` IDs, `I2C_IF_DIS` lockout check, `±2048 -> ±1000 mg`, `±1640 -> ±1000` (`0.1 dps`), die temp, accel & gyro saturation flags.
3. **`lis3dh`:** `0x33` ID, register `0x17` bit 7 set while preserving trim bits `0x04` (`0x84`), `12 mg/digit` signed 12-bit scaling, saturation flag.
4. **`adxl345`:** Both primary `SPI0` mode (`on_i2c == 0`) and automatic `I2C0 @ 0x53` fallback (`on_i2c == 1`).
5. **`mmc56x3`:** `0x10` ID on `I2C0 @ 0x30`, 20-bit null midpoint (`524288 -> 0 mG`), `±30,000 mG` scaling, signed XYZ burst read.
6. **`w25q_flash_log`:** JEDEC sizing, boot binary search skipping 3 pre-filled pages, async multi-tick page write across busy polls, `#INFO`, `#DUMP` CRC-16 readback (`bad_crc=0`), and non-blocking `#ERASE`.
7. **`failover_hotplug`:** Automatic primary IMU failover (`MPU -> LIS3DH -> ADXL345`) and 1 Hz (`50`-frame) hot-plug auto-recovery.
8. **`selftest_cmds`:** `#STATUS` banner replay and `#SELFTEST` 6-device live readout (including `bus=i2c` ADXL345 reporting and instant offline sensor recovery).
9. **`flight_sim`:** Closed-loop 400 Hz synthetic rocket flight (`P0` pad lock → `+6 g` boost + `180 deg/s` roll → `+16 g` saturation spike & `ACCEL_MISMATCH` check → `> 100 m` apogee → CRC-16 `#DUMP` verification + exact 18-column CSV check).
10. **`missing_faults`:** All 6 devices offline — verifies graceful boot, 2 Hz `# diag` emission, and zero hangs/UB/memory errors.

### Live Hardware Bench Testing (`make hw-test` / `tools/hw_test.py`)
After flashing the Pico (`make flash`), run:
```bash
make hw-test                                     # verify all 6 wired devices + 50 Hz timing
make hw-test ONLY="bmp mmc flash"                # verify a subset while wiring step-by-step
python3 tools/hw_test.py --flash-erase-test      # also test #ERASE + relog CRC-16 round-trip
```
You can also type `#SELFTEST` or `#STATUS` directly in any serial terminal (`tio`, `picocom`, `minicom`).

---

## 3. Hardware Bring-Up & Troubleshooting

| Observed Symptom | Likely Cause | Resolution |
| :--- | :--- | :--- |
| `# bmp280 status=4 id=0xFF` or `0x00` | Wiring fault on `SPI0` (`GP2..GP5`) or 4-pin I2C-only breakout | Use a 6-pin SPI breakout with `CSB -> GP5` and `3V3(OUT)`. |
| `# bmp280 status=4 id=0x10 spl06_id=0x10` | Goertek `SPL06-001` clone board | Replace with genuine Bosch BMP280 (`0x58`) or BME280 (`0x60`). |
| `# mpu6500 status=4 id=0xFF` or `0x00` | `NCS` not on `GP6`, swapped `SDA`/`AD0`, or `FSYNC` floating | Verify `GP6 -> NCS`, `GP4 -> AD0/SDO`, `GP3 -> SDA/SDI`, `FSYNC -> GND`. |
| `# lis3dh status=4 id=0xFF` or `0x00` | `CS` not on `GP7` or breakout lacks power | Verify `GP7 -> CS`, `GP4 -> SDO/SA0`, `3V3(OUT)` & `GND`. |
| Random `SPI0` glitches when `ADXL345` is attached | ADXL345 `CS=1` I2C state machine triggered on Mode 3 shared bus | Add a `74LVC1G32` OR gate (`MOSI \| GP8`) on ADXL345 `SDA`, **or** move ADXL345 to `I2C0 @ 0x53` (`CS -> 3V3`, `SDO -> GND`, `GP16/GP17`). |
| `# mmc56x3 status=4 id=0x00` | `I2C0` address `0x30` NACK (`SDA`/`SCL` swapped or missing pull-ups) | Verify `GP16 -> SDA`, `GP17 -> SCL`, `3.3 V` power, and pull-up resistors. |
| `# w25qxx status=4 jedec=0xFFFFFF` or `0x000000` | `SPI1` wiring fault (`GP10..GP13`), swapped `MOSI`/`MISO`, or missing `VCC` | Verify `VCC -> 3V3(OUT)`, `GND`, `CLK -> GP10`, `MOSI -> GP11`, `MISO -> GP12`, `CS -> GP13`. |
| `Z_MISMATCH` (`0x100`) set at rest | One accelerometer breakout is mounted flipped/rotated relative to the others | Align Z axes of `MPU`, `LIS3DH`, and `ADXL345` (+1000 mg upright). |
| `make flash` reports board mismatch or no drive | Wrong `TARGET` or board not in BOOTSEL | Hold **BOOTSEL** on USB plug-in, run `make flash` (auto-detect via `INFO_UF2.TXT`). |
| `Cannot open /dev/ttyACM0: Permission denied` | Linux user lacks serial group | Run `sudo usermod -aG dialout $USER` (or `uucp` on Arch) and re-login. |

---

## 4. Phase 2 Flight Logic Roadmap

The implemented Phase 1 + 6-device hardware layer exposes all seams required for active flight algorithms without changing `hal/` or `drivers/`:
- **3-State Vertical Kalman Filter (`core/fusion_kf.[ch]`):** Consumes 200 Hz `avionics_get_accel_200hz()` (cross-checked by `ACCEL_MISMATCH` & `IMU_SAT`) and 50 Hz barometric altitude.
- **Attitude / Quaternion Estimator:** Combines 400 Hz `MPU-9250/6500` gyro (`±2000 dps`) + accel with 50 Hz `MMC56x3` magnetometer (`±30 G`).
- **Flight State Machine (`core/fsm.[ch]`):** Debounced transitions `BOOT_CAL -> PAD_IDLE -> BOOST -> COAST -> APOGEE -> DROGUE -> MAIN -> LANDED` with warm-reset persistence (`WATCHDOG_SCRATCH` / `POWMAN`) and hardware watchdog feeding.
- **STM32 + FreeRTOS Port:** Re-implement `hal/stm32/` behind the unchanged `hal/hal.h`; `drivers/` and `core/` compile as-is using the reserved `SVCall`, `PendSV`, and `SysTick` vector slots.
