# API Reference, Host Simulation & Troubleshooting

This document provides the public C API reference across all firmware layers, documents the native host simulator and ASan/UBSan test suite, and includes a hardware bring-up troubleshooting guide.

---

## 1. Public C API Reference

### Layer 2: Portable HAL (`hal/hal.h`)

Status codes printed in boot banners (`status=N`) and `# diag` lines:

| Value | Enum | Meaning |
| :---: | :--- | :--- |
| `0` | `HAL_OK` | Operation succeeded |
| `1` | `HAL_ERR_TIMEOUT` | Bounded hardware poll (reset, SPI FIFO, BMP280 `im_update`) expired |
| `2` | `HAL_ERR_PARAM` | Null pointer, invalid bus ID, or transfer length `0` / `> HAL_SPI_MAX_XFER` (`32`) |
| `3` | `HAL_ERR_BUS` | Calibration sanity check failed (`0x0000`/`0xFFFF`) or config read-back mismatch |
| `4` | `HAL_ERR_DEVICE` | Unexpected chip ID (`BMP280/BME280` not `0x58`/`0x60`; `ADXL345` not `0xE5`) |
| `5` | `HAL_ERR_NOT_READY` | Sensor not yet initialized, skipped ADC (`0x80000`), or TX ring full |

```c
typedef enum {
    HAL_SPI_BARO = 0,   /* BMP280 / BME280 on SPI0 */
    HAL_SPI_IMU  = 1,   /* ADXL345 on SPI1 */
    HAL_SPI_COUNT
} hal_spi_id_t;

#define HAL_SPI_MAX_XFER 32u

const char  *hal_target_name(void);            /* "rp2040", "rp2350", or "host" */
hal_status_t hal_board_init(void);             /* resets, GPIO/pads, SPI0/1, UART0, USB CDC */
void         hal_led_set(int on);              /* GP15 heartbeat LED */
void         hal_led_toggle(void);

hal_status_t hal_spi_transfer(hal_spi_id_t id, const uint8_t *tx, uint8_t *rx, size_t len);

hal_status_t hal_uart_write(const uint8_t *data, size_t len);     /* non-blocking, USB + UART0 */
void         hal_uart_set_banner(const uint8_t *data, size_t len);/* stored for USB DTR replay */
size_t       hal_uart_tx_free(void);                              /* free bytes in UART0 ring */
void         hal_uart_pump(void);                                 /* drain UART0 FIFO + poll USB */

uint64_t     hal_time_now_us(void);            /* monotonic 1 us counter */
void         hal_delay_us(uint32_t us);        /* bounded busy wait (max 50 ms), pumps I/O */
void         hal_memory_barrier(void);         /* Arm dmb; no-op on host */
```

### Layer 3: Sensor Drivers (`drivers/bmp280.h`, `drivers/adxl345.h`)

**BMP280 / BME280 (`drivers/bmp280.h`):**
- Flags: `BMP280_FLAG_STALE` (`0x01`), `BMP280_FLAG_SKIPPED` (`0x02`).
- `bmp280_dev_t`: holds `chip_id`, `diag_spl06_id`, trimming constants `dig_t1..t3`, `dig_p1..p9`, `t_fine`, `last_adc_p`, `last_adc_t`.
- `bmp280_sample_t`: holds `adc_p`, `adc_t`, `temp_c100` (`0.01 °C`), `press_q24_8` (`Pa * 256`), `press_pa` (rounded `Pa`), `flags`.
- Functions:
  - `hal_status_t bmp280_init(bmp280_dev_t *dev)`
  - `hal_status_t bmp280_read_sample(bmp280_dev_t *dev, bmp280_sample_t *out)`
  - `int32_t bmp280_compensate_temp_c100(bmp280_dev_t *dev, int32_t adc_t)`
  - `uint32_t bmp280_compensate_press_q24_8(const bmp280_dev_t *dev, int32_t adc_p)`

**ADXL345 (`drivers/adxl345.h`):**
- Flags: `ADXL345_FLAG_SATURATED` (`0x01`, set when any axis has `|raw| >= 4095`).
- `adxl345_dev_t`: holds `dev_id`.
- `adxl345_sample_t`: holds `int16_t mg[3]`, `int16_t raw[3]`, `uint8_t flags`.
- Functions:
  - `hal_status_t adxl345_init(adxl345_dev_t *dev)`
  - `hal_status_t adxl345_read_sample(adxl345_dev_t *dev, adxl345_sample_t *out)`
  - `int32_t adxl345_raw_to_mg(int16_t raw)` — fixed-point `(raw * 125 + 16) >> 5`.

### Layer 4: Application, Telemetry & Buffers (`core/`)

**Application Step Engine (`core/app.h`):**
- Constants: `IMU_WINDOW_SAMPLES = 8u` (400 Hz -> 50 Hz boxcar), `P0_SAMPLES = 64u`.
- Lifecycle & step entry points:
  - `hal_status_t avionics_init(void)` — initializes board, waits 50 ms, probes sensors, emits boot banner.
  - `void avionics_step_imu_400hz(void)` — reads ADXL345, updates 2-sample (200 Hz) & 8-sample (50 Hz) accumulators + signed peak Z.
  - `void avionics_step_baro_50hz(void)` — reads BMP280, locks `P0` over 64 samples, computes `rel_alt_cm`.
  - `void avionics_step_telem_50hz(void)` — publishes `snapshot_t` + `telem_ring_t`, emits CSV, runs 1 Hz reprobe / 2 Hz diag / LED blink.
  - `void avionics_step_io(void)` — pumps UART0 FIFO and polls USB CDC.
  - `void avionics_note_overrun(void)` — latches `TELEM_FLAG_OVERRUN` for the next telemetry frame.
- Inspection & Phase 2 fusion hooks:
  - `int avionics_bmp_online(void)`, `int avionics_adxl_online(void)`, `int avionics_p0_locked(void)`
  - `uint32_t avionics_telem_frames(void)`, `uint32_t avionics_telem_dropped(void)`
  - `telem_ring_t *avionics_ring(void)`
  - `int avionics_get_accel_200hz(int16_t mg_out[3])` — returns `1` with latest 2-sample (200 Hz) averaged acceleration, or `0` if none yet.

**Telemetry Formatting (`core/telemetry.h`):**
- `TELEM_CSV_HEADER`: `"t_us,ax_mg,ay_mg,az_mg,peak_az_mg,press_pa,temp_c100,alt_cm,flags"`
- `size_t telem_append_str(char *buf, size_t cap, size_t pos, const char *s)`
- `size_t telem_append_u32(char *buf, size_t cap, size_t pos, uint32_t v)`
- `size_t telem_append_i32(char *buf, size_t cap, size_t pos, int32_t v)` (handles `INT32_MIN` safely)
- `size_t telem_append_hex8(char *buf, size_t cap, size_t pos, uint8_t v)`
- `size_t telem_format_csv(const telem_sample_t *s, char *buf, size_t cap)` — returns formatted length or `0` if truncated.

**Seqlock & SoA History Ring (`core/snapshot.h`, `core/ringbuf.h`):**
- `snapshot_write(snapshot_t *s, const telem_sample_t *v)` / `int snapshot_read(const snapshot_t *s, telem_sample_t *out)` (bounded to `SNAPSHOT_MAX_RETRIES = 3`).
- `telem_ring_count(r)`, `telem_ring_push(r, s)` (overwrites oldest when full, increments `overwritten`), `telem_ring_pop(r, s)` (`TELEM_RING_CAP = 256`).

---

## 2. Host Simulator & Unit Test Suite

### Simulator (`hal/host/hal_sim.[ch]`)

`make test` compiles `core/app.c`, `core/telemetry.c`, `drivers/bmp280.c`, `drivers/adxl345.c`, `hal/host/hal_sim.c`, and `tests/test_main.c` natively with:

```text
gcc -std=c99 -Wall -Wextra -Wpedantic -Werror -O1 -g \
    -fsanitize=address,undefined -fno-sanitize-recover=undefined
```

`hal_sim.c` provides deterministic hardware emulation:
- **Fake microsecond clock:** `sim_advance_us(us)` increments the clock; `hal_delay_us(us)` advances it immediately without sleeping.
- **Scripted dual-SPI register files:** `s_bmp_regs[256]` (default ID `0x58` at `0xD0`) and `s_adxl_regs[64]` (default ID `0xE5` at `0x00`). Helpers include `sim_bmp_present()`, `sim_bmp_set_id()`, `sim_bmp_set_spl06_id()`, `sim_bmp_set_calib()`, `sim_bmp_set_adc()`, `sim_adxl_present()`, and `sim_adxl_set_raw()`. Disconnecting a sensor (`present = 0`) makes MISO read `0xFF`, matching the real pull-up hardware.
- **64 KB UART capture buffer & virtual LED:** `sim_uart_buf()`, `sim_uart_len()`, `sim_uart_clear()`, `sim_led_state()`.

### Test Suite Coverage (`tests/test_main.c`)

Running `make test` executes five test suites and exits `0` with `ALL TESTS PASSED`:

1. **`test_bmp_compensation`:** Loads the exact trimming coefficients and raw ADC values (`adc_p = 415148`, `adc_t = 519888`) from **Bosch BMP280 Datasheet §3.12**, asserting exact integer outputs `temp_c100 == 2508` (`25.08 °C`) and `press_pa == 100653` Pa.
2. **`test_bmp_ids`:** Verifies BME280 (`0x60`) acceptance, Goertek `SPL06-001` (`0x10`) rejection with `HAL_ERR_DEVICE` and `diag_spl06_id == 0x10`, and disconnected-bus failure.
3. **`test_adxl`:** Verifies division-free `adxl345_raw_to_mg` (`±256 -> ±1000 mg`, `0 -> 0 mg`), `±16 g` saturation flag at `raw == 4095`, clearing of saturation on normal samples, and disconnected-bus `HAL_ERR_DEVICE`.
4. **`test_full_run`:** Drives an 816-tick (`400 Hz`) super-loop simulation:
   - Asserts `# boot host`, `id=0x58`, and `id=0xE5` in UART output.
   - Verifies `P0` locks after 64 baro reads (`592` ticks).
   - Injects a single-tick `+4000 mg` (`raw = 1024`) Z-axis impulse inside an 8-sample window and verifies the popped ring entry captures **both** `peak_az_mg == 4000` and boxcar average `az_mg == 1375` (`(4000 + 7 * 1000) / 8`).
   - Checks `avionics_get_accel_200hz()` returns `1000 mg` on Z.
   - Simulates a pressure drop (`adc_p + 3000`) and verifies `rel_alt_cm > 0`.
   - Asserts exact CSV formatting (`"123456,1,-2,1000,1500,100653,2508,-42,5\r\n"`).
5. **`test_missing_sensors`:** Boots with both sensors disconnected, verifies `# bmp280 status=` diagnostic output, and steps 40 ticks without hanging or triggering ASan/UBSan errors.

### Adding New Unit Tests

Add a `static void test_<name>(void)` function in `tests/test_main.c` using `sim_reset()` and `CHECK(cond)`, invoke it from `main()`, and run `make test`.

---

## 3. Hardware Bring-Up & Troubleshooting

| Observed Symptom | Likely Cause | Resolution |
| :--- | :--- | :--- |
| `# bmp280 status=4 id=0xFF` or `id=0x00` | Floating MISO, swapped `MOSI`/`MISO`, wrong `CSB` pin, or a **4-pin I2C-only** BMP280 breakout | Confirm 6-pin SPI breakout wired to `GP2..GP5` (`3V3(OUT)` power, common `GND`). Check `CSB` is on `GP5`. |
| `# bmp280 status=4 id=0x10 spl06_id=0x10` | Breakout carries a **Goertek `SPL06-001`** clone instead of Bosch BMP280/BME280 | Replace with a genuine Bosch BMP280 (`0x58`) or BME280 (`0x60`) 6-pin SPI module. |
| `# adxl345 status=4 id=0xFF` or `id=0x00` | Wiring fault on `SPI1` (`GP10..GP13`), missing 3.3 V power, or `CS` not connected to `GP13` | Check `GP10=SCL`, `GP11=SDA`, `GP12=SDO`, `GP13=CS` and `3V3(OUT)`. |
| `status=3` (`HAL_ERR_BUS`) | Corrupted calibration (`dig_t1`/`dig_p1` = `0x0000`/`0xFFFF`) or config register read-back mismatch | Shorten jumper wires, check solder joints and 3.3 V supply stability. |
| `status=1` (`HAL_ERR_TIMEOUT`) | Peripheral reset `RESET_DONE` failed, SPI FIFO stalled, or BMP280 `im_update` stuck | Verify board matches firmware target (`rp2040` vs. `rp2350`). |
| `make flash` says `No BOOTSEL drive found` | Board not mounted under `/run/media/$USER/{RPI-RP2,RP2350}` | Hold **BOOTSEL** while plugging in USB, or pass `make flash MOUNT=/path/to/mount`. |
| `make flash` says `Mounted board is rp2350, not rp2040!` | `INFO_UF2.TXT` safety check prevented flashing the wrong MCU binary | Run `make flash` (auto-detect) or specify the matching `TARGET=`. |
| `Cannot open /dev/ttyACM0: Permission denied` | Linux user lacks serial port permissions | Add user to `dialout` (Debian/Ubuntu) or `uucp` (Arch/Fedora) and re-login: `sudo usermod -aG dialout $USER`. |
| Fast ~8 Hz blink on `GP15` LED | One or both sensors offline | Connect `tools/live_plot.py` or a serial terminal to inspect `# boot` / `# diag` lines; firmware auto-reprobes every 1.0 s. |

---

## 4. Phase 2 Extension Hooks

The implemented Phase 1 firmware already exposes the structural seams designed for Phase 2 (detailed in [rocket_avionics_implementation_guide.md](../rocket_avionics_implementation_guide.md)):

- **200 Hz Decimated IMU Input:** `avionics_get_accel_200hz()` delivers anti-aliased 200 Hz acceleration pairs ready to feed the planned 3-state vertical Kalman filter (`core/fusion_kf.[ch]`).
- **Lock-Free Estimator Publishing:** `core/snapshot.h` (`snapshot_t`) and `core/ringbuf.h` (`telem_ring_t`) decouple producer and consumer contexts without mutexes.
- **FreeRTOS Vector Table Readiness:** Both `arch/rp2040/startup.S` and `arch/rp2350/startup.S` reserve `SVCall`, `PendSV`, and `SysTick` vectors, and `core/app.h` keeps `main()` completely outside `core/`.
- **Planned Phase 2 Additions:** 3-state vertical Kalman filter (`[h, v, b]`), pad tilt/variance validation (`core/calib.[ch]`), flight FSM (`BOOT_CAL` -> `PAD_IDLE` -> `BOOST` -> `COAST` -> `APOGEE` -> `DROGUE` -> `MAIN` -> `LANDED`), warm-reset scratch persistence (`hal_scratch_*`) + hardware watchdog, COBS/CRC-16 binary framing, and `hal/stm32` + `arch/freertos`.
