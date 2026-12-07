# Hardware Wiring, Peripherals & Sensor Drivers

This document covers the physical wiring, RP2040/RP2350 electrical and register details, PL022 SPI bus configuration, and the portable sensor drivers (`drivers/bmp280.[ch]` and `drivers/adxl345.[ch]`).

---

## 1. Complete Pinout & Dedicated Dual-SPI Assignment

Both Raspberry Pi **Pico W (RP2040)** and **Pico 2 (RP2350)** share an identical pinout defined in `hal/rp_common/hal_spi.c` and `hal/rp_common/hal_uart.c`:

| Peripheral | GPIO | Pico Header Pin | `IO_BANK0` `FUNCSEL` | `PADS_BANK0` Flags | Signal | External Connection |
| :--- | :--- | :---: | :---: | :--- | :--- | :--- |
| **SPI0** (`HAL_SPI_BARO`) | `GP2` | 4 | `1` (SPI) | `IE \| 4mA \| SCHMITT` | `SCK` | BMP280 / BME280 `SCL` |
| **SPI0** (`HAL_SPI_BARO`) | `GP3` | 5 | `1` (SPI) | `IE \| 4mA \| SCHMITT` | `MOSI` | BMP280 / BME280 `SDA` |
| **SPI0** (`HAL_SPI_BARO`) | `GP4` | 6 | `1` (SPI) | `IE \| PUE \| SCHMITT` | `MISO` | BMP280 / BME280 `SDO` |
| **SPI0** (`HAL_SPI_BARO`) | `GP5` | 7 | `5` (SIO) | `IE \| 4mA \| PUE \| SCHMITT` | `CS` | BMP280 / BME280 `CSB` (manual active-low) |
| **SPI1** (`HAL_SPI_IMU`) | `GP10` | 14 | `1` (SPI) | `IE \| 4mA \| SCHMITT` | `SCK` | GY-291 (ADXL345) `SCL` |
| **SPI1** (`HAL_SPI_IMU`) | `GP11` | 15 | `1` (SPI) | `IE \| 4mA \| SCHMITT` | `MOSI` | GY-291 (ADXL345) `SDA` |
| **SPI1** (`HAL_SPI_IMU`) | `GP12` | 16 | `1` (SPI) | `IE \| PUE \| SCHMITT` | `MISO` | GY-291 (ADXL345) `SDO` |
| **SPI1** (`HAL_SPI_IMU`) | `GP13` | 17 | `5` (SIO) | `IE \| 4mA \| PUE \| SCHMITT` | `CS` | GY-291 (ADXL345) `CS` (manual active-low) |
| **UART0** | `GP0` | 1 | `2` (UART) | `4mA \| SCHMITT` | `TX` | USB-UART adapter `RX` (`115200 8N1`) |
| **UART0** | `GP1` | 2 | `2` (UART) | `IE \| PUE \| SCHMITT` | `RX` | USB-UART adapter `TX` |
| **LED** | `GP15` | 20 | `5` (SIO) | `4mA \| SCHMITT` | `LED` | External LED + current-limiting resistor to GND |
| **Power** | `3V3(OUT)` / `GND` | 36 / 38 | — | — | `3.3 V` / `GND` | Sensor `VCC` & common `GND` |

### Why Separate SPI Controllers (`SPI0` and `SPI1`)?

When the ADXL345's `CS` line is high, its internal **I2C state machine remains active** on the `SCL`/`SDA` pins. Sharing an SPI bus with another device risks clock/data edges for the barometer being misinterpreted by the ADXL345 as an I2C START condition. Assigning the barometer to `SPI0` (`HAL_SPI_BARO`) and the accelerometer to `SPI1` (`HAL_SPI_IMU`) eliminates bus contention entirely—and also lets future FreeRTOS tasks access each bus independently without an SPI mutex.

---

## 2. Electrical & Silicon Guardrails

1. **3.3 V logic only:** Power both sensor breakouts exclusively from `3V3(OUT)` (pin 36). Share a common ground with any external USB-UART converter.
2. **Pico W / Pico 2 W CYW43 pins:** `GP23`, `GP24`, `GP25`, and `GP29` are wired to the CYW43 wireless chip. Do not attach external signals to them, and do not assume an LED exists on `GP25` (heartbeat uses external `GP15`).
3. **Explicit `PADS_BANK0` configuration:** Both RP2040 and RP2350 power up with pad pull-downs (`PDE`) enabled. `rp_gpio_setup()` writes the full pad control word explicitly—enabling pull-ups (`PUE`) on `CS`, `MISO`, and `UART RX` so floating/disconnected sensors reliably read `0xFF` instead of indeterminate noise, while leaving `SCK`, `MOSI`, and `UART TX` without pulls.
4. **RP2350 Pad Isolation (`ISO`, bit 8):** RP2350 pads reset with bit 8 (`ISO`) set, disconnecting the pad from internal peripherals. Writing a complete pad configuration word in `rp_gpio_setup()` with bit 8 cleared automatically removes pad isolation.
5. **Chip-Select Pre-Assertion:** `cs_init()` drives `CS` **high** via `SIO_GPIO_OUT_SET` and enables output (`SIO_GPIO_OE_SET`) *before* routing the pin to `FUNC_SIO` and configuring the PL022 SPI peripheral. This prevents a spurious falling edge on `CSB`/`CS` at boot.
6. **PL022 SPI Mode 3 & Explicit CS Timing (`hal/rp_common/hal_spi.c`):**
   - Both `SPI0` and `SPI1` are configured to **SPI Mode 3** (`SPO=1, SPH=1`, 8-bit data: `SSPCR0 = (1<<7) | (1<<6) | 7`), prescaler `SSPCPSR = 6`, `SCR = 0`. With `clk_peri = 12 MHz`, `f_SCK = 12 MHz / (6 * (1 + 0)) = 2.0 MHz` (well within the ADXL345's 5 MHz and BMP280's 10 MHz maximums).
   - Before each transfer, up to 16 stale entries are drained from the 8-deep RX FIFO.
   - Because `clk_sys` runs at `125 MHz` (`8 ns/cycle`), `hal_spi_transfer()` inserts explicit NOP delays via `spi_cs_delay()` around chip-select transitions:
     - `150` cycles before `CS` low (`t_CSD >= 1.2 µs` deselect time)
     - `32` cycles after `CS` low (`t_CSS >= 250 ns` CS setup time)
     - `32` cycles after `BSY` clears before `CS` high (`t_CSH >= 250 ns` CS hold time)
   - `CS` is unconditionally driven back high before returning, even if an internal FIFO poll times out (`HAL_ERR_TIMEOUT`).

---

## 3. RP2040 vs. RP2350 Register Map (`regs.h`)

Shared drivers in `hal/rp_common/` include `"regs.h"`, which resolves to `hal/rp2040/regs.h` or `hal/rp2350/regs.h` via `-Ihal/$(TARGET)`. Both chips support atomic peripheral register aliases (`XOR = addr + 0x1000`, `SET = addr + 0x2000`, `CLR = addr + 0x3000`).

| Peripheral / Field | RP2040 (`hal/rp2040/regs.h`) | RP2350 (`hal/rp2350/regs.h`) |
| :--- | :--- | :--- |
| `TARGET_NAME` | `"rp2040"` | `"rp2350"` |
| `CLOCKS_BASE` | `0x40008000` | `0x40010000` |
| `RESETS_BASE` | `0x4000C000` | `0x40020000` |
| `IO_BANK0_BASE` | `0x40014000` | `0x40028000` |
| `PADS_BANK0_BASE` | `0x4001C000` | `0x40038000` |
| `XOSC_BASE` | `0x40024000` | `0x40048000` |
| `PLL_SYS_BASE` / `PLL_USB_BASE` | `0x40028000` / `0x4002C000` | `0x40050000` / `0x40058000` |
| `UART0_BASE` | `0x40034000` | `0x40070000` |
| `SPI0_BASE` / `SPI1_BASE` | `0x4003C000` / `0x40040000` | `0x40080000` / `0x40088000` |
| `TIMER_BASE` | `0x40054000` | `0x400B0000` (`TIMER0`) |
| `WATCHDOG_BASE` | `0x40058000` | `0x400D8000` |
| 1 µs Tick Generator | `WATCHDOG_BASE + 0x2C` (`(1<<9) \| 12`) | `TICKS_BASE = 0x40108000` (`+0x18` CTRL, `+0x1C` CYCLES=`12`) |
| `USBCTRL_DPRAM` / `USBCTRL_REGS` | `0x50100000` / `0x50110000` | `0x50100000` / `0x50110000` |
| `SIO_BASE` | `0xD0000000` | `0xD0000000` |
| `SIO` `OUT_SET` / `OUT_CLR` / `OUT_XOR` | `0x014` / `0x018` / `0x01C` | `0x018` / `0x020` / `0x028` |
| `SIO` `OE_SET` / `OE_CLR` | `0x024` / `0x028` | `0x038` / `0x040` |
| `CLK_USB` `CTRL` / `DIV` / `DIV_1_0` | `+0x54` / `+0x58` / `(1<<8)` | `+0x60` / `+0x64` / `(1<<16)` |
| `RESETS`: `IO_BANK0` / `PADS_BANK0` | bit `5` / bit `8` | bit `6` / bit `9` |
| `RESETS`: `PLL_SYS` / `PLL_USB` | bit `12` / bit `13` | bit `14` / bit `15` |
| `RESETS`: `SPI0` / `SPI1` | bit `16` / bit `17` | bit `18` / bit `19` |
| `RESETS`: `TIMER` / `UART0` / `USBCTRL` | bit `21` / `22` / `24` | bit `23` / `26` / `28` |

---

## 4. BMP280 / BME280 Barometer Driver (`drivers/bmp280.[ch]`)

### SPI Framing & Register Configuration

- **Framing:** Read sets bit 7 (`reg | 0x80`); write clears bit 7 (`reg & 0x7F`).
- **6-pin breakout requirement:** 4-pin `VCC/GND/SCL/SDA` BMP280 boards hard-tie `CSB` high for I2C-only operation and cannot be used over SPI. The BMP280 latches into SPI mode on the **first falling edge of `CSB`** until power-cycled.

| Register | Address | Value | Meaning |
| :--- | :---: | :---: | :--- |
| `SPL06_ID` | `0x0D` | RO (diag) | Probed only if `0xD0` is unrecognized (`0x10` indicates a Goertek `SPL06-001` clone) |
| `CALIB00..23` | `0x88..0x9F` | RO (24 B) | Factory trimming: `dig_t1..t3`, `dig_p1..p9` (little-endian) |
| `ID` | `0xD0` | RO | `0x58` = BMP280, `0x60` = BME280 |
| `RESET` | `0xE0` | `0xB6` | Power-on soft reset |
| `CTRL_HUM` | `0xF2` | `0x00` | Written only for BME280 (`0x60`) to disable humidity before `CTRL_MEAS` |
| `STATUS` | `0xF3` | RO | Bit 0 = `im_update` (NVM copy in progress) |
| `CTRL_MEAS` | `0xF4` | `0x2F` | `osrs_t = x1` (`001`), `osrs_p = x4` (`011`), normal mode (`11`) |
| `CONFIG` | `0xF5` | `0x04` | `t_sb = 0.5 ms` (`000`), IIR filter coeff 2 (`001`), 4-wire SPI (`0`) |
| `PRESS / TEMP` | `0xF7..0xFC` | RO (6 B) | Atomic burst read: 20-bit `adc_p`, 20-bit `adc_t` |

### Initialization Sequence (`bmp280_init`)

1. Performs two quick reads of `0xD0` (first `CSB` edge latches SPI mode; second verifies presence in `< 35 µs`).
2. Stores `dev->chip_id`. If `id` is neither `0x58` (BMP280) nor `0x60` (BME280), reads `0x0D` into `dev->diag_spl06_id` to diagnose `SPL06-001` clones and returns `HAL_ERR_DEVICE`.
3. Issues soft reset (`0xE0 = 0xB6`), waits `3000 µs` (pumping USB/UART), then polls `STATUS` bit 0 (`im_update == 0`) up to `10` times with `1000 µs` spacing (returning `HAL_ERR_TIMEOUT` on failure).
4. Re-reads `0xD0` to confirm chip identity post-reset, then burst-reads the 24 calibration bytes (`0x88..0x9F`). Rejects `dig_t1` or `dig_p1` equal to `0x0000` or `0xFFFF` with `HAL_ERR_BUS`.
5. On BME280 (`0x60`), writes `CTRL_HUM = 0x00` first. Writes `CONFIG = 0x04`, then `CTRL_MEAS = 0x2F`, and reads `CTRL_MEAS` back to confirm it equals `0x2F` (else `HAL_ERR_BUS`).

### Sampling, Compensation & Pad Altitude

- **Atomic burst read (`bmp280_read_sample`):** Reads `0xF7..0xFC` in a single 7-byte SPI transaction so pressure and temperature come from the same conversion latch.
- **Fault & staleness flags:** If `adc_p == 0x80000` or `adc_t == 0x80000` (skipped measurement), sets `BMP280_FLAG_SKIPPED` (`0x02`) and returns `HAL_ERR_NOT_READY`. If both raw ADCs match the previous sample, sets `BMP280_FLAG_STALE` (`0x01`).
- **Bosch integer compensation:**
  - `bmp280_compensate_temp_c100()` computes `t_fine` and temperature in `0.01 °C` (32-bit integer arithmetic).
  - `bmp280_compensate_press_q24_8()` computes pressure in Q24.8 Pascals (`Pa * 256`, 64-bit integer arithmetic, guarded against `var1 == 0`). `press_pa = (press_q24_8 + 128u) >> 8`.
- **Pad pressure `P0` lock & relative altitude (`core/app.c`):**
  - The first `P0_SAMPLES = 64` valid 50 Hz baro samples (~1.28 s) are accumulated in Q24.8 precision and averaged to lock `s_p0_q24_8` (`TELEM_FLAG_P0_LOCKED` set; `rel_alt_cm = 0` while locking).
  - Once locked, relative altitude above the pad is computed in centimeters using the first-order barometric approximation (accurate to ~1% below ~1500 m AGL, using full Q24.8 pressure resolution):
    ```c
    int64_t dp = (int64_t)s_p0_q24_8 - (int64_t)s.press_q24_8;
    s_rel_alt_cm = (int32_t)(((int64_t)843400 * dp) / (int64_t)s_p0_q24_8);
    ```

---

## 5. ADXL345 Accelerometer Driver (`drivers/adxl345.[ch]`)

### SPI Framing & Register Configuration

- **Framing:** Bit 7 = Read (`1`) / Write (`0`); Bit 6 = Multi-byte (`1`) / Single-byte (`0`); Bits 5:0 = Register address.

| Register | Address | Value | Meaning |
| :--- | :---: | :---: | :--- |
| `DEVID` | `0x00` | `0xE5` (RO) | Fixed device ID check |
| `BW_RATE` | `0x2C` | `0x0C` | 400 Hz output data rate, 200 Hz bandwidth |
| `POWER_CTL` | `0x2D` | `0x08` | Measurement mode enabled |
| `DATA_FORMAT` | `0x31` | `0x0B` | 4-wire SPI (`0`), `FULL_RES = 1` (`256 LSB/g`), `±16 g` range (`11`) |
| `DATAX0..DATAZ1` | `0x32..0x37` | Burst RO | 7-byte transfer starting with command byte `0x32 \| 0xC0 = 0xF2` |

`adxl345_init()` checks `DEVID == 0xE5`, writes `DATA_FORMAT`, `BW_RATE`, and `POWER_CTL`, then reads `DATA_FORMAT` back to verify bus integrity (`HAL_ERR_BUS` on mismatch).

### Division-Free Scaling & Saturation Detection

In full-resolution `±16 g` mode, scale is exactly `256 LSB/g = 1000 / 256 mg/LSB = 125 / 32 mg/LSB` (`3.90625 mg/LSB`). `adxl345_raw_to_mg()` avoids software division (`__aeabi_idiv`) on Cortex-M0+:

```c
int32_t adxl345_raw_to_mg(int16_t raw)
{
    int32_t v = (int32_t)raw * 125;
    return (v + 16) >> 5;
}
```

If any axis meets `raw >= 4095 || raw <= -4095` (13-bit full-scale `±16 g` clipping), `adxl345_read_sample()` sets `ADXL345_FLAG_SATURATED` (`0x01`), which `core/app.c` latches into `TELEM_FLAG_IMU_SAT` (`0x08`) for the next telemetry frame.

### Dual Boxcar Anti-Aliasing & Peak Impulse Capture (`core/app.c`)

Because the ADXL345 outputs at **400 Hz** (200 Hz bandwidth), `avionics_step_imu_400hz()` polls every `2.5 ms` (preventing high-frequency motor vibration from aliasing into a false DC acceleration bias) and maintains two simultaneous filters:

1. **2-Sample (200 Hz) Anti-Aliasing Pair:** Averages every 2 consecutive 400 Hz samples into `s_pair_mg[3]`, readable via `avionics_get_accel_200hz(int16_t mg_out[3])` for Phase 2 200 Hz Kalman prediction.
2. **8-Sample (50 Hz) Telemetry Boxcar + Signed Peak-Z Tracker:** Averages every `IMU_WINDOW_SAMPLES = 8` samples into `ax_mg`, `ay_mg`, `az_mg` for 50 Hz telemetry, while simultaneously tracking `peak_az_mg` — the signed Z-axis reading with the largest absolute magnitude `|az|` seen during the 8-sample window so brief thrust or impact impulses are never hidden by boxcar averaging.
