# Hardware Wiring, Peripherals & Sensor Drivers

This document covers the physical wiring, RP2040/RP2350 electrical and silicon guardrails, peripheral register maps (`SPI0`, `SPI1`, `I2C0`), and the six portable device drivers in `drivers/`.

---

## 1. Bus Topology & Complete Pinout (Pico W & Pico 2)

```mermaid
flowchart LR
    MCU["RP2040 (Pico W) / RP2350 (Pico 2)<br/>clk_sys=125 MHz, clk_peri=12 MHz, clk_usb=48 MHz"]

    subgraph SPI0["SPI0: Shared Sensor Bus (1.0 MHz, Mode 3)"]
        BMP["BMP280 / BME280<br/>CS = GP5 (50 Hz)"]
        MPU["MPU-9250 / 6500<br/>CS = GP6 (400 Hz)"]
        LIS["7Semi LIS3DH<br/>CS = GP7 (400 Hz)"]
        ADXL["ADXL345 (GY-291)<br/>CS = GP8 (400 Hz)*"]
    end

    subgraph SPI1["SPI1: Dedicated Storage Bus (6.0 MHz, Mode 3)"]
        FLASH["7Semi W25Qxx NOR Flash<br/>CS = GP13 (async 256 B pages)"]
    end

    subgraph I2C0["I2C0: Magnetometer Bus (400 kHz Fast Mode)"]
        MAG["MMC56x3 (MMC5603NJ)<br/>Addr 0x30 (50 Hz)"]
    end

    subgraph IO["Telemetry & Status"]
        USB["USB CDC (/dev/ttyACM0)"]
        UART["UART0 (GP0/GP1, 115200 8N1)"]
        LED["Status LED (GP15)"]
    end

    MCU -- "GP2 SCK / GP3 MOSI / GP4 MISO" --> SPI0
    MCU -- "GP10 SCK / GP11 MOSI / GP12 MISO" --> SPI1
    MCU -- "GP16 SDA / GP17 SCL" --> I2C0
    MCU --> IO
```

*\*ADXL345 supports either `SPI0` (`CS=GP8` with OR-gate) or zero-IC automatic fallback on `I2C0 @ 0x53` (see Section 2).*

### Pin-by-Pin Wiring Table

| Bus | GPIO | Pico Pin | `FUNCSEL` | `PADS_BANK0` Flags | Signal | Connect To | Notes |
| :--- | :--- | :---: | :---: | :--- | :--- | :--- | :--- |
| **UART0** | `GP0` | 1 | `2` (UART) | `4mA \| SCHMITT` | `TX` | USB-UART `RX` | `115200 8N1`, mirrors USB CDC |
| **UART0** | `GP1` | 2 | `2` (UART) | `IE \| PUE \| SCHMITT` | `RX` | USB-UART `TX` | Ground commands (`#INFO/#DUMP/#ERASE`) |
| **SPI0** | `GP2` | 4 | `1` (SPI) | `IE \| 4mA \| SCHMITT` | `SCK` | `BMP280 SCL`, `MPU SCL/SCLK`, `LIS3DH SCL/SPC`, `ADXL345 SCL` | Mode 3 (`CPOL=1, CPHA=1`), `1.0 MHz` |
| **SPI0** | `GP3` | 5 | `1` (SPI) | `IE \| 4mA \| SCHMITT` | `MOSI` | `BMP280 SDA`, `MPU SDA/SDI`, `LIS3DH SDA/SDI`, `ADXL345 SDA`* | *Gate ADXL345 `SDA` if on `SPI0` (§2) |
| **SPI0** | `GP4` | 6 | `1` (SPI) | `IE \| PUE \| SCHMITT` | `MISO` | `BMP280 SDO`, `MPU AD0/SDO`, `LIS3DH SDO/SA0`, `ADXL345 SDO` | Pull-up makes absent chips read `0xFF` |
| **SPI0** | `GP5` | 7 | `5` (SIO) | `IE \| 4mA \| PUE \| SCHMITT` | `CS_BARO` | `BMP280 CSB` | 6-pin SPI breakout required |
| **SPI0** | `GP6` | 9 | `5` (SIO) | `IE \| 4mA \| PUE \| SCHMITT` | `CS_MPU` | `MPU-9250/6500 NCS` | Tie `MPU FSYNC` to `GND` |
| **SPI0** | `GP7` | 10 | `5` (SIO) | `IE \| 4mA \| PUE \| SCHMITT` | `CS_LIS` | `7Semi LIS3DH CS` | Active-low manual SIO |
| **SPI0** | `GP8` | 11 | `5` (SIO) | `IE \| 4mA \| PUE \| SCHMITT` | `CS_ADXL` | `ADXL345 CS` | Optional `I2C0 @ 0x53` auto-fallback |
| **SPI1** | `GP10` | 14 | `1` (SPI) | `IE \| 4mA \| SCHMITT` | `SCK` | `7Semi Flash CLK` | Mode 3, `6.0 MHz` dedicated 6-pin storage |
| **SPI1** | `GP11` | 15 | `1` (SPI) | `IE \| 4mA \| SCHMITT` | `MOSI` | `7Semi Flash MOSI` | |
| **SPI1** | `GP12` | 16 | `1` (SPI) | `IE \| PUE \| SCHMITT` | `MISO` | `7Semi Flash MISO` | |
| **SPI1** | `GP13` | 17 | `5` (SIO) | `IE \| 4mA \| PUE \| SCHMITT` | `CS_FLASH` | `7Semi Flash CS` | `WP#` & `HOLD#` tied high on 6-pin PCB |
| **GPIO** | `GP15` | 20 | `5` (SIO) | `4mA \| SCHMITT` | `LED` | External LED + resistor | ~2 Hz all OK, ~8 Hz any offline |
| **I2C0** | `GP16` | 21 | `3` (I2C) | `IE \| PUE \| SCHMITT` | `SDA` | `MMC56x3 SDA` | `400 kHz` Fast Mode (10 kΩ on breakout; add 4.7 kΩ if absent) |
| **I2C0** | `GP17` | 22 | `3` (I2C) | `IE \| PUE \| SCHMITT` | `SCL` | `MMC56x3 SCL` | `400 kHz` Fast Mode |
| **Power** | `3V3(OUT)` / `GND` | 36 / 38 | — | — | `3.3 V` / `GND` | All 6 breakouts + USB-UART `GND` | `300 mA` regulator vs ~50 mA peak load |

- **Reserved pins:** Do not use `GP23`, `GP24`, `GP25`, or `GP29` on Pico W / Pico 2 W (CYW43 wireless module).
- **Free GPIOs:** `GP9`, `GP14`, `GP18–GP22`, `GP26–GP28` (ADC0–ADC2) remain available for `MPU INT`, battery voltage sensing, buzzer, or recovery continuity checks.
- **Bus clock rationale:** `SPI0` runs at **1.0 MHz** (`CPSDVSR = 12` from `12 MHz clk_peri`) to obey the MPU-6500/9250 `<= 1.0 MHz` register configuration limit without runtime clock switching. `SPI1` runs independently at **6.0 MHz** (`CPSDVSR = 2`) dedicated solely to the `7Semi W25Qxx` NOR flash (`260 B` page program clocks out in `~347 µs` with zero sensor bus contention).

---

## 2. Electrical & Silicon Guardrails

1. **3.3 V power & decoupling:** Power all 6 breakouts from `3V3(OUT)` (pin 36). On `MMC56x3` (and breakouts exposing both `VIN` and `3V3`/`3Vo`), connect Pico `3V3(OUT)` to **`VIN`** and **leave `3V3`/`3Vo` unconnected** (`3Vo`/`3V3` is the onboard regulator output, while `VIN` powers both the LDO and the `SDA`/`SCL` level-shifter pull-ups; never apply 5 V `VBUS` to `VIN`, as RP2040/RP2350 GPIOs are strictly 3.3 V). Add `10 µF + 100 nF` decoupling near the `7Semi Flash` and `MMC56x3` rails.
2. **Pre-asserting all 5 CS pins HIGH:** `hal_board_init()` drives `GP5, GP6, GP7, GP8, GP13` HIGH via `SIO_GPIO_OUT_SET` and `SIO_GPIO_OE_SET` *before* configuring `SPI0`/`SPI1`, preventing spurious boot falling edges.
3. **RP2350 Pad Isolation (`ISO`, bit 8):** `rp_gpio_setup()` writes the full `PADS_BANK0` register word with bit 8 cleared, automatically removing RP2350 reset pad isolation on every configured GPIO.
4. **Explicit PL022 CS timing (`hal_spi.c`):** At `125 MHz clk_sys`, `hal_spi_transfer_sg()` inserts bounded NOP delays: `150` cycles (`>= 1.2 µs` `t_CSD`), `32` cycles (`>= 250 ns` `t_CSS`), and `32` cycles (`>= 250 ns` `t_CSH`), and unconditionally drives `CS` high on error.
5. **Mandatory `SPI0` Boot I2C-Lockout Order (`core/app.c`):**
   - `1. MPU-9250/6500 (GP6)`: writes `USER_CTRL (0x6A) = 0x10` (`I2C_IF_DIS`) right after reset to shut off its internal I2C slave.
   - `2. LIS3DH (GP7)`: read-modify-writes `0x17 |= 0x80` (`I2C_DISABLE`, preserving ST factory trim bits `[6:0]`) so `CS=1` never re-enables I2C listening.
   - `3. BMP280/BME280 (GP5)`: its first `CSB` falling edge permanently latches SPI mode until power-off.
6. **9-Clock `I2C0` Bus Recovery (`hal_i2c.c`):** Before routing `GP16`/`GP17` to `FUNC_I2C`, `hal_i2c_init()` checks `SDA` and toggles open-drain `SCL` up to 9 times + STOP if a warm reset left `MMC56x3` holding `SDA` low.

> [!WARNING]
> **ADXL345 Shared-SPI Silicon Hazard (`CS = 1` Active I2C Listener)**
> Unlike BMP280, MPU-6500/9250, and LIS3DH, the **ADXL345 has no register bit to disable its I2C state machine when `CS = 1`**. On an idle-high Mode 3 (`CPOL = 1`) shared `SPI0` bus, `MOSI` transitions while `GP8 = 1` mimic I2C `START` conditions and can cause ADXL345 to drive `ACK` low on `MOSI` if another sensor's payload matches `0xA6`/`0xA7` (`0x53`) or `0x3A`/`0x3B` (`0x1D`).
>
> **Two Hardware-Safe Options (Both Supported Automatically in `drivers/adxl345.c`):**
> - **Option A (`SPI0`, `CS = GP8`):** Gate ADXL345 `SDA` with a single `74LVC1G32` OR gate (`SDA_ADXL = SPI0_MOSI OR GP8_CS`) per Analog Devices' datasheet so `SDA_ADXL` stays HIGH whenever `GP8 = 1`.
> - **Option B (Zero extra ICs — `I2C0 @ 0x53`):** Tie ADXL345 `CS -> 3V3(OUT)` and `SDO -> GND`, and wire `SDA`/`SCL` to `GP16`/`GP17` alongside `MMC56x3` (`0x30`). Leave `GP8` unwired; `adxl345_init()` automatically falls back to `I2C0 @ 0x53` and logs `# adxl345(i2c) status=0 id=0xE5` in the boot banner.

---

## 3. RP2040 vs. RP2350 Register Map (`regs.h`)

Shared drivers in `hal/rp_common/` include `"regs.h"`, resolved to `hal/rp2040/regs.h` or `hal/rp2350/regs.h` via `-Ihal/$(TARGET)`. Atomic aliases are `+0x1000` (XOR), `+0x2000` (SET), and `+0x3000` (CLR).

| Peripheral / Field | RP2040 (`hal/rp2040/regs.h`) | RP2350 (`hal/rp2350/regs.h`) |
| :--- | :--- | :--- |
| `CLOCKS_BASE` / `RESETS_BASE` | `0x40008000` / `0x4000C000` | `0x40010000` / `0x40020000` |
| `IO_BANK0_BASE` / `PADS_BANK0_BASE` | `0x40014000` / `0x4001C000` | `0x40028000` / `0x40038000` |
| `XOSC_BASE` / `PLL_SYS` / `PLL_USB` | `0x40024000` / `0x40028000` / `0x4002C000` | `0x40048000` / `0x40050000` / `0x40058000` |
| `UART0_BASE` | `0x40034000` | `0x40070000` |
| `SPI0_BASE` / `SPI1_BASE` | `0x4003C000` / `0x40040000` | `0x40080000` / `0x40088000` |
| `I2C0_BASE` | `0x40044000` | `0x40090000` |
| `TIMER_BASE` / `WATCHDOG_BASE` | `0x40054000` / `0x40058000` | `0x400B0000` (`TIMER0`) / `0x400D8000` |
| 1 µs Tick Generator | `WATCHDOG + 0x2C` (`(1<<9)\|12`) | `TICKS = 0x40108000` (`+0x18` CTRL, `+0x1C` CYCLES=`12`) |
| `USBCTRL_DPRAM` / `USBCTRL_REGS` | `0x50100000` / `0x50110000` | `0x50100000` / `0x50110000` |
| `SIO` `IN` / `OUT_SET` / `OUT_CLR` / `OUT_XOR` | `0x004` / `0x014` / `0x018` / `0x01C` | `0x004` / `0x018` / `0x020` / `0x028` |
| `SIO` `OE_SET` / `OE_CLR` | `0x024` / `0x028` | `0x038` / `0x040` |
| `CLK_USB` `CTRL` / `DIV` / `DIV_1_0` | `+0x54` / `+0x58` / `(1<<8)` | `+0x60` / `+0x64` / `(1<<16)` |
| `RESETS`: `I2C0` / `IO_BANK0` / `PADS_BANK0` | bit `3` / `5` / `8` | bit `4` / `6` / `9` *(HSTX at bit 3)* |
| `RESETS`: `PLL_SYS` / `PLL_USB` | bit `12` / `13` | bit `14` / `15` |
| `RESETS`: `SPI0` / `SPI1` | bit `16` / `17` | bit `18` / `19` |
| `RESETS`: `TIMER` / `UART0` / `USBCTRL` | bit `21` / `22` / `24` | bit `23` / `26` / `28` |

---

## 4. Portable Device Drivers (`drivers/`)

### 4.1 BMP280 / BME280 Barometer (`drivers/bmp280.[ch]`)
- **Bus:** `HAL_SPI_BARO` (`SPI0`, `CS=GP5`), 50 Hz.
- **Identification:** Reads `0xD0` twice (first `CSB` edge latches SPI mode). Accepts `0x58` (BMP280) and `0x60` (BME280, disabling humidity via `CTRL_HUM 0xF2 = 0x00`). On unknown ID, probes `0x0D` (`diag_spl06_id`) to detect Goertek `SPL06-001` (`0x10`) clones.
- **Config:** Soft reset (`0xE0 = 0xB6`), 3 ms wait + bounded `STATUS.im_update` poll (max 10×1 ms), 24-byte trimming validation (`dig_t1`/`dig_p1` not `0x0000`/`0xFFFF`), `CONFIG (0xF5) = 0x04` (`t_sb = 0.5 ms`, IIR coeff 2, 4-wire SPI), `CTRL_MEAS (0xF4) = 0x2F` (`osrs_t = x1`, `osrs_p = x4`, normal mode) + read-back check.
- **Compensation & Altitude:** Atomic 6-byte burst (`0xF7..0xFC`) via `hal_spi_transfer_sg()`, skipped (`0x80000`) & stale flags, Bosch 32-bit `temp_c100` (`0.01 °C`) and 64-bit Q24.8 `press_q24_8` (`Pa * 256`). `core/app.c` locks pad `P0` over `64` valid Q24.8 samples (~1.28 s) and computes `rel_alt_cm = (843400 * (P0 - P)) / P0`.

### 4.2 MPU-9250 / MPU-6500 6-DoF IMU (`drivers/mpu6500.[ch]`)
- **Bus:** `HAL_SPI_MPU` (`SPI0`, `CS=GP6`), 400 Hz.
- **Identification:** Reads `WHO_AM_I` (`0x75`) and accepts `0x70` (MPU-6500), `0x71` (MPU-9250), or `0x73` (MPU-9255). Remarked MPU-6500 boards without an internal AK8963 work identically; the external `MMC56x3` supplies magnetometry.
- **Config:** Soft reset (`PWR_MGMT_1 0x6B = 0x80`, 10 ms; `SIGNAL_PATH_RESET 0x68 = 0x07`, 10 ms), PLL clock (`0x6B = 0x01`), all 6 axes enabled (`0x6C = 0x00`), **`USER_CTRL (0x6A) = 0x10` (`I2C_IF_DIS`)**, 184 Hz DLPF on gyro (`0x1A = 0x01`) & accel (`0x1D = 0x01`), `SMPLRT_DIV (0x19) = 0x01` (500 Hz internal), `GYRO_CONFIG (0x1B) = 0x18` (`±2000 dps`), `ACCEL_CONFIG (0x1C) = 0x18` (`±16 g`) + read-back check.
- **Burst & Division-Free Scaling:** Single 14-byte big-endian burst (`0x3B | 0x80`).
  - Accel (`2048 LSB/g`): `mg = ((int32_t)raw * 125 + 128) >> 8`.
  - Gyro (`16.4 LSB/dps`): `dps10 = ((int32_t)raw * 1249 + 1024) >> 11` (`0.1 deg/s`).
  - Saturation flags (`MPU6500_FLAG_ACCEL_SAT`, `MPU6500_FLAG_GYRO_SAT`) at `|raw| >= 32760`.

### 4.3 7Semi LIS3DH Redundant Accelerometer (`drivers/lis3dh.[ch]`)
- **Bus:** `HAL_SPI_LIS` (`SPI0`, `CS=GP7`), 400 Hz.
- **Identification & I2C Disable:** Checks `WHO_AM_I (0x0F) == 0x33`. Read-modify-writes `0x17 |= 0x80` (`I2C_DISABLE`, preserving factory trim bits `[6:0]`).
- **Config:** `CTRL_REG4 (0x23) = 0xB8` (`BDU = 1` prevents MSB/LSB tearing, `±16 g`, `HR = 1` 12-bit, 4-wire SPI), `CTRL_REG1 (0x20) = 0x77` (`400 Hz`, X/Y/Z enabled) + `CTRL_REG4` read-back check.
- **Burst & ST `±16 g` HR Scaling:** 6-byte little-endian burst (`0x28 | 0xC0`). Extracts signed 12-bit left-justified count (`-2048..+2047`) and scales by ST's exact **`12 mg/digit`** factor (`mg = raw12 * 12`). Sets `LIS3DH_FLAG_SATURATED` at `|raw12| >= 2047`.

### 4.4 GY-291 ADXL345 Tertiary Accelerometer (`drivers/adxl345.[ch]`)
- **Bus:** Probes `HAL_SPI_ADXL` (`SPI0`, `CS=GP8`) first; if `DEVID != 0xE5`, automatically probes `I2C0 @ 0x53` (`dev->on_i2c = 1`).
- **Config:** `DATA_FORMAT (0x31) = 0x0B` (4-wire SPI / I2C compatible, `FULL_RES = 1` 256 LSB/g, `±16 g`), `BW_RATE (0x2C) = 0x0C` (`400 Hz` ODR / `200 Hz` BW), `POWER_CTL (0x2D) = 0x08` + `DATA_FORMAT` read-back check.
- **Burst & Scaling:** 6-byte burst from `0x32` (`0x32 | 0xC0` on SPI, `hal_i2c_read_regs` on I2C). Shift scaling `mg = ((int32_t)raw * 125 + 16) >> 5`; sets `ADXL345_FLAG_SATURATED` at `|raw| >= 4095`.
- **Triple-Accelerometer Boxcar, Peak & Voting (`core/app.c`):** All online IMUs are polled at 400 Hz and 8-sample boxcar averaged to 50 Hz. Primary accel (`ax/ay/az`, `peak_az_mg`, and 200 Hz `avionics_get_accel_200hz`) follows priority `MPU -> LIS3DH -> ADXL345`. Any `> 500 mg` vertical Z disagreement between two online accelerometers raises `TELEM_FLAG_ACCEL_MISMATCH` (`0x100`).

### 4.5 MMC56x3 (MMC5603NJ) 20-Bit Magnetometer (`drivers/mmc56x3.[ch]`)
- **Bus:** `I2C0` (`GP16` SDA, `GP17` SCL, `400 kHz`), fixed 7-bit address **`0x30`**, 50 Hz.
- **Init:** Checks `PRODUCT_ID (0x39) == 0x10`, soft-resets (`CTRL1 0x1C = 0x80`, 20 ms), triggers initial `Do_Set` coil pulse (`CTRL0 0x1B = 0x08`, 1 ms), sets `CTRL1 = 0x01` (`BW = 01`, ~3.5 ms conversion), `ODR (0x1A) = 50` (50 Hz), `CTRL0 (0x1B) = 0xA0` (`Cmm_freq_en | Auto_SR_en` automatic Set/Reset degaussing), and `CTRL2 (0x1D) = 0x10` (`Cmm_en` continuous mode).
- **20-Bit Read & Scaling:** 9-byte `I2C0` burst (`0x00..0x08`): `raw20 = (out0 << 12) | (out1 << 4) | (out2 >> 4)`, null-field centered at `524288` (`2^19`), scaled to milligauss (`0.0625 mG/LSB = 1/16 mG/LSB`): `mG = (centered ± 8) / 16`.

### 4.6 7Semi W25Qxx SPI NOR Flash (`drivers/w25qxx.[ch]`)
- **Bus:** Dedicated `HAL_SPI_FLASH` (`SPI1`, `CS=GP13`, `6.0 MHz`, Mode 3).
- **Auto-Sizing (`w25q_init`):** Wakes with `0xAB` (`50 µs`), reads JEDEC `0x9F` (`mfg_id`, `mem_type`, `cap_code` in `0x10..0x1C`), computes `capacity_bytes = 1u << cap_code` (`0x15` = 2 MB `W25Q16`, `0x17` = 8 MB `W25Q64`, `0x18` = 16 MB `W25Q128`) and `page_count = capacity_bytes >> 8`.
- **Non-Blocking Design:** Winbond `W25Qxx` Page Program takes `0.4–3.0 ms` and 4 KB Sector Erase takes `50–400 ms` — both exceed the `2.5 ms` 400 Hz tick. `w25q_page_program_start()` and `w25q_sector_erase_start()` check `w25q_is_busy()` (`RDSR1 0x05 & 0x01`), send `WREN (0x06)` + command/payload via zero-copy `hal_spi_transfer_sg()`, and return immediately without busy-waiting.
