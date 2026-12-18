# RP Avionics

Bare-metal rocket avionics firmware for Raspberry Pi Pico W (`rp2040`) and Pico 2 (`rp2350`) written in freestanding C99 and Thumb assembly without the Pico SDK.

The firmware polls five sensors and logs flight data to external SPI NOR flash while streaming 50 Hz CSV telemetry simultaneously over native USB CDC (`/dev/ttyACM0`) and `UART0` (`115200 8N1`):
- `BMP280` / `BME280` barometer at 50 Hz (`SPI0`, `CS=GP5`)
- `MPU-9250` / `MPU-6500` 6-axis gyro + accelerometer at 400 Hz (`SPI0`, `CS=GP6`)
- `7Semi LIS3DH` redundant 3-axis accelerometer at 400 Hz (`SPI0`, `CS=GP7`)
- `ADXL345` (GY-291) tertiary 3-axis accelerometer at 400 Hz (`SPI0`, `CS=GP8`, or automatic `I2C0 @ 0x53` fallback)
- `MMC56x3` (`MMC5603NJ`) 20-bit magnetometer at 50 Hz (`I2C0`, `0x30`)
- `7Semi W25Qxx` SPI NOR flash non-blocking black-box logger (`SPI1`, `CS=GP13`)

A Linux host simulator target (`host_test`) compiles and verifies the exact portable `core/` and `drivers/` code under ASan and UBSan without hardware.

## Wiring

- `SPI0` runs at **1.0 MHz** (Mode 3) for the shared sensor bus.
- `SPI1` runs at **6.0 MHz** (Mode 3) dedicated exclusively to the `7Semi W25Qxx` NOR flash.
- `I2C0` runs at **400 kHz** Fast Mode for `MMC56x3` (and optional `ADXL345 @ 0x53`).

| Bus | GPIO | Pin | Signal | Connect To |
| :--- | :--- | :---: | :--- | :--- |
| UART0 | GP0 | 1 | TX | USB-UART RX (`115200 8N1`) |
| UART0 | GP1 | 2 | RX | USB-UART TX |
| SPI0 | GP2 | 4 | SCK | BMP280 `SCL`, MPU `SCL`, LIS3DH `SCL`, ADXL345 `SCL` |
| SPI0 | GP3 | 5 | MOSI | BMP280 `SDA`, MPU `SDA`, LIS3DH `SDA`, ADXL345 `SDA`* |
| SPI0 | GP4 | 6 | MISO | BMP280 `SDO`, MPU `AD0/SDO`, LIS3DH `SDO`, ADXL345 `SDO` |
| SPI0 | GP5 | 7 | CS | BMP280 `CSB` (6-pin SPI breakout) |
| SPI0 | GP6 | 9 | CS | MPU-9250/6500 `NCS` (tie `FSYNC` to `GND`) |
| SPI0 | GP7 | 10 | CS | 7Semi LIS3DH `CS` |
| SPI0 | GP8 | 11 | CS | ADXL345 `CS` *(or wire ADXL345 to `I2C0 @ 0x53`; see note below)* |
| SPI1 | GP10 | 14 | SCK | 7Semi Flash `CLK` (6-pin breakout) |
| SPI1 | GP11 | 15 | MOSI | 7Semi Flash `MOSI` |
| SPI1 | GP12 | 16 | MISO | 7Semi Flash `MISO` |
| SPI1 | GP13 | 17 | CS | 7Semi Flash `CS` |
| GPIO | GP15 | 20 | LED | Status LED (~2 Hz all OK, ~8 Hz any offline); Pico 2 also mirrors it on the onboard LED (GP25). Solid on = stuck after board init |
| I2C0 | GP16 | 21 | SDA | MMC56x3 `SDA` |
| I2C0 | GP17 | 22 | SCL | MMC56x3 `SCL` |
| USB | - | USB | CDC | Host `/dev/ttyACM0` |

- Power all modules from `3V3(OUT)` (pin 36) with common `GND`. All signals are 3.3 V only.
- On `MMC56x3` (and `LIS3DH` if it has both `VIN` and `3V3`/`3Vo`), connect Pico `3V3(OUT)` to **`VIN`** and leave **`3V3`/`3Vo` unconnected** (`3V3`/`3Vo` is the breakout's regulator output; `VIN` also powers the I2C level-shifter pull-ups—never feed 5 V `VBUS` into `VIN`).
- Do not use `GP23`, `GP24`, `GP25`, or `GP29` on Pico W or Pico 2 W (reserved for CYW43 wireless).
- *\*ADXL345 shared-SPI note:* ADXL345 keeps its I2C listener active when `CS=1` on a shared Mode 3 bus. Either gate ADXL345 `SDA` with an OR gate (`SPI0_MOSI | GP8`), **or** connect ADXL345 to `I2C0` (`GP16/GP17`, tie `CS -> 3V3`, `SDO -> GND` for address `0x53`) — the driver auto-detects `I2C0 @ 0x53` if `GP8` is unwired. See [docs/hardware-and-drivers.md](docs/hardware-and-drivers.md).

## Build and Flash

Install `arm-none-eabi-gcc`, `gcc` (with ASan and UBSan), and `python3`.

```bash
make                    # run host tests, then build both UF2s
make test               # run all 10 host test suites (ASan + UBSan)
make test FILTER=mmc    # run a single matching host test suite
make hw-test            # run live bench test on connected Pico (/dev/ttyACM0)
make hw-test ONLY="mmc flash"  # bench-test a subset of wired breakouts
make TARGET=rp2040      # build Pico W UF2
make TARGET=rp2350      # build Pico 2 UF2
make size               # show Flash and RAM usage
make clean
```

Hold `BOOTSEL`, connect the board over USB, and run:

```bash
make flash                  # auto-detect board from INFO_UF2.TXT and copy UF2
make flash MOUNT=/mnt/pico  # specify mount path manually
```

## Telemetry and Flash Tools

View live 50 Hz telemetry (`matplotlib` GUI if installed, else zero-dependency `curses` dashboard):

```bash
python3 tools/live_plot.py                  # auto-detect /dev/ttyACM* or /dev/ttyUSB*
python3 tools/live_plot.py /dev/ttyACM0     # explicit port
```

Inspect, download, or erase logged flight pages from the `7Semi W25Qxx` NOR flash over USB CDC / UART0:

```bash
python3 tools/flash_tool.py info                # JEDEC ID, size, and used pages
python3 tools/flash_tool.py dump flight.csv     # download CRC-checked pages to CSV
python3 tools/flash_tool.py erase               # erase used 4 KB sectors (pad only)
```

Sample `# boot` banner and 50 Hz CSV output:

```text
# boot rp2040
# bmp280 status=0 id=0x58
# mpu6500 status=0 id=0x70
# lis3dh status=0 id=0x33
# adxl345 status=0 id=0xE5
# mmc56x3 status=0 id=0x10
# w25qxx status=0 jedec=0xEF4017 size_kb=8192 next_page=0
# t_us,ax_mg,ay_mg,az_mg,peak_az_mg,gx_dps10,gy_dps10,gz_dps10,lis_az_mg,adxl_az_mg,mx_mg,my_mg,mz_mg,press_pa,temp_c100,alt_cm,flash_pg,flags
1280000,8,-12,1000,1012,10,-20,5,996,1000,210,-140,415,91245,2640,0,12,127
```

## Directory Layout

- `arch/` - boot code (`boot2.S` / `image_def.S`), startup, dual-PLL clocks, linker scripts, and 400 Hz main loop
- `hal/` - portable interface (`hal.h`), RP2040/RP2350 `SPI`/`I2C`/`UART`/`USB CDC`/`time` drivers, and PC simulator
- `drivers/` - `bmp280`, `mpu6500`, `lis3dh`, `adxl345`, `mmc56x3`, and `w25qxx` drivers
- `core/` - 400 Hz step engine (`app`), non-blocking CRC-16 flash logger (`flash_log`), seqlock (`snapshot`), SoA ring, and CSV output
- `tests/` - host unit and closed-loop tests (ASan + UBSan)
- `tools/` - UF2 builder (`make_uf2.py`), live telemetry viewer (`live_plot.py`), flash CLI (`flash_tool.py`), and bench test (`hw_test.py`)

## Documentation

- [docs/architecture.md](docs/architecture.md) - layering, Power-of-10 bounds, boot/clocks, memory/stack usage, and 400 Hz schedule
- [docs/hardware-and-drivers.md](docs/hardware-and-drivers.md) - pinout, silicon guardrails, RP2040/RP2350 registers, and all 6 drivers
- [docs/telemetry-and-tools.md](docs/telemetry-and-tools.md) - USB CDC + UART0 I/O, 18-column CSV, flags, NOR flash log format, and Python tools
- [docs/testing-and-api.md](docs/testing-and-api.md) - public C API, host simulator tests, troubleshooting, and Phase 2 roadmap
