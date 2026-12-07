# RP Avionics

This repository contains bare-metal avionics firmware for the Raspberry Pi Pico W (`rp2040`) and Pico 2 (`rp2350`). It uses freestanding C99 and Thumb assembly, not the Pico SDK.

The firmware reads two sensors and sends 50 Hz CSV telemetry over USB (`/dev/ttyACM0`) and `UART0` (`115200 8N1`):
- `BMP280` / `BME280` barometer at 50 Hz on `SPI0`
- `ADXL345` accelerometer at 400 Hz on `SPI1`

A Linux test target (`host_test`) runs the flight code on a PC without hardware.

## Wiring

Each sensor uses a separate SPI bus (Mode 3, 2 MHz).

| Bus | GPIO | Pin | Signal | Connect To |
| :--- | :--- | :--- | :--- | :--- |
| SPI0 | GP2 | 4 | SCK | BMP280 SCL |
| SPI0 | GP3 | 5 | MOSI | BMP280 SDA |
| SPI0 | GP4 | 6 | MISO | BMP280 SDO |
| SPI0 | GP5 | 7 | CS | BMP280 CSB (use a 6-pin breakout) |
| SPI1 | GP10 | 14 | SCK | ADXL345 SCL (GY-291) |
| SPI1 | GP11 | 15 | MOSI | ADXL345 SDA |
| SPI1 | GP12 | 16 | MISO | ADXL345 SDO |
| SPI1 | GP13 | 17 | CS | ADXL345 CS |
| UART0 | GP0 | 1 | TX | USB-UART RX (`115200 8N1`) |
| UART0 | GP1 | 2 | RX | USB-UART TX |
| GPIO | GP15 | 20 | LED | Status LED (2 Hz OK, 8 Hz fault) |
| USB | - | USB | CDC | Host `/dev/ttyACM0` |

- Power both sensors from `3V3(OUT)` (pin 36). All pins use 3.3 V logic only.
- Do not use `GP23`, `GP24`, `GP25`, or `GP29` on Pico W or Pico 2 W. The onboard wireless chip uses these pins.

## Build and Flash

Install `arm-none-eabi-gcc`, `gcc` (with ASan and UBSan), and `python3`.

```bash
make                    # run host tests, then build both UF2s
make test               # run host tests only
make TARGET=rp2040      # build Pico W UF2
make TARGET=rp2350      # build Pico 2 UF2
make size               # show Flash and RAM usage
make clean
```

Hold `BOOTSEL`, connect the board over USB, and run:

```bash
make flash                  # auto-detect board and copy UF2
make flash MOUNT=/mnt/pico  # specify mount path manually
```

## Telemetry

Run `live_plot.py` to view live data. It opens a `matplotlib` plot if available, or a terminal view otherwise.

```bash
python3 tools/live_plot.py                  # auto-detect serial port
python3 tools/live_plot.py /dev/ttyACM0     # specify port
```

Sample 50 Hz output:

```text
# boot rp2040
# bmp280 status=0 id=0x58
# adxl345 status=0 id=0xE5
# t_us,ax_mg,ay_mg,az_mg,peak_az_mg,press_pa,temp_c100,alt_cm,flags
1280000,8,-12,1000,1012,91245,2640,0,7
```

## Directory Layout

- `arch/` - boot code, clock setup, linker scripts, and 400 Hz main loop
- `hal/` - hardware interface (`hal.h`), RP2040/RP2350 drivers, and PC simulator
- `drivers/` - `bmp280` and `adxl345` sensor drivers
- `core/` - sensor polling, altitude calculation, ring buffer, and CSV output
- `tests/` - host unit and loop tests
- `tools/` - UF2 builder (`make_uf2.py`) and serial viewer (`live_plot.py`)

## Documentation

- [docs/architecture.md](docs/architecture.md) - boot sequence, clocks, memory, and loop timing
- [docs/hardware-and-drivers.md](docs/hardware-and-drivers.md) - pinout, registers, and sensor drivers
- [docs/telemetry-and-tools.md](docs/telemetry-and-tools.md) - CSV columns, status flags, and Python tools
- [docs/testing-and-api.md](docs/testing-and-api.md) - C API, simulator tests, and troubleshooting
