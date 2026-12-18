#!/usr/bin/env python3
"""Automated live hardware bench test suite for a connected Pico W (rp2040) or Pico 2 (rp2350).

  make hw-test                                     # test all 6 devices over auto-detected port
  make hw-test ONLY="mmc flash"                    # test a subset while wiring the breadboard
  python3 tools/hw_test.py --port /dev/ttyACM0     # explicit serial port
  python3 tools/hw_test.py --flash-erase-test      # also run destructive #ERASE + relog test

Zero external Python dependencies (uses POSIX termios directly on Linux).
"""
import argparse
import fcntl
import glob
import math
import os
import select
import struct
import sys
import termios
import time
import tty

TIOCMBIS = 0x5416
TIOCM_DTR = 0x002
TIOCM_RTS = 0x004

BAUD_MAP = {
    9600: termios.B9600,
    19200: termios.B19200,
    38400: termios.B38400,
    57600: termios.B57600,
    115200: termios.B115200,
    230400: termios.B230400,
}

ALL_DEVICES = ("bmp", "mpu", "lis", "adxl", "mmc", "flash")

PIN_HINTS = {
    "bmp":   "Check SPI0: GP2=SCL, GP3=SDA, GP4=SDO, GP5=CSB, 3V3(Pin36), GND (6-pin SPI breakout)",
    "mpu":   "Check SPI0: GP2=SCL, GP3=SDA, GP4=AD0/SDO, GP6=NCS, FSYNC=GND, 3V3, GND",
    "lis":   "Check SPI0: GP2=SCL, GP3=SDA, GP4=SDO, GP7=CS, 3V3->VIN (leave 3Vo open), GND",
    "adxl":  "Check SPI0 (GP8=CS + OR gate) OR I2C0@0x53 (GP16=SDA, GP17=SCL, CS->3V3, SDO->GND)",
    "mmc":   "Check I2C0: GP16=SDA, GP17=SCL, 3V3(Pin36)->VIN (leave 3V3/3Vo open!), GND",
    "flash": "Check SPI1 (6-pin 7Semi): GP10=CLK, GP11=MOSI, GP12=MISO, GP13=CS, VCC=3V3, GND",
}

STATUS_NAMES = {
    0: "HAL_OK",
    1: "HAL_ERR_TIMEOUT",
    2: "HAL_ERR_PARAM",
    3: "HAL_ERR_BUS",
    4: "HAL_ERR_DEVICE",
    5: "HAL_ERR_NOT_READY",
}


def find_port() -> str:
    for pattern in ("/dev/ttyACM*", "/dev/ttyUSB*"):
        matches = sorted(glob.glob(pattern))
        if matches:
            return matches[0]
    return "/dev/ttyACM0"


def open_serial(port: str, baud: int) -> int:
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    speed = BAUD_MAP.get(baud, termios.B115200)
    attrs[4] = speed
    attrs[5] = speed
    attrs[2] |= termios.CLOCAL | termios.CREAD
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    try:
        fcntl.ioctl(fd, TIOCMBIS, struct.pack("I", TIOCM_DTR | TIOCM_RTS))
    except OSError:
        pass
    return fd


class SerialLineStream:
    def __init__(self, fd: int):
        self.fd = fd
        self.buf = bytearray()

    def send(self, cmd: str) -> None:
        os.write(self.fd, (cmd + "\r\n").encode("ascii"))

    def drain(self, duration_s: float = 0.08) -> None:
        end = time.monotonic() + duration_s
        while time.monotonic() < end:
            r, _, _ = select.select([self.fd], [], [], 0.02)
            if not r:
                continue
            try:
                os.read(self.fd, 4096)
            except BlockingIOError:
                pass
        self.buf.clear()

    def read_lines(self, timeout_s: float):
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            rem = max(0.01, min(0.05, end - time.monotonic()))
            r, _, _ = select.select([self.fd], [], [], rem)
            if not r:
                continue
            try:
                chunk = os.read(self.fd, 4096)
            except BlockingIOError:
                continue
            if not chunk:
                continue
            self.buf.extend(chunk)
            while b"\n" in self.buf:
                idx = self.buf.index(b"\n")
                line = bytes(self.buf[:idx]).decode("ascii", errors="replace").strip()
                del self.buf[:idx + 1]
                if line:
                    yield line


def parse_kv(line: str):
    out = {}
    for tok in line.split():
        if "=" in tok:
            k, v = tok.split("=", 1)
            out[k] = v
    return out


def parse_csv(line: str):
    parts = line.split(",")
    if len(parts) != 18:
        return None
    try:
        return [int(x) for x in parts]
    except ValueError:
        return None


def norm3(x: float, y: float, z: float) -> float:
    return math.sqrt(x * x + y * y + z * z)


def run_selftest_cmd(stream: SerialLineStream, timeout_s: float = 3.0):
    stream.send("#SELFTEST")
    res = {"target": "unknown", "devices": {}, "done": False}
    for line in stream.read_lines(timeout_s):
        if line.startswith("# selftest_begin"):
            kv = parse_kv(line)
            res["target"] = kv.get("target", "unknown")
        elif line.startswith("# st_"):
            tag = line.split()[1][3:]  # st_bmp -> bmp
            res["devices"][tag] = parse_kv(line)
        elif line.startswith("# selftest_end"):
            res["done"] = True
            break
    return res


def run_dump_crc_check(stream: SerialLineStream, timeout_s: float = 15.0):
    stream.send("#DUMP")
    records = None
    bad_crc = None
    for line in stream.read_lines(timeout_s):
        if line.startswith("# dump_end"):
            kv = parse_kv(line)
            records = int(kv.get("records", "0"))
            bad_crc = int(kv.get("bad_crc", "1"))
            break
    return records, bad_crc


def run_erase_cmd(stream: SerialLineStream, timeout_s: float = 30.0):
    stream.send("#ERASE")
    for line in stream.read_lines(timeout_s):
        if line.startswith("# erase_done"):
            return True, parse_kv(line).get("sectors", "?")
    return False, "0"


def main() -> int:
    ap = argparse.ArgumentParser(description="Live hardware bench test for RP Avionics")
    ap.add_argument("--port", default=None, help="Serial device (default: auto-detect /dev/ttyACM* or /dev/ttyUSB*)")
    ap.add_argument("--baud", type=int, default=115200, help="UART baud rate (default: 115200)")
    ap.add_argument("--duration", type=float, default=2.0, help="Seconds of live 50 Hz CSV to capture (default: 2.0)")
    ap.add_argument("--only", nargs="+", choices=ALL_DEVICES, default=None,
                    help="Require only these devices (others shown as SKIP if offline)")
    ap.add_argument("--flash-erase-test", action="store_true",
                    help="Also run destructive #ERASE + relog verification on 7Semi NOR flash")
    args = ap.parse_args()

    required = set(args.only) if args.only else set(ALL_DEVICES)
    port = args.port or find_port()

    try:
        fd = open_serial(port, args.baud)
    except OSError as exc:
        print(f"[FAIL] Cannot open {port}: {exc}", file=sys.stderr)
        bootsel = [lbl for lbl in ("RP2350", "RPI-RP2") if os.path.exists(f"/dev/disk/by-label/{lbl}")]
        if bootsel:
            print(f"       Board is currently in BOOTSEL mode ({bootsel[0]}) — run 'make flash' first!", file=sys.stderr)
        else:
            print("       Check USB cable, BOOTSEL mode, or permissions (dialout/uucp group).", file=sys.stderr)
        return 1

    stream = SerialLineStream(fd)
    failures = 0

    def report(status: str, name: str, detail: str, hint: str = ""):
        nonlocal failures
        print(f"[{status:4s}] {name:<10s} {detail}")
        if hint:
            print(f"       -> {hint}")
        if status == "FAIL":
            failures += 1

    try:
        print(f"Connecting to {port} ({args.baud} baud)...")
        stream.drain(0.15)

        st = run_selftest_cmd(stream, timeout_s=3.5)
        if not st["done"]:
            report("FAIL", "firmware", "No #SELFTEST response (flash latest firmware first!)")
            return 1

        print(f"Target: {st['target']}  |  Sampling {args.duration:.1f}s of 50 Hz telemetry...\n")

        frames = []
        t0 = time.monotonic()
        for line in stream.read_lines(args.duration):
            row = parse_csv(line)
            if row is not None:
                frames.append(row)
        elapsed = max(0.001, time.monotonic() - t0)

        # 1. Loop timing & link integrity
        if len(frames) < 10:
            report("FAIL", "timing", f"Only {len(frames)} CSV frames received in {elapsed:.2f}s (expected ~{int(50*args.duration)})")
        else:
            dts = [((frames[i][0] - frames[i - 1][0]) & 0xFFFFFFFF) for i in range(1, len(frames))]
            mean_dt_ms = (sum(dts) / len(dts)) / 1000.0
            hz = 1000.0 / mean_dt_ms if mean_dt_ms > 0 else 0.0
            overruns = sum(1 for f in frames if (f[17] & 0x800))
            drops = sum(1 for f in frames if (f[17] & 0x400))
            if 42.0 <= hz <= 58.0 and overruns == 0 and drops == 0:
                report("PASS", "timing", f"{len(frames)} frames, {hz:.1f} Hz (dt={mean_dt_ms:.2f} ms), 0 overruns, 0 drops")
            else:
                report("FAIL", "timing", f"{len(frames)} frames, {hz:.1f} Hz, overruns={overruns}, drops={drops}")

        last = frames[-1] if frames else None
        devs = st["devices"]

        def check_offline(dev_key: str, d: dict) -> bool:
            code = int(d.get("status", "5"))
            if code == 0:
                return False
            st_name = STATUS_NAMES.get(code, f"status={code}")
            extra = f"id={d.get('id', d.get('jedec', '?'))}"
            if "spl06_id" in d:
                extra += f" spl06_id={d['spl06_id']}"
            label = "FAIL" if dev_key in required else "SKIP"
            hint = PIN_HINTS[dev_key] if label == "FAIL" else ""
            if dev_key == "bmp" and d.get("spl06_id", "").lower() == "0x10":
                hint = "Detected Goertek SPL06-001 clone! Replace with genuine Bosch BMP280/BME280."
            report(label, dev_key, f"OFFLINE ({st_name}, {extra})", hint)
            return True

        # 2. BMP280 / BME280
        d = devs.get("bmp", {})
        if not check_offline("bmp", d):
            press = int(d.get("press_pa", "0"))
            temp_c = int(d.get("temp_c100", "0")) / 100.0
            p0_lock = int(d.get("p0_locked", "0")) or (1 if (last and (last[17] & 0x040)) else 0)
            ok = (50000 <= press <= 115000) and (-20.0 <= temp_c <= 85.0)
            alt_cm = last[15] if last else 0
            detail = f"id={d.get('id')} P={press} Pa ({press/100.0:.2f} hPa) T={temp_c:.2f} C alt={alt_cm} cm P0={'LOCK' if p0_lock else 'WAIT'}"
            report("PASS" if ok else "FAIL", "bmp", detail, "" if ok else "Implausible pressure/temperature")

        # 3. MPU-9250 / MPU-6500
        d = devs.get("mpu", {})
        if not check_offline("mpu", d):
            ax, ay, az = int(d.get("ax", "0")), int(d.get("ay", "0")), int(d.get("az", "0"))
            gx, gy, gz = int(d.get("gx", "0")) / 10.0, int(d.get("gy", "0")) / 10.0, int(d.get("gz", "0")) / 10.0
            an = norm3(ax, ay, az)
            gn = norm3(gx, gy, gz)
            ok = (750.0 <= an <= 1250.0) and (gn <= 25.0)
            detail = f"id={d.get('id')} accel=({ax},{ay},{az}) mg |a|={an:.0f} mg gyro=({gx:.1f},{gy:.1f},{gz:.1f}) dps"
            report("PASS" if ok else "WARN", "mpu", detail, "" if ok else "Keep board stationary (~1000 mg norm, <25 dps)")

        # 4. 7Semi LIS3DH
        d = devs.get("lis", {})
        if not check_offline("lis", d):
            ax, ay, az = int(d.get("ax", "0")), int(d.get("ay", "0")), int(d.get("az", "0"))
            an = norm3(ax, ay, az)
            ok = (750.0 <= an <= 1250.0)
            detail = f"id={d.get('id')} accel=({ax},{ay},{az}) mg |a|={an:.0f} mg"
            report("PASS" if ok else "WARN", "lis", detail, "" if ok else "Keep board stationary (~1000 mg norm expected)")

        # 5. ADXL345
        d = devs.get("adxl", {})
        if not check_offline("adxl", d):
            ax, ay, az = int(d.get("ax", "0")), int(d.get("ay", "0")), int(d.get("az", "0"))
            bus = d.get("bus", "?")
            an = norm3(ax, ay, az)
            ok = (750.0 <= an <= 1250.0)
            mismatch = bool(last and (last[17] & 0x100))
            detail = f"id={d.get('id')} bus={bus} accel=({ax},{ay},{az}) mg |a|={an:.0f} mg"
            hint = ""
            if not ok:
                hint = "Keep board stationary (~1000 mg norm expected)"
            elif mismatch:
                hint = "Note: Z_MISMATCH flag set (breakouts are tilted/flipped differently on breadboard)"
            report("PASS" if ok else "WARN", "adxl", detail, hint)

        # 6. MMC56x3
        d = devs.get("mmc", {})
        if not check_offline("mmc", d):
            mx, my, mz = int(d.get("mx", "0")), int(d.get("my", "0")), int(d.get("mz", "0"))
            mn = norm3(mx, my, mz)
            ok = (100.0 <= mn <= 5000.0)
            detail = f"id={d.get('id')} mag=({mx},{my},{mz}) mG |B|={mn:.0f} mG ({mn/10.0:.1f} uT)"
            report("PASS" if ok else "WARN", "mmc", detail, "" if ok else "Field outside 100..5000 mG (magnet nearby or power issue)")

        # 7. 7Semi W25Qxx NOR Flash
        d = devs.get("flash", {})
        if not check_offline("flash", d):
            jedec = d.get("jedec", "?")
            size_kb = int(d.get("size_kb", "0"))
            total_pg = int(d.get("total_pages", "0"))
            pg_start = frames[0][16] if frames else int(d.get("used_pages", "0"))
            pg_end = frames[-1][16] if frames else pg_start
            grew = (pg_end > pg_start) or (pg_end >= total_pg and total_pg > 0)
            crc_msg = ""
            crc_ok = True
            if args.flash_erase_test:
                erased, secs = run_erase_cmd(stream)
                if not erased:
                    crc_ok = False
                    crc_msg = " erase=TIMEOUT"
                else:
                    time.sleep(0.35)
                    recs, bad = run_dump_crc_check(stream)
                    crc_ok = (bad == 0 and recs is not None and recs > 0)
                    crc_msg = f" erase={secs}sec relog_recs={recs} bad_crc={bad}"
            elif 0 < pg_end <= 64:
                recs, bad = run_dump_crc_check(stream)
                crc_ok = (bad == 0 and recs is not None and recs > 0)
                crc_msg = f" dump_recs={recs} bad_crc={bad}"
            else:
                crc_msg = " (skip full #DUMP >64 pages; use tools/flash_tool.py dump)"

            ok = (size_kb > 0) and grew and crc_ok
            detail = f"jedec={jedec} {size_kb} KB pages={pg_start}->{pg_end}/{total_pg}{crc_msg}"
            report("PASS" if ok else "FAIL", "flash", detail, "" if ok else PIN_HINTS["flash"])

        print("-" * 72)
        if failures == 0:
            print("HARDWARE BENCH TEST PASSED")
            return 0
        print(f"HARDWARE BENCH TEST FAILED ({failures} failure(s))")
        return 1
    finally:
        os.close(fd)


if __name__ == "__main__":
    sys.exit(main())
