#!/usr/bin/env python3
"""Zero-dependency ground CLI for the onboard 7Semi W25Qxx NOR flash flight logger.

  python3 tools/flash_tool.py info                       # query flash JEDEC ID & used pages
  python3 tools/flash_tool.py dump flight.csv            # download stored pages to CSV
  python3 tools/flash_tool.py erase                      # erase used 4 KB flash sectors
  python3 tools/flash_tool.py --port /dev/ttyACM0 info   # explicit serial port
"""
import argparse
import fcntl
import glob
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

CSV_HEADER = (
    "t_us,ax_mg,ay_mg,az_mg,peak_az_mg,gx_dps10,gy_dps10,gz_dps10,"
    "lis_az_mg,adxl_az_mg,mx_mg,my_mg,mz_mg,press_pa,temp_c100,alt_cm,flash_pg,flags"
)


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


def iter_lines(fd: int, deadline_s: float):
    buf = bytearray()
    while time.monotonic() < deadline_s:
        rem = max(0.01, min(0.1, deadline_s - time.monotonic()))
        r, _, _ = select.select([fd], [], [], rem)
        if not r:
            continue
        try:
            chunk = os.read(fd, 4096)
        except BlockingIOError:
            continue
        if not chunk:
            continue
        buf.extend(chunk)
        while b"\n" in buf:
            idx = buf.index(b"\n")
            line = bytes(buf[:idx]).decode("ascii", errors="replace").strip()
            del buf[:idx + 1]
            if line:
                yield line


def send_cmd(fd: int, cmd: str) -> None:
    os.write(fd, (cmd + "\r\n").encode("ascii"))


def cmd_info(fd: int, timeout: float) -> int:
    send_cmd(fd, "#INFO")
    for line in iter_lines(fd, time.monotonic() + timeout):
        if line.startswith("# flash"):
            print(line)
            return 0
    print("Timed out waiting for # flash response", file=sys.stderr)
    return 1


def cmd_dump(fd: int, out_path: str, timeout: float) -> int:
    send_cmd(fd, "#DUMP")
    records = []
    started = False
    end_line = None
    deadline = time.monotonic() + timeout
    for line in iter_lines(fd, deadline):
        if line.startswith("# dump_begin"):
            started = True
            print(line)
        elif line.startswith("#D,"):
            records.append(line[3:])
            deadline = time.monotonic() + timeout
        elif line.startswith("# dump_end"):
            end_line = line
            print(line)
            break
    if not started or end_line is None:
        print("Dump did not complete cleanly", file=sys.stderr)
        return 1
    with open(out_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(CSV_HEADER + "\n")
        for row in records:
            f.write(row + "\n")
    print(f"Wrote {len(records)} records -> {out_path}")
    return 0


def cmd_erase(fd: int, timeout: float) -> int:
    send_cmd(fd, "#ERASE")
    deadline = time.monotonic() + timeout
    for line in iter_lines(fd, deadline):
        if line.startswith("# erase_begin"):
            print(line)
        elif line.startswith("# erase_done"):
            print(line)
            return 0
    print("Timed out waiting for # erase_done", file=sys.stderr)
    return 1


def main() -> int:
    ap = argparse.ArgumentParser(description="7Semi W25Qxx onboard NOR flash utility")
    ap.add_argument("--port", default=None, help="Serial port (default: auto-detect /dev/ttyACM* or /dev/ttyUSB*)")
    ap.add_argument("--baud", type=int, default=115200, help="UART baud rate (default: 115200)")
    ap.add_argument("--timeout", type=float, default=10.0, help="Response timeout in seconds")
    sub = ap.add_subparsers(dest="action", required=True)
    sub.add_parser("info", help="Print flash JEDEC ID, capacity, and used pages")
    p_dump = sub.add_parser("dump", help="Download logged flight pages to a CSV file")
    p_dump.add_argument("output", nargs="?", default="flight_log.csv", help="Output CSV path")
    sub.add_parser("erase", help="Erase used 4 KB flash sectors (pad only)")
    args = ap.parse_args()

    port = args.port or find_port()
    try:
        fd = open_serial(port, args.baud)
    except OSError as exc:
        print(f"Cannot open {port}: {exc}", file=sys.stderr)
        bootsel = [lbl for lbl in ("RP2350", "RPI-RP2") if os.path.exists(f"/dev/disk/by-label/{lbl}")]
        if bootsel:
            print(f"Board is currently in BOOTSEL mode ({bootsel[0]}) — run 'make flash' first!", file=sys.stderr)
        return 1

    try:
        time.sleep(0.05)  # allow USB CDC DTR banner settle
        if args.action == "info":
            return cmd_info(fd, args.timeout)
        if args.action == "dump":
            return cmd_dump(fd, args.output, max(args.timeout, 30.0))
        return cmd_erase(fd, max(args.timeout, 60.0))
    finally:
        os.close(fd)


if __name__ == "__main__":
    sys.exit(main())
