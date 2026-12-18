#!/usr/bin/env python3
"""Live viewer/plotter for the 6-device avionics USB CDC (/dev/ttyACM0) or UART CSV stream.

  python3 tools/live_plot.py                  # auto-detects /dev/ttyACM0 or /dev/ttyUSB0
  python3 tools/live_plot.py /dev/ttyACM0     # explicit port

Uses POSIX termios directly (no pyserial required on Linux).
Uses matplotlib GUI if installed; otherwise runs a zero-dependency curses dashboard.
"""
import collections
import fcntl
import glob
import os
import select
import struct
import sys
import termios
import tty

HISTORY = 400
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

# CSV columns (18):
# 0:t_us, 1:ax_mg, 2:ay_mg, 3:az_mg, 4:peak_az_mg,
# 5:gx_dps10, 6:gy_dps10, 7:gz_dps10, 8:lis_az_mg, 9:adxl_az_mg,
# 10:mx_mg, 11:my_mg, 12:mz_mg, 13:press_pa, 14:temp_c100,
# 15:alt_cm, 16:flash_pg, 17:flags
CSV_COLS = 18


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


class LineReader:
    def __init__(self, fd: int):
        self.fd = fd
        self.buf = bytearray()

    def poll_lines(self, timeout: float = 0.05):
        lines = []
        r, _, _ = select.select([self.fd], [], [], timeout)
        if r:
            try:
                chunk = os.read(self.fd, 4096)
                if chunk:
                    self.buf.extend(chunk)
            except BlockingIOError:
                pass
        while b"\n" in self.buf:
            idx = self.buf.index(b"\n")
            raw = bytes(self.buf[:idx]).decode("ascii", errors="replace").strip()
            del self.buf[:idx + 1]
            if raw:
                lines.append(raw)
        return lines


def parse_csv(line: str):
    parts = line.split(",")
    if len(parts) != CSV_COLS:
        return None
    try:
        return [int(x) for x in parts]
    except ValueError:
        return None


def fmt_flags(f: int) -> str:
    names = [
        (0x001, "BARO"),
        (0x002, "MPU"),
        (0x004, "LIS"),
        (0x008, "ADXL"),
        (0x010, "MAG"),
        (0x020, "FLASH"),
        (0x040, "P0_LOCK"),
        (0x080, "IMU_SAT"),
        (0x100, "Z_MISMATCH"),
        (0x200, "FLASH_FULL"),
        (0x400, "UART_DROP"),
        (0x800, "OVERRUN"),
    ]
    active = [name for bit, name in names if (f & bit)]
    return " ".join(active) if active else "NONE"


def bar(val: int, lo: int, hi: int, width: int = 30) -> str:
    if hi <= lo:
        return ""
    clamped = max(lo, min(hi, val))
    zero_pos = int((0 - lo) / (hi - lo) * (width - 1))
    val_pos = int((clamped - lo) / (hi - lo) * (width - 1))
    chars = [" "] * width
    if 0 <= zero_pos < width:
        chars[zero_pos] = "|"
    a, b = sorted((zero_pos, val_pos))
    for i in range(max(0, a), min(width, b + 1)):
        chars[i] = "#"
    if 0 <= zero_pos < width:
        chars[zero_pos] = "|"
    return "[" + "".join(chars) + "]"


def run_matplotlib(fd: int, port: str) -> int:
    import matplotlib.pyplot as plt

    reader = LineReader(fd)
    series = {k: collections.deque(maxlen=HISTORY) for k in (
        "t", "ax", "ay", "az", "pk", "lis_z", "adxl_z", "gx", "gy", "gz", "alt"
    )}

    plt.ion()
    fig, (a1, a2, a3) = plt.subplots(3, 1, sharex=True)
    fig.canvas.manager.set_window_title(f"Rocket Avionics Live ({port})")
    lines = {
        "ax": a1.plot([], [], label="ax")[0],
        "ay": a1.plot([], [], label="ay")[0],
        "az": a1.plot([], [], label="az")[0],
        "pk": a1.plot([], [], label="peak az", linestyle=":")[0],
        "lis_z": a1.plot([], [], label="lis az", linestyle="--")[0],
        "adxl_z": a1.plot([], [], label="adxl az", linestyle="-.")[0],
        "gx": a2.plot([], [], label="gx")[0],
        "gy": a2.plot([], [], label="gy")[0],
        "gz": a2.plot([], [], label="gz")[0],
        "alt": a3.plot([], [], label="rel alt (cm)")[0],
    }
    a1.set_ylabel("mg")
    a2.set_ylabel("deg/s")
    a3.set_ylabel("cm")
    a3.set_xlabel("t (s)")
    for ax in (a1, a2, a3):
        ax.legend(loc="upper left", ncol=3, fontsize="small")

    count = 0
    while plt.fignum_exists(fig.number):
        got = False
        for raw in reader.poll_lines(0.02):
            if raw.startswith("#"):
                print(raw)
                continue
            v = parse_csv(raw)
            if v is None:
                continue
            series["t"].append(v[0] / 1e6)
            series["ax"].append(v[1]); series["ay"].append(v[2]); series["az"].append(v[3])
            series["pk"].append(v[4]); series["lis_z"].append(v[8]); series["adxl_z"].append(v[9])
            series["gx"].append(v[5] / 10.0); series["gy"].append(v[6] / 10.0); series["gz"].append(v[7] / 10.0)
            series["alt"].append(v[15])
            count += 1
            got = True
        if got and count % 3 == 0:
            t = series["t"]
            for key, line in lines.items():
                line.set_data(t, series[key])
            for ax in (a1, a2, a3):
                ax.relim()
                ax.autoscale_view()
        plt.pause(0.005)
    return 0


def run_curses(fd: int, port: str) -> int:
    import curses

    reader = LineReader(fd)
    notes = collections.deque(maxlen=8)
    last = None
    frames = 0

    def loop(stdscr):
        nonlocal last, frames
        curses.curs_set(0)
        stdscr.nodelay(True)
        while True:
            ch = stdscr.getch()
            if ch in (ord("q"), ord("Q"), 27):
                break
            for raw in reader.poll_lines(0.03):
                if raw.startswith("#"):
                    notes.append(raw)
                else:
                    v = parse_csv(raw)
                    if v is not None:
                        last = v
                        frames += 1

            stdscr.erase()
            max_y, max_x = stdscr.getmaxyx()

            def put(y: int, text: str):
                if 0 <= y < max_y:
                    stdscr.addnstr(y, 0, text, max(0, max_x - 1))

            put(0, f"Rocket Avionics Telemetry | {port} | Frames: {frames} (q to quit)")
            put(1, "-" * min(78, max_x - 1))
            if last is None:
                put(3, "Waiting for 18-column CSV frames...")
            else:
                put(2, f"Time     : {last[0] / 1e6:10.3f} s    Flash pages: {last[16]}")
                put(3, f"Accel X  : {last[1]:6d} mg  {bar(last[1], -2000, 2000)}")
                put(4, f"Accel Y  : {last[2]:6d} mg  {bar(last[2], -2000, 2000)}")
                put(5, f"Accel Z  : {last[3]:6d} mg  {bar(last[3], -2000, 2000)}")
                put(6, f"Peak Z   : {last[4]:6d} mg  {bar(last[4], -4000, 4000)}")
                put(7, f"Redund Z : LIS3DH {last[8]:6d} mg   |   ADXL345 {last[9]:6d} mg")
                put(8, f"Gyro     : X {last[5]/10.0:7.1f}  Y {last[6]/10.0:7.1f}  Z {last[7]/10.0:7.1f} deg/s")
                put(9, f"Mag      : X {last[10]:6d}   Y {last[11]:6d}   Z {last[12]:6d} mG")
                put(10, f"Baro     : {last[13]:6d} Pa ({last[13]/100.0:.2f} hPa)  Temp: {last[14]/100.0:.2f} C")
                put(11, f"Rel Alt  : {last[15]:6d} cm  {bar(last[15], -500, 500)}")
                put(12, f"Flags    : 0x{last[17]:03X} [{fmt_flags(last[17])}]")

            put(14, "Diagnostics:")
            for idx, msg in enumerate(notes):
                put(15 + idx, "  " + msg)
            stdscr.refresh()

    curses.wrapper(loop)
    return 0


def main() -> int:
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
    try:
        fd = open_serial(port, baud)
    except OSError as exc:
        print(f"Cannot open {port}: {exc}", file=sys.stderr)
        bootsel = [lbl for lbl in ("RP2350", "RPI-RP2") if os.path.exists(f"/dev/disk/by-label/{lbl}")]
        if bootsel:
            print(f"Board is currently in BOOTSEL mode ({bootsel[0]}) — run 'make flash' first!", file=sys.stderr)
        else:
            print("Check: ls -l /dev/ttyACM* /dev/ttyUSB*", file=sys.stderr)
        return 1

    try:
        try:
            import matplotlib  # noqa: F401
            return run_matplotlib(fd, port)
        except ImportError:
            return run_curses(fd, port)
    finally:
        os.close(fd)


if __name__ == "__main__":
    sys.exit(main())
