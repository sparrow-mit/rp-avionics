#!/usr/bin/env python3
"""Live viewer/plotter for the avionics USB CDC (/dev/ttyACM0) or UART CSV stream.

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
    if len(parts) != 9:
        return None
    try:
        return [int(x) for x in parts]
    except ValueError:
        return None


def fmt_flags(f: int) -> str:
    names = [
        (0x01, "BARO_OK"),
        (0x02, "IMU_OK"),
        (0x04, "P0_LOCK"),
        (0x08, "IMU_SAT"),
        (0x10, "BARO_ERR"),
        (0x20, "IMU_ERR"),
        (0x40, "UART_DROP"),
        (0x80, "OVERRUN"),
    ]
    active = [name for bit, name in names if (f & bit)]
    return " ".join(active) if active else "NONE"


def bar(val: int, lo: int, hi: int, width: int = 36) -> str:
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
    t = collections.deque(maxlen=HISTORY)
    ax = collections.deque(maxlen=HISTORY)
    ay = collections.deque(maxlen=HISTORY)
    az = collections.deque(maxlen=HISTORY)
    pk = collections.deque(maxlen=HISTORY)
    alt = collections.deque(maxlen=HISTORY)

    plt.ion()
    fig, (a1, a2) = plt.subplots(2, 1, sharex=True)
    fig.canvas.manager.set_window_title(f"Rocket Avionics Live ({port})")
    lines = {
        "ax": a1.plot([], [], label="ax")[0],
        "ay": a1.plot([], [], label="ay")[0],
        "az": a1.plot([], [], label="az")[0],
        "pk": a1.plot([], [], label="peak az", linestyle=":")[0],
        "alt": a2.plot([], [], label="rel alt (cm)")[0],
    }
    a1.set_ylabel("mg")
    a2.set_ylabel("cm")
    a2.set_xlabel("t (s)")
    a1.legend(loc="upper left")
    a2.legend(loc="upper left")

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
            t.append(v[0] / 1e6)
            ax.append(v[1]); ay.append(v[2]); az.append(v[3]); pk.append(v[4]); alt.append(v[7])
            count += 1
            got = True
        if got and count % 3 == 0:
            for key, series in (("ax", ax), ("ay", ay), ("az", az), ("pk", pk), ("alt", alt)):
                lines[key].set_data(t, series)
            for a in (a1, a2):
                a.relim()
                a.autoscale_view()
        plt.pause(0.005)
    return 0


def run_curses(fd: int, port: str) -> int:
    import curses

    reader = LineReader(fd)
    notes = collections.deque(maxlen=6)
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

            put(0, f"Rocket Avionics Telemetry  |  Port: {port}  |  Frames: {frames}  (press 'q' to quit)")
            put(1, "-" * min(78, max_x - 1))
            if last is None:
                put(3, "Waiting for CSV frames...")
            else:
                t_s = last[0] / 1e6
                put(3, f"Time      : {t_s:10.3f} s")
                put(4, f"Accel X   : {last[1]:6d} mg  {bar(last[1], -2000, 2000)}")
                put(5, f"Accel Y   : {last[2]:6d} mg  {bar(last[2], -2000, 2000)}")
                put(6, f"Accel Z   : {last[3]:6d} mg  {bar(last[3], -2000, 2000)}")
                put(7, f"Peak Z    : {last[4]:6d} mg  {bar(last[4], -4000, 4000)}")
                put(9, f"Pressure  : {last[5]:6d} Pa  ({last[5] / 100.0:.2f} hPa)")
                put(10, f"Temp      : {last[6] / 100.0:6.2f} C")
                put(11, f"Rel Alt   : {last[7]:6d} cm  {bar(last[7], -500, 500)}")
                put(13, f"Flags     : 0x{last[8]:02X}  [{fmt_flags(last[8])}]")

            put(15, "Diagnostics:")
            for idx, msg in enumerate(notes):
                put(16 + idx, "  " + msg)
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
