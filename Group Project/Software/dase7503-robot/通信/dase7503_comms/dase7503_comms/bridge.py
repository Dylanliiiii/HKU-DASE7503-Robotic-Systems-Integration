"""Linux-only USB serial link to the ESP32 chassis (standard library only)."""

import fcntl
import glob
import os
import select
import termios
import time
import tty

IDENTITY = "DASE7503-PI-KEYS-4 READY"

MAX_TRANSLATION_MM_S = 250
MAX_YAW_MRAD_S = 700


def valid_velocity(x, y, yaw):
    """v4 limits: |v| <= 250 mm/s with a circular 2D bound, |yaw| <= 700 mrad/s."""
    return (abs(x) <= MAX_TRANSLATION_MM_S and abs(y) <= MAX_TRANSLATION_MM_S and
            x * x + y * y <= MAX_TRANSLATION_MM_S * MAX_TRANSLATION_MM_S and
            abs(yaw) <= MAX_YAW_MRAD_S)


def find_port():
    ports = {os.path.realpath(p) for p in glob.glob("/dev/serial/by-id/*")
             if "cp210" in p.lower() or "silicon_labs" in p.lower()}
    if not ports:
        ports = set(glob.glob("/dev/ttyUSB*"))
    if len(ports) != 1:
        raise RuntimeError(
            f"Expected one ESP32 USB UART; found {sorted(ports)}. Use --port if needed."
        )
    return ports.pop()


class Board:
    def __init__(self, path, expected=(IDENTITY,)):
        self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK | os.O_NOCTTY)
        self.buffer = bytearray()
        self.identified = False
        exclusive = False
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.ioctl(self.fd, termios.TIOCEXCL)
            exclusive = True
            tty.setraw(self.fd)
            attr = termios.tcgetattr(self.fd)
            attr[2] = (attr[2] | termios.CLOCAL | termios.CREAD) & ~(termios.CRTSCTS | termios.HUPCL)
            attr[4] = attr[5] = termios.B115200
            termios.tcsetattr(self.fd, termios.TCSANOW, attr)
            termios.tcflush(self.fd, termios.TCIFLUSH)
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                self.send("ID")
                reply = next((row for row in self.lines(0.2) if row in expected), None)
                if reply:
                    self.identity = reply
                    self.identified = True
                    self.send("STOP")
                    break
            if not self.identified:
                raise RuntimeError("USB UART opened but the keyboard firmware did not identify itself.")
        except BaseException:
            if exclusive:
                self.close()
            else:
                os.close(self.fd)
            raise

    def send(self, line):
        packet = (line + "\n").encode("ascii")
        if os.write(self.fd, packet) != len(packet):
            raise OSError("Incomplete serial write")

    def lines(self, timeout=0):
        if not select.select([self.fd], [], [], timeout)[0]:
            return []
        data = os.read(self.fd, 8192)
        if not data:
            raise OSError("ESP32 USB disconnected")
        self.buffer.extend(data)
        if len(self.buffer) > 16384:
            raise OSError("Unexpected ESP32 serial stream")
        parts = self.buffer.split(b"\n")
        self.buffer = bytearray(parts.pop())
        return [p.decode("ascii", "replace").strip() for p in parts]

    def close(self):
        try:
            if self.identified:
                self.send("STOP")
                termios.tcdrain(self.fd)
        finally:
            try:
                fcntl.ioctl(self.fd, termios.TIOCNXCL)
            finally:
                os.close(self.fd)
