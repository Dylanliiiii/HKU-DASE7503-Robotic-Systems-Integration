#!/usr/bin/env python3
"""Raspberry Pi side of the private SSH keyboard link. Linux standard library only."""
import argparse
from collections import deque
import fcntl
import glob
import math
import os
import select
import signal
import socket
import sys
import termios
import time
import tty

IDENTITIES = ("DASE7503-PI-KEYS-4 READY", "DASE7503-PI-KEYS-5 READY")
# Legacy v4 identity: update_firmware.py still uses it for its v4 image check.
IDENTITY = IDENTITIES[0]
LIFT_ACTIONS = ("INIT", "UP", "DOWN", "RESET", "STOP")
LIFT_SETTLE_S = .9
LIFT_KEEP_S = .25
POLL_PERIOD = 0.05
INPUT_LEASE = 0.22
MAX_TRANSLATION_MM_S = 550
MAX_YAW_MRAD_S = 1700


def valid_velocity(x, y, r):
    return (abs(x) <= MAX_TRANSLATION_MM_S and abs(y) <= MAX_TRANSLATION_MM_S
            and x*x+y*y <= MAX_TRANSLATION_MM_S**2 and abs(r) <= MAX_YAW_MRAD_S)


def find_port():
    ports = {os.path.realpath(p) for p in glob.glob("/dev/serial/by-id/*")
             if "cp210" in p.lower() or "silicon_labs" in p.lower()}
    if not ports:
        ports = set(glob.glob("/dev/ttyUSB*"))
    if len(ports) != 1:
        raise RuntimeError(f"Expected one ESP32 USB UART; found {sorted(ports)}. Use --port if needed.")
    return ports.pop()


class Board:
    def __init__(self, path, expected=IDENTITIES):
        if isinstance(expected, str):
            expected = (expected,)
        self.fd = os.open(path, os.O_RDWR | os.O_NONBLOCK | os.O_NOCTTY)
        self.buffer = bytearray()
        self.identified = False
        self.identity = ""
        self.version = 0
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
                    self.version = 5 if "KEYS-5" in reply else 4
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


class LiftRelay:
    """Turn id-less lift keys into v5 board requests and keep them alive.

    The board only accepts ``LIFT <ACTION> <id>`` with a strictly increasing id,
    refuses to start until the chassis has been still for 500 ms, and times a
    running lift out within 750 ms without ``LIFT KEEP <id>``. This relay keeps
    all three rules in one place so the GUI stays a dumb key sender.
    """

    def __init__(self, board):
        self.board = board
        self.phase = "unknown"
        self.estimate = "unknown"
        self.active_id = 0
        self.next_id = int(time.time())
        self.last_keep = 0.
        self.pending = None
        self.last_action = None
        self.last_request_id = 0
        self.last_sent_at = 0.
        self.retried = False

    def observe(self, row):
        if row.startswith("LIFT STATE "):
            try:
                fields = dict(p.split("=", 1) for p in row.split()[1:] if "=" in p)
            except ValueError:
                return True
            self.phase = fields.get("phase", "unknown")
            self.estimate = fields.get("estimate", "unknown")
            try:
                request_id = int(fields.get("id", "0"))
            except ValueError:
                request_id = 0
            self.active_id = request_id if self.phase == "moving" else 0
            return True
        if row.startswith("LIFT REFUSED "):
            try:
                fields = dict(p.split("=", 1) for p in row.split()[1:] if "=" in p)
                request_id = int(fields.get("id", "0"))
            except ValueError:
                request_id = 0
            # A lift requested right after stopping can arrive before the board's
            # 500 ms settle window has elapsed. Retry that one refusal once.
            if (self.last_action is not None and request_id == self.last_request_id
                    and fields.get("reason") == "chassis_not_settled" and not self.retried):
                self.retried = True
                self.pending = (time.monotonic() + .5, self.last_action)
                return False
            return True
        return False

    def busy(self, now=None):
        """True from the lift request until the board is known to be idle again."""
        now = time.monotonic() if now is None else now
        return (self.pending is not None or self.phase == "moving"
                or now - self.last_sent_at < .5)

    def request(self, action):
        if action not in LIFT_ACTIONS:
            return False
        if action == "STOP":
            self.pending = None
            self.board.send("LIFT STOP")
            return True
        # Stop the wheels first, then let the board's 500 ms settle check pass.
        self.board.send("STOP")
        self.last_action = action
        self.retried = False
        self.pending = (time.monotonic() + LIFT_SETTLE_S, action)
        return True

    def tick(self, now):
        if self.pending is not None and now >= self.pending[0]:
            action = self.pending[1]
            self.pending = None
            self.next_id = max(self.next_id + 1, int(time.time()))
            self.last_request_id = self.next_id
            self.last_sent_at = now
            self.board.send(f"LIFT {action} {self.next_id}")
        if self.active_id and now - self.last_keep >= LIFT_KEEP_S:
            self.board.send(f"LIFT KEEP {self.active_id}")
            self.last_keep = now


def is_idle_state(row):
    """True for an accepted, standing-still STATE row from either v4 or v5."""
    if not row.startswith("STATE "):
        return False
    try:
        fields = dict(item.split("=", 1) for item in row.split()[1:] if "=" in item)
        return (fields["active"] == "0" and fields["fault"] == "0"
                and not any(int(v) for v in fields["t"].split(","))
                and all(abs(float(v)) <= 2 for v in fields["speed"].split(",")))
    except (KeyError, ValueError):
        return False


def check(board):
    print(board.identity, flush=True)
    # Expected forward wheel speeds in the slide's order: FL, FR, RL, RR.
    probes = {(250,0,0):(250,250,250,250), (-250,0,0):(-250,-250,-250,-250),
              (0,250,0):(-250,250,250,-250), (0,-250,0):(250,-250,-250,250),
              (0,0,700):(-115.5,115.5,-115.5,115.5), (0,0,-700):(115.5,-115.5,115.5,-115.5),
              (250,0,700):(134.5,365.5,134.5,365.5), (250,0,-700):(365.5,134.5,365.5,134.5),
              (176,176,0):(0,352,352,0), (176,-176,0):(352,0,0,352),
              (120,120,700):(-115.5,355.5,124.5,115.5)}
    if board.version >= 5:
        # Current v5 keeps the navigation wheel limit at 1000 mm/s.
        probes.update({(550,0,0):(550,550,550,550),
                       (388,388,0):(0,776,776,0),
                       (0,0,1700):(-280.5,280.5,-280.5,280.5),
                       (550,0,1700):(269.5,830.5,269.5,830.5)})
    for values, expected in probes.items():
        command = "PLAN %d %d %d" % values
        board.send(command)
        deadline = time.monotonic() + 1
        matched = False
        while not matched and time.monotonic() < deadline:
            for line in board.lines(0.12):
                if not line.startswith(command + " -> "):
                    continue
                wheels = tuple(map(float, line.split(" -> ")[1].split()))
                if len(wheels) != 4 or not all(math.isclose(wheels[port], want, abs_tol=0.11)
                                               for port,want in zip((0,2,1,3),expected)):
                    raise RuntimeError("Unexpected wheel mapping: " + line)
                print(line, flush=True)
                matched = True
        if not matched:
            raise RuntimeError("No reply to " + command)
    board.send("STATUS")
    end = time.monotonic() + 1
    idle = lift_idle = False
    while time.monotonic() < end:
        for line in board.lines(.12):
            if is_idle_state(line):
                idle = True
            elif line.startswith("LIFT STATE "):
                fields = dict(p.split("=", 1) for p in line.split()[1:] if "=" in p)
                lift_idle = fields.get("phase") in ("idle", "complete") and fields.get("fault") == "0"
        if idle and (board.version < 5 or lift_idle):
            print("CHECK PASS cardinal, diagonal, yaw and combined commands in physical wheel order; "
                  "lift idle.", flush=True)
            return
    raise RuntimeError("Idle state was not confirmed")


def serve(board):
    print("READY " + board.identity, flush=True)
    lift = LiftRelay(board) if board.version >= 5 else None
    display = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    display.setblocking(False)
    fd = sys.stdin.fileno()
    os.set_blocking(fd, False)
    pending = deque(maxlen=8)
    sequence = last_accepted = 0
    last_input = next_poll = 0.0
    moving = False
    buffer = bytearray()
    while True:
        now = time.monotonic()
        if lift is not None:
            lift.tick(now)
        if moving and now-last_input > INPUT_LEASE:
            board.send("V 0 0 0" if lift is not None and lift.busy(now) else "STOP")
            moving = False
        if now >= next_poll:
            sequence += 1
            pending.append((sequence, now))
            print(f"P {sequence}", flush=True)
            next_poll = now + POLL_PERIOD
        readable = select.select([fd, board.fd], [], [], max(0, next_poll-time.monotonic()))[0]
        if board.fd in readable:
            for row in board.lines():
                if lift is not None and lift.observe(row):
                    print(row, flush=True)
                elif row.startswith(("STATE ", "FAULT ")):
                    print(row, flush=True)
        if fd not in readable:
            continue
        data = os.read(fd, 8192)
        if not data:
            return
        buffer.extend(data)
        if len(buffer)>16384:
            raise ValueError("Unexpected input length")
        rows=buffer.split(b"\n")
        buffer=bytearray(rows.pop())
        for row in rows:
            words=row.split()
            if words[:1] == [b"K"] and len(row) > 2:
                try:
                    display.sendto(row[2:].strip(), ("127.0.0.1", 17504))
                except OSError:
                    pass
                continue
            if words == [b"STOP"]:
                board.send("STOP")
                pending.clear()
                moving=False
                continue
            if (lift is not None and len(words)==2 and words[0]==b"LIFT"
                    and words[1].decode("ascii", "replace") in LIFT_ACTIONS):
                if lift.request(words[1].decode("ascii", "replace")):
                    pending.clear()
                    moving=False
                continue
            if len(words)!=5 or words[0]!=b"V":
                continue
            try:
                ticket,x,y,r=map(int,words[1:])
            except ValueError:
                continue
            now=time.monotonic()
            timely = any(n==ticket and now-t<=INPUT_LEASE for n,t in pending)
            if not timely or ticket<=last_accepted or not valid_velocity(x, y, r):
                continue
            last_accepted=ticket
            last_input=now
            moving=bool(x or y or r)
            if lift is not None and lift.busy(now):
                # A global STOP aborts an active lift (error=global_stop). While a
                # lift is requested/running, stop wheels with V 0 0 0 and drop
                # nonzero drive commands; only LIFT STOP may cancel the lift.
                if not moving:
                    board.send("V 0 0 0")
                continue
            board.send(f"V {x} {y} {r}" if moving else "STOP")


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--port")
    parser.add_argument("--check", action="store_true")
    args=parser.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    signal.signal(signal.SIGHUP, lambda *_: sys.exit(0))
    path=args.port or find_port()
    board=Board(path)
    try:
        if args.check: check(board)
        else: serve(board)
    finally:
        board.close()


if __name__ == "__main__":
    try: main()
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"ERROR {exc}", file=sys.stderr, flush=True)
        sys.exit(1)
