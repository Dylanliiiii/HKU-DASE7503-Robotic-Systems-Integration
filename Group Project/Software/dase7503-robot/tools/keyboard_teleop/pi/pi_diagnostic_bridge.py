#!/usr/bin/env python3
"""Keyboard relay with 50 Hz STATUS queries and timestamped UART evidence.

No firmware change: STATUS never changes targets or refreshes the motor watchdog.
The normal keyboard ticket period (50 ms) and input lease (220 ms) stay intact.
v5 lift requests go through the same relay as bridge.py.
"""
import argparse
from collections import deque
from datetime import datetime
import json
import os
from pathlib import Path
import select
import signal
import socket
import sys
import time

from bridge import (Board, INPUT_LEASE, LIFT_ACTIONS, LiftRelay, POLL_PERIOD,
                    find_port, valid_velocity)


def serve(board, log, status_period=.02, wheel_telemetry=None):
    def record(kind, line):
        log.write(json.dumps({'monotonic': time.monotonic(), 'kind': kind, 'line': line}) + '\n')

    def send(line):
        board.send(line)
        record('uart_tx', line)

    print('READY ' + board.identity, flush=True)
    lift = LiftRelay(board) if board.version >= 5 else None
    display = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    display.setblocking(False)
    fd = sys.stdin.fileno()
    os.set_blocking(fd, False)
    pending = deque(maxlen=8)
    sequence = last_accepted = 0
    last_input = next_poll = next_status = 0.
    moving = False
    buffer = bytearray()
    while True:
        now = time.monotonic()
        if lift is not None:
            lift.tick(now)
        if moving and now - last_input > INPUT_LEASE:
            send('V 0 0 0' if lift is not None and lift.busy(now) else 'STOP')
            moving = False
        if now >= next_status:
            send('STATUS')
            next_status = now + status_period
        if now >= next_poll:
            sequence += 1
            pending.append((sequence, now))
            print(f'P {sequence}', flush=True)
            next_poll = now + POLL_PERIOD
        readable = select.select([fd, board.fd], [], [],
                                 max(0, min(next_poll, next_status) - time.monotonic()))[0]
        if board.fd in readable:
            for row in board.lines():
                if wheel_telemetry is not None and row.startswith('STATE '):
                    sample = f'{time.monotonic_ns()} {time.time_ns()} {row}'.encode('ascii')
                    try:
                        wheel_telemetry.sendto(sample, ('127.0.0.1', 17503))
                    except OSError:
                        # A display/odometry fault must not interrupt the drive watchdog.
                        pass
                record('uart_rx', row)
                if lift is not None and lift.observe(row):
                    print(row, flush=True)
                elif row.startswith(('STATE ', 'FAULT ')):
                    print(row, flush=True)
        if fd not in readable:
            continue
        data = os.read(fd, 8192)
        if not data:
            return
        buffer.extend(data)
        if len(buffer) > 16384:
            raise ValueError('Unexpected input length')
        rows = buffer.split(b'\n')
        buffer = bytearray(rows.pop())
        for row in rows:
            words = row.split()
            if words[:1] == [b'K'] and len(row) > 2:
                try:
                    display.sendto(row[2:].strip(), ('127.0.0.1', 17504))
                except OSError:
                    pass
                continue
            if words == [b'STOP']:
                send('STOP')
                pending.clear()
                moving = False
                continue
            if (lift is not None and len(words) == 2 and words[0] == b'LIFT'
                    and words[1].decode('ascii', 'replace') in LIFT_ACTIONS):
                if lift.request(words[1].decode('ascii', 'replace')):
                    pending.clear()
                    moving = False
                record('accepted_input', row.decode('ascii', 'replace'))
                continue
            if len(words) != 5 or words[0] != b'V':
                continue
            try:
                ticket, x, y, yaw = map(int, words[1:])
            except ValueError:
                continue
            now = time.monotonic()
            timely = any(n == ticket and now - stamp <= INPUT_LEASE for n, stamp in pending)
            if not timely or ticket <= last_accepted or not valid_velocity(x, y, yaw):
                record('rejected_input', row.decode('ascii', 'replace'))
                continue
            last_accepted = ticket
            last_input = now
            moving = bool(x or y or yaw)
            if lift is not None and lift.busy(now):
                # A global STOP aborts an active lift; use V 0 0 0 instead.
                if not moving:
                    send('V 0 0 0')
                else:
                    record('rejected_input', row.decode('ascii', 'replace'))
                continue
            send(f'V {x} {y} {yaw}' if moving else 'STOP')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port')
    parser.add_argument('--log')
    parser.add_argument('--wheel-telemetry', action='store_true')
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    signal.signal(signal.SIGHUP, lambda *_: sys.exit(0))
    path = Path(args.log) if args.log else Path.home() / 'dase7503_data/teleop' / (
        'uart_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.jsonl')
    path.parent.mkdir(parents=True, exist_ok=True)
    board = Board(args.port or find_port())
    telemetry = None
    try:
        if args.wheel_telemetry:
            telemetry = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            telemetry.setblocking(False)
        with path.open('w', encoding='utf-8', buffering=1) as log:
            serve(board, log, wheel_telemetry=telemetry)
    finally:
        try:
            board.close()
        finally:
            if telemetry is not None:
                telemetry.close()


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError) as exc:
        print(f'ERROR {exc}', file=sys.stderr, flush=True)
        sys.exit(1)
