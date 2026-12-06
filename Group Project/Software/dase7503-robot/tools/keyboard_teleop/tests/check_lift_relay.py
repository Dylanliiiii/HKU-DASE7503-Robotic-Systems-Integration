"""Exercise the v5 lift relay on a private PTY; never open a robot serial device.

Runs the normal bridge and the 50 Hz diagnostic bridge so both keep the same
request-id, settle, keepalive and moving-state rules.
"""
import json
import os
from pathlib import Path
import pty
import queue
import select
import subprocess
import sys
import tempfile
import threading
import time


def run(relay, extra_args=()):
    master, slave = pty.openpty()
    name = os.ttyname(slave)
    finish = threading.Event()
    wire = []
    output = queue.Queue()
    lock = threading.Lock()
    board = {'phase': 'idle', 'estimate': 'unknown', 'fault': 0, 'id': 0,
             'keeps': 0, 'last_keep': 0., 'complete_at': None}

    def emit():
        state = ('STATE mv=7300 active=0 fault=%d cmd=0,0,0 t=0,0,0,0 speed=0,0,0,0 '
                 's1=0 enc=0,0,0,0 boot=7 drive_fault=0' % board['fault'])
        lift = ('LIFT STATE boot=7 id=%d phase=%s target=%s estimate=%s source=timed '
                'complete=%d verified=0 fault=%d pulse_us=%d duration_ms=5000 error=none'
                % (board['id'], board['phase'], 'up' if board['phase'] != 'idle' else 'none',
                   board['estimate'], int(board['phase'] == 'complete'), board['fault'],
                   1200 if board['phase'] == 'complete' else 0))
        os.write(master, (state + '\n' + lift + '\n').encode())

    def fake_board():
        buf = b''
        while not finish.is_set():
            now = time.monotonic()
            with lock:
                if board['complete_at'] is not None and now >= board['complete_at']:
                    board.update(phase='complete', estimate='up', complete_at=None)
                    emit()
            if not select.select([master], [], [], .05)[0]:
                continue
            try:
                buf += os.read(master, 8192)
            except OSError:
                continue
            while b'\n' in buf:
                raw, buf = buf.split(b'\n', 1)
                row = raw.decode('ascii', 'replace').strip()
                wire.append((time.monotonic(), row))
                words = row.split()
                if row == 'ID':
                    os.write(master, b'DASE7503-PI-KEYS-5 READY\n')
                elif row == 'STATUS':
                    emit()
                elif words[:2] == ['LIFT', 'KEEP']:
                    with lock:
                        board['keeps'] += 1
                        board['last_keep'] = time.monotonic()
                elif len(words) == 3 and words[0] == 'LIFT':
                    action, request_id = words[1], int(words[2])
                    with lock:
                        board['id'] = request_id
                        if action == 'INIT':
                            board.update(phase='assumed', estimate='down', fault=0)
                        elif action in ('UP', 'DOWN'):
                            board.update(phase='moving', estimate='unknown', fault=0,
                                         complete_at=time.monotonic() + .8)
                        elif action == 'RESET':
                            board.update(phase='idle', estimate='unknown', fault=0)
                        emit()
                elif row == 'LIFT STOP':
                    with lock:
                        board.update(phase='stopped', fault=1, complete_at=None)
                        emit()

    worker = threading.Thread(target=fake_board, daemon=True)
    worker.start()
    proc = None
    try:
        with tempfile.TemporaryDirectory() as tmp:
            here = Path(__file__).resolve().parent
            env = dict(os.environ)
            env['PYTHONPATH'] = str(here.parent / 'pi')
            argv = [sys.executable, '-u', str(here.parent / 'pi' / relay), '--port', name]
            if relay != 'bridge.py':
                argv += ['--log', str(Path(tmp) / 'uart.jsonl')]
            argv += list(extra_args)
            proc = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE, text=True, bufsize=1, env=env)

            def reader():
                for line in proc.stdout:
                    output.put(line.strip())
            threading.Thread(target=reader, daemon=True).start()

            def until(predicate, seconds=3.):
                deadline = time.monotonic() + seconds
                seen = []
                while time.monotonic() < deadline:
                    try:
                        row = output.get(timeout=.05)
                    except queue.Empty:
                        continue
                    seen.append(row)
                    if predicate(row):
                        return row, seen
                raise AssertionError('Missing expected row; saw: ' + repr(seen[-8:]))

            def send(line):
                proc.stdin.write(line + '\n')
                proc.stdin.flush()

            def forwarded(prefix):
                return next((t for t, row in wire if row.startswith(prefix)), None)

            def wait_forward(prefix, seconds=1.):
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    stamp = forwarded(prefix)
                    if stamp is not None:
                        return stamp
                    time.sleep(.01)
                return None

            until(lambda row: row.startswith('READY DASE7503-PI-KEYS-5'), 6)

            requested = time.monotonic()
            send('LIFT INIT')
            until(lambda row: row.startswith('LIFT STATE ') and 'phase=assumed' in row)
            init_at = wait_forward('LIFT INIT')
            assert init_at is not None, wire
            assert .8 <= init_at - requested <= 1.4, init_at - requested
            assert forwarded('STOP') and forwarded('STOP') < init_at

            send('V 1 100 0 0')  # No ticket was offered; the relay must drop it.
            time.sleep(.1)
            assert forwarded('V ') is None, wire

            send('LIFT UP')
            until(lambda row: row.startswith('LIFT STATE ') and 'phase=moving' in row)
            up_at = wait_forward('LIFT UP')
            assert up_at is not None, wire
            init_id = int(next(row for _, row in wire if row.startswith('LIFT INIT')).split()[2])
            up_id = int(next(row for _, row in wire if row.startswith('LIFT UP')).split()[2])
            assert up_id > init_id

            deadline = time.monotonic() + 1.2
            while time.monotonic() < deadline and board['keeps'] < 2:
                time.sleep(.02)
            assert board['keeps'] >= 2, board
            # The disarmed GUI keeps sending zero velocities. Those must not turn
            # into a global STOP while the lift is moving (error=global_stop).
            while not output.empty():
                output.get_nowait()
            ticket = until(lambda row: row.startswith('P '))[0].split()[1]
            send(f'V {ticket} 0 0 0')
            time.sleep(.2)
            assert any(t > up_at and row == 'V 0 0 0' for t, row in wire), wire[-8:]
            assert not any(t > up_at and row == 'STOP' for t, row in wire), wire[-8:]

            until(lambda row: row.startswith('LIFT STATE ') and 'phase=complete' in row, 2)

            send('LIFT STOP')
            stop_at = wait_forward('LIFT STOP')
            assert stop_at is not None, wire
            assert stop_at - up_at < 2.5

            proc.stdin.close()
            proc.wait(timeout=2)
            assert proc.returncode == 0, proc.stderr.read()
            return {'relay': relay, 'settle_s': round(init_at - requested, 3),
                    'keepalives': board['keeps'], 'ids': [init_id, up_id],
                    'lift_state_forwarded': True, 'moving_v_rejected': True}
    finally:
        if proc and proc.poll() is None:
            proc.terminate(); proc.wait(timeout=3)
        finish.set(); worker.join(timeout=1)
        os.close(master); os.close(slave)


if __name__ == '__main__':
    runs = [run('bridge.py'), run('pi_diagnostic_bridge.py')]
    print(json.dumps({'passed': True, 'runs': runs}, ensure_ascii=False))
