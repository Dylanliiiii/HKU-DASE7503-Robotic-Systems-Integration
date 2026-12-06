"""Exercise diagnostics on a private PTY; never open a robot serial device."""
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


def main():
    master, slave = pty.openpty()
    name = os.ttyname(slave)
    finish = threading.Event()
    wire = []
    output = queue.Queue()

    def board():
        buf = b''
        moving = False
        while not finish.is_set():
            if not select.select([master], [], [], .01)[0]:
                continue
            try:
                buf += os.read(master, 8192)
            except OSError:
                continue
            while b'\n' in buf:
                raw, buf = buf.split(b'\n', 1)
                row = raw.decode('ascii', 'replace').strip()
                wire.append((time.monotonic(), row))
                response = None
                if row == 'ID':
                    response = 'DASE7503-PI-KEYS-4 READY'
                elif row == 'STOP':
                    moving = False
                elif row.startswith('V '):
                    moving = True
                elif row == 'STATUS':
                    response = ('STATE mv=7300 active=%d fault=0 cmd=%s t=%s speed=0,0,0,0 s1=0'
                                % (int(moving), '250,0,0' if moving else '0,0,0',
                                   '250,250,250,250' if moving else '0,0,0,0'))
                if response:
                    os.write(master, (response + '\n').encode())

    worker = threading.Thread(target=board, daemon=True)
    worker.start()
    proc = None
    try:
        with tempfile.TemporaryDirectory() as tmp:
            here = Path(__file__).resolve().parent
            env = dict(os.environ)
            original = here.parent / 'speed250_v4'
            env['PYTHONPATH'] = str(original)
            proc = subprocess.Popen([sys.executable, '-u', str(here / 'pi_diagnostic_bridge.py'),
                                     '--port', name, '--log', str(Path(tmp) / 'uart.jsonl')],
                                    stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE, text=True, bufsize=1, env=env)
            def reader():
                for line in proc.stdout:
                    output.put(line.strip())
            threading.Thread(target=reader, daemon=True).start()
            def until(predicate, seconds=1.):
                deadline = time.monotonic() + seconds
                while time.monotonic() < deadline:
                    try: row = output.get(timeout=.05)
                    except queue.Empty: continue
                    if predicate(row): return row
                raise AssertionError('Expected diagnostic reply not received')
            def send(line):
                proc.stdin.write(line + '\n'); proc.stdin.flush()
            until(lambda row: row.startswith('READY '), 6)
            token = until(lambda row: row.startswith('P ')).split()[1]
            send(f'V {token} 250 0 0')
            until(lambda row: row.startswith('STATE ') and 'active=1' in row)
            start = next(t for t, row in wire if row == 'V 250 0 0')
            until(lambda row: row.startswith('STATE ') and 'active=0' in row)
            end = next(t for t, row in wire if t >= start and row == 'STOP')
            assert .20 <= end - start <= .34, end - start
            status_count = sum(start <= t <= end and row == 'STATUS' for t, row in wire)
            assert status_count >= 7, status_count
            accepted = sum(row.startswith('V ') for _, row in wire)
            send(f'V {token} 250 0 0')  # Expired/replayed ticket must fail.
            until(lambda row: row.startswith('STATE '))
            assert sum(row.startswith('V ') for _, row in wire) == accepted
            # Obtain a ticket after draining old stdout messages.
            while not output.empty(): output.get_nowait()
            token = until(lambda row: row.startswith('P ')).split()[1]
            send(f'V {token} 251 0 0')
            until(lambda row: row.startswith('STATE '))
            assert sum(row.startswith('V ') for _, row in wire) == accepted
            while not output.empty(): output.get_nowait()
            token = until(lambda row: row.startswith('P ')).split()[1]
            send(f'V {token} 250 0 0')
            until(lambda row: row.startswith('STATE ') and 'active=1' in row)
            proc.stdin.close()
            proc.wait(timeout=2)
            assert proc.returncode == 0, proc.stderr.read()
            deadline = time.monotonic() + .2
            while wire[-1][1] != 'STOP' and time.monotonic() < deadline: time.sleep(.005)
            assert wire[-1][1] == 'STOP'
            print(json.dumps({'passed': True, 'port': name, 'lease_stop_s': round(end-start, 4),
                              'status_queries_during_lease': status_count,
                              'stale_and_overspeed_rejected': True, 'EOF_STOP': True}))
    finally:
        if proc and proc.poll() is None:
            proc.terminate(); proc.wait(timeout=3)
        finish.set(); worker.join(timeout=1)
        os.close(master); os.close(slave)


if __name__ == '__main__':
    main()
