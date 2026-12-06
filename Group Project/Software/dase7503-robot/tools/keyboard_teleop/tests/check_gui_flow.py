"""End-to-end GUI → bridge → fake v5 board over a private PTY.

No SSH and no robot serial device: the keyboard window launches the real Pi
bridge against a fake board, so READY/STATE/LIFT are exercised with the actual
Tk handlers. The window is withdrawn and the process exits after the checks,
so this stays a headless smoke test.
"""
import json
import os
from pathlib import Path
import pty
import select
import sys
import threading
import time
import tkinter as tk
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import keyboard  # noqa: E402


def main():
    master, slave = pty.openpty()
    name = os.ttyname(slave)
    finish = threading.Event()
    wire = []
    state = {'identified': False}

    def fake_board():
        buf = b''
        last = 0.
        while not finish.is_set():
            now = time.monotonic()
            if select.select([master], [], [], .02)[0]:
                try:
                    buf += os.read(master, 8192)
                except OSError:
                    continue
                while b'\n' in buf:
                    raw, buf = buf.split(b'\n', 1)
                    row = raw.decode('ascii', 'replace').strip()
                    wire.append(row)
                    if row == 'ID':
                        state['identified'] = True
                        os.write(master, b'DASE7503-PI-KEYS-5 READY\n')
                    elif row.startswith('LIFT '):
                        os.write(master, b'LIFT STATE boot=7 id=1 phase=moving target=up '
                                         b'estimate=unknown source=timed complete=0 verified=0 '
                                         b'fault=0 pulse_us=1200 duration_ms=5000 error=none\n')
            if state['identified'] and now - last >= .1:
                last = now
                os.write(master,
                         b'STATE mv=7300 active=0 fault=0 cmd=0,0,0 t=0,0,0,0 '
                         b'speed=0,0,0,0 s1=0 enc=0,0,0,0 boot=7 drive_fault=0\n'
                         b'LIFT STATE boot=7 id=0 phase=idle target=none estimate=down '
                         b'source=unknown complete=0 verified=0 fault=0 pulse_us=0 '
                         b'duration_ms=5000 error=none\n')

    worker = threading.Thread(target=fake_board, daemon=True)
    worker.start()
    root = tk.Tk()
    root.withdraw()
    argv = [sys.executable, '-u', str(HERE.parent / 'pi' / 'bridge.py'), '--port', name]
    app = keyboard.Keyboard(root, argv, None, 'test')
    result = {}

    def step():
        result['diag'] = {'ready': app.ready, 'identified': app.identified,
                          'healthy': app.healthy, 'idle': app.idle,
                          'board_version': app.board_version,
                          'key_reader_error': app.key_reader_error}
        result['enable'] = app.enable()
        result['armed_after_enable'] = app.armed
        app.press(SimpleNamespace(keysym='2'))
        result['armed_after_lift'] = app.armed
        root.after(2600, finish_test)

    def finish_test():
        result['lift_up'] = next((row for row in wire if row.startswith('LIFT UP ')), None)
        result['stop_before_lift'] = bool(
            result['lift_up'] and 'STOP' in wire[:wire.index(result['lift_up'])])
        ok = (result['enable'] is True and result['armed_after_enable'] is True
              and result['armed_after_lift'] is True and result['lift_up']
              and result['stop_before_lift'])
        print(json.dumps({'passed': ok, **result}, ensure_ascii=False), flush=True)
        finish.set()
        try:
            app.ending.set()
            if app.proc:
                app.proc.terminate()
                app.proc.wait(timeout=1)
        except (OSError, ValueError):
            pass
        os._exit(0 if ok else 1)

    root.after(1500, step)
    root.after(15000, lambda: (print(json.dumps({'passed': False, 'timeout': True}), flush=True),
                               os._exit(2)))
    root.mainloop()


if __name__ == '__main__':
    main()
