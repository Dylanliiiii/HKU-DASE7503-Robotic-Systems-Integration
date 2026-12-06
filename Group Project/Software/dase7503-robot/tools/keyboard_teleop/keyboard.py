#!/usr/bin/env python3
"""Foreground keyboard control for the v4/v5 chassis and v5 lift over SSH."""
import argparse
from datetime import datetime
import json
import math
import shlex
from pathlib import Path
import time
import handoff_keyboard as handoff
from hardware_keys import hardware_keys

TRACE_DIR = Path.home() / '.dase7503' / 'teleop'
RELEASE_DELAY_MS = 25
TRANSLATION_MM_S = 550
YAW_MRAD_S = 1700


def command(keys):
    x = int(bool(keys & handoff.FORWARD)) - int(bool(keys & handoff.BACK))
    y = int(bool(keys & handoff.LEFT)) - int(bool(keys & handoff.RIGHT))
    yaw = int(bool(keys & handoff.CCW)) - int(bool(keys & handoff.CW))
    scale = TRANSLATION_MM_S / max(1, math.hypot(x, y))
    return int(x * scale), int(y * scale), YAW_MRAD_S * yaw


handoff.command = command


def state_health(row):
    """Return (healthy, idle); refuse absent or malformed feedback fields."""
    try:
        fields = dict(item.split('=', 1) for item in row.split()[1:])
        mv, active, fault = (int(fields[key]) for key in ('mv', 'active', 'fault'))
        values = {}
        for key, count in (('cmd', 3), ('t', 4), ('speed', 4)):
            values[key] = tuple(float(v) for v in fields[key].split(','))
            if len(values[key]) != count or not all(map(math.isfinite, values[key])):
                return False, False
        # Voltage is telemetry only (gate removed 2026-11-24, same as the ROS bridge).
        healthy = active in (0, 1) and fault == 0
        idle = active == 0 and not any(values['cmd']) and not any(values['t'])
        idle = idle and all(abs(v) <= 2 for v in values['speed'])
        return healthy, healthy and idle
    except (KeyError, ValueError):
        return False, False


class Keyboard(handoff.KeyboardWindow):
    def __init__(self, root, argv, trace_path=None, target='pi'):
        self.armed = self.healthy = self.idle = False
        self.pending_releases = {}
        self.key_reader_error = None
        try:
            self.key_reader = hardware_keys()
        except (OSError, AttributeError) as exc:
            self.key_reader = None
            self.key_reader_error = str(exc)
        self.event_log = (open(Path(trace_path).with_suffix('.events.jsonl'), 'w',
                               encoding='utf-8', buffering=1) if trace_path else None)
        self.guard = handoff.tk.StringVar(value='键盘未启用 · 先架空车轮，再点击启用')
        super().__init__(root, argv, trace_path, target)
        self.install_inbox_guard()
        root.title('DASE7503 小车遥控 ')
        panel = handoff.ttk.Frame(root, padding=(20, 0, 20, 20))
        panel.pack(fill='x')
        handoff.ttk.Label(panel, text=f'测试速度：平移 {TRANSLATION_MM_S / 1000:g} m/s · 旋转 {YAW_MRAD_S / 1000:g} rad/s').pack(anchor='w')
        handoff.ttk.Label(panel, textvariable=self.guard).pack(anchor='w', pady=6)
        self.enable_button = handoff.ttk.Button(panel, text='启用键盘', command=self.enable)
        self.enable_button.pack(anchor='w')
        # Space must stop, even when this button has keyboard focus.
        self.enable_button.bind('<KeyPress-space>', lambda event: (self.stop(), 'break')[1])
        self.enable_button.bind('<KeyRelease-space>', lambda event: 'break')
        root.bind('<FocusOut>', lambda event: root.after_idle(self.check_focus))

    def check_focus(self):
        if not self.closed and self.root.focus_displayof() is None:
            self.record('focus_lost')
            self.lift_down.clear()
            # Clicking another window must not abort a running lift: the Pi
            # bridge keeps it alive and the wheels are already stopped.
            if self.lift_phase != 'moving':
                self.stop()

    def record(self, kind, **data):
        if self.event_log:
            self.event_log.write(json.dumps({
                'time': datetime.now().isoformat(timespec='milliseconds'),
                'monotonic': time.monotonic(), 'kind': kind,
                'armed': self.armed, 'keys': sorted(getattr(self, 'keys', ())),
                **data}, ensure_ascii=False, default=str) + '\n')

    def enable(self):
        if not self.reconcile_hardware():
            return False
        if self.lift_phase == 'moving':
            self.guard.set('升降动作进行中，暂不能启用')
            return False
        if not (self.ready and self.identified and self.healthy and self.idle
                and time.monotonic() - self.last_state <= .6):
            self.guard.set('暂不能启用：等待无故障的静止反馈')
            return False
        self.blocked.update(self.keys)
        self.blocked.update(self.hardware_down)
        self.keys.clear()
        self.armed = True
        self.guard.set('键盘已启用 · 按住方向键运动，松开即停')
        self.record('enable')
        return True

    def stop(self):
        self.armed = False
        for timer in self.pending_releases.values():
            self.root.after_cancel(timer)
        self.pending_releases.clear()
        self.record('stop')
        self.guard.set('已停车，键盘未启用 · 再次测试需点击启用')
        super().stop()

    def press(self, event):
        key = event.keysym.lower()
        self.record('key_press', key=key, event_time=getattr(event, 'time', None),
                    keycode=getattr(event, 'keycode', None))
        timer = self.pending_releases.pop(key, None)
        if timer is not None:
            self.root.after_cancel(timer)
            self.record('repeat_release_cancelled', key=key)
        if key in handoff.DRIVE_KEYS and not self.armed:
            self.blocked.add(key)
            return 'break'
        return super().press(event)

    def release(self, event):
        key = event.keysym.lower()
        self.record('key_release_event', key=key, event_time=getattr(event, 'time', None),
                    keycode=getattr(event, 'keycode', None))
        if key not in handoff.DRIVE_KEYS:
            return super().release(event)
        timer = self.pending_releases.pop(key, None)
        if timer is not None:
            self.root.after_cancel(timer)

        def confirmed_release():
            self.pending_releases.pop(key, None)
            self.record('key_release_confirmed', key=key)
            super(Keyboard, self).release(event)

        # Auto-repeat may deliver a release/press pair while the key is held.
        # Cancel the pending release on that press; a real release still stops
        # after this short confirmation. Space, focus loss and faults stop now.
        self.pending_releases[key] = self.root.after(RELEASE_DELAY_MS, confirmed_release)
        return 'break'

    def send(self, line):
        if line.startswith('V '):
            # Check again at the actual send boundary, including a release
            # occurring after the GUI poll began. Never add keys from polling.
            self.reconcile_hardware()
            fields = line.split()
            x, y, yaw = handoff.command(self.keys) if self.armed else (0, 0, 0)
            line = f'V {fields[1]} {x} {y} {yaw}'
        self.record('tx_attempt', line=line)
        return super().send(line)

    def reconcile_hardware(self):
        try:
            if self.key_reader is None:
                raise RuntimeError(self.key_reader_error or 'keyboard hardware state unavailable')
            down = self.key_reader.down_keys()
        except Exception as exc:
            self.stop()
            self.guard.set('无法核对实际按键状态，键盘已禁用')
            self.record('hardware_key_error', detail=str(exc))
            return False
        self.hardware_down = set(down)
        stale = self.keys - down
        # A missed KeyRelease must also release a blocked key once the hardware
        # says it is up. A held key remains blocked across stop/reconnect.
        self.blocked.intersection_update(down)
        for key in stale:
            timer = self.pending_releases.pop(key, None)
            if timer is not None:
                self.root.after_cancel(timer)
        self.keys.intersection_update(down)
        if stale:
            self.record('hardware_release', removed=sorted(stale), hardware_down=sorted(down))
            if not self.keys:
                self.send('STOP')
        return True

    def install_inbox_guard(self):
        # Intercept each dequeue in order, including events arriving during poll().
        take = self.inbox.get_nowait
        self.inbox.get_nowait = lambda: self.inspect_event(take())

    def inspect_event(self, event):
        number, kind, row = event
        self.record('rx', session=number, event=kind, line=row)
        if kind in ('trying', 'lost'):
            self.healthy = self.idle = False
            self.stop()
        elif number == self.ui_session and kind == 'line':
            if row.startswith('STATE '):
                self.healthy, self.idle = state_health(row)
                if not self.healthy:
                    self.stop()
                    if self.lift_fault:
                        self.guard.set('升降故障 · 停稳后按 5 复位，再按 1 初始化')
                    else:
                        self.guard.set('反馈异常或车轮保护 · 键盘已禁用')
                    # Keep malformed data away from upstream's unchecked int().
                    try:
                        values = dict(p.split('=', 1) for p in row.split()[1:] if '=' in p)
                        int(values.get('mv', '0'))
                    except ValueError:
                        return (number, 'lost', '等待有效的 ESP32 状态；请关闭后重开窗口')
            elif row.startswith('FAULT '):
                self.healthy = self.idle = False
                self.stop()
                self.guard.set('ESP32 触发保护（车轮或升降）· 检查后再启用')
        return event

    def poll(self):
        self.reconcile_hardware()
        if self.armed and time.monotonic() - self.last_state > .6:
            self.stop()
            self.guard.set('实时反馈超时 · 键盘已禁用')
        super().poll()

    def close(self):
        if self.closed:
            return
        try:
            super().close()
        finally:
            if self.event_log:
                self.event_log.close()
                self.event_log = None


def keyboard_check():
    """Interactive keyboard evidence only. No SSH or serial code is started."""
    reader = hardware_keys()
    root = handoff.tk.Tk()
    root.title('组合键输入检查 · 不连接小车')
    panel = handoff.ttk.Frame(root, padding=24)
    panel.pack(fill='both', expand=True)
    handoff.ttk.Label(panel, text='只检查键盘，不会驱动小车', font=('', 17, 'bold')).pack(anchor='w')
    handoff.ttk.Label(panel, text='按住 W+A 或 W+D，然后两键全部松开。\n也可以依次松开两键，检查最后是否归零。').pack(anchor='w', pady=12)
    state = handoff.tk.StringVar(value='等待按键')
    handoff.ttk.Label(panel, textvariable=state, font=('', 15)).pack(anchor='w', pady=12)
    folder = TRACE_DIR
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / ('keyboard_input_check_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.jsonl')
    log = path.open('w', encoding='utf-8', buffering=1)
    previous = None
    def poll():
        nonlocal previous
        focused = root.focus_displayof() is not None
        down = reader.down_keys() if focused else set()
        snapshot = (focused, tuple(sorted(down)))
        if snapshot != previous:
            previous = snapshot
            velocity = handoff.command(down)
            log.write(json.dumps({'time': datetime.now().isoformat(timespec='milliseconds'),
                                  'monotonic': time.monotonic(), 'focused': focused,
                                  'keys': sorted(down), 'simulated_command': velocity}) + '\n')
            state.set(('按住：' + ' + '.join(k.upper() for k in sorted(down))) if down
                      else ('全部松开 · 输出为零' if focused else '请点击本窗口后测试'))
        root.after(15, poll)
    def close():
        log.close(); root.destroy()
    root.protocol('WM_DELETE_WINDOW', close)
    root.bind('<Escape>', lambda event: close())
    root.after(100, poll)
    root.lift(); root.focus_force()
    print('Input-only evidence:', path, flush=True)
    root.mainloop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='10.42.0.1',
                        help='Pi address (default 10.42.0.1, the Pi AP) or OpenSSH Host alias')
    parser.add_argument('--user', help='Pi SSH user (defaults to SSH config or the local username)')
    parser.add_argument('--identity-file', type=Path, help='Optional SSH private key; keep it outside this repository')
    parser.add_argument('--host-key-alias', help='Existing known_hosts name for this Pi, if needed')
    parser.add_argument('--port', help='Pi-side serial device; by default discover one CP210x device')
    parser.add_argument('--trace', type=Path)
    parser.add_argument('--diagnostics', action='store_true', help='Request 50 Hz STATE and log UART on Pi')
    parser.add_argument('--mapping', action='store_true', help='Also publish wheel feedback to local Pi odometry')
    parser.add_argument('--keyboard-check', action='store_true', help='Check key input without connecting to the robot')
    options = parser.parse_args()
    if options.keyboard_check:
        keyboard_check()
        return
    if not options.host or options.host.startswith('-') or any(c.isspace() for c in options.host):
        parser.error('--host must be a Pi address, hostname or SSH alias')
    trace = options.trace or TRACE_DIR / ('keyboard_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '.log')
    trace.parent.mkdir(parents=True, exist_ok=True)
    relay = ('pi_diagnostic_bridge.py' if options.diagnostics or options.mapping else 'bridge.py')
    remote = ['python3', '-u', 'dase7503-keys-speed250/' + relay]
    if options.mapping:
        remote.append('--wheel-telemetry')
    if options.port:
        remote += ['--port', options.port]
    argv = ['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
            '-o', 'ConnectTimeout=5', '-o', 'ServerAliveInterval=2', '-o', 'ServerAliveCountMax=2']
    if options.identity_file:
        key = options.identity_file.expanduser().resolve()
        if not key.is_file():
            parser.error(f'SSH key not found: {key}')
        argv += ['-i', str(key), '-o', 'IdentitiesOnly=yes']
    if options.host_key_alias:
        argv += ['-o', f'HostKeyAlias={options.host_key_alias}']
    if options.user:
        argv += ['-l', options.user]
    argv += ['--', options.host, shlex.join(remote)]
    print('Feedback log:', trace, flush=True)
    root = handoff.tk.Tk()
    Keyboard(root, argv, trace, options.host)
    root.mainloop()


if __name__ == '__main__':
    main()
