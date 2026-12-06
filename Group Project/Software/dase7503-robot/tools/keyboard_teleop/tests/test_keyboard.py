import io
import queue
from pathlib import Path
import sys
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from keyboard import Keyboard, RELEASE_DELAY_MS, handoff, state_health
from hardware_keys import (MacHardwareKeys, WindowsHardwareKeys, KEY_CODES,
                           HID_SYSTEM_STATE, WINDOWS_KEY_CODES)

IDLE = 'STATE mv=7301 active=0 fault=0 cmd=0,0,0 t=0,0,0,0 speed=0,0,0,0 s1=0'
V5_IDLE = ('STATE mv=7301 active=0 fault=0 cmd=0,0,0 t=0,0,0,0 speed=0,0,0,0 s1=0 '
           'enc=0,0,0,0 boot=1 drive_fault=0')


class KeyboardTest(unittest.TestCase):
    def setUp(self):
        self.window = w = Keyboard.__new__(Keyboard)
        w.event_log = None
        w.pending_releases = {}
        w.armed = False
        w.healthy = w.idle = w.ready = w.identified = True
        w.keys, w.blocked = set(), set()
        w.key_reader_error = None
        # Legacy event tests use an ideal hardware source; missed-release tests
        # below independently control the actual physical state.
        w.key_reader = SimpleNamespace(down_keys=lambda: set(w.keys) | set(w.blocked))
        w.closed, w.trace = False, None
        w.guard, w.state, w.status, w.root = Mock(), Mock(), Mock(), Mock()
        self.timers = {}
        self.timer_sequence = 0
        def after(delay, callback):
            self.timer_sequence += 1
            self.timers[self.timer_sequence] = (delay, callback)
            return self.timer_sequence
        w.root.after.side_effect = after
        w.root.after_cancel.side_effect = lambda token: self.timers.pop(token, None)
        w.last_state = time.monotonic()
        w.board_version = 5
        w.lift_phase = 'idle'
        w.lift_estimate = 'down'
        w.lift_fault = False
        w.lift_down = set()
        w.lift_state = Mock()
        w.ui_session = w.proc_session = 1
        w.inbox = queue.Queue()
        w.install_inbox_guard()
        w.lock = threading.Lock()
        w.proc = Mock(stdin=io.StringIO())
        w.proc.poll.return_value = None

    def receive(self, *rows):
        for row in rows:
            self.window.inbox.put((1, 'line', row))
        self.window.poll()

    def wire(self):
        return self.window.proc.stdin.getvalue().splitlines()

    def confirm_release(self, key):
        timer = self.window.pending_releases[key]
        delay, callback = self.timers.pop(timer)
        self.assertEqual(delay, RELEASE_DELAY_MS)
        callback()

    def test_start_disabled_and_released_key_required_after_enable(self):
        w = self.window
        key = SimpleNamespace(keysym='w')
        w.press(key)
        self.receive(IDLE, 'P 1')
        self.assertEqual(self.wire(), ['V 1 0 0 0'])
        self.assertTrue(w.enable())
        w.press(key)
        self.receive('P 2')
        self.assertEqual(self.wire()[-1], 'V 2 0 0 0')
        w.release(key)
        self.confirm_release('w')
        w.press(key)
        self.receive('P 3')
        self.assertEqual(self.wire()[-1], 'V 3 550 0 0')

    def test_fault_clearing_does_not_reenable_or_replay(self):
        w = self.window
        w.enable()
        w.press(SimpleNamespace(keysym='w'))
        self.receive('FAULT wheel=2', IDLE.replace('fault=0', 'fault=1'), IDLE, 'P 4')
        self.assertFalse(w.armed)
        self.assertEqual(self.wire()[-1], 'V 4 0 0 0')
        self.assertIn('STOP', self.wire())
        self.assertFalse(w.keys)

    def test_stale_state_disables_before_next_poll_response(self):
        w = self.window
        w.enable()
        w.press(SimpleNamespace(keysym='w'))
        w.last_state -= 1
        self.receive('P 5')
        self.assertFalse(w.armed)
        self.assertEqual(self.wire()[-1], 'V 5 0 0 0')

    def test_reconnect_stays_disabled(self):
        w = self.window
        w.enable()
        w.press(SimpleNamespace(keysym='w'))
        w.inbox.put((1, 'lost', 'network lost'))
        w.inbox.put((2, 'trying', ''))
        w.inbox.put((2, 'line', handoff.BOARD_READY[-1]))
        w.inbox.put((2, 'line', IDLE))
        w.inbox.put((2, 'line', 'P 1'))
        w.proc_session = 2
        w.poll()
        self.assertFalse(w.armed)
        self.assertEqual(self.wire()[-1], 'V 1 0 0 0')

    def test_enable_requires_fresh_idle_feedback(self):
        w = self.window
        w.last_state -= 1
        self.assertFalse(w.enable())
        for row in (IDLE.replace('active=0', 'active=1'),
                    IDLE.replace('speed=0,0,0,0', 'speed=3,0,0,0'),
                    IDLE.replace('speed=0,0,0,0', 'speed=nan,0,0,0')):
            self.receive(row)
            self.assertFalse(w.enable(), row)

    def test_malformed_voltage_disables_without_crashing_poll(self):
        w = self.window
        w.enable()
        self.receive(IDLE.replace('7301', 'bad'), 'P 6')
        self.assertFalse(w.armed)
        self.assertFalse(w.ready)

    def test_stop_and_lost_focus_require_reenable(self):
        w = self.window
        w.enable()
        w.root.focus_displayof.return_value = None
        w.check_focus()
        self.assertFalse(w.armed)
        self.assertEqual(self.wire()[-1], 'STOP')

    def test_zero_only_output_while_disabled(self):
        self.window.send('V 7 120 -120 700')
        self.assertEqual(self.wire(), ['V 7 0 0 0'])

    def test_single_held_key_repeat_never_inserts_stop(self):
        for name, velocity in (('w', '550 0 0'), ('up', '550 0 0'),
                               ('q', '0 0 1700'), ('left', '0 0 1700')):
            self.setUp()
            w = self.window
            w.enable()
            key = SimpleNamespace(keysym=name)
            w.press(key)
            for ticket in range(1, 61):
                w.release(key)
                # Even a velocity poll between the repeat release and press
                # must retain the held command.
                self.receive(IDLE, f'P {ticket}')
                w.press(key)
            self.assertEqual(self.wire(), [f'V {ticket} {velocity}' for ticket in range(1, 61)])
            self.assertFalse(w.pending_releases)
            w.release(key)
            self.confirm_release(name)
            self.assertEqual(self.wire()[-1], 'STOP')
            self.assertFalse(w.keys)

    def test_combination_repeat_then_actual_release_preserves_remaining_key(self):
        w = self.window
        w.enable()
        forward, left = SimpleNamespace(keysym='w'), SimpleNamespace(keysym='q')
        w.press(forward); w.press(left)
        w.release(left); self.receive(IDLE, 'P 1'); w.press(left)
        self.assertEqual(self.wire()[-1], 'V 1 550 0 1700')
        w.release(left); self.confirm_release('q'); self.receive('P 2')
        self.assertEqual(self.wire()[-1], 'V 2 550 0 0')
        w.release(forward); self.confirm_release('w')
        self.assertEqual(self.wire()[-1], 'STOP')

    def test_stop_during_pending_repeat_cannot_restart_motion(self):
        w = self.window
        w.enable()
        key = SimpleNamespace(keysym='w')
        w.press(key); w.release(key)
        w.press(SimpleNamespace(keysym='space'))
        self.assertFalse(w.pending_releases)
        self.assertFalse(w.armed)
        self.assertEqual(self.wire()[-1], 'STOP')
        w.press(key); self.receive(IDLE, 'P 1')
        self.assertEqual(self.wire()[-1], 'V 1 0 0 0')

    def test_held_key_before_enable_cannot_sneak_through_repeat(self):
        w = self.window
        key = SimpleNamespace(keysym='w')
        w.press(key); w.release(key)
        w.enable()
        w.press(key); self.receive(IDLE, 'P 1')
        self.assertEqual(self.wire()[-1], 'V 1 0 0 0')
        w.release(key); self.confirm_release('w'); w.press(key)
        self.receive('P 2')
        self.assertEqual(self.wire()[-1], 'V 2 550 0 0')

    def test_original_handler_reproduces_stop_on_each_repeat(self):
        # Document the prior defect using the unchanged handoff handler.
        w = self.window
        w.enable()
        key = SimpleNamespace(keysym='w')
        w.press(key)
        for _ in range(10):
            handoff.KeyboardWindow.release(w, key)
            handoff.KeyboardWindow.press(w, key)
        self.assertEqual(self.wire(), ['STOP'] * 10)

    def test_missing_both_combo_releases_stops_from_hardware_state(self):
        for pair in ('wa', 'wd', 'sa', 'sd', 'wq', 'we'):
            self.setUp()
            w = self.window
            physical = set()
            w.key_reader = SimpleNamespace(down_keys=lambda: set(physical))
            self.assertTrue(w.enable())
            physical.update(pair)
            for key in pair: w.press(SimpleNamespace(keysym=key))
            self.receive(IDLE, 'P 1')
            self.assertNotEqual(self.wire()[-1], 'V 1 0 0 0')
            physical.clear()  # Intentionally deliver no Tk KeyRelease at all.
            self.receive('P 2')
            self.assertEqual(self.wire()[-2:], ['STOP', 'V 2 0 0 0'])
            self.assertFalse(w.keys)

    def test_one_combo_release_missing_and_late_repeat_cannot_keep_moving(self):
        w = self.window
        physical = set()
        w.key_reader = SimpleNamespace(down_keys=lambda: set(physical))
        w.enable(); physical.update('wa')
        for key in 'wa':w.press(SimpleNamespace(keysym=key))
        w.release(SimpleNamespace(keysym='a'))
        physical.clear()
        self.receive(IDLE, 'P 1')
        self.assertEqual(self.wire()[-1], 'V 1 0 0 0')
        self.assertFalse(w.pending_releases)
        # A queued stale keydown cannot resurrect the physically released W.
        w.press(SimpleNamespace(keysym='w')); self.receive('P 2')
        self.assertEqual(self.wire()[-1], 'V 2 0 0 0')

    def test_release_one_key_only_keeps_genuinely_held_direction(self):
        w = self.window
        physical = set()
        w.key_reader = SimpleNamespace(down_keys=lambda: set(physical))
        w.enable(); physical.update('wa')
        for key in 'wa':w.press(SimpleNamespace(keysym=key))
        physical.remove('a')
        self.receive(IDLE, 'P 1')
        self.assertEqual(self.wire()[-1], 'V 1 550 0 0')
        physical.remove('w')
        self.receive('P 2')
        self.assertEqual(self.wire()[-2:], ['STOP', 'V 2 0 0 0'])

    def test_send_boundary_rechecks_hardware_after_gui_computed_command(self):
        w = self.window
        physical = set()
        w.key_reader = SimpleNamespace(down_keys=lambda: set(physical))
        w.enable(); physical.update('wa')
        for key in 'wa':w.press(SimpleNamespace(keysym=key))
        physical.clear()
        w.send('V 9 176 176 0')
        self.assertEqual(self.wire(), ['STOP', 'V 9 0 0 0'])

    def test_unavailable_hardware_reader_disables_and_sends_zero(self):
        w = self.window
        w.enable(); w.press(SimpleNamespace(keysym='w'))
        w.key_reader = None
        w.send('V 10 550 0 0')
        self.assertFalse(w.armed)
        self.assertEqual(self.wire()[-1], 'V 10 0 0 0')
        self.assertFalse(w.enable())

    def test_fault_recovery_requires_physical_release_and_new_press(self):
        w = self.window
        physical = set()
        w.key_reader = SimpleNamespace(down_keys=lambda: set(physical))
        w.enable(); physical.add('w'); w.press(SimpleNamespace(keysym='w'))
        w.stop(); self.assertTrue(w.enable())
        w.press(SimpleNamespace(keysym='w'));self.receive(IDLE,'P 1')
        self.assertEqual(self.wire()[-1],'V 1 0 0 0')
        physical.clear(); w.poll()  # Lost release event is repaired by HID.
        physical.add('w'); w.press(SimpleNamespace(keysym='w'))
        self.receive('P 2');self.assertEqual(self.wire()[-1],'V 2 550 0 0')

    def test_translation_is_550_with_normalized_diagonals_and_yaw_1700(self):
        import math
        for key, want in [('w',(550,0,0)), ('s',(-550,0,0)),
                          ('a',(0,550,0)), ('d',(0,-550,0))]:
            self.assertEqual(handoff.command(set(key)), want)
        for pair in ('wa','wd','sa','sd'):
            x,y,yaw = handoff.command(set(pair))
            self.assertEqual((abs(x),abs(y),yaw),(388,388,0))
            self.assertLessEqual(math.hypot(x,y),550)
        self.assertEqual(handoff.command(set('wq')), (550,0,1700))
        self.assertEqual(handoff.command(set('we')), (550,0,-1700))

    def test_native_reader_uses_hardware_not_synthetic_session_state(self):
        reader = MacHardwareKeys.__new__(MacHardwareKeys)
        reader._query = Mock(side_effect=lambda source, code: source == 1 and code == KEY_CODES['a'])
        self.assertEqual(reader.down_keys(), {'a'})
        self.assertEqual(HID_SYSTEM_STATE, 1)
        self.assertTrue(all(call.args[0] == 1 for call in reader._query.call_args_list))

    def test_windows_reader_uses_down_bit_and_ignores_pressed_since_query_bit(self):
        reader = WindowsHardwareKeys.__new__(WindowsHardwareKeys)
        values = {WINDOWS_KEY_CODES['w']: -32768, WINDOWS_KEY_CODES['a']: 1,
                  WINDOWS_KEY_CODES['d']: -32767}
        reader._query = lambda code: values.get(code, 0)
        self.assertEqual(reader.down_keys(), {'w', 'd'})


class LiftTest(unittest.TestCase):
    setUp = KeyboardTest.setUp
    wire = KeyboardTest.wire
    receive = KeyboardTest.receive

    def test_v5_lift_key_stops_wheels_but_keeps_keyboard_armed(self):
        w = self.window
        w.enable()
        w.press(SimpleNamespace(keysym='2'))
        self.assertEqual(self.wire()[-2:], ['STOP', 'LIFT UP'])
        self.assertTrue(w.armed)
        w.lift_state.set.assert_called()

    def test_v4_board_refuses_lift_without_sending(self):
        w = self.window
        w.board_version = 4
        w.enable()
        w.press(SimpleNamespace(keysym='2'))
        self.assertNotIn('LIFT UP', self.wire())

    def test_lift_requires_enable_except_stop_and_reset(self):
        w = self.window
        w.press(SimpleNamespace(keysym='1'))
        self.assertNotIn('LIFT INIT', self.wire())
        w.press(SimpleNamespace(keysym='5'))
        self.assertIn('LIFT RESET', self.wire())

    def test_lift_up_waits_for_low_initialization(self):
        w = self.window
        w.lift_estimate = 'unknown'
        w.enable()
        w.press(SimpleNamespace(keysym='2'))
        self.assertNotIn('LIFT UP', self.wire())

    def test_lift_key_autorepeat_sends_once(self):
        w = self.window
        w.lift_estimate = 'up'
        w.enable()
        key = SimpleNamespace(keysym='3')
        w.press(key)
        w.armed = True  # Re-enable while the key is still physically down.
        w.press(key)
        self.assertEqual(self.wire().count('LIFT DOWN'), 1)
        w.release(key)
        w.press(key)
        self.assertEqual(self.wire().count('LIFT DOWN'), 2)

    def test_lift_busy_blocks_enable_and_further_lift(self):
        w = self.window
        w.lift_phase = 'moving'
        self.assertFalse(w.enable())
        w.enable = lambda: True  # bypass for the lift-path check below
        w.armed = True
        w.press(SimpleNamespace(keysym='4'))
        self.assertNotIn('LIFT STOP', self.wire())

    def test_lift_state_and_refusal_are_displayed(self):
        w = self.window
        row = ('LIFT STATE boot=1 id=7 phase=moving target=up estimate=unknown '
               'source=unknown complete=0 verified=0 fault=0 pulse_us=1200 '
               'duration_ms=5000 error=none')
        w.on_lift_state(row)
        self.assertEqual((w.lift_phase, w.lift_estimate), ('moving', 'unknown'))
        w.inbox.put((1, 'line', row))
        w.inbox.put((1, 'line', 'LIFT REFUSED id=8 reason=chassis_not_settled'))
        w.poll()
        self.assertEqual(w.lift_phase, 'moving')

    def test_lift_fault_shows_reset_hint_not_voltage(self):
        w = self.window
        self.receive('LIFT STATE boot=1 id=9 phase=stopped target=up estimate=unknown '
                  'source=unknown complete=0 verified=0 fault=1 pulse_us=1200 '
                  'duration_ms=5000 error=global_stop')
        self.assertTrue(w.lift_fault)
        self.receive(IDLE.replace('fault=0', 'fault=1'))
        w.guard.set.assert_called_with('升降故障 · 停稳后按 5 复位，再按 1 初始化')

    def test_v5_state_is_parsed_as_healthy(self):
        self.assertEqual(state_health(V5_IDLE), (True, True))

    def test_low_voltage_is_telemetry_only(self):
        self.assertEqual(state_health(IDLE.replace('7301', '5900')), (True, True))
        self.assertEqual(state_health(IDLE.replace('7301', '0')), (True, True))


if __name__ == '__main__':
    unittest.main()
