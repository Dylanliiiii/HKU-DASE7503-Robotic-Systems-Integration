import unittest
from dase7503_chassis_bridge.control import Controller
from dase7503_chassis_bridge.lift import LiftController, parse_lift_state
from dase7503_chassis_bridge.protocol import identity_for, encode_velocity

IDLE = 'STATE mv=7400 active=0 fault=0 cmd=0,0,0 t=0,0,0,0 speed=0,0,0,0 s1=0'


def feedback(rid=0, phase='idle', target='none', boot=42, **changes):
    data = dict(boot=boot, id=rid, phase=phase, target=target,
                estimate=target if phase in ('assumed', 'complete') else 'unknown',
                source={'assumed': 'manual', 'complete': 'timed'}.get(phase, 'unknown'),
                complete=int(phase == 'complete'), verified=0, fault=int(phase in ('stopped', 'fault')),
                pulse_us=0 if phase in ('idle', 'assumed') else {'up': 1200, 'down': 2500}[target],
                duration_ms=5000, error='none')
    data.update(changes)
    return 'LIFT STATE ' + ' '.join(f'{k}={v}' for k, v in data.items())


def ready(operator_control=False):
    c = Controller(firmware_version=5, operator_control=operator_control)
    c.begin(0)
    c.receive(identity_for(5), .01)
    c.receive(IDLE, .02)
    c.receive(feedback(), .02)
    c.receive(IDLE, .22)
    c.receive(feedback(), .22)
    c.take_output()
    return c


def initialized(operator_control=False):
    c = ready(operator_control=operator_control)
    ok, ticket = c.request_lift('INIT', .23)
    assert ok
    assert c.take_output() == ['STOP', 'LIFT INIT 1']
    c.receive(feedback(1, 'assumed', 'down'), .24)
    return c


class LiftTests(unittest.TestCase):
    def test_delayed_drive_feedback_after_disable_does_not_delay_lift_request(self):
        c=initialized(operator_control=True)
        self.assertTrue(c.set_enabled(True,.25)[0])
        self.assertTrue(c.command(.1,0.,0.,.26));c.tick(.27);c.take_output()
        active=IDLE.replace('active=0','active=1').replace('cmd=0,0,0','cmd=100,0,0')
        c.receive(active,.28)
        self.assertTrue(c.set_enabled(False,.29)[0])
        c.receive(active,.30)
        self.assertFalse(c.latched_fault)
        self.assertIn('STOP',c.take_output())
        self.assertTrue(c.request_lift('UP',.31)[0])
        self.assertEqual(c.take_output(),['STOP','LIFT UP 2'])
        c.receive(feedback(2,'moving','up'),.34)
        self.assertTrue(c.lift.busy)
        self.assertFalse(c.enabled)
        self.assertFalse(c.latched_fault)

    def test_recoverable_reset_needs_no_reboot_and_does_not_enable_or_claim_low(self):
        c=initialized();c.request_lift('UP',.3);c.take_output()
        old=feedback(2,'stopped','up',error='global_stop')
        c.receive(old,.4);c.receive(IDLE.replace('fault=0','fault=1'),.41);c.take_output()
        self.assertTrue(c.request_lift('RESET',.42)[0])
        self.assertEqual(c.take_output(),['LIFT RESET 3'])
        c.receive(IDLE.replace('fault=0','fault=1'),.43);c.receive(old,.44)
        self.assertIsNotNone(c.lift.pending)
        c.receive(feedback(3,'idle'),.45)
        self.assertTrue(c.lift.last_result['success'])
        self.assertFalse(c.lift.last_result['command_completed'])
        self.assertEqual(c.lift.last_result['estimated_position'],'unknown')
        self.assertFalse(c.lift.initialized);self.assertFalse(c.enabled)
        self.assertTrue(c.latched_fault)
        c.receive(IDLE,.46);self.assertTrue(c.reset_fault(.47)[0])
        self.assertFalse(c.request_lift('UP',.48)[0])
        self.assertTrue(c.request_lift('INIT',.49)[0])

    def test_hardware_fault_and_healthy_hold_cannot_be_reset(self):
        for phase,error in [('fault','output_timeout'),('complete','none')]:
            c=initialized();c.receive(feedback(2,phase,'up',error=error),.3);c.take_output()
            self.assertFalse(c.request_lift('RESET',.31)[0])
            self.assertFalse(any(x.startswith('LIFT RESET') for x in c.take_output()))

    def test_firmware_version_is_explicit(self):
        for version in (2, 4):
            c = Controller(firmware_version=version)
            self.assertFalse(c.request_lift('UP', 0)[0])
            c.begin(0)
            c.receive(identity_for(5), .1)
            self.assertEqual(c.phase, 'REJECTED')
        self.assertEqual(encode_velocity(.25, 0, 0, 5)[0], (250, 0, 0))

    def test_v5_telemetry_rate_reserves_uart_capacity(self):
        with self.assertRaises(ValueError):
            Controller(firmware_version=5, status_period=.02)
        Controller(firmware_version=4, status_period=.02)
        Controller(firmware_version=5, status_period=.1)

    def test_manual_initialization_has_no_motion_command_or_sensor_claim(self):
        c = ready()
        self.assertFalse(c.request_lift('UP', .23)[0])
        c.take_output()
        ok, ticket = c.request_lift('INIT', .24)
        self.assertTrue(ok)
        self.assertEqual(c.take_output(), ['STOP', 'LIFT INIT 1'])
        c.receive(feedback(1, 'assumed', 'down'), .25)
        status = c.lift.snapshot(.26)
        self.assertEqual(status['estimated_position'], 'down')
        result = status['last_result']
        self.assertFalse(result['command_completed'])
        self.assertFalse(result['position_verified'])
        self.assertEqual(result['source'], 'manual')

    def test_full_up_down_completion_correlates_request(self):
        c = initialized()
        for operation, target, rid, start in [('UP', 'up', 2, .3), ('DOWN', 'down', 3, 5.4)]:
            c.receive(IDLE, start)
            ok, ticket = c.request_lift(operation, start)
            self.assertTrue(ok)
            self.assertIn(f'LIFT {operation} {rid}', c.take_output())
            self.assertIsNone(c.lift.last_result)
            c.receive(feedback(rid, 'moving', target), start + .01)
            self.assertEqual(c.lift.snapshot(start + .02)['estimated_position'], 'unknown')
            for i in range(1, 25):
                now = start + i * .2
                c.receive(IDLE, now)
                c.receive(feedback(rid, 'moving', target), now)
                c.tick(now)
                out = c.take_output()
                self.assertFalse(any(line.startswith('V ') for line in out))
                self.assertNotIn('STOP', out)
            c.receive(IDLE, start + 5.)
            c.receive(feedback(rid, 'complete', target), start + 5.)
            result = c.lift.last_result
            self.assertTrue(result['success'])
            self.assertTrue(result['command_completed'])
            self.assertEqual(result['request_id'], ticket['request_id'])
            self.assertEqual(result['estimated_position'], target)
            self.assertFalse(result['position_verified'])
            self.assertFalse(c.enabled)

    def test_lift_clears_queued_wheel_velocity_and_blocks_reenable(self):
        c = initialized()
        self.assertTrue(c.set_enabled(True, .25)[0])
        c.command(.1, 0, 0, .26)
        c.tick(.27)  # Velocity queued but has not left the single owner yet.
        self.assertTrue(c.request_lift('UP', .28)[0])
        self.assertEqual(c.take_output(), ['STOP', 'LIFT UP 2'])
        self.assertFalse(c.set_enabled(True, .29)[0])
        c.command(0, 0, 0, .30)  # Normal navigation zero traffic must not cancel the lift.
        self.assertEqual(c.take_output(), [])
        self.assertFalse(c.request_lift('DOWN', .31)[0])

    def test_stop_precedes_lift_without_waiting_for_idle_telemetry(self):
        for row in [IDLE.replace('speed=0,0,0,0', 'speed=20,0,0,0'),
                    IDLE.replace('active=0', 'active=1').replace('cmd=0,0,0', 'cmd=100,0,0')]:
            c = initialized(operator_control=True)
            c.receive(row, .3)
            self.assertTrue(c.request_lift('UP', .31)[0])
            self.assertEqual(c.take_output(), ['STOP', 'LIFT UP 2'])
            self.assertFalse(c.enabled)
            self.assertFalse(c.command(.1, 0., 0., .32))
            self.assertFalse(any(x.startswith('V ') for x in c.take_output()))

    def test_voltage_does_not_block_init_lift_or_keepalive(self):
        for mv in (6400,6000,0):
            with self.subTest(mv=mv):
                row=IDLE.replace('mv=7400',f'mv={mv}')
                c=ready();c.receive(row,.23)
                self.assertTrue(c.request_lift('INIT',.24)[0])
                self.assertEqual(c.take_output(),['STOP','LIFT INIT 1'])
                c.receive(feedback(1,'assumed','down'),.25)
                self.assertTrue(c.set_enabled(True,.26)[0])
                self.assertTrue(c.command(.1,0,0,.27))
                c.tick(.28);self.assertIn('V 100 0 0',c.take_output())
                self.assertTrue(c.request_lift('UP',.29)[0])
                self.assertEqual(c.take_output(),['STOP','LIFT UP 2'])
                c.receive(feedback(2,'moving','up'),.3)
                c.receive(row,.5);c.receive(feedback(2,'moving','up'),.5)
                c.tick(.51)
                self.assertIn('LIFT KEEP 2',c.take_output())
                self.assertFalse(c.latched_fault);self.assertTrue(c.lift.busy)

    def test_stop_discards_unsent_motion_and_late_completion_is_not_success(self):
        c = initialized()
        c.request_lift('UP', .3)
        c.stop_lift()
        out = c.take_output()
        self.assertNotIn('LIFT UP 2', out)
        self.assertIn('STOP', out)
        self.assertFalse(c.lift.last_result['success'])
        c.receive(feedback(2, 'complete', 'up'), .4)
        self.assertFalse(c.lift.last_result['success'])
        self.assertEqual(c.lift.snapshot(.4)['estimated_position'], 'unknown')

    def test_chassis_stop_preserves_hold_but_lift_stop_releases_it(self):
        c = initialized()
        c.request_lift('UP', .3)
        c.take_output()
        c.receive(IDLE, 5.3)
        c.receive(feedback(2, 'complete', 'up'), 5.3)
        self.assertTrue(c.set_enabled(True, 5.31)[0])
        c.set_enabled(False, 5.4)
        self.assertEqual(c.take_output(), ['STOP'])
        self.assertEqual(c.lift.snapshot(5.4)['estimated_position'], 'up')
        self.assertTrue(c.stop_lift())
        self.assertEqual(c.take_output(), ['STOP', 'LIFT STOP'])

    def test_reconnected_bridge_can_lower_held_load_before_low_init(self):
        c = ready()
        c.receive(feedback(12, 'complete', 'up'), .23)
        self.assertFalse(c.lift.initialized)
        self.assertTrue(c.request_lift('DOWN', .24)[0])
        self.assertEqual(c.take_output(), ['STOP', 'LIFT DOWN 13'])
        c.receive(feedback(13, 'complete', 'down'), 5.24)
        self.assertTrue(c.lift.last_result['success'])
        self.assertFalse(c.lift.initialized)

    def test_disconnect_invalidates_position_and_never_replays(self):
        c = initialized()
        c.request_lift('UP', .3)
        c.take_output()
        c.disconnected('unplugged')
        self.assertFalse(c.lift.last_result['success'])
        self.assertFalse(c.lift.snapshot(.31)['fresh'])
        old_session = c.lift.session_id
        c.begin(.4)
        self.assertNotEqual(c.lift.session_id, old_session)
        c.tick(.4)
        self.assertEqual(c.take_output(), ['ID'])
        self.assertFalse(c.lift.initialized)

    def test_board_restart_and_stale_lift_stream_stop_both(self):
        for restarted in (True, False):
            c = initialized()
            c.request_lift('UP', .3)
            c.take_output()
            c.receive(feedback(2, 'moving', 'up'), .31)
            if restarted:
                c.receive(feedback(boot=43), .4)
                self.assertEqual(c.latched_fault, 'board_restarted')
            else:
                c.receive(IDLE, 1.)  # Wheel telemetry cannot mask missing lift feedback.
                c.tick(1.)
                self.assertEqual(c.latched_fault, 'lift_feedback_timeout')
            self.assertIn('STOP', c.take_output())
            self.assertFalse(c.lift.last_result['success'])

    def test_no_ack_and_board_refusal_are_failures_without_retry(self):
        for refused in (True, False):
            c = initialized()
            c.request_lift('UP', .3)
            c.take_output()
            if refused:
                c.receive('LIFT REFUSED id=2 reason=chassis_not_settled', .31)
            else:
                for i in range(1, 38):
                    now = .3 + i * .2
                    c.receive(IDLE, now)
                    c.receive(feedback(1, 'assumed', 'down'), now)
                    c.tick(now)
                    self.assertNotIn('LIFT UP 2', c.take_output())
            self.assertFalse(c.lift.last_result['success'])
            self.assertIsNone(c.lift.pending)

    def test_wrong_id_cannot_finish_current_request(self):
        c = initialized()
        c.request_lift('UP', .3)
        c.take_output()
        c.receive(feedback(1, 'complete', 'up'), .31)
        self.assertIsNone(c.lift.last_result)
        c.receive(feedback(3, 'moving', 'up'), .32)
        self.assertFalse(c.lift.last_result['success'])
        self.assertIn('STOP', c.take_output())

    def test_parser_rejects_false_physical_feedback_and_wrong_calibration(self):
        row = feedback(2, 'complete', 'up')
        for invalid in [row + ' id=2', row.replace('verified=0', 'verified=1'),
                        row.replace('pulse_us=1200', 'pulse_us=1500'),
                        row.replace('complete=1', 'complete=0'),
                        row.replace('estimate=up', 'estimate=down'),
                        row.replace('duration_ms=5000', 'duration_ms=100'),
                        row.replace('id=2', 'id=-1')]:
            with self.assertRaises(ValueError):
                parse_lift_state(invalid)


if __name__ == '__main__':
    unittest.main()
