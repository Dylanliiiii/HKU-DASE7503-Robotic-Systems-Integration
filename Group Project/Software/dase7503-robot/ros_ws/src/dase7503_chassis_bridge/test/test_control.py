import math
import unittest
from dase7503_chassis_bridge.control import Controller
from dase7503_chassis_bridge.protocol import IDENTITY,encode_velocity,parse_state,wheels_mm_s

IDLE='STATE mv=7400 active=0 fault=0 cmd=0,0,0 t=0,0,0,0 speed=0,0,0,0 s1=0'


def ready(start_enabled=False):
    c=Controller(start_enabled=start_enabled);c.begin(0.);c.tick(0.)
    assert c.take_output()==['ID']
    c.receive(IDENTITY,.01);assert c.take_output()==['STATUS']
    c.receive(IDLE,.02);assert c.take_output()==['STOP','STATUS']
    c.receive(IDLE,.22);c.take_output()
    return c


class ProtocolTests(unittest.TestCase):
    def test_v5_encoder_totals_include_boot_identity_and_reject_partial_packets(self):
        extended=IDLE+' enc=10,-20,30,-40 boot=42 drive_fault=0'
        state=parse_state(extended,5)
        self.assertEqual(state.encoder_counts,(10,-20,30,-40))
        self.assertEqual(state.boot_id,42);self.assertFalse(state.drive_fault)
        self.assertIsNone(parse_state(IDLE,5).encoder_counts)
        for invalid in (extended.replace(' boot=42',''),extended+' boot=42',
                        extended.replace('boot=42','boot=-1'),extended.replace('drive_fault=0','drive_fault=2')):
            with self.assertRaises(ValueError):parse_state(invalid,5)
        with self.assertRaises(ValueError):parse_state(extended,4)

    def test_units_and_port_order(self):
        self.assertEqual(encode_velocity(.06,0.,0.)[0],(60,0,0))
        self.assertEqual(wheels_mm_s((0,60,0)),(-60,60,60,-60))
        self.assertEqual(wheels_mm_s((0,0,350)),(-57.75,-57.75,57.75,57.75))

    def test_combined_quantized_wheels_stay_inside_firmware_envelope(self):
        for x in range(-120,121,20):
            for y in range(-120,121,20):
                for w in range(-700,701,100):
                    wire,scale=encode_velocity(x/1000.,y/1000.,w/1000.)
                    self.assertLessEqual(max(map(abs,wheels_mm_s(wire))),125.+1e-9)
                    self.assertTrue(0.<scale<=1.)
                    for requested,actual in zip((x,y,w),wire):
                        self.assertGreaterEqual(requested*actual,0)
                        self.assertLessEqual(abs(actual-requested*scale),1.+1e-9)

    def test_simulation_speed_is_rejected_by_current_firmware_contract(self):
        for values in [(.55,0.,0.),(0.,-.55,0.),(0.,0.,.701),(math.nan,0.,0.),(math.inf,0.,0.)]:
            with self.assertRaises(ValueError):encode_velocity(*values)

    def test_state_keeps_signed_port_velocities_and_gpio_is_not_lift_state(self):
        s=parse_state(IDLE.replace('speed=0,0,0,0','speed=-59,37,53,-62'))
        self.assertEqual(s.speed_mm_s,(-59.,37.,53.,-62.))
        self.assertEqual(s.s1_gpio_level,0)
        self.assertFalse(s.idle)

    def test_malformed_nonfinite_and_duplicate_state_fields_rejected(self):
        for line in [IDLE+' mv=7400',IDLE.replace('speed=0,0,0,0','speed=nan,0,0,0'),
                     IDLE.replace('cmd=0,0,0','cmd=0,0'),IDLE.replace('active=0','active=2'),
                     IDLE.replace(' s1=0',''),IDLE.replace('cmd=0,0,0','cmd=550,0,0')]:
            with self.assertRaises(ValueError):parse_state(line)


class ControllerTests(unittest.TestCase):
    def test_no_motion_before_identity_idle_enable_and_new_command(self):
        c=Controller();c.begin(0.)
        c.command(.06,0.,0.,.01);c.tick(.02)
        self.assertEqual(c.take_output(),['ID'])
        c=ready();self.assertFalse(c.enabled)
        c.command(.06,0.,0.,.23);c.tick(.24);self.assertEqual(c.take_output(),[])
        self.assertTrue(c.set_enabled(True,.25)[0]);c.tick(.26)
        self.assertEqual(c.take_output(),[])
        c.command(.06,0.,0.,.27);c.tick(.28)
        self.assertEqual(c.take_output(),['V 60 0 0'])

    def test_wrong_identity_never_gets_stop_or_motion(self):
        c=Controller();c.begin(0.);c.receive('DASE7503-PI-KEYS-1 READY',.1)
        self.assertEqual(c.phase,'REJECTED');self.assertTrue(c.latched_fault)
        self.assertEqual(c.take_output(),[])

    def test_command_timeout_stops_without_replay(self):
        c=ready(True);c.command(.06,0.,0.,.23);c.tick(.24);c.take_output()
        c.tick(.46);self.assertIn('STOP',c.take_output())
        c.receive(IDLE,.5);c.tick(.55)
        self.assertFalse(any(x.startswith('V ') for x in c.take_output()))

    def test_invalid_command_clears_previous_nonzero_target(self):
        c=ready(True);c.command(.06,0.,0.,.23);c.tick(.24);c.take_output()
        self.assertFalse(c.command(.55,0.,0.,.25))
        self.assertIn('STOP',c.take_output());c.tick(.26)
        self.assertFalse(any(x.startswith('V ') for x in c.take_output()))

    def test_fresh_commands_cannot_hide_stale_feedback(self):
        c=ready(True);c.command(.06,0.,0.,.23)
        for now in (.3,.4,.5,.6,.7,.8):c.command(.06,0.,0.,now);c.tick(now);c.take_output()
        c.command(.06,0.,0.,.83);c.tick(.84)
        self.assertEqual(c.latched_fault,'feedback_timeout');self.assertFalse(c.enabled)
        self.assertIn('STOP',c.take_output())

    def test_fault_survives_firmware_stop_clearing_and_needs_explicit_recovery(self):
        c=ready(True);c.command(.06,0.,0.,.23);c.tick(.24);c.take_output()
        c.receive('FAULT wheel=2',.25);self.assertIn('STOP',c.take_output())
        c.receive(IDLE,.4)
        self.assertEqual(c.latched_fault,'FAULT wheel=2')
        self.assertFalse(c.set_enabled(True,.41)[0])
        self.assertTrue(c.reset_fault(.42)[0]);self.assertFalse(c.enabled)
        c.take_output();self.assertTrue(c.set_enabled(True,.43)[0]);c.tick(.44)
        self.assertFalse(any(x.startswith('V ') for x in c.take_output()))

    def test_startup_board_fault_is_seen_before_stop_clears_it(self):
        c=Controller(start_enabled=True);c.begin(0.);c.receive(IDENTITY,.01);c.take_output()
        c.receive(IDLE.replace('fault=0','fault=1'),.02)
        self.assertEqual(c.latched_fault,'board_fault')
        c.take_output();c.receive(IDLE,.22)
        self.assertFalse(c.enabled)

    def test_reconnection_cannot_reenable_or_replay_velocity(self):
        c=ready(True);c.command(.06,0.,0.,.23);c.tick(.24);c.take_output()
        c.disconnected('unplugged');c.begin(1.)
        c.receive(IDENTITY,1.01);c.receive(IDLE,1.02);c.receive(IDLE,1.22);c.tick(1.23)
        self.assertFalse(c.enabled);self.assertEqual(c.latched_fault,'unplugged')
        self.assertFalse(any(x.startswith('V ') for x in c.take_output()))

    def test_disable_cancels_buffered_velocity(self):
        c=ready(True);c.command(.06,0.,0.,.23);c.set_enabled(False,.24);c.tick(.25)
        self.assertIn('STOP',c.take_output());self.assertIsNone(c.target)

    def test_bad_state_still_blocks_motion(self):
        c=ready(True);c.receive('STATE mv=bad',.3)
        self.assertTrue(c.latched_fault);self.assertFalse(c.enabled)

    def test_voltage_is_telemetry_without_start_run_or_reset_gate(self):
        for mv in (6400,6000,0):
            with self.subTest(mv=mv):
                row=IDLE.replace('mv=7400',f'mv={mv}')
                c=ready();c.receive(row,.3)
                self.assertEqual(c.state.battery_mv,mv)
                self.assertTrue(c.set_enabled(True,.31)[0])
                self.assertTrue(c.command(.06,0.,0.,.32))
                c.tick(.33)
                self.assertIn('V 60 0 0',c.take_output())
                c.receive(row.replace('active=0','active=1'),.34)
                self.assertFalse(c.latched_fault);self.assertTrue(c.enabled)
                c.fault('test_fault');c.take_output()
                c.receive(row,.35)
                self.assertTrue(c.reset_fault(.36)[0]);self.assertFalse(c.enabled)

    def test_feedback_chatter_does_not_refresh_watchdog(self):
        c=ready(True);c.receive('PLAN 0 0 0 -> 0 0 0 0',.7);c.tick(.83)
        self.assertEqual(c.latched_fault,'feedback_timeout')

    def test_disable_accepts_delayed_active_feedback_without_replaying_velocity(self):
        active=IDLE.replace('active=0','active=1').replace('cmd=0,0,0','cmd=60,0,0')
        c=ready(True)
        self.assertTrue(c.command(.06,0.,0.,.23));c.tick(.24)
        self.assertIn('V 60 0 0',c.take_output())
        c.receive(active,.25)
        self.assertTrue(c.set_enabled(False,.26)[0])
        # A pre-STOP sample arrives before the queued STOP is flushed.
        c.receive(active,.27)
        self.assertEqual(c.latched_fault,'')
        self.assertFalse(c.state.idle)
        self.assertFalse(c.enabled)
        self.assertFalse(c.command(.06,0.,0.,.28))
        c.tick(.29)
        output=c.take_output()
        self.assertIn('STOP',output)
        self.assertFalse(any(line.startswith('V ') for line in output))
        c.receive(IDLE,.30);c.tick(.31)
        self.assertTrue(c.state.idle)
        self.assertEqual(c.latched_fault,'')
        self.assertFalse(c.enabled)
        self.assertFalse(any(line.startswith('V ') for line in c.take_output()))

    def test_actual_fault_in_delayed_active_feedback_still_latches(self):
        c=ready()
        c.receive(IDLE.replace('active=0','active=1').replace('fault=0','fault=1'),.3)
        self.assertEqual(c.latched_fault,'board_fault')
        self.assertFalse(c.enabled)


if __name__=='__main__':unittest.main()
