"""Independent full-operator behavior; guarded defaults remain separately tested."""
import ast
from pathlib import Path
from concurrent.futures import Future
from dataclasses import replace
import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from dase7503_chassis_bridge.control import Controller
from dase7503_chassis_bridge.lift_client import LiftClient, LiftError
from dase7503_chassis_bridge.odometry_state import OdometryState, METRES_PER_COUNT
from test_lift import initialized, feedback, IDLE
from test_lift_client import FakeNode
from test_odometry_state import sample, ns


class OperatorNodeConstructionTests(unittest.TestCase):
    def test_bridge_node_wires_operator_parameter_without_changing_timer_cadence(self):
        class NodeStub:
            def __init__(self, name):
                self.parameters = {'use_sim_time': False, 'operator_control': True, 'firmware_version': 5}
                self.periods = []
            def declare_parameter(self, name, value, *args):
                self.parameters.setdefault(name, value)
            def get_parameter(self, name):
                return SimpleNamespace(value=self.parameters[name])
            def create_publisher(self, *args):return object()
            def create_subscription(self, *args):pass
            def create_service(self, *args):pass
            def create_timer(self, period, callback):self.periods.append(period)
            def get_logger(self):return SimpleNamespace(info=lambda *args: None)
        source = Path(__file__).parents[1]/'dase7503_chassis_bridge/ros_node.py'
        tree = ast.parse(source.read_text())
        cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'ChassisBridge')
        environment = dict(Node=NodeStub, Controller=Controller, math=__import__('math'),
            ParameterDescriptor=lambda **kwargs: None, QoSProfile=lambda **kwargs: None,
            qos_profile_sensor_data=object(), HistoryPolicy=SimpleNamespace(KEEP_LAST=1),
            ReliabilityPolicy=SimpleNamespace(RELIABLE=1), String=object, DiagnosticArray=object,
            TwistStamped=object, Twist=object, Trigger=object, SetBool=object)
        exec(compile(ast.Module(body=[cls], type_ignores=[]), str(source), 'exec'), environment)
        node = environment['ChassisBridge']()
        self.assertTrue(node.controller.operator_control)
        self.assertTrue(node.controller.lift.operator_control)
        self.assertEqual(node.periods, [.05, .2])


class OperatorBridgeTests(unittest.TestCase):
    def test_old_feedback_does_not_latch_but_expired_velocity_stops_without_replay(self):
        c = initialized(operator_control=True)
        self.assertTrue(c.set_enabled(True, 100.)[0])
        self.assertTrue(c.command(.1, 0., 0., 100.01))
        c.tick(100.02)
        self.assertIn('V 100 0 0', c.take_output())
        self.assertFalse(c.latched_fault)
        self.assertFalse(c.lift.snapshot(100.02)['fresh'])
        c.tick(100.5)
        self.assertIn('STOP', c.take_output())
        self.assertFalse(c.latched_fault)
        c.tick(101.)
        self.assertFalse(any(x.startswith('V ') for x in c.take_output()))
        self.assertTrue(c.command(.1, 0., 0., 101.01))
        c.tick(101.02)
        self.assertIn('V 100 0 0', c.take_output())

    def test_pending_lift_survives_time_gap_and_finishes_only_on_board_result(self):
        c = initialized(operator_control=True)
        self.assertTrue(c.request_lift('UP', .3)[0])
        self.assertIn('LIFT UP 2', c.take_output())
        c.tick(120.)
        output = c.take_output()
        self.assertFalse(c.latched_fault)
        self.assertIsNotNone(c.lift.pending)
        self.assertNotIn('STOP', output)
        self.assertFalse(any(x.startswith('LIFT UP ') for x in output))
        c.receive(feedback(2, 'complete', 'up'), 120.1)
        self.assertTrue(c.lift.last_result['success'])
        self.assertTrue(c.lift.last_result['command_completed'])
        self.assertIsNone(c.lift.pending)

    def test_actual_board_refusal_is_not_retried(self):
        c = initialized(operator_control=True)
        c.request_lift('UP', .3); c.take_output()
        c.receive('LIFT REFUSED id=2 reason=output_failed', 20.)
        self.assertFalse(c.lift.last_result['success'])
        self.assertEqual(c.lift.last_result['reason'], 'output_failed')
        c.tick(21.)
        self.assertFalse(any(x.startswith('LIFT UP ') for x in c.take_output()))

    def test_actual_disconnect_and_wheel_fault_still_reported(self):
        c = initialized(operator_control=True)
        c.receive('FAULT wheel=1', 10.)
        self.assertEqual(c.latched_fault, 'FAULT wheel=1')
        c = initialized(operator_control=True)
        c.disconnected('serial_read_failed: disconnected')
        self.assertEqual(c.phase, 'DISCONNECTED')
        self.assertIn('serial_read_failed', c.latched_fault)

    def test_identity_wait_has_no_operator_deadline(self):
        c = Controller(firmware_version=5, operator_control=True)
        c.begin(0.); c.tick(120.)
        self.assertEqual(c.phase, 'IDENTIFYING')
        self.assertFalse(c.latched_fault)
        self.assertIn('ID', c.take_output())


class OperatorOdometryTests(unittest.TestCase):
    def test_long_gap_stale_receipt_and_clock_change_keep_encoder_distance(self):
        odom = OdometryState(operator_control=True)
        self.assertTrue(odom.accept(sample(0), ns(0)))
        odom.check_gap(ns(20))
        self.assertFalse(odom.paused)
        delayed = replace(sample(20., 5000, False), wall=1)
        self.assertTrue(odom.accept(delayed, ns(30.)))
        self.assertFalse(odom.failed)
        self.assertAlmostEqual(odom.x, 5000*METRES_PER_COUNT)
        self.assertTrue(odom.accept(sample(20.1, 5010, False), ns(30.1)))
        self.assertAlmostEqual(odom.x, 5010*METRES_PER_COUNT)

    def test_large_finite_encoder_delta_and_sub_2ms_packet_are_integrated(self):
        odom = OdometryState(operator_control=True)
        self.assertTrue(odom.accept(sample(0, idle=False), ns(0)))
        self.assertTrue(odom.accept(sample(.001, 100000, False), ns(.001)))
        self.assertFalse(odom.failed)
        self.assertAlmostEqual(odom.x, 100000*METRES_PER_COUNT)

    def test_missing_or_out_of_order_sample_does_not_poison_next_valid_counts(self):
        odom = OdometryState(operator_control=True)
        odom.accept(sample(1., 100), ns(1.))
        self.assertFalse(odom.accept(sample(1.1, legacy=True), ns(1.1)))
        self.assertFalse(odom.failed)
        self.assertFalse(odom.accept(sample(.9, 90), ns(1.2)))
        self.assertFalse(odom.failed)
        self.assertTrue(odom.accept(sample(1.3, 130), ns(1.3)))
        self.assertAlmostEqual(odom.x, 30*METRES_PER_COUNT)

    def test_real_restart_does_not_integrate_across_reset_counts(self):
        odom = OdometryState(operator_control=True)
        odom.accept(sample(0), ns(0))
        odom.accept(sample(.1, 100, False), ns(.1))
        previous = odom.x
        self.assertFalse(odom.accept(sample(.2, 0, boot=43), ns(.2)))
        self.assertTrue(odom.failed)
        self.assertIn('restarted', odom.reason)
        self.assertEqual(odom.x, previous)


class OperatorLiftClientTests(unittest.TestCase):
    def make_client(self):
        modules = {'rclpy.task': SimpleNamespace(Future=Future),
                   'std_msgs.msg': SimpleNamespace(String=object),
                   'std_srvs.srv': SimpleNamespace(Trigger=SimpleNamespace(Request=object))}
        with patch.dict('sys.modules', modules):
            return LiftClient(FakeNode(), operator_control=True)

    def test_old_status_and_elapsed_deadline_do_not_fail_pending_result(self):
        clock = SimpleNamespace(now=100.)
        with patch('dase7503_chassis_bridge.lift_client.time.monotonic', lambda: clock.now):
            client = self.make_client()
            future = client.raise_platform()
            ticket = dict(session_id='a', boot_id=42, request_id=2, operation='UP')
            client._clients['UP'].calls[-1].set_result(SimpleNamespace(success=True, message=json.dumps(ticket)))
            client._on_state(SimpleNamespace(data=json.dumps(dict(session_id='a', fresh=False,
                position_verified=False, board={'boot':42}, results=[]))))
            clock.now = 300.
            client._tick()
            self.assertFalse(future.done())
            self.assertEqual(client._chassis_stop.calls, [])
            result = dict(**ticket, success=True, command_completed=True, estimated_position='up',
                          position_verified=False, source='timed')
            client._on_state(SimpleNamespace(data=json.dumps(dict(session_id='a', fresh=False,
                position_verified=False, board={'boot':42}, results=[result]))))
            self.assertEqual(future.result().estimated_position, 'up')
            self.assertEqual(len(client._clients['UP'].calls), 1)

    def test_operator_does_not_accept_result_from_rebooted_board(self):
        client = self.make_client()
        future = client.raise_platform()
        ticket = dict(session_id='a', boot_id=42, request_id=2, operation='UP')
        client._clients['UP'].calls[-1].set_result(SimpleNamespace(success=True, message=json.dumps(ticket)))
        client._on_state(SimpleNamespace(data=json.dumps(dict(session_id='a', fresh=True,
            position_verified=False, board={'boot':43}, results=[]))))
        with self.assertRaisesRegex(LiftError, 'restarted'):
            future.result()


if __name__ == '__main__':
    unittest.main()
