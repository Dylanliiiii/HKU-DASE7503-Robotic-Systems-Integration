"""Exercise actual mission methods without needing ROS on the Mac."""
import ast
import math
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock
from decision.cargo_scene import reorient_loaded_base


def mission_class():
    source = Path(__file__).parents[1]/'decision/mission.py'
    tree = ast.parse(source.read_text())
    classes = [n for n in tree.body if isinstance(n, ast.ClassDef)]
    env = {'Node': object, 'math': math, 'time': SimpleNamespace(monotonic=lambda: 1000.),
           'reorient_loaded_base': reorient_loaded_base,
           'datetime': datetime, 'timezone': timezone, 'print': Mock(),
           'rclpy': SimpleNamespace(spin_once=Mock()), 'Twist': Mock,
           'Trigger': SimpleNamespace(Request=lambda: None),
           'rack_target': lambda rack: ('RACK'+rack['rack'], rack['rack']),
           'MOTOR_INPUT': '/mission/cmd_vel', 'CANDIDATE': '/navigation/cmd_vel_candidate'}
    exec(compile(ast.Module(body=classes, type_ignores=[]), str(source), 'exec'), env)
    return env['Mission'], env


class OperatorControlTests(unittest.TestCase):
    def setUp(self):
        self.cls, self.env = mission_class()
        self.node = self.cls.__new__(self.cls)
        self.node.args = SimpleNamespace(operator_control=True, navigation_only=True)
        self.node.bridge = {'phase': 'READY', 'latched_fault': '',
                            'firmware': 'DASE7503-PI-KEYS-5 READY'}
        self.node.wheels = {'fault': False}
        self.node.received = {}
        self.node.drive_error = None
        self.node.pose = lambda: None
        self.node.localization_ok = False

    def test_operator_does_not_cancel_for_missing_soft_feedback(self):
        self.assertIsNone(self.node.health_problem())
        self.node.args.operator_control = False
        self.assertIn('feedback missing or stale', self.node.health_problem())

    def test_real_board_fault_still_interrupts(self):
        self.node.bridge['latched_fault'] = 'FAULT wheel=1'
        self.assertIn('fault', self.node.health_problem())
        with self.assertRaisesRegex(RuntimeError, 'fault'):
            self.node.wait_for(lambda: False, 0, 'unused')

    def test_chassis_failure_reason_names_the_trigger(self):
        self.node.bridge['phase'] = 'DISCONNECTED'
        self.assertIn('DISCONNECTED', self.node.health_problem())
        self.node.bridge['latched_fault'] = 'serial_read_failed: unplugged'
        self.assertIn('serial_read_failed: unplugged', self.node.health_problem())
        self.node.bridge.update(phase='READY', latched_fault='', firmware='other')
        self.assertIn('identity mismatch', self.node.health_problem())
        self.node.bridge['firmware'] = 'DASE7503-PI-KEYS-5 READY'
        self.node.wheels.update(fault=True, drive_fault=True)
        self.assertIn('drive_fault=True', self.node.health_problem())

    def test_abort_snapshot_preserves_failure_before_stop_feedback(self):
        self.node.bridge['latched_fault'] = 'FAULT wheel=1'
        self.node.wheels.update(fault=True, active=True)
        self.node.lift = SimpleNamespace(get_status=lambda: {'fresh': True, 'busy': False})
        snapshot = self.node.diagnostic_snapshot()
        self.node.bridge['latched_fault'] = ''
        self.node.wheels.update(fault=False, active=False)
        self.assertEqual(snapshot['bridge']['latched_fault'], 'FAULT wheel=1')
        self.assertTrue(snapshot['wheels']['fault'])
        self.assertTrue(snapshot['wheels']['active'])
        self.assertEqual(snapshot['lift'], {'fresh': True, 'busy': False})

    def test_zero_deadline_waits_despite_elapsed_time(self):
        ticks = iter([0., 10000., 20000., 30000.])
        self.env['time'].monotonic = lambda: next(ticks)
        self.node.health_problem = lambda: None
        condition = Mock(side_effect=[False, False, True])
        self.node.wait_for(condition, 0, 'must not time out')
        self.assertEqual(condition.call_count, 3)

    def test_operator_settle_does_not_wait_for_wheel_confirmation(self):
        self.node.wait_for = Mock()
        self.node.idle = Mock(return_value=False)
        self.node.settle()
        self.node.wait_for.assert_not_called()
        self.node.idle.assert_not_called()

    def test_lift_request_is_sent_once_without_extra_stop_wait(self):
        self.node.event = Mock()
        self.node.settle = Mock()
        self.node.wait_for = Mock()
        request = Mock(return_value=object())
        self.node.result = Mock(side_effect=RuntimeError('lift_request_rejected: chassis_not_settled'))
        with self.assertRaisesRegex(RuntimeError, 'chassis_not_settled'):
            self.node.run_lift('UP', request, 'up', True)
        request.assert_called_once_with()
        self.node.settle.assert_not_called()
        self.node.wait_for.assert_not_called()
        self.assertFalse(any(c.args[0] == 'LIFT_CONFIRMED' for c in self.node.event.call_args_list))

    def test_goal_yaw_rpc_reads_and_restores_real_double_parameter(self):
        make = lambda **kwargs: SimpleNamespace(**kwargs)
        self.env.update(GetParameters=SimpleNamespace(Request=make), SetParameters=SimpleNamespace(Request=make),
                        Parameter=make, ParameterValue=make, ParameterType=SimpleNamespace(PARAMETER_DOUBLE=3))
        client = SimpleNamespace(wait_for_service=Mock(return_value=True), call_async=Mock(return_value=object()))
        self.node.create_client = Mock(return_value=client)
        self.node.destroy_client = Mock()
        self.node.result = Mock(side_effect=[SimpleNamespace(values=[make(type=3, double_value=.19)]),
                                            SimpleNamespace(results=[make(successful=True, reason='')])])
        self.assertEqual(self.node.goal_yaw_tolerance(), .19)
        self.node.goal_yaw_tolerance(.19)
        self.assertEqual(self.node.create_client.call_args_list[0].args[1], '/controller_server/get_parameters')
        self.assertEqual(self.node.create_client.call_args_list[1].args[1], '/controller_server/set_parameters')
        self.assertEqual(client.call_async.call_args_list[0].args[0].names, ['goal_checker.yaw_goal_tolerance'])
        written = client.call_async.call_args_list[1].args[0].parameters[0]
        self.assertEqual(written.name, 'goal_checker.yaw_goal_tolerance')
        self.assertEqual(written.value.double_value, .19)
        self.assertEqual(self.node.result.call_args.args[1], 0)
        self.assertFalse(self.node.result.call_args.kwargs['check'])
        self.node.destroy_client.assert_not_called()

    def test_goal_yaw_rpc_reports_parameter_refusal_and_retains_client(self):
        make = lambda **kwargs: SimpleNamespace(**kwargs)
        self.env.update(GetParameters=SimpleNamespace(Request=make), SetParameters=SimpleNamespace(Request=make),
                        Parameter=make, ParameterValue=make, ParameterType=SimpleNamespace(PARAMETER_DOUBLE=3))
        client = SimpleNamespace(wait_for_service=Mock(return_value=True), call_async=Mock(return_value=object()))
        self.node.create_client = Mock(return_value=client)
        self.node.destroy_client = Mock()
        self.node.result = Mock(return_value=SimpleNamespace(results=[make(successful=False, reason='read only')]))
        with self.assertRaisesRegex(RuntimeError, 'read only'):
            self.node.goal_yaw_tolerance(math.pi)
        self.node.destroy_client.assert_not_called()

    def test_drop_approach_relaxes_only_yaw_and_restores_actual_previous_value(self):
        self.node.goal_yaw_tolerance = Mock(side_effect=[.23, math.pi, .23])
        self.node.event = Mock()
        self.node.halt = Mock()
        self.node.navigate_with_feedback = Mock(return_value='arrived')
        goal = [2.42, -.4, 0.]
        self.assertEqual(self.node.navigate('drop_approach', goal), 'arrived')
        self.assertEqual([c.args for c in self.node.goal_yaw_tolerance.call_args_list],
                         [(), (math.pi,), (.23,)])
        self.node.navigate_with_feedback.assert_called_once_with('drop_approach', goal, False)
        self.node.halt.assert_not_called()
        self.assertEqual(self.node.event.call_args.args[0], 'GOAL_YAW_RESTORED')

    def test_drop_approach_failure_stops_then_restores_without_retry(self):
        calls = []
        def tolerance(value=None):
            calls.append(('parameter', value))
            return .17 if value is None else value
        self.node.goal_yaw_tolerance = tolerance
        self.node.event = Mock()
        self.node.halt = lambda: calls.append(('stop', None))
        self.node.navigate_with_feedback = Mock(side_effect=RuntimeError('Nav2 failed drop'))
        with self.assertRaisesRegex(RuntimeError, 'Nav2 failed drop'):
            self.node.navigate('drop_approach', [2.42, -.4, 0.])
        self.assertEqual(calls, [('parameter', None), ('parameter', math.pi), ('stop', None), ('parameter', .17)])
        self.node.navigate_with_feedback.assert_called_once()

    def test_failed_yaw_override_does_not_start_navigation_and_still_restores(self):
        self.node.goal_yaw_tolerance = Mock(side_effect=[.08, RuntimeError('parameter refused'), .08])
        self.node.event = Mock()
        self.node.halt = Mock()
        self.node.navigate_with_feedback = Mock()
        with self.assertRaisesRegex(RuntimeError, 'parameter refused'):
            self.node.navigate('drop_approach', [2.42, -.4, 0.])
        self.node.navigate_with_feedback.assert_not_called()
        self.node.halt.assert_called_once()
        self.assertEqual(self.node.goal_yaw_tolerance.call_args.args, (.08,))

    def test_failed_yaw_restore_stops_before_next_stage(self):
        self.node.goal_yaw_tolerance = Mock(side_effect=[.08, math.pi, RuntimeError('restore refused')])
        self.node.event = Mock()
        self.node.halt = Mock()
        self.node.navigate_with_feedback = Mock()
        with self.assertRaisesRegex(RuntimeError, 'restore refused'):
            self.node.navigate('drop_approach', [2.42, -.4, 0.])
        self.node.halt.assert_called_once()

    def test_nonhandoff_legs_keep_original_nav2_heading_behavior(self):
        self.node.goal_yaw_tolerance = Mock()
        self.node.navigate_with_feedback = Mock()
        self.node.align_heading = Mock()
        for leg in ('exit', 'approach', 'return_to_start'):
            self.node.navigate(leg, [1., 0., 0.])
        self.node.goal_yaw_tolerance.assert_not_called()
        self.node.align_heading.assert_not_called()
        self.assertEqual(self.node.navigate_with_feedback.call_count, 3)

    def test_scan_and_end_restore_nav2_tolerance_before_turning_for_qr(self):
        for leg in ('scan', 'end'):
            with self.subTest(leg=leg):
                calls = []
                def tolerance(value=None):
                    calls.append(('parameter', value))
                    return .17 if value is None else value
                self.node.goal_yaw_tolerance = tolerance
                self.node.event = Mock()
                self.node.halt = Mock()
                self.node.navigate_with_feedback = lambda *args: calls.append(('position', args[0]))
                self.node.align_heading = lambda *args: calls.append(('heading', args[0]))
                self.node.navigate(leg, [.466, -.375, 0.])
                self.assertEqual(calls, [('parameter', None), ('parameter', math.pi),
                                         ('position', leg), ('parameter', .17), ('heading', leg)])
                self.node.halt.assert_not_called()

    def test_scan_failure_restores_tolerance_and_never_starts_local_turn(self):
        self.node.goal_yaw_tolerance = Mock(side_effect=[.08, math.pi, .08])
        self.node.event = Mock()
        self.node.halt = Mock()
        self.node.navigate_with_feedback = Mock(side_effect=RuntimeError('Nav2 failed scan'))
        self.node.align_heading = Mock()
        with self.assertRaisesRegex(RuntimeError, 'failed scan'):
            self.node.navigate('scan', [1., 0., 0.])
        self.node.halt.assert_called_once()
        self.node.align_heading.assert_not_called()
        self.assertEqual(self.node.goal_yaw_tolerance.call_args.args, (.08,))

    def test_failed_local_turn_stops_without_navigation_or_turn_retry(self):
        self.node.goal_yaw_tolerance = Mock(side_effect=[.08, math.pi, .08])
        self.node.event = Mock()
        self.node.halt = Mock()
        self.node.navigate_with_feedback = Mock()
        self.node.align_heading = Mock(side_effect=RuntimeError('Board reported fault'))
        with self.assertRaisesRegex(RuntimeError, 'Board reported fault'):
            self.node.navigate('end', [1., 0., 0.])
        self.node.halt.assert_called_once()
        self.node.navigate_with_feedback.assert_called_once()
        self.node.align_heading.assert_called_once()

    def test_heading_handoff_converts_map_yaw_and_never_translates_on_odom_xy_drift(self):
        from decision.docking import StraightDock, anchor_target
        make = lambda **kwargs: SimpleNamespace(**kwargs)
        self.env.update(StraightDock=StraightDock, anchor_target=anchor_target,
                        Twist=lambda: make(linear=make(x=0., y=0.), angular=make(z=0.)))
        self.node.args.linear_speed, self.node.args.angular_speed = .30, 1.2
        self.node.goal = self.node.goal_request = None
        self.node.wait_for = Mock()
        self.node.pose = lambda: (1., 2., .2)
        self.node.odom_pose = (4., 5., -.7)
        self.node.odom_sequence = 0
        self.node.event = Mock()
        self.node.publish_stop_velocity = Mock()
        self.node.set_enabled = Mock()
        self.node.settle = Mock()
        self.node.dock_velocity = make(publish=Mock())
        poses = iter([(4.1, 5.2, -.55), (4.2, 5.1, -.41)])
        def spin(*args, **kwargs):
            self.node.odom_pose = next(poses)
            self.node.odom_sequence += 1
        self.env['rclpy'].spin_once = spin
        self.node.align_heading('scan', [123., -45., .5])
        commands = [call.args[0] for call in self.node.dock_velocity.publish.call_args_list]
        self.assertEqual(len(commands), 2)
        self.assertTrue(all((cmd.linear.x, cmd.linear.y) == (0., 0.) for cmd in commands))
        self.assertGreater(commands[0].angular.z, 0.)
        self.assertLessEqual(commands[0].angular.z, .30)
        self.assertEqual(commands[1].angular.z, 0.)
        self.assertEqual([c.args[0] for c in self.node.set_enabled.call_args_list], [True, False])
        self.assertFalse(self.node.moving)
        self.assertEqual(self.node.event.call_args.args[0], 'HEADING_ARRIVED_STOPPED')

    def test_operator_navigation_failure_is_not_retried(self):
        self.node.args.feedback_retries = 2
        for error in (RuntimeError('Nav2 failed scan'), self.env['FeedbackUnavailable']('feedback missing or stale')):
            with self.subTest(error=error):
                self.node.navigate_once = Mock(side_effect=error)
                self.node.recover_feedback = Mock()
                with self.assertRaises(type(error)):
                    self.node.navigate_with_feedback('scan', [1., 0., 0.])
                self.node.navigate_once.assert_called_once_with('scan', [1., 0., 0.], False)
                self.node.recover_feedback.assert_not_called()

    def test_explicit_deadline_still_supported(self):
        self.env['time'].monotonic = Mock(side_effect=[0., 2.])
        with self.assertRaisesRegex(TimeoutError, 'explicit deadline'):
            self.node.wait_for(lambda: False, 1, 'explicit deadline')

    def test_operator_does_not_forward_candidate_commands(self):
        self.node.velocity = Mock()
        self.node.on_velocity(object())
        self.node.velocity.publish.assert_not_called()

    def test_ctrl_c_stop_precedes_goal_cancellation_without_velocity_publisher(self):
        calls = []
        self.node.owns_chassis = True
        self.node.velocity = None
        self.node.stop = SimpleNamespace(service_is_ready=lambda: True,
            call_async=lambda request: calls.append('board_stop'))
        self.node.goal_request = None
        self.node.goal = SimpleNamespace(accepted=True, cancel_goal_async=lambda: calls.append('cancel_goal'))
        self.node.result = lambda *args: None
        self.node.halt()
        self.assertEqual(calls, ['board_stop', 'cancel_goal'])
        self.assertFalse(self.node.moving)

    def test_navigation_only_has_no_lift_and_returns_to_actual_start(self):
        self.node.wait_for = Mock()
        self.node.set_enabled = Mock()
        self.node.settle = Mock()
        self.node.event = Mock()
        self.node.pose = lambda: (.2, -.1, 2.4)
        self.node.run_lift = Mock()
        self.node.lift = SimpleNamespace(begin_task=Mock())
        self.node.scan_code = Mock()
        self.node.navigate = Mock()
        self.node.run({'racks': [{'rack': 'D', 'scan': [-.4, .2, 1.6]}]})
        self.node.run_lift.assert_not_called()
        self.assertEqual([c.args[0] for c in self.node.scan_code.call_args_list], ['START', 'RACKD', 'START'])
        self.assertEqual(self.node.navigate.call_args_list[-1].args, ('return_to_start', (.2, -.1, 2.4)))

    def test_complete_carry_uses_abcd_and_docking_not_nav2_beneath_racks(self):
        self.node.args.navigation_only = False
        self.node.wait_for = Mock()
        self.node.set_enabled = Mock()
        self.node.settle = Mock()
        self.node.event = Mock()
        self.node.pose = lambda: (0., 0., 0.)
        self.node.run_lift = Mock()
        self.node.lift = SimpleNamespace(begin_task=Mock(), raise_platform=Mock(), lower_platform=Mock())
        self.node.scan_code = Mock()
        self.node.navigate = Mock()
        self.node.dock = Mock()
        self.node.pickup = Mock(return_value=(.01, 0., 0.))
        racks = [dict(rack=letter, scan=[0., 0., 0.], pickup=[.4, 0., 0.],
                      drop_approach=[1., 0., 0.], drop=[1.03, 0., 0.], exit=[.75, 0., 0.])
                 for letter in 'DCBA']
        self.node.run({'racks': racks, 'end': [2., 0., 0.]})
        self.assertEqual([c.args[0] for c in self.node.scan_code.call_args_list],
                         ['START', 'RACKA', 'RACKB', 'RACKC', 'RACKD', 'END'])
        self.assertEqual([c.args[0] for c in self.node.dock.call_args_list], ['drop', 'exit']*4)
        self.assertEqual([c.args[0]['rack'] for c in self.node.pickup.call_args_list], list('ABCD'))
        self.assertEqual([c.args[0] for c in self.node.navigate.call_args_list], ['scan', 'drop_approach']*4+['end'])
        self.assertEqual([c.args[0] for c in self.node.run_lift.call_args_list], ['INIT']+['UP', 'DOWN']*4)

    def test_explicit_qr_skip_records_choice_without_fabricated_observation(self):
        self.node.args.skip_qr = True
        self.node.event = Mock()
        self.node.wait_for = Mock()
        self.node.qr = object()
        self.node.qr_latest = object()
        self.node.scan_code('RACKA')
        self.node.wait_for.assert_not_called()
        self.node.event.assert_called_once_with('QR_SKIPPED', expected='RACKA', reason='operator_request')
        self.assertIsNone(self.node.qr)
        self.assertIsNone(self.node.qr_expected)
        self.assertIsNone(self.node.qr_latest)

    def test_central_route_finishes_scan_approach_before_qr_and_exit_before_sideways(self):
        self.node.args.navigation_only = False
        self.node.wait_for = Mock()
        self.node.set_enabled = Mock()
        self.node.settle = Mock()
        self.node.event = Mock()
        self.node.pose = lambda: (0., 0., 0.)
        self.node.lift = SimpleNamespace(begin_task=Mock(), raise_platform=Mock(), lower_platform=Mock())
        sequence = Mock()
        for method in ('navigate', 'dock', 'scan_code', 'run_lift', 'pickup'):
            callback = Mock(return_value=(.01, 0., 0.) if method == 'pickup' else None)
            setattr(self.node, method, callback)
            sequence.attach_mock(callback, method)
        center=[1.2,.1,0.]
        racks=[dict(rack=letter, scan_approach=[.45,.1,0.], scan_shift=[.45,.6,0.],
                    scan=[.292,.6,0.], pickup=[.772,.6,0.], drop_approach=[1.8,.25,0.],
                    drop=[2.1,.25,0.], exit=[1.74,.25,0.], exit_clear=[1.74,.1,0.])
               for letter in 'DCBA']
        end=[1.64,.179,.96]
        self.node.run({'racks':racks, 'transit_center':center, 'end':end, 'end_scan_refine':True})
        actions=[(item[0], item.args[0]['rack'] if item[0]=='pickup' else item.args[0])
                 for item in sequence.mock_calls]
        expected=[('run_lift','INIT'),('scan_code','START')]
        for letter in 'ABCD':
            expected += [('navigate','transit'),('navigate','scan_approach'),
                         ('dock','scan_stage'),('dock','scan_shift'),('dock','scan'),
                         ('scan_code','RACK'+letter),('pickup',letter),('run_lift','UP'),
                         ('navigate','transit'),('navigate','drop_approach'),
                         ('dock','drop'),('run_lift','DOWN'),('dock','exit'),('dock','exit_clear')]
        expected += [('navigate','transit'),('navigate','end'),('dock','end_scan'),('scan_code','END')]
        self.assertEqual(actions,expected)
        self.assertEqual(self.node.dock.call_args_list[-1].args, ('end_scan',end))

    def test_transit_heading_is_deferred_to_open_aisle_alignment(self):
        for leg in ('transit','scan_approach'):
            with self.subTest(leg=leg):
                self.node.goal_yaw_tolerance=Mock(side_effect=[.08, math.pi, .08])
                self.node.navigate_with_feedback=Mock()
                self.node.align_heading=Mock()
                self.node.event=Mock()
                self.node.navigate(leg,[1.2,.1,0.])
                self.node.navigate_with_feedback.assert_called_once_with(leg,[1.2,.1,0.],False)
                self.node.align_heading.assert_not_called()
                self.assertEqual([c.args for c in self.node.goal_yaw_tolerance.call_args_list],
                                 [(),(math.pi,),(.08,)])

    def test_resume_a_skips_start_and_first_scan_navigation_then_carries_abcd(self):
        self.node.args.navigation_only = False
        self.node.args.resume_rack = 'A'
        self.node.args.skip_qr = True
        self.node.wait_for = Mock()
        self.node.set_enabled = Mock()
        self.node.settle = Mock()
        self.node.event = Mock()
        self.node.pose = lambda: (1.178, .465, 0.)
        self.node.run_lift = Mock()
        self.node.lift = SimpleNamespace(begin_task=Mock(), raise_platform=Mock(), lower_platform=Mock())
        self.node.navigate = Mock()
        self.node.dock = Mock()
        self.node.pickup = Mock(return_value=(.01, 0., 0.))
        racks = [dict(rack=letter, scan=[i, 0., 0.], pickup=[i+.4, 0., 0.],
                      drop_approach=[1., i, 0.], drop=[1.03, i, 0.], exit=[.75, i, 0.],
                      approach=[[i-.1, 0., 0.]]) for i, letter in enumerate('DCBA')]
        self.node.run({'racks': racks, 'end': [2., 0., 0.]})
        expected_navigation = ['drop_approach']+['approach', 'scan', 'drop_approach']*3+['end']
        self.assertEqual([c.args[0] for c in self.node.navigate.call_args_list], expected_navigation)
        self.assertEqual([c.args[0] for c in self.node.dock.call_args_list], ['drop', 'exit']*4)
        self.assertEqual([c.args[0]['rack'] for c in self.node.pickup.call_args_list], list('ABCD'))
        self.assertEqual([c.args[0] for c in self.node.run_lift.call_args_list], ['INIT']+['UP', 'DOWN']*4)
        events = self.node.event.call_args_list
        skipped = [c.kwargs['expected'] for c in events if c.args[0] == 'QR_SKIPPED']
        self.assertEqual(skipped, ['RACKA', 'RACKB', 'RACKC', 'RACKD', 'END'])
        self.assertFalse(any(c.args[0] == 'QR_SAVED' for c in events))
        self.assertTrue(any(c.args[0] == 'MISSION_RESUMED' for c in events))
        self.assertTrue(events[-1].kwargs['qr_skipped'])

    def test_resume_rejects_later_rack_without_reconstructed_cargo_scene(self):
        self.node.args.resume_rack = 'B'
        self.node.args.navigation_only = False
        with self.assertRaisesRegex(ValueError, 'only A before any pickup'):
            self.node.run({'racks': [{'rack': c} for c in 'ABCD']})

    def test_scan_stage_does_not_reuse_prior_qr_sighting(self):
        self.node.args.feedback_retries = 0
        self.node.args.qr_timeout = 0
        self.node.qr_latest = object()
        self.node.qr = object()
        self.node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100))
        self.node.event = Mock()
        fresh = SimpleNamespace(raw_text='RACKA_AB12', kind='rack', rack='A', team_token='AB12',
                                header=SimpleNamespace(stamp=101), simulated=False)
        self.env['stamp_ns'] = lambda value: value
        def observed(condition, seconds, description):
            self.assertFalse(condition())
            self.assertIsNone(self.node.qr_latest)
            self.assertEqual(self.node.qr_expected, 'RACKA')
            self.node.qr = fresh
            self.assertTrue(condition())
        self.node.wait_for = observed
        self.node.scan_code('RACKA')
        self.assertEqual(self.node.qr_since_ns, 100)
        self.assertEqual(self.node.event.call_args.kwargs['image_stamp_ns'], 101)
        self.assertIsNone(self.node.qr_expected)
        notices = [call.args[0] for call in self.env['print'].call_args_list]
        self.assertIn('SCANNING', notices[0])
        self.assertIn('货架 A / Rack A', notices[-1])
        self.assertIn('QR CONFIRMED', notices[-1])
        self.assertIn('RACKA_AB12', notices[-1])
        self.assertIn('Captured UTC:', notices[-1])

    def test_d_seen_at_start_or_in_transit_cannot_complete_later_d_scan(self):
        from camera_scan.parser import parse_payload
        from decision.mission_qr import matches
        self.env.update(parse_payload=parse_payload, qr_matches=matches, stamp_ns=lambda stamp: stamp)
        self.node.args.rehearsal = False
        self.node.args.feedback_retries = 0
        self.node.args.qr_timeout = 0
        self.node.event = Mock()
        now = [100]
        self.node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now[0]))
        self.node.qr = self.node.qr_latest = self.node.qr_expected = None
        self.node.qr_since_ns = 0
        def observation(text, stamp, simulated=False):
            parsed = parse_payload(text)
            return SimpleNamespace(raw_text=text, valid=parsed.valid, kind=parsed.kind,
                                   rack=parsed.rack, team_token=parsed.team_token,
                                   header=SimpleNamespace(stamp=stamp), simulated=simulated)
        self.node.on_qr(observation('RACKD_VI32', 50))
        self.assertIsNone(self.node.qr_latest)
        def start_scan(condition, seconds, description):
            for text, stamp in [('RACKD_VI32', 101), ('START', 100)]:
                self.node.on_qr(observation(text, stamp))
                self.assertFalse(condition())
            self.node.on_qr(observation('START', 101))
            self.assertTrue(condition())
        self.node.wait_for = start_scan
        self.node.scan_code('START')
        self.node.on_qr(observation('RACKD_VI32', 150))
        self.assertEqual(self.node.qr_latest.raw_text, 'START')
        now[0] = 200
        def d_scan(condition, seconds, description):
            self.assertIsNone(self.node.qr_latest)
            for text, stamp, simulated in [('RACKD_VI32', 50, False),
                                            ('RACKD_VI32', 150, False),
                                            ('RACKD_VI32', 200, False),
                                            ('RACKA_AB12', 201, False),
                                            ('RACKD_VI32', 201, True)]:
                self.node.on_qr(observation(text, stamp, simulated))
                self.assertFalse(condition())
            self.node.on_qr(observation('RACKD_VI32', 202))
            self.assertTrue(condition())
        self.node.wait_for = d_scan
        self.node.scan_code('RACKD')
        saved = [call.kwargs for call in self.node.event.call_args_list if call.args[0] == 'QR_SAVED']
        self.assertEqual([event['raw_text'] for event in saved], ['START', 'RACKD_VI32'])
        self.assertEqual(saved[-1]['image_stamp_ns'], 202)
        self.assertFalse(saved[-1]['simulated'])
        self.assertIn('货架 D / Rack D', self.env['print'].call_args.args[0])
        self.assertIn('RACKD_VI32', self.env['print'].call_args.args[0])

    def test_cancelled_qr_wait_closes_stage_without_success_notice(self):
        self.node.args.feedback_retries = 0
        self.node.args.qr_timeout = 0
        self.node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=100))
        self.node.event = Mock()
        self.node.wait_for = Mock(side_effect=KeyboardInterrupt('operator stop'))
        with self.assertRaises(KeyboardInterrupt):
            self.node.scan_code('RACKA')
        self.assertIsNone(self.node.qr_expected)
        self.assertFalse(any(call.args[0] == 'QR_SAVED' for call in self.node.event.call_args_list))
        self.assertFalse(any('QR CONFIRMED' in call.args[0] for call in self.env['print'].call_args_list))

    def test_pickup_scan_uses_acquisition_time_in_odom_tf(self):
        make = lambda **kwargs: SimpleNamespace(**kwargs)
        stamp = object()
        time_from_stamp = Mock(return_value='scan_time')
        self.env['rclpy'].time = make(Time=make(from_msg=time_from_stamp))
        self.env['TransformException'] = LookupError
        self.node.tf = make(lookup_transform=Mock(return_value=make(transform=make(
            translation=make(x=.2, y=-.3), rotation=make(w=1., x=0., y=0., z=0.)))))
        self.assertEqual(self.node.scan_odom_pose(make(header=make(stamp=stamp))), (.2, -.3, 0.))
        time_from_stamp.assert_called_once_with(stamp)
        self.node.tf.lookup_transform.assert_called_once_with('odom', 'base_link', 'scan_time')
        self.node.tf.lookup_transform.side_effect = LookupError('not yet buffered')
        self.assertIsNone(self.node.scan_odom_pose(make(header=make(stamp=stamp))))

    def test_full_run_unresolved_pickup_never_reaches_up_or_map_fallback(self):
        from decision.cargo_scene import CargoScene, compose
        from decision.docking import RackDock, anchor_target, deskew_points
        make = lambda **kwargs: SimpleNamespace(**kwargs)
        self.env.update(CargoScene=CargoScene, RackDock=RackDock, anchor_target=anchor_target,
                        compose=compose, deskew_points=deskew_points, stamp_ns=lambda stamp: stamp,
                        Twist=lambda: make(linear=make(x=0., y=0.), angular=make(z=0.)))
        self.node.args = make(operator_control=True, navigation_only=False, skip_qr=True,
                              laser_x=.1209, laser_y=0., laser_yaw=0.,
                              lift_center_x=.01, lift_center_y=0., linear_speed=.30, angular_speed=1.2, scan_time_order='reverse')
        self.node.wait_for = Mock()
        self.node.set_enabled = Mock()
        self.node.settle = Mock()
        self.node.event = Mock()
        self.node.pose = lambda: (0., 0., 0.)
        self.node.odom_pose = (0., 0., 0.)
        self.node.scan_odom_pose = lambda scan, end=False: (0., 0., 0.)
        self.node.latest_scan = None
        self.node.goal = self.node.goal_request = None
        self.node.publish_stop_velocity = Mock()
        self.node.dock_velocity = make(publish=Mock())
        self.node.run_lift = Mock()
        self.node.lift = make(begin_task=Mock(), raise_platform=Mock(), lower_platform=Mock())
        self.node.apply_scene = Mock()
        self.node.scan_code = Mock()
        self.node.navigate = Mock()
        scans = iter((1, 2, 3))
        def next_scan(*args, **kwargs):
            try:
                stamp = next(scans)
            except StopIteration:
                raise KeyboardInterrupt('operator ends unresolved rack wait')
            self.node.latest_scan = make(header=make(stamp=stamp), angle_min=0., angle_increment=.1,
                                         ranges=[], range_min=.02, range_max=10.)
        self.env['rclpy'].spin_once = next_scan
        plan = {'scene': {'racks': {'A': [.4, 0., 0.]}, 'leg_half_spacing': [.07, .174], 'leg_width': .025},
                'racks': [{'rack': 'A', 'scan': [0., 0., 0.], 'pickup': [.4, 0., 0.]}]}
        with self.assertRaises(KeyboardInterrupt):
            self.node.run(plan)
        self.assertEqual([c.args[0] for c in self.node.run_lift.call_args_list], ['INIT'])
        self.assertEqual(self.node.dock_velocity.publish.call_count, 3)
        for call in self.node.dock_velocity.publish.call_args_list:
            cmd = call.args[0]
            self.assertEqual((cmd.linear.x, cmd.linear.y, cmd.angular.z), (0., 0., 0.))
        self.assertFalse(any(c.args[0] == 'DOCK_ARRIVED_STOPPED' for c in self.node.event.call_args_list))

    def test_attachment_uses_observed_relative_pose_despite_amcl_jump_during_up(self):
        from decision.cargo_scene import CargoScene, compose
        self.env.update(CargoScene=CargoScene, compose=compose)
        self.node.args.navigation_only = False
        self.node.wait_for = Mock()
        self.node.set_enabled = Mock()
        self.node.settle = Mock()
        self.node.event = Mock()
        current = [(1., 2., 0.)]
        self.node.pose = lambda: current[0]
        measured = (.011, -.002, .007)
        self.node.pickup = Mock(return_value=measured)
        def lift(operation, *args):
            if operation == 'UP':
                current[0] = (5., 7., .4)  # localization correction, not rack slip
        self.node.run_lift = lift
        self.node.lift = SimpleNamespace(begin_task=Mock(), raise_platform=Mock(), lower_platform=Mock())
        self.node.scan_code = Mock()
        self.node.navigate = Mock()
        self.node.apply_scene = Mock(side_effect=[None, KeyboardInterrupt('inspect measured attachment')])
        plan = {'scene': {'racks': {'A': [1.4, 2., 0.]}, 'empty_footprint': [[-.1,-.1],[.1,-.1],[.1,.1],[-.1,.1]],
                          'rack_half_size': [.09,.20], 'leg_half_spacing': [.07,.174],
                          'leg_width': .025, 'carried_leg_radius': .0275},
                'racks': [{'rack': 'A', 'scan': [1.,2.,0.], 'pickup': [1.4,2.,0.]}]}
        with self.assertRaises(KeyboardInterrupt):
            self.node.run(plan)
        for actual, expected in zip(self.node.scene.attached['relative_pose'], measured):
            self.assertAlmostEqual(actual, expected)


if __name__ == '__main__':
    unittest.main()
