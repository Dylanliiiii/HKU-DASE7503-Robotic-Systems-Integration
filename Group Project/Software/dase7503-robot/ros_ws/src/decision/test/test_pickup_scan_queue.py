"""Run the actual pickup loop with delayed TF callbacks; no ROS or hardware."""
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock

from decision.docking import RackDock, anchor_target, deskew_points
from test_operator_control import mission_class


class FakeTime:
    def __init__(self, nanoseconds=0):
        self.nanoseconds = nanoseconds

    @classmethod
    def from_msg(cls, stamp):
        return cls(stamp)

    def __add__(self, duration):
        return type(self)(self.nanoseconds + duration.nanoseconds)


def scan(stamp):
    return NS(header=NS(stamp=stamp), ranges=[1., 1.], time_increment=1e-7,
              angle_min=0., angle_increment=.1, range_min=.02, range_max=10.)


def transform():
    return NS(transform=NS(translation=NS(x=0., y=0.), rotation=NS(w=1., x=0., y=0., z=0.)))


class PickupScanQueueTests(unittest.TestCase):
    def setUp(self):
        cls, self.env = mission_class()
        self.node = cls.__new__(cls)
        self.env.update(stamp_ns=lambda stamp: stamp, TransformException=LookupError,
                        Duration=lambda seconds: FakeTime(round(seconds*1e9)),
                        anchor_target=anchor_target, deskew_points=deskew_points,
                        Twist=lambda: NS(linear=NS(x=0., y=0.), angular=NS(z=0.)))
        self.env['rclpy'].time = NS(Time=FakeTime)
        self.node.args = NS(operator_control=True, laser_x=.1209, laser_y=0., laser_yaw=0.,
                            lift_center_x=.01, lift_center_y=0., linear_speed=.30,
                            angular_speed=1.2, scan_time_order='reverse')
        self.node.goal = self.node.goal_request = None
        self.node.scene = NS(layout={'leg_half_spacing': [.07, .174], 'leg_width': .025},
                             record_rack_geometry=Mock(return_value={'leg_half_spacing':[.07,.194],
                                                                     'rack_half_size':[.09,.2065]}))
        self.node.wait_for = Mock()
        self.node.health_problem = lambda: None
        self.node.pose = lambda: (0., 0., 0.)
        self.node.odom_pose = (0., 0., 0.)
        self.node.latest_scan = None
        self.node.event = Mock()
        self.node.publish_stop_velocity = Mock()
        self.node.dock_velocity = NS(publish=Mock())
        self.node.set_enabled = Mock()
        self.node.settle = Mock()
        self.observed_stamps = []
        def observe(points, scan_pose, current_pose, stamp, velocity=(0.,0.,0.)):
            self.observed_stamps.append(stamp)
            done = stamp == 400
            return NS(command=NS(vx=0. if done else .04, vy=0., wz=0., done=done,
                                 phase='complete' if done else 'coarse_entry',
                                 along_error=0. if done else .2, lateral_error=0., yaw_error=0.),
                      fit=NS(observed_legs=4, mean_residual=.001), reason='leg_observation',
                      rack_relative=(.01, 0., 0.), rack_odom=(.4, 0., 0.))
        self.controller = NS(fine_radius=.06, half_spacing=(.07,.194),
                             controller=NS(linear=.20,angular=.45,motion_profile="baseline",response=NS(summary=lambda:{})),
                             centering=NS(position_tolerance=.007, yaw_tolerance=.025,response=NS(summary=lambda:{})),
                             observe=observe)
        self.env['RackDock'] = lambda *args, **kwargs: self.controller
        self.rack = {'rack': 'A', 'pickup': [.4, 0., 0.]}

    def test_future_tf_wait_keeps_older_scan_without_zero_or_velocity_replay(self):
        tick = [0]
        queried = []
        def spin(*args, **kwargs):
            tick[0] += 1
            self.assertLessEqual(tick[0], 5, 'Pickup should progress after delayed TF arrives')
            self.node.latest_scan = scan({1: 100, 2: 200, 3: 300, 4: 400, 5: 400}[tick[0]])
        def lookup(parent, child, when):
            queried.append((tick[0], when.nanoseconds))
            if when.nanoseconds == 300 and tick[0] in (2, 3):
                raise LookupError('Lookup would require extrapolation into the future. Latest data is at time 250')
            return transform()
        self.env['rclpy'].spin_once = spin
        self.node.tf = NS(lookup_transform=lookup)
        result = self.node.pickup(self.rack)
        self.assertEqual(result, (.01, 0., 0.))
        self.node.scene.record_rack_geometry.assert_called_once_with('A', (.07,.194))
        self.assertEqual(self.observed_stamps, [100, 200, 400])
        self.assertIn((3, 200), queried)  # Scan 200 survives arrival of scan 300.
        self.assertIn((4, 200), queried)  # It is actually processed when TF arrives.
        self.assertEqual(self.node.publish_stop_velocity.call_count, 2)  # Entry + terminal stop only.
        outputs = [c.args[0].linear.x for c in self.node.dock_velocity.publish.call_args_list]
        self.assertEqual(outputs, [.04, .04, 0.])  # No zero pulses or stale replays while pending.
        waits = [c.kwargs for c in self.node.event.call_args_list if c.kwargs.get('phase') == 'waiting_for_scan_tf']
        self.assertEqual(len(waits), 1)
        self.assertEqual(waits[0]['tf_errors']['end']['reason'], 'future')
        self.assertIsNone(waits[0]['along_error'])

    def test_past_tf_scan_is_discarded_without_using_current_pose(self):
        tick = [0]
        def spin(*args, **kwargs):
            tick[0] += 1
            self.assertLessEqual(tick[0], 2)
            self.node.latest_scan = scan(100 if tick[0] == 1 else 400)
        def lookup(parent, child, when):
            if when.nanoseconds == 100:
                raise LookupError('Lookup would require extrapolation into the past. Earliest data is at time 150')
            return transform()
        self.env['rclpy'].spin_once = spin
        self.node.tf = NS(lookup_transform=lookup)
        self.node.pickup(self.rack)
        self.assertEqual(self.observed_stamps, [400])
        dropped = [c.kwargs for c in self.node.event.call_args_list if c.args[0] == 'RACK_SCAN_DROPPED']
        self.assertEqual(len(dropped), 1)
        self.assertEqual(dropped[0]['scan_stamp_ns'], 100)
        self.assertEqual(dropped[0]['tf_errors']['start']['reason'], 'past')
        self.assertIsNone(dropped[0]['lateral_error'])

    def test_unknown_tf_error_stays_pending_and_never_authorizes_arrival(self):
        tick = [0]
        def spin(*args, **kwargs):
            tick[0] += 1
            if tick[0] > 3:
                raise KeyboardInterrupt('operator stop')
            self.node.latest_scan = scan(100*tick[0])
        self.env['rclpy'].spin_once = spin
        self.node.tf = NS(lookup_transform=Mock(side_effect=LookupError('frames not connected')))
        with self.assertRaises(KeyboardInterrupt):
            self.node.pickup(self.rack)
        self.assertEqual(self.observed_stamps, [])
        self.node.dock_velocity.publish.assert_not_called()
        self.assertEqual(self.node.publish_stop_velocity.call_count, 1)
        self.assertFalse(any(c.args[0] == 'RACK_SCAN_DROPPED' for c in self.node.event.call_args_list))
        queries = self.node.tf.lookup_transform.call_args_list
        self.assertEqual([c.args[2].nanoseconds for c in queries], [100, 200]*3)

    def test_synced_but_unresolved_legs_still_command_zero_and_log_unknown_error(self):
        self.env['RackDock'] = RackDock
        self.node.tf = NS(lookup_transform=lambda *args: transform())
        tick = [0]
        def spin(*args, **kwargs):
            tick[0] += 1
            if tick[0] > 3:
                raise KeyboardInterrupt('operator stops unresolved fit')
            current = scan(100*tick[0]); current.ranges = []
            self.node.latest_scan = current
        self.env['rclpy'].spin_once = spin
        with self.assertRaises(KeyboardInterrupt):
            self.node.pickup(self.rack)
        self.assertEqual(self.node.dock_velocity.publish.call_count, 3)
        for call in self.node.dock_velocity.publish.call_args_list:
            command = call.args[0]
            self.assertEqual((command.linear.x, command.linear.y, command.angular.z), (0., 0., 0.))
        tracking = [c.kwargs for c in self.node.event.call_args_list if c.args[0] == 'RACK_TRACKING']
        self.assertTrue(tracking)
        self.assertTrue(all(c['reason'] == 'rack_legs_unresolved' for c in tracking))
        self.assertTrue(all(c['along_error'] is None and c['lateral_error'] is None and c['yaw_error'] is None for c in tracking))
        self.assertFalse(any(c.args[0] == 'DOCK_ARRIVED_STOPPED' for c in self.node.event.call_args_list))
        self.node.scene.record_rack_geometry.assert_not_called()


if __name__ == '__main__':
    unittest.main()
