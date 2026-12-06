"""Exercise production navigation methods with deterministic futures and TF.

No ROS/Gazebo imports, live processes, sleeps or trial files are used. Methods
are extracted from the current source AST so the control logic is not copied.
Run: python -B -m unittest -v test_async_follower
"""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

from drive_policy import CAPS
from holonomic_follower import command, remaining_distance, complete_goal_path


class FakeTransformError(Exception):
    pass


class FakeTwist:
    def __init__(self):
        self.linear = NS(x=0., y=0.)
        self.angular = NS(z=0.)


class Future:
    def __init__(self, harness, ready_step, value):
        self.harness, self.ready_step, self.value = harness, ready_step, value

    def done(self):
        return self.ready_step is not None and self.harness.step >= self.ready_step

    def result(self):
        if not self.done():
            raise AssertionError('Read an unfinished future')
        return self.value


class Harness:
    def __init__(self, result_delays=(2,), ack_delay=1):
        self.step = 0
        self.now = 0.
        self.stop_requested = False
        self.stop_at = None
        self.stop_after_motion = False
        self.pose_at = lambda step: (0., 0., 0.)
        self.age_at = lambda step: 0.
        self.result_delays = result_delays
        self.ack_delay = ack_delay
        self.sent = []
        self.commands = []
        self.follow_inputs = []
        self.cancel_count = 0
        self.stop_calls = 0
        self.cargo = ''
        self.nav = NS(get_clock=lambda: NS(now=lambda: NS(nanoseconds=round(self.now * 1e9))))
        self.tf = NS(lookup_transform=self.lookup)
        self.path_client = NS(server_is_ready=lambda: True, send_goal_async=self.send_goal)
        self.velocity = NS(publish=self.publish)
        self.global_grid = self.grid()
        source = Path(__file__).with_name('sim_rack_mission.py')
        tree = ast.parse(source.read_text(encoding='utf-8-sig'))
        mission = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Mission')
        methods = [n for n in mission.body if isinstance(n, ast.FunctionDef)
                   and n.name in ('go', 'check_stop', 'path_segment_free')]
        scope = {
            'math': math, 'time': NS(monotonic=lambda: self.now),
            'angle': lambda x: math.atan2(math.sin(x), math.cos(x)),
            'rclpy': NS(time=NS(Time=lambda: None)),
            'Twist': FakeTwist, 'TransformException': FakeTransformError,
            'ComputePathToPose': NS(Goal=NS), 'GoalStatus': NS(STATUS_SUCCEEDED=4),
            'pose': lambda nav, *values: values, 'CAPS': CAPS,
            'follow_command': self.follow, 'remaining_distance': remaining_distance,
            'complete_goal_path': complete_goal_path,
        }
        exec(compile(ast.Module(body=methods, type_ignores=[]), str(source), 'exec'), scope)
        for method in methods:
            setattr(self, method.name, scope[method.name].__get__(self))

    @staticmethod
    def stamp(seconds):
        ns = round(seconds * 1e9)
        return NS(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)

    def grid(self):
        return NS(header=NS(stamp=self.stamp(self.now)),
                  info=NS(resolution=.1, width=40, height=40,
                          origin=NS(position=NS(x=-1., y=-1.),
                                    orientation=NS(x=0., y=0., z=0., w=1.))),
                  data=[0] * 1600)

    def pause(self, seconds):
        # ROS callbacks execute while Mission.pause spins the node.
        self.step += 1
        self.now = self.step / 10
        if self.step > 2000:
            raise AssertionError('Control loop failed to terminate')
        self.global_grid.header.stamp = self.stamp(self.now)
        if self.stop_at is not None and self.step >= self.stop_at:
            self.stop_requested = True

    def set_drive_mode(self, mode):
        self.mode = mode

    def lookup(self, *args):
        x, y, yaw = self.pose_at(self.step)
        return NS(header=NS(stamp=self.stamp(self.now - self.age_at(self.step))),
                  transform=NS(translation=NS(x=x, y=y),
                               rotation=NS(x=0., y=0., z=math.sin(yaw / 2), w=math.cos(yaw / 2))))

    def send_goal(self, goal):
        index = min(len(self.sent), len(self.result_delays) - 1)
        delay = self.result_delays[index]
        response = NS(status=4, result=NS(path=NS(poses=[
            NS(pose=NS(position=NS(x=x, y=0.))) for x in (0., 1.)])))
        result = Future(self, None if delay is None else self.step + delay, response)
        handle = NS(accepted=True, get_result_async=lambda: result,
                    cancel_goal_async=self.cancel_goal)
        self.sent.append((self.step, goal))
        return Future(self, None if self.ack_delay is None else self.step + self.ack_delay, handle)

    def cancel_goal(self):
        self.cancel_count += 1

    def publish(self, msg):
        velocity = (msg.linear.x, msg.linear.y, msg.angular.z)
        self.commands.append((self.step, velocity, self.stop_requested))
        if self.stop_after_motion and any(abs(v) > 1e-12 for v in velocity):
            self.stop_requested = True

    def follow(self, points, position, *args):
        self.follow_inputs.append((self.step, position))
        return command(points, position, *args)

    def event(self, *args, **kwargs):
        pass

    def stop(self):
        self.stop_calls += 1
        self.velocity.publish(FakeTwist())


class AsyncFollowerTests(unittest.TestCase):
    def run_until_stop(self, harness):
        with self.assertRaisesRegex(RuntimeError, 'Mission stopped by operator'):
            harness.go(1.7, 1.)  # The world goal maps to (1, 0).

    def assert_zero(self, rows):
        self.assertTrue(rows, 'No published evidence')
        self.assertTrue(all(all(abs(v) < 1e-12 for v in row[1]) for row in rows), rows)

    def test_stop_is_serviced_while_initial_planner_result_is_pending(self):
        harness = Harness(result_delays=(None,))
        harness.stop_at = 5
        self.run_until_stop(harness)
        self.assertLessEqual(harness.step, 5)
        self.assertEqual(len(harness.sent), 1)
        self.assert_zero(harness.commands)

    def test_stop_callback_and_ready_plan_in_same_cycle_never_emit_motion(self):
        harness = Harness(result_delays=(2,))
        harness.stop_at = 3  # Result becomes ready during the same pause/spin.
        self.run_until_stop(harness)
        self.assert_zero(harness.commands)

    def test_plan_result_uses_latest_pose_instead_of_request_pose(self):
        harness = Harness(result_delays=(4,))
        harness.pose_at = lambda step: (0., .2 if step >= 5 else 0., 0.)
        harness.stop_after_motion = True
        self.run_until_stop(harness)
        self.assertEqual(harness.sent[0][1].start, (0., 0., 0.))
        moving = [row for row in harness.commands if any(abs(v) > 1e-12 for v in row[1])]
        self.assertEqual(len(moving), 1)
        self.assertGreaterEqual(moving[0][0], 5)
        self.assertLess(moving[0][1][1], 0., 'Fresh y offset must command a correction')
        self.assertEqual(harness.follow_inputs[-1][1], (0., .2, 0.))

    def test_stale_tf_stops_even_with_old_path_and_pending_replan(self):
        harness = Harness(result_delays=(2, None))
        harness.age_at = lambda step: 1. if step >= 23 else 0.
        harness.stop_at = 28
        self.run_until_stop(harness)
        self.assertGreaterEqual(len(harness.sent), 2)
        self.assertTrue(any(any(abs(v) > 1e-12 for v in row[1])
                            for row in harness.commands if row[0] < 23))
        self.assert_zero([row for row in harness.commands if row[0] >= 23])

    def test_planner_acknowledgement_and_result_waits_have_bounded_timeouts(self):
        for ack_delay in (None, 1):
            with self.subTest(ack_delay=ack_delay):
                harness = Harness(result_delays=(None,), ack_delay=ack_delay)
                with self.assertRaisesRegex(RuntimeError, 'Path planner reply timed out'):
                    harness.go(1.7, 1.)
                self.assertGreaterEqual(harness.now, 3.)
                self.assertLess(harness.now, 3.5)
                self.assertEqual(harness.stop_calls, 1)
                self.assertEqual(harness.cancel_count, 0 if ack_delay is None else 1)
                self.assert_zero(harness.commands)

    def test_back_and_forth_motion_does_not_reset_progress_forever(self):
        harness = Harness()
        harness.pose_at = lambda step: (.03 if step % 2 else 0., 0., 0.)
        with self.assertRaisesRegex(RuntimeError, 'No improvement along path'):
            harness.go(1.7, 1.)
        self.assertLess(harness.now, 9.)

    def test_segment_rejects_unknown_blocked_outside_and_stale_grid(self):
        harness = Harness()
        self.assertTrue(harness.path_segment_free((0., 0.), (.1, 0.)))
        for value in (-1, 99, 100):
            with self.subTest(value=value):
                harness.global_grid = harness.grid()
                harness.global_grid.data[10 * 40 + 10] = value
                self.assertFalse(harness.path_segment_free((.01, .01), (.02, .01)))
        harness.global_grid = harness.grid()
        self.assertFalse(harness.path_segment_free((0., 0.), (4., 0.)))
        harness.now = 1.1
        self.assertFalse(harness.path_segment_free((0., 0.), (.1, 0.)))


if __name__ == '__main__':
    unittest.main()
