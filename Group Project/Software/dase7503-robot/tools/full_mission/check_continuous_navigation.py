#!/usr/bin/env python3
"""Exercise the installed Nav2 BT with owned action fixtures, without hardware.

This checks ROS action/BT integration, pruning between planner ticks, terminal
success, cancellation and error propagation. It is not a vehicle simulation.
"""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import threading
import time


def main():
    if (os.environ.get('ROS_DOMAIN_ID') != '93' or
            os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        raise RuntimeError('Use rehearsal domain 93 with LOCALHOST discovery.')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    import rclpy
    from rclpy.action import ActionClient, ActionServer, CancelResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from lifecycle_msgs.srv import ChangeState
    from nav_msgs.msg import Odometry, Path as NavPath
    from nav2_msgs.action import ComputePathThroughPoses, FollowPath, NavigateThroughPoses
    from tf2_ros import TransformBroadcaster
    import yaml

    def until(condition, seconds=5.):
        deadline = time.monotonic()+seconds
        while not condition():
            if time.monotonic() >= deadline:
                raise TimeoutError('Offline Nav2 fixture timed out')
            time.sleep(.01)

    def result(future, seconds=5.):
        until(future.done, seconds)
        return future.result()

    class Fixture(Node):
        def __init__(self):
            super().__init__('fixtures', namespace='/timing_route_check')
            self.xy = (0., 0.)
            self.complete = False
            self.plan_error = 0
            self.plans = []
            self.follow_count = self.cancellations = 0
            self.latest_follow = None
            self.tf = TransformBroadcaster(self)
            self.odom = self.create_publisher(Odometry, '/timing_route_check/odom', 10)
            group = ReentrantCallbackGroup()
            self.planner = ActionServer(self, ComputePathThroughPoses, 'compute_path_through_poses',
                                        self.plan, callback_group=group)
            self.follower = ActionServer(self, FollowPath, 'follow_path', self.follow,
                cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
            self.timer = self.create_timer(.01, self.publish_pose, callback_group=group)

        def pose(self, x, y):
            p = PoseStamped()
            p.header.frame_id = 'fixture_map'
            p.header.stamp = self.get_clock().now().to_msg()
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.w = 1.
            return p

        def publish_pose(self):
            p = self.pose(*self.xy)
            tf = TransformStamped()
            tf.header = p.header
            tf.child_frame_id = 'fixture_base'
            tf.transform.translation.x, tf.transform.translation.y = self.xy
            tf.transform.rotation.w = 1.
            self.tf.sendTransform(tf)
            odom = Odometry()
            odom.header = p.header
            odom.child_frame_id = tf.child_frame_id
            odom.pose.pose = p.pose
            self.odom.publish(odom)

        def plan(self, handle):
            goals = handle.request.goals
            self.plans.append(dict(time=time.monotonic(), count=len(goals)))
            reply = ComputePathThroughPoses.Result(error_code=self.plan_error)
            if self.plan_error:
                handle.abort()
                return reply
            path = NavPath()
            path.header = self.pose(*self.xy).header
            start = self.xy
            for goal in goals:
                end = (goal.pose.position.x, goal.pose.position.y)
                # A dense fixture path also exercises native distance feedback.
                for i in range(21):
                    path.poses.append(self.pose(*(a+(b-a)*i/20 for a,b in zip(start,end))))
                start = end
            reply.path = path
            handle.succeed()
            return reply

        def follow(self, handle):
            self.follow_count += 1
            self.latest_follow = handle
            deadline = time.monotonic()+15.
            while rclpy.ok() and time.monotonic() < deadline:
                if handle.is_cancel_requested:
                    self.cancellations += 1
                    handle.canceled()
                    return FollowPath.Result()
                if self.latest_follow is not handle:
                    handle.abort()
                    return FollowPath.Result()
                if self.complete:
                    handle.succeed()
                    return FollowPath.Result()
                end = handle.request.path.poses[-1].pose.position
                handle.publish_feedback(FollowPath.Feedback(
                    distance_to_goal=math.hypot(self.xy[0]-end.x,self.xy[1]-end.y), speed=.3))
                time.sleep(.02)
            handle.abort()
            return FollowPath.Result(error_code=105)

    rclpy.init()
    fixture = Fixture()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(fixture)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    source = Path(__file__).resolve().parents[2]
    bt = source/'navigation/dase7503_nav/config/full_mission_through_no_recovery.xml'
    params = args.output/'params.yaml'
    settings = yaml.safe_load((source/'navigation/dase7503_nav/config/nav2_params.yaml').read_text())[
        'bt_navigator']['ros__parameters']
    settings.update({
        'global_frame':'fixture_map', 'robot_base_frame':'fixture_base',
        'odom_topic':'/timing_route_check/odom', 'bt_loop_duration':10,
        'default_server_timeout':500, 'wait_for_service_timeout':1000,
        'bond_heartbeat_period':0., 'navigators':['navigate_through_poses'],
        'navigate_through_poses.plugin':'nav2_bt_navigator::NavigateThroughPosesNavigator',
        'default_nav_through_poses_bt_xml':str(bt)})
    params.write_text(yaml.safe_dump({'/**': {'ros__parameters': settings}}))
    log = (args.output/'bt_navigator.log').open('w')
    process = subprocess.Popen([
        str(Path(get_package_prefix('nav2_bt_navigator'))/'lib/nav2_bt_navigator/bt_navigator'),
        '--ros-args','-r','__ns:=/timing_route_check','--params-file',str(params)],
        stdout=log, stderr=subprocess.STDOUT)
    try:
        lifecycle = fixture.create_client(ChangeState, 'bt_navigator/change_state')
        assert lifecycle.wait_for_service(timeout_sec=8.), 'Native BT navigator did not start'
        for state in (1,3):  # configure, activate; no hardware nodes in this domain
            request = ChangeState.Request(); request.transition.id = state
            assert result(lifecycle.call_async(request), 8.).success, 'Lifecycle transition failed'
        client = ActionClient(fixture, NavigateThroughPoses, 'navigate_through_poses')
        assert client.wait_for_server(timeout_sec=3.)

        feedback = []
        def start():
            feedback.clear()
            handle = result(client.send_goal_async(NavigateThroughPoses.Goal(
                poses=[fixture.pose(.8,0.),fixture.pose(1.6,0.)]),
                feedback_callback=lambda msg: feedback.append(
                    (time.monotonic(),msg.feedback.number_of_poses_remaining))))
            assert handle.accepted
            return handle, handle.get_result_async()

        handle, terminal = start()
        until(lambda: fixture.follow_count > 0 and any(n==2 for _,n in feedback))
        first_plan = fixture.plans[0]['time']
        # Cross the 6 cm window well before the next 1 Hz planning tick.
        fixture.xy = (.78,0.)
        until(lambda: any(n==1 for _,n in feedback), .7)
        pruned = next(t for t,n in feedback if n==1)
        assert pruned-first_plan < .9, 'Via pruning was limited to the planner rate'
        fixture.xy = (.95,0.)
        until(lambda: any(p['count']==1 for p in fixture.plans))
        fixture.xy = (1.6,0.); fixture.complete = True
        reply = result(terminal)
        assert reply.status == 4 and reply.result.error_code == 0
        success_plans = list(fixture.plans)

        fixture.complete = False; fixture.xy = (0.,0.)
        before = fixture.follow_count
        handle, terminal = start()
        until(lambda: fixture.follow_count > before)
        assert result(handle.cancel_goal_async()).goals_canceling
        reply = result(terminal)
        assert reply.status == 5
        until(lambda: fixture.cancellations > 0)

        fixture.plan_error = 308
        before = fixture.follow_count
        handle, terminal = start()
        reply = result(terminal)
        assert reply.status == 6 and reply.result.error_code == 308, str(reply)
        assert fixture.follow_count == before, 'Follower started despite no valid path'
        report = dict(status='passed', hardware_opened=False, ros_domain=93,
            native_navigator=True, fixture_planner_and_controller=True,
            via_pruned_seconds_after_first_plan=pruned-first_plan,
            planner_goal_counts=[p['count'] for p in success_plans],
            success_requires_final_result=True, cancellation_reaches_controller=True,
            no_valid_path_code=reply.result.error_code)
        (args.output/'result.json').write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report))
    finally:
        process.terminate()
        try: process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill(); process.wait(timeout=2)
        log.close()
        executor.shutdown(timeout_sec=3)
        thread.join(timeout=3)
        fixture.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
