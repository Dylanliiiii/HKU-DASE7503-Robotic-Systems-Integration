#!/usr/bin/env python3
"""Run the mission against generated QR images and a fake robot on the Pi."""

import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import sys
import threading
import time

import cv2
from ament_index_python.packages import get_package_prefix
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import Image, LaserScan
from tf2_ros import TransformBroadcaster


class BoardFixture:
    """A v5 serial peer that owns only the master of a new pseudo terminal."""

    def __init__(self, master, wire, drop_wheels_once=False):
        self.master, self.wire = master, wire
        self.buffer = b''
        self.phase, self.target, self.request_id = 'idle', 'none', 0
        self.started = 0.
        self.commands = []
        self.drop_wheels_once = drop_wheels_once
        self.suppress_wheels_until = 0.

    def update(self):
        if not select.select([self.master], [], [], 0)[0]:
            return
        self.buffer += os.read(self.master, 4096)
        while b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n', 1)
            command = line.decode('ascii').strip()
            self.commands.append(command)
            self.wire.write(command + '\n')
            if command == 'ID':
                self.reply('DASE7503-PI-KEYS-5 READY')
            elif command == 'STATUS':
                if time.monotonic() >= self.suppress_wheels_until:
                    self.reply('STATE mv=7400 active=0 fault=0 cmd=0,0,0 t=0,0,0,0 speed=0,0,0,0 s1=0 enc=0,0,0,0 boot=42 drive_fault=0')
                self.status()
            elif command.startswith('V ') and self.drop_wheels_once:
                self.drop_wheels_once = False
                self.suppress_wheels_until = time.monotonic()+.40
            elif command.startswith(('LIFT INIT ', 'LIFT UP ', 'LIFT DOWN ')):
                _, operation, number = command.split()
                self.request_id = int(number)
                self.phase = 'assumed' if operation == 'INIT' else 'moving'
                self.target = 'up' if operation == 'UP' else 'down'
                self.started = time.monotonic()
                self.status()
            elif (command in ('STOP', 'LIFT STOP') and self.phase == 'moving') or (
                    command == 'LIFT STOP' and self.phase == 'complete' and self.target == 'up'):
                self.phase = 'stopped'
                self.status()

    def reply(self, line):
        os.write(self.master, (line + '\n').encode('ascii'))

    def status(self):
        if self.phase == 'moving' and time.monotonic() - self.started >= 5.:
            self.phase = 'complete'
        estimated = self.target if self.phase in ('assumed', 'complete') else 'unknown'
        source = {'assumed': 'manual', 'complete': 'timed'}.get(self.phase, 'unknown')
        pulse = 1200 if self.target == 'up' else 2500
        if self.phase in ('idle', 'assumed'):
            pulse = 0
        self.reply(f'LIFT STATE boot=42 id={self.request_id} phase={self.phase} target={self.target} '
                   f'estimate={estimated} source={source} complete={int(self.phase == "complete")} '
                   f'verified=0 fault={int(self.phase == "stopped")} pulse_us={pulse} '
                   'duration_ms=5000 error=none')


def image(text):
    qr = cv2.QRCodeEncoder_create().encode(text)
    qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
    qr = cv2.resize(qr, None, fx=8, fy=8, interpolation=cv2.INTER_NEAREST)
    return CvBridge().cv2_to_imgmsg(cv2.cvtColor(qr, cv2.COLOR_GRAY2BGR), encoding='bgr8')


def stop_process(process):
    if process.poll() is not None:
        return
    process.send_signal(signal.SIGINT)
    try:
        process.wait(timeout=4)
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait(timeout=4)


def run(output, fail_nav, fail_nav_after_lift=False, drop_scan_once=False, drop_wheels_once=False, qr_delay=1.2, navigation_only=False, discover_qr=False, operator_control=False):
    output.mkdir(parents=True, exist_ok=False)
    plan_path = output / 'test_plan.json'
    plan = {'racks': [{'qr': 'RACKA_T3S7', 'scan': [.1, 0., 0.], 'pickup': [.2, 0., 0.],
                       'drop': [.4, .1, 0.], 'exit': [.35, .1, 0.]}], 'end': [.2, .1, 0.]}
    if navigation_only:
        plan = {'mode': 'navigation_only', 'racks': [{'qr': 'RACKA_T3S7', 'scan': [.1, 0., 0.]}]}
    if discover_qr:
        plan['racks'][0].pop('qr')
        plan['racks'][0]['rack'] = 'A'
    plan_path.write_text(json.dumps(plan, indent=2) + '\n')
    rclpy.init()
    node = rclpy.create_node('velocity_smoother' if operator_control else 'mission_test_fixture')
    pose_x = pose_y = yaw_z = 0.
    yaw_w = 1.
    goal_count = 0
    scan_pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    image_pub = node.create_publisher(Image, '/test/qr_images', qos_profile_sensor_data)
    amcl_pub = node.create_publisher(PoseWithCovarianceStamped, '/amcl_pose',
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    cmd_pub = node.create_publisher(Twist, '/mission/cmd_vel' if operator_control else '/navigation/cmd_vel_candidate', 1)
    tf = TransformBroadcaster(node)
    frames = [image(text) for text in ('START', 'RACKB_T3S7', 'RACKA_T3S7', 'END')]
    goal_finished = 0.
    pending_goal = None
    first_goal_started = -100.

    async def execute(goal):
        nonlocal pose_x, pose_y, yaw_z, yaw_w, goal_count, goal_finished, pending_goal, first_goal_started
        goal_count += 1
        if goal_count == 1:first_goal_started = time.monotonic()
        if (fail_nav and goal_count == 2) or (fail_nav_after_lift and goal_count == 3):
            goal.abort()
            return NavigateToPose.Result(error_code=1)
        # Keep sensor and UART traffic flowing while the fake goal is active.
        finished = Future()
        duration = 2. if goal_count == 1 and (drop_scan_once or drop_wheels_once) else .45
        pending_goal = (time.monotonic() + duration, finished, goal)
        await finished
        if goal.is_cancel_requested:
            goal.canceled()
            return NavigateToPose.Result()
        target = goal.request.pose.pose
        pose_x, pose_y = target.position.x, target.position.y
        yaw_z, yaw_w = target.orientation.z, target.orientation.w
        goal_finished = time.monotonic()
        goal.succeed()
        return NavigateToPose.Result()

    def tick():
        nonlocal pending_goal
        if pending_goal is not None and (time.monotonic() >= pending_goal[0] or pending_goal[2].is_cancel_requested):
            pending_goal[1].set_result(None)
            pending_goal = None
        stamp = node.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', 'odom'
        transform.header.stamp = stamp
        transform.transform.translation.x, transform.transform.translation.y = pose_x, pose_y
        transform.transform.rotation.z, transform.transform.rotation.w = yaw_z, yaw_w
        tf.sendTransform(transform)
        amcl = PoseWithCovarianceStamped()
        amcl.header.frame_id, amcl.header.stamp = 'map', stamp
        amcl_pub.publish(amcl)
        scan = LaserScan()
        scan.header.frame_id, scan.header.stamp = 'laser', stamp
        scan.range_min, scan.range_max, scan.ranges = .05, 10., [2.] * 100
        if not (drop_scan_once and .1 <= time.monotonic()-first_goal_started <= .9):
            scan_pub.publish(scan)
        cmd = Twist()
        # Exercise the output gate with traffic even while the mission is stopped.
        cmd.linear.x = .04 if not operator_control or pending_goal is not None else 0.
        cmd_pub.publish(cmd)
        if goal_count == 0 or (navigation_only and goal_count >= 2):
            frame = frames[0]
        elif goal_count >= 5:
            frame = frames[3]
        else:
            frame = frames[1 if time.monotonic() - goal_finished < qr_delay else 2]
        frame.header.stamp, frame.header.frame_id = stamp, 'generated_qr'
        image_pub.publish(frame)

    action = ActionServer(node, NavigateToPose, '/navigate_to_pose', execute_callback=execute,
                          cancel_callback=lambda request: CancelResponse.ACCEPT)
    timer = node.create_timer(.10, tick)
    master, slave = pty.openpty()
    try:
        with ExitStack() as stack:
            board = BoardFixture(master, stack.enter_context((output / 'serial.log').open('w', buffering=1)),drop_wheels_once)
            board_stop = threading.Event()
            board_errors = []

            def pump_board():
                # A real ESP32 services UART independently of ROS image/action
                # callbacks. Preserve that separation in the rehearsal too.
                try:
                    while not board_stop.is_set():
                        board.update()
                        board_stop.wait(.005)
                except Exception as error:
                    board_errors.append(error)

            board_thread = threading.Thread(target=pump_board, daemon=True)
            board_thread.start()

            def stop_board():
                board_stop.set()
                board_thread.join(timeout=2.)

            stack.callback(stop_board)

            def launch(label, package, executable, *args):
                path = Path(get_package_prefix(package)) / 'lib' / package / executable
                log = stack.enter_context((output / (label + '.log')).open('w'))
                process = subprocess.Popen([str(path), *args], stdout=log, stderr=subprocess.STDOUT)
                stack.callback(stop_process, process)
                return process

            launch('bridge', 'dase7503_chassis_bridge', 'serial_bridge', '--ros-args',
                   '-p', f'port:={os.ttyname(slave)}', '-p', 'firmware_version:=5',
                   '-p', 'status_period:=0.1', '-p', 'cmd_vel_topic:=/mission/cmd_vel')
            launch('odom', 'dase7503_chassis_bridge', 'wheel_odometry')
            launch('scanner', 'camera_scan', 'image_scanner', '--ros-args',
                   '-p', 'image_topic:=/test/qr_images', '-p', 'simulated:=true')
            launch('camera_log', 'camera_scan', 'qr_logger', '--ros-args',
                   '-p', f'output_path:={output / "camera_observations.jsonl"}')
            mission = launch('mission', 'decision', 'run_mission', str(plan_path),
                             '--rehearsal', '--log-dir', str(output),
                             *(['--navigation-only'] if navigation_only else []),
                             *(['--operator-control'] if operator_control else []))
            deadline = time.monotonic() + 65.
            while mission.poll() is None and time.monotonic() < deadline:
                if board_errors:
                    raise RuntimeError('Board fixture failed') from board_errors[0]
                rclpy.spin_once(node, timeout_sec=.02)
            if mission.poll() is None:
                raise RuntimeError(f'Mission timed out. See {output / "mission.log"}')
            aborted = fail_nav or fail_nav_after_lift
            expected_status = 1 if aborted else 0
            if mission.returncode != expected_status:
                raise RuntimeError(f'Mission returned {mission.returncode}. See {output / "mission.log"}')

            records = [json.loads(row) for row in next(output.glob('mission_*.jsonl')).read_text().splitlines()]
            saved = [r['raw_text'] for r in records if r['event'] == 'QR_SAVED']
            completed = [r['operation'] for r in records if r['event'] == 'LIFT_CONFIRMED']
            assert saved == (['START', 'RACKA_T3S7', 'START'] if navigation_only else
                             ['START', 'RACKA_T3S7'] if aborted else ['START', 'RACKA_T3S7', 'END']), saved
            expected_lift = ['INIT'] if fail_nav or navigation_only else ['INIT', 'UP'] if fail_nav_after_lift else ['INIT', 'UP', 'DOWN']
            if operator_control:expected_lift = []
            assert completed == expected_lift, completed
            assert records[-1]['event'] == ('MISSION_ABORTED' if aborted else 'MISSION_COMPLETE')
            if operator_control:
                assert not any(r['event'].startswith('FEEDBACK_') for r in records), records
            elif drop_scan_once or drop_wheels_once:
                assert sum(r['event']=='FEEDBACK_RECOVERED' for r in records)==1, records
                assert goal_count==6,goal_count
                if drop_wheels_once:
                    assert 'recovered_from_encoder_totals' in (output/'odom.log').read_text()
            if qr_delay>25:
                waiting=next(r for r in records if r['event']=='WAIT_QR' and r['expected']==('RACKA' if discover_qr else 'RACKA_T3S7'))
                saved_rack=next(r for r in records if r['event']=='QR_SAVED' and r['raw_text']=='RACKA_T3S7')
                from datetime import datetime
                assert (datetime.fromisoformat(saved_rack['timestamp'])-datetime.fromisoformat(waiting['timestamp'])).total_seconds()>25
            decoded = [json.loads(row) for row in (output / 'camera_observations.jsonl').read_text().splitlines()]
            assert all(item['simulated'] for item in decoded)
            assert 'RACKB_T3S7' in {item['raw_text'] for item in decoded}
            assert any(command.startswith('V ') for command in board.commands)
            assert sum(command.startswith('LIFT UP ') for command in board.commands) == (0 if fail_nav or navigation_only else 1)
            assert sum(command.startswith('LIFT DOWN ') for command in board.commands) == (0 if aborted or navigation_only else 1)
            if navigation_only:
                assert goal_count == 2
                assert [(r['leg'], r['pose']) for r in records if r['event']=='NAV_START'] == [
                    ('scan', [.1, 0., 0.]), ('return_to_start', [0., 0., 0.])]
                assert records[-1]['navigation_only'] is True
            if fail_nav_after_lift:
                assert 'LIFT STOP' not in board.commands, 'Mission abort released the established hold'
                assert board.phase == 'complete' and board.target == 'up'
                raised_at = next(i for i, cmd in enumerate(board.commands) if cmd.startswith('LIFT UP '))
                assert 'STOP' in board.commands[raised_at + 1:], 'Missing chassis stop after lift'
            print(f'PASS {records[-1]["event"]}: QR {saved}, lift {completed}. Logs in {output}')
    except Exception:
        # CI containers disappear after the job. Include the child-node failure
        # in the job output instead of reporting only a temporary log path.
        for name in ('mission.log', 'bridge.log', 'odom.log', 'scanner.log'):
            path = output / name
            if path.is_file():
                print(f'\n{name}\n{path.read_text(errors="replace")[-8000:]}', file=sys.stderr)
        raise
    finally:
        os.close(master)
        os.close(slave)
        node.destroy_timer(timer)
        action.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log_dir', type=Path)
    failures = parser.add_mutually_exclusive_group()
    failures.add_argument('--fail-nav', action='store_true', help='Abort the pickup goal before raising the lift.')
    failures.add_argument('--fail-nav-after-lift', action='store_true', help='Abort loaded navigation and check that the hold is preserved.')
    failures.add_argument('--drop-scan-once', action='store_true', help='Interrupt scans during navigation and verify stopped recovery.')
    failures.add_argument('--drop-wheels-once', action='store_true', help='Interrupt wheel samples and verify encoder-based odometry recovery.')
    parser.add_argument('--navigation-only', action='store_true', help='Verify scan-and-return and that no UP/DOWN command is sent.')
    parser.add_argument('--operator-control', action='store_true', help='Verify direct velocity routing, no lift calls and no soft-feedback cancellation.')
    parser.add_argument('--qr-delay', type=float, default=1.2, help='Delay the correct rack QR after arrival.')
    parser.add_argument('--discover-qr', action='store_true', help='Discover the unknown suffix on the expected rack and reject the wrong rack.')
    args = parser.parse_args()
    if args.operator_control and not args.navigation_only:
        parser.error('--operator-control requires --navigation-only')
    if args.navigation_only and (args.fail_nav or args.fail_nav_after_lift):
        parser.error('Pickup/drop failure injection requires the full mission fixture.')
    if os.getenv('ROS_DOMAIN_ID') != '93' or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        sys.exit('Requires ROS_DOMAIN_ID=93 and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST.')
    run(args.log_dir.expanduser().resolve(), args.fail_nav, args.fail_nav_after_lift,
        args.drop_scan_once,args.drop_wheels_once,args.qr_delay,args.navigation_only,args.discover_qr,args.operator_control)
