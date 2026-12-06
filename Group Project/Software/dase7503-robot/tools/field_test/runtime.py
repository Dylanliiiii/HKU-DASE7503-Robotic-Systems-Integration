#!/usr/bin/env python3
"""Attended field test. No task deadline, velocity relay, or feedback-age gate."""
import argparse
from datetime import datetime, timezone
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
MAP = REPO/'navigation/field_mapping/maps/field_rescan_20261120_175620.yaml'
DATA = Path.home()/'dase7503_data/field_operator'


def interrupted(*_):
    raise KeyboardInterrupt


def stop_children(children):
    for child in reversed(children):
        if child.poll() is None:
            child.send_signal(signal.SIGINT)
    for child in reversed(children):
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            child.terminate()
            child.wait(timeout=3)


def stack(mode='d'):
    profile = os.environ.get('DASE_SPEED_PROFILE', 'commissioning')
    serial = Path('/dev/serial/by-id')
    lidar = serial/'usb-1a86_USB_Single_Serial_5A6C035055-if00'
    chassis = serial/'usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
    lock_dir = Path.home()/'.cache/dase7503'
    lock_dir.mkdir(parents=True, exist_ok=True)
    DATA.mkdir(parents=True, exist_ok=True)
    children, logs = [], []
    with (lock_dir/'field-demo.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        for port in (lidar, chassis):
            if not port.is_char_device():
                raise RuntimeError(f'未发现设备: {port}')
            if subprocess.run(['fuser', str(port)], capture_output=True).returncode == 0:
                raise RuntimeError(f'串口已被其他程序占用: {port}')
        commands = {
            'lidar': ['ros2', 'run', 'oradar_lidar', 'oradar_scan', '--ros-args',
                      '-p', 'device_model:=MS200', '-p', f'port_name:={lidar}',
                      '-p', 'baudrate:=230400', '-p', 'scan_topic:=/scan',
                      '-p', 'frame_id:=laser', '-p', 'clockwise:=false', '-p', 'motor_speed:=10'],
            'chassis': ['ros2', 'launch', 'dase7503_chassis_bridge', 'lift.launch.py',
                        f'port:={chassis}', 'cmd_vel_topic:=/mission/cmd_vel',
                        'status_period:=0.1', 'enable_motion:=false'],
            'odometry': ['ros2', 'run', 'dase7503_chassis_bridge', 'wheel_odometry'],
            'navigation': ['ros2', 'launch', 'dase7503_nav', 'navigation.launch.py',
                           f'map:={MAP}', f'speed_profile:={profile}', 'cargo:=empty',
                           'control_mode:=operator', 'cmd_vel_out:=/mission/cmd_vel',
                           # Operator flow localizes first, then starts Nav2:
                           # without map->odom the navigation lifecycle bringup
                           # would abort on global_costmap activation.
                           'autostart:=false'],
        }
        if mode == 'full':
            commands['navigation'].append(f'mission_plan:={HERE / "plan_four_racks.json"}')
        try:
            for name, cmd in commands.items():
                log = (DATA/(name+'.log')).open('ab', buffering=0)
                logs.append(log)
                children.append(subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT))
            print(f'准备服务运行中：{mode}，速度档 {profile}，底盘停用。执行 run/run-full 后定位并发车。', flush=True)
            while True:
                for child in children:
                    if child.poll() is not None:
                        raise RuntimeError(f'组件退出: PID {child.pid}, code {child.returncode}; 查看 {DATA}')
                time.sleep(.5)
        finally:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            stop_children(children)
            for log in logs:
                log.close()


def ros_session(name):
    import rclpy
    rclpy.init()
    return rclpy.create_node(name)


def call(node, kind, name, request, seconds=5):
    import rclpy
    client = node.create_client(kind, name)
    if not client.wait_for_service(timeout_sec=seconds):
        raise RuntimeError(f'服务未启动: {name}; 先执行 prepare，再用 status 查看日志。')
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
    if not future.done():
        raise RuntimeError(f'服务无响应: {name}')
    return future.result()


def board_action(action):
    import rclpy
    from std_srvs.srv import Trigger
    node = ros_session('field_operator_'+action)
    try:
        name = '/chassis/reset_fault' if action == 'reset' else '/chassis/stop'
        reply = call(node, Trigger, name, Trigger.Request())
        if not reply.success:
            raise RuntimeError(reply.message)
        print(reply.message, flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def localize(output):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from lifecycle_msgs.srv import GetState
    from nav2_msgs.srv import ClearEntireCostmap, ManageLifecycleNodes
    from std_srvs.srv import Trigger, Empty
    node = ros_session('field_operator_localize')
    data = {}
    try:
        reply = call(node, Trigger, '/chassis/stop', Trigger.Request())
        if not reply.success:
            raise RuntimeError(reply.message)
        node.create_subscription(LaserScan, '/scan', lambda m: data.update(scan=m), qos_profile_sensor_data)
        node.create_subscription(String, '/chassis/state', lambda m: data.update(wheels=json.loads(m.data)), qos_profile_sensor_data)
        def bridge_status(message):
            for status in message.status:
                if status.name == 'chassis_bridge':
                    data['bridge'] = {v.key: json.loads(v.value) for v in status.values}
        node.create_subscription(DiagnosticArray, '/chassis/status', bridge_status, 10)
        # nav2_amcl publishes /amcl_pose as reliable/volatile. A TRANSIENT_LOCAL
        # subscriber does not match that publisher, which made the localize loop
        # spin on /request_nomotion_update forever and blocked nav activation.
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 lambda m: data.update(amcl=m),
                                 QoSProfile(depth=2))
        print('定位：等候当前雷达与车轮数据；保持车身不动。Ctrl-C 可结束。', flush=True)
        while not all(k in data for k in ('scan', 'wheels', 'bridge')):
            rclpy.spin_once(node, timeout_sec=.1)
        w = data['wheels']
        if data['bridge'].get('latched_fault'):
            raise RuntimeError('底盘历史故障: '+data['bridge']['latched_fault']+'；处理后显式执行 reset。')
        if w.get('fault') or w.get('active') or max(map(abs, w['speed_mm_s'])) > 10:
            raise RuntimeError('底盘未停稳或仍有控制板故障，先 stop；处理故障后可显式 reset。')
        m = data['scan']
        points = [[r*math.cos(m.angle_min+i*m.angle_increment), r*math.sin(m.angle_min+i*m.angle_increment)]
                  for i, r in enumerate(m.ranges) if math.isfinite(r) and m.range_min <= r <= min(4., m.range_max)]
        if not points:
            raise RuntimeError('雷达没有有效距离数据。')
        obs = {'latest': {'scan': {'points': points, 'stamp': m.header.stamp.sec+m.header.stamp.nanosec/1e9}}}
        (output/'observation.json').write_text(json.dumps(obs))
        env = dict(os.environ, DASE_FIELD_RUN=str(output), DASE_FIELD_MAP=str(MAP))
        subprocess.run([sys.executable, str(HERE/'localize_scan.py')], env=env, check=True)
        best = json.loads((output/'registration.json').read_text())['candidates'][0]

        def node_state(name):
            return call(node, GetState, f'/{name}/get_state', GetState.Request()).current_state.id

        def start_manager(manager, names, seconds):
            if all(node_state(name) == 3 for name in names):
                return
            print(f'启动 {manager} ...', flush=True)
            call(node, ManageLifecycleNodes, manager + '/manage_nodes',
                 ManageLifecycleNodes.Request(command=0), seconds)
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.1)
                if all(node_state(name) == 3 for name in names):
                    return
            raise RuntimeError(f'{manager} 未能激活: '
                               + ', '.join(f'{name}={node_state(name)}' for name in names))

        # prepare 时还没有 map->odom，navigation 生命周期不能提前激活；
        # 先启动定位，设置起点后再启动导航。
        start_manager('/lifecycle_manager_localization', ('map_server', 'amcl'), 60)
        publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        while publisher.get_subscription_count() == 0:
            rclpy.spin_once(node, timeout_sec=.1)
        x, y, yaw = best['base_pose']
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rclpy.time.Time(nanoseconds=node.get_clock().now().nanoseconds-100000000).to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = .01
        msg.pose.covariance[35] = .02
        data.pop('amcl', None)
        publisher.publish(msg)
        print('已设置当前起点；等候 AMCL 更新。', flush=True)
        def stamp_ns(stamp):
            return stamp.sec*10**9+stamp.nanosec
        client = node.create_client(Empty, '/request_nomotion_update')
        pending = None
        while 'amcl' not in data or stamp_ns(data['amcl'].header.stamp) < stamp_ns(msg.header.stamp):
            rclpy.spin_once(node, timeout_sec=.1)
            if client.service_is_ready() and (pending is None or pending.done()):
                pending = client.call_async(Empty.Request())
        node.destroy_client(client)
        # 定位完成后再激活导航；global_costmap 需要 map->base_link。
        start_manager('/lifecycle_manager_navigation',
                      ('planner_server', 'smoother_server', 'controller_server',
                       'behavior_server', 'bt_navigator', 'velocity_smoother'), 90)
        # Refresh dynamic observations at the corrected pose. Static geometry
        # remains, and the live laser immediately fills the obstacle layers.
        for label in ('global', 'local'):
            call(node, ClearEntireCostmap, f'/{label}_costmap/clear_entirely_{label}_costmap', ClearEntireCostmap.Request())
        print('定位完成；使用已准备的货架坐标，开始本次任务。', flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def run(mode='d'):
    DATA.mkdir(parents=True, exist_ok=True)
    output = DATA/datetime.now(timezone.utc).strftime('run_%Y%m%dT%H%M%S_%fZ')
    output.mkdir()
    children = []
    print(f'日志目录: {output}', flush=True)
    plan = HERE / ('plan_four_racks.json' if mode == 'full' else 'plan.json')
    command = ['ros2', 'run', 'decision', 'run_mission', str(plan),
               '--execute', '--platform-manually-low', '--operator-control',
               '--nav-timeout', '0', '--qr-timeout', '0', '--log-dir', str(output)]
    if mode == 'd':
        command.append('--navigation-only')
    (output/'plan.json').write_text(plan.read_text())
    try:
        localize(output)
        with (output/'recorder.log').open('w') as log:
            children.append(subprocess.Popen(['ros2', 'bag', 'record', '-o', str(output/'telemetry'), '--topics',
                '/chassis/state', '/chassis/status', '/chassis/command_sent', '/mission/cmd_vel',
                '/odom', '/scan', '/amcl_pose', '/perception/qr', '/mission/cargo_state',
                '/navigation_map'], stdout=log, stderr=subprocess.STDOUT))
            result = subprocess.run(command)
        return result.returncode
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            board_action('stop')
        finally:
            stop_children(children)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['stack', 'run', 'stop', 'reset'])
    parser.add_argument('--mode', choices=['d', 'full'], default='d')
    args = parser.parse_args()
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    try:
        if args.action == 'stack':
            stack(args.mode)
        elif args.action == 'run':
            return run(args.mode)
        else:
            board_action(args.action)
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as error:
        print(f'ERROR: {error}', file=sys.stderr, flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
