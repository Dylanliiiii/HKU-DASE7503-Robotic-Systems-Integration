#!/usr/bin/env python3
"""Independent full ABCD mission with simulation geometry; no mission deadline."""
import argparse
from datetime import datetime, timezone
import fcntl
import hashlib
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
PLAN = json.loads((HERE/'plan.json').read_text())
MAP = REPO / PLAN['map']
LOCALIZATION_MAP = REPO / PLAN['localization_map']
DATA = Path.home()/'dase7503_data/full_mission'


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


def stack(mode='full'):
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
            'camera': ['ros2', 'launch', 'robot_bringup', 'camera.launch.py', 'orientation:='+os.environ.get('DASE_CAMERA_ORIENTATION', '180')],
            'lidar': ['ros2', 'run', 'oradar_lidar', 'oradar_scan', '--ros-args',
                      '-p', 'device_model:=MS200', '-p', f'port_name:={lidar}',
                      '-p', 'baudrate:=230400', '-p', 'scan_topic:=/scan',
                      '-p', 'frame_id:=laser', '-p', 'clockwise:=false', '-p', 'motor_speed:=10'],
            'chassis': ['ros2', 'launch', 'dase7503_chassis_bridge', 'lift.launch.py',
                        f'port:={chassis}', 'cmd_vel_topic:=/mission/cmd_vel',
                        'status_period:=0.1', 'enable_motion:=false', 'operator_control:=true'],
            'odometry': ['ros2', 'run', 'dase7503_chassis_bridge', 'wheel_odometry',
                         '--ros-args', '-p', 'operator_control:=true'],
            'navigation': ['ros2', 'launch', 'dase7503_nav', 'navigation.launch.py',
                           f'map:={MAP}', f'speed_profile:={profile}', 'cargo:=empty',
                           'control_mode:=operator', 'cmd_vel_out:=/mission/cmd_vel',
                           # Operator flow localizes first, then starts Nav2:
                           # without map->odom the navigation lifecycle bringup
                           # would abort on global_costmap activation.
                           'autostart:=false', f'localization_map:={LOCALIZATION_MAP}'],
        }
        if mode == 'full':
            commands['navigation'].append(f'mission_plan:={HERE / "plan.json"}')
        try:
            for name, cmd in commands.items():
                log = (DATA/(name+'.log')).open('ab', buffering=0)
                logs.append(log)
                children.append(subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT))
            print(f'完整任务服务运行中，速度档 {profile}。放到 START 并朝向 START 码，执行 run 后定位并开始 ABCD 搬运。', flush=True)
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


def call(node, kind, name, request, seconds=None, client=None, discovery_wait=0.):
    import rclpy
    owned = client is None
    if owned:
        client = node.create_client(kind, name)
    try:
        if seconds is not None:
            if not client.wait_for_service(timeout_sec=seconds):
                raise RuntimeError(f'服务未启动: {name}; 先执行 prepare，再用 status 查看日志。')
        else:
            while not client.wait_for_service(timeout_sec=5.):
                print(f'等候服务出现: {name}；Ctrl-C 可结束。', flush=True)
        # Discovery reports an endpoint before its first data exchange has
        # necessarily completed. Lifecycle clients are also created early.
        ready_at = time.monotonic() + discovery_wait
        while time.monotonic() < ready_at:
            rclpy.spin_once(node, timeout_sec=max(0., min(.1, ready_at-time.monotonic())))
        future = client.call_async(request)
        if seconds is None:
            while not future.done():
                rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
                if not future.done():
                    print(f'等候服务回复: {name}（请求只发送一次）；Ctrl-C 可结束。', flush=True)
        else:
            rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
        if not future.done():
            raise RuntimeError(f'服务无响应: {name}')
        return future.result()
    finally:
        if owned:
            node.destroy_client(client)


def seed_amcl(node, publisher, msg, data):
    """Repeat the stationary initial pose until a fresh AMCL pose acknowledges it.

    This is only called before any mission process or motion enable exists.
    Unlike a drive/lift request, an initial pose can safely be resent while
    stationary. Keep the operator's no-deadline policy and report progress.
    """
    import rclpy
    from std_srvs.srv import Empty
    def stamp_ns(stamp):
        return stamp.sec*10**9+stamp.nanosec

    def matches_seed(amcl):
        # A fresh publication can still describe the previous initial pose if
        # this seed was lost. Do not acknowledge that stale localization.
        actual, expected = amcl.pose.pose, msg.pose.pose
        def yaw(q):
            return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        return (math.hypot(actual.position.x-expected.position.x,
                           actual.position.y-expected.position.y) <= .20
                and abs(math.remainder(yaw(actual.orientation)-yaw(expected.orientation), math.tau)) <= .35)

    data.pop('amcl', None)
    first_stamp = None
    sends = 0
    next_send = next_update = next_report = time.monotonic()
    pending = None
    client = node.create_client(Empty, '/request_nomotion_update')
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=.1)
            amcl = data.get('amcl')
            if (first_stamp is not None and amcl is not None
                    and stamp_ns(amcl.header.stamp) >= first_stamp and matches_seed(amcl)):
                print(f'已收到本次 AMCL 更新（起点发送 {sends} 次）。', flush=True)
                return
            now = time.monotonic()
            if now >= next_send and publisher.get_subscription_count() > 0:
                # Refresh the timestamp so a repeated initial pose does not
                # fall outside the odometry TF cache during a long wait.
                msg.header.stamp = rclpy.time.Time(
                    nanoseconds=node.get_clock().now().nanoseconds-100000000).to_msg()
                if first_stamp is None:
                    first_stamp = stamp_ns(msg.header.stamp)
                publisher.publish(msg)
                sends += 1
                next_send = now+1.
            if (now >= next_update and client.service_is_ready()
                    and (pending is None or pending.done())):
                pending = client.call_async(Empty.Request())
                next_update = now+1.
            if now >= next_report:
                print(f'等候 AMCL 确认起点：已发送 {sends} 次，'
                      f'接收端 {publisher.get_subscription_count()}；保持车身静止，Ctrl-C 可结束。', flush=True)
                next_report = now+5.
    finally:
        node.destroy_client(client)


def board_action(action):
    import rclpy
    from std_srvs.srv import Trigger
    node = ros_session('field_operator_'+action)
    try:
        name = '/chassis/reset_fault' if action == 'reset' else '/chassis/stop'
        # Bounded cleanup after a task ends; not a running-mission deadline.
        reply = call(node, Trigger, name, Trigger.Request(), seconds=5)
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
    from std_srvs.srv import Trigger
    node = ros_session('field_operator_localize')
    data = {}
    try:
        # Keep these clients alive through scan matching and localization so
        # navigation startup is not the first exchange on a just-created link.
        managers = {name: node.create_client(ManageLifecycleNodes, name+'/manage_nodes')
                    for name in ('/lifecycle_manager_localization', '/lifecycle_manager_navigation')}
        publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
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
        # A volatile reader accepts both volatile and transient-local AMCL
        # publishers, and the fresh stamp below excludes a cached old pose.
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 lambda m: data.update(amcl=m),
                                 QoSProfile(depth=2))
        print('定位：等候当前雷达与车轮数据；保持车身不动。Ctrl-C 可结束。', flush=True)
        while not all(k in data for k in ('scan', 'wheels', 'bridge')):
            rclpy.spin_once(node, timeout_sec=.1)
        w = data['wheels']
        if data['bridge'].get('latched_fault'):
            raise RuntimeError('底盘报告故障: '+data['bridge']['latched_fault']+'；处理后显式执行 reset。')
        if w.get('fault'):
            raise RuntimeError('控制板报告故障；停止请求已发送，请查看具体故障信息。')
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

        def start_manager(manager, names):
            if all(node_state(name) == 3 for name in names):
                return
            print(f'启动 {manager} ...', flush=True)
            reply = call(node, ManageLifecycleNodes, manager + '/manage_nodes',
                         ManageLifecycleNodes.Request(command=0),
                         client=managers[manager], discovery_wait=1.)
            if not reply.success:
                raise RuntimeError(f'{manager} 返回启动失败: '
                                   + ', '.join(f'{name}={node_state(name)}' for name in names))
            while True:
                rclpy.spin_once(node, timeout_sec=.1)
                if all(node_state(name) == 3 for name in names):
                    return

        # prepare 时还没有 map->odom，navigation 生命周期不能提前激活；
        # 先启动定位，设置起点后再启动导航。
        start_manager('/lifecycle_manager_localization', ('map_server', 'localization_map_server', 'amcl'))
        x, y, yaw = best['base_pose']
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = rclpy.time.Time(nanoseconds=node.get_clock().now().nanoseconds-100000000).to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = .01
        msg.pose.covariance[35] = .02
        seed_amcl(node, publisher, msg, data)
        # 定位完成后再激活导航；global_costmap 需要 map->base_link。
        start_manager('/lifecycle_manager_navigation',
                      ('planner_server', 'smoother_server', 'controller_server',
                       'behavior_server', 'bt_navigator', 'velocity_smoother'))
        # Refresh dynamic observations at the corrected pose. Static geometry
        # remains, and the live laser immediately fills the obstacle layers.
        for label in ('global', 'local'):
            call(node, ClearEntireCostmap, f'/{label}_costmap/clear_entirely_{label}_costmap', ClearEntireCostmap.Request())
        print('定位完成；使用已准备的货架坐标，开始本次任务。', flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def run(mode='full', resume_rack=None, skip_qr=False):
    DATA.mkdir(parents=True, exist_ok=True)
    output = DATA/datetime.now(timezone.utc).strftime('run_%Y%m%dT%H%M%S_%fZ')
    output.mkdir()
    children = []
    print(f'日志目录: {output}', flush=True)
    plan = HERE / 'plan.json'
    import yaml
    profile_name = os.environ.get('DASE_SPEED_PROFILE', 'commissioning')
    motion_profile = os.environ.get('DASE_MOTION_PROFILE', 'efficient')
    if motion_profile not in ('baseline', 'efficient'):
        raise ValueError('DASE_MOTION_PROFILE must be baseline or efficient')
    profile = yaml.safe_load((REPO/'navigation/dase7503_nav/config/speed_profiles.yaml').read_text())[profile_name]
    geometry = yaml.safe_load((REPO/'navigation/dase7503_nav/config/robot_geometry.yaml').read_text())
    command = ['ros2', 'run', 'decision', 'run_mission', str(plan),
               '--execute', '--platform-manually-low', '--operator-control',
               '--nav-timeout', '0', '--qr-timeout', '0', '--log-dir', str(output),
               '--linear-speed', str(profile['linear']), '--angular-speed', str(profile['angular']),
               '--motion-profile', motion_profile,
               '--laser-x', str(geometry['laser_xyz'][0]), '--laser-y', str(geometry['laser_xyz'][1]),
               '--laser-yaw', str(geometry['laser_rpy'][2])]
    if skip_qr:
        command.append('--skip-qr')
    if resume_rack:
        command.extend(['--resume-rack', resume_rack])
    (output/'plan.json').write_text(plan.read_text())
    (output/'execution.json').write_text(json.dumps({
        'resume_rack': resume_rack, 'skip_qr': skip_qr,
        'localization': 'retained' if resume_rack else 'START_scan_match',
        'speed_profile': profile_name, 'motion_profile': motion_profile,
        'source_root': str(REPO),
        'source_sha256': {name:hashlib.sha256((REPO/name).read_bytes()).hexdigest() for name in (
            'ros_ws/src/decision/decision/mission.py', 'ros_ws/src/decision/decision/docking.py',
            'ros_ws/src/decision/decision/cargo_scene.py',
            'ros_ws/src/camera_scan/camera_scan/decoder.py', 'ros_ws/src/camera_scan/camera_scan/image_scanner.py',
            'tools/full_mission/plan.json',
            'navigation/dase7503_nav/config/full_mission_through_no_recovery.xml')}
        }, indent=2)+'\n')
    try:
        if resume_rack:
            print(f'从 {resume_rack} 架前续跑，沿用当前定位；本次扫码为人工跳过。', flush=True)
        else:
            localize(output)
        with (output/'recorder.log').open('w') as log:
            children.append(subprocess.Popen(['ros2', 'bag', 'record', '-o', str(output/'telemetry'), '--topics',
                '/chassis/state', '/chassis/status', '/chassis/command_sent', '/mission/cmd_vel',
                '/odom', '/scan', '/amcl_pose', '/perception/qr', '/perception/qr_status', '/mission/cargo_state',
                '/navigation_map', '/localization_map', '/map', '/scan_navigation', '/tf', '/tf_static',
                '/global_costmap/costmap', '/global_costmap/published_footprint',
                '/local_costmap/costmap', '/local_costmap/published_footprint', '/plan'], stdout=log, stderr=subprocess.STDOUT))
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
    parser.add_argument('--mode', choices=['full'], default='full')
    parser.add_argument('--resume-rack', choices=['A'], default=None)
    parser.add_argument('--skip-qr', action='store_true')
    args = parser.parse_args()
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    try:
        if args.action == 'stack':
            stack(args.mode)
        elif args.action == 'run':
            return run(args.mode, args.resume_rack, args.skip_qr)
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
