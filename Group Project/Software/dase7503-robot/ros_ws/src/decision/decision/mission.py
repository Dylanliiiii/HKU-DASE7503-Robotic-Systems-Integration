"""Run the DASE7503 task using Nav2, camera observations, and the v5 lift bridge."""

import argparse
import json
import math
import os
import signal
import time
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from camera_scan.parser import parse_payload
from decision.mission_qr import matches as qr_matches, rack_target
from decision.cargo_scene import CargoScene, compose, relative_pose, planner_footprint, reorient_loaded_base
from decision.navigation_recovery import RetreatPlanner, grid_free
from decision.docking import StraightDock, OpenSpaceDock, SidewaysDock, QrAdjustment, ReverseExit, ForwardExit, RackDock, anchor_target, deskew_points
from dase7503_chassis_bridge.lift_client import LiftClient
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose, NavigateThroughPoses
from nav2_msgs.srv import ClearEntireCostmap
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import GetParameters, SetParameters
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from robot_interfaces.msg import QrObservation
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

REHEARSAL_DOMAIN = '93'
LEGS = ('scan', 'pickup', 'drop', 'exit')
CANDIDATE = '/navigation/cmd_vel_candidate'
MOTOR_INPUT = '/mission/cmd_vel'


class NavigationBlocked(RuntimeError):
    """Nav2 has no collision-free path/control; bounded escape may help."""


class FeedbackUnavailable(RuntimeError):
    """A sensor/localization interruption that may recover after stopping."""


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def read_plan(path, navigation_only=False):
    plan = json.loads(path.read_text())
    if not isinstance(plan, dict) or not isinstance(plan.get('racks'), list) or not plan['racks']:
        raise ValueError('The plan must contain a nonempty racks list.')
    if plan.get('execution_ready') is False:
        raise ValueError('This is an unapproved candidate plan; resolve its blocking items first.')
    if plan.get('mode') == 'navigation_only' and not navigation_only:
        raise ValueError('This plan requires --navigation-only; it does not authorize pickup or lifting.')
    if 'start_departure_yaw' in plan:
        check_pose([0., 0., plan['start_departure_yaw']])
    if 'continuous_transit' in plan and type(plan['continuous_transit']) is not bool:
        raise ValueError('continuous_transit must be boolean.')
    for search_key in ('rack_qr_search', 'end_qr_search'):
        if search_key not in plan:
            continue
        search = plan[search_key]
        offset_limit = .03 if search_key == 'end_qr_search' else .02
        if (not isinstance(search,dict) or any(
                type(search.get(k)) not in (int,float) or not math.isfinite(search[k])
                or not low <= search[k] <= high for k,low,high in
                (('wait_seconds',1.,5.),('linear_mps',.005,.04)))):
            raise ValueError('QR search needs a 1-5s wait and 0.005-0.04m/s speed.')
        offsets = search.get('offsets_m')
        if (not isinstance(offsets,list) or not 1 <= len(offsets) <= 6
                or any(type(v) not in (int,float) or not math.isfinite(v) or abs(v) > offset_limit for v in offsets)
                or offsets[-1] != 0. or any(abs(b-a) > offset_limit+1e-9 for a,b in zip([0.]+offsets,offsets))):
            raise ValueError('QR search must stay within its 2cm rack / 3cm END offset and step limits, and finish at the origin.')
    if 'navigation_recovery' in plan:
        recovery = plan['navigation_recovery']
        if (type(recovery.get('attempts')) is not int or not 1 <= recovery['attempts'] <= 3
                or type(recovery.get('replan_attempts', 2)) is not int
                or not 0 <= recovery.get('replan_attempts', 2) <= 3
                or any(type(recovery.get(k)) not in (int,float) or not math.isfinite(recovery[k])
                       or not 0 < recovery[k] <= bound for k,bound in
                       (('distance_m',.10), ('speed_mps',.05), ('stalled_seconds',30.)))):
            raise ValueError('Invalid bounded navigation recovery configuration.')
    seen = set()
    for rack in plan['racks']:
        if not isinstance(rack, dict):
            raise ValueError('Each rack entry must be an object.')
        _, letter = rack_target(rack)
        if letter in seen:
            raise ValueError('Each rack must have a unique rack letter.')
        seen.add(letter)
        for leg in (('scan',) if navigation_only else LEGS):
            check_pose(rack[leg])
        for waypoint in rack.get('approach', []):
            check_pose(waypoint)
        if 'drop_approach' in rack:
            check_pose(rack['drop_approach'])
        delivery = rack.get('delivery_mode','forward')
        exit_direction = rack.get('exit_direction','reverse_straight')
        if delivery not in ('forward','reverse') or exit_direction not in ('reverse_straight','forward_straight'):
            raise ValueError('Unknown delivery mode or straight exit direction.')
        if delivery == 'reverse':
            if (letter != 'D' or exit_direction != 'forward_straight' or 'carry_heading' in rack
                    or 'drop_approach' not in rack or 'transit_center' not in plan):
                raise ValueError('Reverse D delivery needs its aisle center, staging pose and forward exit.')
            check_pose(plan['transit_center'])
            for key in ('drop','drop_approach'):
                if abs(abs(math.remainder(rack['pickup'][2]-rack[key][2],math.tau))-math.pi) > .02:
                    raise ValueError('Reverse delivery references must face opposite the pickup heading.')
            approach = relative_pose(rack['drop_approach'],rack['drop'])
            if approach[0] <= 0 or abs(approach[1]) > .001 or abs(approach[2]) > .001:
                raise ValueError('Reverse delivery must retain the original straight placement corridor.')
        elif exit_direction != 'reverse_straight':
            raise ValueError('Forward exit requires the reverse D delivery plan.')
        path = rack.get('scan_path','staged')
        if path not in ('staged','align_x_then_sideways','navigate_direct'):
            raise ValueError('Unknown scan_path.')
        for key in ('scan_approach','scan_shift'):
            if key in rack:
                check_pose(rack[key])
        if path != 'staged' and 'scan_approach' not in rack:
            raise ValueError('A direct scan path requires scan_approach.')
        if 'scan_stage_required' in rack and type(rack['scan_stage_required']) is not bool:
            raise ValueError('scan_stage_required must be boolean.')
        if path != 'staged' and ('scan_passage' in rack or 'scan_approach_slowdown_m' in rack):
            raise ValueError('Direct scan paths cannot bypass a configured narrow passage.')
        if 'carry_heading' in rack:
            if ('transit_center' not in plan or type(rack['carry_heading']) not in (int,float)
                    or not math.isfinite(rack['carry_heading'])):
                raise ValueError('A loaded heading change needs a finite heading and transit center.')
            check_pose(plan['transit_center'])
        if 'scan_approach_slowdown_m' in rack:
            distance = rack['scan_approach_slowdown_m']
            if (type(distance) not in (int, float) or not math.isfinite(distance)
                    or distance <= 0 or 'scan_approach' not in rack):
                raise ValueError('Boundary approach needs a positive finite slowdown distance and staging pose.')
        if 'scan_passage' in rack:
            profile = rack['scan_passage']
            if (not isinstance(profile, dict) or any(
                    type(profile.get(k)) not in (int,float) or not math.isfinite(profile[k])
                    or not 0 < profile[k] <= bound
                    for k,bound in (('linear_mps',.15),('angular_radps',.25)))
                    or 'scan_approach' not in rack or 'scan_shift' not in rack):
                raise ValueError('Narrow scan passage needs staging/shift poses and bounded speeds.')
            check_pose(rack['scan_approach'])
            check_pose(rack['scan_shift'])
            offset = relative_pose(rack['scan_approach'],rack['scan_shift'])
            if abs(offset[0]) > .001 or abs(offset[2]) > .001:
                raise ValueError('Narrow scan passage must be sideways with a constant heading.')
    if 'end' in plan:
        check_pose(plan['end'])
    if 'end_from_final_exit' in plan:
        if type(plan['end_from_final_exit']) is not bool:
            raise ValueError('end_from_final_exit must be boolean.')
        if plan['end_from_final_exit'] and ('end' not in plan or max(seen) != 'D'):
            raise ValueError('Direct END approach requires END and D as the last carried rack.')
    return plan


def check_pose(pose):
    if not isinstance(pose, list) or len(pose) != 3 or not all(
        type(value) in (int, float) and math.isfinite(value) for value in pose
    ):
        raise ValueError('Each waypoint must be [x_m, y_m, yaw_rad] in the map frame.')


class Mission(Node):
    def __init__(self, args, log):
        super().__init__('dase7503_mission')
        self.args = args
        self.log = log
        self.wheels = {}
        self.bridge = {}
        self.received = {}
        self.odom_pose = None
        self.odom_velocity = (0.,0.,0.)
        self.odom_sequence = 0
        self.latest_scan = None
        self.navigation_grid = None
        self.navigation_recovery = {}
        self.qr_expected = None
        self.qr_since_ns = 0
        self.qr = None
        self.qr_latest = None
        self.goal = None
        self.goal_request = None
        self.moving = False
        self.owns_chassis = False
        self.localization_ok = False
        self.drive_error = None
        self.readiness = {}
        self.lift = LiftClient(self, operator_control=args.operator_control)
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.navigator_through = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
        self.route_waypoints = None
        self.route_generation = 0
        self.enable = self.create_client(SetBool, '/chassis/set_enabled')
        self.stop = self.create_client(Trigger, '/chassis/stop')
        self.service_clients = {}
        # Discover once while preflight/localization runs, not at each stop.
        for kind, service in ((GetParameters, '/controller_server/get_parameters'),
                              (SetParameters, '/controller_server/set_parameters'),
                              (SetParameters, '/cargo_support/set_parameters'),
                              (SetParameters, '/local_costmap/local_costmap/set_parameters'),
                              (SetParameters, '/global_costmap/global_costmap/set_parameters'),
                              (ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap'),
                              (ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')):
            self.cached_service(kind, service)
        # Operator mode lets Nav2's smoother feed the bridge directly. The
        # mission owns enable/stop and sequencing, not a second velocity gate.
        self.velocity = None if args.operator_control else self.create_publisher(Twist, MOTOR_INPUT, 1)
        # Nav2 and the short docking controller share the existing smoother;
        # only velocity_smoother publishes the chassis command in operator mode.
        self.dock_velocity = self.create_publisher(Twist, '/navigation/cmd_vel_raw', 1)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(String, '/chassis/state', self.on_wheels, qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray, '/chassis/status', self.on_bridge, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/navigation_map',
            lambda msg: setattr(self, 'navigation_grid', msg),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        amcl_qos = QoSProfile(depth=1)  # AMCL publisher is reliable/volatile.
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_localization, amcl_qos)
        self.create_subscription(QrObservation, '/perception/qr', self.on_qr, 10)
        if not args.operator_control:
            self.create_subscription(Twist, CANDIDATE, self.on_velocity, 1)

    def event(self, event, **fields):
        record = {'event': event, 'timestamp': datetime.now(timezone.utc).isoformat(),
                  'rehearsal': self.args.rehearsal, **fields}
        self.log.write(json.dumps(record, ensure_ascii=False) + '\n')
        self.log.flush()
        # Per-frame diagnostics need not synchronously stall the control loop.
        # All task boundaries, QR results and lift requests remain durable.
        now = time.monotonic()
        if event not in ('RACK_TRACKING', 'DOCK_PHASE') or now-getattr(self, 'last_log_sync', -math.inf) >= 1.:
            os.fsync(self.log.fileno())
            self.last_log_sync = now
        self.get_logger().info(f'{event} {fields}')

    def stamp_fresh(self, stamp, seconds):
        age = self.get_clock().now().nanoseconds - stamp_ns(stamp)
        return -50_000_000 <= age <= seconds * 10**9

    def on_wheels(self, msg):
        self.wheels = json.loads(msg.data)
        self.received['wheels'] = time.monotonic()

    def on_bridge(self, msg):
        for status in msg.status:
            if status.name == 'chassis_bridge':
                self.bridge = {item.key: json.loads(item.value) for item in status.values}
                self.received['bridge'] = time.monotonic()

    def on_scan(self, msg):
        self.latest_scan = msg
        if self.stamp_fresh(msg.header.stamp, .5) and sum(
            math.isfinite(distance) and msg.range_min <= distance <= msg.range_max
            for distance in msg.ranges
        ) >= 30:
            self.received['scan'] = time.monotonic()

    def on_odom(self, msg):
        if msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link':
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            self.odom_pose = (p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
            v = msg.twist.twist
            self.odom_velocity = (v.linear.x, v.linear.y, v.angular.z)
            self.odom_sequence += 1
        if (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                and self.stamp_fresh(msg.header.stamp, .5)):
            self.received['odom'] = time.monotonic()

    def on_localization(self, msg):
        covariance = msg.pose.covariance
        self.localization_ok = msg.header.frame_id == 'map' and all(
            0 <= covariance[index] <= limit for index, limit in ((0, .04), (7, .04), (35, .09))
        )

    def on_qr(self, msg):
        # Observations made at START or in transit are not rack confirmations.
        # A bounded search belongs to the active scan stage too. Keep its first
        # valid new frame and stop before scan_code is allowed to finish.
        if self.qr_expected is None or self.qr is not None:
            return
        parsed = parse_payload(msg.raw_text)
        if (msg.valid and qr_matches(self.qr_expected, msg.raw_text)
                and msg.simulated == self.args.rehearsal
                and msg.kind == parsed.kind and msg.rack == parsed.rack
                and msg.team_token == parsed.team_token
                and stamp_ns(msg.header.stamp) > self.qr_since_ns
                and (self.args.operator_control or self.stamp_fresh(msg.header.stamp, 1.0))):
            self.qr = msg
            self.qr_latest = msg

    def on_velocity(self, msg):
        if self.args.operator_control:
            return
        if not self.moving or self.drive_error:
            return
        axes = (msg.linear.x, msg.linear.y, msg.angular.z)
        if not all(math.isfinite(value) for value in axes):
            self.drive_error = 'Nav2 emitted a nonfinite velocity.'
            self.velocity.publish(Twist())
            return
        # A crashed mission stops publishing to the bridge's independent watchdog.
        scale = min(1., .30 / max(math.hypot(*axes[:2]), 1e-9))
        limited = Twist()
        limited.linear.x, limited.linear.y = axes[0] * scale, axes[1] * scale
        limited.angular.z = max(-.60, min(.60, axes[2]))
        self.velocity.publish(limited)

    def pose(self):
        try:
            tf = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time())
        except TransformException:
            return None
        # AMCL may timestamp map→odom slightly in the future. The composed
        # transform also depends on the independently checked fresh odometry.
        age = (self.get_clock().now().nanoseconds - stamp_ns(tf.header.stamp)) / 1e9
        if not self.args.operator_control and not -.5 <= age <= .5:
            return None
        p, q = tf.transform.translation, tf.transform.rotation
        return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))

    def health_problem(self):
        now = time.monotonic()
        if not self.args.operator_control:
            for name, limit in (('bridge', .65), ('wheels', .45), ('odom', .5), ('scan', .5)):
                if now - self.received.get(name, -math.inf) > limit:
                    return f'{name} feedback missing or stale'
        if self.bridge.get('latched_fault'):
            return 'Chassis fault latched: '+str(self.bridge['latched_fault'])
        if self.bridge.get('phase') != 'READY':
            return 'Chassis bridge phase is '+repr(self.bridge.get('phase'))+' (expected READY)'
        if self.bridge.get('firmware') != 'DASE7503-PI-KEYS-5 READY':
            return 'Chassis firmware identity mismatch: '+repr(self.bridge.get('firmware'))
        if self.wheels.get('fault'):
            return 'Board reported fault (drive_fault='+repr(self.wheels.get('drive_fault'))+')'
        if not self.args.operator_control and (self.pose() is None or not self.localization_ok):
            return 'AMCL localization unavailable or uncertainty too high'
        return self.drive_error

    def diagnostic_snapshot(self):
        # Capture before halt spins ROS again, so the original failure is not
        # replaced by the later STOP/idle feedback in the abort record.
        return {'bridge': dict(self.bridge), 'wheels': dict(self.wheels),
                'lift': self.lift.get_status(), 'map_pose': self.pose()}

    def idle(self):
        w = self.wheels
        return (not self.bridge.get('motion_enabled', True) and w.get('active') is False
                and len(w.get('speed_mm_s', [])) == 4
                and max(map(abs, w['speed_mm_s'])) <= 10
                and not any(w.get('command', [1])) and not any(w.get('target_mm_s', [1])))

    def recoverable_feedback(self, problem):
        if self.drive_error or self.bridge.get('latched_fault') or self.wheels.get('fault'):
            return False
        return (problem.endswith('feedback missing or stale')
                or problem == 'AMCL localization unavailable or uncertainty too high')

    def wait_for(self, condition, seconds, description, check=True):
        deadline = math.inf if seconds == 0 else time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.05)
            if check and (problem := self.health_problem()):
                raise (FeedbackUnavailable if self.recoverable_feedback(problem) else RuntimeError)(problem)
            if condition():
                return
        raise TimeoutError(description)

    def result(self, future, seconds, description, check=True):
        self.wait_for(future.done, seconds, description, check)
        return future.result()

    def settle(self):
        if self.args.operator_control:
            # STOP/disable was already requested by the preceding command.
            # Operator sequencing proceeds without a wheel-feedback dwell.
            return
        since = None

        def continuously_idle():
            nonlocal since
            now = time.monotonic()
            since = (since if since is not None else now) if self.idle() else None
            return since is not None and now - since >= .60

        self.wait_for(continuously_idle, 4., 'Wheel feedback did not confirm rest.')

    def set_enabled(self, value):
        reply = self.result(self.enable.call_async(SetBool.Request(data=value)), 0 if self.args.operator_control else 2., 'Chassis enable timeout.')
        if not reply.success:
            raise RuntimeError(reply.message)

    def scan_code(self, expected):
        self.qr_expected = None
        self.qr = None
        self.qr_latest = None
        if getattr(self.args, 'skip_qr', False):
            self.event('QR_SKIPPED', expected=expected, reason='operator_request')
            print(f'[跳过扫码 / QR SKIPPED] {expected} | 显式测试模式 / explicit test mode', flush=True)
            return
        self.qr_since_ns = self.get_clock().now().nanoseconds
        self.qr_expected = expected
        label = (f'货架 {expected[4]} / Rack {expected[4]}' if expected.startswith('RACK')
                 else {'START': '起点 / START', 'END': '终点 / END'}.get(expected, expected))
        # scan/end navigation returns only after its heading alignment. Reset
        # old observations here and accept only images captured after arrival.
        # The camera publishes the original image stamp on every decoded frame.
        print(f'[扫码中 / SCANNING] {label} | 目标 / Target: {expected} | '
              '正在读取到达后的新图像 / Waiting for a new camera frame after arrival', flush=True)
        self.event('WAIT_QR', expected=expected, after_image_stamp_ns=self.qr_since_ns)
        search = (getattr(self,'end_qr_search',None) if expected == 'END' else
                  getattr(self,'rack_qr_search',None) if expected[:5] in ('RACKA','RACKB','RACKC','RACKD') else None)
        # START stays stationary. END must explicitly opt in and, like a rack
        # scan, remain empty; every offset is relative to the original stop.
        if getattr(getattr(self,'scene',None),'attached',None) is not None:
            search = None
        origin = getattr(self,'odom_pose',None) if search else None
        origin = tuple(origin) if origin is not None else None
        if search and origin is None:
            self.event('QR_ADJUST_UNAVAILABLE',expected=expected,reason='no_scan_stop_odometry')
            search = None
        offsets = iter(search['offsets_m'] if search else ())
        next_adjustment = time.monotonic()+search['wait_seconds'] if search else math.inf

        def received_or_adjust():
            nonlocal next_adjustment
            # An observation received in this spin wins over a due adjustment.
            if self.qr is not None:
                return True
            if time.monotonic() < next_adjustment:
                return False
            try:
                offset = next(offsets)
            except StopIteration:
                next_adjustment = math.inf
                self.event('QR_ADJUST_EXHAUSTED',expected=expected,action='wait_stationary_at_original_stop')
                return False
            # A successfully decoded, validated new frame remains useful during
            # a bounded search. Discarding those frames stranded the recorded END
            # run. The motion routine stops and awaits fresh rest feedback.
            self.adjust_for_qr(expected,origin,offset,search['linear_mps'])
            if self.qr is not None:
                return True
            # Keep the original arrival cutoff, including for delayed decoding
            # of a valid frame captured during the just-completed search.
            self.event('WAIT_QR',expected=expected,after_image_stamp_ns=self.qr_since_ns,offset_m=offset)
            next_adjustment = time.monotonic()+search['wait_seconds']
            return False

        retries = 0 if self.args.operator_control else self.args.feedback_retries
        try:
            for attempt in range(retries+1):
                try:
                    self.wait_for(received_or_adjust, self.args.qr_timeout, f'No fresh QR for {expected}.')
                    break
                except FeedbackUnavailable as error:
                    if attempt == retries:raise
                    self.recover_feedback('qr:'+expected, str(error), attempt+1)
            msg = self.qr
        finally:
            # Ending or cancelling this stage closes it to later observations.
            self.qr_expected = None
        image_stamp = stamp_ns(msg.header.stamp)
        captured = datetime.fromtimestamp(image_stamp/1e9, timezone.utc).isoformat(timespec='milliseconds')
        self.event('QR_SAVED', expected=expected, raw_text=msg.raw_text, kind=msg.kind, rack=msg.rack,
                   team_token=msg.team_token, image_stamp_ns=image_stamp, image_time_utc=captured,
                   simulated=msg.simulated)
        print(f'[扫码成功 / QR CONFIRMED] {label} | 完整码 / Text: {msg.raw_text} | '
              f'拍摄时间 / Captured UTC: {captured}', flush=True)

    def adjust_for_qr(self, expected, origin, offset, speed):
        """Move a bounded distance from the original stop, then scan at rest."""
        if self.goal is not None or self.goal_request is not None:
            raise RuntimeError('A Nav2 action still owns the chassis during QR adjustment.')
        controller = QrAdjustment(origin,offset,speed,end_search=expected=='END')
        self.event('QR_ADJUST_BEGIN',expected=expected,origin_odom=origin,offset_m=offset,linear_mps=speed)
        print(f'[扫码微调] {expected} | 相对原停车点 {offset*100:+.0f} cm，停稳后重扫',flush=True)
        last_sequence = -1
        stop_sequence = None
        try:
            self.set_enabled(True)
            self.moving = True
            while True:
                rclpy.spin_once(self,timeout_sec=.05)
                if problem := self.health_problem():
                    raise RuntimeError(problem)
                if self.qr is not None and stop_sequence is None:
                    stop_sequence = self.odom_sequence
                    self.publish_stop_velocity()
                    self.set_enabled(False)
                    self.event('QR_FOUND_DURING_ADJUST',expected=expected,
                               image_stamp_ns=stamp_ns(self.qr.header.stamp))
                # Lost feedback pauses this optional motion; it does not add a
                # mission deadline or repeat an old velocity indefinitely.
                if (self.odom_pose is None or time.monotonic()-self.received.get('odom',-math.inf) > .35):
                    self.publish_stop_velocity()
                    continue
                if self.odom_sequence == last_sequence:
                    continue
                last_sequence = self.odom_sequence
                command = controller.command(self.odom_pose,self.odom_velocity)
                if stop_sequence is not None:
                    self.publish_stop_velocity()
                    # STOP acceptance is not wheel rest. Require an odometry
                    # sample received after STOP and the same search rest limits.
                    if (self.odom_sequence > stop_sequence and
                            math.hypot(*self.odom_velocity[:2]) <= .01 and
                            abs(self.odom_velocity[2]) <= .03):
                        break
                    continue
                msg = Twist()
                msg.linear.x = command.vx
                self.dock_velocity.publish(msg)
                if command.done:
                    break
        finally:
            self.moving = False
            self.publish_stop_velocity()
            self.set_enabled(False)
        self.event('QR_ADJUST_STOPPED',expected=expected,offset_m=offset,actual_relative=relative_pose(origin,self.odom_pose),
                   along_error=command.along_error,speed_mps=math.hypot(*self.odom_velocity[:2]),
                   reason='qr_found' if stop_sequence is not None else 'offset_reached')

    def recover_feedback(self, leg, reason, attempt):
        """Stop and cancel before waiting; never automatically replay lift commands."""
        boot = (self.lift.get_status().get('board') or {}).get('boot')
        if boot is None:raise RuntimeError('Lift board identity unavailable for recovery.')
        self.moving = False
        self.publish_stop_velocity()
        self.event('FEEDBACK_PAUSED', leg=leg, reason=reason, attempt=attempt)
        if not self.stop.service_is_ready():raise RuntimeError('Stop service unavailable during recovery.')
        reply = self.result(self.stop.call_async(Trigger.Request()), 2., 'Stop not acknowledged.', False)
        if not reply.success:raise RuntimeError('Stop was refused.')
        if self.goal_request is not None:
            self.goal = self.result(self.goal_request, 5., 'Pending goal not acknowledged.', False)
            self.goal_request = None
        if self.goal is not None and self.goal.accepted:
            self.result(self.goal.cancel_goal_async(), 2., 'Goal cancellation not acknowledged.', False)
            terminal = self.result(self.goal.get_result_async(), 3., 'Previous goal still active.', False)
            if terminal.status not in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
                raise RuntimeError('Previous goal has not terminated.')
        self.goal = None
        deadline = time.monotonic()+self.args.recovery_timeout
        settled = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.05)
            problem = self.health_problem()
            if problem and not self.recoverable_feedback(problem):raise RuntimeError(problem)
            lift = self.lift.get_status()
            board = lift.get('board') or {}
            if board and (board.get('boot') != boot or board.get('fault')):
                raise RuntimeError('Lift changed or faulted during recovery; operator recovery required.')
            ready = not problem and self.idle() and lift.get('fresh') and not lift.get('busy')
            now = time.monotonic()
            settled = (settled if settled is not None else now) if ready else None
            if settled is not None and now-settled >= .60:
                self.event('FEEDBACK_RECOVERED', leg=leg, attempt=attempt)
                return
        raise TimeoutError('Feedback did not recover while stopped; check sensors and localization.')

    def cached_service(self, kind, service):
        clients = getattr(self, 'service_clients', None)
        if clients is None:
            self.service_clients = clients = {}
        if service not in clients:
            clients[service] = self.create_client(kind, service)
        return clients[service]

    def controller_doubles(self, names, values=None):
        """Batch one server's reads/writes; callers retain actual values for rollback."""
        names = tuple(names)
        if not names or len(set(names)) != len(names):
            raise ValueError('Controller parameter names must be nonempty and unique.')
        if values is not None and (set(values) != set(names) or any(
                not math.isfinite(float(values[name])) for name in names)):
            raise ValueError('Controller values must be finite and match the requested names.')
        kind = GetParameters if values is None else SetParameters
        service = '/controller_server/'+('get_parameters' if values is None else 'set_parameters')
        client = self.cached_service(kind, service)
        if not client.wait_for_service(timeout_sec=None if self.args.operator_control else 5.):
            raise RuntimeError('Goal checker parameter service unavailable: '+service)
        request = (GetParameters.Request(names=list(names)) if values is None else
                   SetParameters.Request(parameters=[Parameter(name=name, value=ParameterValue(
                       type=ParameterType.PARAMETER_DOUBLE, double_value=float(values[name]))) for name in names]))
        reply = self.result(client.call_async(request), 0 if self.args.operator_control else 5.,
                            'Goal checker parameter service did not respond.', check=False)
        if values is None:
            if len(reply.values) != len(names) or any(
                    value.type != ParameterType.PARAMETER_DOUBLE or not math.isfinite(value.double_value)
                    for value in reply.values):
                raise RuntimeError('Goal checker returned invalid double parameters.')
            return dict(zip(names, (value.double_value for value in reply.values)))
        # SetParameters can partially accept a batch. Never treat partial
        # success as permission to move; the enclosing finally restores ALL.
        if len(reply.results) != len(names) or any(not r.successful for r in reply.results):
            reasons = '; '.join(r.reason for r in reply.results if not r.successful)
            raise RuntimeError('Goal checker refused parameters: '+(reasons or 'missing parameter result'))
        return {name: float(values[name]) for name in names}

    def controller_double(self, name, value=None):
        return self.controller_doubles((name,), None if value is None else {name:value})[name]

    def goal_yaw_tolerance(self, value=None):
        return self.controller_double('goal_checker.yaw_goal_tolerance', value)

    def navigate(self, leg, waypoint, precise=False):
        if leg not in ('scan', 'end', 'drop_approach', 'transit', 'scan_approach'):
            return self.navigate_with_feedback(leg, waypoint, precise)
        previous = self.goal_yaw_tolerance()
        previous_turn = []
        try:
            scene = getattr(self, 'scene', None)
            carrying = scene is not None and scene.attached is not None
            empty_heading = None
            if (not carrying and leg in ('transit','scan_approach') and
                    getattr(getattr(self,'args',None),'motion_profile','baseline') == 'efficient'):
                pose = self.pose()
                if pose is not None and all(math.isfinite(v) for v in pose):
                    empty_heading = math.remainder(pose[2]-waypoint[2],math.tau)
            hold_empty_heading = empty_heading is not None and abs(empty_heading) <= .15
            if carrying or hold_empty_heading:
                # The mecanum can follow the same XY path while carrying
                # without Nav2 steering its yaw through 70 degrees. The
                # final short stage still corrects any actual heading error.
                names = ('FollowPath.max_vel_theta', 'FollowPath.min_speed_theta')
                previous_turn = list(self.controller_doubles(names).items())
                self.controller_doubles(names, dict.fromkeys(names, 0.))
                self.event('CARRY_TRANSLATION_ONLY' if carrying else 'EMPTY_TRANSLATION_ONLY',
                           leg=leg, previous=dict(previous_turn), heading_error=empty_heading)
            # Reach the position through Nav2's obstacle-aware path. Heading
            # belongs to the following local stage, avoiding a zero-velocity
            # Nav2 rotation stall after the XY goal has already been reached.
            self.goal_yaw_tolerance(math.pi)
            self.event('GOAL_YAW_OVERRIDE', leg=leg, previous=previous, temporary=math.pi)
            result = self.navigate_with_feedback(leg, waypoint, precise)
        except BaseException:
            self.halt()
            raise
        finally:
            try:
                try:
                    if previous_turn:
                        self.controller_doubles(dict(previous_turn), dict(previous_turn))
                finally:
                    self.goal_yaw_tolerance(previous)
                    self.event('GOAL_YAW_RESTORED', leg=leg, value=previous)
            except BaseException:
                self.halt()
                raise
        if leg in ('scan', 'end'):
            try:
                self.align_heading(leg, waypoint)
            except BaseException:
                self.halt()
                raise
        return result

    def navigate_route(self, leg, waypoints):
        """Continue through an empty, nearly straight route's original via point."""
        if (getattr(self,'route_waypoints',None) is not None or getattr(self,'goal',None) is not None
                or getattr(self,'goal_request',None) is not None):
            raise RuntimeError('A continuous navigation route is already active.')
        route = []
        for point in waypoints:
            if len(point) != 3 or not all(math.isfinite(v) for v in point):
                raise ValueError('Navigation route needs finite [x,y,yaw] goals.')
            if not route or tuple(point) != tuple(route[-1]):
                route.append(list(point))
        if not route:
            raise ValueError('Navigation route needs a goal.')
        if len(route) == 1:
            return self.navigate(leg,route[0])
        base = self.pose()
        scene = getattr(self,'scene',None)
        safe = (base is not None and all(math.isfinite(v) for v in base) and
                (scene is None or scene.attached is None) and
                abs(math.remainder(base[2]-route[-1][2],math.tau)) <= .15)
        if safe:
            points = [base]+route
            for a,b,c in zip(points,points[1:],points[2:]):
                incoming = (b[0]-a[0],b[1]-a[1])
                outgoing = (c[0]-b[0],c[1]-b[1])
                dot = sum(x*y for x,y in zip(incoming,outgoing))
                cross = incoming[0]*outgoing[1]-incoming[1]*outgoing[0]
                # DWB can cut a folding path and finish without visiting its
                # via point. Only the original straight empty aisle qualifies.
                if (math.hypot(*incoming)<.06 or math.hypot(*outgoing)<.06 or
                        dot<=0 or abs(math.atan2(cross,dot))>math.radians(10)):
                    safe = False
                    break
        if not safe:
            self.event('NAV_ROUTE_SPLIT',leg=leg,reason='loaded_misaligned_or_turning_route')
            for point in route[:-1]:
                self.navigate('transit',point)
            return self.navigate(leg,route[-1])
        self.route_waypoints = route
        self.event('NAV_ROUTE_BEGIN',leg=leg,waypoints=route,via_radius_m=.06)
        try:
            return self.navigate(leg,route[-1])
        finally:
            self.route_waypoints = None

    def route_feedback(self, generation, submitted, message):
        # A failed/cancelled action can still deliver queued feedback. Never
        # let it prune a later route or increase the remaining checkpoint list.
        current = getattr(self,'route_waypoints',None)
        if current is None or generation != self.route_generation:
            return
        remaining = message.feedback.number_of_poses_remaining
        if not 1 <= remaining <= len(submitted) or remaining >= len(current):
            return
        passed = current[:-remaining]
        self.route_waypoints = [list(point) for point in submitted[-remaining:]]
        self.event('NAV_VIA_PASSED',passed=passed,remaining=self.route_waypoints)

    def align_heading(self, leg, waypoint):
        """Turn at the arrived scan/end position without XY correction."""
        if self.goal is not None or self.goal_request is not None:
            raise RuntimeError('A Nav2 action still owns the chassis during heading alignment.')
        self.wait_for(lambda: self.odom_pose is not None and self.pose() is not None,
                      0, 'Waiting for heading alignment odometry and map pose.')
        base, initial_odom = self.pose(), self.odom_pose
        target = anchor_target(base, initial_odom, (base[0], base[1], waypoint[2]))
        scene = getattr(self,'scene',None)
        angular = min(self.args.angular_speed,.55) if scene is not None and scene.attached is not None else self.args.angular_speed
        controller = StraightDock(target, self.args.linear_speed, angular,
                                  motion_profile=getattr(self.args,'motion_profile','baseline'))
        self.event('HEADING_BEGIN', leg=leg, position_odom=initial_odom[:2],
                   target_yaw_map=waypoint[2], target_yaw_odom=target[2], source='wheel_odometry',
                   angular=angular)
        self.publish_stop_velocity()
        self.set_enabled(True)
        self.moving = True
        last_sequence = -1
        while True:
            rclpy.spin_once(self, timeout_sec=.05)
            if problem := self.health_problem():
                raise RuntimeError(problem)
            if self.odom_sequence == last_sequence:
                continue
            last_sequence = self.odom_sequence
            if (leg == 'carry_heading' and math.dist(self.odom_pose[:2],initial_odom[:2]) > .03):
                self.publish_stop_velocity()
                self.set_enabled(False)
                self.moving = False
                raise RuntimeError('Loaded turn drifted more than 3cm from its stopped center.')
            # Hold the controller's XY inputs fixed as well as sending only
            # angular velocity. Wheel XY drift during rotation must not cause
            # an unsolicited sideways/forward correction at a QR stand.
            command = controller.command((target[0], target[1], self.odom_pose[2]),
                                         getattr(self,'odom_velocity',(0.,0.,0.)))
            msg = Twist()
            msg.angular.z = command.wz
            self.dock_velocity.publish(msg)
            if command.done:
                break
        self.moving = False
        self.publish_stop_velocity()
        self.set_enabled(False)
        self.settle()
        self.event('HEADING_ARRIVED_STOPPED', leg=leg, yaw_error=command.yaw_error,
                   stop_confirmation='command_only' if self.args.operator_control else 'wheel_feedback')

    def navigate_with_feedback(self, leg, waypoint, precise=False):
        feedback_left = 0 if self.args.operator_control else self.args.feedback_retries
        recovery_left = getattr(self, 'navigation_recovery', {}).get('attempts', 0)
        replan_left = self.navigation_recovery.get('replan_attempts', 2) if recovery_left else 0
        replan_attempt = 0
        attempt = 0
        while True:
            try:
                return self.navigate_once(leg, waypoint, precise)
            except FeedbackUnavailable as error:
                if feedback_left == 0:
                    raise
                feedback_left -= 1
                self.recover_feedback(leg, str(error), self.args.feedback_retries-feedback_left)
            except NavigationBlocked as error:
                if replan_left:
                    replan_left -= 1
                    replan_attempt += 1
                    self.refresh_before_replan(leg, str(error), replan_attempt)
                    self.event('NAV_REPLAN', leg=leg, attempt=replan_attempt,
                               mode='stationary', pose=waypoint)
                    continue
                if recovery_left == 0:
                    raise
                recovery_left -= 1
                attempt += 1
                if not self.retreat_for_navigation(leg, str(error), attempt):
                    raise NavigationBlocked(f'{error}; no verified free retreat, stopped') from error
                self.event('NAV_REPLAN', leg=leg, attempt=attempt, mode='after_retreat', pose=waypoint)

    def refresh_before_replan(self, leg, reason, attempt):
        """Hold stopped for fresh sensing before retrying the same Nav2 goal.

        No costmap clearing, lift repetition or direct motion. Allow a full
        second for the existing 2 Hz global costmap to integrate new scans.
        Missing sensing waits stopped; it never authorizes a stale retry.
        """
        if self.goal is not None or self.goal_request is not None:
            raise RuntimeError('Navigation still owns the chassis; refresh forbidden.')
        self.moving = False
        self.publish_stop_velocity()
        self.set_enabled(False)
        self.event('NAV_REPLAN_WAIT', leg=leg, reason=reason, attempt=attempt)
        after_ns = self.get_clock().now().nanoseconds
        since, last_stamp, frames = None, None, 0
        pending_scan = None
        last_diagnostic = -math.inf

        def observed_stopped():
            nonlocal since, last_stamp, frames, pending_scan, last_diagnostic
            self.publish_stop_velocity()
            now = time.monotonic()
            scan = self.latest_scan
            reason = None
            if not self.idle():
                reason = 'chassis_not_stopped'
            elif any(now-self.received.get(key, -math.inf) > .35
                     for key in ('wheels', 'odom', 'scan')):
                reason = 'feedback_not_fresh'
            elif scan is None or not self.stamp_fresh(scan.header.stamp, .35):
                reason = 'scan_not_fresh'
            elif self.pose() is None:
                reason = 'map_pose_unavailable'
            if reason:
                since, last_stamp, frames, pending_scan = None, None, 0, None
            else:
                if since is None:
                    since = now
                if pending_scan is None and stamp_ns(scan.header.stamp) > max(after_ns, last_stamp or 0):
                    pending_scan = scan
                if pending_scan is None:
                    return False
                # Retain this frame while its end-of-scan odometry arrives.
                # The newest scan is always ahead of TF on the real sensor;
                # replacing it or resetting the stationary dwell starves retry.
                stamp = stamp_ns(pending_scan.header.stamp)
                if not self.stamp_fresh(pending_scan.header.stamp, .35):
                    pending_scan = None
                    frames = 0
                    reason = 'pending_scan_expired'
                elif self.scan_odom_pose(pending_scan, end=True) is None:
                    reason = 'scan_tf_pending'
                    if any(v.get('reason') == 'past' for v in
                           getattr(self, 'scan_tf_failures', {}).values()):
                        pending_scan = None
                else:
                    last_stamp, pending_scan = stamp, None
                    frames += 1
                    return frames >= 3 and now-since >= 1.
            if reason and now-last_diagnostic >= 2.:
                self.event('NAV_REPLAN_OBSERVATION_WAIT', leg=leg, reason=reason,
                           fresh_scans=frames, tf_errors=dict(getattr(self, 'scan_tf_failures', {})))
                last_diagnostic = now
            return False

        self.wait_for(observed_stopped, 0, 'Waiting stopped for fresh navigation observations')
        self.event('NAV_REPLAN_READY', leg=leg, attempt=attempt, scan_stamp_ns=last_stamp,
                   fresh_scans=frames, stopped_seconds=time.monotonic()-since)

    def navigate_once(self, leg, waypoint, precise=False):
        route = getattr(self,'route_waypoints',None)
        self.event('NAV_START', leg=leg, pose=waypoint, via=route[:-1] if route else [])
        x, y, yaw = waypoint
        target = PoseStamped()
        target.header.frame_id = 'map'
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x, target.pose.position.y = float(x), float(y)
        target.pose.orientation.z, target.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.set_enabled(True)
        if route is None:
            self.goal_request = self.navigator.send_goal_async(NavigateToPose.Goal(pose=target))
        else:
            poses = []
            submitted = tuple(tuple(p) for p in route)
            for px,py,pa in submitted:
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.header.stamp = target.header.stamp
                pose.pose.position.x,pose.pose.position.y = float(px),float(py)
                pose.pose.orientation.z,pose.pose.orientation.w = math.sin(pa/2),math.cos(pa/2)
                poses.append(pose)
            self.route_generation = getattr(self,'route_generation',0)+1
            generation = self.route_generation
            self.goal_request = self.navigator_through.send_goal_async(NavigateThroughPoses.Goal(poses=poses),
                feedback_callback=lambda msg:self.route_feedback(generation,submitted,msg))
        self.goal = self.result(self.goal_request, 0 if self.args.operator_control else 5., 'Nav2 did not accept a goal in time.')
        self.goal_request = None
        if not self.goal.accepted:
            raise RuntimeError(f'Nav2 rejected {leg}.')
        self.moving = True
        self.wait_for(lambda: self.bridge.get('motion_enabled'), 0 if self.args.operator_control else 1., 'Chassis enable not confirmed.')
        finished = self.goal.get_result_async()

        progress_pose, progress_time = self.odom_pose, time.monotonic()
        blocked = False
        previous_xy_limits = []
        approach_deceleration = None
        edge_approach = (getattr(self, 'navigation_approach_distance', 0.)
                         if leg == 'scan_approach' else 0.)
        recovery = getattr(self, 'navigation_recovery', {})
        def monitor_goal():
            nonlocal progress_pose, progress_time, blocked, approach_deceleration
            if not self.bridge.get('motion_enabled'):
                raise RuntimeError('Chassis was disabled during navigation.')
            if finished.done():
                return True
            # Recorded A transit selected zero 7.2 cm before its goal with
            # coarse XY samples. Preserve the fine loaded window at higher
            # cruise limits, entering early enough for measured speed to decay
            # through the configured smoother deceleration and 0.25 s delay.
            scene = getattr(self, 'scene', None)
            base = self.pose() if edge_approach or (scene is not None and scene.attached is not None) else None
            fine_distance = .25
            if not previous_xy_limits and base is not None:
                if approach_deceleration is None:
                    approach_deceleration = min(abs(v) for v in self.controller_doubles(
                        ('FollowPath.decel_lim_x', 'FollowPath.decel_lim_y')).values())
                    if not math.isfinite(approach_deceleration) or approach_deceleration <= 0:
                        raise RuntimeError('Invalid navigation deceleration for fine approach.')
                speed = math.hypot(*getattr(self, 'odom_velocity', (0.,0.,0.))[:2])
                # Boundary approach must cover actual drive lag/coasting,
                # not only the configured command ramp. This conservative
                # envelope is also checked against the recorded D approach.
                decel = min(approach_deceleration, .25) if edge_approach else approach_deceleration
                lag = .40 if edge_approach else .25
                fine_distance = max(.25, edge_approach, .12 + lag*speed
                                    + max(0., speed*speed-.12*.12)/(2*decel))
            if (not previous_xy_limits and base is not None
                    and math.hypot(base[0]-x, base[1]-y) <= fine_distance):
                names = ('FollowPath.min_vel_x', 'FollowPath.max_vel_x',
                         'FollowPath.min_vel_y', 'FollowPath.max_vel_y')
                previous_xy_limits.extend(self.controller_doubles(names).items())
                self.controller_doubles(names, {name:max(-.12,min(.12,value)) for name,value in previous_xy_limits})
                self.event('NAV_FINE_TRANSLATION', leg=leg, distance_m=math.hypot(base[0]-x, base[1]-y),
                           entry_distance_m=fine_distance,
                           approach_policy='boundary' if edge_approach else 'loaded',
                           axis_limit_mps=.12, previous=dict(previous_xy_limits))
            current = self.odom_pose
            if current is not None and progress_pose is not None:
                if (math.dist(current[:2], progress_pose[:2]) >= .01
                        or abs(math.remainder(current[2]-progress_pose[2], math.tau)) >= .04):
                    progress_pose, progress_time = current, time.monotonic()
                if recovery and time.monotonic()-progress_time >= recovery['stalled_seconds']:
                    blocked = True
                    return True
            return False

        try:
            self.wait_for(monitor_goal, self.args.nav_timeout, f'Nav2 timed out on {leg}.')
            if blocked:
                # Stop first and await a terminal result before taking direct control.
                # A cancel acknowledgement alone does not release the controller.
                self.publish_stop_velocity()
                self.set_enabled(False)
                cancellation = self.result(self.goal.cancel_goal_async(), 0, 'Cancel blocked navigation')
                if not cancellation.goals_canceling and not finished.done():
                    raise RuntimeError('Nav2 refused cancellation; retreat forbidden.')
                self.result(finished, 0, 'Waiting for Nav2 to release the chassis')
            reply = finished.result()
            self.moving = False
            self.publish_stop_velocity()
            self.set_enabled(False)
            self.settle()
            self.goal = None
            if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code != 0:
                # Only explicit geometric/controller failures are recoverable.
                # TF, configuration, rejected goals and hardware faults propagate.
                recoverable = (reply.result.error_code in (104, 105, 106, 205, 208)
                               or (route is not None and reply.result.error_code in (305,308))
                               or (blocked and reply.status == GoalStatus.STATUS_CANCELED))
                error_type = NavigationBlocked if recoverable else RuntimeError
                raise error_type(f'Nav2 failed {leg}: status={reply.status}, error={reply.result.error_code}, stalled={blocked}')
            if route is not None and len(self.route_waypoints)>1:
                raise RuntimeError('Nav2 finished without confirming passage of every via point.')
            if precise:
                pose = self.pose()
                if pose is None:
                    raise RuntimeError('Localization became stale at the lift waypoint.')
                px, py, pyaw = pose
                if math.hypot(px - x, py - y) > self.args.position_tolerance or (
                    abs(math.remainder(pyaw - yaw, math.tau)) > self.args.yaw_tolerance
                ):
                    raise RuntimeError(f'{leg} is outside the configured lift pose tolerance.')
            self.event('NAV_ARRIVED_STOPPED', leg=leg,
                       stop_confirmation='command_only' if self.args.operator_control else 'wheel_feedback')
        except BaseException:
            if previous_xy_limits:
                self.halt()
            raise
        finally:
            if previous_xy_limits:
                try:
                    self.controller_doubles(dict(previous_xy_limits), dict(previous_xy_limits))
                    self.event('NAV_TRANSLATION_LIMITS_RESTORED', leg=leg,
                               values=dict(previous_xy_limits))
                except BaseException:
                    self.halt()
                    raise

    def retreat_for_navigation(self, leg, reason, attempt):
        """Retreat once, with fresh observations on every command, then replan."""
        if self.goal is not None or self.goal_request is not None:
            raise RuntimeError('Navigation still owns the chassis; retreat forbidden.')
        config = self.navigation_recovery
        self.event('NAV_RECOVERY_BEGIN', leg=leg, reason=reason, attempt=attempt,
                   distance_limit_m=config['distance_m'], speed_mps=config['speed_mps'])
        self.publish_stop_velocity()
        self.set_enabled(False)
        # Recovery is a new physical action, so it needs actual stationary wheel
        # feedback even when ordinary operator mode has no feedback deadline.
        self.wait_for(self.idle, 0, 'Waiting for stopped chassis before retreat')
        start, target, last_stamp = None, None, None
        progress, progress_time = None, time.monotonic()
        try:
            while True:
                rclpy.spin_once(self, timeout_sec=.05)
                if problem := self.health_problem():
                    raise RuntimeError(problem)
                scan = self.latest_scan
                # Missing sensing pauses this action; never replay old velocity.
                if (scan is None or not self.stamp_fresh(scan.header.stamp, .35)
                        or time.monotonic()-self.received.get('odom', -math.inf) > .35
                        or self.odom_pose is None or self.pose() is None):
                    self.publish_stop_velocity()
                    continue
                stamp = stamp_ns(scan.header.stamp)
                if stamp == last_stamp:
                    continue
                first, end = self.scan_odom_pose(scan), self.scan_odom_pose(scan, end=True)
                if first is None or end is None:
                    self.publish_stop_velocity()
                    continue
                # At 4 cm/s these bounds keep scan motion/latency error smaller
                # than the physical padding. Large motion must settle first.
                current = self.odom_pose
                if any(math.dist(p[:2], current[:2]) > .005 or
                       abs(math.remainder(p[2]-current[2], math.tau)) > .01 for p in (first,end)):
                    self.publish_stop_velocity()
                    continue
                last_stamp = stamp
                if self.scene is None or self.navigation_grid is None:
                    self.event('NAV_RECOVERY_UNAVAILABLE', leg=leg, reason='missing_scene_or_map')
                    return False
                scene = self.scene.snapshot()
                planner = RetreatPlanner(scan, scene['footprint'],
                    (self.args.laser_x,self.args.laser_y,self.args.laser_yaw), cargo_state=scene)
                base = self.pose()
                static_free = lambda poly: grid_free(self.navigation_grid, base, poly)
                if target is None:
                    delta = planner.choose(config['distance_m'], static_free)
                    if delta is None:
                        self.event('NAV_RECOVERY_UNAVAILABLE', leg=leg, reason='no_observed_free_escape',
                                   scan_stamp_ns=stamp, map_pose=base, scene_revision=scene.get('revision'),
                                   **planner.diagnostic())
                        return False
                    start = tuple(current)
                    target = compose(start, [*delta,0.])
                    progress, progress_time = current, time.monotonic()
                    self.event('NAV_RECOVERY_RETREAT', leg=leg, delta_base=delta, target_odom=target,
                               scan_stamp_ns=stamp, **planner.diagnostic())
                    self.set_enabled(True)
                    self.moving = True
                error = relative_pose(current, target)
                remaining = math.hypot(*error[:2])
                if remaining <= .008:
                    self.event('NAV_RECOVERY_COMPLETE', leg=leg, travelled_m=math.dist(start[:2],current[:2]))
                    return True
                if (math.dist(start[:2],current[:2]) > config['distance_m']+.015
                        or abs(math.remainder(start[2]-current[2],math.tau)) > .05):
                    self.event('NAV_RECOVERY_UNAVAILABLE', leg=leg, reason='unexpected_retreat_motion')
                    return False
                # Include extra swept space for smoother/watchdog stopping.
                lookahead = [v*(remaining+.02)/remaining for v in error[:2]]
                if not planner.clear(lookahead, static_free):
                    self.event('NAV_RECOVERY_UNAVAILABLE', leg=leg, reason='retreat_path_changed',
                               scan_stamp_ns=stamp, **planner.diagnostic())
                    return False
                if math.dist(progress[:2],current[:2]) >= .005:
                    progress, progress_time = current, time.monotonic()
                elif time.monotonic()-progress_time >= config['stalled_seconds']:
                    self.event('NAV_RECOVERY_UNAVAILABLE', leg=leg, reason='retreat_no_progress')
                    return False
                msg = Twist()
                speed = min(config['speed_mps'], remaining)
                msg.linear.x, msg.linear.y = (speed*v/remaining for v in error[:2])
                self.dock_velocity.publish(msg)
        finally:
            self.moving = False
            self.publish_stop_velocity()
            self.set_enabled(False)

    def scan_odom_pose(self, scan, end=False):
        """Look up a scan endpoint, retaining the TF failure's actual cause.

        Missing future odometry can arrive on the next callback. A scan before
        TF's earliest retained sample cannot become usable by waiting longer.
        Neither case is replaced by a latest-pose lookup or time extrapolation.
        """
        failures = getattr(self, 'scan_tf_failures', {})
        self.scan_tf_failures = failures
        endpoint = 'end' if end else 'start'
        failures.pop(endpoint, None)
        try:
            when = rclpy.time.Time.from_msg(scan.header.stamp)
            if end:
                when = when+Duration(seconds=max(0, len(scan.ranges)-1)*scan.time_increment)
            tf = self.tf.lookup_transform('odom', 'base_link', when)
        except TransformException as error:
            detail = str(error)
            lowered = detail.lower()
            # tf2 ExtrapolationException distinguishes past/future in its
            # diagnostic. Only an explicit past/earliest-buffer failure permits
            # discarding a frame; unknown/connectivity errors remain pending.
            past = 'extrapolation' in lowered and (
                'into the past' in lowered or 'earliest data' in lowered)
            future = 'extrapolation' in lowered and (
                'into the future' in lowered or 'latest data' in lowered)
            failures[endpoint] = dict(reason='past' if past else 'future' if future else 'unavailable',
                                      detail=detail)
            return None
        p, q = tf.transform.translation, tf.transform.rotation
        return p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def pickup(self, rack):
        """Centre the actual platform under observed legs, never a map fallback."""
        if self.goal is not None or self.goal_request is not None:
            raise RuntimeError('A Nav2 action still owns the chassis during pickup.')
        if self.scene is None:
            raise RuntimeError('Pickup needs the configured physical rack geometry.')
        self.wait_for(lambda: self.odom_pose is not None and self.pose() is not None,
                      0, 'Waiting for the rack detection seed.')
        seed = anchor_target(self.pose(), self.odom_pose, rack['pickup'])
        letter = rack_target(rack)[1]
        controller = RackDock(seed, self.scene.layout['leg_half_spacing'], self.scene.layout['leg_width'],
                              (self.args.laser_x, self.args.laser_y),
                              (self.args.lift_center_x, self.args.lift_center_y),
                              min(self.args.linear_speed,.20), min(self.args.angular_speed,.45),
                              motion_profile=getattr(self.args, 'motion_profile', 'baseline'))
        self.event('DOCK_BEGIN', leg='pickup', rack=letter, nominal_map=rack['pickup'],
                   source='live_lidar_legs', linear=controller.controller.linear, angular=controller.controller.angular,
                   motion_profile=controller.controller.motion_profile,
                   lift_center=[self.args.lift_center_x, self.args.lift_center_y],
                   scan_time_order=self.args.scan_time_order,
                   fine_center_radius=controller.fine_radius,
                   final_position_tolerance=controller.centering.position_tolerance,
                   final_yaw_tolerance=controller.centering.yaw_tolerance,
                   lift_center_source='CAD reference; assembled platform offset not yet measured')
        self.publish_stop_velocity()
        self.set_enabled(True)
        self.moving = True
        last_stamp = stamp_ns(self.latest_scan.header.stamp) if self.latest_scan is not None else None
        pending_scan, last_phase, observations = None, None, 0
        last_tf_log = -math.inf
        while True:
            rclpy.spin_once(self, timeout_sec=.05)
            if problem := self.health_problem():
                raise RuntimeError(problem)
            if pending_scan is None:
                scan = self.latest_scan
                if scan is None or (last_stamp is not None and stamp_ns(scan.header.stamp) <= last_stamp):
                    continue
                pending_scan = scan
            scan = pending_scan
            self.scan_tf_failures = {}
            scan_start = self.scan_odom_pose(scan)
            scan_pose = self.scan_odom_pose(scan, end=True)
            if scan_start is None or scan_pose is None or self.odom_pose is None:
                failures = dict(self.scan_tf_failures)
                if any(item['reason'] == 'past' for item in failures.values()):
                    # This scan is already outside TF history; waiting cannot
                    # repair it. Mark it consumed and select a newer frame.
                    self.event('RACK_SCAN_DROPPED', leg='pickup', rack=letter,
                               scan_stamp_ns=stamp_ns(scan.header.stamp),
                               reason='scan_before_odom_history', tf_errors=failures,
                               along_error=None, lateral_error=None, yaw_error=None)
                    last_stamp = stamp_ns(scan.header.stamp)
                    pending_scan = None
                elif time.monotonic()-last_tf_log >= 1.:
                    self.event('RACK_TRACKING', leg='pickup', rack=letter, phase='waiting_for_scan_tf',
                               scan_stamp_ns=stamp_ns(scan.header.stamp),
                               reason='scan_acquisition_time_not_in_odom_tf', tf_errors=failures,
                               along_error=None, lateral_error=None, yaw_error=None)
                    # Normal future-TF waits resolve after the next odometry
                    # message; do not turn every scan into two fsync/log events.
                    last_tf_log = time.monotonic()
                # Retain a future-TF pending scan even when a newer one arrives.
                # Normal callback ordering must not inject a zero-speed pulse.
                # Do not replay a previous velocity either: the existing stream
                # loss stop still applies if no new usable observation arrives.
                continue
            last_stamp = stamp_ns(scan.header.stamp)
            pending_scan = None
            lx, ly, la = self.args.laser_x, self.args.laser_y, self.args.laser_yaw
            indexed = [(i, (lx+r*math.cos(scan.angle_min+i*scan.angle_increment+la),
                            ly+r*math.sin(scan.angle_min+i*scan.angle_increment+la)))
                      for i, r in enumerate(scan.ranges)
                      if math.isfinite(r) and scan.range_min <= r <= scan.range_max]
            points = deskew_points(indexed, scan_start, scan_pose, len(scan.ranges),
                                   reverse=self.args.scan_time_order == 'reverse')
            observation = controller.observe(points, scan_pose, self.odom_pose, last_stamp,
                                             getattr(self,'odom_velocity',(0.,0.,0.)))
            command = observation.command
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = command.vx, command.vy, command.wz
            self.dock_velocity.publish(msg)
            observations += 1
            if command.phase != last_phase or command.done or observations % 5 == 0:
                fields = dict(leg='pickup', rack=letter, phase=command.phase, reason=observation.reason,
                              scan_stamp_ns=last_stamp,
                              along_error=command.along_error if observation.fit is not None else None,
                              lateral_error=command.lateral_error if observation.fit is not None else None,
                              yaw_error=command.yaw_error if observation.fit is not None else None)
                if observation.fit is not None:
                    fields.update(rack_relative=observation.rack_relative, rack_odom=observation.rack_odom,
                                  observed_legs=observation.fit.observed_legs,
                                  leg_half_spacing=list(controller.half_spacing),
                                  residual_m=observation.fit.mean_residual)
                self.event('RACK_TRACKING', **fields)
                last_phase = command.phase
            if command.done:
                break
        self.moving = False
        self.publish_stop_velocity()
        self.set_enabled(False)
        self.settle()
        geometry = self.scene.record_rack_geometry(letter, controller.half_spacing)
        self.event('DOCK_ARRIVED_STOPPED', leg='pickup', rack=letter, source='live_lidar_legs',
                   coarse_response=controller.controller.response.summary(),
                   fine_response=controller.centering.response.summary(),
                   rack_relative=observation.rack_relative, along_error=command.along_error,
                   lateral_error=command.lateral_error, yaw_error=command.yaw_error,
                   measured_rack_geometry=geometry,
                   final_position_tolerance=controller.centering.position_tolerance,
                   final_yaw_tolerance=controller.centering.yaw_tolerance,
                   stop_confirmation='command_only' if self.args.operator_control else 'wheel_feedback')
        return observation.rack_relative

    def dock(self, leg, waypoint, sideways=False, open_space=False):
        """Finish the short rack segment with continuous odometry feedback."""
        # navigate() has awaited the terminal action result before handing over.
        if self.goal is not None or self.goal_request is not None:
            raise RuntimeError('A Nav2 action still owns the chassis during docking.')
        self.wait_for(lambda: self.odom_pose is not None and self.pose() is not None,
                      0, 'Waiting for docking odometry and map pose.')
        initial_map, initial_odom = self.pose(), self.odom_pose
        target = anchor_target(initial_map, initial_odom, waypoint)
        passage = getattr(self,'scan_passage',None) if leg in ('scan_stage','scan_shift') else None
        motion_profile = getattr(self.args, 'motion_profile', 'baseline')
        scene = getattr(self,'scene',None)
        empty = scene is None or scene.attached is None
        if open_space and (not empty or sideways or leg not in ('scan','end_scan') or passage):
            raise RuntimeError('Simultaneous pose refinement is only for empty open scan areas.')
        if leg == 'exit':
            distance = getattr(self,'exit_distance',.36)
            direction = getattr(self,'exit_direction','reverse_straight')
            if direction not in ('reverse_straight','forward_straight'):
                raise ValueError('Unknown straight exit direction.')
            controller_type = ForwardExit if direction == 'forward_straight' else ReverseExit
            controller = controller_type(initial_odom,distance,min(self.args.linear_speed,.20),motion_profile=motion_profile)
            offset = controller.direction*distance
            target = compose(initial_odom,[offset,0.,0.])
            waypoint = compose(initial_map,[offset,0.,0.])
        elif passage:
            # D's measured narrow passage keeps its field-tested control law.
            motion_profile = 'baseline'
            controller_type = SidewaysDock if leg == 'scan_shift' else StraightDock
            controller = controller_type(target,min(self.args.linear_speed,passage['linear_mps']),
                min(self.args.angular_speed,passage['angular_radps']),position_tolerance=.008,yaw_tolerance=.025)
        else:
            if sideways and not empty:
                raise RuntimeError('Direct sideways scan approach requires an empty chassis.')
            lateral_transit = (sideways or leg in ('scan_shift', 'exit_clear')) and empty
            faster_empty = empty and motion_profile == 'efficient'
            # Higher limits only for empty local travel. Rack pickup, loaded docking,
            # straight rack exits and QR adjustment retain their own limits.
            linear = ((.55 if faster_empty else .35) if lateral_transit else
                      .30 if faster_empty else .22)
            angular = ((1.60 if leg=='scan' else 1.40) if open_space else .90) if faster_empty else .55
            controller_type = (OpenSpaceDock if open_space and faster_empty else
                               SidewaysDock if sideways else StraightDock)
            controller = controller_type(target,min(self.args.linear_speed,linear),
                                         min(self.args.angular_speed,angular),motion_profile=motion_profile)
        self.event('DOCK_BEGIN', leg=leg, target_map=waypoint, target_odom=target,
                   source='actual_drop_heading' if leg=='exit' else 'wheel_odometry',
                   linear=controller.linear, angular=0. if leg=='exit' else controller.angular,
                   narrow_passage=bool(passage), motion_profile=motion_profile, initial_map=initial_map,
                   sideways_first=sideways, simultaneous_pose=open_space and motion_profile=='efficient')
        self.set_enabled(True)
        self.moving = True
        last_sequence, last_phase = -1, None
        while True:
            rclpy.spin_once(self, timeout_sec=.05)
            if problem := self.health_problem():
                raise RuntimeError(problem)
            # New control output follows actual odometry updates. There is no
            # extra sensor-age deadline or automatic task cancellation here.
            if self.odom_sequence == last_sequence:
                continue
            last_sequence = self.odom_sequence
            command = controller.command(self.odom_pose,getattr(self,'odom_velocity',(0.,0.,0.)))
            if command.phase != last_phase:
                self.event('DOCK_PHASE', leg=leg, phase=command.phase)
                last_phase = command.phase
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = command.vx, command.vy, command.wz
            self.dock_velocity.publish(msg)
            if command.done:
                break
        self.moving = False
        self.publish_stop_velocity()
        self.set_enabled(False)
        self.settle()
        self.event('DOCK_ARRIVED_STOPPED', leg=leg, along_error=command.along_error,
                   response=controller.response.summary(),
                   lateral_error=command.lateral_error, yaw_error=command.yaw_error,
                   stop_confirmation='command_only' if self.args.operator_control else 'wheel_feedback')

    def run_lift(self, operation, request, estimate, completed):
        self.event('LIFT_REQUEST', operation=operation)
        result = self.result(request(), 0 if self.args.operator_control else 9., f'Lift {operation} did not complete.')
        if result.estimated_position != estimate or result.command_completed != completed:
            raise RuntimeError(f'Unexpected lift result: {result}')
        self.event('LIFT_CONFIRMED', operation=operation, request_id=result.request_id,
                   command_completed=result.command_completed, estimated_position=estimate,
                   position_verified=result.position_verified)

    def apply_scene(self):
        state = self.scene.snapshot()
        # Both ordinary Nav2 planners must agree on the current body/load
        # envelope. Keep the actual polygon in cargo_state for rack handling.
        envelope = json.dumps(planner_footprint(state['footprint']))
        for service, name, value in (
            ('/cargo_support/set_parameters', 'scene_state', json.dumps(state)),
            ('/local_costmap/local_costmap/set_parameters', 'footprint', envelope),
            ('/global_costmap/global_costmap/set_parameters', 'footprint', envelope),
        ):
            client = self.cached_service(SetParameters, service)
            if not client.wait_for_service(timeout_sec=None if self.args.operator_control else 5.):
                raise RuntimeError(f'Carry component missing: {service}')
            parameter = Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value))
            reply = self.result(client.call_async(SetParameters.Request(parameters=[parameter])), 0 if self.args.operator_control else 5., service)
            if len(reply.results) != 1 or not reply.results[0].successful:
                raise RuntimeError(reply.results[0].reason if reply.results else 'missing scene result')
        # The required scene change/clearing remains; only connection setup is reused.
        for label in ('global', 'local'):
            client = self.cached_service(ClearEntireCostmap, f'/{label}_costmap/clear_entirely_{label}_costmap')
            if client.wait_for_service(timeout_sec=None if self.args.operator_control else 5.):
                self.result(client.call_async(ClearEntireCostmap.Request()), 0 if self.args.operator_control else 5., 'Costmap refresh')
        self.event('CARGO_SCENE', **state)

    def ready(self):
        self.readiness = {'health': self.health_problem(), 'navigator': self.navigator.server_is_ready(),
                          'enable_service': self.enable.service_is_ready(),
                          'lift_fresh': self.lift.get_status().get('fresh')}
        if getattr(self,'continuous_transit',False):
            self.readiness['navigator_through'] = self.navigator_through.server_is_ready()
            if not self.readiness['navigator_through']:
                return False
        if self.readiness['health'] or not self.readiness['navigator'] or not self.readiness['enable_service']:
            return False
        bridge = ('chassis_bridge', '/')
        input_endpoints = self.get_subscriptions_info_by_topic(MOTOR_INPUT)
        old_endpoints = self.get_subscriptions_info_by_topic(CANDIDATE)
        self.readiness.update(input_subscribers=[(e.node_name,e.node_namespace) for e in input_endpoints],
                              candidate_subscribers=[(e.node_name,e.node_namespace) for e in old_endpoints],
                              input_publishers=len(self.get_publishers_info_by_topic(MOTOR_INPUT)))
        if self.args.operator_control:
            publishers = self.get_publishers_info_by_topic(MOTOR_INPUT)
            return (any((e.node_name, e.node_namespace) == bridge for e in input_endpoints)
                    and len(publishers) == 1 and publishers[0].node_name == 'velocity_smoother'
                    and self.pose() is not None)
        return (any((e.node_name, e.node_namespace) == bridge for e in input_endpoints)
                and not any((e.node_name, e.node_namespace) == bridge for e in old_endpoints)
                and len(self.get_publishers_info_by_topic(MOTOR_INPUT)) == 1
                and self.lift.get_status().get('fresh'))

    def run(self, plan):
        resume_rack = getattr(self.args, 'resume_rack', None)
        if resume_rack and (resume_rack != 'A' or self.args.navigation_only or
                            {rack_target(r)[1] for r in plan['racks']} != {'A', 'B', 'C', 'D'}):
            raise ValueError('Resume currently supports only A before any pickup, with the complete ABCD carry plan.')
        self.navigation_recovery = dict(plan.get('navigation_recovery', {}))
        self.rack_qr_search = plan.get('rack_qr_search')
        self.end_qr_search = plan.get('end_qr_search')
        self.continuous_transit = (plan.get('continuous_transit',False) and
                                  getattr(self.args,'motion_profile','baseline') == 'efficient')
        self.exit_distance = plan.get('exit_distance_m',.36)
        self.event('PREFLIGHT')
        self.wait_for(self.ready, 0 if self.args.operator_control else 30.,
                      'Preflight failed. Check Nav2, v5 bridge input, scan, odometry, and localization.', False)
        self.owns_chassis = True
        self.set_enabled(False)
        self.settle()
        return_pose = self.pose()
        if return_pose is None:
            raise RuntimeError('No fresh starting pose for this task.')
        self.scene = CargoScene(plan['scene']) if 'scene' in plan and not self.args.navigation_only else None
        if self.scene is not None:
            self.apply_scene()
        if not self.args.operator_control or not self.args.navigation_only:
            self.run_lift('INIT', self.lift.begin_task, 'down', False)
        if resume_rack:
            # The original run stopped at A's scan pose before its first pickup.
            # Retain the active localization; the initial cargo scene is valid.
            self.event('MISSION_RESUMED', rack=resume_rack, stage='before_pickup', pose=return_pose)
        else:
            self.scan_code('START')
            if 'start_departure_yaw' in plan:
                self.align_heading('start_departure', [*return_pose[:2], plan['start_departure_yaw']])
        # Carry tasks follow the teacher-confirmed A -> B -> C -> D rule,
        # even if an older plan lists its entries in a different order.
        racks = (plan['racks'] if self.args.navigation_only else
                 sorted(plan['racks'], key=lambda rack: rack_target(rack)[1]))
        direct_end = bool(plan.get('end_from_final_exit',False)) and not self.args.navigation_only
        for rack_index,rack in enumerate(racks):
            if rack_target(rack)[1] != resume_rack:
                for waypoint in rack.get('approach', []):
                    self.navigate('approach', waypoint)
                scan_path = rack.get('scan_path','staged')
                if scan_path == 'navigate_direct':
                    # The opposite D face is reachable from the open aisle.
                    # Position with Nav2, then refine XY and face the QR locally.
                    self.navigate('scan_approach',rack['scan_approach'])
                    self.dock('scan',rack['scan'],open_space=True)
                elif 'scan_approach' in rack:
                    duplicate = ('transit_center' in plan and
                                 tuple(plan['transit_center']) == tuple(rack['scan_approach']) and
                                 getattr(self.args, 'motion_profile', 'baseline') == 'efficient')
                    if duplicate:
                        # The same exact pose occurs twice for A in the field
                        # plan. Keep the approach action and its braking policy.
                        self.event('NAV_DUPLICATE_MERGED', rack=rack_target(rack)[1],
                                   pose=rack['scan_approach'], retained_leg='scan_approach')
                    combined = (self.continuous_transit and 'transit_center' in plan and not duplicate
                                and not rack.get('scan_passage') and not rack.get('scan_approach_slowdown_m'))
                    if 'transit_center' in plan and not duplicate and not combined:
                        self.navigate('transit', plan['transit_center'])
                    self.navigation_approach_distance = rack.get('scan_approach_slowdown_m', 0.)
                    try:
                        if combined:
                            self.navigate_route('scan_approach',[plan['transit_center'],rack['scan_approach']])
                        else:
                            self.navigate('scan_approach', rack['scan_approach'])
                    finally:
                        self.navigation_approach_distance = 0.
                    # Nav2's ordinary 6 cm goal tolerance is not the start of
                    # the close approach. Align and centre in the open aisle,
                    # then use the two explicit body-sized approach segments.
                    self.scan_passage = rack.get('scan_passage')
                    try:
                        if scan_path == 'align_x_then_sideways':
                            # B first centres in the aisle beside START. A/C
                            # can align X at the final camera standoff directly.
                            if rack.get('scan_stage_required',False):
                                self.dock('scan_stage',rack['scan_approach'])
                            self.dock('scan',rack['scan'],sideways=True)
                        else:
                            self.dock('scan_stage', rack['scan_approach'])
                            self.dock('scan_shift', rack['scan_shift'])
                            self.scan_passage = None
                            self.dock('scan', rack['scan'])
                    finally:
                        self.scan_passage = None
                else:
                    self.navigate('scan', rack['scan'])
            self.scan_code(rack_target(rack)[0])
            if self.args.navigation_only:
                continue
            pickup_relative = self.pickup(rack)
            self.run_lift('UP', self.lift.raise_platform, 'up', True)
            if self.scene is not None:
                # Preserve the measured base-relative attachment across AMCL
                # map corrections while the platform was moving upward.
                base = self.pose()
                self.scene.standing[rack_target(rack)[1]] = compose(base, pickup_relative)
                self.scene.pickup(rack_target(rack)[1], base)
                self.apply_scene()
            drop_approach, drop = rack.get('drop_approach', rack['drop']), rack['drop']
            reverse_delivery = rack.get('delivery_mode','forward') == 'reverse'
            if reverse_delivery:
                # Keep the loaded chassis facing the QR side. The measured
                # attachment compensates the base target so the rack's XY
                # centre matches the original forward-facing drop reference.
                heading = rack['pickup'][2]
                drop_approach = reorient_loaded_base(drop_approach,heading,pickup_relative)
                drop = reorient_loaded_base(drop,heading,pickup_relative)
                self.event('REVERSE_DELIVERY',rack=rack_target(rack)[1],
                           reference_drop=rack['drop'],drop=drop,drop_approach=drop_approach,
                           attachment=pickup_relative,exit_direction='forward_straight')
            # Loaded routes bend back through the aisle. DWB may shortcut a
            # through-poses path there, so retain both original stopped goals.
            if 'transit_center' in plan:
                center = plan['transit_center']
                if reverse_delivery:
                    self.navigate('transit',[*center[:2],rack['pickup'][2]])
                elif 'carry_heading' in rack:
                    self.navigate('transit',[*center[:2],rack['pickup'][2]])
                    self.align_heading('carry_heading',[*center[:2],rack['carry_heading']])
                else:
                    self.navigate('transit', center)
            self.navigate('drop_approach', drop_approach)
            self.dock('drop', drop)
            self.run_lift('DOWN', self.lift.lower_platform, 'down', True)
            if self.scene is not None:
                self.scene.drop(self.pose())
                self.apply_scene()
            self.exit_direction = rack.get('exit_direction','reverse_straight')
            self.dock('exit', rack['exit'])
            if 'exit_clear' in rack and not (direct_end and rack_index == len(racks)-1):
                # Finish the straight exit first. Sideways motion while
                # still beneath the dropped rack would hit its legs.
                self.dock('exit_clear', rack['exit_clear'])
        if self.args.navigation_only:
            self.navigate('return_to_start', return_pose)
            self.scan_code('START')
        elif 'end' in plan:
            if direct_end:
                # The completed straight exit has cleared D's legs. END is
                # beside this exit: refine position and yaw together in the
                # checked open area, without another aisle/Nav2 detour.
                self.event('END_DIRECT_FROM_EXIT',pose=self.pose(),target=plan['end'])
                self.dock('end_scan',plan['end'],open_space=True)
            else:
                if 'transit_center' in plan:
                    self.navigate('transit', plan['transit_center'])
                self.navigate('end', plan['end'])
            if not direct_end and plan.get('end_scan_refine', False):
                # Nav2's arrival window can exceed the requested 3.5 cm
                # camera adjustment. Refine the actual pose before scanning.
                self.dock('end_scan', plan['end'])
            self.scan_code('END')
        self.event('MISSION_COMPLETE', racks=len(plan['racks']), navigation_only=self.args.navigation_only,
                   qr_skipped=bool(getattr(self.args, 'skip_qr', False)), resume_rack=resume_rack)

    def publish_stop_velocity(self):
        if getattr(self, 'dock_velocity', None) is not None:
            self.dock_velocity.publish(Twist())
        if self.velocity is not None:
            self.velocity.publish(Twist())

    def halt(self):
        if not self.owns_chassis:
            return
        self.moving = False
        self.publish_stop_velocity()
        if self.stop.service_is_ready():
            try:
                future = self.stop.call_async(Trigger.Request())
                self.result(future, .5, 'Stop acknowledgement not received.', False)
            except Exception as exc:
                self.get_logger().error(str(exc))
        if self.goal is None and self.goal_request is not None:
            try:
                self.goal = self.result(self.goal_request, .5, 'Pending Nav2 goal not acknowledged.', False)
            except Exception as exc:
                self.get_logger().error(str(exc))
        if self.goal is not None and self.goal.accepted:
            try:
                self.result(self.goal.cancel_goal_async(), 1., 'Nav2 cancel not acknowledged.', False)
            except Exception as exc:
                self.get_logger().error(str(exc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('plan', type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--rehearsal', action='store_true')
    mode.add_argument('--execute', action='store_true')
    parser.add_argument('--platform-manually-low', action='store_true')
    parser.add_argument('--navigation-only', action='store_true',
                        help='Read START, navigate to the configured scan points and read each exact QR, then return to START; no UP/DOWN.')
    parser.add_argument('--operator-control', action='store_true',
                        help='Operator test: direct Nav2 velocity routing, no mission sensor-age cancellation, no default navigation/QR deadline. Ctrl-C stops.')
    parser.add_argument('--skip-qr', action='store_true',
                        help='Explicit operator request: log QR_SKIPPED instead of waiting for any QR; no QR text is fabricated.')
    parser.add_argument('--resume-rack', choices=['A'], default=None,
                        help='Continue from A scan pose before the first pickup; preserve localization and skip START/A approach.')
    parser.add_argument('--log-dir', type=Path, default=Path('~/dase7503_data/mission'))
    parser.add_argument('--qr-timeout', type=float, default=None, help='QR wait in seconds; 0 waits until operator stop. Default: 0 in operator mode, otherwise 60.')
    parser.add_argument('--nav-timeout', type=float, default=None, help='Navigation deadline; 0 waits until operator stop. Default: 0 in operator mode, otherwise 180.')
    parser.add_argument('--recovery-timeout', type=float, default=10.)
    parser.add_argument('--feedback-retries', type=int, default=2, help='Stopped recovery attempts per navigation or QR stage.')
    parser.add_argument('--linear-speed', type=float, default=.30, help='Current profile translation speed for docking.')
    parser.add_argument('--angular-speed', type=float, default=1.20, help='Current profile yaw speed for docking.')
    parser.add_argument('--motion-profile', choices=['baseline', 'efficient'], default='baseline',
                        help='Short-move approach curve; efficient retains baseline braking limits and arrival checks.')
    parser.add_argument('--laser-x', type=float, default=.1209)
    parser.add_argument('--laser-y', type=float, default=0.)
    parser.add_argument('--laser-yaw', type=float, default=0.)
    parser.add_argument('--scan-time-order', choices=['forward', 'reverse'], default=None,
                        help='Beam acquisition order: MS200 clockwise=false uses reverse (execute default); Gazebo uses forward (rehearsal default).')
    parser.add_argument('--lift-center-x', type=float, default=.01,
                        help='Platform centre relative to base_link; +10 mm CAD reference, not yet measured on hardware.')
    parser.add_argument('--lift-center-y', type=float, default=0.)
    parser.add_argument('--position-tolerance', type=float, default=.04)
    parser.add_argument('--yaw-tolerance', type=float, default=.12)
    args = parser.parse_args()
    if args.scan_time_order is None:
        args.scan_time_order = 'forward' if args.rehearsal else 'reverse'
    if args.nav_timeout is None:args.nav_timeout = 0. if args.operator_control else 180.
    if args.qr_timeout is None:args.qr_timeout = 0. if args.operator_control else 60.
    domain = os.getenv('ROS_DOMAIN_ID')
    if args.rehearsal and (domain != REHEARSAL_DOMAIN
                           or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        parser.error('Rehearsal requires ROS_DOMAIN_ID=93 and LOCALHOST discovery.')
    if args.execute and (domain == REHEARSAL_DOMAIN or not args.platform_manually_low):
        parser.error('Execution requires the hardware domain and explicit manual platform-low confirmation.')
    if not all(math.isfinite(v) and v > 0 for v in (
        args.recovery_timeout, args.position_tolerance, args.yaw_tolerance, args.linear_speed, args.angular_speed
    )):
        parser.error('Timeouts and tolerances must be positive and finite.')
    if not all(math.isfinite(v) and v >= 0 for v in (args.qr_timeout, args.nav_timeout)):
        parser.error('Navigation and QR timeouts must be finite and nonnegative; 0 disables the deadline.')
    if not all(math.isfinite(v) for v in (args.laser_x, args.laser_y, args.laser_yaw,
                                        args.lift_center_x, args.lift_center_y)):
        parser.error('Laser and platform geometry must be finite.')
    if args.feedback_retries < 0:parser.error('feedback-retries must be nonnegative.')
    try:
        plan = read_plan(args.plan, navigation_only=args.navigation_only)
    except (OSError, ValueError, KeyError, TypeError) as exc:
        parser.error(f'Invalid mission plan: {exc}')
    directory = args.log_dir.expanduser()
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / datetime.now(timezone.utc).strftime('mission_%Y%m%dT%H%M%S_%fZ.jsonl')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    with path.open('x', encoding='utf-8') as log:
        node = Mission(args, log)
        try:
            node.run(plan)
        except (Exception, KeyboardInterrupt) as exc:
            failure_context = node.diagnostic_snapshot()
            node.halt()
            reason = str(exc) or 'operator stop'
            node.get_logger().error(reason)
            node.event('MISSION_ABORTED', reason=reason, preflight=node.readiness, **failure_context)
            return 1
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    return 0
