#!/usr/bin/env python3
"""Plan the measured ABCD mission offline with real Nav2 and changing rack maps.

Run in the Ubuntu ROS environment. Starts only map, cargo-map and planner nodes;
no chassis, camera, controller, serial port or velocity publisher is started.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import ClearEntireCostmap
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters
from tf2_ros import TransformBroadcaster

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO/'ros_ws/src/decision'))
from decision.cargo_scene import CargoScene, compose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, default=REPO/'tools/field_test/plan_four_racks.json')
    parser.add_argument('--map', type=Path, default=REPO/'navigation/field_mapping/maps/field_rescan_20261120_175620.yaml')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--start', nargs=3, type=float,
                        default=[.12861477162336366, -.16871302016335862, 2.443460952792061])
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    plan = json.loads(args.plan.read_text())
    scene = CargoScene(plan['scene'])
    parameters = yaml.safe_load((REPO/'navigation/dase7503_nav/config/nav2_params.yaml').read_text())
    parameters['map_server']['ros__parameters']['yaml_filename'] = str(args.map.resolve())
    params = parameters['global_costmap']['global_costmap']['ros__parameters']
    params.pop('robot_radius', None)
    params['footprint'] = json.dumps(scene.snapshot()['footprint'])
    params['static_layer']['map_topic'] = '/navigation_map'
    # There is no live scan in an offline map query. Keep the production static
    # geometry, inflation and NavFn settings; omit only the live obstacle layer.
    params['plugins'] = ['static_layer', 'inflation_layer']
    parameter_file = args.output/'planner_params.yaml'
    parameter_file.write_text(yaml.safe_dump(parameters, sort_keys=False))
    os.environ['ROS_DOMAIN_ID'] = '84'
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['PYTHONPATH'] = str(REPO/'ros_ws/src/decision')+os.pathsep+os.environ.get('PYTHONPATH', '')
    rclpy.init()
    node = rclpy.create_node('offline_abcd_paths')
    current = list(args.start)
    broadcaster = TransformBroadcaster(node)
    received = {}
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, '/navigation_map', lambda m: received.update(map=m), qos)
    node.create_subscription(OccupancyGrid, '/global_costmap/costmap', lambda m: received.update(costmap=m), qos)

    def transform():
        msg = TransformStamped()
        msg.header.frame_id, msg.child_frame_id = 'map', 'base_link'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.transform.translation.x, msg.transform.translation.y = current[:2]
        msg.transform.rotation.z, msg.transform.rotation.w = math.sin(current[2]/2), math.cos(current[2]/2)
        broadcaster.sendTransform(msg)
    node.create_timer(.05, transform)

    def wait(future, seconds=20):
        until = time.monotonic()+seconds
        while not future.done() and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
        if not future.done():
            raise TimeoutError('Offline Nav2 operation did not reply')
        return future.result()

    def service(kind, name, request, seconds=20):
        client = node.create_client(kind, name)
        try:
            if not client.wait_for_service(timeout_sec=seconds):
                raise RuntimeError('Missing offline component: '+name)
            return wait(client.call_async(request), seconds)
        finally:
            node.destroy_client(client)

    def set_string(service_name, name, value):
        param = Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_STRING,
                                                         string_value=json.dumps(value)))
        reply = service(SetParameters, service_name, SetParameters.Request(parameters=[param]))
        if not all(r.successful for r in reply.results):
            raise RuntimeError(str(reply.results))

    def spin(seconds):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)

    def apply_scene():
        state = scene.snapshot()
        set_string('/cargo_support/set_parameters', 'scene_state', state)
        set_string('/global_costmap/global_costmap/set_parameters', 'footprint', state['footprint'])
        service(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap', ClearEntireCostmap.Request())
        # Allow the real 2 Hz global costmap and 1 Hz publisher to incorporate
        # the new static layer and footprint before issuing the next query.
        spin(1.5)

    def pose(values):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = map(float, values[:2])
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(values[2]/2), math.cos(values[2]/2)
        return msg

    report = dict(planning_only=True, start_pose=args.start,
                  start_source='2026-11-24 recorded lidar registration; override --start for another initial pose',
                  required_order=list('ABCD'), results=[], scenes=[], passed=False,
                  limitation='Static measured map planning only; no live obstacle, localization uncertainty, physical lift or Nav2 controller execution')

    def save():
        (args.output/'paths.json').write_text(json.dumps(report, indent=2)+'\n')

    def plan_leg(label, target):
        before = list(current)
        goal = ComputePathToPose.Goal(start=pose(before), goal=pose(target), use_start=True, planner_id='GridBased')
        handle = wait(action.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('Planner rejected '+label)
        result = wait(handle.get_result_async())
        points = [[p.pose.position.x, p.pose.position.y] for p in result.result.path.poses]
        length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
        item = dict(leg=label, start=before, goal=target, scene_revision=scene.revision,
                    carrying=scene.attached['rack'] if scene.attached else None,
                    status=result.status, error_code=result.result.error_code,
                    error_message=result.result.error_msg, path=points, length_m=length,
                    goal_gap_m=math.dist(points[-1], target[:2]) if points else None)
        if points:
            item['nominal_footprint_collisions'] = footprint_collisions(
                received['map'], points, before, target, scene.snapshot()['footprint'], params['footprint_padding'])
        report['results'].append(item)
        save()
        print(json.dumps({k: v for k, v in item.items() if k != 'path'}), flush=True)
        if result.status != 4 or item['error_code'] != 0 or not points:
            raise RuntimeError('No path for '+label)
        if item['nominal_footprint_collisions']:
            raise RuntimeError('Full footprint intersects occupied map cells on '+label)
        write_svg(args.output/(label+'.svg'), received['map'], points, target,
                  scene.snapshot()['footprint'], label)
        current[:] = target
        spin(.1)

    children, logs = [], []
    try:
        for name, command in (
            ('map_server', ['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args', '--params-file', str(parameter_file)]),
            ('cargo_support', [sys.executable, '-m', 'decision.cargo_support', '--ros-args', '-p', f'plan:={args.plan.resolve()}']),
            ('planner_server', ['ros2', 'run', 'nav2_planner', 'planner_server', '--ros-args', '--params-file', str(parameter_file)]),
        ):
            log = (args.output/(name+'.log')).open('w')
            logs.append(log)
            children.append(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
        for name in ('map_server', 'planner_server'):
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                reply = service(ChangeState, '/'+name+'/change_state',
                                ChangeState.Request(transition=Transition(id=transition)))
                if not reply.success:
                    raise RuntimeError(f'{name} transition {transition} failed')
        action = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
        if not action.wait_for_server(timeout_sec=10):
            raise RuntimeError('Offline planner action did not start')
        apply_scene()
        report['scenes'].append(scene.snapshot())
        for rack in sorted(plan['racks'], key=lambda row: row['rack']):
            letter = rack['rack']
            for index, waypoint in enumerate(rack.get('approach', [])):
                plan_leg(f'{letter}_approach_{index+1}', waypoint)
            plan_leg(letter+'_scan', rack['scan'])
            plan_leg(letter+'_pickup', rack['pickup'])
            scene.pickup(letter, current)
            apply_scene()
            report['scenes'].append(scene.snapshot())
            plan_leg(letter+'_drop', rack['drop'])
            scene.drop(current)
            apply_scene()
            report['scenes'].append(scene.snapshot())
            plan_leg(letter+'_exit', rack['exit'])
        plan_leg('END', plan['end'])
        report.update(passed=True, total_path_m=sum(r['length_m'] for r in report['results']))
        print(f'PASS all {len(report["results"])} Nav2 paths across nine cargo states', flush=True)
    except Exception as error:
        report['error'] = str(error)
        raise
    finally:
        save()
        for child in children:
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
        for child in children:
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.try_shutdown()


def write_svg(path, grid, points, target, footprint, label):
    """Inspectable plot in map coordinates; yaw shown is the requested goal yaw."""
    res, width, height = grid.info.resolution, grid.info.width, grid.info.height
    ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
    def xy(point):
        return ((point[0]-ox)/res, height-(point[1]-oy)/res)
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" width="680" height="905">',
           '<rect width="100%" height="100%" fill="#f5f7fa"/>']
    for k, value in enumerate(grid.data):
        if value:
            fill = '#b9c1cb' if value < 0 else '#263445'
            out.append(f'<rect x="{k%width}" y="{height-1-k//width}" width="1" height="1" fill="{fill}"/>')
    coordinates = ' '.join(f'{x:.3f},{y:.3f}' for x, y in map(xy, points))
    out.append(f'<polyline points="{coordinates}" fill="none" stroke="#0866cc" stroke-width=".8"/>')
    polygon = [xy(compose(target, [x, y, 0])) for x, y in footprint]
    coordinates = ' '.join(f'{x:.3f},{y:.3f}' for x, y in polygon)
    out.append(f'<polygon points="{coordinates}" fill="#ff9f4355" stroke="#ce6500" stroke-width=".5"/>')
    out.append(f'<text x="5" y="10" font-family="sans-serif" font-size="6" fill="#0866cc">{label}</text></svg>')
    path.write_text('\n'.join(out))


def footprint_collisions(grid, points, start, goal, footprint, padding):
    """Check padded polygons against whole grid cells along a nominal yaw profile.

    Translation follows the actual NavFn path. Yaw interpolates the requested
    start/end headings by travelled distance; this is not a DWB motion rollout.
    """
    res, width, height = grid.info.resolution, grid.info.width, grid.info.height
    origin = grid.info.origin
    q = origin.orientation
    angle = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    c, s = math.cos(angle), math.sin(angle)
    def local(point):
        x, y = point[0]-origin.position.x, point[1]-origin.position.y
        return c*x+s*y, -s*x+c*y
    travelled = [0.]
    for a, b in zip(points, points[1:]):
        travelled.append(travelled[-1]+math.dist(a, b))
    hits = []
    for i, ((x, y), distance) in enumerate(zip(points, travelled)):
        yaw = start[2]+math.remainder(goal[2]-start[2], math.tau)*distance/max(travelled[-1], 1e-9)
        polygon = [local(compose([x, y, yaw], [a+math.copysign(padding, a), b+math.copysign(padding, b), 0]))
                   for a, b in footprint]
        axes = [(1., 0.), (0., 1.)]+[(b[1]-a[1], a[0]-b[0]) for a, b in zip(polygon, polygon[1:]+polygon[:1])]
        spans = [(ax, ay, min(ax*px+ay*py for px, py in polygon), max(ax*px+ay*py for px, py in polygon))
                 for ax, ay in axes]
        low = [math.floor(min(p[j] for p in polygon)/res) for j in (0, 1)]
        high = [math.floor(max(p[j] for p in polygon)/res) for j in (0, 1)]
        bad = []
        for row in range(low[1], high[1]+1):
            for col in range(low[0], high[0]+1):
                if 0 <= row < height and 0 <= col < width and grid.data[row*width+col] == 0:
                    continue
                cx, cy = (col+.5)*res, (row+.5)*res
                separated = any(hi < ax*cx+ay*cy-res/2*(abs(ax)+abs(ay)) or
                                lo > ax*cx+ay*cy+res/2*(abs(ax)+abs(ay)) for ax, ay, lo, hi in spans)
                if not separated:
                    bad.append([col, row])
        if bad:
            hits.append(dict(index=i, pose=[x, y, yaw], cells=bad))
    return hits


if __name__ == '__main__':
    main()
