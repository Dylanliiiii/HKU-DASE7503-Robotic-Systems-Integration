#!/usr/bin/env python3
"""Configure the isolated Gazebo run created by the project baseline."""

import argparse
import json
import re
from pathlib import Path
from shutil import copy2

from rack_floor import add_rack_floor_marks


def asset_regex(runtime, subdirectory='mecanum/final_car_mesh', suffix='stl'):
    uri = (runtime.resolve() / subdirectory).as_uri()
    # Escape only ECMAScript metacharacters. An escaped space or hyphen is
    # unnecessary and may be rejected by some regex engines.
    return '^' + re.sub(r'([.\\+*?\[\]^$(){}|])', r'\\\1', uri) + rf'/[A-Za-z0-9_-]+\.{suffix}$'


def configure(runtime, mode):
    launch = runtime / 'mecanum/navigation/mission.launch.py'
    if mode == 'manual':
        source = launch.read_text(encoding='utf-8')
        original = "        if name in ['controller_server','behavior_server','velocity_smoother']:\n"
        replacement = (
            "        if name == 'velocity_smoother':\n"
            "            remaps.append(('cmd_vel','/dashboard/manual_selected'))\n"
            "        elif name in ['controller_server','behavior_server']:\n"
        )
        if source.count(original) != 1:
            raise RuntimeError('The velocity input in mission.launch.py has changed.')
        launch.write_text(source.replace(original, replacement), encoding='utf-8')
        bridge = launch.with_name('mission_bridge.yaml')
        with bridge.open('a', encoding='utf-8') as config:
            config.write('\n- direction: ROS_TO_GZ\n'
                         '  ros_topic_name: /dashboard/sim_lift_target\n'
                         '  ros_type_name: std_msgs/msg/Float64\n'
                         '  gz_topic_name: /lift_height\n'
                         '  gz_type_name: gz.msgs.Double\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runtime', type=Path)
    parser.add_argument('mode', choices=('demo', 'manual'))
    parser.add_argument('address')
    parser.add_argument('port', type=int)
    args = parser.parse_args()
    configure(args.runtime, args.mode)
    add_rack_floor_marks(args.runtime / 'mecanum/navigation/mission_world_audit.sdf')
    visuals = Path(__file__).resolve().with_name('visual_meshes')
    car_mesh = args.runtime / 'mecanum/final_car_mesh'
    for mesh in visuals.glob('view_*.stl'):
        copy2(mesh, car_mesh / mesh.name)
    copy2(visuals / 'lift.json', car_mesh / 'lift.json')
    allowlist = ['^/dashboard/manual_(translate|turn|lift)$'] if args.mode == 'manual' else ['^$']
    capabilities = ['assets', 'connectionGraph']
    if args.mode == 'manual':
        capabilities.append('clientPublish')
    params = {
        'address': args.address,
        'port': args.port,
        'capabilities': capabilities,
        'client_topic_whitelist': allowlist,
        'topic_whitelist': [
            '^/(clock|tf|tf_static|robot_description|map|navigation_map|scan|plan|odom)$',
            '^/dashboard/.*$', '^/camera/image_raw(/compressed)?$', '^/perception/qr(_status)?$',
        ],
        'asset_uri_allowlist': [asset_regex(args.runtime), asset_regex(args.runtime, 'mecanum/navigation/qr', 'dae')],
    }
    # JSON-quoted scalars and flow sequences are also valid YAML.
    yaml = 'foxglove_bridge:\n  ros__parameters:\n' + ''.join(
        f'    {key}: {json.dumps(value)}\n' for key, value in params.items()
    )
    (args.runtime.parent / 'foxglove.yaml').write_text(yaml, encoding='utf-8')


if __name__ == '__main__':
    main()
