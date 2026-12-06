"""Shared sensor geometry for mapping and localization. No camera pose input."""
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def share():
    return Path(get_package_share_directory('dase7503_nav'))


def read_config(name):
    return yaml.safe_load((share() / 'config' / name).read_text())


def sensor_arguments():
    g = read_config('robot_geometry.yaml')
    args = [DeclareLaunchArgument('publish_laser_tf', default_value='true'),
            DeclareLaunchArgument('laser_frame', default_value=g['laser_frame'])]
    for key, val in zip(('x', 'y', 'z', 'roll', 'pitch', 'yaw'),
                        g['laser_xyz'] + g['laser_rpy']):
        args.append(DeclareLaunchArgument('laser_' + key, default_value=str(val)))
    return args


def laser_tf():
    args = ['--frame-id', 'base_link', '--child-frame-id', LaunchConfiguration('laser_frame')]
    for key in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
        args += ['--' + key, LaunchConfiguration('laser_' + key)]
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name='base_link_to_laser', arguments=args,
                condition=IfCondition(LaunchConfiguration('publish_laser_tf')),
                parameters=[{'use_sim_time': False}], output='screen')
