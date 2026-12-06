"""Lidar/odometry mapping; camera is not a localization input."""
from pathlib import Path
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
sys.path.insert(0, str(Path(__file__).resolve().parent))
from robot_setup import share, sensor_arguments, laser_tf


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('autostart', default_value='true', choices=['true', 'false']),
        *sensor_arguments(), laser_tf(),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
            Path(get_package_share_directory('slam_toolbox')) / 'launch' / 'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': 'false',
                'autostart': LaunchConfiguration('autostart'),
                'use_lifecycle_manager': 'false',
                'slam_params_file': str(share() / 'config' / 'mapper_params_online_async.yaml'),
            }.items())])
