from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('payload', default_value='START'),
        Node(package='camera_scan', executable='mock_scanner',
             parameters=[{'payload': LaunchConfiguration('payload')}], output='screen'),
        Node(package='decision', executable='observation_monitor', output='screen'),
    ])
