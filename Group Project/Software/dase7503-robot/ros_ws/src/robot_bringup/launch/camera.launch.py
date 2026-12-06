from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('orientation', default_value='0'),
        Node(package='camera_ros', executable='camera_node', parameters=[{
            'width': 1280, 'height': 720, 'format': 'RGB888', 'AfMode': 2,
            'FrameDurationLimits': [50000, 50000],
            'orientation': ParameterValue(LaunchConfiguration('orientation'), value_type=int),
        }], output='screen'),
        Node(package='camera_scan', executable='image_scanner',
             parameters=[{'simulated': False}], output='screen'),
        Node(package='camera_scan', executable='qr_logger', output='screen'),
        Node(package='decision', executable='observation_monitor', output='screen'),
    ])
