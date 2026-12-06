from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    node = Node(
        package='dase7503_comms',
        executable='chassis_bridge',
        name='chassis_bridge',
        output='screen',
        parameters=[{
            'cmd_vel_timeout': 0.30,
            'status_period': 0.02,
            'telemetry_host': '127.0.0.1',
            'telemetry_port': 17503,
            'enable_telemetry': True,
        }],
    )
    return LaunchDescription([node])
