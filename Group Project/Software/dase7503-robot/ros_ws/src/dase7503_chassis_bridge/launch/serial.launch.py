from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config=Path(get_package_share_directory('dase7503_chassis_bridge'))/'config/bridge.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('port',default_value='auto'),
        DeclareLaunchArgument('cmd_vel_topic',default_value='/navigation/cmd_vel_candidate'),
        DeclareLaunchArgument('enable_motion',default_value='false',choices=['true','false']),
        Node(package='dase7503_chassis_bridge',executable='serial_bridge',name='chassis_bridge',
             output='screen',parameters=[str(config),{
                 'port':LaunchConfiguration('port'),
                 'cmd_vel_topic':LaunchConfiguration('cmd_vel_topic'),
                 'enable_motion':ParameterValue(LaunchConfiguration('enable_motion'),value_type=bool)}])])
