from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config=Path(get_package_share_directory('dase7503_chassis_bridge'))/'config/bridge_lift.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('port',default_value='auto'),
        DeclareLaunchArgument('cmd_vel_topic',default_value='/navigation/cmd_vel_candidate'),
        DeclareLaunchArgument('status_period',default_value='0.2'),
        DeclareLaunchArgument('operator_control',default_value='false',choices=['true','false']),
        DeclareLaunchArgument('enable_motion',default_value='false',choices=['true','false']),
        Node(package='dase7503_chassis_bridge',executable='serial_bridge',name='chassis_bridge',
             output='screen',parameters=[str(config),{
                 'port':LaunchConfiguration('port'),
                 'operator_control':ParameterValue(LaunchConfiguration('operator_control'),value_type=bool),
                 'status_period':ParameterValue(LaunchConfiguration('status_period'),value_type=float),
                 'cmd_vel_topic':LaunchConfiguration('cmd_vel_topic'),
                 'enable_motion':ParameterValue(LaunchConfiguration('enable_motion'),value_type=bool)}])])
