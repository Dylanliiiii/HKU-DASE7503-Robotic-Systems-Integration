from pathlib import Path
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable,ExecuteProcess,TimerAction
from launch.conditions import UnlessCondition
from launch.substitutions import EnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    root=Path(__file__).resolve().parent
    robot=root.parent
    config=str(root/'mission_nav2.yaml')
    nodes=[]
    servers=[
        ('nav2_map_server','map_server'),
        ('nav2_amcl','amcl'),
        ('nav2_controller','controller_server'),
        ('nav2_planner','planner_server'),
        ('nav2_smoother','smoother_server'),
        ('nav2_behaviors','behavior_server'),
        ('nav2_bt_navigator','bt_navigator'),
        ('nav2_velocity_smoother','velocity_smoother'),
        ('nav2_collision_monitor','collision_monitor')]
    for package,name in servers:
        remaps=[('/tf','tf'),('/tf_static','tf_static')]
        if name in ['controller_server','behavior_server','velocity_smoother']:
            remaps.append(('cmd_vel','cmd_vel_nav'))
        nodes.append(Node(package=package,executable=name,name=name,parameters=[config],remappings=remaps,output='screen'))
    return LaunchDescription([
        SetEnvironmentVariable('GZ_PARTITION','dase7503_field'),
        Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[
             {'use_sim_time':True,'robot_description':(root/'mission_robot.urdf').read_text()}]),
        Node(package='ros_gz_bridge',executable='parameter_bridge',parameters=[
             {'use_sim_time':True,'config_file':str(root/'mission_bridge.yaml')}]),
        ExecuteProcess(cmd=['python3',str(root/'mission_support.py')],output='screen'),
        ExecuteProcess(cmd=['python3',str(root/'drive_governor.py')],output='screen'),
        *nodes,
        TimerAction(period=15.0, actions=[
            Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_navigation',
                 parameters=[{'use_sim_time':True,'autostart':True,'node_names':[name for _,name in servers[2:]]}])]),
        TimerAction(period=12.0, actions=[
            Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='lifecycle_manager_localization',
                 parameters=[{'use_sim_time':True,'autostart':True,'node_names':['map_server','amcl']}])]),
        # Software-rendered RViz consumes a CPU core in this VM. Start it after
        # lifecycle bringup rather than competing with its short service deadlines.
        TimerAction(period=45.0, condition=UnlessCondition(EnvironmentVariable('TRIAL_HEADLESS', default_value='0')), actions=[
            Node(package='rviz2',executable='rviz2',arguments=['-d',str(root/'mission.rviz')],parameters=[{'use_sim_time':True}])])
    ])
