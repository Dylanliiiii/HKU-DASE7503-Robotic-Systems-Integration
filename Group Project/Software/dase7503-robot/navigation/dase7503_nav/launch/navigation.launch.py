"""Physical Nav2 stack. The motor adapter is intentionally a separate integration."""
from pathlib import Path
import json
import sys
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, LogInfo
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, str(Path(__file__).resolve().parent))
from robot_setup import read_config, sensor_arguments, laser_tf
from operator_profile import configure_operator_mode


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    map_file = Path(arg('map')).expanduser().resolve()
    if not map_file.is_file():
        raise RuntimeError(f'Map YAML does not exist: {map_file}. Provide an explicit map:=...')
    map_data = yaml.safe_load(map_file.read_text())
    if not isinstance(map_data, dict) or not map_data.get('image'):
        raise RuntimeError('Map YAML must name a map image')
    map_image = Path(map_data['image']).expanduser()
    if not map_image.is_absolute():
        map_image = map_file.parent / map_image
    if not map_image.is_file():
        raise RuntimeError(f'Map image does not exist: {map_image}')
    p = read_config('nav2_params.yaml')
    g = read_config('robot_geometry.yaml')
    profile = read_config('speed_profiles.yaml')[arg('speed_profile')]
    cargo = g[arg('cargo')]
    operator_mode = arg('control_mode') == 'operator'
    mission_plan = arg('mission_plan')
    localization_map = arg('localization_map')
    if localization_map and not Path(localization_map).is_file():
        raise RuntimeError(f'Localization map missing: {localization_map}')
    v, w = profile['linear'], profile['angular']
    a, b = profile['linear_accel'], profile['angular_accel']
    controller = p['controller_server']['ros__parameters']['FollowPath']
    controller.update(min_vel_x=-v, max_vel_x=v, min_vel_y=-v, max_vel_y=v,
                      max_vel_theta=w, max_speed_xy=v,
                      sim_time=profile.get('trajectory_time', controller['sim_time']),
                      acc_lim_x=a, acc_lim_y=a, acc_lim_theta=b,
                      decel_lim_x=-a, decel_lim_y=-a, decel_lim_theta=-b)
    p['velocity_smoother']['ros__parameters'].update(
        max_velocity=[v, v, w], min_velocity=[-v, -v, -w],
        max_accel=[a, a, b], max_decel=[-a, -a, -b])
    p['behavior_server']['ros__parameters'].update(max_rotational_vel=w, rotational_acc_lim=b)
    local = p['local_costmap']['local_costmap']['ros__parameters']
    local.update(footprint=str(cargo['footprint']), footprint_padding=g['footprint_padding'])
    global_costmap = p['global_costmap']['global_costmap']['ros__parameters']
    global_costmap.update(robot_radius=cargo['global_radius'], footprint_padding=g['footprint_padding'])
    if mission_plan:
        from decision.cargo_scene import planner_footprint
        layout = json.loads(Path(mission_plan).expanduser().read_text())['scene']
        # Ordinary Nav2 transit uses one body/load envelope in both planners.
        # Rack entry/exit and scan filtering retain the actual CargoScene body.
        envelope = str(planner_footprint(layout['empty_footprint']))
        global_costmap.pop('robot_radius', None)
        global_costmap['footprint'] = local['footprint'] = envelope
        # The original 0.12 m local inflation ended inside even the empty
        # envelope. Use the existing global field so local costs remain smooth
        # beyond the robot radius, including after loading a rack.
        for key in ('inflation_radius', 'cost_scaling_factor'):
            local['inflation_layer'][key] = global_costmap['inflation_layer'][key]
        global_costmap['static_layer']['map_topic'] = '/navigation_map'
        # Transit must not route through standing racks. Feed the same whole-
        # rack map to DWB as to the global planner; lidar clearing cannot turn
        # a rack's empty interior back into a shortcut in the static layer.
        local['static_layer'] = dict(global_costmap['static_layer'])
        if 'static_layer' not in local['plugins']:
            local['plugins'].insert(0, 'static_layer')
    if operator_mode and mission_plan:
        # The full mission owns task sequencing. A navigation action failure
        # returns to it directly; the mission owns sensor-checked retreat/replan.
        p['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = str(
            Path(get_package_share_directory('dase7503_nav')) /
            'config' / 'full_mission_no_recovery.xml')
        p['bt_navigator']['ros__parameters']['default_nav_through_poses_bt_xml'] = str(
            Path(get_package_share_directory('dase7503_nav')) /
            'config' / 'full_mission_through_no_recovery.xml')
    p['map_server']['ros__parameters']['yaml_filename'] = str(map_file)
    # Raw scans include the chassis below the front-mounted laser. Keep raw
    # feedback intact, but feed the same body-filtered scan to all Nav2 consumers.
    p['amcl']['ros__parameters']['scan_topic'] = '/scan_navigation'
    if localization_map:
        p['amcl']['ros__parameters']['map_topic'] = '/localization_map'
    for costmap in (local, global_costmap):
        costmap['obstacle_layer']['scan']['topic'] = '/scan_navigation'
    p['collision_monitor']['ros__parameters']['scan']['topic'] = '/scan_navigation'
    p['collision_monitor']['ros__parameters']['cmd_vel_out_topic'] = arg('cmd_vel_out')
    smoothed_topic = (configure_operator_mode(p, arg('cmd_vel_out')) if operator_mode
                      else '/navigation/cmd_vel_smoothed')
    with tempfile.NamedTemporaryFile(mode='w', prefix='dase7503_nav_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump(p, f, sort_keys=False)
        params = f.name
    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=[
        OpaqueFunction(function=lambda context: Path(params).unlink(missing_ok=True))]))
    nodes = [cleanup, laser_tf(), LogInfo(msg=(
        f'car2025: profile={arg("speed_profile")}, cargo={arg("cargo")}, mode={arg("control_mode")}, '
        f'output={arg("cmd_vel_out")}; parameters={params}'))]
    nodes.append(Node(package='dase7503_nav', executable='navigation_scan.py',
                      name='navigation_scan', output='screen', parameters=[{
                          'laser_x': float(arg('laser_x')), 'laser_y': float(arg('laser_y')),
                          'laser_yaw': float(arg('laser_yaw')), 'laser_frame': arg('laser_frame')}]))
    if mission_plan:
        nodes.append(Node(package='decision', executable='cargo_support', name='cargo_support',
                          output='screen', parameters=[{'plan': str(Path(mission_plan).expanduser())}]))
    if localization_map:
        nodes.append(Node(package='nav2_map_server', executable='map_server',
                          name='localization_map_server', output='screen',
                          parameters=[{'yaml_filename': localization_map, 'use_sim_time': False}],
                          remappings=[('map', '/localization_map')]))
    packages = {
        'map_server': ('nav2_map_server', 'map_server'),
        'amcl': ('nav2_amcl', 'amcl'),
        'planner_server': ('nav2_planner', 'planner_server'),
        'smoother_server': ('nav2_smoother', 'smoother_server'),
        'controller_server': ('nav2_controller', 'controller_server'),
        'behavior_server': ('nav2_behaviors', 'behavior_server'),
        'bt_navigator': ('nav2_bt_navigator', 'bt_navigator'),
        'velocity_smoother': ('nav2_velocity_smoother', 'velocity_smoother'),
        'collision_monitor': ('nav2_collision_monitor', 'collision_monitor'),
    }
    if operator_mode:
        packages.pop('collision_monitor')
    for name, (package, executable) in packages.items():
        remaps = [('map', '/localization_map')] if name == 'amcl' and localization_map else []
        if name in ('controller_server', 'behavior_server', 'velocity_smoother'):
            remaps.append(('cmd_vel', '/navigation/cmd_vel_raw'))
        if name == 'velocity_smoother':
            remaps.append(('cmd_vel_smoothed', smoothed_topic))
        nodes.append(Node(package=package, executable=executable, name=name,
                          parameters=[params], remappings=remaps, output='screen'))
    if not operator_mode:
        nodes.append(Node(package='dase7503_nav', executable='velocity_guard.py',
                      name='velocity_guard', output='screen', parameters=[{
                          'use_sim_time': False,
                          'linear': v, 'angular': w, 'wheel_limit': profile['wheel_limit'],
                          'wheel_radius': g['wheel_radius'],
                          'half_span': (g['wheelbase'] + g['track_width']) / 2.0,
                          'timeout': 0.3}]))
    for name, managed in [('localization', ['map_server'] + (['localization_map_server'] if localization_map else []) + ['amcl']),
                          ('navigation', [n for n in packages if n not in ('map_server', 'amcl')])]:
        nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                          name='lifecycle_manager_' + name, output='screen', parameters=[{
                              'use_sim_time': False, 'autostart': arg('autostart') == 'true',
                              'node_names': managed}]))
    nodes.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                      arguments=['-d', str(Path(get_package_share_directory('nav2_bringup')) /
                                           'rviz' / 'nav2_default_view.rviz')],
                      condition=IfCondition(LaunchConfiguration('use_rviz')),
                      parameters=[{'use_sim_time': False}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Explicit YAML map in the agreed physical map frame'),
        DeclareLaunchArgument('speed_profile', default_value='commissioning',
                              choices=['commissioning', 'validation', 'simulation_reference']),
        DeclareLaunchArgument('cargo', default_value='empty', choices=['empty', 'loaded']),
        DeclareLaunchArgument('localization_map', default_value='',
                              description='Optional fixed wall/base map in the same frame; navigation uses map plus cargo updates'),
        DeclareLaunchArgument('mission_plan', default_value='',
                              description='Optional carry plan with measured rack layout for changing map/footprints'),
        DeclareLaunchArgument('control_mode', default_value='guarded', choices=['guarded', 'operator']),
        DeclareLaunchArgument('cmd_vel_out', default_value='/navigation/cmd_vel_candidate',
                              description='Candidate velocity consumed by the mission output gate'),
        DeclareLaunchArgument('autostart', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_rviz', default_value='false', choices=['true', 'false']),
        *sensor_arguments(), OpaqueFunction(function=setup)])
