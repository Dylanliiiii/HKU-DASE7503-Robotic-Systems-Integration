"""Build the real launch actions with transport stubs and inspect their routing."""
import importlib.util
import ast
import json
import math
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
import xml.etree.ElementTree as ET
from unittest.mock import Mock, patch
import yaml

ROOT = Path(__file__).parents[1]
sys.path.insert(0, str(ROOT.parents[1]/'ros_ws/src/decision'))


class Action:
    def __init__(self, *args, **kwargs):
        self.args, self.kwargs = args, kwargs


class Configuration:
    def __init__(self, name):
        self.name = name

    def perform(self, context):
        return context[self.name]


def module(name, **values):
    result = ModuleType(name)
    result.__dict__.update(values)
    return result


def launch(mode, mission_plan=''):
    modules = {
        'ament_index_python': module('ament_index_python'),
        'ament_index_python.packages': module('ament_index_python.packages', get_package_share_directory=lambda name: str(ROOT)),
        'launch': module('launch', LaunchDescription=Action),
        'launch.actions': module('launch.actions', DeclareLaunchArgument=Action, OpaqueFunction=Action, RegisterEventHandler=Action, LogInfo=Action),
        'launch.event_handlers': module('launch.event_handlers', OnShutdown=Action),
        'launch.conditions': module('launch.conditions', IfCondition=Action),
        'launch.substitutions': module('launch.substitutions', LaunchConfiguration=Configuration),
        'launch_ros': module('launch_ros'),
        'launch_ros.actions': module('launch_ros.actions', Node=Action),
        'robot_setup': module('robot_setup', read_config=lambda name: yaml.safe_load((ROOT/'config'/name).read_text()),
                             sensor_arguments=lambda: [], laser_tf=lambda: Action(name='laser_tf')),
    }
    with patch.dict(sys.modules, modules):
        spec = importlib.util.spec_from_file_location('tested_navigation_launch', ROOT/'launch/navigation.launch.py')
        script = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(script)
        # Use the mission's packaged map so these tests also run in a release
        # on the Pi, where unrelated historical field scans are not installed.
        actions = script.setup({'map': str(ROOT.parents[1]/'tools/full_mission/maps/localization.yaml'),
            'speed_profile': 'commissioning', 'cargo': 'empty', 'control_mode': mode,
            'mission_plan': str(mission_plan), 'localization_map': '',
            'cmd_vel_out': '/mission/cmd_vel' if mode == 'operator' else '/navigation/cmd_vel_candidate',
            'laser_x': '.1209', 'laser_y': '0', 'laser_yaw': '0', 'laser_frame': 'laser',
            'autostart': 'true', 'use_rviz': 'false'})
    nodes = {a.kwargs['name']: a.kwargs for a in actions if 'name' in a.kwargs}
    path = Path(nodes['map_server']['parameters'][0])
    params = yaml.safe_load(path.read_text())
    path.unlink()
    return nodes, params


class OperatorLaunchTests(unittest.TestCase):
    def test_direct_output_without_extra_gate_or_monitor(self):
        nodes, params = launch('operator')
        self.assertNotIn('collision_monitor', nodes)
        self.assertNotIn('velocity_guard', nodes)
        self.assertIn(('cmd_vel_smoothed', '/mission/cmd_vel'), nodes['velocity_smoother']['remappings'])
        managed = nodes['lifecycle_manager_navigation']['parameters'][0]['node_names']
        self.assertNotIn('collision_monitor', managed)
        p = params['controller_server']['ros__parameters']
        self.assertEqual(p['failure_tolerance'], -1.0)
        self.assertEqual(p['progress_checker'], {'plugin': 'dase7503_nav::OperatorProgressChecker'})

    def test_obstacle_geometry_and_stop_stream_timeout_are_retained(self):
        _, operator = launch('operator')
        _, guarded = launch('guarded')
        for name in ('local_costmap', 'global_costmap'):
            self.assertEqual(operator[name], guarded[name])
        self.assertEqual(operator['velocity_smoother'], guarded['velocity_smoother'])

    def test_only_full_operator_mission_selects_no_recovery_tree(self):
        plan = ROOT.parents[1]/'tools/full_mission/plan.json'
        _, full = launch('operator', plan)
        path = Path(full['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'])
        self.assertEqual(path, ROOT/'config/full_mission_no_recovery.xml')
        tree = ET.parse(path)
        tags = [node.tag for node in tree.iter()]
        self.assertEqual(set(tags), {'root', 'BehaviorTree', 'PipelineSequence',
                                    'RateController', 'ComputePathToPose', 'FollowPath'})
        pipeline = tree.find('./BehaviorTree/PipelineSequence')
        self.assertEqual([child.tag for child in pipeline], ['RateController', 'FollowPath'])
        self.assertEqual(pipeline.find('RateController/ComputePathToPose').get('planner_id'), 'GridBased')
        self.assertEqual(pipeline.find('FollowPath').get('controller_id'), 'FollowPath')
        self.assertEqual(full['controller_server']['ros__parameters']['failure_tolerance'], -1.0)
        for mode, selected_plan in [('operator', ''), ('guarded', ''), ('guarded', plan)]:
            with self.subTest(mode=mode, mission_plan=str(selected_plan)):
                _, params = launch(mode, selected_plan)
                self.assertNotIn('default_nav_to_pose_bt_xml', params['bt_navigator']['ros__parameters'])

    def test_original_guarded_chain_still_routes_through_monitor(self):
        nodes, params = launch('guarded')
        self.assertIn('collision_monitor', nodes)
        self.assertIn('velocity_guard', nodes)
        self.assertIn(('cmd_vel_smoothed', '/navigation/cmd_vel_smoothed'), nodes['velocity_smoother']['remappings'])
        self.assertEqual(params['controller_server']['ros__parameters']['progress_checker']['plugin'], 'nav2_controller::SimpleProgressChecker')

    def test_full_transit_map_reaches_local_and_global_planners(self):
        plan_path = ROOT.parents[1]/'tools/full_mission/plan.json'
        _, params = launch('operator', plan_path)
        local = params['local_costmap']['local_costmap']['ros__parameters']
        global_map = params['global_costmap']['global_costmap']['ros__parameters']
        for costmap in (local, global_map):
            self.assertEqual(costmap['plugins'][0], 'static_layer')
            self.assertEqual(costmap['static_layer']['map_topic'], '/navigation_map')
            self.assertTrue(costmap['static_layer']['map_subscribe_transient_local'])
        actual = json.loads(plan_path.read_text())['scene']['empty_footprint']
        envelope = ast.literal_eval(global_map['footprint'])
        self.assertEqual(local['footprint'], global_map['footprint'])
        self.assertEqual(len(actual), 4)
        self.assertEqual(len(envelope), 32)
        radius = max(math.hypot(*p) for p in actual)
        self.assertAlmostEqual(math.hypot(*envelope[0])*math.cos(math.pi/32), radius)
        for key, expected in (('inflation_radius', .35), ('cost_scaling_factor', 5.)):
            self.assertEqual(local['inflation_layer'][key], expected)
            self.assertEqual(local['inflation_layer'][key], global_map['inflation_layer'][key])
        self.assertGreater(local['inflation_layer']['inflation_radius'],
                           math.hypot(*envelope[0])+local['footprint_padding'])
        self.assertEqual(params['controller_server']['ros__parameters']['FollowPath']['max_speed_xy'], .70)
        self.assertEqual(params['controller_server']['ros__parameters']['FollowPath']['max_vel_theta'], 1.60)
        self.assertEqual(params['controller_server']['ros__parameters']['FollowPath']['sim_time'], 1.0)
        smoother = params['velocity_smoother']['ros__parameters']
        self.assertEqual(smoother['max_velocity'], [.7,.7,1.6])
        self.assertEqual(smoother['min_velocity'], [-.7,-.7,-1.6])
        self.assertEqual(smoother['max_accel'], [.6,.6,.8])
        self.assertEqual(smoother['max_decel'], [-.6,-.6,-.8])

    def test_navigation_without_mission_plan_keeps_original_local_geometry(self):
        _, params = launch('operator')
        local = params['local_costmap']['local_costmap']['ros__parameters']
        self.assertEqual(len(ast.literal_eval(local['footprint'])), 4)
        self.assertEqual(local['inflation_layer']['inflation_radius'], .12)
        self.assertEqual(local['inflation_layer']['cost_scaling_factor'], 12.)

    def test_live_pickup_and_drop_update_both_nav_envelopes_but_preserve_actual_cargo(self):
        from decision.cargo_scene import CargoScene, compose, planner_footprint
        source = ROOT.parents[1]/'ros_ws/src/decision/decision/mission.py'
        tree = ast.parse(source.read_text())
        method = next(node for node in ast.walk(tree)
                      if isinstance(node, ast.FunctionDef) and node.name == 'apply_scene')
        namespace = dict(json=json, planner_footprint=planner_footprint,
                         SetParameters=SimpleNamespace(Request=SimpleNamespace),
                         Parameter=SimpleNamespace, ParameterValue=SimpleNamespace,
                         ParameterType=SimpleNamespace(PARAMETER_STRING=4),
                         ClearEntireCostmap=SimpleNamespace(Request=SimpleNamespace))
        exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), namespace)
        layout = json.loads((ROOT.parents[1]/'tools/full_mission/plan.json').read_text())['scene']
        scene = CargoScene(layout)
        calls = {}
        def client(kind, service):
            def request(value):
                if hasattr(value, 'parameters'):
                    calls[service] = json.loads(value.parameters[0].value.string_value)
                return SimpleNamespace(results=[SimpleNamespace(successful=True)])
            return SimpleNamespace(wait_for_service=lambda **kwargs: True, call_async=request)
        node = SimpleNamespace(scene=scene, args=SimpleNamespace(operator_control=True),
                               create_client=client, destroy_client=Mock(),
                               result=lambda value, *args: value, event=Mock())
        sizes = []
        for phase in ('empty', 'loaded', 'dropped'):
            if phase == 'loaded':
                # A measured off-centre attachment must affect both envelopes.
                scene.pickup('A', compose(scene.standing['A'], [-.02, .01, 0.]))
            elif phase == 'dropped':
                scene.drop([2.1, -.4, 0.])
            actual = scene.snapshot()['footprint']
            namespace['apply_scene'](node)
            local = calls['/local_costmap/local_costmap/set_parameters']
            global_map = calls['/global_costmap/global_costmap/set_parameters']
            self.assertEqual(local, global_map)
            self.assertEqual(local, planner_footprint(actual))
            self.assertEqual(calls['/cargo_support/set_parameters']['footprint'], actual)
            self.assertEqual(scene.snapshot()['footprint'], actual)
            sizes.append(max(math.hypot(*point) for point in local))
            self.assertLess(sizes[-1]+.01, .35)
        self.assertGreater(sizes[1], sizes[0])
        self.assertEqual(sizes[2], sizes[0])


if __name__ == '__main__':
    unittest.main()
