import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from configure_runtime import asset_regex, configure


class DashboardTest(unittest.TestCase):
    def test_allowlist_is_scoped_to_this_sessions_robot_meshes(self):
        import re
        runtime = Path('/tmp/demo.1/gamefield').resolve()
        rule = asset_regex(runtime)
        uri = runtime.as_uri() + '/mecanum/final_car_mesh/'
        self.assertTrue(re.fullmatch(rule, uri + 'wheel.stl'))
        self.assertFalse(re.fullmatch(rule, uri.replace('demo.1', 'demoX1') + 'wheel.stl'))
        self.assertFalse(re.fullmatch(rule, uri + '../wheel.stl'))

    def test_automatic_and_manual_inputs_cannot_share_the_smoother(self):
        import tempfile
        for mode in ('demo', 'manual'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as tmp:
                root = Path(tmp)
                nav = root / 'mecanum/navigation'
                nav.mkdir(parents=True)
                path = nav / 'mission.launch.py'
                path.write_text("        if name in ['controller_server','behavior_server','velocity_smoother']:\n            remaps.append(('cmd_vel','cmd_vel_nav'))\n")
                bridge = nav / 'mission_bridge.yaml'
                bridge.write_text('- direction: GZ_TO_ROS\n  gz_topic_name: odom\n')
                configure(root, mode)
                result = path.read_text()
                self.assertEqual('/dashboard/manual_selected' in result, mode == 'manual')
                self.assertIn("('cmd_vel','cmd_vel_nav')", result)
                self.assertEqual('/dashboard/sim_lift_target' in bridge.read_text(), mode == 'manual')


if __name__ == '__main__':
    unittest.main()
