import ast
import copy
import importlib.util
import math
from pathlib import Path
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

spec = importlib.util.spec_from_file_location('navigation_scan', Path(__file__).parents[1]/'scripts/navigation_scan.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class BodyMaskTest(unittest.TestCase):
    def test_internal_rear_body_return(self):
        self.assertTrue(module.hits_chassis(.12, math.pi))

    def test_obstacle_just_ahead_of_body_is_preserved(self):
        self.assertFalse(module.hits_chassis(.03, 0.))

    def test_external_side_is_preserved_at_close_range(self):
        self.assertFalse(module.hits_chassis(.096, math.pi/2))

    def test_recorded_internal_side_return_is_filtered(self):
        self.assertTrue(module.hits_chassis(.085, math.pi/2))

    def test_vehicle_perimeter_band_is_preserved(self):
        self.assertFalse(module.hits_chassis(.092, math.pi/2))

    def test_external_rear_is_preserved(self):
        self.assertFalse(module.hits_chassis(.240, math.pi))

    def test_configured_laser_yaw_is_used(self):
        self.assertTrue(module.hits_chassis(.12, 0., laser_yaw=math.pi))
        self.assertFalse(module.hits_chassis(.12, 0., laser_yaw=0.))

    def test_unknown_or_invalid_return_is_not_classified_as_body(self):
        for value in (math.nan, math.inf, -1.):
            self.assertFalse(module.hits_chassis(value, math.pi))


class NavigationScanTimingTest(unittest.TestCase):
    def test_filter_preserves_acquisition_stamp_timing_and_input_message(self):
        # Exercise the actual ROS callback without installing ROS on the Mac.
        tree = ast.parse(Path(module.__file__).read_text())
        receive = next(n for n in ast.walk(tree)
                       if isinstance(n, ast.FunctionDef) and n.name == 'receive')
        namespace = dict(copy=copy, math=math, hits_chassis=module.hits_chassis,
                         hits_carried_leg=module.hits_carried_leg)
        exec(compile(ast.Module(body=[receive], type_ignores=[]), module.__file__, 'exec'), namespace)
        msg = SimpleNamespace(header=SimpleNamespace(frame_id='laser',
                              stamp=SimpleNamespace(sec=1795566465, nanosec=100000000)),
                              angle_min=0., angle_increment=math.pi/2,
                              scan_time=.1, time_increment=.0002,
                              ranges=[.03, .085, .240], intensities=[1., 2., 3.])
        node = SimpleNamespace(frame='laser', geometry=(.1209, 0., 0.), cargo={},
                               output=SimpleNamespace(publish=Mock()),
                               get_clock=Mock(side_effect=AssertionError('Filtering must not retimestamp scans')))
        namespace['receive'](node, msg)
        node.get_clock.assert_not_called()
        node.output.publish.assert_called_once()
        output = node.output.publish.call_args.args[0]
        self.assertEqual(output.header.stamp, msg.header.stamp)
        self.assertIsNot(output.header, msg.header)
        self.assertEqual((output.scan_time, output.time_increment), (.1, .0002))
        self.assertEqual(output.ranges[0], .03)
        self.assertTrue(math.isnan(output.ranges[1]))
        self.assertEqual(output.ranges[2], .240)
        self.assertEqual(output.intensities, msg.intensities)
        self.assertEqual(msg.ranges, [.03, .085, .240])


if __name__ == '__main__':
    unittest.main()
