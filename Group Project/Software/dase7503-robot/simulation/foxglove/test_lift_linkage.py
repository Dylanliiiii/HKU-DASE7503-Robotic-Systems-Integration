import json
import math
from pathlib import Path
import sys
import unittest

dashboard = Path(__file__).resolve().parent
sys.path.insert(0, str(dashboard))
from lift_linkage import LiftLinkage
from scene_geometry import Pose


class LiftLinkageTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        manifest = json.loads((dashboard / 'visual_meshes/lift.json').read_text(encoding='utf-8'))
        cls.lift = LiftLinkage(**manifest['linkage'])
        cls.groups = {entry['name']: entry for entry in manifest['moving']}

    def pivot(self, group_name, state, distance=0):
        group = self.groups[group_name]
        origin = tuple(group['origin'])
        sign = group['rotation']
        zenith = math.asin(self.lift.reference_half_height / self.lift.arm_length)
        offset = (math.cos(zenith) * distance * sign, 0.0, math.sin(zenith) * distance)
        pose = state.pose(origin, group['slide'], group['rise'], sign)
        return pose.compose(Pose(offset)).xyz

    def assert_point(self, a, b):
        for x, y in zip(a, b):
            self.assertAlmostEqual(x, y, places=6)

    def test_two_scissor_stages_and_sliders_stay_connected(self):
        length = self.lift.arm_length
        for height in (0.0, .017, .045, .09, .095, .045, 0.0):
            with self.subTest(height=height):
                state = self.lift.at(self.lift.platform_z + height)
                r1a, r1b, r2a, r2b = ('lower_fixed_arm', 'lower_slider_arm',
                                      'upper_fixed_side_arm', 'upper_slider_side_arm')
                self.assert_point(self.pivot(r1a, state, length / 2), self.pivot(r1b, state, length / 2))
                self.assert_point(self.pivot(r2a, state, length / 2), self.pivot(r2b, state, length / 2))
                self.assert_point(self.pivot(r1b, state, length), self.pivot(r2a, state))
                self.assert_point(self.pivot(r1a, state, length), self.pivot(r2b, state))
                self.assert_point(self.pivot(r1b, state), self.pivot('lower_slider_hardware', state))
                self.assert_point(self.pivot(r2a, state, length), self.pivot('upper_slider_hardware', state))
                self.assertAlmostEqual(self.pivot(r2b, state, length)[2], self.pivot(r1a, state)[2]
                                       + 2 * self.lift.reference_half_height + height, places=6)

    def test_pinion_and_rack_reverse_and_return_together(self):
        rest = self.lift.at(self.lift.platform_z)
        raised = self.lift.at(self.lift.platform_z + .09)
        self.assertAlmostEqual(rest.slide, 0, places=12)
        self.assertAlmostEqual(rest.arm_angle, 0, places=12)
        self.assertGreater(raised.arm_angle, 0)
        self.assertLess(raised.slide, 0)
        self.assertLess(raised.pinion_angle, 0)
        self.assertAlmostEqual(raised.pinion_angle * self.lift.pitch_radius, raised.slide)
        gear = self.groups['pinion']
        self.assertEqual(rest.pose(**{k: gear[k] for k in ('origin', 'slide', 'rise', 'rotation')}).xyz,
                         raised.pose(**{k: gear[k] for k in ('origin', 'slide', 'rise', 'rotation')}).xyz)
        self.assertEqual(self.lift.at(self.lift.platform_z), rest)


if __name__ == '__main__':
    unittest.main()
