import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from scene_geometry import MAP_FROM_WORLD, Pose


class SceneGeometryTest(unittest.TestCase):
    def test_world_and_navigation_map_match_existing_baseline(self):
        point = MAP_FROM_WORLD.compose(Pose((1.928, 1.605, 0.03)))
        for value, expected in zip(point.xyz, (0.772, -0.605, 0.03)):
            self.assertAlmostEqual(value, expected)

    def test_wheels_stay_on_the_car_when_it_turns(self):
        q = math.sqrt(0.5)
        body = Pose((1.1, 0.9, 0.0325), (0, 0, q, q))
        wheel = body.compose(Pose((0.082, 0.0795, 0), (-q, 0, 0, q)))
        visual = wheel.compose(Pose(q=(q, 0, 0, q)))
        for value, expected in zip(visual.xyz, (1.0205, 0.982, 0.0325)):
            self.assertAlmostEqual(value, expected)
        for value, expected in zip(visual.q, body.q):
            self.assertAlmostEqual(value, expected)


if __name__ == '__main__':
    unittest.main()
