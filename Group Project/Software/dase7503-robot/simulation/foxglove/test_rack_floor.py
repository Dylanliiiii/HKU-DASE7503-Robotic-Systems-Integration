from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from rack_floor import add_rack_floor_marks

WORLD = Path(__file__).resolve().parents[1] / 'navigation/gamefield/mecanum/navigation/mission_world_audit.sdf'


class RackFloorTest(unittest.TestCase):
    def test_four_pads_follow_rack_footprints_without_adding_collisions(self):
        original = ET.parse(WORLD)
        with tempfile.TemporaryDirectory() as directory:
            world = Path(directory) / 'field.sdf'
            world.write_bytes(WORLD.read_bytes())
            add_rack_floor_marks(world)
            result = ET.parse(world)

        link = result.find("./world/model[@name='field']/link[@name='body']")
        for letter in 'ABCD':
            with self.subTest(rack=letter):
                pad = link.find(f"./visual[@name='rack_floor_{letter}']")
                x, y, z, *_ = map(float, pad.findtext('pose').split())
                expected = original.findtext(f"./world/model[@name='rack_{letter}']/pose").split()
                self.assertAlmostEqual(x, float(expected[0]))
                self.assertAlmostEqual(y, float(expected[1]))
                width, length, thickness = map(float, pad.findtext('geometry/box/size').split())
                self.assertAlmostEqual(width, 0.165)
                self.assertAlmostEqual(length, 0.373)
                strokes = [item for item in link.findall('visual') if item.get('name').startswith(f'rack_letter_{letter}_')]
                self.assertGreaterEqual(len(strokes), 3)
                positions = [tuple(map(float, stroke.findtext('pose').split())) for stroke in strokes]
                for axis, center in enumerate((x, y)):
                    coordinates = [pose[axis] for pose in positions]
                    self.assertLess(abs((min(coordinates) + max(coordinates)) / 2 - center), .008)
                for stroke in strokes:
                    _, _, ink_height, _, _, _ = map(float, stroke.findtext('pose').split())
                    self.assertGreater(ink_height, z + thickness / 2)
        self.assertEqual(len(result.findall('.//collision')), len(original.findall('.//collision')))


if __name__ == '__main__':
    unittest.main()
