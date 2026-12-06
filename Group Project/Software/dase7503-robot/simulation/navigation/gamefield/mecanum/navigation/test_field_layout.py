"""Check the photo-confirmed rack layout across geometry, goals and map data."""
import ast
import unittest
from pathlib import Path
import xml.etree.ElementTree as ET


ROOT = Path(__file__).resolve().parent
EXPECTED = {'A': (1.122, .535), 'B': (1.834, 1.375),
            'C': (1.328, 1.685), 'D': (1.928, .395)}


def assignment(filename, name):
    tree = ast.parse((ROOT / filename).read_text())
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign):
            if any(isinstance(target, ast.Name) and target.id == name for target in node.targets):
                return ast.literal_eval(node.value)
    raise AssertionError(f'{name} missing from {filename}')


class FieldLayoutTests(unittest.TestCase):
    def test_start_and_end_boards_stay_at_the_confirmed_positions(self):
        world = ET.parse(ROOT / 'mission_world_audit.sdf')
        for name, expected in {'START': (2.46, .66), 'END': (.74, .36)}.items():
            for kind, prefix in [('visual', 'qr_board_'), ('collision', 'collision_qr_board_')]:
                pose = world.find(f"./world/model[@name='field']/link/{kind}[@name='{prefix}{name}']/pose")
                self.assertEqual(tuple(map(float, pose.text.split()[:2])), expected)

    def test_world_and_runtime_targets_match_the_confirmed_layout(self):
        world = ET.parse(ROOT / 'mission_world_audit.sdf')
        for letter, expected in EXPECTED.items():
            pose = world.find(f"./world/model[@name='rack_{letter}']/pose")
            self.assertEqual(tuple(map(float, pose.text.split()[:2])), expected)
        self.assertEqual(assignment('sim_rack_mission.py', 'RACKS'), EXPECTED)
        self.assertEqual(dict(zip('ABCD', assignment('mission_support.py', 'RACKS'))), EXPECTED)

    def test_named_navigation_goals_use_the_same_rack_y_coordinates(self):
        goals = assignment('navigate.py', 'goals')
        for letter, (_, y) in EXPECTED.items():
            self.assertAlmostEqual(goals['rack_' + letter][1], 1-y)

    def test_static_map_has_legs_at_the_corrected_positions(self):
        with (ROOT / 'maps/competition_car1.pgm').open('rb') as stream:
            self.assertEqual(stream.readline().strip(), b'P5')
            width, height = map(int, stream.readline().split())
            self.assertEqual(stream.readline().strip(), b'255')
            data = stream.read()
        self.assertEqual(len(data), width*height)
        occupied = []
        for row in range(height):
            for col in range(width):
                if data[row*width+col] < 90:
                    mx = -.34 + (col+.5)*.02
                    my = -1.04 + (height-row-.5)*.02
                    occupied.append((2.7-mx, 1-my))
        for letter, (x, y) in EXPECTED.items():
            for dx in (-.07, .07):
                for dy in (-.174, .174):
                    with self.subTest(rack=letter, leg=(dx, dy)):
                        self.assertTrue(any(abs(px-x-dx)<.04 and abs(py-y-dy)<.04
                                            for px, py in occupied))
                        self.assertFalse(any(abs(px-x-dx)<.04 and abs(py-(2-y)-dy)<.04
                                             for px, py in occupied))


if __name__ == '__main__':
    unittest.main()
