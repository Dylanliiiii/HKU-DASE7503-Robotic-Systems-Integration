"""Check that another checkout can run without the author's home directory."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from urllib.parse import unquote, urlparse
from urllib.request import url2pathname
import xml.etree.ElementTree as ET

import prepare_runtime


ROOT = Path(__file__).resolve().parent


class PortabilityTests(unittest.TestCase):
    def test_wheel_friction_frame_extension_keeps_gazebo_prefix(self):
        with tempfile.TemporaryDirectory() as folder:
            runtime = prepare_runtime.prepare(Path(folder))
            robot = (runtime / 'mecanum/navigation/mission_robot.urdf').read_text()
            self.assertEqual(robot.count('gz:expressed_in="base_footprint"'), 4)
            self.assertIn('xmlns:gz="http://gazebosim.org/schema"', robot)
            self.assertNotIn('ns0:', robot)

    def test_every_model_and_map_reference_resolves_in_a_new_location(self):
        with tempfile.TemporaryDirectory(prefix='team navigation ') as folder:
            runtime = prepare_runtime.prepare(Path(folder))
            nav = runtime / 'mecanum/navigation'
            references = []
            for name in ('mission_world_audit.sdf', 'mission_robot.urdf'):
                tree = ET.parse(nav / name)
                references += [n.text for n in tree.findall('.//uri')]
                references += [n.attrib['filename'] for n in tree.findall('.//mesh')
                               if 'filename' in n.attrib]
            self.assertGreaterEqual(len(references), 10)
            for uri in references:
                with self.subTest(uri=uri):
                    self.assertTrue(uri.startswith('file:'))
                    asset = Path(url2pathname(unquote(urlparse(uri).path)))
                    self.assertTrue(asset.is_relative_to(runtime))
                    self.assertTrue(asset.is_file())
            yaml = (nav / 'mission_nav2.yaml').read_text(encoding='utf-8')
            self.assertIn((nav / 'maps/competition_car1.yaml').as_posix(), yaml)
            self.assertTrue((nav / 'maps/competition_car1.pgm').is_file())
            self.assertTrue((nav / '../../field_view.config').resolve().is_file())
            for file in nav.iterdir():
                if file.suffix in ('.py', '.sh', '.yaml', '.sdf', '.urdf'):
                    self.assertNotIn('/home/dase7503/', file.read_text(encoding='utf-8'))

    def test_preparation_preserves_the_verified_baseline(self):
        manifest = json.loads((ROOT / 'baseline_sha256.json').read_text())
        with tempfile.TemporaryDirectory() as folder:
            prepare_runtime.prepare(Path(folder))
        for name, expected in manifest.items():
            self.assertEqual(hashlib.sha256((ROOT / name).read_bytes()).hexdigest(), expected, name)

    def test_repeated_preparation_keeps_previous_results(self):
        with tempfile.TemporaryDirectory() as folder:
            first = prepare_runtime.prepare(Path(folder))
            result = first / 'mecanum/navigation/results/keep.txt'
            result.parent.mkdir()
            result.write_text('previous result')
            second = prepare_runtime.prepare(Path(folder))
            self.assertNotEqual(first, second)
            self.assertEqual(result.read_text(), 'previous result')

    def test_gazebo_partition_is_separate_from_the_existing_demonstration(self):
        with tempfile.TemporaryDirectory() as folder:
            runtime = prepare_runtime.prepare(Path(folder))
            nav = runtime / 'mecanum/navigation'
            for name in ('sim_rack_mission.py', 'mission.launch.py', 'start_simulation.sh',
                         'run_comparison_trial.sh', 'run_demo.sh'):
                text = (nav / name).read_text(encoding='utf-8')
                self.assertIn(prepare_runtime.PARTITION, text)
                self.assertNotIn('dase7503_field', text)


if __name__ == '__main__':
    unittest.main()
