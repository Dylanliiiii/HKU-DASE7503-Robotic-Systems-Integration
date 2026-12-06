import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('device', Path(__file__).with_name('device.py'))
device = importlib.util.module_from_spec(spec)
spec.loader.exec_module(device)


class ReleaseSwitchTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name).resolve()
        self.root_patch = patch.object(device, 'ROOT', self.root)
        self.root_patch.start()
        self.addCleanup(self.root_patch.stop)
        self.unit_path = self.root / 'config' / device.UNIT
        unit_patch = patch.object(device, 'UNIT_PATH', self.unit_path)
        unit_patch.start()
        self.addCleanup(unit_patch.stop)
        self.old = self.release('old')
        self.new = self.release('new')

    def release(self, name):
        release = self.root / 'releases' / name
        release.mkdir(parents=True)
        (release / 'source/scripts').mkdir(parents=True)
        (release / 'source/scripts' / device.UNIT).write_text(name)
        (release / 'READY').touch()
        return release

    def test_success_keeps_previous_release(self):
        device.switch_link(self.root / 'current', self.old)
        with patch.object(device, 'run'), patch.object(device, 'health'):
            device.activate(self.new)
        self.assertEqual(device.link_target(self.root / 'current'), self.new)
        self.assertEqual(device.link_target(self.root / 'previous'), self.old)
        self.assertEqual(self.unit_path.read_text(), 'new')

    def test_failed_health_restores_previous_release(self):
        device.switch_link(self.root / 'current', self.old)
        with patch.object(device, 'run'), patch.object(device, 'health', side_effect=[RuntimeError('bad'), None]):
            with self.assertRaises(RuntimeError):
                device.activate(self.new)
        self.assertEqual(device.link_target(self.root / 'current'), self.old)
        self.assertFalse((self.root / 'previous').exists())
        self.assertEqual(self.unit_path.read_text(), 'old')

    def test_unbuilt_release_cannot_replace_current(self):
        device.switch_link(self.root / 'current', self.old)
        (self.new / 'READY').unlink()
        with self.assertRaises(RuntimeError):
            device.activate(self.new)
        self.assertEqual(device.link_target(self.root / 'current'), self.old)

    def test_failed_first_deployment_leaves_no_current(self):
        with patch.object(device, 'run'), patch.object(device, 'health', side_effect=RuntimeError('bad')), patch.object(device.subprocess, 'run'):
            with self.assertRaises(RuntimeError):
                device.activate(self.new)
        self.assertFalse((self.root / 'current').is_symlink())


if __name__ == '__main__':
    unittest.main()
