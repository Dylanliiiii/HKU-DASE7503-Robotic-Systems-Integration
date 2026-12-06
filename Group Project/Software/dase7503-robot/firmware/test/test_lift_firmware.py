"""Host-only tests; no ESP32 or USB access."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class FirmwareScenarios(unittest.TestCase):
    def test_lift_and_chassis_state_machines(self):
        root = Path(__file__).resolve().parent
        compiler = shutil.which('c++')
        self.assertIsNotNone(compiler, 'A C++17 compiler is required for firmware logic tests')
        with tempfile.TemporaryDirectory(prefix='dase-lift-test-') as temp:
            binary = Path(temp) / 'scenarios'
            subprocess.run([compiler, '-std=c++17', '-Wall', '-Wextra', '-Werror',
                            '-I', str(root / 'fakes'), '-I', str(root.parent / 'chassis_lift'),
                            str(root / 'lift_scenarios.cpp'), str(root.parent / 'chassis_lift/lift.cpp'),
                            '-o', str(binary)], check=True)
            result = subprocess.run([str(binary)], check=True, capture_output=True, text=True)
            self.assertIn('PASS:', result.stdout)


if __name__ == '__main__':
    unittest.main()
