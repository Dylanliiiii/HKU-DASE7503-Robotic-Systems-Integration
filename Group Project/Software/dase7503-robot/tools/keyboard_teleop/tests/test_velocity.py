"""Check that keyboard combinations and the Pi relay agree on speed limits."""
import itertools
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'pi'))
from keyboard import command
from bridge import valid_velocity


class VelocityLimits(unittest.TestCase):
    def test_all_key_combinations_pass_relay(self):
        for held in itertools.product((False, True), repeat=6):
            keys = {key for key, down in zip('wasdqe', held) if down}
            velocity = command(keys)
            self.assertTrue(valid_velocity(*velocity), (keys, velocity))
            self.assertLessEqual(math.hypot(*velocity[:2]), 550)

    def test_new_limit_and_combined_motion(self):
        for values in ((550, 0, 1700), (-550, 0, -1700), (0, 550, 1700),
                       (388, -388, -1700), (0, 0, 0)):
            self.assertTrue(valid_velocity(*values), values)

    def test_out_of_range_commands_rejected(self):
        for values in ((551, 0, 0), (-551, 0, 0), (0, 551, 0), (0, -551, 0),
                       (389, 389, 0), (550, 1, 0), (0, 0, 1701), (0, 0, -1701)):
            self.assertFalse(valid_velocity(*values), values)


if __name__ == '__main__':
    unittest.main()
