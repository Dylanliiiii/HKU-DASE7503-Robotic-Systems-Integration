import unittest
from decision.mission_qr import matches, rack_target


class MissionQrTest(unittest.TestCase):
    def test_unknown_suffix_is_discovered_for_expected_rack(self):
        self.assertEqual(rack_target({'rack': 'D'}), ('RACKD', 'D'))
        self.assertTrue(matches('RACKD', 'RACKD_VI32'))
        self.assertTrue(matches('RACKD', 'RACKD_a1B2'))

    def test_different_rack_and_invalid_suffix_are_rejected(self):
        for text in ('RACKA_VI32', 'START', 'END', 'RACKD_', 'RACKD_TOOLONG', 'RACKD_!!!!'):
            self.assertFalse(matches('RACKD', text))

    def test_explicit_full_code_retains_exact_match(self):
        self.assertTrue(matches('RACKD_VI32', 'RACKD_VI32'))
        self.assertFalse(matches('RACKD_VI32', 'RACKD_9SF4'))

    def test_conflicting_identity_is_rejected(self):
        with self.assertRaises(ValueError): rack_target({'rack': 'A', 'qr': 'RACKD_VI32'})

    def test_invalid_target_is_rejected(self):
        for item in ({}, {'rack': 'E'}, {'rack': ['A']}, {'qr': 123}, {'qr': 'RACKA'}):
            with self.assertRaises(ValueError): rack_target(item)

    def test_markers_and_no_pending_stage(self):
        self.assertTrue(matches('START', 'START'))
        self.assertTrue(matches('END', 'END'))
        self.assertFalse(matches(None, 'START'))
        self.assertFalse(matches('START', 'END'))


if __name__ == '__main__':
    unittest.main()
