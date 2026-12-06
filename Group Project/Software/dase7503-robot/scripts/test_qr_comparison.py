#!/usr/bin/env python3
"""Integration checks for the live comparison; requires official local models."""
import os
import time
import unittest

import cv2
import numpy as np
from qr_comparison import QrComparison


class ComparisonTest(unittest.TestCase):
    def setUp(self):
        cv2.setNumThreads(2)
        self.comparison = QrComparison(os.environ.get('QR_COMPARE_MODELS'))

    def tearDown(self):
        self.comparison.close()

    def sample(self, image, number):
        self.comparison.last_submit = 0
        self.comparison.submit(image, str(number))
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            state = self.comparison.snapshot()
            if state['total'] >= number:
                return state
            time.sleep(0.02)
        self.fail('Timed out waiting for paired decode')

    def test_same_frame_read_blank_and_reset(self):
        qr = cv2.QRCodeEncoder_create().encode('RACKA_4X6M')
        qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        qr = cv2.resize(qr, (330, 330), interpolation=cv2.INTER_NEAREST)
        image = np.full((720, 1280, 3), 255, np.uint8)
        image[195:525, 475:805] = cv2.cvtColor(qr, cv2.COLOR_GRAY2BGR)
        state = self.sample(image, 1)
        self.assertEqual(state['stamp'], '1')
        for name in ('opencv', 'wechat'):
            self.assertEqual(state['results'][name]['texts'], ['RACKA_4X6M'])
            self.assertEqual(state['stats'][name]['hits'], 1)
            self.assertFalse(state['results'][name]['error'])
        state = self.sample(np.full_like(image, 255), 2)
        self.assertEqual(state['samples'], 2)
        for name in ('opencv', 'wechat'):
            self.assertEqual(state['results'][name]['texts'], [])
            self.assertEqual(state['stats'][name]['hits'], 1)
        self.comparison.reset()
        state = self.comparison.snapshot()
        self.assertEqual(state['samples'], 0)
        self.assertIsNone(state['results'])


if __name__ == '__main__':
    unittest.main()
