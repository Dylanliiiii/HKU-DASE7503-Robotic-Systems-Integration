#!/usr/bin/env python3
"""Preview freshness and HTTP checks; no physical camera required."""
import json
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import urlopen

import cv2
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from robot_interfaces.msg import QrObservation
from camera_preview import Preview, handler_for


class PreviewTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = Preview()
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), handler_for(self.node))
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = 'http://127.0.0.1:' + str(self.server.server_port)

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.node.destroy_node()

    def frame(self):
        self.node.on_image(self.node.bridge.cv2_to_imgmsg(
            np.zeros((720, 1280, 3), dtype=np.uint8), encoding='bgr8'))

    def test_no_image_and_stale_snapshot_rejected(self):
        for before_frame in (True, False):
            if not before_frame:
                self.frame()
                self.node.last_image -= 4
            with self.assertRaises(HTTPError) as caught:
                urlopen(self.url + '/snapshot.jpg', timeout=2)
            self.assertEqual(caught.exception.code, 503)
            self.assertEqual(self.node.snapshot()['state'], 'camera_stale')

    def test_image_and_stream_use_preview_size(self):
        self.frame()
        with urlopen(self.url + '/snapshot.jpg', timeout=2) as response:
            image = cv2.imdecode(np.frombuffer(response.read(), dtype=np.uint8), 1)
        self.assertEqual(image.shape[:2], (540, 960))
        with urlopen(self.url + '/stream', timeout=2) as response:
            self.assertIn('multipart/x-mixed-replace', response.headers['Content-Type'])
            self.assertEqual(response.readline(), b'--frame\r\n')
            self.assertEqual(response.readline(), b'Content-Type: image/jpeg\r\n')

    def test_qr_is_history_and_scanner_loss_is_visible(self):
        self.frame()
        self.assertEqual(self.node.snapshot()['state'], 'scanner_stale')
        qr = QrObservation(raw_text='RACKA_4X6M', kind='rack', rack='A',
                           team_token='4X6M', valid=True, simulated=True)
        self.node.on_qr(qr)
        self.node.on_status(DiagnosticArray(status=[DiagnosticStatus(
            name='camera_scan', message='no_qr')]))
        self.node.last_qr -= 5
        with urlopen(self.url + '/status', timeout=2) as response:
            state = json.load(response)
        self.assertEqual(state['state'], 'no_qr')
        self.assertGreaterEqual(state['qr_age'], 5)
        self.assertTrue(state['last_qr']['simulated'])
        self.node.last_status = time.monotonic() - 4
        self.assertEqual(self.node.snapshot()['state'], 'scanner_stale')


if __name__ == '__main__':
    unittest.main()
