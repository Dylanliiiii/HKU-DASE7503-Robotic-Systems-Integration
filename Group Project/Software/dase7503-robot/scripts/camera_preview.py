#!/usr/bin/env python3
"""Read-only ROS camera preview, bound to loopback for use through SSH."""
import json
import os
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import threading
import time

import cv2
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import QrObservation
from sensor_msgs.msg import Image
from qr_comparison import QrComparison


class Preview(Node):
    def __init__(self, model_dir=None, compare=False):
        super().__init__('camera_preview')
        self.comparison = QrComparison(model_dir) if compare or model_dir else None
        self.condition = threading.Condition()
        self.bridge = CvBridge()
        self.jpeg = None
        self.sequence = 0
        self.frames = deque(maxlen=100)
        self.last_image = None
        self.last_status = None
        self.status_text = 'waiting'
        self.last_qr = None
        self.qr = None
        self.error = ''
        self.create_subscription(Image, '/camera/image_raw', self.on_image,
                                 qos_profile_sensor_data)
        self.create_subscription(QrObservation, '/perception/qr', self.on_qr, 10)
        self.create_subscription(DiagnosticArray, '/perception/qr_status', self.on_status, 10)

    def on_image(self, msg):
        now = time.monotonic()
        with self.condition:
            self.last_image = now
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            if self.comparison:
                stamp = f'{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}'
                self.comparison.submit(frame, stamp)
            height, width = frame.shape[:2]
            if width > 960:
                frame = cv2.resize(frame, (960, round(height * 960 / width)),
                                   interpolation=cv2.INTER_AREA)
            ok, encoded = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if not ok:
                raise RuntimeError('JPEG encoding failed')
            with self.condition:
                self.jpeg = encoded.tobytes()
                self.sequence += 1
                self.frames.append(now)
                self.error = ''
                self.condition.notify_all()
        except Exception as exc:
            with self.condition:
                self.error = str(exc)

    def on_qr(self, msg):
        with self.condition:
            self.last_qr = time.monotonic()
            self.qr = {name: getattr(msg, name) for name in
                       ('raw_text', 'valid', 'kind', 'rack', 'team_token', 'simulated')}
            self.qr['stamp'] = f'{msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}'

    def on_status(self, msg):
        for status in msg.status:
            if status.name == 'camera_scan':
                with self.condition:
                    self.status_text = status.message
                    self.last_status = time.monotonic()

    def snapshot(self):
        now = time.monotonic()
        with self.condition:
            age = lambda stamp: None if stamp is None else round(now - stamp, 2)
            image_age, status_age = age(self.last_image), age(self.last_status)
            frames = [stamp for stamp in self.frames if now - stamp < 5]
            fps = (len(frames) - 1) / (frames[-1] - frames[0]) if len(frames) > 1 else 0
            state = self.status_text
            if image_age is None or image_age > 3:
                state = 'camera_stale'
            elif self.error:
                state = 'preview_error'
            elif status_age is None or status_age > 3:
                state = 'scanner_stale'
            return dict(state=state, image_age=image_age, status_age=status_age,
                        preview_fps=round(fps, 1), sequence=self.sequence,
                        last_qr=self.qr, qr_age=age(self.last_qr), error=self.error,
                        comparison=self.comparison.snapshot() if self.comparison else {'enabled': False})


def handler_for(node):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def reply(self, content_type, data, status=200):
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_POST(self):
            if self.path != '/comparison/reset' or not node.comparison:
                self.send_error(404)
                return
            node.comparison.reset()
            self.reply('application/json', b'{"ok":true}')

        def do_GET(self):
            path = self.path.split('?', 1)[0]
            try:
                if path == '/':
                    self.reply('text/html; charset=utf-8',
                               Path(__file__).with_name('preview.html').read_bytes())
                elif path == '/status':
                    self.reply('application/json', json.dumps(node.snapshot()).encode())
                elif path == '/snapshot.jpg':
                    with node.condition:
                        jpeg, last = node.jpeg, node.last_image
                    if jpeg is None or last is None or time.monotonic() - last > 3:
                        self.reply('text/plain', b'No fresh camera image', 503)
                    else:
                        self.reply('image/jpeg', jpeg)
                elif path == '/stream':
                    self.connection.settimeout(5)
                    self.send_response(200)
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                    self.send_header('Cache-Control', 'no-store')
                    self.end_headers()
                    sequence = -1
                    while rclpy.ok():
                        with node.condition:
                            node.condition.wait_for(lambda: node.sequence != sequence, timeout=2)
                            if node.jpeg is None or node.sequence == sequence:
                                continue
                            sequence, jpeg = node.sequence, node.jpeg
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg + b'\r\n')
                        self.wfile.flush()
                else:
                    self.send_error(404)
            except (BrokenPipeError, ConnectionResetError, TimeoutError):
                pass
    return Handler


def main():
    rclpy.init()
    cv2.setNumThreads(2)
    node = Preview(os.environ.get('QR_COMPARE_MODELS'), os.environ.get('QR_COMPARE') == '1')
    server = ThreadingHTTPServer(('127.0.0.1', 8765), handler_for(node))
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        if node.comparison:
            node.comparison.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
