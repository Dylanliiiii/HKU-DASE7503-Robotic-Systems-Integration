#!/usr/bin/env python3
"""Exercise image decoding, ROS output and camera-loss reporting without hardware."""
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import cv2
import rclpy
from ament_index_python.packages import get_package_prefix
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import QrObservation
from sensor_msgs.msg import Image


def main():
    executable = Path(get_package_prefix('camera_scan')) / 'lib/camera_scan/image_scanner'
    with tempfile.TemporaryFile(mode='w+') as log:
        process = subprocess.Popen([str(executable), '--ros-args', '-p',
                                    'image_topic:=/test/qr_image', '-p', 'simulated:=true'],
                                   stdout=log, stderr=subprocess.STDOUT)
        rclpy.init()
        node = rclpy.create_node('image_smoke_test')
        observations, statuses = [], []
        qr_sub = node.create_subscription(QrObservation, '/perception/qr', observations.append, 10)
        status_sub = node.create_subscription(DiagnosticArray, '/perception/qr_status', statuses.append, 10)
        publisher = node.create_publisher(Image, '/test/qr_image', qos_profile_sensor_data)
        qr = cv2.QRCodeEncoder_create().encode('RACKC_K8Y3')
        qr = cv2.copyMakeBorder(qr, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
        qr = cv2.resize(qr, None, fx=8, fy=8, interpolation=cv2.INTER_NEAREST)
        frame = CvBridge().cv2_to_imgmsg(cv2.cvtColor(qr, cv2.COLOR_GRAY2BGR), encoding='bgr8')
        frame.header.frame_id = 'ci_qr_fixture'
        try:
            deadline = time.monotonic() + 15
            passed = False
            while time.monotonic() < deadline and process.poll() is None:
                frame.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(frame)
                rclpy.spin_once(node, timeout_sec=0.2)
                if any(m.raw_text == 'RACKC_K8Y3' and m.kind == 'rack' and m.rack == 'C'
                       and m.team_token == 'K8Y3' and m.valid and m.simulated
                       and m.header.frame_id == 'ci_qr_fixture' for m in observations):
                    passed = True
                    break
            if not passed:
                raise RuntimeError('Image fixture did not produce the expected typed QR observation')
            statuses.clear()
            # Stop sending images; recent healthy statuses must not mask a disconnected camera.
            deadline = time.monotonic() + 8
            stale = False
            while time.monotonic() < deadline and process.poll() is None:
                rclpy.spin_once(node, timeout_sec=0.5)
                if any(s.name == 'camera_scan' and s.level == DiagnosticStatus.ERROR and s.message == 'camera_stale'
                       and any(v.key == 'decoder' and v.value == 'wechat_qrcode' for v in s.values)
                       and (message.header.stamp.sec + message.header.stamp.nanosec / 1e9)
                       - (frame.header.stamp.sec + frame.header.stamp.nanosec / 1e9) >= 3.0
                       for message in statuses for s in message.status):
                    stale = True
                    break
            if not stale:
                raise RuntimeError('Missing camera-stale diagnostic after image input stops')
            print('PASS: image -> typed QR observation and camera-loss diagnostic')
        except Exception:
            log.seek(0)
            print(log.read())
            raise
        finally:
            process.send_signal(signal.SIGINT) if process.poll() is None else None
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
