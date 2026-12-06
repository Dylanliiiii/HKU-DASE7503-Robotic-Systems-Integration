#!/usr/bin/env python3
import time
import rclpy
from robot_interfaces.msg import QrObservation

rclpy.init()
node = rclpy.create_node('deployment_healthcheck')
received = []
subscription = node.create_subscription(QrObservation, '/perception/qr', received.append, 10)
deadline = time.monotonic() + 20
passed = False
try:
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
        names = set(node.get_node_names())
        if received and {'mock_scanner', 'observation_monitor'} <= names:
            msg = received[-1]
            if msg.simulated and msg.valid and msg.kind == 'start' and msg.raw_text == 'START':
                passed = True
                break
finally:
    node.destroy_node()
    rclpy.shutdown()
if not passed:
    raise SystemExit('FAIL: mock nodes or expected typed QR observation missing')
print('PASS: both nodes discovered and typed simulated START observation received')
