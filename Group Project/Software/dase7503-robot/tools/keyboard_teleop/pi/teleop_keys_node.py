#!/usr/bin/env python3
"""Publish manual-teleop key state and QR save status to Foxglove.

Runs on the Raspberry Pi beside foxglove_bridge. The Mac teleop sends its held
keys over the existing SSH link; the Pi bridge forwards those JSON lines to
127.0.0.1:17504, where this node turns them into ROS Bool topics. It also tails
the QR logger file, so /dashboard/qr_last only updates after a line really
reached the SD card.
"""
import json
import os
import socket
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

KEYS = ("w", "a", "s", "d", "q", "e", "1", "2", "3", "4", "5")


def topic_name(key):
    return f'k{key}' if key.isdigit() else key
QR_LOG = '~/.local/share/dase7503/qr_log/observations.jsonl'


class TeleopKeys(Node):
    def __init__(self):
        super().__init__('teleop_keys')
        self.declare_parameter('udp_port', 17504)
        self.declare_parameter('qr_log_path', os.path.expanduser(QR_LOG))
        self.qr_path = Path(self.get_parameter('qr_log_path').value).expanduser()
        self.key_pubs = {k: self.create_publisher(Bool, f'/teleop/key/{topic_name(k)}', 10) for k in KEYS}
        self.state_pub = self.create_publisher(String, '/teleop/keys', 10)
        latest = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.qr_pub = self.create_publisher(String, '/dashboard/qr_last', latest)
        self.qr_saved_pub = self.create_publisher(Bool, '/dashboard/qr_saved', 10)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('127.0.0.1', int(self.get_parameter('udp_port').value)))
        self.sock.setblocking(False)
        self.keys = set()
        self.armed = self.fault = False
        self.lift = 'unknown'
        self.version = 0
        self.last_rx = 0.
        try:
            self.qr_pos = self.qr_path.stat().st_size
        except OSError:
            self.qr_pos = 0
        self.qr_count = 0
        self.qr_saved_until = 0.
        self.create_timer(0.02, self.poll_udp)
        self.create_timer(0.05, self.publish_keys)
        self.create_timer(0.5, self.poll_qr)
        self.create_timer(0.5, self.publish_qr_saved)
        self.publish_last_existing()
        self.get_logger().info(
            f'teleop display on udp 127.0.0.1:{self.get_parameter("udp_port").value}; '
            f'QR log {self.qr_path}')

    def publish_last_existing(self):
        """Show the last line already on the SD card, so Foxglove can prove the
        log path without needing a fresh scan. New scans still update the count."""
        try:
            size = self.qr_path.stat().st_size
            with self.qr_path.open('rb') as stream:
                stream.seek(max(0, size - 8192))
                tail = stream.read()
        except OSError:
            return
        lines = [line for line in tail.splitlines() if line.strip()]
        if not lines:
            return
        try:
            record = json.loads(lines[-1].decode('utf-8'))
        except (ValueError, UnicodeDecodeError):
            return
        record.update(saved=True, existing=True, count=0)
        self.qr_pub.publish(String(data=json.dumps(record, ensure_ascii=False)))

    def poll_udp(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
            except (BlockingIOError, OSError):
                return
            try:
                payload = json.loads(data.decode('utf-8'))
            except (ValueError, UnicodeDecodeError):
                continue
            keys = payload.get('keys')
            if isinstance(keys, list):
                self.keys = {str(k) for k in keys if str(k) in KEYS}
            self.armed = bool(payload.get('armed'))
            self.fault = bool(payload.get('fault'))
            self.lift = str(payload.get('lift', 'unknown'))
            try:
                self.version = int(payload.get('version', 0))
            except (TypeError, ValueError):
                self.version = 0
            self.last_rx = time.monotonic()

    def publish_keys(self):
        fresh = time.monotonic() - self.last_rx < .5
        keys = self.keys if fresh else set()
        for name, publisher in self.key_pubs.items():
            publisher.publish(Bool(data=name in keys))
        self.state_pub.publish(String(data=json.dumps({
            'keys': sorted(keys), 'armed': self.armed if fresh else False,
            'lift': self.lift if fresh else 'unknown',
            'fault': self.fault if fresh else False,
            'version': self.version, 'stale': not fresh,
        }, separators=(',', ':'))))

    def poll_qr(self):
        try:
            size = self.qr_path.stat().st_size
        except OSError:
            return
        if size < self.qr_pos:
            self.qr_pos = 0
        if size == self.qr_pos:
            return
        try:
            with self.qr_path.open('rb') as stream:
                stream.seek(self.qr_pos)
                chunk = stream.read(size - self.qr_pos)
        except OSError:
            return
        end = chunk.rfind(b'\n')
        if end < 0:
            return  # A line is still being written; retry next tick.
        self.qr_pos += end + 1
        for line in chunk[:end].split(b'\n'):
            if not line.strip():
                continue
            try:
                record = json.loads(line.decode('utf-8'))
            except (ValueError, UnicodeDecodeError):
                continue
            self.qr_count += 1
            record['saved'] = True
            record['count'] = self.qr_count
            self.qr_pub.publish(String(data=json.dumps(record, ensure_ascii=False)))
            self.qr_saved_until = time.monotonic() + 3.
            self.get_logger().info(f'QR saved: {record.get("raw_text")!r}')

    def publish_qr_saved(self):
        self.qr_saved_pub.publish(Bool(data=time.monotonic() < self.qr_saved_until))


def main(args=None):
    rclpy.init(args=args)
    node = TeleopKeys()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
