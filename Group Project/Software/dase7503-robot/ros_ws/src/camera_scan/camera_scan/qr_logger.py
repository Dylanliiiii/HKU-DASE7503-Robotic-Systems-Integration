"""Append decoded QR observations to a JSONL file on the Raspberry Pi (SD card)."""

import json
import os
import time
from datetime import datetime, timezone

import rclpy
from rclpy.node import Node
from robot_interfaces.msg import QrObservation


class QrLogger(Node):
    def __init__(self):
        super().__init__('qr_logger')
        self.declare_parameter(
            'output_path',
            os.path.expanduser('~/.local/share/dase7503/qr_log/observations.jsonl'),
        )
        self.declare_parameter('dedup_seconds', 2.0)
        self.output_path = os.path.expanduser(self.get_parameter('output_path').value)
        self.dedup_seconds = float(self.get_parameter('dedup_seconds').value)
        os.makedirs(os.path.dirname(self.output_path), exist_ok=True)
        self.last_text = None
        self.last_time = 0.0
        self.count = 0
        self.create_subscription(QrObservation, '/perception/qr', self.on_observation, 10)
        self.get_logger().info(f'QR logger writing to {self.output_path}')

    def on_observation(self, msg):
        now = time.monotonic()
        if (msg.raw_text and msg.raw_text == self.last_text and
                now - self.last_time < self.dedup_seconds):
            return
        self.last_text = msg.raw_text
        self.last_time = now
        record = {
            'timestamp': datetime.now(timezone.utc).isoformat(),
            'stamp': {'sec': msg.header.stamp.sec, 'nanosec': msg.header.stamp.nanosec},
            'raw_text': msg.raw_text,
            'valid': bool(msg.valid),
            'kind': msg.kind,
            'rack': msg.rack,
            'team_token': msg.team_token,
            'simulated': bool(msg.simulated),
        }
        try:
            with open(self.output_path, 'a', encoding='utf-8') as stream:
                stream.write(json.dumps(record, ensure_ascii=False) + '\n')
                stream.flush()
                os.fsync(stream.fileno())
            self.count += 1
            if self.count % 10 == 1:
                self.get_logger().info(f'QR logged ({self.count}): {msg.raw_text!r}')
        except OSError as exc:
            self.get_logger().error(f'Failed to write QR log: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = QrLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
