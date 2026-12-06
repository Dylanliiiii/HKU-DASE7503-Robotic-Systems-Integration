"""ROS2 node: /cmd_vel -> ESP32 serial, relaying wheel STATE to the odometry node over UDP.

The odometry node (navigation/field_mapping/wheel_odometry.py) reads the UDP
telemetry and publishes /odom + TF. This node only drives and relays feedback,
so the two stay off the same serial port and never fight over it.
"""

import socket
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from .bridge import Board, find_port, valid_velocity


class ChassisBridge(Node):
    def __init__(self):
        super().__init__('chassis_bridge')
        self.declare_parameter('port', '')
        self.declare_parameter('cmd_vel_timeout', 0.30)
        self.declare_parameter('status_period', 0.02)
        self.declare_parameter('telemetry_host', '127.0.0.1')
        self.declare_parameter('telemetry_port', 17503)
        self.declare_parameter('enable_telemetry', True)

        port = self.get_parameter('port').value or find_port()
        self.get_logger().info(f"Opening chassis serial port: {port}")
        self.board = Board(port)

        self.timeout = float(self.get_parameter('cmd_vel_timeout').value)
        self.status_period = float(self.get_parameter('status_period').value)
        self.telemetry_host = self.get_parameter('telemetry_host').value
        self.telemetry_port = int(self.get_parameter('telemetry_port').value)
        self.enable_telemetry = bool(self.get_parameter('enable_telemetry').value)

        self.telemetry = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.telemetry.setblocking(False)

        self.last_cmd_time = None
        self.moving = False
        self.next_status = 0.0

        self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.create_timer(0.01, self.tick)

    def on_cmd_vel(self, msg):
        x = round(msg.linear.x * 1000.0)
        y = round(msg.linear.y * 1000.0)
        yaw = round(msg.angular.z * 1000.0)
        if not valid_velocity(x, y, yaw):
            self.get_logger().warn(
                f"cmd_vel out of range ({x},{y},{yaw}); sending STOP",
                throttle_duration_sec=2.0,
            )
            self.board.send("STOP")
            self.moving = False
            return
        self.last_cmd_time = time.monotonic()
        if x == 0 and y == 0 and yaw == 0:
            self.board.send("STOP")
            self.moving = False
        else:
            self.board.send(f"V {x} {y} {yaw}")
            self.moving = True

    def tick(self):
        now = time.monotonic()
        try:
            if now >= self.next_status:
                self.board.send("STATUS")
                self.next_status = now + self.status_period
            lines = self.board.lines(0)
        except OSError as exc:
            self.get_logger().error(
                f"Serial read/write failed: {exc}",
                throttle_duration_sec=5.0,
            )
            return
        for line in lines:
            self.handle_line(line)
        if self.moving and self.last_cmd_time is not None:
            if now - self.last_cmd_time > self.timeout:
                self.board.send("STOP")
                self.moving = False
                self.get_logger().warn("cmd_vel timeout; sent STOP")

    def handle_line(self, line):
        if self.enable_telemetry and line.startswith("STATE "):
            sample = f"{time.monotonic_ns()} {time.time_ns()} {line}".encode("ascii")
            try:
                self.telemetry.sendto(sample, (self.telemetry_host, self.telemetry_port))
            except OSError:
                pass
        if line.startswith("FAULT "):
            self.get_logger().error(f"Chassis fault: {line}")

    def destroy_node(self):
        if hasattr(self, 'board'):
            try:
                self.board.send("STOP")
                self.board.close()
            except Exception:
                pass
        if hasattr(self, 'telemetry'):
            try:
                self.telemetry.close()
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ChassisBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
