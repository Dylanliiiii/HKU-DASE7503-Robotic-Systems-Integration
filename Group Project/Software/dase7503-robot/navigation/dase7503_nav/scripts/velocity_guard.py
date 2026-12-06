#!/usr/bin/env python3
"""Physical-robot speed envelope; no firmware transport or motor commands here."""
import math
import time


def limit_command(vx, vy, wz, linear, angular, wheel_limit, radius, half_span):
    if not all(math.isfinite(v) for v in (vx, vy, wz)):
        return 0.0, 0.0, 0.0
    wheels = [(vx + sy * vy + sw * half_span * wz) / radius
              for sy, sw in [(-1, -1), (1, 1), (1, -1), (-1, 1)]]
    scale = min(1.0, linear / max(math.hypot(vx, vy), 1e-12),
                angular / max(abs(wz), 1e-12),
                wheel_limit / max(max(map(abs, wheels)), 1e-12))
    return vx * scale, vy * scale, wz * scale


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from geometry_msgs.msg import Twist

    class Guard(Node):
        def __init__(self):
            super().__init__('velocity_guard')
            defaults = dict(linear=0.30, angular=0.60, wheel_limit=11.26,
                            wheel_radius=0.0325, half_span=0.1615, timeout=0.3)
            for k, v in defaults.items():
                self.declare_parameter(k, v)
            self.values = {k: self.get_parameter(k).value for k in defaults}
            if not all(math.isfinite(v) and v > 0.0 for v in self.values.values()):
                raise ValueError('All guard limits and dimensions must be positive finite values')
            self.last = None
            self.pub = self.create_publisher(Twist, '/navigation/cmd_vel_limited', 10)
            self.create_subscription(Twist, '/navigation/cmd_vel_smoothed', self.command, 10)
            self.create_timer(0.05, self.watchdog)

        def command(self, msg):
            self.last = time.monotonic()
            p = self.values
            values = limit_command(msg.linear.x, msg.linear.y, msg.angular.z,
                                   p['linear'], p['angular'], p['wheel_limit'],
                                   p['wheel_radius'], p['half_span'])
            out = Twist()
            out.linear.x, out.linear.y, out.angular.z = values
            self.pub.publish(out)

        def watchdog(self):
            if self.last is None or time.monotonic() - self.last > self.values['timeout']:
                self.pub.publish(Twist())

    rclpy.init()
    node = Guard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
