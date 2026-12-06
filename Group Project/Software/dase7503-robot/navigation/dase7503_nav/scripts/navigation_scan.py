#!/usr/bin/env python3
"""Remove chassis returns and the four legs of the currently carried rack."""
import math
from decision.cargo_scan import hits_carried_leg


def hits_chassis(distance, angle, laser_x=.1209, laser_y=0., laser_yaw=0.):
    if not math.isfinite(distance) or distance < 0 or not math.isfinite(angle):
        return False
    angle += laser_yaw
    x = laser_x + distance * math.cos(angle)
    y = laser_y + distance * math.sin(angle)
    # Interior of the configured empty footprint, inset by 5 mm. Recorded scans
    # also contain side returns at |y|=0.089 m that the old SLAM mask missed.
    # Keep the perimeter band and every return outside the vehicle for collision checking.
    return -.110 <= x <= .135 and -.090 <= y <= .090


def main():
    import copy
    import json
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    class NavigationScan(Node):
        def __init__(self):
            super().__init__('navigation_scan')
            for name, default in [('laser_x', .1209), ('laser_y', 0.), ('laser_yaw', 0.)]:
                self.declare_parameter(name, default)
            self.declare_parameter('laser_frame', 'laser')
            self.geometry = [float(self.get_parameter(k).value) for k in ('laser_x', 'laser_y', 'laser_yaw')]
            if not all(math.isfinite(v) for v in self.geometry):
                raise ValueError('Laser geometry must be finite')
            self.frame = str(self.get_parameter('laser_frame').value)
            self.cargo = {}
            self.create_subscription(String, '/mission/cargo_state',
                lambda m: setattr(self, 'cargo', json.loads(m.data)),
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.output = self.create_publisher(LaserScan, '/scan_navigation', qos_profile_sensor_data)
            self.create_subscription(LaserScan, '/scan', self.receive, qos_profile_sensor_data)

        def receive(self, msg):
            if (msg.header.frame_id != self.frame or not math.isfinite(msg.angle_min)
                    or not math.isfinite(msg.angle_increment) or msg.angle_increment <= 0):
                return
            output = copy.deepcopy(msg)
            output.ranges = [float('nan') if (hits_chassis(r, msg.angle_min+i*msg.angle_increment, *self.geometry)
                             or hits_carried_leg(r, msg.angle_min+i*msg.angle_increment, self.cargo, *self.geometry))
                             else r for i, r in enumerate(msg.ranges)]
            # Filtering changes the returns, not their acquisition time.
            # Retain the raw stamp so AMCL/costmaps use the corresponding odom
            # transform instead of treating an earlier scan as captured now.
            self.output.publish(output)

    rclpy.init()
    node = NavigationScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
