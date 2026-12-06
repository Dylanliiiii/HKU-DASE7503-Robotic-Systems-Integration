import rclpy
from rclpy.node import Node
from robot_interfaces.msg import QrObservation


class ObservationMonitor(Node):
    def __init__(self):
        super().__init__('observation_monitor')
        self.subscription = self.create_subscription(QrObservation, '/perception/qr', self.observe, 10)
        self.get_logger().info('Monitor only; no motion or actuator commands are produced')

    def observe(self, msg):
        self.get_logger().info(
            f'QR observed: simulated={msg.simulated} valid={msg.valid} '
            f'kind={msg.kind} raw={msg.raw_text!r}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = ObservationMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
