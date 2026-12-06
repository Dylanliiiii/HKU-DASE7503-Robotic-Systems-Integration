import rclpy
from rclpy.node import Node
from robot_interfaces.msg import QrObservation
from camera_scan.parser import parse_payload


class MockScanner(Node):
    def __init__(self):
        super().__init__('mock_scanner')
        self.declare_parameter('payload', 'START')
        self.publisher = self.create_publisher(QrObservation, '/perception/qr', 10)
        self.timer = self.create_timer(1.0, self.publish_observation)
        self.get_logger().info('SIMULATION: publishing synthetic QR observations; camera is not used')

    def publish_observation(self):
        raw = self.get_parameter('payload').value
        parsed = parse_payload(raw)
        msg = QrObservation()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'mock_camera'
        msg.raw_text = raw
        msg.valid = parsed.valid
        msg.kind = parsed.kind
        msg.rack = parsed.rack
        msg.team_token = parsed.team_token
        msg.simulated = True
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MockScanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
