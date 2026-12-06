import time

import cv2

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from cv_bridge import CvBridge
from robot_interfaces.msg import QrObservation
from camera_scan.decoder import QrDecoder
from camera_scan.parser import parse_payload


class ImageScanner(Node):
    def __init__(self):
        super().__init__('image_scanner')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('simulated', False)
        self.declare_parameter('scan_hz', 5.0)
        scan_hz = float(self.get_parameter('scan_hz').value)
        if scan_hz <= 0:
            raise ValueError('scan_hz must be positive')
        self.period = 1.0 / scan_hz
        self.simulated = self.get_parameter('simulated').value
        self.bridge = CvBridge()
        self.decoder = QrDecoder()
        self.last_image = None
        self.last_scan = 0.0
        self.last_count = 0
        self.error = ''
        self.decode_ms = None
        self.output = self.create_publisher(QrObservation, '/perception/qr', 10)
        self.status = self.create_publisher(DiagnosticArray, '/perception/qr_status', 10)
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subscription = self.create_subscription(
            Image, self.get_parameter('image_topic').value, self.on_image, qos)
        self.timer = self.create_timer(1.0, self.publish_status)
        self.get_logger().info(f'Image QR scanner ready; backend={self.decoder.backend}; simulated={self.simulated}')

    def on_image(self, frame):
        now = time.monotonic()
        self.last_image = now
        if now - self.last_scan < self.period:
            return
        self.last_scan = now
        try:
            image = self.bridge.imgmsg_to_cv2(frame, desired_encoding='bgr8')
            decode_start = time.perf_counter()
            texts = self.decoder.decode(image)
            self.decode_ms = round((time.perf_counter() - decode_start) * 1000, 1)
        except Exception as error:
            self.decode_ms = None
            self.error = str(error)
            self.last_count = 0
            return
        self.error = ''
        self.last_count = len(texts)
        for text in texts:
            parsed = parse_payload(text)
            msg = QrObservation()
            msg.header = frame.header
            msg.raw_text, msg.valid, msg.kind = text, parsed.valid, parsed.kind
            msg.rack, msg.team_token = parsed.rack, parsed.team_token
            msg.simulated = self.simulated
            self.output.publish(msg)

    def publish_status(self):
        age = None if self.last_image is None else time.monotonic() - self.last_image
        status = DiagnosticStatus(name='camera_scan', hardware_id='camera')
        if age is None or age > 3.0:
            status.level, status.message = DiagnosticStatus.ERROR, 'camera_stale'
        elif self.error:
            status.level, status.message = DiagnosticStatus.ERROR, 'decode_error: ' + self.error
        else:
            status.level = DiagnosticStatus.OK
            status.message = 'qr_found' if self.last_count else 'no_qr'
        status.values = [KeyValue(key='image_age_seconds', value=str(age)),
                         KeyValue(key='simulated', value=str(self.simulated).lower()),
                         KeyValue(key='decoder', value=self.decoder.backend),
                         KeyValue(key='decode_pass', value=self.decoder.last_pass),
                         KeyValue(key='scaled_retry', value=str(self.decoder.fallback_attempted).lower()),
                         KeyValue(key='decode_ms', value=str(self.decode_ms))]
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = [status]
        self.status.publish(message)


def main(args=None):
    cv2.setNumThreads(2)
    rclpy.init(args=args)
    node = ImageScanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
