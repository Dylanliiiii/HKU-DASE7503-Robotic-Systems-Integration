#!/usr/bin/env python3
"""Publish a rate-limited JPEG copy of the camera for Foxglove over Wi-Fi.

The raw 1280x720 RGB stream is ~20 MB/s, far beyond the Pi AP; Foxglove then
buffers and shows a slideshow. This keeps the raw topic for the QR scanner and
publishes sensor_msgs/CompressedImage at a few frames per second instead.
"""
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


class CameraJpeg(Node):
    def __init__(self):
        super().__init__('camera_jpeg')
        self.declare_parameter('input_topic', '/camera/image_raw')
        self.declare_parameter('output_topic', '/camera/foxglove_jpeg')
        self.declare_parameter('fps', 10.0)
        self.declare_parameter('quality', 40)
        self.declare_parameter('max_width', 640)
        self.input_topic = self.get_parameter('input_topic').value
        self.fps = max(0.5, float(self.get_parameter('fps').value))
        self.quality = max(20, min(95, int(self.get_parameter('quality').value)))
        self.max_width = int(self.get_parameter('max_width').value)
        self.bridge = CvBridge()
        self.last = 0.
        self.pub = self.create_publisher(
            CompressedImage, self.get_parameter('output_topic').value, 1)
        self.create_subscription(Image, self.input_topic, self.on_image,
                                 qos_profile_sensor_data)
        self.get_logger().info(
            f'JPEG bridge {self.input_topic} -> {self.get_parameter("output_topic").value} '
            f'at {self.fps:g} fps, quality {self.quality}, max width {self.max_width}')

    def on_image(self, message):
        now = time.monotonic()
        if now - self.last < 1. / self.fps:
            return
        self.last = now
        try:
            frame = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        except Exception as error:  # noqa: BLE001 - keep serving other frames
            self.get_logger().warn(f'image conversion failed: {error}')
            return
        height, width = frame.shape[:2]
        if self.max_width and width > self.max_width:
            scale = self.max_width / width
            frame = cv2.resize(frame, (self.max_width, int(height * scale)))
        ok, buffer = cv2.imencode('.jpg', frame,
                                  [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        output = CompressedImage()
        output.header = message.header
        output.format = 'jpeg'
        output.data = buffer.tobytes()
        self.pub.publish(output)


def main(args=None):
    rclpy.init(args=args)
    node = CameraJpeg()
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
