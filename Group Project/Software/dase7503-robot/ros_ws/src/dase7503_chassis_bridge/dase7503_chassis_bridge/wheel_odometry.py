#!/usr/bin/env python3
"""Publish provisional mecanum wheel odometry from local v4/v5 chassis bridge feedback."""

import math
import json
import time

from .odometry_state import OdometryState, from_record

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import TransformBroadcaster


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('dase7503_wheel_odometry')
        self.create_subscription(String, '/chassis/state', self.on_state, QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        self.transforms = TransformBroadcaster(self)
        self.x = self.y = self.yaw = 0.0
        self.declare_parameter('operator_control', False)
        self.operator_control = bool(self.get_parameter('operator_control').value)
        self.tracker = OdometryState(operator_control=self.operator_control)
        self.last_reason = ''
        self.create_subscription(DiagnosticArray,"/chassis/status",self.on_status,10)
        self.create_timer(.01, self.process)

    def on_status(self, msg):
        for status in msg.status:
            if status.name=='chassis_bridge':
                for value in status.values:
                    if value.key=='motion_enabled':
                        self.tracker.set_enabled(json.loads(value.value),time.monotonic_ns())

    def on_state(self, msg):
        if self.tracker.failed:
            return
        try:
            record = json.loads(msg.data)
            sample = from_record(record)
            if self.tracker.accept(sample,time.monotonic_ns()):
                self.x,self.y,self.yaw = self.tracker.x,self.tracker.y,self.tracker.yaw
                self.publish(sample.wall,sample.velocity)
        except (KeyError, ValueError, TypeError):
            if self.operator_control:
                self.tracker.reason = 'Invalid wheel feedback ignored; waiting for valid encoder totals.'
            else:
                self.tracker.fail('Invalid wheel feedback.')
        self.report()

    def process(self):
        self.tracker.check_gap(time.monotonic_ns())
        self.report()

    def report(self):
        if self.tracker.reason != self.last_reason:
            self.last_reason = self.tracker.reason
            if self.tracker.failed:self.get_logger().error(self.last_reason)
            else:self.get_logger().info(self.last_reason)

    def publish(self, wall, velocity):
        odom = Odometry()
        odom.header.stamp = Time(nanoseconds=wall).to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = velocity
        # Provisional planar wheel-only uncertainty. No covariance calibration yet.
        for i, variance in enumerate((.04, .09, 1e6, 1e6, 1e6, .16)):
            odom.pose.covariance[7*i] = variance
            odom.twist.covariance[7*i] = variance
        self.odom.publish(odom)
        tf = TransformStamped()
        tf.header = odom.header
        tf.child_frame_id = odom.child_frame_id
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation = odom.pose.pose.orientation
        self.transforms.sendTransform(tf)


def main():
    rclpy.init()
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
