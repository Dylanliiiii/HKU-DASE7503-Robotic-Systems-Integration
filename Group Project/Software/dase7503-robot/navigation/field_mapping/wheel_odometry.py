#!/usr/bin/env python3
"""Publish provisional mecanum wheel odometry from the v4 relay's local STATE stream."""

import math
import socket
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import TransformBroadcaster


MAX_GAP_NS = 250_000_000
# Half the sum of the 0.164 m wheelbase and 0.159 m track width.
TURN_ARM_M = 0.1615


def parse_sample(data):
    mono, wall, header, *parts = data.decode('ascii').split()
    if header != 'STATE':
        raise ValueError('Expected board STATE')
    fields = dict(part.split('=', 1) for part in parts)
    wheels_mm_s = tuple(map(int, fields['speed'].split(',')))
    if len(wheels_mm_s) != 4 or any(abs(v) > 1200 for v in wheels_mm_s):
        raise ValueError('Invalid board wheel speeds')
    # Physical hand-turn verification: M1 FL, M2 RL, M3 FR, M4 RR.
    fl, rl, fr, rr = (0.0 if abs(v) <= 2 else v / 1000 for v in wheels_mm_s)
    return (
        int(mono), int(wall), fields['active'] == '0' and not any((fl, rl, fr, rr)), fields['fault'] != '0',
        ((fl + rl + fr + rr) / 4, (-fl + rl + fr - rr) / 4,
         (-fl - rl + fr + rr) / (4 * TURN_ARM_M)),
    )


class WheelOdometry(Node):
    def __init__(self):
        super().__init__('dase7503_wheel_odometry')
        self.telemetry = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.telemetry.bind(('127.0.0.1', 17503))
        self.telemetry.setblocking(False)
        self.odom = self.create_publisher(Odometry, '/odom', 10)
        self.transforms = TransformBroadcaster(self)
        self.x = self.y = self.yaw = 0.0
        self.prev = None
        self.failed = False
        self.create_timer(.01, self.process)

    def fail(self, message):
        self.failed = True
        self.get_logger().error(message + ' Reposition the robot and begin a new mapping session.')

    def process(self):
        if self.failed:
            return
        for _ in range(32):
            try:
                packet = self.telemetry.recv(512)
            except BlockingIOError:
                break
            try:
                sample = parse_sample(packet)
            except (KeyError, ValueError):
                continue
            if self.accept(sample):
                self.publish(sample[1], sample[4])
            if self.failed:
                return
        if self.prev and time.monotonic_ns() - self.prev[0] > MAX_GAP_NS:
            self.fail('Wheel feedback stopped. Odometry publishing halted.')

    def accept(self, sample):
        mono, wall, idle, fault, velocity = sample
        if not 0 <= time.monotonic_ns() - mono <= MAX_GAP_NS:
            return False
        if self.prev is None:
            if not idle or fault or any(velocity):
                return False
            self.prev = sample
            self.get_logger().info('Wheel odometry origin set from stationary feedback.')
            return True
        if fault:
            self.fail('Chassis reported a wheel fault. Odometry publishing halted.')
            return False
        delta_ns = mono - self.prev[0]
        if delta_ns < 2_000_000:
            return False
        clock_delta = wall - self.prev[1]
        if delta_ns > MAX_GAP_NS or clock_delta <= 0 or abs(clock_delta - delta_ns) > 50_000_000:
            self.fail('Wheel sample gap or clock jump. Odometry publishing halted.')
            return False
        dt = delta_ns / 1e9
        vx, vy, omega = ((a + b) / 2 for a, b in zip(self.prev[4], velocity))
        heading = self.yaw + omega * dt / 2
        self.x += (vx * math.cos(heading) - vy * math.sin(heading)) * dt
        self.y += (vx * math.sin(heading) + vy * math.cos(heading)) * dt
        self.yaw = math.remainder(self.yaw + omega * dt, math.tau)
        self.prev = sample
        return True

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
        node.telemetry.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
