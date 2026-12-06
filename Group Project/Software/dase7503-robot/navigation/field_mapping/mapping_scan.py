#!/usr/bin/env python3
"""Resample MS200 sweeps to a fixed angle grid for SLAM Toolbox."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


BEAMS = 450
ANGLE_STEP = math.tau / BEAMS
LASER_FORWARD_M = .1209


def hits_chassis(distance, angle):
    # Same conservative envelope as the front-lidar simulation at scan height.
    x = LASER_FORWARD_M + distance * math.cos(angle)
    y = distance * math.sin(angle)
    return -.101 <= x <= .141 and abs(y) <= .056


class MappingScan(Node):
    def __init__(self):
        super().__init__('dase7503_mapping_scan')
        self.output = self.create_publisher(LaserScan, '/scan_mapping', qos_profile_sensor_data)
        self.raw = self.create_subscription(LaserScan, '/scan', self.resample, qos_profile_sensor_data)

    def resample(self, raw):
        if (raw.header.frame_id != 'laser' or not math.isfinite(raw.angle_min)
                or not math.isfinite(raw.angle_increment) or raw.angle_increment <= 0):
            return
        ranges = [math.nan] * BEAMS
        for index, distance in enumerate(raw.ranges):
            if not math.isfinite(distance) or not raw.range_min <= distance <= raw.range_max:
                continue
            angle = raw.angle_min + index * raw.angle_increment
            if hits_chassis(distance, angle):
                continue
            bin_index = round(angle / ANGLE_STEP) % BEAMS
            previous = ranges[bin_index]
            if math.isnan(previous) or distance < previous:
                ranges[bin_index] = distance
        output = LaserScan()
        output.header = raw.header
        output.angle_min = 0.0
        output.angle_increment = ANGLE_STEP
        output.angle_max = (BEAMS - 1) * ANGLE_STEP
        output.range_min = raw.range_min
        output.range_max = raw.range_max
        output.scan_time = raw.scan_time
        output.time_increment = raw.scan_time / BEAMS
        output.ranges = ranges
        self.output.publish(output)


def main():
    rclpy.init()
    node = MappingScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
