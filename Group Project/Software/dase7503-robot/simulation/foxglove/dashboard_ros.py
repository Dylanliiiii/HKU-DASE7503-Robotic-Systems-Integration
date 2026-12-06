#!/usr/bin/env python3
"""Publish concise status for the Foxglove layout and relay manual simulation input."""

import argparse
import json
import math
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Float64, String


STATUS = {
    'PRESTART_BEGIN': '准备出发',
    'PATH_PLANNED': '沿规划路线行驶',
    'SCAN_BEGIN': '停稳扫码',
    'DOCK_BEGIN': '低速进架',
    'LIFTED': '平台已举升',
    'TRANSPORT_BEGIN': '搬运货架',
    'DROPPED': '货架已落地',
    'MISSION_COMPLETE': '任务完成',
}


class Dashboard(Node):
    def __init__(self, mode):
        super().__init__('dase7503_dashboard')
        latest = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.phase = self.create_publisher(String, '/dashboard/phase', latest)
        self.qr = self.create_publisher(String, '/dashboard/simulated_qr', latest)
        self.camera = self.create_publisher(String, '/dashboard/camera_status', latest)
        self.lift = self.create_publisher(Float64, '/dashboard/lift_mm', latest)
        self.last_image = None
        self.last_camera_status = ''
        self.phase.publish(String(data='手动仿真' if mode == 'manual' else '等待导航启动'))
        self.qr.publish(String(data='等待仿真扫码事件'))
        self.create_subscription(String, '/mission/status', self.on_mission, latest)
        self.create_subscription(JointState, '/joint_states', self.on_joints, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_timer(0.25, self.update_camera_status)
        self.manual = mode == 'manual'
        self.last_command = None
        if self.manual:
            self.selected = self.create_publisher(Twist, '/dashboard/manual_selected', 10)
            self.lift_target = self.create_publisher(Float64, '/dashboard/sim_lift_target', 1)
            self.create_subscription(Bool, '/dashboard/manual_lift', self.on_lift_command, 1)
            for topic in ('translate', 'turn'):
                self.create_subscription(Twist, f'/dashboard/manual_{topic}', self.on_command, 1)
            self.create_timer(0.05, self.update_movement)

    def on_lift_command(self, message):
        # Use the same simulated positions as the automatic rack mission.
        self.lift_target.publish(Float64(data=0.090 if message.data else 0.0))

    def on_image(self, image):
        if image.width and image.height and image.data:
            self.last_image = monotonic()

    def update_camera_status(self):
        if self.last_image is None:
            status = '等待相机画面'
        elif monotonic() - self.last_image > 3.0:
            status = '相机画面已中断'
        else:
            status = '相机画面已接入'
        if status != self.last_camera_status:
            self.camera.publish(String(data=status))
            self.last_camera_status = status

    def on_joints(self, message):
        if 'lift_joint' in message.name:
            index = message.name.index('lift_joint')
            if index < len(message.position) and math.isfinite(message.position[index]):
                self.lift.publish(Float64(data=round(message.position[index] * 1000, 1)))

    def on_mission(self, message):
        try:
            event = json.loads(message.data)
        except json.JSONDecodeError:
            return
        state = event.get('state')
        if state in STATUS:
            rack = event.get('rack')
            label = STATUS[state]
            self.phase.publish(String(data=f'{label} · {rack} 架' if rack else label))
        if state == 'SIMULATED_QR_DECODED':
            self.qr.publish(String(data=f"仿真扫码 · {event['value']} · {event['simulation_seconds']:.1f} s"))

    def on_command(self, message):
        x, y, yaw = message.linear.x, message.linear.y, message.angular.z
        command = Twist()
        if all(math.isfinite(value) for value in (x, y, yaw)):
            scale = max(1.0, math.hypot(x, y) / 0.10)
            command.linear.x, command.linear.y = x / scale, y / scale
            command.angular.z = max(-0.30, min(0.30, yaw))
        self.last_command = monotonic(), command
        self.selected.publish(command)

    def update_movement(self):
        if self.last_command and monotonic() - self.last_command[0] <= 0.25:
            self.selected.publish(self.last_command[1])
        else:
            self.selected.publish(Twist())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('demo', 'manual'))
    args = parser.parse_args()
    rclpy.init(args=[])
    node = Dashboard(args.mode)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
