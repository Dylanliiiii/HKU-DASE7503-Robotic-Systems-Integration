from math import atan2, hypot, pi
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from turtlesim.msg import Pose
from turtlesim.srv import SetPen


LEFT = 0.5
SHARED = LEFT + 10.0 / 3.0
U_LEFT = LEFT + 20.0 / 3.0
RIGHT = LEFT + 10.0
LOW, MID, HIGH = 1.0, 5.5, 10.0

STROKES = (
    ((LEFT, LOW), (LEFT, HIGH)),
    ((SHARED, LOW), (SHARED, HIGH)),
    ((SHARED, MID), (U_LEFT, HIGH), (U_LEFT, LOW)),
    ((LEFT, MID), (SHARED, MID), (U_LEFT, LOW),
     (RIGHT, LOW), (RIGHT, HIGH)),
)


class LetterWriter(Node):
    def __init__(self):
        super().__init__("hku_writer")
        self.pose = None
        self.create_subscription(Pose, "/turtle1/pose", self.on_pose, 1)
        self.velocity = self.create_publisher(Twist, "/turtle1/cmd_vel", 1)
        self.pen = self.create_client(SetPen, "/turtle1/set_pen")

    def on_pose(self, pose):
        self.pose = pose

    def set_pen(self, down):
        req = SetPen.Request(r=255, g=255, b=255, width=3, off=int(not down))
        reply = self.pen.call_async(req)
        rclpy.spin_until_future_complete(self, reply, timeout_sec=5.0)
        if not reply.done():
            raise RuntimeError("No response from /turtle1/set_pen.")
        reply.result()

    def drive_to(self, x, y):
        deadline = monotonic() + 30.0
        while rclpy.ok() and monotonic() < deadline:
            self.pose = None
            rclpy.spin_once(self, timeout_sec=0.25)
            if self.pose is None:
                continue
            dx, dy = x - self.pose.x, y - self.pose.y
            distance = hypot(dx, dy)
            if distance <= 0.01:
                self.velocity.publish(Twist())
                return

            bearing = atan2(dy, dx)
            error = (bearing - self.pose.theta + pi) % (2 * pi) - pi
            cmd = Twist()
            cmd.angular.z = max(-4.0, min(4.0, 6.0 * error))
            # Turn in place before starting each straight segment.
            if abs(error) < 0.02:
                cmd.linear.x = min(3.0, 3.0 * distance)
            self.velocity.publish(cmd)
        raise RuntimeError(f"Could not reach ({x:.2f}, {y:.2f}).")

    def draw(self):
        if not self.pen.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("Start turtlesim_node before running HKU.py.")
        for stroke in STROKES:
            self.set_pen(False)
            self.drive_to(*stroke[0])
            self.set_pen(True)
            for point in stroke[1:]:
                self.drive_to(*point)
        self.get_logger().info("Finished drawing HKU.")


def main():
    rclpy.init()
    writer = LetterWriter()
    try:
        writer.draw()
    finally:
        if rclpy.ok():
            writer.velocity.publish(Twist())
        writer.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
