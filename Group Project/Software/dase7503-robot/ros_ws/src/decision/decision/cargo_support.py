"""Keep every standing rack solid for Nav2 transit; leave the AMCL map alone."""
import copy
import json
import math
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rcl_interfaces.msg import SetParametersResult
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from .cargo_scene import CargoScene, update_navigation_grid


class CargoSupport(Node):
    def __init__(self):
        super().__init__('cargo_support')
        self.declare_parameter('plan', '')
        self.declare_parameter('scene_state', '')
        self.layout = json.loads(Path(self.get_parameter('plan').value).read_text())['scene']
        self.state = CargoScene(self.layout).snapshot()
        self.original = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.maps = self.create_publisher(OccupancyGrid, '/navigation_map', qos)
        self.states = self.create_publisher(String, '/mission/cargo_state', qos)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.add_on_set_parameters_callback(self.change)
        self.publish()

    def on_map(self, message):
        self.original = message
        self.publish()

    def change(self, parameters):
        for parameter in parameters:
            if parameter.name == 'scene_state':
                self.state = json.loads(parameter.value)
                self.publish()
        return SetParametersResult(successful=True)

    def publish(self):
        self.states.publish(String(data=json.dumps(self.state)))
        if self.original is None:
            return
        message = copy.deepcopy(self.original)
        origin = message.info.origin
        q = origin.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        message.data = update_navigation_grid(message.data, message.info.width, message.info.height,
            message.info.resolution, [origin.position.x, origin.position.y, yaw], self.layout, self.state)
        message.header.stamp = self.get_clock().now().to_msg()
        self.maps.publish(message)
        self.get_logger().info(
            'TRANSIT_MAP revision=%s standing=%s attached=%s occupied_cells=%s policy=whole_rack'
            % (self.state['revision'], ','.join(sorted(self.state['standing'])),
               (self.state.get('attached') or {}).get('rack', ''),
               sum(value >= 100 for value in message.data)))


def main():
    rclpy.init()
    node = CargoSupport()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
