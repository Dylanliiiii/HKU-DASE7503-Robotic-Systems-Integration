"""Mirror the running Gazebo scene into Foxglove using ROS visualization markers."""

import argparse
from dataclasses import dataclass
import json
from math import sqrt
from pathlib import Path

from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.geometry_pb2 import Geometry
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node as GazeboNode
from nav_msgs.msg import OccupancyGrid, Path as NavigationPath
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray

from lift_linkage import LiftLinkage
from scene_geometry import MAP_FROM_WORLD, Pose


WORLD = '/world/game_field'
RACKS = ('rack_A', 'rack_B', 'rack_C', 'rack_D')
REQUIRED_MODELS = ('field', 'mycar', *RACKS)
ACTOR_HZ = 30


def xyz(vector):
    return vector.x, vector.y, vector.z


def gz_pose(message):
    q = message.orientation
    orientation = q.x, q.y, q.z, q.w
    norm = sqrt(sum(axis * axis for axis in orientation))
    return Pose(xyz(message.position), tuple(axis / norm for axis in orientation)) if norm else Pose(xyz(message.position))


def set_pose(marker, pose):
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = pose.xyz
    marker.pose.orientation.x, marker.pose.orientation.y, marker.pose.orientation.z, marker.pose.orientation.w = pose.q


def create_marker(frame, namespace, marker_id, marker_type, scale, rgba):
    item = Marker()
    item.header.frame_id = frame
    item.ns = namespace
    item.id = marker_id
    item.type = marker_type
    item.pose.orientation.w = 1.0
    item.scale.x, item.scale.y, item.scale.z = scale
    item.color.r, item.color.g, item.color.b, item.color.a = rgba
    return item


def visual_marker(namespace, visual):
    shape = visual.geometry
    diffuse = visual.material.diffuse
    color = (diffuse.r, diffuse.g, diffuse.b, diffuse.a) if visual.material.HasField('diffuse') else (0.72, 0.74, 0.78, 1.0)
    if shape.type == Geometry.BOX:
        return create_marker('map', namespace, visual.id, Marker.CUBE, xyz(shape.box.size), color)
    if shape.type == Geometry.CYLINDER:
        diameter = 2.0 * shape.cylinder.radius
        return create_marker('map', namespace, visual.id, Marker.CYLINDER, (diameter, diameter, shape.cylinder.length), color)
    if shape.type == Geometry.SPHERE:
        return create_marker('map', namespace, visual.id, Marker.SPHERE, (2.0 * shape.sphere.radius,) * 3, color)
    if shape.type == Geometry.MESH:
        scale = xyz(shape.mesh.scale) if shape.mesh.HasField('scale') else (1.0, 1.0, 1.0)
        item = create_marker('map', namespace, visual.id, Marker.MESH_RESOURCE, scale, color)
        item.mesh_resource = shape.mesh.filename
        return item
    raise ValueError(f'Unsupported visual geometry {shape.type} in {namespace}/{visual.name}')


@dataclass
class Part:
    model_id: int
    model_pose: Pose
    link_id: int
    link_pose: Pose
    visual_pose: Pose
    marker: Marker

    def car_pose(self, snapshot):
        link = snapshot.get(self.link_id, self.link_pose)
        return link.compose(self.visual_pose)

    def map_pose(self, snapshot):
        model = snapshot.get(self.model_id, self.model_pose)
        return MAP_FROM_WORLD.compose(model).compose(self.car_pose(snapshot))

    def update(self, snapshot):
        set_pose(self.marker, self.map_pose(snapshot))


class LiftVisuals:
    def __init__(self, assets):
        manifest = json.loads((assets / 'lift.json').read_text(encoding='utf-8'))
        self.linkage = LiftLinkage(**manifest['linkage'])
        self.replacements = set(manifest['replacements'])
        self.removed = set(manifest['removed'])
        self.base = None
        self.platform = None
        self.parts = []
        for marker_id, entry in enumerate(manifest['moving']):
            asset = assets / f"view_{entry['name']}.stl"
            if not asset.is_file():
                raise FileNotFoundError(asset)
            marker = create_marker('map', 'mycar/lift', marker_id, Marker.MESH_RESOURCE, (1., 1., 1.),
                                   entry['rgba'])
            marker.mesh_resource = asset.as_uri()
            motion = {k: entry[k] for k in ('origin', 'slide', 'rise', 'rotation')}
            self.parts.append((marker, motion))
        for name in self.replacements:
            asset = assets / f'view_{name}.stl'
            if not asset.is_file():
                raise FileNotFoundError(asset)

    def keep(self, part):
        marker = part.marker
        name = Path(marker.mesh_resource).stem
        if name in self.removed:
            return False
        if name in self.replacements:
            marker.mesh_resource = marker.mesh_resource.rsplit('/', 1)[0] + f'/view_{name}.stl'
        if name == 'chassis':
            self.base = part
        elif name == 'platform':
            self.platform = part
        return True

    def update(self, snapshot):
        base = self.base.map_pose(snapshot)
        local_z = self.platform.car_pose(snapshot).xyz[2] - self.base.car_pose(snapshot).xyz[2]
        motion = self.linkage.at(local_z)
        for marker, parameters in self.parts:
            set_pose(marker, base.compose(motion.pose(**parameters)))
        return [marker for marker, _ in self.parts]


class GazeboView(Node):
    def __init__(self, assets):
        super().__init__('dase7503_gazebo_view')
        latest = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.field_pub = self.create_publisher(MarkerArray, '/dashboard/field_3d', latest)
        self.actors_pub = self.create_publisher(MarkerArray, '/dashboard/actors_3d', latest)
        self.map_robot_pub = self.create_publisher(MarkerArray, '/dashboard/robot_2d', latest)
        self.map_pub = self.create_publisher(OccupancyGrid, '/dashboard/nav_map', latest)
        self.plan_pub = self.create_publisher(NavigationPath, '/dashboard/nav_path', latest)
        self.create_subscription(OccupancyGrid, '/map', self.receive_map, latest)
        self.create_subscription(NavigationPath, '/plan', self.receive_plan, 10)
        self.gazebo = GazeboNode()
        self.snapshot = {}
        self.last_snapshot = None
        self.parts = []
        self.lift = LiftVisuals(assets)
        self.pose_ids = set()
        self.field = None
        self.map = None
        self.plan = None
        self.map_robot = self.map_robot_markers()
        self.create_timer(1.0, self.publish_cached_views)
        self.discovery = self.create_timer(1.0, self.load_scene)

    def map_robot_markers(self):
        frame = 'base_footprint'
        base = create_marker(frame, '小车', 1, Marker.CUBE, (0.25, 0.187, 0.012), (0.08, 0.30, 0.52, 1.0))
        set_pose(base, Pose((0.015, 0.0, 0.015)))
        direction = create_marker(frame, '小车', 2, Marker.ARROW, (0.243, 0.051, 0.034), (0.12, 0.78, 0.92, 1.0))
        set_pose(direction, Pose((-0.089, 0.0, 0.035)))
        for item in (base, direction):
            item.frame_locked = True
        return MarkerArray(markers=[base, direction])

    def receive_map(self, message):
        self.map = message
        self.map_pub.publish(message)

    def receive_plan(self, message):
        self.plan = message
        self.plan_pub.publish(message)

    def publish_cached_views(self):
        # The Foxglove tabs unsubscribe when hidden. Re-send snapshots so a
        # new client/tab or an axis change can redraw even if Gazebo is idle.
        self.map_robot_pub.publish(self.map_robot)
        if self.map is not None:
            self.map_pub.publish(self.map)
        if self.plan is not None:
            self.plan_pub.publish(self.plan)
        if self.field is not None:
            self.field_pub.publish(self.field)
            self.publish_actors(repeat=True)

    def load_scene(self):
        ok, scene = self.gazebo.request(f'{WORLD}/scene/info', Empty(), Empty, Scene, 450)
        if not ok or not set(REQUIRED_MODELS).issubset(model.name for model in scene.model):
            return
        field = []
        for model in scene.model:
            if model.name not in REQUIRED_MODELS:
                continue
            model_pose = gz_pose(model.pose)
            for link in model.link:
                link_pose = gz_pose(link.pose)
                for visual in link.visual:
                    if not visual.HasField('geometry'):
                        continue
                    marker = visual_marker(model.name, visual)
                    part = Part(model.id, model_pose, link.id, link_pose, gz_pose(visual.pose), marker)
                    if model.name == 'mycar' and not self.lift.keep(part):
                        continue
                    if model.name == 'field':
                        part.update({})
                        field.append(marker)
                    else:
                        self.parts.append(part)
                        self.pose_ids.update((model.id, link.id))
            if model.name in RACKS:
                label = create_marker('map', model.name, 0, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 0.081), (0.91, 0.95, 1.0, 1.0))
                label.text = model.name[-1]
                self.parts.append(Part(model.id, model_pose, 0, Pose(), Pose((0.0, 0.0, 0.39)), label))

        if self.lift.base is None or self.lift.platform is None:
            raise RuntimeError('The CAD lift needs the Gazebo chassis and lift platform references')
        if not self.gazebo.subscribe(Pose_V, f'{WORLD}/dynamic_pose/info', self.receive_poses):
            raise RuntimeError('Could not subscribe to Gazebo dynamic poses')
        self.field = MarkerArray(markers=field)
        self.field_pub.publish(self.field)
        self.discovery.cancel()
        self.create_timer(1.0 / ACTOR_HZ, self.publish_actors)
        self.get_logger().info(f'Gazebo scene ready: {len(field)} field objects, {len(self.parts)} moving visuals and labels')

    def receive_poses(self, message):
        self.snapshot = {pose.id: gz_pose(pose) for pose in message.pose if pose.id in self.pose_ids}

    def publish_actors(self, repeat=False):
        snapshot = self.snapshot
        if not snapshot or (not repeat and snapshot == self.last_snapshot):
            return
        for part in self.parts:
            part.update(snapshot)
        self.actors_pub.publish(MarkerArray(markers=[part.marker for part in self.parts] + self.lift.update(snapshot)))
        self.last_snapshot = snapshot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('assets', type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = GazeboView(args.assets.resolve())
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
