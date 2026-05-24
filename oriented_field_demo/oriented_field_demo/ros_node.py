import math
from typing import Iterable, List, Sequence, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, Quaternion, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .config import (
    DIR_TO_THETA,
    NORTH,
    Config,
    Pose,
    create_default_config,
)
from .cost_field import build_anisotropic_cost_field
from .geometry import pose_to_footprint_polygon
from .map_builder import build_height_map
from .planner import PlanningResult, plan


def rgba(r: float, g: float, b: float, a: float) -> ColorRGBA:
    color = ColorRGBA()
    color.r = float(r)
    color.g = float(g)
    color.b = float(b)
    color.a = float(a)
    return color


def ros_point(x: float, y: float, z: float = 0.0) -> Point:
    point = Point()
    point.x = float(x)
    point.y = float(y)
    point.z = float(z)
    return point


def yaw_to_quaternion(yaw: float) -> Quaternion:
    quat = Quaternion()
    quat.z = math.sin(0.5 * yaw)
    quat.w = math.cos(0.5 * yaw)
    return quat


class OrientedFieldDemoNode(Node):
    def __init__(self) -> None:
        super().__init__("oriented_field_demo")
        self.declare_parameters(
            "",
            [
                ("start_x", 0.25),
                ("start_y", 1.0),
                ("start_dir", int(NORTH)),
                ("goal_x", -1.2),
                ("goal_y", 4.0),
                ("resolution", 0.10),
                ("update_rate", 20.0),
                ("real_time_factor", 1.0),
                ("loop", True),
                ("frame_id", "map"),
                ("base_frame_id", "base_link"),
            ],
        )
        start_pose = (
            float(self.get_parameter("start_x").value),
            float(self.get_parameter("start_y").value),
            DIR_TO_THETA[int(self.get_parameter("start_dir").value) % 4],
        )
        goal_point = (
            float(self.get_parameter("goal_x").value),
            float(self.get_parameter("goal_y").value),
        )
        resolution = float(self.get_parameter("resolution").value)
        self.config = create_default_config(start_pose, goal_point, resolution)
        self.config.visualization.update_rate = float(self.get_parameter("update_rate").value)
        self.config.visualization.real_time_factor = float(
            self.get_parameter("real_time_factor").value
        )
        self.config.visualization.loop = bool(self.get_parameter("loop").value)
        self.config.visualization.frame_id = str(self.get_parameter("frame_id").value)
        self.config.visualization.base_frame_id = str(self.get_parameter("base_frame_id").value)

        self.frame_id = self.config.visualization.frame_id
        self.base_frame_id = self.config.visualization.base_frame_id
        self.height_map, self.xs, self.ys = build_height_map(self.config)
        self.cost_field = build_anisotropic_cost_field(self.height_map, self.config)
        self.result = plan(
            self.height_map,
            self.xs,
            self.ys,
            self.config.start_pose,
            self.config.goal_point,
            self.config,
        )
        self.get_logger().info(
            "planning %s: poses=%d cost=%.3f expanded=%d reason=%s"
            % (
                "succeeded" if self.result.success else "failed",
                len(self.result.path),
                self.result.final_cost,
                self.result.expanded_states,
                self.result.reason or "ok",
            )
        )

        static_qos = QoSProfile(depth=1)
        static_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.height_pub = self.create_publisher(OccupancyGrid, "oriented_field_demo/height_map", static_qos)
        self.path_pub = self.create_publisher(Path, "oriented_field_demo/path", static_qos)
        self.current_pose_pub = self.create_publisher(PoseStamped, "oriented_field_demo/current_pose", 10)
        self.static_marker_pub = self.create_publisher(
            MarkerArray, "oriented_field_demo/static_markers", static_qos
        )
        self.dynamic_marker_pub = self.create_publisher(
            MarkerArray, "oriented_field_demo/dynamic_markers", 10
        )
        self.field_marker_pub = self.create_publisher(
            MarkerArray, "oriented_field_demo/oriented_field_markers", static_qos
        )
        self.tf_broadcaster = TransformBroadcaster(self)
        self.started_at = self.get_clock().now()
        self.last_map_publish_time = self.started_at
        self.publish_static_visualization()
        timer_period = 1.0 / max(self.config.visualization.update_rate, 1.0)
        self.timer = self.create_timer(timer_period, self.on_timer)

    def stamp_now(self):
        return self.get_clock().now().to_msg()

    def make_pose_stamped(self, pose: Pose) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.stamp_now()
        msg.pose.position = ros_point(pose[0], pose[1], 0.0)
        msg.pose.orientation = yaw_to_quaternion(pose[2])
        return msg

    def marker_base(self, marker_id: int, ns: str, marker_type: int) -> Marker:
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = self.stamp_now()
        marker.ns = ns
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

    def build_height_msg(self) -> OccupancyGrid:
        msg = OccupancyGrid()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.stamp_now()
        msg.info.resolution = float(self.config.map.resolution)
        msg.info.width = len(self.xs)
        msg.info.height = len(self.ys)
        msg.info.origin.position.x = float(self.xs[0]) - 0.5 * msg.info.resolution
        msg.info.origin.position.y = float(self.ys[0]) - 0.5 * msg.info.resolution
        msg.info.origin.orientation.w = 1.0
        max_h = max(float(np.nanmax(self.height_map)), 1.0e-9)
        msg.data = [int(max(0.0, min(100.0, h / max_h * 100.0))) for h in self.height_map.reshape(-1)]
        return msg

    def build_path_msg(self, poses: Sequence[Pose]) -> Path:
        msg = Path()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.stamp_now()
        msg.poses = [self.make_pose_stamped(pose) for pose in poses]
        for pose_msg in msg.poses:
            pose_msg.header.stamp = msg.header.stamp
        return msg

    def add_wall_cube(
        self,
        markers: List[Marker],
        marker_id: int,
        name: str,
        center: Tuple[float, float, float],
        scale: Tuple[float, float, float],
        color: ColorRGBA,
    ) -> None:
        marker = self.marker_base(marker_id, name, Marker.CUBE)
        marker.pose.position = ros_point(*center)
        marker.scale.x = float(scale[0])
        marker.scale.y = float(scale[1])
        marker.scale.z = float(scale[2])
        marker.color = color
        markers.append(marker)

    def build_static_markers(self) -> MarkerArray:
        markers: List[Marker] = []
        reset = self.marker_base(0, "static_reset", Marker.CUBE)
        reset.action = Marker.DELETEALL
        markers.append(reset)
        s = self.config.scene
        self.add_wall_cube(
            markers,
            1,
            "low_wall",
            (-0.5 * s.west_wall_width, 0.5 * s.inner_length_y, 0.5 * s.west_wall_height),
            (s.west_wall_width, s.inner_length_y, s.west_wall_height),
            rgba(0.0, 0.72, 0.95, 0.52),
        )
        self.add_wall_cube(
            markers,
            2,
            "high_walls",
            (
                s.inner_width_x + 0.5 * s.other_wall_width,
                0.5 * s.inner_length_y,
                0.5 * s.other_wall_height,
            ),
            (s.other_wall_width, s.inner_length_y, s.other_wall_height),
            rgba(0.88, 0.16, 0.12, 0.68),
        )
        wall_span_x = s.inner_width_x + s.other_wall_width + s.west_wall_width
        wall_center_x = 0.5 * (s.inner_width_x + s.other_wall_width - s.west_wall_width)
        self.add_wall_cube(
            markers,
            3,
            "high_walls",
            (wall_center_x, -0.5 * s.other_wall_width, 0.5 * s.other_wall_height),
            (wall_span_x, s.other_wall_width, s.other_wall_height),
            rgba(0.88, 0.16, 0.12, 0.68),
        )
        self.add_wall_cube(
            markers,
            4,
            "high_walls",
            (
                wall_center_x,
                s.inner_length_y + 0.5 * s.other_wall_width,
                0.5 * s.other_wall_height,
            ),
            (wall_span_x, s.other_wall_width, s.other_wall_height),
            rgba(0.88, 0.16, 0.12, 0.68),
        )

        start = self.marker_base(10, "start", Marker.ARROW)
        start.pose.position = ros_point(self.config.start_pose[0], self.config.start_pose[1], 0.15)
        start.pose.orientation = yaw_to_quaternion(self.config.start_pose[2])
        start.scale.x = 0.42
        start.scale.y = 0.08
        start.scale.z = 0.08
        start.color = rgba(0.05, 0.65, 1.0, 1.0)
        markers.append(start)

        goal = self.marker_base(11, "goal", Marker.SPHERE)
        goal.pose.position = ros_point(self.config.goal_point[0], self.config.goal_point[1], 0.16)
        goal.scale.x = 0.22
        goal.scale.y = 0.22
        goal.scale.z = 0.22
        goal.color = rgba(0.95, 0.15, 0.20, 1.0)
        markers.append(goal)

        if self.result.path:
            line = self.marker_base(12, "planned_path", Marker.LINE_STRIP)
            line.scale.x = 0.045
            line.points = [ros_point(pose[0], pose[1], 0.08) for pose in self.result.path]
            line.color = rgba(1.0, 0.85, 0.15, 1.0)
            markers.append(line)

        return MarkerArray(markers=markers)

    def color_for_cost(self, value: float, vmax: float) -> ColorRGBA:
        if value <= 1.0e-9:
            return rgba(0.04, 0.07, 0.10, 0.16)
        t = max(0.0, min(1.0, value / max(vmax, 1.0e-9)))
        return rgba(t, 0.20 + 0.55 * (1.0 - abs(t - 0.5) * 2.0), 1.0 - t, 0.82)

    def build_field_markers(self) -> MarkerArray:
        markers: List[Marker] = []
        reset = self.marker_base(0, "field_reset", Marker.CUBE)
        reset.action = Marker.DELETEALL
        markers.append(reset)
        layers = [
            ("height_cost", self.cost_field.height_cost_map),
            ("slope_cost", self.cost_field.slope_cost_map),
            ("terrain_risk", self.cost_field.terrain_risk_map),
            ("gradient_mag", self.cost_field.gradient_mag_map),
        ]
        finite_values = np.concatenate(
            [layer[np.isfinite(layer)].reshape(-1) for _, layer in layers]
        )
        vmax = float(np.max(finite_values)) if finite_values.size else 1.0
        width = float(self.xs[-1] - self.xs[0] + self.config.map.resolution)
        height = float(self.ys[-1] - self.ys[0] + self.config.map.resolution)
        origin_x = float(self.xs[-1]) + 1.2
        origin_y = float(self.ys[0])
        gap = self.config.visualization.field_tile_gap

        for idx, (name, layer) in enumerate(layers):
            col = idx % 2
            row = idx // 2
            tile_x = origin_x + col * (width + gap)
            tile_y = origin_y + row * (height + gap)
            cube_list = self.marker_base(100 + idx, "terrain_cost", Marker.CUBE_LIST)
            cube_list.scale.x = float(self.config.map.resolution)
            cube_list.scale.y = float(self.config.map.resolution)
            cube_list.scale.z = 0.035
            for i, y in enumerate(self.ys):
                for j, x in enumerate(self.xs):
                    value = float(layer[i, j])
                    if not math.isfinite(value) or value >= self.config.cost.inf:
                        continue
                    cube_list.points.append(
                        ros_point(tile_x + (float(x) - float(self.xs[0])), tile_y + (float(y) - float(self.ys[0])), 0.025)
                    )
                    cube_list.colors.append(self.color_for_cost(value, vmax))
            markers.append(cube_list)

            label = self.marker_base(200 + idx, "terrain_cost_labels", Marker.TEXT_VIEW_FACING)
            label.pose.position = ros_point(tile_x + 0.5 * width, tile_y + height + 0.35, 0.12)
            label.scale.z = 0.22
            label.color = rgba(1.0, 1.0, 1.0, 1.0)
            label.text = name
            markers.append(label)
        return MarkerArray(markers=markers)

    def footprint_points(self, pose: Pose) -> Iterable[Point]:
        for x, y in pose_to_footprint_polygon(pose, self.config) + [pose_to_footprint_polygon(pose, self.config)[0]]:
            yield ros_point(x, y, 0.11)

    def build_dynamic_markers(self, pose: Pose) -> MarkerArray:
        markers: List[Marker] = []
        reset = self.marker_base(0, "dynamic_reset", Marker.CUBE)
        reset.action = Marker.DELETEALL
        markers.append(reset)

        vehicle = self.marker_base(1, "vehicle", Marker.CUBE)
        vehicle.pose.position = ros_point(pose[0], pose[1], 0.10)
        vehicle.pose.orientation = yaw_to_quaternion(pose[2])
        vehicle.scale.x = float(self.config.vehicle.length)
        vehicle.scale.y = float(self.config.vehicle.width)
        vehicle.scale.z = 0.14
        vehicle.color = rgba(1.0, 0.48, 0.10, 0.94)
        markers.append(vehicle)

        footprint = self.marker_base(2, "vehicle_footprint", Marker.LINE_STRIP)
        footprint.scale.x = 0.035
        footprint.points = list(self.footprint_points(pose))
        footprint.color = rgba(1.0, 0.9, 0.2, 1.0)
        markers.append(footprint)
        return MarkerArray(markers=markers)

    def publish_tf(self, pose: Pose) -> None:
        msg = TransformStamped()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.stamp_now()
        msg.child_frame_id = self.base_frame_id
        msg.transform.translation.x = float(pose[0])
        msg.transform.translation.y = float(pose[1])
        msg.transform.translation.z = 0.0
        msg.transform.rotation = yaw_to_quaternion(pose[2])
        self.tf_broadcaster.sendTransform(msg)

    def publish_static_visualization(self) -> None:
        self.height_pub.publish(self.build_height_msg())
        self.path_pub.publish(self.build_path_msg(self.result.path))
        self.static_marker_pub.publish(self.build_static_markers())
        self.field_marker_pub.publish(self.build_field_markers())

    def sample_pose(self) -> Pose:
        if not self.result.path:
            return self.config.start_pose
        elapsed = (self.get_clock().now() - self.started_at).nanoseconds * 1.0e-9
        sim_time = elapsed * self.config.visualization.real_time_factor
        poses_per_sec = 4.0
        index = int(sim_time * poses_per_sec)
        if self.config.visualization.loop:
            index %= len(self.result.path)
        else:
            index = min(index, len(self.result.path) - 1)
        return self.result.path[index]

    def on_timer(self) -> None:
        now = self.get_clock().now()
        if (now - self.last_map_publish_time).nanoseconds * 1.0e-9 >= self.config.visualization.map_publish_period_sec:
            self.height_pub.publish(self.build_height_msg())
            self.last_map_publish_time = now
        pose = self.sample_pose()
        self.publish_tf(pose)
        self.current_pose_pub.publish(self.make_pose_stamped(pose))
        self.dynamic_marker_pub.publish(self.build_dynamic_markers(pose))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OrientedFieldDemoNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
