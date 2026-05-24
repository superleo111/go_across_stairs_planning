import math
from typing import Dict, Iterable, List, Sequence, Tuple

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
from .planner import PlanningResult, SearchCostEvent, plan


INDEPENDENT_SEARCH_COST_LAYERS = [
    ("height_cost", "height_cost"),
    ("gradient_cost", "(w_slope+w_grad)*gradient_mag"),
    ("terrain_risk", "terrain_risk"),
]

DIRECTIONAL_SEARCH_COST_LAYERS = [
    ("total_cost", "total_cost"),
    ("alignment_cost", "w_align*strength*(1-alignment)"),
    ("turn_terrain_cost", "w_turn_terrain*max(risk)*angle_units"),
    ("low_wall_crossing_heading_cost", "low_wall_crossing_heading"),
]

DIRECTION_LABELS = ["E", "N", "W", "S"]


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
        self.search_cost_marker_pub = self.create_publisher(
            MarkerArray, "oriented_field_demo/search_cost_markers", 10
        )
        self.search_path_marker_pub = self.create_publisher(
            MarkerArray, "oriented_field_demo/search_path_markers", 10
        )
        self.search_cost_color_ranges = self.build_search_cost_color_ranges()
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

    def color_for_cost(self, value: float, vmax: float, vmin: float = 0.0) -> ColorRGBA:
        if not math.isfinite(value) or value >= self.config.cost.inf:
            return rgba(0.0, 0.0, 0.0, 0.0)
        span = max(vmax - vmin, 1.0e-9)
        t = max(0.0, min(1.0, (value - vmin) / span))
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

    def finite_display_values(self, values: Iterable[float]) -> np.ndarray:
        return np.array(
            [
                float(value)
                for value in values
                if math.isfinite(float(value)) and float(value) < self.config.cost.inf
            ],
            dtype=float,
        )

    def robust_cost_range(self, values: Iterable[float]) -> Tuple[float, float]:
        finite = self.finite_display_values(values)
        if finite.size == 0:
            return 0.0, 1.0
        vmin = float(np.percentile(finite, 2.0))
        vmax = float(np.percentile(finite, 98.0))
        if not math.isfinite(vmin) or not math.isfinite(vmax) or vmax <= vmin:
            vmin = float(np.min(finite))
            vmax = float(np.max(finite))
        if vmax <= vmin:
            if abs(vmin) <= 1.0e-9:
                return 0.0, 1.0
            return vmin, vmin + max(abs(vmin) * 0.05, 1.0e-6)
        return vmin, vmax

    def build_search_cost_color_ranges(self) -> Dict[str, Tuple[float, float]]:
        ranges: Dict[str, Tuple[float, float]] = {}
        events = self.result.search_events
        for field_name, _ in INDEPENDENT_SEARCH_COST_LAYERS:
            ranges[field_name] = self.robust_cost_range(
                getattr(event, field_name) for event in events
            )
        for field_name, _ in DIRECTIONAL_SEARCH_COST_LAYERS:
            ranges[field_name] = self.robust_cost_range(
                getattr(event, field_name) for event in events
            )
        return ranges

    def heading_bucket_for_event(self, event: SearchCostEvent) -> int:
        theta_bin = event.state[2] % self.config.planner.num_theta_bins
        theta = theta_bin * self.config.planner.theta_step
        return int(round(theta / (0.5 * math.pi))) % 4

    def sample_search_step(self) -> int:
        if not self.result.search_events:
            return 0
        max_step = max(event.step for event in self.result.search_events)
        elapsed = (self.get_clock().now() - self.started_at).nanoseconds * 1.0e-9
        sim_time = elapsed * self.config.visualization.real_time_factor
        step = int(sim_time * self.config.visualization.search_cost_steps_per_sec)
        if self.config.visualization.loop:
            return step % max(max_step + 1, 1)
        return min(step, max_step)

    def build_search_cost_arrays(
        self, search_step: int
    ) -> Tuple[Dict[str, np.ndarray], Dict[str, np.ndarray]]:
        h, w = self.height_map.shape
        independent = {
            field_name: np.full((h, w), np.nan, dtype=float)
            for field_name, _ in INDEPENDENT_SEARCH_COST_LAYERS
        }
        directional = {
            field_name: np.full((4, h, w), np.nan, dtype=float)
            for field_name, _ in DIRECTIONAL_SEARCH_COST_LAYERS
        }
        independent_best_total = np.full((h, w), self.config.cost.inf, dtype=float)
        directional_best_total = np.full((4, h, w), self.config.cost.inf, dtype=float)

        for event in self.result.search_events:
            if event.step > search_step:
                break
            i, j, _ = event.state
            if event.total_cost < independent_best_total[i, j]:
                independent_best_total[i, j] = event.total_cost
                for field_name, _ in INDEPENDENT_SEARCH_COST_LAYERS:
                    independent[field_name][i, j] = getattr(event, field_name)

            bucket = self.heading_bucket_for_event(event)
            if event.total_cost < directional_best_total[bucket, i, j]:
                directional_best_total[bucket, i, j] = event.total_cost
                for field_name, _ in DIRECTIONAL_SEARCH_COST_LAYERS:
                    directional[field_name][bucket, i, j] = getattr(event, field_name)

        return independent, directional

    def revealed_final_path(self, search_step: int) -> List[Pose]:
        if not self.result.path:
            return [self.config.start_pose]
        if not self.result.final_path_reveal_steps:
            return self.result.path
        count = 0
        for reveal_step in self.result.final_path_reveal_steps:
            if reveal_step <= search_step:
                count += 1
            else:
                break
        return self.result.path[: max(1, count)]

    def add_text_marker(
        self,
        markers: List[Marker],
        marker_id: int,
        ns: str,
        text: str,
        position: Tuple[float, float, float],
        size: float = 0.16,
    ) -> int:
        label = self.marker_base(marker_id, ns, Marker.TEXT_VIEW_FACING)
        label.pose.position = ros_point(*position)
        label.scale.z = float(size)
        label.color = rgba(1.0, 1.0, 1.0, 1.0)
        label.text = text
        markers.append(label)
        return marker_id + 1

    def add_search_cost_tile(
        self,
        markers: List[Marker],
        marker_id: int,
        name: str,
        values: np.ndarray,
        tile_x: float,
        tile_y: float,
        tile_width: float,
        tile_height: float,
        scale: float,
        color_range: Tuple[float, float],
    ) -> int:
        vmin, vmax = color_range
        cube_list = self.marker_base(marker_id, "search_cost_tiles", Marker.CUBE_LIST)
        marker_id += 1
        cube_list.scale.x = float(self.config.map.resolution * scale)
        cube_list.scale.y = float(self.config.map.resolution * scale)
        cube_list.scale.z = 0.025
        for i, y in enumerate(self.ys):
            for j, x in enumerate(self.xs):
                value = float(values[i, j])
                if not math.isfinite(value) or value >= self.config.cost.inf:
                    continue
                px = tile_x + (float(x) - float(self.xs[0])) * scale
                py = tile_y + (float(y) - float(self.ys[0])) * scale
                cube_list.points.append(ros_point(px, py, 0.03))
                cube_list.colors.append(self.color_for_cost(value, vmax, vmin))
        markers.append(cube_list)

        marker_id = self.add_text_marker(
            markers,
            marker_id,
            "search_cost_labels",
            name,
            (tile_x + 0.5 * tile_width, tile_y + tile_height + 0.18, 0.10),
        )

        legend = self.marker_base(marker_id, "search_cost_legends", Marker.CUBE_LIST)
        marker_id += 1
        legend.scale.x = 0.10
        legend.scale.y = max(tile_height / 12.0, 0.06)
        legend.scale.z = 0.025
        legend_x = tile_x + tile_width + 0.18
        for k in range(12):
            alpha = k / 11.0
            value = vmin + (vmax - vmin) * alpha
            legend.points.append(ros_point(legend_x, tile_y + tile_height * alpha, 0.04))
            legend.colors.append(self.color_for_cost(value, vmax, vmin))
        markers.append(legend)

        marker_id = self.add_text_marker(
            markers,
            marker_id,
            "search_cost_legend_values",
            f"{vmax:.3g}",
            (legend_x + 0.30, tile_y + tile_height, 0.10),
            0.12,
        )
        marker_id = self.add_text_marker(
            markers,
            marker_id,
            "search_cost_legend_values",
            f"{vmin:.3g}",
            (legend_x + 0.30, tile_y, 0.10),
            0.12,
        )
        return marker_id

    def build_search_cost_markers(self, search_step: int) -> MarkerArray:
        markers: List[Marker] = []
        reset = self.marker_base(0, "search_cost_reset", Marker.CUBE)
        reset.action = Marker.DELETEALL
        markers.append(reset)

        independent, directional = self.build_search_cost_arrays(search_step)
        scale = self.config.visualization.search_cost_tile_scale
        gap = self.config.visualization.search_cost_tile_gap
        width = float(self.xs[-1] - self.xs[0] + self.config.map.resolution) * scale
        height = float(self.ys[-1] - self.ys[0] + self.config.map.resolution) * scale
        origin_x = float(self.xs[-1]) + self.config.visualization.search_cost_origin_margin
        origin_y = float(self.ys[0])
        marker_id = 1

        title = f"search step {search_step}"
        marker_id = self.add_text_marker(
            markers,
            marker_id,
            "search_cost_title",
            title,
            (origin_x + 1.5 * (width + gap), origin_y + 5.0 * (height + gap), 0.18),
            0.22,
        )

        for col, (field_name, label) in enumerate(INDEPENDENT_SEARCH_COST_LAYERS):
            tile_x = origin_x + col * (width + gap)
            tile_y = origin_y + 4.0 * (height + gap)
            marker_id = self.add_search_cost_tile(
                markers,
                marker_id,
                label,
                independent[field_name],
                tile_x,
                tile_y,
                width,
                height,
                scale,
                self.search_cost_color_ranges[field_name],
            )

        for row, (field_name, label) in enumerate(DIRECTIONAL_SEARCH_COST_LAYERS):
            tile_y = origin_y + (3 - row) * (height + gap)
            for col, direction_label in enumerate(DIRECTION_LABELS):
                tile_x = origin_x + col * (width + gap)
                marker_id = self.add_search_cost_tile(
                    markers,
                    marker_id,
                    f"{label} {direction_label}",
                    directional[field_name][col],
                    tile_x,
                    tile_y,
                    width,
                    height,
                    scale,
                    self.search_cost_color_ranges[field_name],
                )

        return MarkerArray(markers=markers)

    def add_search_path_line(
        self,
        markers: List[Marker],
        marker_id: int,
        current_path: Sequence[Pose],
        tile_x: float,
        tile_y: float,
        scale: float,
    ) -> int:
        if len(current_path) < 2:
            return marker_id
        line = self.marker_base(marker_id, "search_path", Marker.LINE_STRIP)
        line.scale.x = max(0.018, 0.045 * scale)
        line.color = rgba(1.0, 0.92, 0.18, 1.0)
        line.points = [
            ros_point(
                tile_x + (pose[0] - float(self.xs[0])) * scale,
                tile_y + (pose[1] - float(self.ys[0])) * scale,
                0.12,
            )
            for pose in current_path
        ]
        markers.append(line)
        return marker_id + 1

    def build_search_path_markers(self, search_step: int) -> MarkerArray:
        markers: List[Marker] = []
        reset = self.marker_base(0, "search_path_reset", Marker.LINE_STRIP)
        reset.action = Marker.DELETEALL
        markers.append(reset)

        current_path = self.revealed_final_path(search_step)
        scale = self.config.visualization.search_cost_tile_scale
        gap = self.config.visualization.search_cost_tile_gap
        width = float(self.xs[-1] - self.xs[0] + self.config.map.resolution) * scale
        height = float(self.ys[-1] - self.ys[0] + self.config.map.resolution) * scale
        origin_x = float(self.xs[-1]) + self.config.visualization.search_cost_origin_margin
        origin_y = float(self.ys[0])
        marker_id = 1

        for col in range(len(INDEPENDENT_SEARCH_COST_LAYERS)):
            tile_x = origin_x + col * (width + gap)
            tile_y = origin_y + 4.0 * (height + gap)
            marker_id = self.add_search_path_line(
                markers, marker_id, current_path, tile_x, tile_y, scale
            )

        for row in range(len(DIRECTIONAL_SEARCH_COST_LAYERS)):
            tile_y = origin_y + (3 - row) * (height + gap)
            for col in range(len(DIRECTION_LABELS)):
                tile_x = origin_x + col * (width + gap)
                marker_id = self.add_search_path_line(
                    markers, marker_id, current_path, tile_x, tile_y, scale
                )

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
        search_step = self.sample_search_step()
        self.publish_tf(pose)
        self.current_pose_pub.publish(self.make_pose_stamped(pose))
        self.dynamic_marker_pub.publish(self.build_dynamic_markers(pose))
        self.search_cost_marker_pub.publish(self.build_search_cost_markers(search_step))
        self.search_path_marker_pub.publish(self.build_search_path_markers(search_step))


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
