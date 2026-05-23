import math
from typing import Iterable, List, Sequence, Tuple

import rclpy
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient
from geometry_msgs.msg import Point, PoseStamped, Quaternion, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from .planner_bridge import (
    PlanBundle,
    Pose,
    assemble_nav2_low_wall_plan,
    build_crossing_poses,
    build_scene_bundle,
    path_msg_to_poses,
    sample_timed_segments,
)


def yaw_to_quaternion(yaw: float) -> Quaternion:
    quat = Quaternion()
    quat.z = math.sin(0.5 * yaw)
    quat.w = math.cos(0.5 * yaw)
    return quat


def rgba(r: float, g: float, b: float, a: float = 1.0) -> ColorRGBA:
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


class LowWallSmacVisualizer(Node):
    def __init__(self) -> None:
        super().__init__("low_wall_smac_visualizer")

        self.declare_parameter("start_x", 0.25)
        self.declare_parameter("start_y", 1.0)
        self.declare_parameter("start_yaw", math.pi / 2.0)
        self.declare_parameter("goal_x", -1.2)
        self.declare_parameter("goal_y", 4.0)
        self.declare_parameter("resolution", 0.10)
        self.declare_parameter("max_linear_speed", 0.5)
        self.declare_parameter("max_angular_speed_deg", 30.0)
        self.declare_parameter("update_rate", 20.0)
        self.declare_parameter("real_time_factor", 1.0)
        self.declare_parameter("loop", True)
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("base_frame_id", "base_link")
        self.declare_parameter("planner_action_name", "compute_path_to_pose")
        self.declare_parameter("planner_id", "GridBased")
        self.declare_parameter("planner_server_timeout_sec", 30.0)
        self.declare_parameter("candidate_plan_timeout_sec", 10.0)
        self.declare_parameter("candidate_limit", 8)
        self.declare_parameter("map_publish_period_sec", 1.0)

        self.frame_id = self.get_parameter("frame_id").value
        self.base_frame_id = self.get_parameter("base_frame_id").value
        start_pose = (
            float(self.get_parameter("start_x").value),
            float(self.get_parameter("start_y").value),
            float(self.get_parameter("start_yaw").value),
        )
        goal_point = (
            float(self.get_parameter("goal_x").value),
            float(self.get_parameter("goal_y").value),
        )
        resolution = float(self.get_parameter("resolution").value)
        self.max_linear_speed = float(self.get_parameter("max_linear_speed").value)
        max_angular_speed = math.radians(float(self.get_parameter("max_angular_speed_deg").value))
        self.real_time_factor = float(self.get_parameter("real_time_factor").value)
        self.loop = bool(self.get_parameter("loop").value)
        self.planner_id = str(self.get_parameter("planner_id").value)
        self.planner_action_name = str(self.get_parameter("planner_action_name").value)
        self.candidate_plan_timeout_sec = float(
            self.get_parameter("candidate_plan_timeout_sec").value
        )
        self.candidate_limit = int(self.get_parameter("candidate_limit").value)
        self.map_publish_period_sec = max(
            0.1, float(self.get_parameter("map_publish_period_sec").value)
        )

        static_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_pub = self.create_publisher(OccupancyGrid, "map", static_qos)
        self.path_pub = self.create_publisher(Path, "low_wall_nav2/global_path", static_qos)
        self.static_marker_pub = self.create_publisher(
            MarkerArray, "low_wall_nav2/static_markers", static_qos
        )
        self.dynamic_marker_pub = self.create_publisher(
            MarkerArray, "low_wall_nav2/dynamic_markers", 10
        )
        self.trail_pub = self.create_publisher(Path, "low_wall_nav2/trail", 10)
        self.pose_pub = self.create_publisher(PoseStamped, "low_wall_nav2/current_pose", 10)
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.planner_client = ActionClient(
            self,
            ComputePathToPose,
            self.planner_action_name,
        )

        self.trail: List[Pose] = []
        self.started_at = self.get_clock().now()

        self.scene = build_scene_bundle(start_pose, goal_point, resolution)
        self.bootstrap_pose = start_pose
        self.bootstrap_timer = self.create_timer(0.2, self.publish_bootstrap_state)
        self.map_pub.publish(self.build_map_msg(self.scene))
        self.publish_tf(start_pose)
        self.plan = self.build_plan_with_nav2(max_angular_speed)
        self.bootstrap_timer.cancel()
        self.publish_static_scene()
        self.static_publish_timer = self.create_timer(
            self.map_publish_period_sec, self.publish_static_scene
        )

        update_rate = max(1.0, float(self.get_parameter("update_rate").value))
        self.timer = self.create_timer(1.0 / update_rate, self.on_timer)

        self.get_logger().info(
            "Loaded %s plan: %d poses, %.2f s, max v=%.2f m/s, max omega=%.1f deg/s, %s"
            % (
                self.plan.planner_name,
                len(self.plan.full_path),
                self.plan.duration,
                self.max_linear_speed,
                math.degrees(max_angular_speed),
                self.plan.status_text,
            )
        )

    def stamp_now(self):
        return self.get_clock().now().to_msg()

    def make_pose_stamped(self, pose: Pose) -> PoseStamped:
        msg = PoseStamped()
        msg.header.stamp = self.stamp_now()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = float(pose[0])
        msg.pose.position.y = float(pose[1])
        msg.pose.position.z = 0.0
        msg.pose.orientation = yaw_to_quaternion(pose[2])
        return msg

    def publish_static_scene(self) -> None:
        self.publish_map()
        self.path_pub.publish(self.build_path_msg(self.plan.full_path))
        self.static_marker_pub.publish(self.build_static_markers(self.plan))

    def publish_map(self) -> None:
        self.map_pub.publish(self.build_map_msg(self.plan))

    def publish_bootstrap_state(self) -> None:
        self.map_pub.publish(self.build_map_msg(self.scene))
        self.publish_tf(self.bootstrap_pose)

    def build_plan_with_nav2(self, max_angular_speed: float) -> PlanBundle:
        server_timeout = float(self.get_parameter("planner_server_timeout_sec").value)
        self.get_logger().info(
            f"Waiting for Nav2 planner action server '{self.planner_action_name}'..."
        )
        if not self.planner_client.wait_for_server(timeout_sec=server_timeout):
            raise RuntimeError(
                "Nav2 planner action server is not available. "
                "Launch planner_server with the configured Smac global planner."
            )

        if not self.scene.valid_candidates:
            dx = self.scene.goal_point[0] - self.scene.start_pose[0]
            dy = self.scene.goal_point[1] - self.scene.start_pose[1]
            goal_yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-6 else self.scene.start_pose[2]
            goal_pose = (self.scene.goal_point[0], self.scene.goal_point[1], goal_yaw)
            path = self.compute_nav2_path(self.scene.start_pose, goal_pose)
            status = "Nav2 Foxy smac_planner/SmacPlanner normal navigation, no low-wall crossing required"
            return assemble_nav2_low_wall_plan(
                self.scene,
                None,
                path,
                [],
                [],
                self.max_linear_speed,
                max_angular_speed,
                status,
            )

        candidates = sorted(
            self.scene.valid_candidates,
            key=lambda candidate: math.hypot(
                candidate.P_exit_out[0] - self.scene.goal_point[0],
                candidate.P_exit_out[1] - self.scene.goal_point[1],
            ),
        )
        if self.candidate_limit > 0:
            candidates = candidates[: self.candidate_limit]

        best_candidate = None
        best_align_path: List[Pose] = []
        best_score = float("inf")

        self.get_logger().info(
            f"Planning to {len(candidates)} low-wall candidates with Nav2 {self.planner_id}..."
        )
        for candidate in candidates:
            self.get_logger().info(
                f"Requesting Nav2 path to candidate {candidate.id} at y={candidate.y_cross:.2f}"
            )
            try:
                align_path = self.compute_nav2_path(self.scene.start_pose, candidate.P_align_in)
            except RuntimeError as exc:
                candidate.status = "INVALID"
                candidate.reason_if_invalid = str(exc)
                self.get_logger().warn(
                    f"Candidate {candidate.id} y={candidate.y_cross:.2f} rejected: {exc}"
                )
                continue

            align_cost = self.path_length(align_path)
            post_cross_distance = math.hypot(
                candidate.P_exit_out[0] - self.scene.goal_point[0],
                candidate.P_exit_out[1] - self.scene.goal_point[1],
            )
            score = align_cost + self.scene.config.planner.goal_distance_weight * post_cross_distance
            candidate.alignment_path = align_path
            candidate.alignment_cost = align_cost
            candidate.total_cost = score
            candidate.status = "VALID"
            if score < best_score:
                best_score = score
                best_candidate = candidate
                best_align_path = align_path

        if best_candidate is None:
            raise RuntimeError("Nav2 Smac planner could not plan to any crossing candidate")

        crossing_path = build_crossing_poses(best_candidate, self.scene)
        dx = self.scene.goal_point[0] - best_candidate.P_exit_out[0]
        dy = self.scene.goal_point[1] - best_candidate.P_exit_out[1]
        goal_yaw = math.atan2(dy, dx) if math.hypot(dx, dy) > 1e-6 else best_candidate.P_exit_out[2]
        post_cross_goal = (self.scene.goal_point[0], self.scene.goal_point[1], goal_yaw)
        post_cross_path = self.compute_nav2_path(best_candidate.P_exit_out, post_cross_goal)

        status = (
            f"Nav2 Foxy Smac selected y={best_candidate.y_cross:.2f} m, "
            f"alignment length={best_candidate.alignment_cost:.2f} m, "
            f"selection score={best_candidate.total_cost:.2f}"
        )
        return assemble_nav2_low_wall_plan(
            self.scene,
            best_candidate,
            best_align_path,
            crossing_path,
            post_cross_path,
            self.max_linear_speed,
            max_angular_speed,
            status,
        )

    def compute_nav2_path(self, start: Pose, goal: Pose) -> List[Pose]:
        goal_msg = ComputePathToPose.Goal()
        self.bootstrap_pose = start
        self.publish_tf(start)

        start_msg = self.make_pose_stamped(start)
        goal_pose_msg = self.make_pose_stamped(goal)
        if hasattr(goal_msg, "start"):
            goal_msg.start = start_msg
            if hasattr(goal_msg, "use_start"):
                goal_msg.use_start = True
        elif hasattr(goal_msg, "use_start"):
            goal_msg.use_start = False

        if hasattr(goal_msg, "goal"):
            goal_msg.goal = goal_pose_msg
        elif hasattr(goal_msg, "pose"):
            goal_msg.pose = goal_pose_msg
        else:
            fields = self.describe_action_fields(goal_msg)
            raise RuntimeError(
                "ComputePathToPose goal has no supported goal pose field "
                f"('goal' or 'pose'); available fields: {fields}"
            )

        goal_msg.planner_id = self.planner_id

        send_future = self.planner_client.send_goal_async(goal_msg)
        rclpy.spin_until_future_complete(
            self, send_future, timeout_sec=self.candidate_plan_timeout_sec
        )
        if not send_future.done():
            raise RuntimeError("timed out while sending ComputePathToPose goal")

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("ComputePathToPose goal was rejected")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=self.candidate_plan_timeout_sec
        )
        if not result_future.done():
            raise RuntimeError("timed out waiting for ComputePathToPose result")

        wrapped_result = result_future.result()
        if wrapped_result is None:
            raise RuntimeError("ComputePathToPose returned no result")

        path = path_msg_to_poses(wrapped_result.result.path)
        if len(path) < 2:
            raise RuntimeError("ComputePathToPose returned an empty path")
        path[0] = start
        path[-1] = goal
        return path

    @staticmethod
    def describe_action_fields(msg) -> str:
        if hasattr(msg, "get_fields_and_field_types"):
            return ", ".join(msg.get_fields_and_field_types().keys())
        if hasattr(msg, "__slots__"):
            return ", ".join(slot.lstrip("_") for slot in msg.__slots__)
        return "unknown"

    @staticmethod
    def path_length(poses: Sequence[Pose]) -> float:
        total = 0.0
        for idx in range(len(poses) - 1):
            total += math.hypot(
                poses[idx + 1][0] - poses[idx][0],
                poses[idx + 1][1] - poses[idx][1],
            )
        return total

    def build_map_msg(self, plan: PlanBundle) -> OccupancyGrid:
        msg = OccupancyGrid()
        msg.header.stamp = self.stamp_now()
        msg.header.frame_id = self.frame_id
        msg.info.resolution = float(plan.config.map.resolution)
        msg.info.width = len(plan.xs)
        msg.info.height = len(plan.ys)
        msg.info.origin.position.x = float(plan.xs[0]) - 0.5 * msg.info.resolution
        msg.info.origin.position.y = float(plan.ys[0]) - 0.5 * msg.info.resolution
        msg.info.origin.orientation.w = 1.0

        data: List[int] = []
        for height in plan.height_map.reshape(-1):
            if height > 0.20:
                data.append(100)
            elif height > 0.05:
                data.append(100)
            else:
                data.append(0)
        msg.data = data
        return msg

    def build_path_msg(self, poses: Sequence[Pose]) -> Path:
        msg = Path()
        msg.header.stamp = self.stamp_now()
        msg.header.frame_id = self.frame_id
        msg.poses = [self.make_pose_stamped(pose) for pose in poses]
        for pose_msg in msg.poses:
            pose_msg.header.stamp = msg.header.stamp
        return msg

    def marker_base(self, marker_id: int, ns: str, marker_type: int) -> Marker:
        marker = Marker()
        marker.header.stamp = self.stamp_now()
        marker.header.frame_id = self.frame_id
        marker.ns = ns
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        return marker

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

    def build_static_markers(self, plan: PlanBundle) -> MarkerArray:
        markers: List[Marker] = []
        delete_all = self.marker_base(0, "static_reset", Marker.CUBE)
        delete_all.action = Marker.DELETEALL
        markers.append(delete_all)

        cfg = plan.config
        s = cfg.scene
        low_color = rgba(0.0, 0.72, 0.95, 0.52)
        high_color = rgba(0.88, 0.16, 0.12, 0.68)
        self.add_wall_cube(
            markers,
            1,
            "low_wall",
            (-s.wall_width / 2.0, s.inner_length_y / 2.0, s.west_wall_height / 2.0),
            (s.wall_width, s.inner_length_y, s.west_wall_height),
            low_color,
        )
        self.add_wall_cube(
            markers,
            2,
            "high_walls",
            (
                s.inner_width_x + s.wall_width / 2.0,
                s.inner_length_y / 2.0,
                s.other_wall_height / 2.0,
            ),
            (s.wall_width, s.inner_length_y, s.other_wall_height),
            high_color,
        )
        self.add_wall_cube(
            markers,
            3,
            "high_walls",
            (
                (s.inner_width_x + s.wall_width - s.wall_width) / 2.0,
                -s.wall_width / 2.0,
                s.other_wall_height / 2.0,
            ),
            (s.inner_width_x + 2.0 * s.wall_width, s.wall_width, s.other_wall_height),
            high_color,
        )
        self.add_wall_cube(
            markers,
            4,
            "high_walls",
            (
                (s.inner_width_x + s.wall_width - s.wall_width) / 2.0,
                s.inner_length_y + s.wall_width / 2.0,
                s.other_wall_height / 2.0,
            ),
            (s.inner_width_x + 2.0 * s.wall_width, s.wall_width, s.other_wall_height),
            high_color,
        )

        low_label = self.marker_base(5, "wall_labels", Marker.TEXT_VIEW_FACING)
        low_label.pose.position = ros_point(
            -s.wall_width / 2.0,
            0.5 * s.inner_length_y,
            s.west_wall_height + 0.18,
        )
        low_label.scale.z = 0.16
        low_label.color = rgba(0.0, 0.9, 1.0, 1.0)
        low_label.text = "LOW WALL"
        markers.append(low_label)

        high_label = self.marker_base(6, "wall_labels", Marker.TEXT_VIEW_FACING)
        high_label.pose.position = ros_point(
            s.inner_width_x + s.wall_width / 2.0,
            0.5 * s.inner_length_y,
            s.other_wall_height + 0.18,
        )
        high_label.scale.z = 0.16
        high_label.color = rgba(1.0, 0.22, 0.16, 1.0)
        high_label.text = "HIGH WALL"
        markers.append(high_label)

        path_marker = self.marker_base(10, "phase_path", Marker.LINE_LIST)
        path_marker.scale.x = 0.045
        phase_colors = {
            "ALIGN": rgba(0.95, 0.62, 0.15, 1.0),
            "CROSS": rgba(0.12, 0.70, 0.32, 1.0),
            "POST_CROSS": rgba(0.25, 0.38, 0.95, 1.0),
            "NORMAL": rgba(0.25, 0.38, 0.95, 1.0),
        }
        for idx in range(len(plan.full_path) - 1):
            path_marker.points.append(ros_point(plan.full_path[idx][0], plan.full_path[idx][1], 0.05))
            path_marker.points.append(
                ros_point(plan.full_path[idx + 1][0], plan.full_path[idx + 1][1], 0.05)
            )
            color = phase_colors.get(plan.labels[idx], rgba(1.0, 1.0, 1.0, 1.0))
            path_marker.colors.extend([color, color])
        markers.append(path_marker)

        for candidate in plan.all_candidates:
            marker = self.marker_base(100 + candidate.id, "crossing_candidates", Marker.SPHERE)
            marker.pose.position = ros_point(candidate.P_cross[0], candidate.P_cross[1], 0.16)
            marker.scale.x = 0.10
            marker.scale.y = 0.10
            marker.scale.z = 0.10
            marker.color = rgba(0.55, 0.55, 0.55, 0.45)
            markers.append(marker)

        if plan.best_candidate is not None:
            candidate = plan.best_candidate
            marker = self.marker_base(500, "selected_crossing", Marker.SPHERE)
            marker.pose.position = ros_point(candidate.P_cross[0], candidate.P_cross[1], 0.24)
            marker.scale.x = 0.18
            marker.scale.y = 0.18
            marker.scale.z = 0.18
            marker.color = rgba(0.0, 0.82, 0.36, 1.0)
            markers.append(marker)

            corridor = self.marker_base(501, "selected_corridor", Marker.CUBE)
            corridor.pose.position = ros_point(
                0.5 * (candidate.corridor.x_start + candidate.corridor.x_end),
                candidate.corridor.y_center,
                0.025,
            )
            corridor.scale.x = abs(candidate.corridor.x_start - candidate.corridor.x_end)
            corridor.scale.y = 2.0 * candidate.corridor.half_width
            corridor.scale.z = 0.05
            corridor.color = rgba(0.0, 0.8, 0.35, 0.22)
            markers.append(corridor)

        start = self.marker_base(600, "start", Marker.ARROW)
        start.pose.position = ros_point(plan.start_pose[0], plan.start_pose[1], 0.10)
        start.pose.orientation = yaw_to_quaternion(plan.start_pose[2])
        start.scale.x = 0.42
        start.scale.y = 0.08
        start.scale.z = 0.08
        start.color = rgba(0.05, 0.60, 0.95, 1.0)
        markers.append(start)

        goal = self.marker_base(601, "goal", Marker.SPHERE)
        goal.pose.position = ros_point(plan.goal_point[0], plan.goal_point[1], 0.15)
        goal.scale.x = 0.22
        goal.scale.y = 0.22
        goal.scale.z = 0.22
        goal.color = rgba(0.95, 0.15, 0.20, 1.0)
        markers.append(goal)

        text = self.marker_base(700, "status", Marker.TEXT_VIEW_FACING)
        text.pose.position = ros_point(plan.goal_point[0], plan.goal_point[1] + 0.45, 0.45)
        text.scale.z = 0.18
        text.color = rgba(0.96, 0.96, 0.96, 1.0)
        text.text = "Nav2 Foxy Smac path, ideal tracker"
        markers.append(text)

        return MarkerArray(markers=markers)

    def footprint_points(self, pose: Pose) -> Iterable[Point]:
        length = float(self.plan.config.vehicle.length)
        width = float(self.plan.config.vehicle.width)
        half_l = 0.5 * length
        half_w = 0.5 * width
        x, y, theta = pose
        c = math.cos(theta)
        s = math.sin(theta)
        corners = [
            (half_l, half_w),
            (half_l, -half_w),
            (-half_l, -half_w),
            (-half_l, half_w),
            (half_l, half_w),
        ]
        for lx, ly in corners:
            yield ros_point(x + lx * c - ly * s, y + lx * s + ly * c, 0.09)

    def build_dynamic_markers(self, pose: Pose, phase: str, sim_time: float) -> MarkerArray:
        markers: List[Marker] = []

        vehicle = self.marker_base(1, "vehicle", Marker.CUBE)
        vehicle.pose.position = ros_point(pose[0], pose[1], 0.09)
        vehicle.pose.orientation = yaw_to_quaternion(pose[2])
        vehicle.scale.x = float(self.plan.config.vehicle.length)
        vehicle.scale.y = float(self.plan.config.vehicle.width)
        vehicle.scale.z = 0.14
        vehicle.color = rgba(1.0, 0.48, 0.10, 0.92)
        markers.append(vehicle)

        footprint = self.marker_base(2, "vehicle_footprint", Marker.LINE_STRIP)
        footprint.scale.x = 0.035
        footprint.points = list(self.footprint_points(pose))
        footprint.color = rgba(1.0, 0.88, 0.20, 1.0)
        markers.append(footprint)

        trail = self.marker_base(3, "tracker_trail", Marker.LINE_STRIP)
        trail.scale.x = 0.035
        trail.points = [ros_point(x, y, 0.08) for x, y, _ in self.trail]
        trail.color = rgba(0.0, 0.9, 0.8, 1.0)
        markers.append(trail)

        text = self.marker_base(4, "tracker_status", Marker.TEXT_VIEW_FACING)
        text.pose.position = ros_point(pose[0], pose[1], 0.62)
        text.scale.z = 0.16
        text.color = rgba(1.0, 1.0, 1.0, 1.0)
        text.text = f"{phase}  t={sim_time:.1f}/{self.plan.duration:.1f}s"
        markers.append(text)

        return MarkerArray(markers=markers)

    def publish_tf(self, pose: Pose) -> None:
        transform = TransformStamped()
        transform.header.stamp = self.stamp_now()
        transform.header.frame_id = self.frame_id
        transform.child_frame_id = self.base_frame_id
        transform.transform.translation.x = float(pose[0])
        transform.transform.translation.y = float(pose[1])
        transform.transform.translation.z = 0.0
        transform.transform.rotation = yaw_to_quaternion(pose[2])
        self.tf_broadcaster.sendTransform(transform)

    def publish_cmd_vel(self, v: float, omega: float) -> None:
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(omega)
        self.cmd_pub.publish(cmd)

    def on_timer(self) -> None:
        elapsed = (self.get_clock().now() - self.started_at).nanoseconds * 1e-9
        sim_time = elapsed * self.real_time_factor
        if self.loop and self.plan.duration > 1e-6:
            sim_time = sim_time % self.plan.duration
        else:
            sim_time = min(sim_time, self.plan.duration)

        pose, v, omega, phase = sample_timed_segments(self.plan.timed_segments, sim_time)
        if not self.trail or math.hypot(self.trail[-1][0] - pose[0], self.trail[-1][1] - pose[1]) > 0.02:
            if self.loop and sim_time < 0.05:
                self.trail.clear()
            self.trail.append(pose)
            if len(self.trail) > 1000:
                self.trail = self.trail[-1000:]

        self.publish_tf(pose)
        self.publish_cmd_vel(v, omega)
        self.pose_pub.publish(self.make_pose_stamped(pose))
        self.trail_pub.publish(self.build_path_msg(self.trail))
        self.dynamic_marker_pub.publish(self.build_dynamic_markers(pose, phase, sim_time))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LowWallSmacVisualizer()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
