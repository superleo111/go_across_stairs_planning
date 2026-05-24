import heapq
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

from .config import Config, Point, Pose
from .cost_field import build_anisotropic_cost_field
from .geometry import CollisionChecker, grid_index


State = Tuple[int, int, int]


@dataclass(frozen=True)
class MotionPrimitive:
    name: str
    length: float
    delta_theta: float
    is_in_place_rotation: bool = False

    @property
    def is_reverse(self) -> bool:
        return self.length < 0.0


@dataclass
class TransitionCostBreakdown:
    total_cost: float
    height_cost: float
    gradient_cost: float
    terrain_risk: float
    alignment_cost: float
    turn_terrain_cost: float
    low_wall_crossing_heading_cost: float


@dataclass
class SearchCostEvent:
    step: int
    state: State
    pose: Pose
    parent_event_index: Optional[int]
    total_cost: float
    height_cost: float
    gradient_cost: float
    terrain_risk: float
    alignment_cost: float
    turn_terrain_cost: float
    low_wall_crossing_heading_cost: float


@dataclass
class PlanningResult:
    success: bool
    path: List[Pose]
    final_cost: float
    expanded_states: int
    reason: str
    visited_heatmap: np.ndarray
    search_events: List[SearchCostEvent]
    best_paths_by_step: List[List[Pose]]
    final_path_reveal_steps: List[int]


def normalize_theta(theta: float) -> float:
    return (theta + math.pi) % (2.0 * math.pi) - math.pi


class OrientedFieldPlanner:
    def __init__(
        self,
        height_map: np.ndarray,
        xs: np.ndarray,
        ys: np.ndarray,
        config: Config,
    ) -> None:
        self.height_map = height_map
        self.xs = xs
        self.ys = ys
        self.config = config
        self.cost_field = build_anisotropic_cost_field(height_map, config)
        self.checker = CollisionChecker(
            xs,
            ys,
            self.cost_field.lethal_map,
            config,
            self.cost_field.terrain_risk_map,
        )
        self.primitives = self.build_primitives()
        self.active_goal_point = config.goal_point

    @property
    def theta_step(self) -> float:
        return self.config.planner.theta_step

    def build_primitives(self) -> List[MotionPrimitive]:
        length = self.config.planner.primitive_length
        delta = self.theta_step
        primitives = [
            MotionPrimitive("FORWARD_STRAIGHT", length, 0.0),
            MotionPrimitive("FORWARD_LEFT", length, delta),
            MotionPrimitive("FORWARD_RIGHT", length, -delta),
            MotionPrimitive("ROTATE_LEFT_SMALL", 0.0, delta, True),
            MotionPrimitive("ROTATE_RIGHT_SMALL", 0.0, -delta, True),
        ]
        if self.config.planner.allow_reverse:
            primitives[3:3] = [
                MotionPrimitive("BACKWARD_STRAIGHT", -length, 0.0),
                MotionPrimitive("BACKWARD_LEFT", -length, delta),
                MotionPrimitive("BACKWARD_RIGHT", -length, -delta),
            ]
        return primitives

    def pose_to_state(self, pose: Pose) -> Optional[State]:
        x, y, theta = pose
        i = grid_index(y, self.ys, self.config.map.resolution)
        j = grid_index(x, self.xs, self.config.map.resolution)
        if i is None or j is None:
            return None
        theta_bin = int(round(normalize_theta(theta) / self.theta_step))
        return (i, j, theta_bin % self.config.planner.num_theta_bins)

    def state_to_pose(self, state: State) -> Pose:
        i, j, theta_bin = state
        theta = normalize_theta(theta_bin * self.theta_step)
        return (float(self.xs[j]), float(self.ys[i]), theta)

    def heuristic(self, pose: Pose, goal_point: Point) -> float:
        dist = math.hypot(pose[0] - goal_point[0], pose[1] - goal_point[1])
        return dist / max(self.config.map.resolution, 1.0e-9)

    def is_goal_reached(self, pose: Pose, goal_point: Point) -> bool:
        return (
            math.hypot(pose[0] - goal_point[0], pose[1] - goal_point[1])
            <= self.config.planner.goal_xy_tolerance
        )

    def reconstruct_path(
        self,
        state: State,
        parent: Dict[State, Optional[State]],
        pose_by_state: Dict[State, Pose],
    ) -> List[Pose]:
        states: List[State] = []
        current: Optional[State] = state
        while current is not None:
            states.append(current)
            current = parent[current]
        states.reverse()
        return [pose_by_state[item] for item in states]

    def reconstruct_state_path(
        self,
        state: State,
        parent: Dict[State, Optional[State]],
    ) -> List[State]:
        states: List[State] = []
        current: Optional[State] = state
        while current is not None:
            states.append(current)
            current = parent[current]
        states.reverse()
        return states

    def rollout_primitive(self, pose: Pose, primitive: MotionPrimitive) -> List[Pose]:
        x, y, theta = pose
        samples = max(1, self.config.planner.primitive_samples)
        poses: List[Pose] = []
        for step in range(1, samples + 1):
            alpha = step / samples
            delta = primitive.delta_theta * alpha
            if primitive.is_in_place_rotation:
                next_pose = (x, y, normalize_theta(theta + delta))
            elif abs(primitive.delta_theta) < 1.0e-9:
                s = primitive.length * alpha
                next_pose = (
                    x + s * math.cos(theta),
                    y + s * math.sin(theta),
                    normalize_theta(theta),
                )
            else:
                s = primitive.length * alpha
                radius = primitive.length / primitive.delta_theta
                next_theta = theta + delta
                next_pose = (
                    x + radius * (math.sin(next_theta) - math.sin(theta)),
                    y - radius * (math.cos(next_theta) - math.cos(theta)),
                    normalize_theta(next_theta),
                )
            poses.append(next_pose)
        return poses

    def heading_gradient_alignment_cost(self, pose: Pose) -> float:
        x, y, theta = pose
        i = grid_index(y, self.ys, self.config.map.resolution)
        j = grid_index(x, self.xs, self.config.map.resolution)
        if i is None or j is None:
            return self.config.cost.inf
        gx = float(self.cost_field.gradient_x_map[i, j])
        gy = float(self.cost_field.gradient_y_map[i, j])
        gmag = math.hypot(gx, gy)
        if gmag <= 1.0e-9:
            return 0.0
        strength = min(1.0, gmag / max(self.config.cost.gradient_ref, 1.0e-9))
        alignment = abs((math.cos(theta) * gx + math.sin(theta) * gy) / gmag)
        return self.config.cost.w_align * strength * (1.0 - alignment)

    def footprint_overlaps_low_wall(self, pose: Pose) -> bool:
        for i, j in self.checker.footprint_cell_indices(pose):
            height = float(self.height_map[i, j])
            if (
                self.config.cost.low_wall_min_height
                < height
                <= self.config.cost.lethal_height_threshold
            ):
                return True
        return False

    def low_wall_normal_axis_yaw(self, pose: Pose) -> Optional[float]:
        axis_x = 0.0
        axis_y = 0.0
        for i, j in self.checker.footprint_cell_indices(pose):
            height = float(self.height_map[i, j])
            if height > self.config.cost.lethal_height_threshold:
                continue
            gx = float(self.cost_field.gradient_x_map[i, j])
            gy = float(self.cost_field.gradient_y_map[i, j])
            gmag = math.hypot(gx, gy)
            if gmag <= self.config.cost.low_wall_normal_min_gradient:
                continue
            angle = math.atan2(gy, gx)
            axis_x += gmag * math.cos(2.0 * angle)
            axis_y += gmag * math.sin(2.0 * angle)
        if math.hypot(axis_x, axis_y) <= 1.0e-9:
            return None
        return normalize_theta(0.5 * math.atan2(axis_y, axis_x))

    def low_wall_crossing_target_yaw(self, pose: Pose) -> Optional[float]:
        normal_axis_yaw = self.low_wall_normal_axis_yaw(pose)
        if normal_axis_yaw is None:
            return None

        goal_dx = self.active_goal_point[0] - pose[0]
        goal_dy = self.active_goal_point[1] - pose[1]
        if math.hypot(goal_dx, goal_dy) <= 1.0e-9:
            return normal_axis_yaw

        goal_yaw = math.atan2(goal_dy, goal_dx)
        opposite_yaw = normalize_theta(normal_axis_yaw + math.pi)
        if abs(normalize_theta(opposite_yaw - goal_yaw)) < abs(
            normalize_theta(normal_axis_yaw - goal_yaw)
        ):
            return opposite_yaw
        return normal_axis_yaw

    def low_wall_crossing_heading_cost(self, pose: Pose) -> float:
        if not self.footprint_overlaps_low_wall(pose):
            return 0.0
        target_yaw = self.low_wall_crossing_target_yaw(pose)
        if target_yaw is None:
            return 0.0
        yaw_error = abs(normalize_theta(pose[2] - target_yaw))
        normalized_error = yaw_error / max(0.5 * math.pi, 1.0e-9)
        return self.config.cost.w_low_wall_crossing_heading * normalized_error * normalized_error

    def map_cost_components(self, pose: Pose) -> Tuple[float, float, float]:
        x, y, _ = pose
        i = grid_index(y, self.ys, self.config.map.resolution)
        j = grid_index(x, self.xs, self.config.map.resolution)
        if i is None or j is None:
            return self.config.cost.inf, self.config.cost.inf, self.config.cost.inf
        height_cost = float(self.cost_field.height_cost_map[i, j])
        gradient_cost = float(
            (self.config.cost.w_slope + self.config.cost.w_grad)
            * self.cost_field.gradient_mag_map[i, j]
        )
        terrain_risk = float(self.cost_field.terrain_risk_map[i, j])
        return height_cost, gradient_cost, terrain_risk

    def transition_cost(
        self, pose: Pose, primitive: MotionPrimitive
    ) -> Tuple[float, Optional[Pose], Optional[TransitionCostBreakdown]]:
        sampled_poses = self.rollout_primitive(pose, primitive)
        if not sampled_poses:
            return self.config.cost.inf, None, None

        risk_values: List[float] = []
        align_values: List[float] = []
        low_wall_values: List[float] = []
        for sampled_pose in sampled_poses:
            if not self.checker.is_pose_valid(sampled_pose):
                return self.config.cost.inf, None, None
            align_cost = self.heading_gradient_alignment_cost(sampled_pose)
            if align_cost >= self.config.cost.inf:
                return self.config.cost.inf, None, None
            low_wall_cost = self.low_wall_crossing_heading_cost(sampled_pose)
            risk_values.append(self.checker.footprint_terrain_risk(sampled_pose, mode="max"))
            align_values.append(align_cost)
            low_wall_values.append(low_wall_cost)

        travel_length = abs(primitive.length)
        angle_units = abs(primitive.delta_theta) / max(self.theta_step, 1.0e-9)
        if primitive.is_in_place_rotation:
            measure = self.config.cost.terrain_sample_scale * max(angle_units, 1.0)
            edge_cost = self.config.cost.w_turn * angle_units
        else:
            measure = max(travel_length, self.config.map.resolution)
            edge_cost = self.config.cost.w_motion * travel_length / max(
                self.config.map.resolution, 1.0e-9
            )

        sample_weight = measure / len(sampled_poses)
        terrain_integral = sum(
            (risk + align + low_wall) * sample_weight
            for risk, align, low_wall in zip(risk_values, align_values, low_wall_values)
        )
        edge_cost += terrain_integral

        turn_terrain_cost = 0.0
        if abs(primitive.delta_theta) > 1.0e-9:
            turn_risk = max(risk_values) if risk_values else 0.0
            turn_terrain_cost = self.config.cost.w_turn_terrain * turn_risk * angle_units
            edge_cost += turn_terrain_cost
            if not primitive.is_in_place_rotation:
                edge_cost += self.config.cost.w_curvature * angle_units

        if primitive.is_reverse:
            edge_cost *= self.config.cost.w_reverse

        next_pose = sampled_poses[-1]
        height_cost, gradient_cost, terrain_risk = self.map_cost_components(next_pose)
        breakdown = TransitionCostBreakdown(
            total_cost=edge_cost,
            height_cost=height_cost,
            gradient_cost=gradient_cost,
            terrain_risk=terrain_risk,
            alignment_cost=align_values[-1] if align_values else 0.0,
            turn_terrain_cost=turn_terrain_cost,
            low_wall_crossing_heading_cost=low_wall_values[-1] if low_wall_values else 0.0,
        )
        return edge_cost, next_pose, breakdown

    def plan(self, start_pose: Pose, goal_point: Point) -> PlanningResult:
        self.active_goal_point = goal_point
        start_pose = (start_pose[0], start_pose[1], normalize_theta(start_pose[2]))
        start_state = self.pose_to_state(start_pose)
        visited_heatmap = np.zeros_like(self.height_map, dtype=float)
        search_events: List[SearchCostEvent] = []
        best_paths_by_step: List[List[Pose]] = [list([start_pose])]
        final_path_reveal_steps: List[int] = []
        if start_state is None:
            return PlanningResult(
                False,
                [],
                math.inf,
                0,
                "start outside map",
                visited_heatmap,
                search_events,
                best_paths_by_step,
                final_path_reveal_steps,
            )
        if not self.checker.is_pose_valid(start_pose):
            return PlanningResult(
                False,
                [],
                math.inf,
                0,
                "start pose collides with high wall",
                visited_heatmap,
                search_events,
                best_paths_by_step,
                final_path_reveal_steps,
            )

        open_heap: List[Tuple[float, int, State]] = []
        counter = 0
        heapq.heappush(
            open_heap,
            (
                self.config.planner.heuristic_weight
                * self.heuristic(start_pose, goal_point),
                counter,
                start_state,
            ),
        )
        parent: Dict[State, Optional[State]] = {start_state: None}
        pose_by_state: Dict[State, Pose] = {start_state: start_pose}
        g_cost: Dict[State, float] = {start_state: 0.0}
        best_event_index_by_state: Dict[State, Optional[int]] = {start_state: None}
        expanded_step_by_state: Dict[State, int] = {}
        closed = set()
        iterations = 0

        while open_heap:
            iterations += 1
            if iterations > self.config.planner.max_iterations:
                return PlanningResult(
                    False,
                    [],
                    math.inf,
                    len(closed),
                    "iteration limit",
                    visited_heatmap,
                    search_events,
                    best_paths_by_step,
                    final_path_reveal_steps,
                )

            _, _, current = heapq.heappop(open_heap)
            if current in closed:
                continue
            closed.add(current)
            visited_heatmap[current[0], current[1]] += 1.0
            current_pose = pose_by_state[current]
            expanded_step_by_state[current] = len(closed)
            best_paths_by_step.append(self.reconstruct_path(current, parent, pose_by_state))

            if self.is_goal_reached(current_pose, goal_point):
                path_states = self.reconstruct_state_path(current, parent)
                path = [pose_by_state[item] for item in path_states]
                reveal_steps = [
                    0 if index == 0 else expanded_step_by_state.get(state, len(closed))
                    for index, state in enumerate(path_states)
                ]
                return PlanningResult(
                    True,
                    path,
                    g_cost[current],
                    len(closed),
                    "",
                    visited_heatmap,
                    search_events,
                    best_paths_by_step,
                    reveal_steps,
                )

            for primitive in self.primitives:
                step_cost, next_pose, breakdown = self.transition_cost(current_pose, primitive)
                if next_pose is None or breakdown is None or step_cost >= self.config.cost.inf:
                    continue
                next_state = self.pose_to_state(next_pose)
                if next_state is None or next_state in closed:
                    continue
                tentative_g = g_cost[current] + step_cost
                if next_state not in g_cost or tentative_g < g_cost[next_state]:
                    g_cost[next_state] = tentative_g
                    parent[next_state] = current
                    pose_by_state[next_state] = next_pose
                    parent_event_index = best_event_index_by_state.get(current)
                    search_events.append(
                        SearchCostEvent(
                            step=len(closed),
                            state=next_state,
                            pose=next_pose,
                            parent_event_index=parent_event_index,
                            total_cost=breakdown.total_cost,
                            height_cost=breakdown.height_cost,
                            gradient_cost=breakdown.gradient_cost,
                            terrain_risk=breakdown.terrain_risk,
                            alignment_cost=breakdown.alignment_cost,
                            turn_terrain_cost=breakdown.turn_terrain_cost,
                            low_wall_crossing_heading_cost=breakdown.low_wall_crossing_heading_cost,
                        )
                    )
                    best_event_index_by_state[next_state] = len(search_events) - 1
                    counter += 1
                    f_cost = tentative_g + (
                        self.config.planner.heuristic_weight
                        * self.heuristic(next_pose, goal_point)
                    )
                    heapq.heappush(open_heap, (f_cost, counter, next_state))

        return PlanningResult(
            False,
            [],
            math.inf,
            len(closed),
            "open set exhausted",
            visited_heatmap,
            search_events,
            best_paths_by_step,
            final_path_reveal_steps,
        )


def plan(
    height_map: np.ndarray,
    xs: np.ndarray,
    ys: np.ndarray,
    start_pose: Pose,
    goal_point: Point,
    config: Config,
) -> PlanningResult:
    return OrientedFieldPlanner(height_map, xs, ys, config).plan(start_pose, goal_point)
