import heapq
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

from config import Config, Point, Pose
from crossing_candidates import CrossingCandidate
from geometry import CollisionChecker, angle_diff, grid_index, normalize_angle
from lattice_primitives import MotionPrimitive


State = Tuple[int, int, int]


@dataclass
class AStarResult:
    success: bool
    path: List[Pose]
    cost: float
    expanded_states: int
    reason: str = ""


class LatticeAStar:
    def __init__(
        self,
        xs: np.ndarray,
        ys: np.ndarray,
        checker: CollisionChecker,
        primitives: List[MotionPrimitive],
        config: Config,
    ) -> None:
        self.xs = xs
        self.ys = ys
        self.checker = checker
        self.primitives = primitives
        self.config = config
        self.dtheta = 2.0 * math.pi / config.planner.num_theta_bins

    def theta_to_bin(self, theta: float) -> int:
        theta_0_2pi = normalize_angle(theta) % (2.0 * math.pi)
        return int(math.floor(theta_0_2pi / self.dtheta + 0.5)) % self.config.planner.num_theta_bins

    def theta_from_bin(self, k: int) -> float:
        return normalize_angle(k * self.dtheta)

    def pose_to_state(self, pose: Pose) -> Optional[State]:
        x, y, theta = pose
        j = grid_index(x, self.xs, self.config.map.resolution)
        i = grid_index(y, self.ys, self.config.map.resolution)
        if i is None or j is None:
            return None
        return (i, j, self.theta_to_bin(theta))

    def state_to_pose(self, state: State) -> Pose:
        i, j, k = state
        return (float(self.xs[j]), float(self.ys[i]), self.theta_from_bin(k))

    def is_goal_reached(self, pose: Pose, goal_pose: Pose) -> bool:
        xy_error = math.hypot(pose[0] - goal_pose[0], pose[1] - goal_pose[1])
        yaw_error = abs(angle_diff(goal_pose[2], pose[2]))
        return (
            xy_error <= self.config.planner.position_goal_tolerance
            and yaw_error <= self.config.planner.yaw_goal_tolerance
        )

    def heuristic(self, state: State, goal_pose: Pose) -> float:
        pose = self.state_to_pose(state)
        distance = math.hypot(pose[0] - goal_pose[0], pose[1] - goal_pose[1])
        yaw = abs(angle_diff(goal_pose[2], pose[2]))
        return distance + self.config.planner.heading_heuristic_weight * yaw

    def apply_primitive(
        self, state: State, primitive: MotionPrimitive
    ) -> Optional[Tuple[State, Pose, Pose, str]]:
        i, j, k = state
        x = float(self.xs[j])
        y = float(self.ys[i])
        theta = self.theta_from_bin(k)

        if primitive.motion_type == "ROTATE":
            k_next = (k + primitive.delta_theta_bin) % self.config.planner.num_theta_bins
            x_next = x
            y_next = y
            theta_next = self.theta_from_bin(k_next)
        else:
            k_next = k
            x_next = x + primitive.step_distance * math.cos(theta)
            y_next = y + primitive.step_distance * math.sin(theta)
            theta_next = theta

        j_next = grid_index(x_next, self.xs, self.config.map.resolution)
        i_next = grid_index(y_next, self.ys, self.config.map.resolution)
        if i_next is None or j_next is None:
            return None

        next_state = (i_next, j_next, k_next)
        if next_state == state and primitive.motion_type != "ROTATE":
            return None
        pose_a = (x, y, theta)
        pose_b = (float(self.xs[j_next]), float(self.ys[i_next]), theta_next)
        return next_state, pose_a, pose_b, primitive.motion_type

    def reconstruct_path(
        self, state: State, parent: Dict[State, Optional[State]]
    ) -> List[Pose]:
        states: List[State] = []
        current: Optional[State] = state
        while current is not None:
            states.append(current)
            current = parent[current]
        states.reverse()
        return [self.state_to_pose(s) for s in states]

    def lattice_astar(self, start_pose: Pose, goal_pose: Pose) -> AStarResult:
        start_state = self.pose_to_state(start_pose)
        if start_state is None:
            return AStarResult(False, [], float("inf"), 0, "start outside map")

        start_discrete_pose = self.state_to_pose(start_state)
        if not self.checker.is_pose_valid_for_alignment(start_discrete_pose):
            return AStarResult(False, [], float("inf"), 0, "start pose collision")

        open_heap: List[Tuple[float, int, State]] = []
        counter = 0
        heapq.heappush(open_heap, (self.heuristic(start_state, goal_pose), counter, start_state))

        g_cost: Dict[State, float] = {start_state: 0.0}
        parent: Dict[State, Optional[State]] = {start_state: None}
        parent_direction: Dict[State, Optional[str]] = {start_state: None}
        closed = set()
        iterations = 0

        while open_heap:
            iterations += 1
            if iterations > self.config.planner.max_astar_iterations:
                return AStarResult(False, [], float("inf"), len(closed), "iteration limit")

            _, _, current = heapq.heappop(open_heap)
            if current in closed:
                continue
            closed.add(current)
            current_pose = self.state_to_pose(current)

            if self.is_goal_reached(current_pose, goal_pose):
                return AStarResult(
                    True,
                    self.reconstruct_path(current, parent),
                    g_cost[current],
                    len(closed),
                )

            for primitive in self.primitives:
                applied = self.apply_primitive(current, primitive)
                if applied is None:
                    continue
                next_state, pose_a, pose_b, motion_type = applied
                if next_state in closed:
                    continue
                if not self.checker.swept_motion_collision_check(pose_a, pose_b, motion_type):
                    continue

                transition_cost = primitive.cost
                prev_direction = parent_direction[current]
                if (
                    prev_direction is not None
                    and primitive.direction is not None
                    and prev_direction != primitive.direction
                ):
                    transition_cost += self.config.cost.direction_change_penalty
                tentative_g = g_cost[current] + transition_cost

                if next_state not in g_cost or tentative_g < g_cost[next_state]:
                    g_cost[next_state] = tentative_g
                    parent[next_state] = current
                    parent_direction[next_state] = primitive.direction or prev_direction
                    counter += 1
                    f_cost = tentative_g + self.heuristic(next_state, goal_pose)
                    heapq.heappush(open_heap, (f_cost, counter, next_state))

        return AStarResult(False, [], float("inf"), len(closed), "open set exhausted")


def plan_to_each_candidate(
    planner: LatticeAStar,
    start_pose: Pose,
    candidates: List[CrossingCandidate],
    goal_point: Point,
    config: Config,
) -> Tuple[bool, Optional[CrossingCandidate], List[CrossingCandidate]]:
    best: Optional[CrossingCandidate] = None
    for candidate in candidates:
        result = planner.lattice_astar(start_pose, candidate.P_align_in)
        candidate.expanded_states = result.expanded_states
        if not result.success:
            candidate.status = "INVALID"
            candidate.reason_if_invalid = result.reason or "No alignment path"
            continue

        post_cross_distance = math.hypot(
            candidate.P_exit_out[0] - goal_point[0],
            candidate.P_exit_out[1] - goal_point[1],
        )
        candidate.alignment_path = result.path
        candidate.alignment_cost = result.cost
        candidate.total_cost = (
            result.cost + config.planner.goal_distance_weight * post_cross_distance
        )
        candidate.status = "VALID"
        if best is None or candidate.total_cost < best.total_cost:
            best = candidate

    return best is not None, best, candidates

