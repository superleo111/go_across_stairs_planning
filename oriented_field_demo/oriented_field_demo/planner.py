import heapq
import math
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

from .config import DIR_TO_DELTA, Config, Point, Pose
from .cost_field import build_anisotropic_cost_field
from .geometry import CollisionChecker, grid_index


State = Tuple[int, int, int]


@dataclass
class PlanningResult:
    success: bool
    path: List[Pose]
    final_cost: float
    expanded_states: int
    reason: str
    visited_heatmap: np.ndarray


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
        self.checker = CollisionChecker(xs, ys, self.cost_field.lethal_map, config)

    def pose_to_state(self, pose: Pose) -> Optional[State]:
        x, y, direction = pose
        i = grid_index(y, self.ys, self.config.map.resolution)
        j = grid_index(x, self.xs, self.config.map.resolution)
        if i is None or j is None:
            return None
        return (i, j, direction % 4)

    def state_to_pose(self, state: State) -> Pose:
        i, j, direction = state
        return (float(self.xs[j]), float(self.ys[i]), direction)

    def heuristic(self, state: State, goal_point: Point) -> float:
        pose = self.state_to_pose(state)
        return math.hypot(pose[0] - goal_point[0], pose[1] - goal_point[1]) / max(
            self.config.map.resolution, 1.0e-9
        )

    def is_goal_reached(self, state: State, goal_point: Point) -> bool:
        pose = self.state_to_pose(state)
        return (
            math.hypot(pose[0] - goal_point[0], pose[1] - goal_point[1])
            <= self.config.planner.goal_xy_tolerance
        )

    def reconstruct_path(self, state: State, parent: Dict[State, Optional[State]]) -> List[Pose]:
        states: List[State] = []
        current: Optional[State] = state
        while current is not None:
            states.append(current)
            current = parent[current]
        states.reverse()
        return [self.state_to_pose(item) for item in states]

    def neighbors(self, state: State):
        i, j, direction = state
        yield "ROTATE_LEFT", (i, j, (direction + 1) % 4), None
        yield "ROTATE_RIGHT", (i, j, (direction - 1) % 4), None

        di, dj = DIR_TO_DELTA[direction]
        yield "FORWARD", (i + di, j + dj, direction), direction

        reverse_direction = (direction + 2) % 4
        rdi, rdj = DIR_TO_DELTA[reverse_direction]
        yield "BACKWARD", (i + rdi, j + rdj, direction), reverse_direction

    def transition_cost(
        self,
        current: State,
        next_state: State,
        action: str,
        move_direction: Optional[int],
    ) -> float:
        h, w = self.height_map.shape
        ni, nj, _ = next_state
        if ni < 0 or ni >= h or nj < 0 or nj >= w:
            return self.config.cost.inf

        next_pose = self.state_to_pose(next_state)
        if not self.checker.is_pose_valid(next_pose):
            return self.config.cost.inf

        if action.startswith("ROTATE"):
            return self.config.cost.w_rotate

        if self.cost_field.lethal_map[ni, nj] or move_direction is None:
            return self.config.cost.inf

        current_pose = self.state_to_pose(current)
        if not self.checker.swept_translation_is_valid(current_pose, next_pose):
            return self.config.cost.inf

        ci, cj, _ = current
        direction_cost = self.cost_field.directional_cost_map[ci, cj, move_direction]
        if direction_cost >= self.config.cost.inf:
            return self.config.cost.inf

        motion = self.config.cost.w_motion
        if action == "BACKWARD":
            motion *= self.config.cost.w_reverse
        return (
            motion
            + float(self.cost_field.attribute_cost_map[ni, nj])
            + float(direction_cost)
        )

    def plan(self, start_pose: Pose, goal_point: Point) -> PlanningResult:
        start_state = self.pose_to_state(start_pose)
        visited_heatmap = np.zeros_like(self.height_map, dtype=float)
        if start_state is None:
            return PlanningResult(False, [], math.inf, 0, "start outside map", visited_heatmap)
        if not self.checker.is_pose_valid(self.state_to_pose(start_state)):
            return PlanningResult(False, [], math.inf, 0, "start pose collides with high wall", visited_heatmap)

        open_heap: List[Tuple[float, int, State]] = []
        counter = 0
        heapq.heappush(open_heap, (self.heuristic(start_state, goal_point), counter, start_state))
        parent: Dict[State, Optional[State]] = {start_state: None}
        g_cost: Dict[State, float] = {start_state: 0.0}
        closed = set()
        iterations = 0

        while open_heap:
            iterations += 1
            if iterations > self.config.planner.max_iterations:
                return PlanningResult(False, [], math.inf, len(closed), "iteration limit", visited_heatmap)

            _, _, current = heapq.heappop(open_heap)
            if current in closed:
                continue
            closed.add(current)
            visited_heatmap[current[0], current[1]] += 1.0

            if self.is_goal_reached(current, goal_point):
                return PlanningResult(
                    True,
                    self.reconstruct_path(current, parent),
                    g_cost[current],
                    len(closed),
                    "",
                    visited_heatmap,
                )

            for action, next_state, move_direction in self.neighbors(current):
                if next_state in closed:
                    continue
                step_cost = self.transition_cost(current, next_state, action, move_direction)
                if step_cost >= self.config.cost.inf:
                    continue
                tentative_g = g_cost[current] + step_cost
                if next_state not in g_cost or tentative_g < g_cost[next_state]:
                    g_cost[next_state] = tentative_g
                    parent[next_state] = current
                    counter += 1
                    f_cost = tentative_g + self.heuristic(next_state, goal_point)
                    heapq.heappush(open_heap, (f_cost, counter, next_state))

        return PlanningResult(False, [], math.inf, len(closed), "open set exhausted", visited_heatmap)


def plan(
    height_map: np.ndarray,
    xs: np.ndarray,
    ys: np.ndarray,
    start_pose: Pose,
    goal_point: Point,
    config: Config,
) -> PlanningResult:
    return OrientedFieldPlanner(height_map, xs, ys, config).plan(start_pose, goal_point)
