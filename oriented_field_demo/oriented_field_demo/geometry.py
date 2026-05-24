import math
from typing import Dict, Iterable, List, Optional, Tuple

import numpy as np

from .config import Config, Pose


def grid_index(value: float, values: np.ndarray, resolution: float) -> Optional[int]:
    idx = int(math.floor((value - float(values[0])) / resolution + 0.5))
    if idx < 0 or idx >= len(values):
        return None
    return idx


def pose_to_footprint_polygon(pose: Pose, config: Config) -> List[Tuple[float, float]]:
    x, y, theta = pose
    c = math.cos(theta)
    s = math.sin(theta)
    vehicle = config.vehicle
    corners = [
        (vehicle.half_length, vehicle.half_width),
        (vehicle.half_length, -vehicle.half_width),
        (-vehicle.half_length, -vehicle.half_width),
        (-vehicle.half_length, vehicle.half_width),
    ]
    return [(x + lx * c - ly * s, y + lx * s + ly * c) for lx, ly in corners]


def point_inside_oriented_rectangle(
    point: Tuple[float, float], pose: Pose, config: Config, eps: float = 1.0e-9
) -> bool:
    px, py = point
    x, y, theta = pose
    dx = px - x
    dy = py - y
    c = math.cos(theta)
    s = math.sin(theta)
    local_x = dx * c + dy * s
    local_y = -dx * s + dy * c
    return (
        abs(local_x) <= config.vehicle.half_length + eps
        and abs(local_y) <= config.vehicle.half_width + eps
    )


class CollisionChecker:
    def __init__(
        self,
        xs: np.ndarray,
        ys: np.ndarray,
        lethal_layer: np.ndarray,
        config: Config,
        terrain_risk_layer: Optional[np.ndarray] = None,
    ) -> None:
        self.xs = xs
        self.ys = ys
        self.lethal_layer = lethal_layer
        self.config = config
        self.terrain_risk_layer = terrain_risk_layer
        self._footprint_cache: Dict[Tuple[int, int, int], List[Tuple[int, int]]] = {}

    def pose_center_in_map(self, pose: Pose) -> bool:
        x, y, _ = pose
        return (
            float(self.xs[0]) <= x <= float(self.xs[-1])
            and float(self.ys[0]) <= y <= float(self.ys[-1])
        )

    def footprint_cache_key(self, pose: Pose) -> Optional[Tuple[int, int, int]]:
        x, y, theta = pose
        i = grid_index(y, self.ys, self.config.map.resolution)
        j = grid_index(x, self.xs, self.config.map.resolution)
        if i is None or j is None:
            return None
        theta_step = self.config.planner.theta_step
        k = int(round(theta / theta_step)) % self.config.planner.num_theta_bins
        return (i, j, k)

    def footprint_cell_indices(self, pose: Pose) -> List[Tuple[int, int]]:
        cache_key = self.footprint_cache_key(pose)
        if cache_key is not None and cache_key in self._footprint_cache:
            return self._footprint_cache[cache_key]

        if cache_key is not None:
            i, j, k = cache_key
            pose = (
                float(self.xs[j]),
                float(self.ys[i]),
                k * self.config.planner.theta_step,
            )
        polygon = pose_to_footprint_polygon(pose, self.config)
        min_x = min(p[0] for p in polygon)
        max_x = max(p[0] for p in polygon)
        min_y = min(p[1] for p in polygon)
        max_y = max(p[1] for p in polygon)
        res = self.config.map.resolution

        j_min = max(0, int(math.floor((min_x - float(self.xs[0])) / res)))
        j_max = min(len(self.xs) - 1, int(math.ceil((max_x - float(self.xs[0])) / res)))
        i_min = max(0, int(math.floor((min_y - float(self.ys[0])) / res)))
        i_max = min(len(self.ys) - 1, int(math.ceil((max_y - float(self.ys[0])) / res)))
        if i_min > i_max or j_min > j_max:
            if cache_key is not None:
                self._footprint_cache[cache_key] = []
            return []

        cells: List[Tuple[int, int]] = []
        for i in range(i_min, i_max + 1):
            for j in range(j_min, j_max + 1):
                if point_inside_oriented_rectangle(
                    (float(self.xs[j]), float(self.ys[i])), pose, self.config
                ):
                    cells.append((i, j))
        if cache_key is not None:
            self._footprint_cache[cache_key] = cells
        return cells

    def footprint_overlaps_lethal(self, pose: Pose) -> bool:
        for i, j in self.footprint_cell_indices(pose):
            if self.lethal_layer[i, j]:
                return True
        return False

    def footprint_overlaps_high(self, pose: Pose) -> bool:
        return self.footprint_overlaps_lethal(pose)

    def footprint_terrain_risk(self, pose: Pose, mode: str = "max") -> float:
        if self.terrain_risk_layer is None:
            return 0.0
        cells = self.footprint_cell_indices(pose)
        if not cells:
            return 0.0
        values = np.array([self.terrain_risk_layer[i, j] for i, j in cells], dtype=float)
        if mode == "mean":
            return float(np.mean(values))
        return float(np.max(values))

    def is_pose_valid(self, pose: Pose) -> bool:
        return self.pose_center_in_map(pose) and not self.footprint_overlaps_lethal(pose)

    def interpolate_translation(self, a: Pose, b: Pose) -> Iterable[Pose]:
        ax, ay, atheta = a
        bx, by, btheta = b
        dist = math.hypot(bx - ax, by - ay)
        step = max(self.config.map.resolution * 0.5, 1.0e-6)
        samples = max(1, int(math.ceil(dist / step)))
        for k in range(samples + 1):
            alpha = k / samples
            yield (
                ax + alpha * (bx - ax),
                ay + alpha * (by - ay),
                atheta + alpha * (btheta - atheta),
            )

    def swept_translation_is_valid(self, a: Pose, b: Pose) -> bool:
        return all(self.is_pose_valid(pose) for pose in self.interpolate_translation(a, b))
