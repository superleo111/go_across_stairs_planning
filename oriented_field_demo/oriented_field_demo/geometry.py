import math
from typing import Iterable, List, Optional, Tuple

import numpy as np

from .config import DIR_TO_THETA, Config, Pose


def grid_index(value: float, values: np.ndarray, resolution: float) -> Optional[int]:
    idx = int(math.floor((value - float(values[0])) / resolution + 0.5))
    if idx < 0 or idx >= len(values):
        return None
    return idx


def pose_to_footprint_polygon(pose: Pose, config: Config) -> List[Tuple[float, float]]:
    x, y, direction = pose
    theta = DIR_TO_THETA[direction]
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
    x, y, direction = pose
    theta = DIR_TO_THETA[direction]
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
        high_layer: np.ndarray,
        config: Config,
    ) -> None:
        self.xs = xs
        self.ys = ys
        self.high_layer = high_layer
        self.config = config

    def pose_center_in_map(self, pose: Pose) -> bool:
        x, y, _ = pose
        return (
            float(self.xs[0]) <= x <= float(self.xs[-1])
            and float(self.ys[0]) <= y <= float(self.ys[-1])
        )

    def footprint_overlaps_high(self, pose: Pose) -> bool:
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
            return False

        occupied = np.argwhere(self.high_layer[i_min : i_max + 1, j_min : j_max + 1])
        for local_i, local_j in occupied:
            i = i_min + int(local_i)
            j = j_min + int(local_j)
            if point_inside_oriented_rectangle(
                (float(self.xs[j]), float(self.ys[i])), pose, self.config
            ):
                return True
        return False

    def is_pose_valid(self, pose: Pose) -> bool:
        return self.pose_center_in_map(pose) and not self.footprint_overlaps_high(pose)

    def interpolate_translation(self, a: Pose, b: Pose) -> Iterable[Pose]:
        ax, ay, direction = a
        bx, by, _ = b
        dist = math.hypot(bx - ax, by - ay)
        step = max(self.config.map.resolution * 0.5, 1.0e-6)
        samples = max(1, int(math.ceil(dist / step)))
        for k in range(samples + 1):
            alpha = k / samples
            yield (ax + alpha * (bx - ax), ay + alpha * (by - ay), direction)

    def swept_translation_is_valid(self, a: Pose, b: Pose) -> bool:
        return all(self.is_pose_valid(pose) for pose in self.interpolate_translation(a, b))
