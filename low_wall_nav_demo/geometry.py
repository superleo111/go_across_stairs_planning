import math
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

from config import Config, Pose, VehicleConfig
from map_builder import SemanticLayers


def normalize_angle(theta: float) -> float:
    return (theta + math.pi) % (2.0 * math.pi) - math.pi


def angle_diff(target: float, source: float) -> float:
    return normalize_angle(target - source)


def pose_to_footprint_polygon(
    pose: Pose, vehicle: VehicleConfig
) -> List[Tuple[float, float]]:
    x, y, theta = pose
    c = math.cos(theta)
    s = math.sin(theta)
    local_corners = [
        (vehicle.half_length, vehicle.half_width),
        (vehicle.half_length, -vehicle.half_width),
        (-vehicle.half_length, -vehicle.half_width),
        (-vehicle.half_length, vehicle.half_width),
    ]
    return [(x + lx * c - ly * s, y + lx * s + ly * c) for lx, ly in local_corners]


def point_inside_oriented_rectangle(
    point: Tuple[float, float], pose: Pose, vehicle: VehicleConfig, eps: float = 1e-9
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
        abs(local_x) <= vehicle.half_length + eps
        and abs(local_y) <= vehicle.half_width + eps
    )


def grid_index(value: float, values: np.ndarray, resolution: float) -> Optional[int]:
    idx = int(math.floor((value - float(values[0])) / resolution + 0.5))
    if idx < 0 or idx >= len(values):
        return None
    return idx


class CollisionChecker:
    def __init__(
        self,
        xs: np.ndarray,
        ys: np.ndarray,
        layers: SemanticLayers,
        config: Config,
    ) -> None:
        self.xs = xs
        self.ys = ys
        self.layers = layers
        self.config = config

    def pose_center_in_map(self, pose: Pose) -> bool:
        x, y, _ = pose
        return (
            float(self.xs[0]) <= x <= float(self.xs[-1])
            and float(self.ys[0]) <= y <= float(self.ys[-1])
        )

    def footprint_overlaps_layer(self, pose: Pose, layer: np.ndarray) -> bool:
        corners = pose_to_footprint_polygon(pose, self.config.vehicle)
        min_x = min(p[0] for p in corners)
        max_x = max(p[0] for p in corners)
        min_y = min(p[1] for p in corners)
        max_y = max(p[1] for p in corners)
        res = self.config.map.resolution

        j_min = max(0, int(math.floor((min_x - float(self.xs[0])) / res)))
        j_max = min(len(self.xs) - 1, int(math.ceil((max_x - float(self.xs[0])) / res)))
        i_min = max(0, int(math.floor((min_y - float(self.ys[0])) / res)))
        i_max = min(len(self.ys) - 1, int(math.ceil((max_y - float(self.ys[0])) / res)))

        if i_min > i_max or j_min > j_max:
            return False

        sub_layer = layer[i_min : i_max + 1, j_min : j_max + 1]
        occupied = np.argwhere(sub_layer)
        for local_i, local_j in occupied:
            i = i_min + int(local_i)
            j = j_min + int(local_j)
            if point_inside_oriented_rectangle(
                (float(self.xs[j]), float(self.ys[i])), pose, self.config.vehicle
            ):
                return True
        return False

    def is_pose_valid_for_alignment(self, pose: Pose) -> bool:
        if not self.pose_center_in_map(pose):
            return False
        if self.footprint_overlaps_layer(pose, self.layers.high):
            return False
        if self.footprint_overlaps_layer(pose, self.layers.low):
            return False
        return True

    def is_pose_valid_no_high_collision(self, pose: Pose) -> bool:
        if not self.pose_center_in_map(pose):
            return False
        return not self.footprint_overlaps_layer(pose, self.layers.high)

    def interpolate_pose(
        self, pose_a: Pose, pose_b: Pose, motion_type: str
    ) -> Iterable[Pose]:
        xa, ya, ta = pose_a
        xb, yb, tb = pose_b
        if motion_type == "ROTATE":
            dtheta = angle_diff(tb, ta)
            step = self.config.planner.rotation_sample_step
            samples = max(1, int(math.ceil(abs(dtheta) / step)))
            for k in range(samples + 1):
                alpha = k / samples
                yield (xa, ya, normalize_angle(ta + alpha * dtheta))
            return

        dist = math.hypot(xb - xa, yb - ya)
        step = self.config.planner.translation_sample_step
        samples = max(1, int(math.ceil(dist / step)))
        for k in range(samples + 1):
            alpha = k / samples
            yield (
                xa + alpha * (xb - xa),
                ya + alpha * (yb - ya),
                normalize_angle(ta + alpha * angle_diff(tb, ta)),
            )

    def swept_motion_collision_check(
        self, pose_a: Pose, pose_b: Pose, motion_type: str
    ) -> bool:
        return all(
            self.is_pose_valid_for_alignment(pose)
            for pose in self.interpolate_pose(pose_a, pose_b, motion_type)
        )

    def segment_blocked_by_layer(
        self,
        path: Sequence[Pose],
        layer: np.ndarray,
        allow_low: bool = False,
    ) -> bool:
        for pose in path:
            if self.footprint_overlaps_layer(pose, layer):
                return True
            if not allow_low and self.footprint_overlaps_layer(pose, self.layers.low):
                return True
        return False

