from dataclasses import dataclass, field
from math import pi
from typing import List, Optional, Tuple

import numpy as np

from config import Config, Pose
from geometry import CollisionChecker


@dataclass
class LowWallSegment:
    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    height: float
    tangent: Tuple[float, float]
    normal_out: Tuple[float, float]
    normal_in: Tuple[float, float]
    crossing_yaw: float


@dataclass
class Corridor:
    x_start: float
    x_end: float
    y_center: float
    half_width: float


@dataclass
class CrossingCandidate:
    id: int
    y_cross: float
    crossing_yaw: float
    P_align_in: Pose
    P_cross: Pose
    P_exit_out: Pose
    corridor: Corridor
    status: str = "PENDING"
    reason_if_invalid: str = ""
    alignment_path: List[Pose] = field(default_factory=list)
    alignment_cost: float = float("inf")
    total_cost: float = float("inf")
    expanded_states: int = 0


def extract_low_wall_segments(config: Config) -> List[LowWallSegment]:
    s = config.scene
    return [
        LowWallSegment(
            name="west_low_wall",
            x_min=-s.wall_width,
            x_max=0.0,
            y_min=0.0,
            y_max=s.inner_length_y,
            height=s.west_wall_height,
            tangent=(0.0, 1.0),
            normal_out=(-1.0, 0.0),
            normal_in=(1.0, 0.0),
            crossing_yaw=pi,
        )
    ]


def sample_crossing_positions(wall_segment: LowWallSegment, config: Config) -> List[float]:
    y_start = wall_segment.y_min + config.crossing.corner_margin_y
    y_end = wall_segment.y_max - config.crossing.corner_margin_y
    samples = []
    y = y_start
    while y <= y_end + 1e-9:
        samples.append(round(y, 6))
        y += config.crossing.candidate_sample_step_y
    return samples


def build_candidate(
    candidate_id: int, y_cross: float, wall: LowWallSegment, config: Config
) -> CrossingCandidate:
    x_align = wall.x_max + config.crossing.align_distance
    x_cross = 0.5 * (wall.x_min + wall.x_max)
    x_exit = wall.x_min - config.crossing.exit_distance
    return CrossingCandidate(
        id=candidate_id,
        y_cross=y_cross,
        crossing_yaw=wall.crossing_yaw,
        P_align_in=(x_align, y_cross, wall.crossing_yaw),
        P_cross=(x_cross, y_cross, wall.crossing_yaw),
        P_exit_out=(x_exit, y_cross, wall.crossing_yaw),
        corridor=Corridor(
            x_start=x_align,
            x_end=x_exit,
            y_center=y_cross,
            half_width=config.crossing.corridor_half_width,
        ),
    )


def corridor_overlaps_high_obstacle(
    corridor: Corridor, high_layer: np.ndarray, xs: np.ndarray, ys: np.ndarray
) -> bool:
    x_min = min(corridor.x_start, corridor.x_end)
    x_max = max(corridor.x_start, corridor.x_end)
    y_min = corridor.y_center - corridor.half_width
    y_max = corridor.y_center + corridor.half_width
    occupied = np.argwhere(high_layer)
    for i, j in occupied:
        x = float(xs[int(j)])
        y = float(ys[int(i)])
        if x_min <= x <= x_max and y_min <= y <= y_max:
            return True
    return False


def filter_candidates_by_geometry(
    candidates: List[CrossingCandidate],
    checker: CollisionChecker,
    xs: np.ndarray,
    ys: np.ndarray,
    config: Config,
) -> List[CrossingCandidate]:
    valid = []
    for candidate in candidates:
        if not checker.is_pose_valid_for_alignment(candidate.P_align_in):
            candidate.status = "INVALID"
            candidate.reason_if_invalid = "P_align_in collision"
            continue
        if checker.footprint_overlaps_layer(candidate.P_exit_out, checker.layers.high):
            candidate.status = "INVALID"
            candidate.reason_if_invalid = "P_exit_out high wall collision"
            continue
        if corridor_overlaps_high_obstacle(
            candidate.corridor, checker.layers.high, xs, ys
        ):
            candidate.status = "INVALID"
            candidate.reason_if_invalid = "corridor intersects high obstacle"
            continue
        if not (
            config.crossing.corner_margin_y
            <= candidate.y_cross
            <= config.scene.inner_length_y - config.crossing.corner_margin_y
        ):
            candidate.status = "INVALID"
            candidate.reason_if_invalid = "too close to high-wall corner"
            continue
        candidate.status = "VALID"
        valid.append(candidate)
    return valid

