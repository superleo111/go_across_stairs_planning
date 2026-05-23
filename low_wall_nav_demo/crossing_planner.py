import math
from typing import List, Tuple

from config import Config, Pose
from crossing_candidates import CrossingCandidate
from geometry import CollisionChecker, angle_diff


def build_crossing_path(
    candidate: CrossingCandidate, checker: CollisionChecker, config: Config
) -> Tuple[bool, List[Pose], str]:
    path: List[Pose] = []
    x_start = candidate.P_align_in[0]
    x_end = candidate.P_exit_out[0]
    y = candidate.y_cross
    theta = candidate.crossing_yaw
    step = abs(config.planner.step_xy)

    if abs(angle_diff(theta, math.pi)) > config.crossing.yaw_cross_threshold:
        return False, [], "crossing yaw is not west-facing"

    distance = x_start - x_end
    samples = max(1, int(math.ceil(distance / step)))
    last_x = x_start
    for idx in range(samples + 1):
        alpha = idx / samples
        x = x_start + alpha * (x_end - x_start)
        if idx > 0 and x > last_x + 1e-9:
            return False, [], "crossing path is not monotonic westward"
        last_x = x
        pose = (x, y, theta)
        if abs(y - candidate.corridor.y_center) > candidate.corridor.half_width:
            return False, [], "outside crossing corridor"
        if checker.footprint_overlaps_layer(pose, checker.layers.high):
            return False, [], "crossing path hits high wall"
        path.append(pose)

    return True, path, ""

