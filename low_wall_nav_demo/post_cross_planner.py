import math
from typing import List, Tuple

from config import Config, Point, Pose
from geometry import CollisionChecker, angle_diff, normalize_angle


def _interpolate_rotation(
    start: Pose, target_theta: float, config: Config
) -> List[Pose]:
    x, y, theta = start
    dtheta = angle_diff(target_theta, theta)
    samples = max(1, int(math.ceil(abs(dtheta) / config.planner.rotation_sample_step)))
    return [
        (x, y, normalize_angle(theta + (idx / samples) * dtheta))
        for idx in range(samples + 1)
    ]


def plan_exit_to_goal(
    exit_pose: Pose, goal_point: Point, checker: CollisionChecker, config: Config
) -> Tuple[bool, List[Pose], str]:
    dx = goal_point[0] - exit_pose[0]
    dy = goal_point[1] - exit_pose[1]
    distance = math.hypot(dx, dy)
    if distance < 1e-9:
        return True, [exit_pose], ""

    heading = math.atan2(dy, dx)
    path = _interpolate_rotation(exit_pose, heading, config)
    for pose in path:
        if not checker.is_pose_valid_for_alignment(pose):
            return False, [], "post-cross rotation collision"

    samples = max(1, int(math.ceil(distance / config.planner.step_xy)))
    for idx in range(1, samples + 1):
        alpha = idx / samples
        pose = (
            exit_pose[0] + alpha * dx,
            exit_pose[1] + alpha * dy,
            heading,
        )
        if not checker.is_pose_valid_for_alignment(pose):
            return False, [], "post-cross straight segment collision"
        path.append(pose)

    return True, path, ""

