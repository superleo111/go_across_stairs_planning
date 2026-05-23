from enum import Enum

from config import Config, Point, Pose


class TaskType(str, Enum):
    NORMAL_NAVIGATION = "NORMAL_NAVIGATION"
    LOW_WALL_CROSSING_REQUIRED = "LOW_WALL_CROSSING_REQUIRED"
    UNREACHABLE = "UNREACHABLE"


def analyze_task(start_pose: Pose, goal_point: Point, config: Config) -> TaskType:
    if start_pose[0] > 0.0 and goal_point[0] < -config.scene.wall_width:
        return TaskType.LOW_WALL_CROSSING_REQUIRED
    return TaskType.NORMAL_NAVIGATION

