from dataclasses import dataclass
from typing import Dict, Tuple


Point = Tuple[float, float]
Pose = Tuple[float, float, int]

EAST = 0
NORTH = 1
WEST = 2
SOUTH = 3

DIRECTION_NAMES = {
    EAST: "EAST",
    NORTH: "NORTH",
    WEST: "WEST",
    SOUTH: "SOUTH",
}

DIR_TO_DELTA: Dict[int, Tuple[int, int]] = {
    EAST: (0, 1),
    NORTH: (1, 0),
    WEST: (0, -1),
    SOUTH: (-1, 0),
}

DIR_TO_THETA = {
    EAST: 0.0,
    NORTH: 1.5707963267948966,
    WEST: 3.141592653589793,
    SOUTH: -1.5707963267948966,
}

DEFAULT_START_POSE: Pose = (0.25, 1.0, NORTH)
DEFAULT_GOAL_POINT: Point = (-1.2, 4.0)
DEFAULT_RESOLUTION = 0.10


@dataclass
class SceneConfig:
    inner_width_x: float = 5.0
    inner_length_y: float = 8.0
    west_wall_width: float = 0.5
    other_wall_width: float = 0.2
    west_wall_height: float = 0.20
    other_wall_height: float = 1.00


@dataclass
class VehicleConfig:
    length: float = 0.8
    width: float = 0.4

    @property
    def half_length(self) -> float:
        return 0.5 * self.length

    @property
    def half_width(self) -> float:
        return 0.5 * self.width


@dataclass
class MapConfig:
    resolution: float = DEFAULT_RESOLUTION
    x_min: float = -2.0
    x_max: float = 5.2
    y_min: float = -0.2
    y_max: float = 8.2


@dataclass
class CostConfig:
    w_motion: float = 1.0
    w_attr: float = 5.0
    w_grad: float = 20.0
    w_rotate: float = 0.5
    w_reverse: float = 1.2
    lethal_height_threshold: float = 0.30
    max_crossable_height: float = 0.25
    max_attribute_cost: float = 100.0
    inf: float = 1.0e9


@dataclass
class PlannerConfig:
    goal_xy_tolerance: float = 0.15
    max_iterations: int = 300_000
    visited_heatmap_enabled: bool = True


@dataclass
class VisualizationConfig:
    update_rate: float = 20.0
    real_time_factor: float = 1.0
    loop: bool = True
    frame_id: str = "map"
    base_frame_id: str = "base_link"
    map_publish_period_sec: float = 1.0
    field_tile_gap: float = 0.7


@dataclass
class Config:
    scene: SceneConfig
    vehicle: VehicleConfig
    map: MapConfig
    cost: CostConfig
    planner: PlannerConfig
    visualization: VisualizationConfig
    start_pose: Pose
    goal_point: Point


def create_default_config(
    start_pose: Pose = DEFAULT_START_POSE,
    goal_point: Point = DEFAULT_GOAL_POINT,
    resolution: float = DEFAULT_RESOLUTION,
) -> Config:
    scene = SceneConfig()
    map_cfg = MapConfig(
        resolution=resolution,
        x_min=min(-2.0, goal_point[0] - 0.5),
        x_max=scene.inner_width_x + scene.other_wall_width,
        y_min=min(-scene.other_wall_width, goal_point[1] - 0.5),
        y_max=max(scene.inner_length_y + scene.other_wall_width, goal_point[1] + 0.5),
    )
    return Config(
        scene=scene,
        vehicle=VehicleConfig(),
        map=map_cfg,
        cost=CostConfig(),
        planner=PlannerConfig(),
        visualization=VisualizationConfig(),
        start_pose=start_pose,
        goal_point=goal_point,
    )
