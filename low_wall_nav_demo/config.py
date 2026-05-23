from dataclasses import dataclass
from math import pi, radians
from typing import Tuple


Pose = Tuple[float, float, float]
Point = Tuple[float, float]

# 默认起点位姿：(x, y, theta)，theta 为弧度；pi / 2 表示车头朝北。
DEFAULT_START_POSE: Pose = (3.0, 1.0, pi / 2.0)

# 默认目标点：(x, y)，本低墙跨越任务中通常位于西墙外侧。
DEFAULT_GOAL_POINT: Point = (-2.0, 4.0)

# 默认栅格分辨率，同时也作为 lattice 平移步长；越小越精细但搜索更慢。
DEFAULT_RESOLUTION: float = 0.10


@dataclass
class SceneConfig:
    # 内部空地东西方向宽度，内部 x 范围为 [0, inner_width_x]。
    inner_width_x: float = 5.0

    # 内部空地南北方向长度，内部 y 范围为 [0, inner_length_y]。
    inner_length_y: float = 8.0

    # 围墙厚度，西墙范围为 x in [-wall_width, 0]。
    wall_width: float = 0.2

    # 西侧低墙高度，允许在满足姿态约束时跨越。
    west_wall_height: float = 0.20

    # 北、南、东三侧高墙高度，始终不可跨越。
    other_wall_height: float = 1.00


@dataclass
class VehicleConfig:
    # 车辆矩形 footprint 的长度，局部 +x 方向为车头方向。
    length: float = 0.8

    # 车辆矩形 footprint 的宽度。
    width: float = 0.4

    @property
    def half_length(self) -> float:
        # 车辆半长，由 length 自动计算，不需要手工修改。
        return self.length / 2.0

    @property
    def half_width(self) -> float:
        # 车辆半宽，由 width 自动计算，不需要手工修改。
        return self.width / 2.0


@dataclass
class MapConfig:
    # 地图栅格分辨率，单位 m/cell。
    resolution: float = DEFAULT_RESOLUTION

    # 地图 x 最小边界；create_default_config 会根据目标点自动扩展西侧范围。
    x_min: float = -2.0

    # 地图 x 最大边界，默认包含东侧高墙外边界。
    x_max: float = 5.2

    # 地图 y 最小边界，默认包含南侧高墙外边界。
    y_min: float = -0.2

    # 地图 y 最大边界，默认包含北侧高墙外边界。
    y_max: float = 8.2


@dataclass
class PlannerConfig:
    # 朝向离散数量；32 表示每个 bin 为 11.25 度。
    num_theta_bins: int = 32

    # lattice 前进/后退单步距离；create_default_config 中会设置为 resolution。
    step_xy: float = DEFAULT_RESOLUTION

    # 是否允许倒车 primitive。
    allow_reverse: bool = True

    # 是否允许原地旋转 primitive。
    allow_in_place_rotation: bool = True

    # A* 到达目标位姿时允许的朝向误差。
    yaw_goal_tolerance: float = radians(15.0)

    # A* 到达目标位姿时允许的位置误差，单位 m。
    position_goal_tolerance: float = 0.10

    # A* 最大迭代次数，防止异常场景无限搜索。
    max_astar_iterations: int = 500_000

    # heuristic 中朝向误差权重；车辆可原地转向，所以不宜过大。
    heading_heuristic_weight: float = 0.1

    # 候选跨越点选择时，墙外出口到最终目标距离的权重。
    goal_distance_weight: float = 2.0

    # swept collision check 中旋转采样角度间隔。
    rotation_sample_step: float = radians(5.0)

    # swept collision check 中平移采样距离间隔。
    translation_sample_step: float = 0.05


@dataclass
class CrossingConfig:
    # 墙内调姿终点到低墙内边界 x=0 的距离。
    align_distance: float = 0.50

    # 墙外跨越出口到低墙外边界 x=-wall_width 的距离。
    exit_distance: float = 0.50

    # 沿西墙 y 方向采样跨越候选点的间距。
    candidate_sample_step_y: float = 0.25

    # 候选点与南北高墙角落保持的安全距离。
    corner_margin_y: float = 0.40

    # 跨越低墙时的目标朝向；pi 表示车头朝西。
    crossing_yaw: float = pi

    # 判定“正对低墙跨越”时允许的朝向误差。
    yaw_cross_threshold: float = radians(15.0)

    # 跨越走廊半宽，用于限制车辆只能沿选定 y_cross 直线通过。
    corridor_half_width: float = 0.30


@dataclass
class CostConfig:
    # 前进 primitive 的单位距离代价。
    forward_cost: float = 1.0

    # 倒车 primitive 相对于前进的代价倍率。
    reverse_cost_multiplier: float = 1.3

    # 原地旋转 primitive 的代价倍率。
    rotation_cost_multiplier: float = 0.4

    # 前进/倒车方向切换时的额外惩罚。
    direction_change_penalty: float = 0.5

    # 预留的障碍物 clearance 代价权重；当前最小原型未启用。
    clearance_penalty_weight: float = 0.0


@dataclass
class VelocityConfig:
    # 普通调姿/墙外导航阶段的理想线速度，单位 m/s。
    v_nominal: float = 0.20

    # 跨越低墙阶段的低速线速度，单位 m/s。
    v_cross: float = 0.05

    # 原地旋转理想角速度，单位 rad/s。
    omega_nominal: float = 0.50


@dataclass
class Config:
    # 场景几何与墙体高度配置。
    scene: SceneConfig

    # 车辆 footprint 配置。
    vehicle: VehicleConfig

    # 地图范围和栅格分辨率配置。
    map: MapConfig

    # lattice A* 搜索配置。
    planner: PlannerConfig

    # 低墙跨越候选和跨越动作配置。
    crossing: CrossingConfig

    # 搜索代价配置。
    cost: CostConfig

    # 完美跟踪假设下的速度命令配置。
    velocity: VelocityConfig


def create_default_config(
    start_pose: Pose = DEFAULT_START_POSE,
    goal_point: Point = DEFAULT_GOAL_POINT,
    resolution: float = DEFAULT_RESOLUTION,
) -> Config:
    """根据默认/输入的起终点生成完整配置。

    start_pose 当前只用于保持接口语义完整；地图范围主要根据 goal_point
    扩展，保证墙外目标也在地图内。
    """
    scene = SceneConfig()
    vehicle = VehicleConfig()
    map_cfg = MapConfig(
        resolution=resolution,
        x_min=min(-2.0, goal_point[0] - 0.5),
        x_max=scene.inner_width_x + scene.wall_width,
        y_min=min(-scene.wall_width, goal_point[1] - 0.5),
        y_max=max(scene.inner_length_y + scene.wall_width, goal_point[1] + 0.5),
    )
    planner = PlannerConfig(step_xy=resolution)
    crossing = CrossingConfig(
        align_distance=vehicle.half_length + 0.10,
        exit_distance=vehicle.half_length + 0.10,
        corner_margin_y=vehicle.half_width + 0.20,
        corridor_half_width=vehicle.half_width + 0.10,
    )
    return Config(
        scene=scene,
        vehicle=vehicle,
        map=map_cfg,
        planner=planner,
        crossing=crossing,
        cost=CostConfig(),
        velocity=VelocityConfig(),
    )
