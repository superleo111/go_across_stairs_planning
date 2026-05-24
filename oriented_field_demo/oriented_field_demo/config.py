import math
from dataclasses import dataclass
from typing import Dict, Tuple


Point = Tuple[float, float]  # 二维点：(x, y)，单位 m
Pose = Tuple[float, float, float]  # 二维位姿：(x, y, theta)，theta 单位 rad

EAST = 0  # 朝东，theta = 0
NORTH = 1  # 朝北，theta = pi/2
WEST = 2  # 朝西，theta = pi
SOUTH = 3  # 朝南，theta = -pi/2

DIRECTION_NAMES = {
    EAST: "EAST",  # 方向编号 0 的显示名称
    NORTH: "NORTH",  # 方向编号 1 的显示名称
    WEST: "WEST",  # 方向编号 2 的显示名称
    SOUTH: "SOUTH",  # 方向编号 3 的显示名称
}

DIR_TO_DELTA: Dict[int, Tuple[int, int]] = {
    EAST: (0, 1),  # 东向在栅格索引中的方向增量
    NORTH: (1, 0),  # 北向在栅格索引中的方向增量
    WEST: (0, -1),  # 西向在栅格索引中的方向增量
    SOUTH: (-1, 0),  # 南向在栅格索引中的方向增量
}

DIR_TO_THETA = {
    EAST: 0.0,  # 东向对应 yaw
    NORTH: 1.5707963267948966,  # 北向对应 yaw
    WEST: 3.141592653589793,  # 西向对应 yaw
    SOUTH: -1.5707963267948966,  # 南向对应 yaw
}

DEFAULT_START_POSE: Pose = (0.25, 1.0, DIR_TO_THETA[NORTH])  # 默认起点位姿
DEFAULT_GOAL_POINT: Point = (-1.2, 4.0)  # 默认目标点
DEFAULT_RESOLUTION = 0.10  # 默认地图分辨率，单位 m/cell


@dataclass
class SceneConfig:
    inner_width_x: float = 5.0  # 围墙内部 x 方向宽度，单位 m
    inner_length_y: float = 8.0  # 围墙内部 y 方向长度，单位 m
    west_wall_width: float = 0.5  # 西侧低墙宽度，单位 m
    other_wall_width: float = 0.2  # 其他三面高墙宽度，单位 m
    west_wall_height: float = 0.20  # 西侧低墙高度，单位 m
    other_wall_height: float = 1.00  # 其他三面高墙高度，单位 m


@dataclass
class VehicleConfig:
    length: float = 0.8  # 车辆长度，单位 m
    width: float = 0.4  # 车辆宽度，单位 m

    @property
    def half_length(self) -> float:
        """车辆半长，单位 m。"""
        return 0.5 * self.length

    @property
    def half_width(self) -> float:
        """车辆半宽，单位 m。"""
        return 0.5 * self.width


@dataclass
class MapConfig:
    resolution: float = DEFAULT_RESOLUTION  # 地图分辨率，单位 m/cell
    x_min: float = -2.0  # 地图 x 方向最小坐标，单位 m
    x_max: float = 5.2  # 地图 x 方向最大坐标，单位 m
    y_min: float = -0.2  # 地图 y 方向最小坐标，单位 m
    y_max: float = 8.2  # 地图 y 方向最大坐标，单位 m


@dataclass
class CostConfig:
    w_motion: float = 1.0  # 基础运动距离代价权重
    w_height: float = 3.0  # 高度代价权重
    w_grad: float = 10.0  # 高度梯度代价权重
    w_slope: float = 5.0  # 坡度/边缘代价权重
    w_align: float = 8.0  # 车头方向与高度梯度对齐惩罚权重
    w_turn: float = 1.0  # 基础转向代价权重
    w_turn_terrain: float = 15.0  # 地形风险相关转向惩罚权重
    w_reverse: float = 1.3  # 倒车动作额外代价倍率
    w_curvature: float = 0.3  # 曲率/转弯动作额外代价权重
    w_low_wall_crossing_heading: float = 50.0  # footprint 压到低墙时，偏离垂直跨墙方向的惩罚权重
    terrain_sample_scale: float = 0.15  # 地形风险采样缩放系数
    gradient_ref: float = 4.0  # 梯度归一化参考值
    low_wall_min_height: float = 0.05  # 高于该高度且低于 lethal 阈值的区域视为低墙
    low_wall_normal_min_gradient: float = 1.0e-6  # 用于估计低墙边缘法向的最小梯度
    lethal_height_threshold: float = 0.30  # 超过该高度视为不可通行高墙，单位 m
    max_crossable_height: float = 0.25  # 可跨越高度参考值，用于归一化高度代价，单位 m！！！！！！
    max_attribute_cost: float = 100.0  # 属性代价最大值，高墙区域会被截到该值
    inf: float = 1.0e9  # 表示不可通行或无穷大代价的数值


@dataclass
class PlannerConfig:
    goal_xy_tolerance: float = 0.15  # 到达目标的 xy 距离容差，单位 m
    max_iterations: int = 300_000  # Hybrid-A* 最大搜索迭代次数
    visited_heatmap_enabled: bool = True  # 是否记录搜索访问热力图
    allow_reverse: bool = False  # 是否生成倒车 primitive；低墙跨越默认不倒车
    num_theta_bins: int = 16  # 朝向离散数量
    primitive_length: float = 0.15  # 单个运动 primitive 的长度，单位 m
    primitive_samples: int = 4  # 每个运动 primitive 内部采样点数量
    heuristic_weight: float = 2.0  # 启发式代价权重

    @property
    def theta_step(self) -> float:
        """相邻朝向 bin 的角度间隔，单位 rad。"""
        return 2.0 * math.pi / self.num_theta_bins


@dataclass
class VisualizationConfig:
    update_rate: float = 20.0  # 动态可视化发布频率，单位 Hz
    real_time_factor: float = 1.0  # 路径播放速度倍率
    loop: bool = True  # 路径播放结束后是否循环
    frame_id: str = "map"  # 全局地图坐标系名称
    base_frame_id: str = "base_link"  # 车辆 base 坐标系名称
    map_publish_period_sec: float = 1.0  # 静态地图/marker 重发周期，单位 s
    field_tile_gap: float = 0.7  # 多个代价场可视化平铺之间的间隔，单位 m
    search_cost_steps_per_sec: float = 260.0  # 搜索代价图播放速度，单位 search step/s
    search_cost_tile_scale: float = 0.45  # 搜索代价小图相对原始地图的缩放
    search_cost_tile_gap: float = 0.65  # 搜索代价小图之间的间隔，单位 m
    search_cost_origin_margin: float = 1.4  # 搜索代价图和原始地图之间的间隔，单位 m


@dataclass
class Config:
    scene: SceneConfig  # 场景和围墙参数
    vehicle: VehicleConfig  # 车辆几何参数
    map: MapConfig  # 地图范围和分辨率参数
    cost: CostConfig  # 代价场和运动代价参数
    planner: PlannerConfig  # 搜索规划参数
    visualization: VisualizationConfig  # ROS/RViz 可视化参数
    start_pose: Pose  # 起点位姿
    goal_point: Point  # 目标点


def create_default_config(
    start_pose: Pose = DEFAULT_START_POSE,  # 起点位姿
    goal_point: Point = DEFAULT_GOAL_POINT,  # 目标点
    resolution: float = DEFAULT_RESOLUTION,  # 地图分辨率，单位 m/cell
) -> Config:
    scene = SceneConfig()
    map_cfg = MapConfig(
        resolution=resolution,  # 使用传入的地图分辨率
        x_min=min(-2.0, goal_point[0] - 0.5),  # 保证目标点左侧至少留 0.5 m 边界
        x_max=scene.inner_width_x + scene.other_wall_width,  # 覆盖内部宽度和东侧高墙
        y_min=min(-scene.other_wall_width, goal_point[1] - 0.5),  # 覆盖南侧高墙和目标点下方边界
        y_max=max(scene.inner_length_y + scene.other_wall_width, goal_point[1] + 0.5),  # 覆盖北侧高墙和目标点上方边界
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
