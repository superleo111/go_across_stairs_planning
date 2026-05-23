# 基于 Nav2 Smac State Lattice 思想的低墙跨越导航最小原型技术规格

## 0. 文档目的

本文档描述一个可用 Python 实现的最小原型系统，用于验证如下导航问题：

> 一个矩形车辆位于四面围墙包围的矩形场地内，西侧围墙高度 20 cm，车辆只有在车头正对西侧低墙时才能跨越；如果车辆与低墙平行，会发生侧向擦轮胎，不能跨越。北、南、东三侧围墙高度 1 m，绝对不可跨越。系统只给定墙外目标点，不给定穿墙点。车辆初始时贴近西侧低墙，并与西侧低墙平行。目标是自动选择合适的跨越位置，规划车辆先调姿正对低墙，再跨越低墙，最后到达墙外目标点。

本文档面向实现人员。实现人员应能根据本文档用 Python 写出：

1. 场景地图生成；
2. 低墙/高墙语义分类；
3. 自动跨越候选生成；
4. 基于 SE(2) State Lattice 的 A* 调姿规划；
5. 跨越动作拼接；
6. 墙外目标导航；
7. 完美跟踪假设下的速度指令生成；
8. matplotlib 可视化。

本原型不要求真实 ROS2/Nav2 集成，但算法结构要与 Nav2 Smac State Lattice 的思想一致：状态包含 `(x, y, theta)`，动作由离线/预定义运动原语组成，搜索得到一条包含位置和姿态的离散轨迹。

---

## 1. 坐标系与场景参数

### 1.1 坐标系定义

采用二维平面坐标：

```text
x 轴：向东为正
 y 轴：向北为正
theta：车辆朝向角，弧度制
       theta = 0     表示车头朝东
       theta = pi/2  表示车头朝北
       theta = pi    表示车头朝西
       theta = -pi/2 表示车头朝南
```

### 1.2 围墙几何参数

场地内部空地尺寸：

```text
东西宽度 inner_width_x = 5.0 m
南北长度 inner_length_y = 8.0 m
围墙厚度 wall_width = 0.2 m
```

内部空地范围定义为：

```text
x in [0.0, 5.0]
y in [0.0, 8.0]
```

四面墙体定义为：

```text
西侧低墙：
  x in [-0.2, 0.0]
  y in [0.0, 8.0]
  height = 0.20 m

东侧高墙：
  x in [5.0, 5.2]
  y in [0.0, 8.0]
  height = 1.00 m

南侧高墙：
  x in [-0.2, 5.2]
  y in [-0.2, 0.0]
  height = 1.00 m

北侧高墙：
  x in [-0.2, 5.2]
  y in [8.0, 8.2]
  height = 1.00 m
```

为了允许目标点位于西墙外侧，地图需要包含西侧墙外自由区域。例如：

```text
x_min = min(-2.0, goal_x - 0.5)
x_max = 5.2
y_min = -0.2
y_max = 8.2
```

若目标点的 y 超出 `[0, 8]`，则应扩展 `y_min/y_max` 并相应更新墙外自由区域。

### 1.3 车辆参数

车辆简化为矩形 footprint：

```text
vehicle_length = 0.8 m
vehicle_width  = 0.4 m
half_length = 0.4 m
half_width  = 0.2 m
```

车辆可以原地转向，因此最小原型中的运动原语可以包含：

```text
1. 原地左转
2. 原地右转
3. 前进
4. 后退
```

尽管车辆可以原地转向，原地转向过程中仍然必须检查 footprint 是否与高墙或不允许接触的低墙发生碰撞。

### 1.4 默认起点与目标点

默认起点建议设置为：

```text
start_pose = (0.25, 1.0, pi/2)
```

含义：车辆靠近西墙，车头朝北，与西墙平行。车辆宽度方向贴近西墙，西侧车身距离西墙内边界约 0.05 m。

默认目标点建议设置为：

```text
goal_point = (-1.2, 4.0)
```

含义：目标位于西墙外侧。

开发时应允许用户修改 `start_pose` 和 `goal_point`。

### 1.5 栅格分辨率和朝向离散

推荐参数：

```text
resolution = 0.05 m 或 0.10 m
num_theta_bins = 32
step_xy = 0.10 m
```

说明：

- `resolution = 0.05 m` 可视化更精细，但搜索量更大；
- `resolution = 0.10 m` 更适合快速验证；
- `num_theta_bins = 32` 时，角度分辨率为 11.25°，足够表达“正对低墙”的约束；
- 西墙跨越要求 `theta` 接近 `pi`，建议阈值为 `yaw_cross_threshold = 15°`。

---

## 2. 地图语义定义

输入地图是二维栅格，每个 cell 包含：

```text
x, y, height
```

也可以在 Python 中存储为：

```text
height_map: 2D numpy array, shape = [H, W]
```

每个 cell 的高度含义如下：

```text
height = 0.0   自由区域
height = 0.20  西侧低墙
height = 1.00  北/南/东高墙
```

根据高度生成三类语义层：

```text
free_layer:
  height <= 0.05

low_obstacle_layer:
  0.05 < height <= 0.20

high_obstacle_layer:
  height > 0.20
```

注意：

```text
low_obstacle_layer 不能简单当成 free；
low_obstacle_layer 也不能简单当成 high obstacle；
它是“只有满足车身姿态和跨越方向时才允许通过”的特殊区域。
```

在最小原型中，低墙的使用规则如下：

```text
ALIGN_TO_WALL 阶段：
  低墙视为不可碰撞区域。
  目的：避免车辆在未正对低墙时侧向蹭墙。

CROSS_LOW_WALL 阶段：
  只允许沿选定 crossing corridor 正对跨越。
  要求 yaw 接近 pi，横向偏差小，且路径为低速直线通过西墙。

POST_CROSS_NAV 阶段：
  低墙仍视为不可碰撞，避免规划器再次穿墙。
```

---

## 3. 总体系统架构

系统由以下模块组成：

```text
LowWallCrossingNavigationPrototype
│
├── Config
│
├── MapBuilder
│   ├── build_height_map()
│   └── build_semantic_layers()
│
├── GeometryUtils
│   ├── pose_to_footprint_polygon()
│   ├── footprint_collision_check()
│   └── swept_motion_collision_check()
│
├── TaskAnalyzer
│   └── analyze_task()
│
├── LowWallExtractor
│   └── extract_low_wall_segments()
│
├── CrossingCandidateGenerator
│   ├── sample_crossing_positions()
│   ├── build_candidate()
│   └── filter_candidates_by_geometry()
│
├── LatticePrimitiveBuilder
│   └── build_motion_primitives()
│
├── AlignmentPlanner
│   ├── plan_to_each_candidate()
│   └── lattice_astar()
│
├── CrossingPlanner
│   └── build_crossing_path()
│
├── PostCrossPlanner
│   └── plan_exit_to_goal()
│
├── TrajectoryAssembler
│   └── assemble_full_trajectory()
│
├── PerfectTracker
│   └── trajectory_to_velocity_commands()
│
└── Visualizer
    ├── plot_map()
    ├── plot_candidates()
    ├── plot_lattice_path()
    ├── plot_vehicle_footprints()
    └── animate_trajectory()
```

最终输出：

```text
full_pose_trajectory:
  [(x0, y0, theta0), (x1, y1, theta1), ..., (xN, yN, thetaN)]

cmd_vel_sequence:
  [(v0, omega0, duration0), (v1, omega1, duration1), ..., (vM, omegaM, durationM)]

visualization:
  静态图 + 可选动画
```

---

## 4. Config 模块

### 4.1 模块职责

集中存储所有可调参数，避免硬编码散落在各模块中。

### 4.2 输入

无。由用户或默认配置初始化。

### 4.3 输出

配置对象 `config`。

### 4.4 建议字段

```text
SceneConfig:
  inner_width_x = 5.0
  inner_length_y = 8.0
  wall_width = 0.2
  west_wall_height = 0.20
  other_wall_height = 1.00

VehicleConfig:
  length = 0.8
  width = 0.4
  half_length = 0.4
  half_width = 0.2

MapConfig:
  resolution = 0.05 或 0.10
  x_min, x_max, y_min, y_max

PlannerConfig:
  num_theta_bins = 32
  step_xy = 0.10
  allow_reverse = True
  allow_in_place_rotation = True
  yaw_goal_tolerance = 15 deg
  position_goal_tolerance = 0.10 m
  max_astar_iterations = 500000

CrossingConfig:
  align_distance = vehicle_length / 2 + 0.10 = 0.50 m
  exit_distance = vehicle_length / 2 + 0.10 = 0.50 m
  candidate_sample_step_y = 0.20 或 0.25 m
  corner_margin_y = vehicle_width / 2 + 0.20 = 0.40 m
  crossing_yaw = pi
  yaw_cross_threshold = 15 deg
  corridor_half_width = vehicle_width / 2 + 0.10 = 0.30 m

CostConfig:
  forward_cost = 1.0
  reverse_cost_multiplier = 1.3
  rotation_cost_multiplier = 0.4
  direction_change_penalty = 0.5
  clearance_penalty_weight = 0.0 或先不启用

VelocityConfig:
  v_nominal = 0.20 m/s
  v_cross = 0.05 m/s
  omega_nominal = 0.5 rad/s
```

### 4.5 伪代码

```text
function create_default_config(start_pose, goal_point):
    config = new Config()

    config.scene.inner_width_x = 5.0
    config.scene.inner_length_y = 8.0
    config.scene.wall_width = 0.2
    config.scene.west_wall_height = 0.20
    config.scene.other_wall_height = 1.00

    config.vehicle.length = 0.8
    config.vehicle.width = 0.4
    config.vehicle.half_length = 0.4
    config.vehicle.half_width = 0.2

    config.map.resolution = 0.05
    config.map.x_min = min(-2.0, goal_point.x - 0.5)
    config.map.x_max = 5.2
    config.map.y_min = min(-0.2, goal_point.y - 0.5)
    config.map.y_max = max(8.2, goal_point.y + 0.5)

    config.planner.num_theta_bins = 32
    config.planner.step_xy = 0.10
    config.planner.allow_reverse = true
    config.planner.allow_in_place_rotation = true

    config.crossing.align_distance = config.vehicle.half_length + 0.10
    config.crossing.exit_distance = config.vehicle.half_length + 0.10
    config.crossing.corner_margin_y = config.vehicle.half_width + 0.20
    config.crossing.corridor_half_width = config.vehicle.half_width + 0.10
    config.crossing.crossing_yaw = pi
    config.crossing.yaw_cross_threshold = deg_to_rad(15)

    return config
```

---

## 5. MapBuilder 模块

## 5.1 build_height_map()

### 职责

根据场景参数生成二维高度栅格地图。

### 输入

```text
config.scene
config.map
```

### 输出

```text
height_map
x_grid
 y_grid
```

其中：

```text
height_map[i, j] 表示第 i 行、第 j 列 cell 的高度
x_grid[j] 表示列 j 对应的 x 坐标
 y_grid[i] 表示行 i 对应的 y 坐标
```

### 内部逻辑

1. 初始化整张地图高度为 0；
2. 根据 cell center 坐标判断其是否落入四面墙体；
3. 西墙赋值 0.20；
4. 北/南/东墙赋值 1.00；
5. 若墙体重叠区域同时属于高墙和低墙，高墙优先。

### 伪代码

```text
function build_height_map(config):
    res = config.map.resolution

    xs = arange(config.map.x_min, config.map.x_max + res, res)
    ys = arange(config.map.y_min, config.map.y_max + res, res)

    height_map = zeros(shape=(len(ys), len(xs)))

    for each row i in ys:
        y = ys[i]
        for each col j in xs:
            x = xs[j]

            height = 0.0

            if -wall_width <= x <= 0.0 and 0.0 <= y <= inner_length_y:
                height = max(height, west_wall_height)

            if inner_width_x <= x <= inner_width_x + wall_width and 0.0 <= y <= inner_length_y:
                height = max(height, other_wall_height)

            if -wall_width <= x <= inner_width_x + wall_width and -wall_width <= y <= 0.0:
                height = max(height, other_wall_height)

            if -wall_width <= x <= inner_width_x + wall_width and inner_length_y <= y <= inner_length_y + wall_width:
                height = max(height, other_wall_height)

            height_map[i, j] = height

    return height_map, xs, ys
```

---

## 5.2 build_semantic_layers()

### 职责

根据高度阈值生成自由区域、低障碍、高障碍三张布尔层。

### 输入

```text
height_map
```

### 输出

```text
free_layer
low_obstacle_layer
high_obstacle_layer
```

### 伪代码

```text
function build_semantic_layers(height_map):
    free_layer = height_map <= 0.05
    low_obstacle_layer = (height_map > 0.05) and (height_map <= 0.20)
    high_obstacle_layer = height_map > 0.20

    return free_layer, low_obstacle_layer, high_obstacle_layer
```

---

## 6. GeometryUtils 模块

该模块是整个系统的基础。所有碰撞检查、低墙接触判断、可视化车辆 footprint 都依赖它。

---

## 6.1 pose_to_footprint_polygon()

### 职责

将车辆位姿 `(x, y, theta)` 转换成世界坐标系下的矩形四角点。

### 输入

```text
pose = (x, y, theta)
vehicle.length
vehicle.width
```

### 输出

```text
corners = [front_left, front_right, rear_right, rear_left]
```

每个 corner 是：

```text
(x_corner, y_corner)
```

### 伪代码

```text
function pose_to_footprint_polygon(pose, vehicle):
    x, y, theta = pose
    L2 = vehicle.length / 2
    W2 = vehicle.width / 2

    local_corners = [
        (+L2, +W2),
        (+L2, -W2),
        (-L2, -W2),
        (-L2, +W2)
    ]

    world_corners = []

    for lx, ly in local_corners:
        wx = x + lx * cos(theta) - ly * sin(theta)
        wy = y + lx * sin(theta) + ly * cos(theta)
        world_corners.append((wx, wy))

    return world_corners
```

注意：局部坐标中 `+x` 是车头方向，因此 `front_left/front_right` 是前方两个角点。

---

## 6.2 point_inside_oriented_rectangle()

### 职责

判断某个地图 cell center 是否落入车辆矩形 footprint 内。

### 输入

```text
point = (px, py)
pose = (x, y, theta)
vehicle
```

### 输出

```text
inside: true / false
```

### 伪代码

```text
function point_inside_oriented_rectangle(point, pose, vehicle):
    px, py = point
    x, y, theta = pose

    dx = px - x
    dy = py - y

    local_x =  dx * cos(theta) + dy * sin(theta)
    local_y = -dx * sin(theta) + dy * cos(theta)

    if abs(local_x) <= vehicle.length / 2 and abs(local_y) <= vehicle.width / 2:
        return true
    else:
        return false
```

---

## 6.3 footprint_overlaps_layer()

### 职责

判断车辆 footprint 是否覆盖某个语义层中的 cell。

### 输入

```text
pose
layer: 2D bool array，例如 high_obstacle_layer 或 low_obstacle_layer
xs, ys
vehicle
config.map.resolution
```

### 输出

```text
overlap: true / false
```

### 实现说明

为了最小实现，可以用 cell center 判断：

1. 先计算车辆四角点；
2. 得到 footprint 的 axis-aligned bounding box；
3. 找出落入 bbox 的栅格索引范围；
4. 对 bbox 内所有 `layer=True` 的 cell，判断 cell center 是否在车辆矩形内；
5. 若有任意一个 cell center 在车辆矩形内，则认为发生 overlap。

如果开发者希望更精确，可以用 shapely 的 polygon intersection，但最小原型不强制。

### 伪代码

```text
function footprint_overlaps_layer(pose, layer, xs, ys, vehicle):
    corners = pose_to_footprint_polygon(pose, vehicle)

    min_x = min(corner.x for corner in corners)
    max_x = max(corner.x for corner in corners)
    min_y = min(corner.y for corner in corners)
    max_y = max(corner.y for corner in corners)

    j_min = x_to_col(min_x)
    j_max = x_to_col(max_x)
    i_min = y_to_row(min_y)
    i_max = y_to_row(max_y)

    clamp index ranges to map bounds

    for i from i_min to i_max:
        for j from j_min to j_max:
            if layer[i, j] == false:
                continue

            px = xs[j]
            py = ys[i]

            if point_inside_oriented_rectangle((px, py), pose, vehicle):
                return true

    return false
```

---

## 6.4 is_pose_valid_for_alignment()

### 职责

判断某个位姿在“调姿阶段”是否合法。

### 输入

```text
pose
high_obstacle_layer
low_obstacle_layer
xs, ys
vehicle
```

### 输出

```text
valid: true / false
```

### 规则

调姿阶段不允许碰任何高墙或低墙：

```text
高墙 overlap：非法
低墙 overlap：非法
地图外：非法
否则：合法
```

### 伪代码

```text
function is_pose_valid_for_alignment(pose):
    if pose center outside map bounds:
        return false

    if footprint_overlaps_layer(pose, high_obstacle_layer):
        return false

    if footprint_overlaps_layer(pose, low_obstacle_layer):
        return false

    return true
```

---

## 6.5 swept_motion_collision_check()

### 职责

检查一个运动原语从 `pose_a` 到 `pose_b` 的过程中是否发生碰撞。

这一步非常重要。车辆可以原地转向，但如果在贴墙状态下直接原地转向，车辆角点可能扫到低墙或高墙，因此不能只检查终点。

### 输入

```text
pose_a
pose_b
motion_type: ROTATE / FORWARD / BACKWARD
semantic layers
vehicle
```

### 输出

```text
valid: true / false
```

### 采样规则

```text
平移：每 0.02~0.05 m 采样一次
旋转：每 3°~5° 采样一次
```

### 伪代码

```text
function swept_motion_collision_check(pose_a, pose_b, motion_type):
    sampled_poses = interpolate_pose(pose_a, pose_b, motion_type)

    for pose in sampled_poses:
        if not is_pose_valid_for_alignment(pose):
            return false

    return true
```

### interpolate_pose() 伪代码

```text
function interpolate_pose(pose_a, pose_b, motion_type):
    if motion_type == ROTATE:
        delta_theta = shortest_angle_diff(theta_b, theta_a)
        num_samples = ceil(abs(delta_theta) / deg_to_rad(5))
        for k in 0..num_samples:
            alpha = k / num_samples
            theta = normalize_angle(theta_a + alpha * delta_theta)
            yield (x_a, y_a, theta)

    else:
        distance = euclidean_distance((x_a, y_a), (x_b, y_b))
        num_samples = ceil(distance / 0.05)
        for k in 0..num_samples:
            alpha = k / num_samples
            x = x_a + alpha * (x_b - x_a)
            y = y_a + alpha * (y_b - y_a)
            theta = theta_a
            yield (x, y, theta)
```

---

## 7. TaskAnalyzer 模块

### 7.1 职责

判断当前任务是否需要跨越低墙。

### 7.2 输入

```text
start_pose
goal_point
free_layer
low_obstacle_layer
high_obstacle_layer
xs, ys
```

### 7.3 输出

```text
task_type:
  NORMAL_NAVIGATION
  LOW_WALL_CROSSING_REQUIRED
  UNREACHABLE
```

### 7.4 最小原型判断方法

对于该固定场景，可以使用几何规则：

```text
如果 start 在西墙内侧，即 start.x > 0
且 goal 在西墙外侧，即 goal.x < -wall_width
则需要跨越西侧低墙。
```

通用一点的版本可以做连通性分析：

1. 严格地图：高墙和低墙都视为 blocked；
2. 宽松地图：只有高墙视为 blocked，低墙暂时视为 passable；
3. 如果严格地图不可达，而宽松地图可达，则说明必须跨越低墙。

### 7.5 伪代码

```text
function analyze_task(start_pose, goal_point, config):
    if start_pose.x > 0.0 and goal_point.x < -config.scene.wall_width:
        return LOW_WALL_CROSSING_REQUIRED

    if start_pose and goal are connected in strict_map:
        return NORMAL_NAVIGATION

    if start_pose and goal are connected in relaxed_map:
        return LOW_WALL_CROSSING_REQUIRED

    return UNREACHABLE
```

---

## 8. LowWallExtractor 模块

### 8.1 职责

从低障碍层中提取可跨越低墙线段。对于本最小场景，可以直接生成西侧低墙段。

### 8.2 输入

```text
low_obstacle_layer
config.scene
```

### 8.3 输出

```text
low_wall_segments = [segment]
```

每个 segment 包含：

```text
segment.name = "west_low_wall"
segment.x_min = -0.2
segment.x_max = 0.0
segment.y_min = 0.0
segment.y_max = 8.0
segment.height = 0.20
segment.tangent = (0, 1)
segment.normal_out = (-1, 0)
segment.normal_in = (1, 0)
segment.crossing_yaw = pi
```

### 8.4 伪代码

```text
function extract_low_wall_segments(config):
    segment = new LowWallSegment()
    segment.name = "west_low_wall"
    segment.x_min = -config.scene.wall_width
    segment.x_max = 0.0
    segment.y_min = 0.0
    segment.y_max = config.scene.inner_length_y
    segment.height = config.scene.west_wall_height
    segment.tangent = (0.0, 1.0)
    segment.normal_out = (-1.0, 0.0)
    segment.normal_in = (1.0, 0.0)
    segment.crossing_yaw = pi

    return [segment]
```

---

## 9. CrossingCandidateGenerator 模块

这是“不指定穿墙点”时最关键的模块。它负责从西侧低墙上自动采样多个候选跨越位置。

---

## 9.1 CrossingCandidate 数据结构

每个候选包括：

```text
candidate.id
candidate.y_cross
candidate.crossing_yaw

candidate.P_align_in = (x_align, y_cross, pi)
candidate.P_cross    = (x_cross, y_cross, pi)
candidate.P_exit_out = (x_exit,  y_cross, pi)

candidate.corridor:
  x_start = x_align
  x_end = x_exit
  y_center = y_cross
  half_width = corridor_half_width

candidate.status:
  VALID / INVALID

candidate.reason_if_invalid
```

建议取值：

```text
x_align = 0.0 + align_distance
x_cross = -wall_width / 2
x_exit  = -wall_width - exit_distance
```

对于默认参数：

```text
x_align = 0.5
x_cross = -0.1
x_exit  = -0.7
```

---

## 9.2 sample_crossing_positions()

### 职责

沿西墙 y 方向采样候选跨越位置。

### 输入

```text
low_wall_segment
config.crossing.candidate_sample_step_y
config.crossing.corner_margin_y
```

### 输出

```text
y_samples = [y0, y1, ..., yn]
```

### 采样范围

为了避免靠近南北高墙，采样范围需要避开角落：

```text
y_start = wall.y_min + corner_margin_y
y_end   = wall.y_max - corner_margin_y
```

默认：

```text
y_start = 0.4
y_end   = 7.6
```

### 伪代码

```text
function sample_crossing_positions(wall_segment, config):
    y_start = wall_segment.y_min + config.crossing.corner_margin_y
    y_end = wall_segment.y_max - config.crossing.corner_margin_y

    y_samples = []
    y = y_start
    while y <= y_end:
        y_samples.append(y)
        y += config.crossing.candidate_sample_step_y

    return y_samples
```

---

## 9.3 build_candidate()

### 职责

对每个 `y_cross` 构造完整跨越候选。

### 输入

```text
y_cross
west_low_wall_segment
config
```

### 输出

```text
CrossingCandidate
```

### 伪代码

```text
function build_candidate(y_cross, wall, config):
    candidate = new CrossingCandidate()

    candidate.y_cross = y_cross
    candidate.crossing_yaw = wall.crossing_yaw

    x_align = wall.x_max + config.crossing.align_distance
    x_cross = (wall.x_min + wall.x_max) / 2
    x_exit = wall.x_min - config.crossing.exit_distance

    candidate.P_align_in = (x_align, y_cross, wall.crossing_yaw)
    candidate.P_cross = (x_cross, y_cross, wall.crossing_yaw)
    candidate.P_exit_out = (x_exit, y_cross, wall.crossing_yaw)

    candidate.corridor.x_start = x_align
    candidate.corridor.x_end = x_exit
    candidate.corridor.y_center = y_cross
    candidate.corridor.half_width = config.crossing.corridor_half_width

    return candidate
```

---

## 9.4 filter_candidates_by_geometry()

### 职责

快速过滤明显不可能的候选，不做完整 lattice 搜索。

### 输入

```text
candidate list
semantic layers
vehicle
config
```

### 输出

```text
valid_candidate_list
```

### 过滤条件

每个候选至少满足：

```text
1. P_align_in 位姿合法，不与高墙/低墙碰撞；
2. P_exit_out 位姿合法，不与高墙碰撞；
3. crossing corridor 不与高墙相交；
4. y_cross 距离南/北高墙足够远；
5. 目标点从 P_exit_out 大体可达，最小原型可先只检查目标在墙外自由区域。
```

注意：

```text
P_exit_out 可以位于西墙外自由区域。
P_align_in 必须位于墙内自由区域。
```

### 伪代码

```text
function filter_candidates_by_geometry(candidates):
    valid_candidates = []

    for c in candidates:
        if not is_pose_valid_for_alignment(c.P_align_in):
            c.status = INVALID
            c.reason = "P_align_in collision"
            continue

        if footprint_overlaps_layer(c.P_exit_out, high_obstacle_layer):
            c.status = INVALID
            c.reason = "P_exit_out high wall collision"
            continue

        if corridor_overlaps_high_obstacle(c.corridor):
            c.status = INVALID
            c.reason = "corridor intersects high obstacle"
            continue

        c.status = VALID
        valid_candidates.append(c)

    return valid_candidates
```

### corridor_overlaps_high_obstacle() 伪代码

```text
function corridor_overlaps_high_obstacle(corridor):
    x_min = min(corridor.x_start, corridor.x_end)
    x_max = max(corridor.x_start, corridor.x_end)
    y_min = corridor.y_center - corridor.half_width
    y_max = corridor.y_center + corridor.half_width

    for each high obstacle cell center (x, y):
        if x_min <= x <= x_max and y_min <= y <= y_max:
            return true

    return false
```

---

## 10. LatticePrimitiveBuilder 模块

该模块构造 SE(2) State Lattice 的运动原语。

由于车辆可以原地转向，最小原型不需要复杂的 Dubins 或 Reeds-Shepp 曲线。可以使用以下原语：

```text
1. ROTATE_LEFT
2. ROTATE_RIGHT
3. FORWARD
4. BACKWARD
```

---

## 10.1 状态离散

连续状态：

```text
pose = (x, y, theta)
```

离散状态：

```text
state = (i, j, k)

其中：
  i = y 对应的 row index
  j = x 对应的 col index
  k = theta bin index
```

角度离散：

```text
theta_k = 2*pi*k / num_theta_bins
k in [0, num_theta_bins - 1]
```

应使用 `normalize_angle()` 将角度保持在 `[-pi, pi)` 或 `[0, 2*pi)`，但内部索引要统一。

---

## 10.2 build_motion_primitives()

### 输入

```text
config.planner
```

### 输出

```text
motion_primitives
```

每个 primitive 包含：

```text
primitive.name
primitive.type
primitive.delta_theta_bin
primitive.step_distance
primitive.cost
primitive.direction
```

### 伪代码

```text
function build_motion_primitives(config):
    primitives = []

    dtheta = 2*pi / config.planner.num_theta_bins

    primitives.append({
        name: "ROTATE_LEFT",
        type: ROTATE,
        delta_theta_bin: +1,
        step_distance: 0.0,
        cost: rotation_cost_multiplier * dtheta,
        direction: NONE
    })

    primitives.append({
        name: "ROTATE_RIGHT",
        type: ROTATE,
        delta_theta_bin: -1,
        step_distance: 0.0,
        cost: rotation_cost_multiplier * dtheta,
        direction: NONE
    })

    primitives.append({
        name: "FORWARD",
        type: TRANSLATE,
        delta_theta_bin: 0,
        step_distance: +step_xy,
        cost: forward_cost * step_xy,
        direction: FORWARD
    })

    if allow_reverse:
        primitives.append({
            name: "BACKWARD",
            type: TRANSLATE,
            delta_theta_bin: 0,
            step_distance: -step_xy,
            cost: reverse_cost_multiplier * step_xy,
            direction: BACKWARD
        })

    return primitives
```

---

## 10.3 apply_primitive()

### 职责

从当前离散状态和原语得到下一状态。

### 输入

```text
current_state = (i, j, k)
primitive
xs, ys
theta_bins
```

### 输出

```text
next_state
pose_a
pose_b
motion_type
```

### 伪代码

```text
function apply_primitive(state, primitive):
    i, j, k = state
    x = xs[j]
    y = ys[i]
    theta = theta_from_bin(k)

    if primitive.type == ROTATE:
        k_next = wrap_theta_bin(k + primitive.delta_theta_bin)
        x_next = x
        y_next = y
        theta_next = theta_from_bin(k_next)

    else if primitive.type == TRANSLATE:
        distance = primitive.step_distance
        x_next = x + distance * cos(theta)
        y_next = y + distance * sin(theta)
        theta_next = theta
        k_next = k

    i_next = y_to_row(y_next)
    j_next = x_to_col(x_next)

    if next index outside map:
        return INVALID

    next_state = (i_next, j_next, k_next)
    pose_a = (x, y, theta)
    pose_b = (xs[j_next], ys[i_next], theta_next)

    return next_state, pose_a, pose_b, primitive.type
```

---

## 11. AlignmentPlanner 模块

这是核心模块，负责解决：

```text
车辆初始贴墙且与墙平行，如何自动找到空间调姿，使车头正对西墙。
```

---

## 11.1 输入

```text
start_pose
valid_crossing_candidates
motion_primitives
semantic layers
vehicle
config
```

---

## 11.2 输出

```text
best_candidate
alignment_path
alignment_cost
```

其中：

```text
alignment_path = [(x0, y0, theta0), ..., P_align_in]
```

---

## 11.3 实现方式

最小原型推荐采用：

```text
对每个 candidate 的 P_align_in 单独运行一次 lattice A*，
选择成功且总代价最低的 candidate。
```

原因：

1. 实现简单；
2. 便于可视化比较不同候选；
3. 候选数量有限，地图也较小。

后续若需要优化，可改为 multi-goal A*。

---

## 11.4 goal 判定

对于某个候选 `P_align_in`，当搜索状态满足：

```text
position_error <= position_goal_tolerance
angle_error <= yaw_goal_tolerance
```

即认为到达目标。

建议：

```text
position_goal_tolerance = 0.10 m
yaw_goal_tolerance = 15°
```

---

## 11.5 heuristic 设计

对单个候选：

```text
h(state) = euclidean_distance((x, y), P_align_in.xy)
         + heading_weight * abs(angle_diff(theta, P_align_in.theta))
```

推荐：

```text
heading_weight = 0.1
```

由于车辆可以原地转向，heading heuristic 不宜太大。

---

## 11.6 lattice_astar()

### 输入

```text
start_pose
goal_pose = candidate.P_align_in
motion_primitives
semantic layers
vehicle
config
```

### 输出

```text
success: true / false
path
cost
```

### A* 节点内容

```text
state = (i, j, k)
g_cost[state]
f_cost[state] = g_cost[state] + heuristic(state)
parent[state] = previous_state
parent_primitive[state] = primitive_name
```

### 伪代码

```text
function lattice_astar(start_pose, goal_pose):
    start_state = pose_to_state(start_pose)
    open_heap = priority queue
    push open_heap with (f=start_h, state=start_state)

    g_cost[start_state] = 0
    parent[start_state] = None

    closed_set = empty set
    iterations = 0

    while open_heap not empty:
        iterations += 1
        if iterations > max_astar_iterations:
            return failure

        current_state = pop lowest f from open_heap

        if current_state in closed_set:
            continue

        closed_set.add(current_state)
        current_pose = state_to_pose(current_state)

        if is_goal_reached(current_pose, goal_pose):
            path = reconstruct_path(current_state, parent)
            return success, path, g_cost[current_state]

        for primitive in motion_primitives:
            result = apply_primitive(current_state, primitive)

            if result is INVALID:
                continue

            next_state, pose_a, pose_b, motion_type = result

            if next_state in closed_set:
                continue

            if not swept_motion_collision_check(pose_a, pose_b, motion_type):
                continue

            transition_cost = primitive.cost

            if primitive changes direction relative to parent primitive:
                transition_cost += direction_change_penalty

            tentative_g = g_cost[current_state] + transition_cost

            if next_state not in g_cost or tentative_g < g_cost[next_state]:
                g_cost[next_state] = tentative_g
                parent[next_state] = current_state
                parent_primitive[next_state] = primitive.name

                f = tentative_g + heuristic(next_state, goal_pose)
                push open_heap with (f, next_state)

    return failure
```

---

## 11.7 plan_to_each_candidate()

### 职责

对所有候选运行 A*，选择最优候选。

### 输入

```text
start_pose
valid_candidates
```

### 输出

```text
best_candidate
best_alignment_path
```

### 候选总代价

推荐总代价：

```text
total_cost = alignment_cost
           + goal_distance_weight * distance(P_exit_out, goal_point)
           + candidate_center_bias
```

其中：

```text
distance(P_exit_out, goal_point)
```

用于偏向选择跨出去后更接近目标的候选。

`candidate_center_bias` 可选，用于避免太靠近南北高墙。

### 伪代码

```text
function plan_to_each_candidate(start_pose, candidates, goal_point):
    best = None
    all_results = []

    for candidate in candidates:
        success, path, cost = lattice_astar(start_pose, candidate.P_align_in)

        if not success:
            candidate.status = INVALID
            candidate.reason = "No alignment path"
            all_results.append(candidate)
            continue

        post_cross_distance = euclidean_distance(candidate.P_exit_out.xy, goal_point)
        total_cost = cost + goal_distance_weight * post_cross_distance

        candidate.alignment_path = path
        candidate.alignment_cost = cost
        candidate.total_cost = total_cost
        candidate.status = VALID

        all_results.append(candidate)

        if best is None or total_cost < best.total_cost:
            best = candidate

    if best is None:
        return failure, all_results

    return success, best, all_results
```

---

## 12. CrossingPlanner 模块

该模块生成从 `P_align_in` 到 `P_exit_out` 的跨越轨迹。

由于最小原型假设车辆可以完美跟踪规划位姿，跨越阶段可以生成一条严格直线轨迹。

---

## 12.1 输入

```text
best_candidate
config.crossing
vehicle
semantic layers
```

---

## 12.2 输出

```text
crossing_path = [(x0, y0, pi), ..., (xN, yN, pi)]
```

---

## 12.3 跨越合法性规则

跨越阶段允许 footprint 与 low_obstacle_layer 重叠，但必须满足：

```text
1. theta 接近 pi；
2. y 接近 candidate.y_cross；
3. 车辆中心位于 crossing corridor 内；
4. 不与 high_obstacle_layer 重叠；
5. 轨迹必须从 P_align_in 单调向西移动到 P_exit_out；
6. 不允许在低墙上转向。
```

在最小实现中，跨越路径可以简单地固定为：

```text
x 从 x_align 递减到 x_exit
y = y_cross
theta = pi
```

---

## 12.4 build_crossing_path()

### 伪代码

```text
function build_crossing_path(candidate, config):
    path = []

    x_start = candidate.P_align_in.x
    x_end = candidate.P_exit_out.x
    y = candidate.y_cross
    theta = candidate.crossing_yaw

    step = config.planner.step_xy

    x = x_start
    while x >= x_end:
        pose = (x, y, theta)

        if footprint_overlaps_layer(pose, high_obstacle_layer):
            return failure

        if abs(angle_diff(theta, pi)) > config.crossing.yaw_cross_threshold:
            return failure

        path.append(pose)
        x -= step

    path.append(candidate.P_exit_out)

    return success, path
```

注意：由于 crossing_path 必然穿过西侧低墙，所以不要在这里使用 `is_pose_valid_for_alignment()`，否则会把低墙 overlap 判为非法。

---

## 13. PostCrossPlanner 模块

该模块负责车辆越过低墙后，从 `P_exit_out` 到最终目标点的路径规划。

---

## 13.1 输入

```text
start_pose = best_candidate.P_exit_out
goal_point
semantic layers
vehicle
config
```

---

## 13.2 输出

```text
post_cross_path
```

---

## 13.3 最小实现建议

由于目标点已经在墙外自由区域，最小原型可以直接生成：

```text
P_exit_out -> goal_point
```

如果目标点与 P_exit_out 之间没有高墙，使用直线即可。

为了保持与 lattice 思路一致，也可以调用同一个 `lattice_astar()`，但需要注意：

```text
post-cross 阶段不应允许再次穿越低墙。
```

因此仍然可以使用 `is_pose_valid_for_alignment()`，也就是低墙和高墙都不可碰。

### 推荐最小版本

在西墙外侧自由区域内，如果 goal 与 P_exit_out 的连线不穿过高墙，则生成：

1. 原地旋转到朝向 goal；
2. 直线前进到 goal；
3. 最终朝向可以不强制。

---

## 13.4 伪代码

```text
function plan_exit_to_goal(P_exit_out, goal_point):
    path = []

    current = P_exit_out
    dx = goal_point.x - current.x
    dy = goal_point.y - current.y
    heading_to_goal = atan2(dy, dx)

    # 先原地转向
    rotate_path = interpolate_rotation(current, heading_to_goal)
    append rotate_path to path

    # 再直线走向目标
    distance = sqrt(dx^2 + dy^2)
    num_steps = ceil(distance / step_xy)

    for k in 1..num_steps:
        alpha = k / num_steps
        x = current.x + alpha * dx
        y = current.y + alpha * dy
        theta = heading_to_goal
        pose = (x, y, theta)

        if footprint_overlaps_layer(pose, high_obstacle_layer):
            return failure

        if footprint_overlaps_layer(pose, low_obstacle_layer):
            return failure

        path.append(pose)

    return success, path
```

---

## 14. TrajectoryAssembler 模块

### 14.1 职责

将三个阶段的路径拼接成完整轨迹。

### 14.2 输入

```text
alignment_path
crossing_path
post_cross_path
```

### 14.3 输出

```text
full_pose_trajectory
phase_labels
```

`phase_labels` 用于可视化不同阶段：

```text
ALIGN
CROSS
POST_CROSS
```

### 14.4 伪代码

```text
function assemble_full_trajectory(alignment_path, crossing_path, post_cross_path):
    full_path = []
    labels = []

    for pose in alignment_path:
        append pose to full_path
        append "ALIGN" to labels

    for pose in crossing_path excluding first pose if duplicate:
        append pose to full_path
        append "CROSS" to labels

    for pose in post_cross_path excluding first pose if duplicate:
        append pose to full_path
        append "POST_CROSS" to labels

    return full_path, labels
```

---

## 15. PerfectTracker 模块

本原型假设车辆可以完美跟踪规划得到的位置和姿态。因此控制器不需要做实时误差反馈，只需把离散位姿轨迹转换成理想速度命令序列。

---

## 15.1 输入

```text
full_pose_trajectory
phase_labels
VelocityConfig
```

---

## 15.2 输出

```text
cmd_vel_sequence = [
  {v, omega, duration, phase},
  ...
]
```

---

## 15.3 转换规则

对相邻两个 pose：

```text
pose_a = (x_a, y_a, theta_a)
pose_b = (x_b, y_b, theta_b)
```

计算：

```text
dxy = sqrt((x_b - x_a)^2 + (y_b - y_a)^2)
dtheta = shortest_angle_diff(theta_b, theta_a)
```

如果：

```text
dxy < small_threshold 且 abs(dtheta) > small_angle_threshold
```

则认为是原地旋转：

```text
v = 0
omega = sign(dtheta) * omega_nominal
duration = abs(dtheta) / omega_nominal
```

如果：

```text
dxy > small_threshold
```

则认为是平移：

```text
phase == CROSS:
  v_abs = v_cross
else:
  v_abs = v_nominal

如果平移方向与车辆朝向一致：
  v = +v_abs
如果平移方向与车辆朝向相反：
  v = -v_abs
omega = 0
 duration = dxy / abs(v)
```

由于 lattice 中的平移动作理论上已经沿着当前 theta 前进或后退，因此这里可以通过位移方向和 `theta_a` 判断正向/反向。

---

## 15.4 伪代码

```text
function trajectory_to_velocity_commands(full_path, labels, config):
    commands = []

    for idx in 0..len(full_path)-2:
        pose_a = full_path[idx]
        pose_b = full_path[idx+1]
        phase = labels[idx]

        dx = pose_b.x - pose_a.x
        dy = pose_b.y - pose_a.y
        dxy = sqrt(dx^2 + dy^2)
        dtheta = angle_diff(pose_b.theta, pose_a.theta)

        if dxy < 1e-4 and abs(dtheta) > 1e-4:
            omega = sign(dtheta) * config.velocity.omega_nominal
            duration = abs(dtheta) / config.velocity.omega_nominal
            commands.append({v: 0.0, omega: omega, duration: duration, phase: phase})
            continue

        if dxy >= 1e-4:
            motion_heading = atan2(dy, dx)
            heading_error_forward = abs(angle_diff(motion_heading, pose_a.theta))
            heading_error_backward = abs(angle_diff(motion_heading, pose_a.theta + pi))

            if phase == "CROSS":
                v_abs = config.velocity.v_cross
            else:
                v_abs = config.velocity.v_nominal

            if heading_error_forward <= heading_error_backward:
                v = +v_abs
            else:
                v = -v_abs

            duration = dxy / v_abs
            commands.append({v: v, omega: 0.0, duration: duration, phase: phase})
            continue

    return commands
```

---

## 16. Visualizer 模块

可视化是最小原型的重要组成部分。开发者应输出静态图和可选动画，证明系统确实完成了：

```text
贴墙平行起步 → 找空间调姿 → 正对西墙 → 跨越低墙 → 到达墙外目标
```

---

## 16.1 静态图内容

至少绘制：

```text
1. 高墙区域：深色或黑色
2. 低墙区域：橙色或黄色
3. 自由区域：白色
4. 起点车辆 footprint
5. 目标点
6. 所有 crossing candidates
7. 最优 P_align_in / P_cross / P_exit_out
8. alignment_path
9. crossing_path
10. post_cross_path
11. 若干沿途车辆 footprint
```

---

## 16.2 plot_map() 伪代码

```text
function plot_map(height_map, xs, ys):
    create figure with equal aspect

    for each cell:
        if high_obstacle_layer[i, j]:
            draw cell as black or dark gray
        else if low_obstacle_layer[i, j]:
            draw cell as orange
        else:
            draw cell as white

    set x/y limits
    set grid
    set labels: x East, y North
```

---

## 16.3 plot_candidates() 伪代码

```text
function plot_candidates(candidates):
    for c in candidates:
        if c.status == VALID:
            draw P_align_in as small blue dot
            draw P_cross as small orange dot
            draw P_exit_out as small green dot
            draw corridor rectangle with light transparent color
        else:
            draw candidate as gray cross
```

---

## 16.4 plot_vehicle_footprint() 伪代码

```text
function plot_vehicle_footprint(pose, style):
    corners = pose_to_footprint_polygon(pose, vehicle)
    draw polygon using corners
    draw heading arrow from center to front direction
```

---

## 16.5 plot_path() 伪代码

```text
function plot_path(path, label, style):
    xs_path = [pose.x for pose in path]
    ys_path = [pose.y for pose in path]
    plot xs_path, ys_path with style and label

    every N poses:
        plot_vehicle_footprint(pose)
```

---

## 16.6 animate_trajectory() 伪代码

```text
function animate_trajectory(full_path):
    plot static map
    initialize vehicle polygon

    for frame index t:
        pose = full_path[t]
        update vehicle polygon corners
        update heading arrow
        update title with phase label

    save as gif or show interactively
```

---

## 17. 主程序流程

### 17.1 输入

```text
start_pose = (0.25, 1.0, pi/2)
goal_point = (-1.2, 4.0)
```

### 17.2 输出

```text
full_pose_trajectory
cmd_vel_sequence
static visualization
optional animation
```

### 17.3 主流程伪代码

```text
function main():
    start_pose = user_defined_or_default_start_pose
    goal_point = user_defined_or_default_goal_point

    config = create_default_config(start_pose, goal_point)

    height_map, xs, ys = build_height_map(config)
    free_layer, low_layer, high_layer = build_semantic_layers(height_map)

    task_type = analyze_task(start_pose, goal_point, config)

    if task_type == NORMAL_NAVIGATION:
        path = plan_normal_navigation(start_pose, goal_point)
        commands = trajectory_to_velocity_commands(path)
        visualize
        return

    if task_type == UNREACHABLE:
        print "Goal unreachable"
        visualize map and goal
        return

    # LOW_WALL_CROSSING_REQUIRED
    low_wall_segments = extract_low_wall_segments(config)
    west_wall = low_wall_segments[0]

    y_samples = sample_crossing_positions(west_wall, config)

    candidates = []
    for y_cross in y_samples:
        c = build_candidate(y_cross, west_wall, config)
        candidates.append(c)

    valid_candidates = filter_candidates_by_geometry(candidates)

    primitives = build_motion_primitives(config)

    success, best_candidate, all_results = plan_to_each_candidate(
        start_pose,
        valid_candidates,
        goal_point
    )

    if not success:
        print "No feasible alignment path to any crossing candidate"
        visualize candidates and failed search info
        return

    success_cross, crossing_path = build_crossing_path(best_candidate, config)

    if not success_cross:
        print "Selected candidate failed crossing path validation"
        return

    success_post, post_cross_path = plan_exit_to_goal(best_candidate.P_exit_out, goal_point)

    if not success_post:
        print "Cannot navigate from wall exit to final goal"
        return

    full_path, labels = assemble_full_trajectory(
        best_candidate.alignment_path,
        crossing_path,
        post_cross_path
    )

    commands = trajectory_to_velocity_commands(full_path, labels, config)

    visualize all:
        map
        candidates
        best candidate
        alignment path
        crossing path
        post-cross path
        vehicle footprints

    print summary:
        selected y_cross
        path length
        number of lattice states expanded
        number of commands
        estimated execution time
```

---

## 18. 关键实现细节与注意事项

### 18.1 调姿阶段低墙必须不可碰

在 `AlignmentPlanner` 中，低墙必须被视为不可碰撞区域。否则车辆可能在尚未正对低墙时侧向压到低墙，违背任务设定。

正确逻辑：

```text
调姿阶段：high wall blocked + low wall blocked
跨越阶段：high wall blocked + selected low wall corridor allowed
墙外导航阶段：high wall blocked + low wall blocked
```

---

### 18.2 原地转向也要做 swept collision check

车辆可以原地转向不代表任何地方都能原地转向。若车辆贴墙太近，原地旋转时角点可能扫到低墙。

因此：

```text
ROTATE primitive 必须检查中间角度的 footprint。
```

这是本任务能否产生合理调姿行为的关键。

---

### 18.3 P_align_in 的距离不要太小

若 `x_align` 太靠近低墙，车辆到达 P_align_in 时车头可能已经覆盖低墙。建议：

```text
align_distance >= vehicle_length / 2 + safety_margin
```

默认：

```text
align_distance = 0.4 + 0.1 = 0.5 m
```

---

### 18.4 候选跨越点不是目标输入，而是系统内部自动生成

用户只给：

```text
goal_point
```

系统内部根据西墙几何和目标方向自动生成多个：

```text
P_align_in / P_cross / P_exit_out
```

然后由 lattice planner 选择最优候选。

---

### 18.5 State Lattice 与 Nav2 Smac State Lattice 的对应关系

本 Python 原型中的对应关系如下：

```text
Nav2 Smac State Lattice 的 state:
  SE(2) pose = x, y, theta

本原型 state:
  grid row, grid col, theta bin

Nav2 Smac State Lattice 的 motion primitives:
  预计算 minimum control set

本原型 motion primitives:
  rotate left/right, forward, backward

Nav2 的 collision checking:
  footprint + costmap

本原型 collision checking:
  矩形 footprint + high/low semantic layers
```

因为车辆允许原地转向，最小原型不需要复杂曲率约束；如果后续车辆不允许原地转向，则需要将 primitive 替换成带最小转弯半径的圆弧或 Reeds-Shepp 类原语。

---

## 19. 建议的调试输出

每次运行建议打印：

```text
Map:
  resolution
  size in cells

Task:
  task_type

Candidates:
  total candidates
  geometry-valid candidates
  lattice-success candidates

Best candidate:
  y_cross
  P_align_in
  P_cross
  P_exit_out
  alignment_cost
  total_cost

A*:
  expanded states
  closed set size
  final path length

Trajectory:
  number of poses
  number of commands
  estimated duration
```

---

## 20. 验收标准

最小原型实现完成后，应满足以下行为：

### 20.1 场景正确

可视化中应能看到：

```text
西侧 20cm 低墙
北/南/东三侧 1m 高墙
车辆初始位于西墙内侧且与墙平行
目标位于西墙外侧
```

### 20.2 自动选择跨越位置

系统不接收人工穿墙点，但应自动显示多个 crossing candidates，并选择其中一个最优候选。

### 20.3 调姿合理

从起点到 `P_align_in` 的路径应满足：

```text
车辆不碰高墙
车辆不碰低墙
如果起点太贴墙，车辆会先移动离墙，再原地/分步转向
最终车头朝西
```

### 20.4 跨越动作正确

跨越阶段应满足：

```text
车辆沿 x 方向向西直行
theta ≈ pi
穿过西侧低墙
不接触北/南/东高墙
不在低墙上转向
```

### 20.5 墙外导航正确

越过低墙后，车辆应继续到达墙外目标点。

### 20.6 输出速度命令

最终应输出一组：

```text
v, omega, duration
```

其中：

```text
原地转向：v = 0, omega != 0
前进/后退：v != 0, omega = 0
跨越阶段：v = v_cross，较低速
```

---

## 21. 推荐文件结构

```text
low_wall_nav_demo/
│
├── main.py
├── config.py
├── map_builder.py
├── geometry.py
├── task_analyzer.py
├── crossing_candidates.py
├── lattice_primitives.py
├── lattice_astar.py
├── crossing_planner.py
├── post_cross_planner.py
├── trajectory.py
├── visualizer.py
└── README.md
```

---

## 22. 最小开发顺序

建议按以下顺序开发，便于逐步验证：

```text
1. 实现地图生成和可视化
2. 实现车辆 footprint 绘制
3. 实现 footprint 与高墙/低墙碰撞检查
4. 实现 crossing candidates 生成和绘制
5. 实现 lattice primitives
6. 实现单目标 lattice A*
7. 对每个 candidate 运行 lattice A* 并选择最优
8. 拼接 crossing_path
9. 拼接 post_cross_path
10. 生成 cmd_vel_sequence
11. 做完整动画
```

---

## 23. 后续可扩展方向

最小原型完成后，可以继续扩展：

```text
1. 将规则从固定西墙推广到任意方向低墙；
2. 将低墙从手工几何定义改为从 height_map 自动提取线段；
3. 将原地转向 primitive 替换为真实车辆运动学 primitive；
4. 将 perfect tracking 替换为 MPPI/NMPC/Pure Pursuit 控制器；
5. 将 Python 原型迁移为 ROS2 Nav2 插件；
6. 将 crossing behavior 写成 Behavior Tree 自定义节点；
7. 将低墙接触规则改为更精细的 front/side/rear footprint zone 检查。
```

---

## 24. 一句话总结

本系统的核心不是让局部规划器临时决定如何跨墙，而是：

```text
自动生成低墙跨越候选
→ 用 SE(2) State Lattice 搜索可行调姿路径
→ 在正对低墙后执行专用直线跨越行为
→ 跨越后恢复普通目标导航
```

这正是解决“贴墙平行起步、找空间调头、正对低墙跨越、目标点在墙外且不给穿墙点”的关键架构。

