# 注意

本文档记录的是第一版 4 朝向 SE(2) A* 方案，已不是当前代码实现。当前实现请以 `README.md` 和 `第二版修改目标.md` 为准：默认 planner 已升级为 16 朝向 Hybrid-A* Lite，并使用 footprint terrain risk、heading-gradient alignment cost 和 turning-on-terrain cost。

# oriented_field_demo 第一版实现总结

这份文档总结 `src_mr/oriented_field_demo` 这个 demo 当前是怎么实现的，重点覆盖输入输出、地图生成、代价设计、碰撞检查、搜索流程和可视化发布。当前代码是一个轻量级 ROS2 Python demo，用于验证：

```text
二维高度图 height_map
  -> 四方向各向异性代价场 C(x, y, direction)
  -> 带朝向的离散 SE(2) A*
  -> 输出可跨越低墙的姿态路径
```

它不调用 Nav2 planner，也不是完整连续曲率 Hybrid-A*。这里的搜索更准确地说是“4 朝向离散 SE(2) A*”：状态包含位置和朝向，动作包含前进、后退、原地左转、原地右转。

## 1. 文件结构和职责

```text
src_mr/oriented_field_demo/
├── README.md
├── readme2.md
├── anisotropic_cost_field_hybrid_astar_demo_spec.md
├── launch/
│   └── demo.launch.py
├── rviz/
│   └── oriented_field_demo.rviz
└── oriented_field_demo/
    ├── config.py
    ├── map_builder.py
    ├── cost_field.py
    ├── geometry.py
    ├── planner.py
    ├── main_offline.py
    └── ros_node.py
```

各文件职责如下：

```text
config.py
  定义方向编号、默认起点/终点、场景尺寸、车辆尺寸、代价参数、搜索参数、可视化参数。

map_builder.py
  根据 Config 生成默认场景的二维高度图 height_map，并可把高度图分为 free / low / high 语义层。

cost_field.py
  从 height_map 生成 attribute_cost_map、directional_cost_map 和 lethal_map。

geometry.py
  提供世界坐标到栅格索引转换、车辆 footprint 多边形计算、高墙碰撞检查、平移扫掠碰撞检查。

planner.py
  实现 4 朝向 SE(2) A*，根据动作类型、footprint 合法性、属性代价和方向代价计算边代价。

main_offline.py
  离线入口，不依赖 ROS2。构图、建代价场、规划，并可保存 matplotlib 汇总图。

ros_node.py
  ROS2 节点入口。运行同一套构图和规划逻辑，并发布 OccupancyGrid、Path、MarkerArray、PoseStamped、TF。

launch/demo.launch.py
  ROS2 launch 文件，声明起点、终点、分辨率、播放速度、是否打开 RViz 等参数。
```

## 2. 坐标、方向和状态定义

### 2.1 坐标系

代码中使用二维平面坐标：

```text
x 轴：向东为正
y 轴：向北为正
z 轴：只在 RViz marker 中表达墙体/车辆高度，规划本身是二维栅格 + 高度属性
```

高度图数组定义为：

```text
height_map[i, j]
i 对应 y 方向索引
j 对应 x 方向索引
ys 从 y_min 到 y_max 递增
xs 从 x_min 到 x_max 递增
```

因此：

```text
i + 1 表示向北，y 增大
i - 1 表示向南，y 减小
j + 1 表示向东，x 增大
j - 1 表示向西，x 减小
```

### 2.2 四个离散方向

方向编号定义在 `config.py`：

```text
EAST  = 0, theta = 0
NORTH = 1, theta = pi / 2
WEST  = 2, theta = pi
SOUTH = 3, theta = -pi / 2
```

方向到栅格增量的映射是：

```text
EAST:  (di=0,  dj=+1)
NORTH: (di=+1, dj=0)
WEST:  (di=0,  dj=-1)
SOUTH: (di=-1, dj=0)
```

### 2.3 搜索状态

搜索状态为：

```text
State = (i, j, direction)
```

其中：

```text
i, j       栅格索引
direction  四个离散朝向之一
```

规划路径输出为世界坐标姿态：

```text
Pose = (x, y, direction)
```

`planner.py` 内部通过：

```text
pose_to_state(pose)
state_to_pose(state)
```

在世界坐标姿态和栅格状态之间转换。

## 3. 输入

这个 demo 有两类入口：离线入口和 ROS2 入口。

### 3.1 离线入口输入

入口：

```bash
PYTHONPATH=src_mr/oriented_field_demo \
python3 -m oriented_field_demo.main_offline
```

支持参数：

```text
--start X Y DIR
  起点姿态。DIR 为 0/1/2/3，分别表示 EAST/NORTH/WEST/SOUTH。

--goal X Y
  目标点，只要求到达目标 xy 附近，不要求目标朝向。

--resolution RESOLUTION
  地图分辨率，默认 0.10 m。

--output OUTPUT
  matplotlib 汇总图输出路径，默认输出到
  oriented_field_demo/oriented_field_result.png。

--no-plot
  只运行规划和打印结果，不保存 matplotlib 图片。
```

默认输入：

```text
start_pose = (0.25, 1.0, NORTH)
goal_point = (-1.2, 4.0)
resolution = 0.10
```

### 3.2 ROS2 入口输入

入口：

```bash
ros2 launch oriented_field_demo demo.launch.py
```

launch 参数：

```text
use_rviz          是否启动 RViz，默认 true
start_x           默认 0.25
start_y           默认 1.0
start_dir         默认 1，即 NORTH
goal_x            默认 -1.2
goal_y            默认 4.0
resolution        默认 0.10
update_rate       动态播放更新频率，默认 20.0 Hz
real_time_factor  路径播放速度倍率，默认 1.0
loop              是否循环播放路径，默认 true
```

示例：

```bash
ros2 launch oriented_field_demo demo.launch.py \
  start_x:=0.25 start_y:=1.0 start_dir:=1 \
  goal_x:=-1.2 goal_y:=4.0 \
  resolution:=0.10
```

### 3.3 程序内部输入数据

核心 planner 的直接输入是：

```text
height_map: 2D numpy array, shape = (H, W)
xs:         1D numpy array, length = W
ys:         1D numpy array, length = H
start_pose: (x, y, direction)
goal_point: (x, y)
config:     Config
```

目前 height_map 不是从外部文件读取，而是在 `map_builder.py` 中根据固定场景参数程序化生成。

## 4. 默认场景和地图生成

默认场景在 `SceneConfig` 中定义：

```text
内部空地:
  x in [0.0, 5.0]
  y in [0.0, 8.0]

西侧低墙:
  x in [-0.5, 0.0]
  y in [0.0, 8.0]
  height = 0.20 m

东侧高墙:
  x in [5.0, 5.2]
  y in [0.0, 8.0]
  height = 1.00 m

南侧高墙:
  x in [-0.5, 5.2]
  y in [-0.2, 0.0]
  height = 1.00 m

北侧高墙:
  x in [-0.5, 5.2]
  y in [8.0, 8.2]
  height = 1.00 m
```

注意当前代码中西侧低墙宽度是 `0.5m`，其他墙宽度是 `0.2m`。

`create_default_config()` 会根据起点、目标和场景自动设置地图边界：

```text
x_min = min(-2.0, goal_x - 0.5)
x_max = inner_width_x + other_wall_width
y_min = min(-other_wall_width, goal_y - 0.5)
y_max = max(inner_length_y + other_wall_width, goal_y + 0.5)
```

默认参数下地图范围约为：

```text
x in [-2.0, 5.2]
y in [-0.2, 8.2]
resolution = 0.10 m
size = 73 x 85 cells
```

`build_height_map(config)` 的输出是：

```text
height_map
xs
ys
```

地图生成逻辑是逐栅格判断当前 `(x, y)` 落在哪个墙体区域内，然后写入对应高度。若多个区域重叠，取最大高度：

```text
height = max(height, wall_height)
```

## 5. 语义层

`map_builder.py` 还提供 `build_semantic_layers()`，可把高度图拆成：

```text
free: height <= 0.05
low:  0.05 < height <= lethal_height_threshold
high: height > lethal_height_threshold
```

默认：

```text
lethal_height_threshold = 0.30 m
```

所以：

```text
0.20 m 西侧低墙属于 low，允许通过，但有代价。
1.00 m 东/南/北高墙属于 high，不允许通过。
```

当前规划主流程实际使用的是 `lethal_map` 和 footprint 碰撞检查；`SemanticLayers` 更像是后续可视化或调试接口。

## 6. 代价场设计

代价场由 `cost_field.py` 的 `build_anisotropic_cost_field(height_map, config)` 构建，输出：

```text
CostField(
  attribute_cost_map: 2D float array, shape = (H, W)
  directional_cost_map: 3D float array, shape = (H, W, 4)
  lethal_map: 2D bool array, shape = (H, W)
)
```

### 6.1 lethal_map

硬障碍判断：

```text
lethal_map[i, j] = height_map[i, j] > lethal_height_threshold
```

默认：

```text
lethal_height_threshold = 0.30
```

高墙高度是 `1.00m`，因此是 lethal。西墙高度是 `0.20m`，因此不是 lethal。

### 6.2 attribute_cost_map

属性代价来自当前格子的绝对高度：

```text
attribute_cost_map[i, j] =
  w_attr * height_map[i, j] / max_crossable_height
```

默认参数：

```text
w_attr = 5.0
max_crossable_height = 0.25
max_attribute_cost = 100.0
```

如果该格子是 lethal：

```text
attribute_cost_map[i, j] = max_attribute_cost
```

直观含义：

```text
格子越高，越不希望车辆进入或停留。
低墙不是硬障碍，但在 attribute_cost 中明显比平地贵。
高墙虽然也有 attribute_cost，但实际会被 lethal_map 和 footprint 检查直接屏蔽。
```

默认西墙高度为 `0.20m`，所以其属性代价约为：

```text
5.0 * 0.20 / 0.25 = 4.0
```

平地属性代价为 `0.0`。

### 6.3 directional_cost_map

方向代价表示“从当前 cell 沿某个方向移动到相邻 cell 时，由高度变化带来的额外代价”。

数组形状：

```text
directional_cost_map[i, j, direction]
```

默认先全部设为 `inf = 1.0e9`，然后只给合法相邻边赋有限值。

对每个非 lethal 当前格子 `(i, j)` 和方向 `direction`：

```text
ni = i + di
nj = j + dj
```

如果相邻格子越界，保持 `inf`。如果相邻格子是 lethal，也保持 `inf`。否则：

```text
dh = abs(height_map[ni, nj] - height_map[i, j])
directional_cost_map[i, j, direction] =
  w_grad * dh / max_crossable_height
```

默认参数：

```text
w_grad = 20.0
max_crossable_height = 0.25
```

从平地跨到 `0.20m` 低墙，或从低墙下到平地：

```text
dh = 0.20
directional_cost = 20.0 * 0.20 / 0.25 = 16.0
```

在同高度区域内移动：

```text
dh = 0.0
directional_cost = 0.0
```

这个设计的效果是：

```text
1. 跨越低墙边缘会付出较高但有限的代价。
2. 高墙方向的边直接是 inf，不会被搜索扩展。
3. 在低墙上沿墙方向移动时，directional_cost 可能为 0，但 attribute_cost 仍然较高，因此不会鼓励长时间贴着低墙行驶。
```

### 6.4 边代价公式

`planner.py` 中平移边的实际代价是：

```text
edge_cost =
  motion
  + attribute_cost_map[next_i, next_j]
  + directional_cost_map[current_i, current_j, move_direction]
```

其中：

```text
motion = w_motion
```

默认：

```text
w_motion = 1.0
```

如果动作是倒车：

```text
motion = w_motion * w_reverse
```

默认：

```text
w_reverse = 1.2
```

如果动作是原地旋转：

```text
edge_cost = w_rotate
```

默认：

```text
w_rotate = 0.5
```

旋转动作不叠加 attribute_cost 或 directional_cost，但旋转后的 pose 仍会做 footprint 高墙碰撞检查。

### 6.5 代价设计的行为倾向

这套代价的主要意图是：

```text
低墙可穿越:
  0.20m 西墙不是 lethal，只要 footprint 不碰高墙，搜索可以穿过去。

高墙不可穿越:
  1.00m 高墙进入 lethal_map，对应方向边为 inf，footprint 碰到高墙也非法。

鼓励姿态调整:
  w_rotate = 0.5，小于移动一步的基础代价 1.0，因此车辆可以比较自然地先原地转向，再跨越。

不鼓励倒车:
  倒车基础 motion 会乘以 w_reverse = 1.2。

不鼓励在低墙上驻留:
  低墙格子的 attribute_cost 较高，即使沿墙方向高度差为 0，也不会长期沿低墙滑行。
```

## 7. 碰撞检查

碰撞检查由 `geometry.py` 的 `CollisionChecker` 完成。当前只把高墙当硬碰撞，不把低墙当硬碰撞。

### 7.1 车辆模型

车辆是一个矩形：

```text
length = 0.8 m
width  = 0.4 m
```

根据 pose：

```text
(x, y, direction)
```

`pose_to_footprint_polygon()` 会生成四个角点。朝向由 `DIR_TO_THETA` 转成 yaw。

### 7.2 pose 合法性

一个 pose 合法需要满足：

```text
1. 车辆中心在地图范围内。
2. footprint 不覆盖 high/lethal cell。
```

对应函数：

```text
is_pose_valid(pose)
```

### 7.3 footprint 与高墙重叠

`footprint_overlaps_high()` 的做法：

```text
1. 根据车辆 footprint 多边形求包围盒。
2. 只遍历包围盒覆盖的栅格。
3. 找出其中 high_layer 为 true 的栅格。
4. 判断这些高墙栅格中心点是否落在车辆有向矩形内部。
5. 只要有一个高墙 cell 中心点落入 footprint，就认为碰撞。
```

这是一个轻量近似，足够用于当前 demo。

### 7.4 平移扫掠检查

对 FORWARD / BACKWARD 这样的平移动作，除了检查 next pose，还会检查从当前 pose 到 next pose 的中间插值：

```text
swept_translation_is_valid(current_pose, next_pose)
```

插值步长：

```text
resolution * 0.5
```

这样可以避免一步移动过程中 footprint 掠过高墙，但终点刚好没碰到的漏检。

## 8. 搜索算法

搜索实现位于 `planner.py` 的 `OrientedFieldPlanner`。

### 8.1 初始化

规划开始时：

```text
1. start_pose -> start_state。
2. 如果起点在地图外，返回失败：start outside map。
3. 如果起点 footprint 碰高墙，返回失败：start pose collides with high wall。
4. open_heap 初始化为起点。
5. parent 记录路径父节点。
6. g_cost 记录从起点到每个状态的累计代价。
7. closed 记录已扩展状态。
8. visited_heatmap 记录每个 cell 被扩展的次数。
```

### 8.2 动作集合

每个状态扩展四种动作：

```text
ROTATE_LEFT
  (i, j, direction) -> (i, j, (direction + 1) % 4)

ROTATE_RIGHT
  (i, j, direction) -> (i, j, (direction - 1) % 4)

FORWARD
  沿当前 direction 前进一步，朝向不变

BACKWARD
  沿当前 direction 的反方向后退一步，朝向不变
```

注意倒车时：

```text
move_direction = (direction + 2) % 4
next_state 的 direction 仍保持原方向
```

也就是说倒车改变位置，不改变车头朝向。

### 8.3 转移合法性

`transition_cost()` 会过滤非法边：

```text
1. next_state 越界 -> inf。
2. next_pose footprint 碰高墙 -> inf。
3. 旋转动作合法 -> 返回 w_rotate。
4. 平移动作如果 next cell 是 lethal -> inf。
5. 平移动作如果 swept translation 碰高墙 -> inf。
6. 平移动作如果 directional_cost 是 inf -> inf。
7. 否则返回 motion + attribute + directional。
```

旋转动作虽然不看 directional_cost，但仍在前面统一检查了 `next_pose` 的 footprint 合法性。因此贴着高墙时，如果旋转后的 footprint 会扫到高墙，这个旋转会被禁止。

### 8.4 启发函数

A* 启发函数只考虑当前位置到目标点的欧氏距离：

```text
h(state) = distance(current_xy, goal_xy) / resolution
```

它不考虑朝向、不考虑墙体、不考虑代价场。这样的启发函数简单、稳定，主要用于引导搜索往目标方向扩展。

### 8.5 目标判定

目标只要求 xy 到达目标点附近，不要求最终朝向：

```text
distance(current_xy, goal_xy) <= goal_xy_tolerance
```

默认：

```text
goal_xy_tolerance = 0.15 m
```

### 8.6 主循环

主循环逻辑：

```text
while open_heap not empty:
  pop f_cost 最小的 state
  如果 state 已在 closed 中，跳过
  加入 closed
  visited_heatmap[i, j] += 1

  如果到达目标:
    reconstruct_path()
    返回 success

  对四个动作生成 neighbor:
    计算 transition_cost
    如果非法，跳过
    tentative_g = g_cost[current] + step_cost
    如果更优:
      更新 g_cost
      更新 parent
      push (tentative_g + heuristic, next_state) 到 open_heap
```

最大迭代数：

```text
max_iterations = 300000
```

失败原因可能是：

```text
start outside map
start pose collides with high wall
iteration limit
open set exhausted
```

## 9. 输出

### 9.1 PlanningResult

核心规划输出类型是：

```text
PlanningResult(
  success: bool,
  path: List[Pose],
  final_cost: float,
  expanded_states: int,
  reason: str,
  visited_heatmap: np.ndarray
)
```

字段含义：

```text
success
  是否规划成功。

path
  成功时的姿态序列，每个元素是 (x, y, direction)。

final_cost
  终点状态的累计 g_cost。

expanded_states
  closed set 大小，也就是实际展开过的离散状态数量。

reason
  失败原因；成功时为空字符串，打印时显示 ok。

visited_heatmap
  2D array，记录每个 cell 被展开的次数。当前主可视化没有发布它，但可用于后续调试搜索覆盖范围。
```

### 9.2 离线命令行输出

运行：

```bash
PYTHONPATH=src_mr/oriented_field_demo \
python3 -m oriented_field_demo.main_offline --no-plot
```

当前默认输出为：

```text
Map:
  resolution: 0.10 m
  size: 73 x 85 cells
  west wall width: 0.50 m
Cost field:
  attribute shape: (85, 73)
  directional shape: (85, 73, 4)
  lethal cells: 443
Planning:
  success: True
  reason: ok
  path poses: 45
  final cost: 95.500
  expanded states: 8933
```

如果不加 `--no-plot`，还会生成 matplotlib 汇总图。默认路径：

```text
src_mr/oriented_field_demo/oriented_field_demo/oriented_field_result.png
```

图中包含：

```text
height_map
attribute_cost
directional EAST
directional NORTH
directional WEST
directional SOUTH
path
```

### 9.3 ROS2 输出话题

ROS2 节点发布：

```text
oriented_field_demo/height_map
  nav_msgs/OccupancyGrid
  高度图，按高度映射到 0-100。

oriented_field_demo/path
  nav_msgs/Path
  规划出的路径姿态序列。

oriented_field_demo/current_pose
  geometry_msgs/PoseStamped
  当前播放到的车辆姿态。

oriented_field_demo/static_markers
  visualization_msgs/MarkerArray
  墙体、起点、目标、规划路径等静态 marker。

oriented_field_demo/dynamic_markers
  visualization_msgs/MarkerArray
  播放中的车辆本体和 footprint。

oriented_field_demo/oriented_field_markers
  visualization_msgs/MarkerArray
  四张方向代价图，以 marker tile 的形式铺在场景右侧。

/tf
  map -> base_link
  当前播放车辆姿态的 TF。
```

### 9.4 RViz marker 含义

静态 marker：

```text
low_wall
  西侧 0.20m 低墙，蓝色半透明 cube。

high_walls
  东、南、北三侧 1.00m 高墙，红色半透明 cube。

start
  起点箭头。

goal
  目标球。

planned_path
  规划路径线。
```

动态 marker：

```text
vehicle
  当前车辆矩形实体。

vehicle_footprint
  当前 footprint 轮廓线。
```

方向代价 marker：

```text
directional_cost
  四张代价图分别显示 EAST / NORTH / WEST / SOUTH 方向的 directional_cost。
  inf 方向不画，有限代价用颜色表达大小。
```

## 10. 当前默认规划会发生什么

默认任务是：

```text
起点在墙内靠西侧，车头朝北：
  (0.25, 1.0, NORTH)

目标在西侧低墙外：
  (-1.2, 4.0)
```

场地的东、南、北三侧是高墙，西侧是可跨越低墙。目标在西墙外，所以搜索若要到达目标，必须穿越西侧低墙。

规划器在搜索时会：

```text
1. 从起点开始扩展 4 朝向状态。
2. 利用较低的旋转代价调整车辆朝向。
3. 选择某个位置以 WEST/EAST 相关移动方向穿越西侧低墙。
4. 穿越低墙边缘时支付 directional_cost。
5. 进入低墙格子时支付 attribute_cost。
6. 避免 footprint 碰到南北高墙。
7. 到达目标 xy 容差内后结束，不要求最终朝向。
```

最终默认规划成功，路径姿态数为 45，累计代价为 95.500，展开状态数为 8933。

## 11. 参数对行为的影响

关键参数位于 `CostConfig` 和 `PlannerConfig`。

```text
w_motion = 1.0
  每次平移的基础代价。

w_attr = 5.0
  高度属性代价权重。越大，越不愿意进入/停留在低墙上。

w_grad = 20.0
  高度差方向代价权重。越大，越不愿意跨越高度突变边缘。

w_rotate = 0.5
  原地旋转代价。越小，越愿意先转向再移动。

w_reverse = 1.2
  倒车基础代价倍率。越大，越不愿意倒车。

lethal_height_threshold = 0.30
  高于该高度的 cell 视为硬障碍。

max_crossable_height = 0.25
  attribute_cost 和 directional_cost 的归一化高度。

goal_xy_tolerance = 0.15
  距离目标点多近算成功。

max_iterations = 300000
  A* 最大弹出迭代次数。
```

常见调参方向：

```text
如果路径喜欢沿低墙走:
  提高 w_attr。

如果路径过于轻易跨越高度边缘:
  提高 w_grad。

如果路径不愿意调整朝向:
  降低 w_rotate。

如果路径倒车太多:
  提高 w_reverse。

如果低墙被当成不可通行:
  检查 west_wall_height 是否超过 lethal_height_threshold。

如果高墙被穿越:
  检查 lethal_height_threshold、lethal_map、footprint 碰撞和 swept_translation_is_valid。
```

## 12. 与完整 Hybrid-A* / Nav2 的差异

当前 demo 的重点是验证“方向相关代价影响姿态搜索”，不是复刻工业级全局规划器。主要简化包括：

```text
1. 只有 4 个朝向，不是 16/32/72 个 heading bins。
2. 动作只有 90 度原地旋转、前进一步、后退一步。
3. 没有连续曲率约束，也没有最小转弯半径。
4. 没有 Dubins / Reeds-Shepp analytic expansion。
5. 启发函数只用欧氏距离，没有 obstacle heuristic。
6. 方向代价只来自相邻格子的绝对高度差，没有使用边缘法向、坡度、粗糙度或轮胎接触模型。
7. 低墙不做硬碰撞，完全由 attribute_cost 和 directional_cost 决定是否值得跨越。
8. 当前 height_map 是程序生成，不是从真实 elevation map 或 costmap 输入。
```

这些简化使代码透明、容易调参，也方便验证代价场是否能驱动车辆主动调整姿态跨越低墙。

## 13. 一次完整数据流

离线和 ROS2 入口的数据流基本相同：

```text
读取参数
  start_pose / goal_point / resolution

create_default_config()
  生成 Config

build_height_map(config)
  生成 height_map, xs, ys

build_anisotropic_cost_field(height_map, config)
  生成 attribute_cost_map, directional_cost_map, lethal_map

OrientedFieldPlanner(height_map, xs, ys, config)
  初始化 cost_field 和 CollisionChecker

planner.plan(start_pose, goal_point)
  执行 4 朝向 SE(2) A*

PlanningResult
  success / path / final_cost / expanded_states / reason / visited_heatmap

main_offline.py
  打印结果，可保存 matplotlib 图

ros_node.py
  发布 height_map、path、marker、current_pose、TF，并按路径播放车辆
```

## 14. 后续可扩展点

这个 demo 适合作为更复杂方案的最小验证基线。后续可以逐步扩展：

```text
1. 把 4 朝向扩展到 8/16/32 heading bins。
2. 用 motion primitives 或 Reeds-Shepp 曲线替代一步栅格移动。
3. 把 directional_cost 从高度差升级为局部坡度、边缘法向、轮胎接触或底盘通过性代价。
4. 把 low wall 是否可通行改成与车辆姿态、速度、轮距、轮胎半径相关的模型。
5. 发布 attribute_cost_map 和 visited_heatmap，增强 RViz 调试能力。
6. 支持从真实 elevation map / occupancy grid / point cloud 构建 height_map。
7. 如果要接 Nav2，可以实现自定义 nav2_core::GlobalPlanner，或在 C++ planner 中增加方向相关 edge cost evaluator。
```
