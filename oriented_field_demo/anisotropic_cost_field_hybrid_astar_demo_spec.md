# 各向异性代价场 + Python Hybrid-A* Demo 技术方案

## 0. 文档目的

本文档描述一个轻量 demo 版本，用于验证如下思想：

> 不再人工生成低墙 crossing portal，而是在每个栅格中存储不同方向的通行代价。Hybrid-A* / SE(2) A* 在扩展节点时，根据车辆当前朝向和移动方向查询该方向代价，从而让车辆自动倾向于以合适方向穿越矮小障碍物。

本 demo 只验证“初始轨迹搜索”，不考虑后端轨迹优化，不考虑真实控制误差，不考虑复杂地形几何分析。

核心简化：

```text
输入：二维栅格高度地图 height_map
每个栅格：
  x, y
  height
  attribute_cost
  directional_cost[4]

搜索状态：
  state = (grid_x, grid_y, theta_index)

方向：
  0: East  / +x
  1: North / +y
  2: West  / -x
  3: South / -y

搜索算法：
  Python 实现的 Hybrid-A* 风格 SE(2) A*
```

注意：这个 demo 不是完整连续曲率 Hybrid-A*，而是一个包含位置和朝向的离散 SE(2) A*。由于车辆可以原地转向，这个简化足够验证“方向代价影响姿态调整和跨越选择”的思路。

---

## 1. 是否能直接接入 ROS2 Foxy 的 SmacPlanner

结论：demo 阶段不建议直接接入 ROS2 Foxy 的 Nav2 SmacPlanner。

原因：

```text
1. ROS2 Foxy 环境中 SmacPlanner 的可用性和安装方式不稳定，不适合作为 demo 的唯一依赖。

2. Nav2 原生 costmap 是二维标量代价 C(x,y)，不是方向相关代价 C(x,y,theta)。

3. SmacPlanner / Hybrid-A* 的边扩展和代价计算在 C++ 插件内部实现。
   如果要在扩展每个 motion primitive 时额外查询 directional_cost，通常需要改 C++ planner plugin，
   或重新实现一个 nav2_core::GlobalPlanner 插件。

4. 用户当前目标是验证算法思想和可视化过程，用 Python 自己写 SE(2) A* 更快、更透明。
```

推荐 demo 路线：

```text
ROS2 Foxy + Python rclpy 节点
  ↓
读取/生成 height_map
  ↓
构建 anisotropic cost field
  ↓
Python Hybrid-A* 风格搜索
  ↓
发布 nav_msgs/Path + visualization_msgs/MarkerArray
  ↓
RViz 或 matplotlib 可视化
```

后续若要迁移到 Nav2：

```text
方案 A：写自定义 nav2_core::GlobalPlanner C++ 插件
方案 B：修改 SmacPlanner 的 edge cost evaluator
方案 C：保留 Python planner，作为独立全局规划器节点输出 Path
```

---

## 2. 场景配置

继续使用之前文档中的固定场景。

### 2.1 坐标系

```text
x 轴：向东为正
y 轴：向北为正

方向编号：
  EAST  = 0, theta = 0
  NORTH = 1, theta = pi/2
  WEST  = 2, theta = pi
  SOUTH = 3, theta = -pi/2
```

### 2.2 场地尺寸

```text
内部空地东西宽：5.0 m
内部空地南北长：8.0 m
围墙宽度：0.2 m

内部空地范围：
  x in [0.0, 5.0]
  y in [0.0, 8.0]
```

### 2.3 墙体高度

```text
西墙：
  x in [-0.2, 0.0]
  y in [0.0, 8.0]
  height = 0.20 m

东墙：
  x in [5.0, 5.2]
  y in [0.0, 8.0]
  height = 1.00 m

南墙：
  x in [-0.2, 5.2]
  y in [-0.2, 0.0]
  height = 1.00 m

北墙：
  x in [-0.2, 5.2]
  y in [8.0, 8.2]
  height = 1.00 m
```

地图需要包含西墙外部区域，例如：

```text
x_min = -2.0
x_max = 5.2
y_min = -0.2
y_max = 8.2
```

### 2.4 车辆参数

```text
车辆为矩形：
  length = 0.8 m
  width  = 0.4 m

车辆可以：
  原地左转
  原地右转
  前进一个栅格
  后退一个栅格
```

### 2.5 默认起点和目标

```text
start_pose = (0.25, 1.0, NORTH)
即：车辆靠近西墙，车身与西墙平行，车头朝北。

goal_point = (-1.2, 4.0)
即：目标点位于西墙外侧。
```

---

## 3. Demo 方案核心思想

### 3.1 普通代价地图的问题

普通二维代价地图只有：

```text
cost = C(x, y)
```

它无法表达：

```text
同一个低墙 cell：
  车头正对它时，应该允许跨越；
  车身平行它时，应该强烈惩罚或禁止。
```

### 3.2 各向异性代价场

本 demo 使用：

```text
cost = C(x, y, direction)
```

由于 demo 只用四个方向，所以每个 cell 存：

```text
cell.x
cell.y
cell.height
cell.attribute_cost
cell.directional_cost[4]
```

其中：

```text
directional_cost[EAST]
directional_cost[NORTH]
directional_cost[WEST]
directional_cost[SOUTH]
```

表示从该 cell 沿对应方向移动到相邻 cell 时，由高度变化带来的额外通行代价。

### 3.3 属性代价

属性代价来自当前 cell 的绝对高度：

```text
attribute_cost = w_attr * normalize(abs(height))
```

直观含义：

```text
越高的区域，越不希望车辆长时间停留或沿着它行驶。
```

这个代价可以防止出现：

```text
车辆进入低墙后沿着墙方向滑行，因为相邻低墙 cell 高度差为 0，梯度代价很低。
```

### 3.4 方向梯度代价

方向梯度代价来自相邻 cell 的高度差。

例如从当前 cell 向西移动：

```text
h_current = height[i, j]
h_next = height[i, j - 1]
height_diff = abs(h_next - h_current)
directional_cost[WEST] = w_grad * normalize(height_diff)
```

可以使用绝对高度差，也可以区分上坡/下坡。

demo 推荐先用绝对高度差：

```text
height_diff = abs(h_next - h_current)
```

原因：

```text
1. 实现简单；
2. 上低墙和下低墙都需要谨慎；
3. 对平台边缘、台阶边缘都能产生代价。
```

### 3.5 lethal 高度

对于高度超过车辆能力的障碍，直接设为不可通行。

```text
if height > lethal_height_threshold:
    cell is lethal
```

建议：

```text
lethal_height_threshold = 0.30 m 或 0.25 m
```

在本场景中：

```text
1.00 m 高墙：lethal
0.20 m 西墙：非 lethal，但代价较高
```

---

## 4. 代价设计

### 4.1 每条边的总代价

搜索从当前状态扩展到下一状态时，边代价为：

```text
edge_cost = motion_cost
          + attribute_cost(next_cell)
          + directional_cost(current_cell, move_direction)
          + rotation_cost_or_reverse_penalty
          + footprint_collision_penalty
```

其中：

```text
motion_cost:
  普通移动距离代价，例如 1.0

attribute_cost:
  下一 cell 的绝对高度代价

directional_cost:
  当前 cell 沿当前移动方向的高度梯度代价

rotation_cost:
  原地转向代价

reverse_penalty:
  倒车代价

footprint_collision_penalty:
  如果 footprint 碰到高墙，则直接非法
```

### 4.2 推荐参数

```text
w_attr = 5.0
w_grad = 20.0
w_rotate = 0.5
w_reverse = 1.2
w_low_residence = 3.0
lethal_height_threshold = 0.30
max_allowed_height = 0.25
```

说明：

```text
w_grad 越大，越不愿意跨越高度突变；
w_attr 越大，越不愿意停留在高处或墙体上；
w_rotate 越小，越鼓励车辆通过原地转向调整姿态；
w_reverse 越大，越不鼓励倒车；
lethal_height_threshold 用于屏蔽 1m 高墙。
```

### 4.3 对西墙跨越的影响

从墙内向西跨越西墙时：

```text
free cell height = 0.0
west wall height = 0.2
height_diff = 0.2
```

因此会产生较高但非 lethal 的跨越代价。

如果目标在墙外，规划器会在“绕不过去”和“跨越低墙”之间选择跨越。

如果车辆试图沿低墙方向行驶：

```text
相邻低墙 cell 高度差可能为 0
但 attribute_cost 较高
所以不会长期沿低墙行驶
```

---

## 5. 搜索算法选择

### 5.1 为什么不用普通 A*

普通 A* 的状态是：

```text
state = (x, y)
```

它不知道车辆朝向，也无法输出“先转向再跨越”的姿态序列。

### 5.2 Demo 使用的 Hybrid-A* 风格 SE(2) A*

本 demo 使用：

```text
state = (i, j, theta_index)
```

其中：

```text
i, j：栅格索引
theta_index：四方向之一
```

动作原语：

```text
1. ROTATE_LEFT：原地左转 90°
2. ROTATE_RIGHT：原地右转 90°
3. FORWARD：沿当前朝向前进一个 cell
4. BACKWARD：沿当前朝向后退一个 cell
```

这不是连续曲率 Hybrid-A*，但它已经包含 Hybrid-A* / State Lattice 的关键思想：

```text
节点包含姿态；
边不是八邻域，而是车辆可执行动作；
拓展边时使用方向相关代价。
```

---

## 6. 程序模块划分

建议 ROS2 Python 包结构：

```text
anisotropic_hybrid_astar_demo/
│
├── package.xml
├── setup.py
├── resource/
│   └── anisotropic_hybrid_astar_demo
├── anisotropic_hybrid_astar_demo/
│   ├── __init__.py
│   ├── config.py
│   ├── map_builder.py
│   ├── cost_field.py
│   ├── geometry.py
│   ├── planner.py
│   ├── visualizer.py
│   ├── ros_node.py
│   └── main_offline.py
└── launch/
    └── demo.launch.py
```

支持两种运行方式：

```text
1. Offline：直接运行 main_offline.py，用 matplotlib 展示完整过程。
2. ROS2：运行 ros_node.py，发布 Path、MarkerArray、OccupancyGrid，在 RViz 中展示。
```

---

# 7. config.py

## 7.1 职责

保存所有参数。

## 7.2 输出

```text
Config 对象
```

## 7.3 伪代码

```text
class Config:
    # map
    resolution = 0.10
    x_min = -2.0
    x_max = 5.2
    y_min = -0.2
    y_max = 8.2

    # scene
    inner_width_x = 5.0
    inner_length_y = 8.0
    wall_width = 0.2
    west_wall_height = 0.20
    other_wall_height = 1.00

    # vehicle
    vehicle_length = 0.8
    vehicle_width = 0.4

    # directions
    EAST = 0
    NORTH = 1
    WEST = 2
    SOUTH = 3
    num_dirs = 4

    dir_to_theta = {
        EAST: 0.0,
        NORTH: pi / 2,
        WEST: pi,
        SOUTH: -pi / 2
    }

    dir_to_delta = {
        EAST:  (0, +1),   # row delta, col delta，具体根据数组定义调整
        NORTH: (+1, 0),
        WEST:  (0, -1),
        SOUTH: (-1, 0)
    }

    # start and goal
    start_pose = (0.25, 1.0, NORTH)
    goal_point = (-1.2, 4.0)

    # costs
    w_attr = 5.0
    w_grad = 20.0
    w_rotate = 0.5
    w_reverse = 1.2
    w_motion = 1.0

    lethal_height_threshold = 0.30
    max_crossable_height = 0.25

    # planner
    max_iterations = 300000
    goal_xy_tolerance = 0.15
```

注意：数组 row 与 y 方向的正负关系实现时要统一。建议 `ys` 从 `y_min` 到 `y_max` 递增，则：

```text
row + 1 表示 y 增大，即向北
row - 1 表示 y 减小，即向南
```

---

# 8. map_builder.py

## 8.1 职责

生成固定场景的高度图。

## 8.2 输入

```text
Config
```

## 8.3 输出

```text
height_map: 2D array
xs: 1D array
eys: 1D array
```

## 8.4 伪代码

```text
function build_height_map(config):
    xs = arange(config.x_min, config.x_max + res, res)
    ys = arange(config.y_min, config.y_max + res, res)

    height_map = zeros((len(ys), len(xs)))

    for i in range(len(ys)):
        y = ys[i]
        for j in range(len(xs)):
            x = xs[j]
            h = 0.0

            # west low wall
            if -wall_width <= x <= 0.0 and 0.0 <= y <= inner_length_y:
                h = max(h, west_wall_height)

            # east high wall
            if inner_width_x <= x <= inner_width_x + wall_width and 0.0 <= y <= inner_length_y:
                h = max(h, other_wall_height)

            # south high wall
            if -wall_width <= x <= inner_width_x + wall_width and -wall_width <= y <= 0.0:
                h = max(h, other_wall_height)

            # north high wall
            if -wall_width <= x <= inner_width_x + wall_width and inner_length_y <= y <= inner_length_y + wall_width:
                h = max(h, other_wall_height)

            height_map[i, j] = h

    return height_map, xs, ys
```

---

# 9. cost_field.py

## 9.1 职责

直接从 `height_map` 构建各向异性代价场，不做复杂地形几何分析。

## 9.2 输入

```text
height_map
xs
ys
Config
```

## 9.3 输出

```text
attribute_cost_map: 2D array
 directional_cost_map: 3D array, shape = [H, W, 4]
lethal_map: 2D bool array
```

## 9.4 属性代价计算

```text
attribute_cost[i,j] = w_attr * height_map[i,j] / max_crossable_height
```

若：

```text
height_map[i,j] > lethal_height_threshold
```

则该 cell 是 lethal。

## 9.5 方向梯度代价计算

对于每个 cell，每个方向 d：

```text
neighbor = cell + direction_delta[d]

if neighbor outside map:
    directional_cost[i,j,d] = INF

else:
    h0 = height_map[i,j]
    h1 = height_map[neighbor]
    dh = abs(h1 - h0)
    directional_cost[i,j,d] = w_grad * dh / max_crossable_height
```

若邻居高度超过 lethal 阈值，则该方向不可走：

```text
if h1 > lethal_height_threshold:
    directional_cost[i,j,d] = INF
```

## 9.6 伪代码

```text
function build_anisotropic_cost_field(height_map, config):
    H, W = height_map.shape

    attribute_cost = zeros(H, W)
    directional_cost = zeros(H, W, 4)
    lethal_map = zeros_bool(H, W)

    for i in range(H):
        for j in range(W):
            h = height_map[i, j]

            if h > config.lethal_height_threshold:
                lethal_map[i, j] = true
                attribute_cost[i, j] = INF
            else:
                attribute_cost[i, j] = config.w_attr * h / config.max_crossable_height

    for i in range(H):
        for j in range(W):
            for d in [EAST, NORTH, WEST, SOUTH]:
                di, dj = direction_delta[d]
                ni = i + di
                nj = j + dj

                if ni or nj outside map:
                    directional_cost[i, j, d] = INF
                    continue

                if lethal_map[ni, nj]:
                    directional_cost[i, j, d] = INF
                    continue

                h0 = height_map[i, j]
                h1 = height_map[ni, nj]
                dh = abs(h1 - h0)

                directional_cost[i, j, d] = config.w_grad * dh / config.max_crossable_height

    return attribute_cost, directional_cost, lethal_map
```

---

# 10. geometry.py

## 10.1 职责

提供车辆 footprint 计算和碰撞检查。

## 10.2 输入

```text
pose = (x, y, dir_index)
vehicle_length
vehicle_width
height_map / lethal_map
xs, ys
```

## 10.3 输出

```text
footprint polygon
collision true/false
```

## 10.4 车辆 footprint

车辆方向只取四个方向。仍然可以按矩形 footprint 检查。

## 10.5 伪代码：pose_to_footprint_polygon

```text
function pose_to_footprint_polygon(x, y, dir_index, config):
    theta = dir_to_theta[dir_index]
    L2 = vehicle_length / 2
    W2 = vehicle_width / 2

    local_corners = [
        (+L2, +W2),
        (+L2, -W2),
        (-L2, -W2),
        (-L2, +W2)
    ]

    world = []
    for lx, ly in local_corners:
        wx = x + lx*cos(theta) - ly*sin(theta)
        wy = y + lx*sin(theta) + ly*cos(theta)
        world.append((wx, wy))

    return world
```

## 10.6 伪代码：footprint_collides_lethal

```text
function footprint_collides_lethal(x, y, dir_index, lethal_map, xs, ys, config):
    polygon = pose_to_footprint_polygon(x, y, dir_index, config)
    bbox = bounding_box(polygon)

    index_range = cells_overlapping_bbox(bbox)

    for each cell (i,j) in index_range:
        if lethal_map[i,j] == false:
            continue

        px = xs[j]
        py = ys[i]

        if point_inside_vehicle_rect(px, py, x, y, dir_index):
            return true

    return false
```

### 10.7 是否需要低墙 footprint 碰撞检查

demo 第一版可以只检查 lethal 高墙，不把 0.2m 低墙当硬碰撞。

原因：

```text
低墙是否应该穿越，由 attribute_cost 和 directional_cost 影响。
```

如果后续发现车辆喜欢沿着低墙走，可以增强规则：

```text
if footprint 覆盖低墙 cell 且车辆移动方向不是跨越方向:
    增加 high penalty
```

但第一版先不做，保持简单。

---

# 11. planner.py

## 11.1 职责

实现 Hybrid-A* 风格 SE(2) A* 搜索。

## 11.2 输入

```text
start_pose = (x, y, dir_index)
goal_point = (x, y)
height_map
attribute_cost_map
directional_cost_map
lethal_map
xs, ys
Config
```

## 11.3 输出

```text
path: list of poses [(x, y, dir_index), ...]
search_debug:
  expanded_states
  visited_states
  final_cost
```

## 11.4 状态定义

```text
state = (i, j, dir_index)
```

其中：

```text
i: row index
j: col index
dir_index: EAST / NORTH / WEST / SOUTH
```

## 11.5 动作定义

```text
Action ROTATE_LEFT:
  next_dir = (dir + 1) mod 4
  next_i = i
  next_j = j

Action ROTATE_RIGHT:
  next_dir = (dir - 1) mod 4
  next_i = i
  next_j = j

Action FORWARD:
  move_dir = dir
  next_cell = current_cell + delta[move_dir]
  next_dir = dir

Action BACKWARD:
  move_dir = opposite(dir)
  next_cell = current_cell + delta[move_dir]
  next_dir = dir
```

注意：倒车时车辆朝向不变，只是移动方向与车头方向相反。

## 11.6 转移代价

### 原地旋转代价

```text
cost_rotate = w_rotate
```

但旋转后的 footprint 不能碰 lethal 高墙。

### 前进代价

```text
cost_forward = w_motion
             + attribute_cost[next_i, next_j]
             + directional_cost[i, j, move_dir]
```

### 后退代价

```text
cost_backward = w_reverse * w_motion
              + attribute_cost[next_i, next_j]
              + directional_cost[i, j, move_dir]
```

## 11.7 启发函数

使用简单欧氏距离：

```text
h = distance(current_xy, goal_xy) / resolution
```

可以额外加一个小的方向项，但第一版不需要。

## 11.8 终止条件

只要求到达目标点附近，不要求最终朝向：

```text
if distance(current_xy, goal_xy) < goal_xy_tolerance:
    success
```

## 11.9 伪代码：plan()

```text
function plan(start_pose, goal_point):
    start_state = pose_to_state(start_pose)

    open_heap = priority queue
    g_score = dict with default INF
    parent = dict
    parent_action = dict
    visited = set

    g_score[start_state] = 0
    f0 = heuristic(start_state, goal_point)
    push(open_heap, (f0, start_state))

    iterations = 0

    while open_heap not empty:
        iterations += 1
        if iterations > max_iterations:
            return failure

        f, current = pop_min(open_heap)

        if current in visited:
            continue

        visited.add(current)

        if is_goal_reached(current, goal_point):
            path = reconstruct_path(current, parent)
            return success, path, debug_info

        for action in [ROTATE_LEFT, ROTATE_RIGHT, FORWARD, BACKWARD]:
            result = apply_action(current, action)

            if result invalid:
                continue

            next_state, move_dir = result

            if next_state in visited:
                continue

            if not is_state_valid(next_state):
                continue

            transition_cost = compute_transition_cost(current, next_state, action, move_dir)

            if transition_cost is INF:
                continue

            tentative_g = g_score[current] + transition_cost

            if tentative_g < g_score[next_state]:
                g_score[next_state] = tentative_g
                parent[next_state] = current
                parent_action[next_state] = action

                f_next = tentative_g + heuristic(next_state, goal_point)
                push(open_heap, (f_next, next_state))

    return failure
```

## 11.10 伪代码：apply_action()

```text
function apply_action(state, action):
    i, j, dir = state

    if action == ROTATE_LEFT:
        next_dir = (dir + 1) mod 4
        return (i, j, next_dir), NONE

    if action == ROTATE_RIGHT:
        next_dir = (dir - 1) mod 4
        return (i, j, next_dir), NONE

    if action == FORWARD:
        move_dir = dir
        di, dj = delta[move_dir]
        return (i + di, j + dj, dir), move_dir

    if action == BACKWARD:
        move_dir = opposite(dir)
        di, dj = delta[move_dir]
        return (i + di, j + dj, dir), move_dir
```

## 11.11 伪代码：compute_transition_cost()

```text
function compute_transition_cost(current, next_state, action, move_dir):
    i, j, dir = current
    ni, nj, ndir = next_state

    if action is ROTATE_LEFT or ROTATE_RIGHT:
        if footprint_collides_lethal(next_state):
            return INF
        return config.w_rotate

    if next cell outside map:
        return INF

    if lethal_map[ni, nj]:
        return INF

    if footprint_collides_lethal(next_state):
        return INF

    attr = attribute_cost[ni, nj]
    grad = directional_cost[i, j, move_dir]

    if grad is INF:
        return INF

    if action == FORWARD:
        return config.w_motion + attr + grad

    if action == BACKWARD:
        return config.w_reverse * config.w_motion + attr + grad
```

---

# 12. visualizer.py

## 12.1 职责

可视化地图、方向代价场、搜索结果和车辆姿态。

## 12.2 可视化内容

### 必须显示

```text
1. height_map
2. attribute_cost_map
3. directional_cost_map 的四个方向子图
4. 起点车辆 footprint
5. 目标点
6. 搜索得到的路径
7. 路径上若干车辆 footprint
8. expanded states，可选
```

### 建议图像

```text
Figure 1: Height map
Figure 2: Attribute cost map
Figure 3: Directional cost map: EAST / NORTH / WEST / SOUTH
Figure 4: Final path with vehicle footprints
Figure 5: Search expanded states heatmap
```

## 12.3 伪代码：plot_height_map()

```text
function plot_height_map(height_map, xs, ys):
    imshow height_map with extent=[x_min,x_max,y_min,y_max]
    colorbar label = height
    plot start
    plot goal
    axis equal
```

## 12.4 伪代码：plot_directional_costs()

```text
function plot_directional_costs(directional_cost):
    for d in [EAST, NORTH, WEST, SOUTH]:
        subplot
        imshow directional_cost[:,:,d]
        title = direction name
        colorbar
```

## 12.5 伪代码：plot_path()

```text
function plot_path(height_map, path):
    plot height_map as background

    path_x = []
    path_y = []

    for state in path:
        x, y, dir = state_to_pose(state)
        path_x.append(x)
        path_y.append(y)

    plot path_x, path_y as line

    every N states:
        draw vehicle footprint
        draw heading arrow

    draw start footprint
    draw goal point
    axis equal
```

---

# 13. ros_node.py

## 13.1 职责

在 ROS2 Foxy 中运行 demo，并发布可视化消息。

## 13.2 节点名称

```text
anisotropic_hybrid_astar_node
```

## 13.3 发布话题

```text
/anisotropic_demo/height_map        nav_msgs/OccupancyGrid
/anisotropic_demo/attribute_cost    nav_msgs/OccupancyGrid
/anisotropic_demo/path              nav_msgs/Path
/anisotropic_demo/markers           visualization_msgs/MarkerArray
```

## 13.4 输入

第一版可以不订阅外部话题，直接使用配置中的固定场景。

后续可扩展订阅：

```text
/goal_pose geometry_msgs/PoseStamped
```

## 13.5 输出

```text
Path 消息：用于显示规划路径
MarkerArray：用于显示车辆 footprint、方向箭头、目标点、起点等
OccupancyGrid：用于显示 height/cost map
```

## 13.6 伪代码

```text
class AnisotropicHybridAstarNode(Node):
    def __init__(self):
        create publishers
        load config

        height_map, xs, ys = build_height_map(config)
        attr_cost, dir_cost, lethal = build_anisotropic_cost_field(height_map, config)

        success, path, debug = plan(start_pose, goal_point)

        publish height_map occupancy grid
        publish attribute_cost occupancy grid
        publish path
        publish marker array

        optionally save matplotlib figures

    def publish_path(path):
        msg = nav_msgs/Path()
        msg.header.frame_id = "map"

        for pose in path:
            pose_stamped = PoseStamped()
            pose_stamped.pose.position.x = x
            pose_stamped.pose.position.y = y
            pose_stamped.pose.orientation = quaternion_from_yaw(theta)
            append to msg.poses

        path_pub.publish(msg)

    def publish_markers(path):
        markers = MarkerArray()

        add start vehicle footprint marker
        add goal sphere marker
        add path footprint markers every N states
        add heading arrows every N states

        marker_pub.publish(markers)
```

---

# 14. main_offline.py

## 14.1 职责

不依赖 ROS2，直接运行完整流程并用 matplotlib 可视化。

## 14.2 伪代码

```text
function main():
    config = Config()

    height_map, xs, ys = build_height_map(config)

    attr_cost, dir_cost, lethal_map = build_anisotropic_cost_field(
        height_map,
        config
    )

    success, path, debug = plan(
        start_pose=config.start_pose,
        goal_point=config.goal_point,
        attr_cost=attr_cost,
        dir_cost=dir_cost,
        lethal_map=lethal_map,
        xs=xs,
        ys=ys,
        config=config
    )

    if not success:
        print("Planning failed")
        plot_height_map()
        plot_directional_costs()
        plot_expanded_states(debug)
        return

    print("Planning success")
    print("path length:", len(path))
    print("expanded states:", debug.expanded_count)
    print("final cost:", debug.final_cost)

    plot_height_map()
    plot_attribute_cost()
    plot_directional_costs()
    plot_path(height_map, path)
    plot_expanded_states(debug)

    show all figures
```

---

# 15. Demo 流程总览

完整流程：

```text
1. 生成固定四面墙高度图

2. 根据绝对高度生成 attribute_cost：
     高度越高，属性代价越高
     高度超过阈值，lethal

3. 根据相邻格子高度差生成 directional_cost[4]：
     向东移动的高度差代价
     向北移动的高度差代价
     向西移动的高度差代价
     向南移动的高度差代价

4. 使用 state = (i, j, direction) 搜索：
     原地左转
     原地右转
     前进
     后退

5. 扩展移动节点时：
     edge_cost = motion + attribute + directional gradient

6. 扩展转向节点时：
     edge_cost = rotation cost

7. footprint 碰到 1m 高墙则非法

8. 搜索直到车辆中心到达 goal 附近

9. 输出路径和可视化
```

---

# 16. 关键注意事项

## 16.1 用相邻高度差作为方向代价是可以的

对于 demo，可以直接用：

```text
directional_cost = abs(height[next] - height[current])
```

它简单、直观，能表达：

```text
高度突变区域代价高；
平坦区域代价低。
```

但它不是完整的“方向可通行性”。它表达的是：

```text
沿某个方向移动时的高度变化代价。
```

不是：

```text
车辆以某个姿态放在这个位置时的接触风险。
```

所以 demo 可以用它验证思想，但后续要增强到 footprint 接触代价。

## 16.2 只用高度差会有一个问题

低墙内部沿墙方向高度不变：

```text
height_diff = 0
```

如果只看梯度，车辆可能觉得沿低墙方向移动很便宜。

因此必须加入：

```text
attribute_cost = absolute height cost
```

也就是你提出的第二个代价。

## 16.3 为什么不用地形几何分析

demo 可以去掉地形几何分析。

当前 demo 的代价场直接由高度图得到：

```text
height_map
  → attribute_cost
  → directional_cost[4]
```

后续如果要做论文增强，再加入：

```text
edge normal
platform detection
slope
roughness
footprint contact zone
```

## 16.4 这个 demo 里跨越方向不是强规则

和之前 portal 方案不同，这里不会明确生成“必须在某个 y 跨越”。

规划器会根据代价自己选择路径。

对于目标在西墙外的场景：

```text
北/南/东高墙 lethal
西墙非 lethal 但有高度代价
```

所以规划器最终只能选择穿越西墙，并倾向于用代价较低的方式穿越。

## 16.5 如果结果没有体现“调整姿态”，怎么办

由于本 demo 的方向代价只依赖移动方向，不严格依赖车辆 footprint 接触，可能出现路径能跨墙但姿态调整不明显。

可以按以下顺序增强：

```text
增强 1：提高 w_attr，避免沿低墙驻留
增强 2：提高 w_grad，让跨越边缘的代价更明显
增强 3：加入 heading_alignment_bonus：
       当 move_dir 与车辆朝向一致且跨越低墙时，代价降低；
       当倒车或侧向靠近低墙时，代价升高。
增强 4：加入低墙 footprint 侧向接触惩罚
```

最小增强项建议加入：

```text
如果 next cell 是低墙，且 action == BACKWARD：
    增加 crossing_reverse_penalty
```

这样鼓励车辆正向跨越，而不是倒车跨越。

---

# 17. 验收标准

demo 成功后应能看到：

```text
1. height_map 中西墙为 0.2m，其他三面墙为 1.0m；
2. attribute_cost 中西墙代价高于平地，低于高墙；
3. directional_cost 四张图中，穿越墙体边缘方向代价高；
4. 搜索路径从墙内起点出发，到达墙外目标点；
5. 路径不会穿越 1m 高墙；
6. 路径可能穿越 0.2m 西墙；
7. 输出 expanded states 和最终路径；
8. RViz 或 matplotlib 能显示完整过程。
```

---

# 18. 预期局限

这个 demo 的目标是快速验证“方向代价场 + SE(2) 搜索”的可行性，因此存在以下局限：

```text
1. 只有四个方向，不是连续 Hybrid-A*；
2. 方向代价只来自相邻高度差，没有真正计算边缘法向；
3. 属性代价使用绝对高度，平台顶部会被统一惩罚；
4. 没有区分车头接触、侧边接触、后轮接触；
5. 没有真实轨迹优化；
6. 没有接入 Nav2 SmacPlanner 内部边代价函数。
```

但它适合作为第一版 demo，因为实现简单、可视化直观、便于后续扩展。

---

# 19. 后续升级方向

demo 跑通后，建议按以下顺序升级：

```text
1. 四方向扩展到八方向；
2. directional_cost 从相邻高度差升级为局部坡度/边缘法向；
3. 加入 footprint 前/侧/后区域接触代价；
4. 将属性代价从绝对高度改为 terrain_class 代价；
5. 将离散四方向 SE(2) A* 升级为 16/32 heading bins 的 Hybrid-A*；
6. 将 Python planner 封装为 ROS2 action/service；
7. 后续再考虑 C++ Nav2 planner plugin。
```

---

# 20. 一句话总结

本 demo 的核心是：

```text
height_map
  → 每个 cell 的绝对高度属性代价
  → 每个 cell 四个方向的高度梯度代价
  → SE(2) A* 在扩展节点时根据移动方向加额外代价
  → 得到一条能穿越低墙且避开高墙的初始姿态路径
```

这是一个轻量、可实现、可可视化的各向异性代价场规划 demo。

