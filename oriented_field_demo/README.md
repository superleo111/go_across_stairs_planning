# Oriented Field Demo

这个 demo 用纯 Python 手写一个 4 朝向 SE(2) A*，验证“二维高度图 -> 四方向各向异性代价场 -> 姿态相关搜索”的低墙跨越方案。它不调用 Nav2 planner，也不依赖 `planner_server`；RViz 只负责显示地图、代价场、路径和车辆运动。

## 核心思路

输入是一张二维栅格高度图：

```text
height_map[y, x] = absolute_height
```

每个栅格会生成两类代价：

```text
attribute_cost[x, y]
directional_cost[x, y, direction]
```

其中 `direction` 有四个：

```text
0: EAST
1: NORTH
2: WEST
3: SOUTH
```

搜索状态是：

```text
state = (grid_i, grid_j, dir)
```

动作只有四种：

```text
ROTATE_LEFT
ROTATE_RIGHT
FORWARD
BACKWARD
```

移动边代价为：

```text
motion_cost
+ attribute_cost[next_cell]
+ directional_cost[current_cell, move_direction]
```

高墙是硬障碍，footprint 碰到高墙就非法；低墙不是硬障碍，而是通过高度属性代价和方向梯度代价影响搜索。

## 默认场景

默认场景和低墙跨越任务一致，但西侧低墙加宽为 `0.5m`：

```text
内部空地:  x in [0.0, 5.0], y in [0.0, 8.0]
西侧低墙:  x in [-0.5, 0.0], y in [0.0, 8.0], height = 0.20m
东侧高墙:  x in [5.0, 5.2], y in [0.0, 8.0], height = 1.00m
南北高墙:  覆盖 x in [-0.5, 5.2], height = 1.00m
```

默认起点和目标：

```text
start_pose = (0.25, 1.0, NORTH)
goal_point = (-1.2, 4.0)
resolution = 0.10m
```

## 文件结构

```text
oriented_field_demo/
├── oriented_field_demo/
│   ├── config.py        # 场景、车辆、代价、搜索和可视化参数
│   ├── map_builder.py   # 默认高度图生成
│   ├── cost_field.py    # attribute cost 和四方向 directional cost
│   ├── geometry.py      # footprint 和高墙碰撞检查
│   ├── planner.py       # 4 朝向 SE(2) A*
│   ├── main_offline.py  # 离线验证入口
│   └── ros_node.py      # ROS2/RViz 可视化节点
├── launch/
│   └── demo.launch.py
├── rviz/
│   └── oriented_field_demo.rviz
├── package.xml
└── setup.py
```

## 离线运行

不启动 ROS2，只验证规划是否成功：

```bash
PYTHONPATH=src_mr/oriented_field_demo \
python3 -m oriented_field_demo.main_offline --no-plot
```

生成 matplotlib 图片：

```bash
PYTHONPATH=src_mr/oriented_field_demo \
python3 -m oriented_field_demo.main_offline
```

默认成功输出应包含类似信息：

```text
directional shape: (85, 73, 4)
success: True
path poses: 45
expanded states: 8933
```

## ROS2 + RViz 运行

在 ROS2 workspace 中构建：

```bash
colcon build --packages-select oriented_field_demo
source install/setup.bash
ros2 launch oriented_field_demo demo.launch.py
```

不启动 RViz：

```bash
ros2 launch oriented_field_demo demo.launch.py use_rviz:=false
```

覆盖起点和目标：

```bash
ros2 launch oriented_field_demo demo.launch.py \
  start_x:=0.25 start_y:=1.0 start_dir:=1 \
  goal_x:=-1.2 goal_y:=4.0 \
  resolution:=0.10
```

`start_dir` 取值：

```text
0 EAST
1 NORTH
2 WEST
3 SOUTH
```

## RViz 话题

```text
/oriented_field_demo/height_map              nav_msgs/OccupancyGrid
/oriented_field_demo/path                    nav_msgs/Path
/oriented_field_demo/current_pose            geometry_msgs/PoseStamped
/oriented_field_demo/static_markers          visualization_msgs/MarkerArray
/oriented_field_demo/dynamic_markers         visualization_msgs/MarkerArray
/oriented_field_demo/oriented_field_markers  visualization_msgs/MarkerArray
/tf                                          map -> base_link
```

可视化含义：

- `height_map`：高度图，低墙和高墙按高度映射为灰度。
- `static_markers`：0.5m 宽西侧低墙、其他三面高墙、起点、目标和规划路径。
- `dynamic_markers`：沿路径播放的车辆实体和 footprint。
- `oriented_field_markers`：EAST/NORTH/WEST/SOUTH 四张方向代价热力图，平铺显示在场景右侧。

## 当前局限

这个 demo 是第一版验证工具，不是完整 Nav2 SmacPlanner 复刻：

- 只有 4 个朝向，不是 32 heading bins。
- 动作是栅格前进、后退和 90 度原地转向。
- 方向代价来自相邻格子的高度差，还没有做边缘法向、坡度、粗糙度或轮胎接触建模。
- 低墙不做硬碰撞，只通过代价影响路径选择。

后续可以在这个基础上扩展到 8 方向或 32 heading bins，并把方向代价从高度差升级为 footprint 接触代价。
