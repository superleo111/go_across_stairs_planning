# Oriented Field Demo

这个 demo 用纯 Python 实现一个 16 朝向 Hybrid-A* Lite，验证“二维高度图 -> footprint 地形风险积分 -> 连续姿态搜索”的低墙跨越方案。它不调用 Nav2 planner，也不依赖 `planner_server`；RViz 只负责显示地图、代价层、路径和车辆运动。

## 核心思路

输入是一张二维栅格高度图：

```text
height_map[y, x] = absolute_height
```

第二版只把超过车辆能力的高墙作为硬约束：

```text
height > lethal_height_threshold
```

低墙、台阶边缘、平台边缘和斜坡边缘不再被禁止接触，而是转成软代价：

```text
height_cost
gradient_x / gradient_y / gradient_mag
slope_cost
terrain_risk
heading-gradient alignment cost
turning-on-terrain cost
```

搜索状态保存连续 pose：

```text
pose = (x, y, theta)
```

哈希和判重时离散为：

```text
state_key = (grid_i, grid_j, theta_bin)
theta_bins = 16
theta_step = 22.5 deg
```

动作原语包括：

```text
FORWARD_STRAIGHT
FORWARD_LEFT
FORWARD_RIGHT
BACKWARD_STRAIGHT
BACKWARD_LEFT
BACKWARD_RIGHT
ROTATE_LEFT_SMALL
ROTATE_RIGHT_SMALL
```

每条 motion primitive 会采样多个 pose。采样点如果 footprint 覆盖高墙，边非法；如果覆盖低墙或边缘，只累加 footprint 下的 terrain risk、姿态-梯度对齐代价和地形相关转向代价。

## 默认场景

默认场景和低墙跨越任务一致，西侧低墙宽 `0.5m`：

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

`start_dir` 仍然用四方向枚举作为外部参数：

```text
0 EAST
1 NORTH
2 WEST
3 SOUTH
```

内部会转换成连续 yaw。

## 文件结构

```text
oriented_field_demo/
├── oriented_field_demo/
│   ├── config.py        # 场景、车辆、代价、搜索和可视化参数
│   ├── map_builder.py   # 默认高度图生成
│   ├── cost_field.py    # 高度、梯度、坡度和 terrain risk 代价层
│   ├── geometry.py      # footprint 高墙碰撞检查和 terrain risk 查询
│   ├── planner.py       # 16 朝向 Hybrid-A* Lite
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

## RViz 话题

```text
/oriented_field_demo/height_map              nav_msgs/OccupancyGrid
/oriented_field_demo/path                    nav_msgs/Path
/oriented_field_demo/current_pose            geometry_msgs/PoseStamped
/oriented_field_demo/static_markers          visualization_msgs/MarkerArray
/oriented_field_demo/dynamic_markers         visualization_msgs/MarkerArray
/oriented_field_demo/oriented_field_markers  visualization_msgs/MarkerArray
/oriented_field_demo/search_cost_markers     visualization_msgs/MarkerArray
/oriented_field_demo/search_path_markers     visualization_msgs/MarkerArray
/tf                                          map -> base_link
```

可视化含义：

- `height_map`：高度图，低墙和高墙按高度映射为灰度。
- `static_markers`：0.5m 宽西侧低墙、其他三面高墙、起点、目标和规划路径。
- `dynamic_markers`：沿路径播放的车辆实体和 footprint。
- `oriented_field_markers`：height/slope/terrain risk/gradient magnitude 热力图，平铺显示在场景右侧。
- `search_cost_markers`：按 Hybrid-A* 搜索展开顺序播放的代价分项图；方向无关项只显示单图，方向相关项按 E/N/W/S 展开。
- `search_path_markers`：最终路径随搜索展开逐步显现的黄色线，单独发布，便于在 RViz 中独立开关。

## 当前局限

这个 demo 是第二版验证工具，不是完整 Nav2 SmacPlanner 复刻：

- 只做 16 heading bins，不含解析扩展和完整车辆运动学约束。
- 原地小角度旋转仍然允许，只通过 terrain risk 和 turn cost 抑制。
- 平台上表面暂时仍有绝对高度代价，后续可以区分“可通行平台表面”和“平台边缘”。
- terrain risk 使用 footprint 覆盖区域的 max，效果明显但偏保守。
