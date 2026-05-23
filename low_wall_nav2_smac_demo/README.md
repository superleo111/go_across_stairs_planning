# Low-Wall Nav2 Smac ROS2 Demo

这个包是 `../low_wall_nav_demo` 的 ROS2/RViz 集成版。它复用最小原型里的低墙候选生成、SE(2) state lattice A* 调姿规划、跨越动作拼接和墙外导航，再把结果发布成 ROS2 可视化话题，并按理想跟踪假设让车辆一步步沿轨迹移动。

默认速度约束：

```text
max_linear_speed = 0.5 m/s
max_angular_speed = 30 deg/s
```

## 话题

```text
/map                          nav_msgs/OccupancyGrid，低墙为中等占据，高墙为占据
/low_wall_nav2/global_path     nav_msgs/Path，完整规划路径
/low_wall_nav2/trail           nav_msgs/Path，车辆已经走过的轨迹
/low_wall_nav2/current_pose    geometry_msgs/PoseStamped，当前理想跟踪位姿
/low_wall_nav2/static_markers  visualization_msgs/MarkerArray，墙体、候选点、选中走廊、目标点
/low_wall_nav2/dynamic_markers visualization_msgs/MarkerArray，移动车体、footprint、状态文字
/cmd_vel                       geometry_msgs/Twist，按速度上限生成的理想速度命令
/tf                            map -> base_link
```

`config/low_wall_nav2_params.yaml` 里还保留了对应的 Nav2 `nav2_smac_planner/SmacPlannerLattice` 参数块，方便后续把 planner_server 接进真实 Nav2 bringup。当前演示节点负责低墙语义和穿墙候选选择，因为标准 OccupancyGrid 无法直接表达“只有正对低墙才允许跨越”的语义约束。

## 构建与运行

把 `src_mr` 作为 ROS2 工作空间源码目录，或者把本包拷到已有 ROS2 workspace 的 `src` 下，然后：

```bash
colcon build --packages-select low_wall_nav2_smac_demo
source install/setup.bash
ros2 launch low_wall_nav2_smac_demo demo.launch.py
```

构建时会把 `../low_wall_nav_demo/*.py` 一起安装到本包的 share 目录；如果你把两个目录拆开了，也可以用 `LOW_WALL_NAV_DEMO_DIR=/path/to/low_wall_nav_demo` 指定旧原型路径。

只运行节点、不打开 RViz：

```bash
ros2 launch low_wall_nav2_smac_demo demo.launch.py use_rviz:=false
```

覆盖起终点或速度参数：

```bash
ros2 run low_wall_nav2_smac_demo low_wall_smac_visualizer \
  --ros-args \
  -p start_x:=0.25 -p start_y:=1.0 -p start_yaw:=1.57079632679 \
  -p goal_x:=-1.2 -p goal_y:=4.0 \
  -p max_linear_speed:=0.5 \
  -p max_angular_speed_deg:=30.0
```

## 可视化含义

- 蓝色半透明墙体：西侧 20 cm 低墙。
- 红色半透明墙体：北、南、东三侧 1 m 高墙。
- 灰色小球：几何可用的低墙跨越候选点。
- 绿色小球和绿色半透明走廊：最终选中的跨越位置和正对跨越走廊。
- 白色/彩色路径：Smac State Lattice 风格规划出的完整 SE(2) 位姿轨迹。
- 橙色车体：理想跟踪车辆，会按 `/cmd_vel` 的时间参数化一步步移动。
