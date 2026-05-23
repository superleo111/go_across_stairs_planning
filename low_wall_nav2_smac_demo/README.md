# Low-Wall Nav2 Smac ROS2 Demo

这个包是 `../low_wall_nav_demo` 的 ROS2/Nav2/RViz 迁移版。它只复用最小原型里的场景几何、低墙候选生成和跨墙动作校验；从起点到低墙前调姿点、以及从低墙外出口到目标点这两段搜索，都通过 Nav2 `planner_server` 完成。

当前配置面向 ROS2 Foxy，使用 Foxy 自带的：

```text
smac_planner/SmacPlanner
```

这是 Foxy 里的 SE(2) Smac/Hybrid-A* planner。Foxy 没有 `nav2_smac_planner/SmacPlannerLattice`，如果切到 Humble 或更新版本，再把参数里的 plugin 换回 `nav2_smac_planner/SmacPlannerLattice`。

默认速度约束：

```text
max_linear_speed = 0.5 m/s
max_angular_speed = 30 deg/s
```

## 话题

```text
/map                          nav_msgs/OccupancyGrid，低墙和高墙都作为 Nav2 障碍发布
/low_wall_nav2/global_path     nav_msgs/Path，完整规划路径
/low_wall_nav2/trail           nav_msgs/Path，车辆已经走过的轨迹
/low_wall_nav2/current_pose    geometry_msgs/PoseStamped，当前理想跟踪位姿
/low_wall_nav2/static_markers  visualization_msgs/MarkerArray，墙体、候选点、选中走廊、目标点
/low_wall_nav2/dynamic_markers visualization_msgs/MarkerArray，移动车体、footprint、状态文字
/cmd_vel                       geometry_msgs/Twist，按速度上限生成的理想速度命令
/tf                            map -> base_link
```

`demo.launch.py` 会启动 `nav2_planner/planner_server` 和 `nav2_lifecycle_manager/lifecycle_manager`。demo 节点通过 `nav2_msgs/action/ComputePathToPose` 调 `/compute_path_to_pose`，指定 `planner_id=GridBased`，也就是参数文件里的 `smac_planner/SmacPlanner`。

完整流程：

```text
1. demo 节点生成低墙地图并发布 /map
2. planner_server 使用 StaticLayer 接收 /map
3. demo 节点沿低墙采样候选 P_align_in / P_cross / P_exit_out
4. 对靠近目标的候选调用 Nav2 ComputePathToPose:
   start -> P_align_in
5. 选择 Nav2 返回路径代价最低、且出口离目标合理的候选
6. demo 节点构造特殊动作:
   P_align_in -> P_cross -> P_exit_out
7. 再调用 Nav2 ComputePathToPose:
   P_exit_out -> goal
8. 拼成完整路径并按 0.5 m/s、30 deg/s 播放理想跟踪动画
```

注意：低墙在 `/map` 里对 Nav2 仍然是障碍，所以 Nav2 不会自己穿墙。穿低墙这一小段是一个显式任务动作，因为标准 costmap 无法表达“只有车头正对并沿法向运动时才允许越过这个障碍”的姿态相关语义。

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

如果已经确认 Nav2 能正常规划，想穷举全部候选：

```bash
ros2 launch low_wall_nav2_smac_demo demo.launch.py candidate_limit:=0
```

## 可视化含义

- 蓝色半透明墙体：西侧 20 cm 低墙。
- 红色半透明墙体：北、南、东三侧 1 m 高墙。
- 灰色小球：几何可用的低墙跨越候选点。
- 绿色小球和绿色半透明走廊：最终选中的跨越位置和正对跨越走廊。
- 白色/彩色路径：Nav2 Foxy Smac planner 返回的两段路径 + 低墙特殊跨越段。
- 橙色车体：理想跟踪车辆，会按 `/cmd_vel` 的时间参数化一步步移动。
