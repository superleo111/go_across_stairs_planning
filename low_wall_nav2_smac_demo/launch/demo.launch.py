import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("low_wall_nav2_smac_demo")
    params_file = os.path.join(pkg_share, "config", "low_wall_nav2_params.yaml")
    rviz_config = os.path.join(pkg_share, "rviz", "low_wall_nav2_smac.rviz")

    use_rviz = LaunchConfiguration("use_rviz")
    candidate_limit = LaunchConfiguration("candidate_limit")
    start_x = LaunchConfiguration("start_x")
    start_y = LaunchConfiguration("start_y")
    start_yaw = LaunchConfiguration("start_yaw")
    goal_x = LaunchConfiguration("goal_x")
    goal_y = LaunchConfiguration("goal_y")

    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[params_file],
    )

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_planning",
        output="screen",
        parameters=[
            {
                "autostart": True,
                "node_names": ["planner_server"],
            }
        ],
    )

    visualizer = Node(
        package="low_wall_nav2_smac_demo",
        executable="low_wall_smac_visualizer",
        name="low_wall_smac_visualizer",
        output="screen",
        parameters=[
            params_file,
            {
                "candidate_limit": candidate_limit,
                "start_x": start_x,
                "start_y": start_y,
                "start_yaw": start_yaw,
                "goal_x": goal_x,
                "goal_y": goal_y,
            },
        ],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Start RViz2 with the bundled visualization config.",
            ),
            DeclareLaunchArgument(
                "candidate_limit",
                default_value="8",
                description="Number of crossing candidates to try. Use 0 to try all.",
            ),
            DeclareLaunchArgument(
                "start_x",
                default_value="0.25",
                description="Start pose x coordinate in map frame.",
            ),
            DeclareLaunchArgument(
                "start_y",
                default_value="1.0",
                description="Start pose y coordinate in map frame.",
            ),
            DeclareLaunchArgument(
                "start_yaw",
                default_value="1.57079632679",
                description="Start pose yaw in radians.",
            ),
            DeclareLaunchArgument(
                "goal_x",
                default_value="-1.2",
                description="Goal x coordinate in map frame.",
            ),
            DeclareLaunchArgument(
                "goal_y",
                default_value="4.0",
                description="Goal y coordinate in map frame.",
            ),
            planner_server,
            lifecycle_manager,
            visualizer,
            rviz,
        ]
    )
