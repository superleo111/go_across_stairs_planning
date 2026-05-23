import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("oriented_field_demo")
    rviz_config = os.path.join(pkg_share, "rviz", "oriented_field_demo.rviz")
    use_rviz = LaunchConfiguration("use_rviz")

    demo_node = Node(
        package="oriented_field_demo",
        executable="oriented_field_node",
        name="oriented_field_demo",
        output="screen",
        parameters=[
            {
                "start_x": ParameterValue(LaunchConfiguration("start_x"), value_type=float),
                "start_y": ParameterValue(LaunchConfiguration("start_y"), value_type=float),
                "start_dir": ParameterValue(LaunchConfiguration("start_dir"), value_type=int),
                "goal_x": ParameterValue(LaunchConfiguration("goal_x"), value_type=float),
                "goal_y": ParameterValue(LaunchConfiguration("goal_y"), value_type=float),
                "resolution": ParameterValue(LaunchConfiguration("resolution"), value_type=float),
                "update_rate": ParameterValue(LaunchConfiguration("update_rate"), value_type=float),
                "real_time_factor": ParameterValue(
                    LaunchConfiguration("real_time_factor"), value_type=float
                ),
                "loop": ParameterValue(LaunchConfiguration("loop"), value_type=bool),
            }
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
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("start_x", default_value="0.25"),
            DeclareLaunchArgument("start_y", default_value="1.0"),
            DeclareLaunchArgument("start_dir", default_value="1"),
            DeclareLaunchArgument("goal_x", default_value="-1.2"),
            DeclareLaunchArgument("goal_y", default_value="4.0"),
            DeclareLaunchArgument("resolution", default_value="0.10"),
            DeclareLaunchArgument("update_rate", default_value="20.0"),
            DeclareLaunchArgument("real_time_factor", default_value="1.0"),
            DeclareLaunchArgument("loop", default_value="true"),
            demo_node,
            rviz,
        ]
    )
