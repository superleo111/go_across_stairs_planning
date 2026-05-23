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

    visualizer = Node(
        package="low_wall_nav2_smac_demo",
        executable="low_wall_smac_visualizer",
        name="low_wall_smac_visualizer",
        output="screen",
        parameters=[params_file],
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
            visualizer,
            rviz,
        ]
    )
