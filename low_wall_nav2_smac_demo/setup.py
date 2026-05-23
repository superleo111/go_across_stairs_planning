from glob import glob
import os

from setuptools import setup


package_name = "low_wall_nav2_smac_demo"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [os.path.join("resource", package_name)]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
        (
            os.path.join("share", package_name, "low_wall_nav_demo"),
            glob("../low_wall_nav_demo/*.py"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robot",
    maintainer_email="robot@example.com",
    description="ROS2 RViz integration demo for low-wall crossing with a Nav2 Smac State Lattice style planner.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "low_wall_smac_visualizer = low_wall_nav2_smac_demo.smac_ros_visualizer:main",
        ],
    },
)
