from glob import glob
import os

from setuptools import setup


package_name = "oriented_field_demo"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [os.path.join("resource", package_name)]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="robot",
    maintainer_email="robot@example.com",
    description="Python SE(2) A* demo using four-direction anisotropic height costs.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "oriented_field_node = oriented_field_demo.ros_node:main",
            "oriented_field_offline = oriented_field_demo.main_offline:main",
        ],
    },
)
