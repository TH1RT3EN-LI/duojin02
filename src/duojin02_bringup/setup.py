# File:        setup.py
# Description: Package the launch files, configuration, and bringup utilities for ROS 2.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.

from setuptools import setup
import os
from glob import glob

package_name = "duojin02_bringup"

setup(
    name=package_name,
    version="0.0.0",
    packages=["duojin02_bringup"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "behavior_trees"), glob("behavior_trees/*.xml")),
        (
            os.path.join("share", package_name, "config", "lattice_primitives"),
            glob("config/lattice_primitives/*.json") + glob("config/lattice_primitives/*.md"),
        ),
        (os.path.join("share", package_name, "config", "rviz"), glob("config/rviz/*.rviz")),
        (
            os.path.join("share", package_name, "config", "foxglove"),
            glob("config/foxglove/*.yaml") + glob("config/foxglove/*.json") + glob("config/foxglove/*.md"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="litianshun",
    maintainer_email="litianshun.cn@gmail.com",
    description="Duojin02 real-hardware bringup",
    license="GPL-3.0-only",
    entry_points={
        "console_scripts": [
            "task_goal_capture = duojin02_bringup.task_goal_capture:main",
            "localization_readiness = duojin02_bringup.localization_readiness:main",
            "localization_monitor = duojin02_bringup.localization_monitor:main",
        ],
    },
)
