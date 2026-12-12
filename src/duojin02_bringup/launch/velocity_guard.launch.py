# File:        velocity_guard.launch.py
# Description: Launch the velocity guard with the selected safety parameters.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from duojin02_bringup.middleware import middleware
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory("duojin02_bringup"), "config", "safety.yaml")
    return LaunchDescription(
        [
            middleware(),
            Node(
                package="duojin02_navigation",
                executable="velocity_guard",
                name="velocity_guard",
                parameters=[config, {"use_sim_time": False}],
                remappings=[
                    ("/cmd_vel_requested", "/cmd_vel"),
                    ("/cmd_vel_base", "/cmd_vel_nav_guarded"),
                ],
                output="screen",
            ),
        ]
    )
