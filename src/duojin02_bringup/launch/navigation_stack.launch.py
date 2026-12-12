# File:        navigation_stack.launch.py
# Description: Launch the navigation stack with the selected runtime parameters.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from duojin02_bringup.navigation_stack import navigation_actions
from duojin02_bringup.gpu_profile import gpu_parameters, use_gpu_argument
import os


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=os.path.join(
                    get_package_share_directory("duojin02_bringup"),
                    "config",
                    "nav2.yaml",
                ),
            ),
            use_gpu_argument(),
            DeclareLaunchArgument("autostart", default_value="true"),
            DeclareLaunchArgument("log_level", default_value="info"),
            DeclareLaunchArgument("navigation_output", default_value="/cmd_vel"),
            *navigation_actions(
                ParameterFile(
                    gpu_parameters(
                        LaunchConfiguration("params_file"),
                        LaunchConfiguration("use_gpu"),
                    ),
                    allow_substs=True,
                ),
                False,
                ParameterValue(LaunchConfiguration("autostart"), value_type=bool),
                LaunchConfiguration("log_level"),
                LaunchConfiguration("navigation_output"),
            ),
        ]
    )
