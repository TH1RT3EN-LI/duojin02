# File:        middleware.py
# Description: Select the ROS middleware while respecting the configured environment.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.

from launch.actions import SetEnvironmentVariable
from launch.substitutions import EnvironmentVariable


def middleware():
    return SetEnvironmentVariable(
        "RMW_IMPLEMENTATION",
        EnvironmentVariable("RMW_IMPLEMENTATION", default_value="rmw_cyclonedds_cpp"),
    )
