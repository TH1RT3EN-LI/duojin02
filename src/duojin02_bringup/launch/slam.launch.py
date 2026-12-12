# File:        slam.launch.py
# Description: Start SLAM Toolbox for a new map or continue from a saved pose graph.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.

import math
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from duojin02_slam_tools.snapshots import artifact_path, validate_map, graph_input
from launch import LaunchDescription
from duojin02_bringup.middleware import middleware
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def slam_exited(event, context):
    if event.returncode != 0:
        raise RuntimeError(f"SLAM backend exited with code {event.returncode}")
    return [Shutdown(reason="SLAM node exited")]


def create_node(context):
    share = Path(get_package_share_directory("slam_toolbox"))
    if not (share / "hardware_build.json").is_file():
        raise RuntimeError(
            "Build and source the pinned SLAM backend with ./scripts/build_hardware.sh"
        )
    parameters = {"use_sim_time": False}
    graph = LaunchConfiguration("pose_graph").perform(context).strip()
    start = LaunchConfiguration("map_start_pose").perform(context).strip()
    dock_value = LaunchConfiguration("start_at_dock").perform(context).strip().lower()
    if dock_value not in ("true", "false"):
        raise ValueError("start_at_dock must be true or false")
    dock = dock_value == "true"
    if graph:
        prefix = graph_input(Path(graph).expanduser().resolve())
        if prefix.is_dir():
            validate_map(prefix / "map.yaml", require_graph=True)
        else:
            for extension in (".posegraph", ".data"):
                artifact = artifact_path(prefix, extension)
                if not artifact.is_file() or artifact.stat().st_size == 0:
                    raise ValueError(f"Missing pose graph artifact: {artifact}")
            raster = artifact_path(prefix, ".yaml")
            if raster.exists():
                validate_map(raster, require_graph=True)
        if bool(start) == dock:
            raise ValueError(
                "For continuation, specify either map_start_pose:='[x, y, yaw]' or start_at_dock:=true"
            )
        parameters["map_file_name"] = str(prefix)
        if start:
            pose = yaml.safe_load(start)
            if (
                not isinstance(pose, list)
                or len(pose) != 3
                or not all(type(value) in (int, float) and math.isfinite(value) for value in pose)
            ):
                raise ValueError("map_start_pose must contain three finite values [x, y, yaw]")
            parameters["map_start_pose"] = [float(value) for value in pose]
        else:
            parameters["map_start_at_dock"] = True
    elif start or dock:
        raise ValueError("pose_graph is required when selecting a continuation pose")
    return [
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[LaunchConfiguration("slam_params_file"), parameters],
            on_exit=slam_exited,
        )
    ]


def generate_launch_description():
    share = get_package_share_directory("duojin02_bringup")
    return LaunchDescription(
        [
            middleware(),
            DeclareLaunchArgument(
                "slam_params_file",
                default_value=os.path.join(share, "config", "slam_toolbox.yaml"),
            ),
            DeclareLaunchArgument(
                "pose_graph",
                default_value="",
                description="Saved graph prefix or .posegraph file",
            ),
            DeclareLaunchArgument(
                "map_start_pose",
                default_value="",
                description="Explicit continuation pose [x, y, yaw]",
            ),
            DeclareLaunchArgument(
                "start_at_dock",
                default_value="false",
                description="Continue at the graph's first scan pose",
            ),
            OpaqueFunction(function=create_node),
        ]
    )
