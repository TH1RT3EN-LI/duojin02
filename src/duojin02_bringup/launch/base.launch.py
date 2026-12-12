# File:        base.launch.py
# Description: Launch the chassis, sensor drivers, and robot transforms.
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
from duojin02_bringup.safety_profile import mux_parameters
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_foxglove = LaunchConfiguration("use_foxglove")
    use_lidar = LaunchConfiguration("use_lidar")
    use_teleop = LaunchConfiguration("use_teleop")
    base_serial_port = LaunchConfiguration("base_serial_port")
    base_serial_baudrate = LaunchConfiguration("base_serial_baudrate")
    publish_robot_model = LaunchConfiguration("publish_robot_model")
    publish_joint_states = LaunchConfiguration("publish_joint_states")
    odom0 = LaunchConfiguration("odom0")
    imu0 = LaunchConfiguration("imu0")

    bringup_share = get_package_share_directory("duojin02_bringup")
    description_share = get_package_share_directory("duojin02_description")

    ekf_config_path = os.path.join(bringup_share, "config", "ekf.yaml")
    foxglove_bridge_config_path = os.path.join(bringup_share, "config", "foxglove", "bridge.yaml")
    twist_mux_config_path = os.path.join(bringup_share, "config", "twist_mux.yaml")

    urdf_file = os.path.join(description_share, "urdf", "duojin02.xacro")
    robot_description = ParameterValue(
        Command(["xacro", " ", urdf_file, " lidar_yaw_deg:=", LaunchConfiguration("lidar_yaw_deg")]),
        value_type=str,
    )

    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": False}],
        condition=IfCondition(publish_joint_states),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": False}],
        condition=IfCondition(publish_robot_model),
    )

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[
            ekf_config_path,
            {"use_sim_time": False},
            {"odom0": odom0},
            {"imu0": imu0},
        ],
    )

    foxglove_bridge = Node(
        package="foxglove_bridge",
        executable="foxglove_bridge",
        name="foxglove_bridge_node",
        output="screen",
        parameters=[foxglove_bridge_config_path, {"use_sim_time": False}],
        condition=IfCondition(use_foxglove),
    )
    joy_teleop_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                bringup_share,
                "launch",
                "joy_teleop.launch.py",
            )
        ),
        condition=IfCondition(use_teleop),
    )
    lidar_share = get_package_share_directory("lslidar_driver")
    lslidar_launch = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(lidar_share, "launch", "lslidar_x10_launch.py")
                ),
                launch_arguments={
                    "params_file": os.path.join(lidar_share, "config", "duojin02_n10plus.yaml"),
                    "serial_port": LaunchConfiguration("lidar_serial_port"),
                    "scan_topic": "/scan",
                    "frame_id": "laser",
                }.items(),
            )
        ],
        condition=IfCondition(use_lidar),
    )

    twist_mux_node = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[mux_parameters(twist_mux_config_path), {"use_sim_time": False}],
        remappings=[("/cmd_vel_out", "/cmd_vel_base")],
    )

    base_driver_node = Node(
        package="duojin02_base_driver",
        executable="duojin02_base_driver_node",
        name="base_driver",
        output="screen",
        parameters=[
            os.path.join(bringup_share, "config", "safety.yaml"),
            LaunchConfiguration("base_params_file"),
            {
                "use_sim_time": False,
                "usart_port_name": base_serial_port,
                "serial_baud_rate": ParameterValue(base_serial_baudrate, value_type=int),
            },
        ],
        remappings=[("/cmd_vel", "/cmd_vel_base")],
    )

    return LaunchDescription(
        [
            middleware(),
            DeclareLaunchArgument("use_foxglove", default_value="true"),
            DeclareLaunchArgument("use_lidar", default_value="true"),
            DeclareLaunchArgument("use_teleop", default_value="true"),
            DeclareLaunchArgument("base_serial_port", default_value="/dev/duojin02_controller"),
            DeclareLaunchArgument(
                "base_params_file",
                default_value=os.path.join(bringup_share, "config", "base_driver.yaml"),
            ),
            DeclareLaunchArgument("base_serial_baudrate", default_value="115200"),
            DeclareLaunchArgument("lidar_serial_port", default_value="/dev/lslidar"),
            DeclareLaunchArgument("lidar_yaw_deg", default_value="3.7", description="Laser yaw relative to the chassis, in degrees (provisional calibration)"),
            DeclareLaunchArgument("odom0", default_value="/odom"),
            DeclareLaunchArgument("imu0", default_value="/imu"),
            DeclareLaunchArgument("publish_robot_model", default_value="true"),
            DeclareLaunchArgument("publish_joint_states", default_value="true"),
            twist_mux_node,
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(bringup_share, "launch", "velocity_guard.launch.py")
                )
            ),
            base_driver_node,
            joint_state_publisher,
            robot_state_publisher,
            ekf_node,
            foxglove_bridge,
            joy_teleop_launch,
            lslidar_launch,
        ]
    )
