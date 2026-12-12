# File:        CMakeLists.txt
# Description: Build the CUDA MPPI plugin integration test for Nav2.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.

cmake_minimum_required(VERSION 3.18)
project(duojin02_cuda_core_probe)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(CUDAToolkit REQUIRED)
find_package(duojin02_mppi_controller REQUIRED)
find_package(nav2_controller REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(tf2_ros REQUIRED)
add_executable(cuda_mppi_core_plugin_probe ../cuda_mppi_core_plugin_probe.cpp)
ament_target_dependencies(cuda_mppi_core_plugin_probe duojin02_mppi_controller nav2_controller
  nav2_costmap_2d pluginlib rclcpp_lifecycle tf2_ros)
target_link_libraries(cuda_mppi_core_plugin_probe nlohmann_json::nlohmann_json CUDA::cudart_static)
