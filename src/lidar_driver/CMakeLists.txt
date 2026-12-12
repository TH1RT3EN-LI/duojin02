# File:        CMakeLists.txt
# Description: Build the serial lidar driver, ROS node, and packet handling tests.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.
#
# The attribution above covers local changes only.

cmake_minimum_required(VERSION 3.8)
project(dj_lidar_driver VERSION 5.1.3)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(pcl_conversions REQUIRED)

add_library(dj_lidar_driver src/lsiosr.cpp src/lslidar_x10_driver.cpp)
target_include_directories(
  dj_lidar_driver PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                        $<INSTALL_INTERFACE:include> ${PCL_INCLUDE_DIRS})
target_link_libraries(dj_lidar_driver ${PCL_LIBRARIES})
ament_target_dependencies(dj_lidar_driver rclcpp rcl_interfaces sensor_msgs std_msgs pcl_conversions)

add_executable(lidar_driver_node src/lidar_driver_node.cpp)
target_link_libraries(lidar_driver_node dj_lidar_driver)

install(TARGETS dj_lidar_driver ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS lidar_driver_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_libraries(dj_lidar_driver)
ament_export_dependencies(rclcpp rcl_interfaces sensor_msgs std_msgs pcl_conversions PCL)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_x10_driver test/test_x10_driver.cpp TIMEOUT 30)
  target_link_libraries(test_x10_driver dj_lidar_driver)
  target_compile_definitions(
    test_x10_driver
    PRIVATE HARDWARE_LIDAR_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/config/n10plus.yaml")
endif()

ament_package()
