# Copyright (c) 2026 Semy BENADY
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(roscket_force_field)

add_compile_options(-Wall -Wextra -Wpedantic -Werror)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(roscket_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(force_field src/force_field_node.cpp)
target_compile_features(force_field PUBLIC cxx_std_17)
ament_target_dependencies(force_field
    geometry_msgs
    rclcpp
    rcl_interfaces
    roscket_interfaces
    sensor_msgs
    tf2
    tf2_geometry_msgs
    tf2_ros
    visualization_msgs
)

install(TARGETS force_field DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config rviz DESTINATION share/${PROJECT_NAME})

ament_package()
