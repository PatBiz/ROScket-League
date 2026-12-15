# Copyright (c) 2026 Semy BENADY
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(roscket_bt)

add_compile_options(-Wall -Wextra -Wpedantic -Werror)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(roscket_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(behavior_tree src/bt_node.cpp src/leaves.cpp)
target_compile_features(behavior_tree PUBLIC cxx_std_17)
ament_target_dependencies(behavior_tree
    ament_index_cpp
    behaviortree_cpp
    nav_msgs
    rclcpp
    roscket_interfaces
    sensor_msgs
    tf2
    tf2_geometry_msgs
)

install(TARGETS behavior_tree DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch trees DESTINATION share/${PROJECT_NAME})

ament_package()
