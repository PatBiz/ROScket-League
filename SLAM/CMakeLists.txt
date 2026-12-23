# Copyright (c) 2026 PatBiz
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(roscket_slam)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/check_obstacles scripts/drive_route scripts/scan_colors
        DESTINATION lib/${PROJECT_NAME})

ament_package()
