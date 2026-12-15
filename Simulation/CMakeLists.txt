# Copyright (c) 2026 Semy BENADY
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(roscket_simulation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch models rviz worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/roll_ball DESTINATION lib/${PROJECT_NAME})

ament_package()
