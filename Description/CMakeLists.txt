# Copyright (c) 2026 Semy BENADY
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.8)
project(roscket_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch meshes urdf DESTINATION share/${PROJECT_NAME})

ament_package()
