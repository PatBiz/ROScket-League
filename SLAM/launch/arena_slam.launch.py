# Copyright (c) 2026 PatBiz
# SPDX-License-Identifier: Apache-2.0

"""Map the arena while the robot wanders through it: Gazebo, the behavior tree and SLAM."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package, launch_file, arguments=None, condition=None):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    # Each include gets its own launch configuration scope, so setting rviz:=false for
    # one child does not overwrite the top-level rviz:=true meant for the SLAM RViz.
    return GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments=(arguments or {}).items(),
            condition=condition)
    ], scoped=True)


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    color_mode = LaunchConfiguration('color_mode')
    drive = LaunchConfiguration('drive')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Open RViz2 on the map and the colored LiDAR points'),
        DeclareLaunchArgument(
            'color_mode', default_value='range',
            description='Color points by range or by map cell (range or map)'),
        DeclareLaunchArgument(
            'drive', default_value='true',
            description='Let the behavior tree wander while the map is built'),
        DeclareLaunchArgument('x', default_value='-0.5', description='Robot start x'),
        DeclareLaunchArgument('y', default_value='0.0', description='Robot start y'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Robot start heading'),

        # odom_in_arena must stay off: slam_toolbox owns the map->odom transform, and a
        # frame can only have one parent. The map is then the only link to the old frame.
        include('roscket_simulation', 'arena.launch.py', {
            'gui': gui,
            'rviz': 'false',
            'odom_in_arena': 'false',
            'x': x,
            'y': y,
            'yaw': yaw,
        }),

        include('roscket_slam', 'slam.launch.py', {
            'use_sim_time': 'true',
            'rviz': rviz,
            'color_mode': color_mode,
        }),

        # Wander is only for the demo; on the real robot the driver is already there.
        include('roscket_bt', 'wander.launch.py', {
            'use_sim_time': 'true',
            'rviz': 'false',
        }, condition=IfCondition(drive)),
    ])
