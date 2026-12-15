# Copyright (c) 2026 Semy BENADY
# SPDX-License-Identifier: Apache-2.0

"""Start turtlebot3_world in Gazebo with the robot wandering in it."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package, launch_file, arguments=None, condition=None):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=(arguments or {}).items(),
        condition=condition)


def generate_launch_description():
    # Same world and start pose as turtlebot3_world.launch.py, with a switch for the window.
    world = os.path.join(
        get_package_share_directory('turtlebot3_gazebo'), 'worlds', 'turtlebot3_world.world')
    default_tree = os.path.join(
        get_package_share_directory('roscket_bt'), 'trees', 'wander.xml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument(
            'rviz', default_value='false', description='Open RViz2'),
        DeclareLaunchArgument(
            'tree_file', default_value=default_tree,
            description='XML file of the behavior tree'),
        include('gazebo_ros', 'gzserver.launch.py', {'world': world}),
        include('gazebo_ros', 'gzclient.launch.py',
                condition=IfCondition(LaunchConfiguration('gui'))),
        include('turtlebot3_gazebo', 'robot_state_publisher.launch.py',
                {'use_sim_time': 'true'}),
        include('turtlebot3_gazebo', 'spawn_turtlebot3.launch.py',
                {'x_pose': '-2.0', 'y_pose': '-0.5'}),
        include('roscket_bt', 'wander.launch.py',
                {
                    'use_sim_time': 'true',
                    'rviz': LaunchConfiguration('rviz'),
                    'tree_file': LaunchConfiguration('tree_file'),
                }),
    ])
