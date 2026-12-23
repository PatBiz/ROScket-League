# Copyright (c) 2026 Semy BENADY
# SPDX-License-Identifier: Apache-2.0

"""Start the force field and the behavior tree, and optionally RViz2."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    default_tree = os.path.join(
        get_package_share_directory('roscket_bt'), 'trees', 'wander.xml'
    )
    rviz_config = os.path.join(
        get_package_share_directory('roscket_force_field'), 'rviz', 'force_field.rviz'
    )
    default_force_field_params = os.path.join(
        get_package_share_directory('roscket_force_field'),'config', 'force_field.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='true when the robot runs in Gazebo',
        ),
        DeclareLaunchArgument(
            'tree_file', default_value=default_tree,
            description='XML file of the behavior tree',
        ),
        DeclareLaunchArgument(
            'force_field_params_file', default_value=default_force_field_params,
            description='Full path to the force field parameters file',
        ),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Open RViz2 with the force field markers and LiDAR',
        ),
        Node(
            package='roscket_force_field', executable='force_field',
            parameters=[
                LaunchConfiguration('force_field_params_file'),
                {'use_sim_time': use_sim_time},
            ],
            output='screen',
        ),
        Node(
            package='roscket_bt', executable='behavior_tree',
            parameters=[{
                'use_sim_time': use_sim_time,
                'tree_file': LaunchConfiguration('tree_file'),
            }],
            output='screen',
        ),
        Node(
            package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
