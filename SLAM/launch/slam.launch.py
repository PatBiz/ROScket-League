# Copyright (c) 2026 PatBiz
# SPDX-License-Identifier: Apache-2.0

"""Run slam_toolbox on the TurtleBot LiDAR, on the robot or in Gazebo."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('roscket_slam')
    default_params = os.path.join(share, 'config', 'slam_toolbox.yaml')
    rviz_config = os.path.join(share, 'rviz', 'slam.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    rviz = LaunchConfiguration('rviz')
    color_mode = LaunchConfiguration('color_mode')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='true when the robot runs in Gazebo'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Open RViz2 on the map and the colored LiDAR points'),
        DeclareLaunchArgument(
            'color_mode', default_value='range',
            description='Color points by range or by map cell (range or map)'),
        DeclareLaunchArgument(
            'slam_params_file', default_value=default_params,
            description='Full path to the slam_toolbox parameters file'),

        # slam_toolbox reads /scan and the odom->base_footprint transform. It publishes
        # /map and the map->odom transform, which is what AMCL will need later.
        Node(
            package='slam_toolbox', executable='sync_slam_toolbox_node',
            name='slam_toolbox',
            parameters=[
                LaunchConfiguration('slam_params_file'),
                {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
            ],
            output='screen'),

        # Publish the LiDAR returns as colored points, in the scan frame, for RViz2.
        Node(
            package='roscket_slam', executable='scan_colors',
            name='scan_colors',
            parameters=[{
                'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                'color_mode': color_mode,
            }],
            output='screen'),

        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
            condition=IfCondition(rviz)),
    ])
