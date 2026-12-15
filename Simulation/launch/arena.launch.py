# Copyright (c) 2026 Semy BENADY
# SPDX-License-Identifier: Apache-2.0

"""Start the arena in Gazebo Fortress, with the ball at the center and our robot."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node

BALL_RADIUS = 0.0335


def include(package, launch_file, arguments, condition=None):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=arguments.items(),
        condition=condition)


def spawn(name, *source):
    return Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-world', 'arena', '-name', name, *source],
        output='screen')


def generate_launch_description():
    simulation = get_package_share_directory('roscket_simulation')
    description = get_package_share_directory('roscket_description')
    world = os.path.join(simulation, 'worlds', 'arena.sdf')
    arena = os.path.join(simulation, 'models', 'arena', 'arena.sdf.xacro')
    ball = os.path.join(simulation, 'models', 'tennis_ball', 'model.sdf')

    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('rviz', default_value='false', description='Open RViz2'),
        DeclareLaunchArgument('x', default_value='-0.5', description='Robot start x'),
        DeclareLaunchArgument('y', default_value='0.0', description='Robot start y'),
        DeclareLaunchArgument('yaw', default_value='0.0', description='Robot start heading'),
        DeclareLaunchArgument(
            'odom_in_arena', default_value='true',
            description='Put odom in the arena frame; turn off when SLAM publishes map->odom'),
        DeclareLaunchArgument(
            'arena_config', default_value=os.path.join(simulation, 'config', 'arena.yaml'),
            description='Dimensions of the field and position of the pylons'),

        # Gazebo finds package://roscket_description in the folder above its share.
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(description)),

        include('ros_gz_sim', 'gz_sim.launch.py',
                {'gz_args': f'-r -s -v2 {world}', 'on_exit_shutdown': 'true'}),
        include('ros_gz_sim', 'gz_sim.launch.py', {'gz_args': '-g -v2'},
                condition=IfCondition(LaunchConfiguration('gui'))),

        # The camera arguments, such as camera_pitch:=20, are declared in this file.
        include('roscket_description', 'description.launch.py', {'use_sim_time': 'true'}),

        spawn('arena', '-string',
              Command(['xacro ', arena, ' config:=', LaunchConfiguration('arena_config')])),
        spawn('tennis_ball', '-file', ball, '-z', str(BALL_RADIUS)),
        spawn('burger', '-topic', 'robot_description',
              '-x', x, '-y', y, '-z', '0.01', '-Y', yaw),

        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            parameters=[{'config_file': os.path.join(simulation, 'config', 'bridge.yaml')}],
            output='screen'),

        # The wheel odometry starts where the robot is spawned. This fixed link puts odom
        # in the arena frame, the frame of the true ball pose; it drifts with the wheels.
        # SLAM turns it off, because it publishes map->odom itself and odom would otherwise
        # have two parents.
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['--x', x, '--y', y, '--yaw', yaw,
                       '--frame-id', 'arena', '--child-frame-id', 'odom'],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('odom_in_arena'))),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(simulation, 'rviz', 'arena.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
