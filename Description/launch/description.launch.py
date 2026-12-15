# Copyright (c) 2026 Semy BENADY
# SPDX-License-Identifier: Apache-2.0

"""Publish the robot model and its fixed frames, on the robot or in simulation."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Every xacro argument of the model, with its default and its meaning.
MODEL_ARGUMENTS = {
    'camera_pitch': ('28.0', 'Camera tilt below the horizon, in degrees'),
    'camera_height': ('0.1425', 'Camera height above the ground, in meters'),
    'camera_forward': ('0.0925', 'Camera distance ahead of the wheel axis, in meters'),
    'camera_rate': ('15', 'Camera frame rate in simulation, in Hz'),
    'depth_camera': ('false', 'Simulate the stereo depth camera'),
}


def generate_launch_description():
    xacro_file = os.path.join(
        get_package_share_directory('roscket_description'), 'urdf', 'roscket_burger.urdf.xacro')

    command = ['xacro ', xacro_file]
    for name in MODEL_ARGUMENTS:
        command += [' ', name, ':=', LaunchConfiguration(name)]

    arguments = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, (default, description) in MODEL_ARGUMENTS.items()
    ]
    arguments.append(DeclareLaunchArgument(
        'use_sim_time', default_value='false', description='Use the Gazebo clock'))

    return LaunchDescription(arguments + [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'robot_description': ParameterValue(Command(command), value_type=str),
            }]),
    ])
