#!/usr/bin/env python3
#
# Copyright 2025 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Authors: Dongyun Kim, Hyunwoo Nam

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare('ffw_bringup')
    follower = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            bringup, 'launch', 'w2_hx5_follower_ai.launch.py',
        ])),
        launch_arguments={
            'use_sim': 'true',
            'init_position': 'false',
            'launch_cameras': 'false',
            'launch_lidar': 'false',
            'start_rviz': LaunchConfiguration('start_rviz'),
        }.items(),
    )
    bridge = PathJoinSubstitution([bringup, 'config', 'common', 'gz_bridge.yaml'])
    bridge_arguments = ['--ros-args', '-p', ['config_file:=', bridge]]

    resources = [str(Path(get_package_share_directory('ffw_bringup')) / 'worlds')]
    for package in ('ffw_description', 'robotis_hand_description', 'realsense2_description'):
        resources.append(str(Path(get_package_share_directory(package)).parent))

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='default'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', ':'.join(resources)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py',
            ])),
            launch_arguments={
                'gz_args': LaunchConfiguration(
                    'gz_args', default=[LaunchConfiguration('world'), '.sdf -v 1 -r']),
            }.items(),
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', arguments=bridge_arguments,
            parameters=[{'use_sim_time': True}], output='screen',
        ),
        Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=[
                '-topic', 'robot_description', '-name', 'w2_hx5_follower', '-z', '0.2',
            ],
        ),
        follower,
    ])
