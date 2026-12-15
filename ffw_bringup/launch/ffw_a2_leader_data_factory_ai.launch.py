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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    controller_config = PathJoinSubstitution([
        FindPackageShare('ffw_bringup'), 'config', 'ffw_a2_leader',
        'ffw_a2_leader_data_factory.yaml',
    ])
    leader = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('ffw_bringup'), 'launch', 'ffw_a2_leader_ai.launch.py',
        ])),
        launch_arguments={
            'style': 'advanced',
            'controller_config_file': controller_config,
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'pedal_device', default_value='/dev/input/by-id/usb-PCsensor_FootSwitch-event-kbd',
            description='Linux input event device for the Data Factory foot switch.',
        ),
        GroupAction([
            leader,
            Node(
                package='ffw_bringup', executable='foot_switch', namespace='leader',
                output='screen', parameters=[{'device': LaunchConfiguration('pedal_device')}],
            ),
        ]),
    ])
