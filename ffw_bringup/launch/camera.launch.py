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
# Authors: Sungho Woo, Woojin Wie, Wonho Yun

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, SetLaunchConfiguration, TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, PythonExpression


def generate_launch_description():
    bringup_dir = get_package_share_directory('ffw_bringup')
    bringup_launch_dir = os.path.join(bringup_dir, 'launch')
    config_dir = os.path.join(bringup_dir, 'config', 'common')
    data_factory = IfCondition(EqualsSubstitution(
        LaunchConfiguration('camera_profile'), 'data_factory'))

    head_camera_type = LaunchConfiguration('head_camera_type')
    auto_assign_cameras = LaunchConfiguration('auto_assign_cameras')

    is_zed_head = PythonExpression(["'", head_camera_type, "' == 'zed'"])
    enable_realsense_head = PythonExpression(
        ["'true' if '", head_camera_type, "' == 'realsense' else 'false'"]
    )

    camera_zed = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_launch_dir, 'camera_zed.launch.py')),
        launch_arguments={'camera_model': 'zedm'}.items(),
        condition=IfCondition(is_zed_head),
    )

    camera_realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_launch_dir, 'camera_realsense.launch.py')),
        launch_arguments={
            'enable_head_camera': enable_realsense_head,
            'camera_profile': LaunchConfiguration('camera_profile'),
            'auto_assign_cameras': auto_assign_cameras,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'head_camera_type',
            default_value='zed',
            choices=['zed', 'realsense'],
            description='Head camera type. zed for sg2/bg2/sh5/bh5 (zed mini head + 2 d405 '
                        'wrists). realsense for w2 (d455 head + 2 d405 wrists).'
        ),
        DeclareLaunchArgument(
            'auto_assign_cameras',
            default_value='false',
            choices=['true', 'false'],
            description='Assign RealSense camera roles automatically, or load serials from '
                        'ffw_bringup/config/common/rs_serial.yaml.'
        ),
        DeclareLaunchArgument(
            'camera_profile', default_value='default', choices=['default', 'data_factory'],
            description='Camera stream settings for normal use or Data Factory.'
        ),
        SetLaunchConfiguration(
            'ros_params_override_path', os.path.join(config_dir, 'zedm_data_factory.yaml'),
            condition=data_factory,
        ),
        camera_zed,
        TimerAction(period=10.0, actions=[camera_realsense]),
    ])
