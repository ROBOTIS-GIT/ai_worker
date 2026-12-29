#!/usr/bin/env python3
#
# Copyright 2026 ROBOTIS CO., LTD.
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
# Author: Hyunwoo Nam

"""Resolve each AI Worker hand before descriptions or controllers start."""

from launch.actions import SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from robotis_hand_bringup.hand_detection import detect_hand_models


def resolve_hand_models(context):
    """Detect automatic selections in one port session and retain explicit selections."""
    controllers = {140: 'hand_left', 110: 'hand_right'}
    shared = LaunchConfiguration('hand', default='auto')
    requested = {
        controller_id: LaunchConfiguration(argument, default=shared).perform(context)
        for controller_id, argument in controllers.items()
    }
    for controller_id, model in requested.items():
        if model not in ('auto', 'hx5_d20_rev2', 'hx5_d20_rev3'):
            raise RuntimeError(f'Unsupported {controllers[controller_id]} model: {model}')

    offline = any(
        IfCondition(LaunchConfiguration(argument, default='false')).evaluate(context)
        for argument in ('use_sim', 'use_mock_hardware'))
    automatic = tuple(i for i, model in requested.items() if model == 'auto')
    if automatic and not offline:
        port_name = LaunchConfiguration('port_name').perform(context)
        detected = detect_hand_models(port_name, automatic)
        message = f'Hand detection on {port_name}: '
    else:
        detected = {i: 'hx5_d20_rev2' for i in automatic}
        message = 'Using hand models' + (' for simulation/mock hardware' if offline else '')
        message += ': '

    models = {i: detected[i] if model == 'auto' else model for i, model in requested.items()}
    get_logger('hand_detection').info(message + ', '.join(
        f'ID {i} -> {model}' for i, model in models.items()))
    return [SetLaunchConfiguration(argument, models[i]) for i, argument in controllers.items()]
