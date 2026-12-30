# Copyright 2026 ROBOTIS CO., LTD.
# SPDX-License-Identifier: Apache-2.0
"""Choose a read-only broadcaster from the same URDF used for W2 bringup."""

from pathlib import Path
from tempfile import TemporaryDirectory
from xml.etree import ElementTree


def select_profile(xml, expected_model):
    root = ElementTree.fromstring(xml)
    if root.get('name') != expected_model or root.tag != 'robot':
        raise ValueError('Unexpected W2 robot description')
    links = {link.get('name') for link in root.findall('link')}
    tools = []
    for side in ('right', 'left'):
        wrist = f'arm_{side[0]}_link7'
        options = {
            f'gripper_{side[0]}_hx2_d1_base': 'ai-worker-w2',
            f'hx5_d20_{side}_base': 'ai-worker-w2-hx5',
        }
        found = [joint.find('child').get('link') for joint in root.findall('joint')
                 if joint.find('parent').get('link') == wrist
                 and joint.find('child').get('link') in options]
        if len(found) != 1 or wrist not in links or found[0] not in links:
            raise ValueError(f'Cannot identify the {side} W2 attachment')
        tools.append(options[found[0]])
    supported = {'w2_follower': 'ai-worker-w2', 'w2_hx5_follower': 'ai-worker-w2-hx5'}
    if tools != [supported.get(expected_model)] * 2:
        raise ValueError('W2 attachment pair does not match the hardware controller layout')
    return tools[0]


def broadcaster(xml, model):
    # Optional dependency. Never spawn or probe hardware during validation.
    from ament_index_python.packages import get_package_share_directory
    from cyclo_diagnostics.controller import inspect_description
    from cyclo_diagnostics.schema import load_config
    from launch.actions import GroupAction, IncludeLaunchDescription
    from launch.launch_description_sources import PythonLaunchDescriptionSource

    preset = select_profile(xml, model)
    config = load_config(preset)
    with TemporaryDirectory(prefix='w2_status_') as tmp:
        path = Path(tmp) / 'robot.urdf'
        path.write_text(xml, encoding='utf-8')
        report = inspect_description(config, path)
        if report['diagnostics_disabled']:
            raise RuntimeError('W2 DHI diagnostics are disabled for the selected devices')
    launch = Path(get_package_share_directory('cyclo_diagnostics')) / 'launch' / 'broadcaster.launch.py'
    if not launch.is_file():
        raise RuntimeError('Missing cyclo_diagnostics broadcaster launch file')
    return GroupAction(actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(launch)),
        launch_arguments={'config': preset}.items(),
    )])
