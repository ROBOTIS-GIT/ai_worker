# Copyright 2026 ROBOTIS CO., LTD.
# SPDX-License-Identifier: Apache-2.0
"""Check launch setup only. Never execute nodes, preflight or hardware processes."""

from pathlib import Path
import runpy
from unittest.mock import patch

import pytest

from ffw_bringup.w2_status import select_profile


ROOT = Path(__file__).resolve().parents[2]
MODELS = [('w2_follower', 'ai-worker-w2'), ('w2_hx5_follower', 'ai-worker-w2-hx5')]


@pytest.mark.parametrize('model, preset', MODELS)
def test_wrist_pair(model, preset):
    xml = (ROOT / 'ffw_description/urdf' / model / (model + '.urdf')).read_text()
    assert select_profile(xml, model) == preset
    for side in ('r', 'l'):
        with pytest.raises(ValueError):
            select_profile(xml.replace(f'parent link="arm_{side}_link7"',
                                       'parent link="missing"'), model)
    with pytest.raises(ValueError):
        select_profile(xml.replace('hx5_d20_left_base', 'gripper_l_hx2_d1_base')
                       .replace('gripper_r_hx2_d1_base', 'hx5_d20_right_base'), model)


@pytest.mark.parametrize('model, preset', MODELS)
def test_status_setup(model, preset, monkeypatch):
    pytest.importorskip('cyclo_diagnostics.controller')
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    from ffw_bringup import w2_startup, w2_status

    monkeypatch.setenv('AI_WORKER_DHI2', 'true')
    monkeypatch.setenv('AI_WORKER_DHI2_W2', 'true')
    monkeypatch.delenv('AI_WORKER_W2_HX5_PREFLIGHT', raising=False)
    module = runpy.run_path(str(ROOT / 'ffw_bringup/launch' / (model + '_ai.launch.py')))
    entities = module['generate_launch_description']().entities
    context = LaunchContext()
    for action in entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    assert context.launch_configurations['cyclo_status'] == 'false'
    context.launch_configurations['cyclo_status'] = 'true'
    setup = next(action for action in entities if isinstance(action, OpaqueFunction))
    with patch.object(w2_startup, 'preflight', return_value=None), patch.object(
            w2_status, 'select_profile', wraps=select_profile) as select:
        assert setup.execute(context)
        select.assert_called_once()
        assert select_profile(*select.call_args.args) == preset
        context.launch_configurations['use_mock_hardware'] = 'true'
        with pytest.raises(RuntimeError):
            setup.execute(context)
