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

from pathlib import Path
from xml.etree import ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from ffw_bringup.launch_utils import validate_robot_manager_config
import pytest
import xacro


@pytest.mark.parametrize('bad', ['true', '"false"', '1'])
def test_unsupported_torque_policy_fails_even_between_wildcard_sections(tmp_path, bad):
    config = tmp_path / 'controllers.yaml'
    config.write_text(
        '/**:\n  controller_manager:\n    ros__parameters:\n      update_rate: 100\n'
        '/**:\n  ffw_robot_manager:\n    ros__parameters:\n'
        f'      disable_torque_on_error: {bad}\n'
        '/**:\n  hand:\n    ros__parameters:\n      update_rate: 100\n')
    with pytest.raises(RuntimeError, match='disable_torque_on_error'):
        validate_robot_manager_config(config)


@pytest.mark.parametrize('model,arm,mode', [
    ('w1_follower', 'w1_follower', ''),
    ('w1_follower', 'w1_follower', '_smooth'),
    ('ffw_bg2_rev4_follower', 'ffw_bg2_follower', ''),
    ('ffw_bg2_rev4_follower', 'ffw_bg2_follower', '_smooth'),
    ('w2_follower', 'w2_follower', ''),
    ('w2_follower', 'w2_follower', '_smooth'),
    ('ffw_sg2_rev1_follower', 'ffw_sg2_follower', ''),
    ('ffw_sg2_rev1_follower', 'ffw_sg2_follower', '_smooth'),
    ('ffw_sh5_rev1_follower', 'ffw_sh5_follower', ''),
])
@pytest.mark.parametrize('mock', ['false', 'true'])
def test_dhi2_manager_interfaces(monkeypatch, model, arm, mode, mock):
    bringup = Path(get_package_share_directory('ffw_bringup'))
    validate_robot_manager_config(
        bringup / 'config' / model / f'{arm}_ai_hardware_controller.yaml')
    desc = Path(get_package_share_directory('ffw_description'))
    source = desc / 'urdf' / model / f'{arm}.urdf.xacro'
    options = {'ros2_control_type': arm + mode, 'use_mock_hardware': mock}

    def systems():
        return ET.fromstring(xacro.process_file(str(source), mappings=options).toxml()).findall(
            'ros2_control')

    monkeypatch.setenv('AI_WORKER_DHI2', 'true')
    components = systems()
    for component in components:
        params = component.findall('hardware/param')
        recovery = component.findtext("hardware/param[@name='recovery_enabled']")
        if component.get('name') == 'ffw_sg2_follower' and mock == 'false':
            assert recovery == 'true'
        else:
            assert recovery is None
        assert not any(p.get('name').endswith(('_srv_name', '_pub_msg_name')) for p in params)
    watched, = [c for c in components if
                c.findtext("hardware/param[@name='ffw_watchdog_source']") == 'true']
    assert watched.get('name') == arm
    tick = "state_interface[@name='Realtime Tick']"
    sources = [g.get('name') for g in watched.findall('gpio') if g.find(tick) is not None]
    mobile = arm not in ('w1_follower', 'ffw_bg2_follower')
    watched_ids = ['dxl1', 'dxl61'] if mobile else ['dxl1']
    assert sources == (watched_ids if mock == 'false' else [])
    if not mobile:
        assert watched.find("gpio/state_interface[@name='Present Input Voltage']") is None
    assert watched.findtext("hardware/param[@name='diagnostics_enabled']") == 'true'
    sensor, = [c for c in components if
               c.findtext("hardware/param[@name='on_change_byte_gpio']") == 'led']
    assert len(sensor.findall("gpio[@name='led']/command_interface")) == 8
    assert len(sensor.findall("gpio[@name='imu']/state_interface")) == (9 if mobile else 0)
    assert sensor.findtext("gpio[@name='led']/param[@name='ID']") == '91'
    ports = [c.findtext("hardware/param[@name='port_name']") for c in components]
    if mock == 'false':
        assert all(ports) and len(set(ports)) == len(ports)

    monkeypatch.delenv('AI_WORKER_DHI2')
    for component in systems():
        assert component.find("hardware/param[@name='recovery_enabled']") is None
        assert component.find('gpio/' + tick) is None
        assert component.find("hardware/param[@name='ffw_watchdog_source']") is None
        assert component.find("hardware/param[@name='on_change_byte_gpio']") is None
        if mock == 'false':
            assert component.find("hardware/param[@name='set_dxl_torque_srv_name']") is not None

    monkeypatch.setenv('AI_WORKER_DHI2', 'true')
    options['use_sim'] = 'true'
    for component in systems():
        assert component.find("hardware/param[@name='recovery_enabled']") is None
        assert component.find('gpio/' + tick) is None
