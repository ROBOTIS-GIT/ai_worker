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
from ffw_bringup.launch_utils import managed_controllers, validate_robot_manager_config
import pytest
import xacro
import yaml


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
    ('w2_hx5_follower', 'w2_hx5_follower', ''),
    ('w2_hx5_follower', 'w2_hx5_follower', '_smooth'),
    ('w2_follower', 'w2_follower', ''),
    ('w2_follower', 'w2_follower', '_smooth'),
    ('ffw_sg2_rev1_follower', 'ffw_sg2_follower', ''),
    ('ffw_sg2_rev1_follower', 'ffw_sg2_follower', '_smooth'),
    ('ffw_sh5_rev1_follower', 'ffw_sh5_follower', ''),
])
@pytest.mark.parametrize('mock', ['false', 'true'])
def test_dhi2_manager_interfaces(monkeypatch, model, arm, mode, mock):
    bringup = Path(get_package_share_directory('ffw_bringup'))
    config = bringup / 'config' / model / f'{arm}_ai_hardware_controller.yaml'
    validate_robot_manager_config(config)
    # The YAML repeats the /** scope. Read each mapping independently.
    entries = yaml.compose(config.read_text(), Loader=yaml.SafeLoader).value
    manager, = [yaml.safe_load(yaml.serialize(group))['ffw_robot_manager']['ros__parameters']
                for _, group in entries
                if any(k.value == 'ffw_robot_manager' for k, _ in group.value)]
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
    # W2 HX5 GenericSystem exposes the IMU as a sensor only. The physical
    # DynamixelHardware path must additionally expose the corresponding GPIO.
    imu_gpio = mobile and not (mock == 'true' and arm == 'w2_hx5_follower')
    assert len(sensor.findall("gpio[@name='imu']/state_interface")) == (9 if imu_gpio else 0)
    if arm == 'w2_hx5_follower':
        assert len(sensor.findall("sensor[@name='imu']/state_interface")) == 9
    assert sensor.findtext("gpio[@name='led']/param[@name='ID']") == '91'
    ports = [c.findtext("hardware/param[@name='port_name']") for c in components]
    expected = {
        'joint_state_broadcaster', 'arm_l_controller', 'arm_r_controller', 'lift_controller',
        'head_controller', 'ffw_robot_manager',
    }
    if mobile:
        expected.add('swerve_drive_controller')
    if arm in ('ffw_sh5_follower', 'w2_hx5_follower'):
        expected.update({
            'hand_l_controller', 'hand_r_controller', 'effort_l_controller',
            'effort_r_controller', 'pressure_l_broadcaster', 'pressure_r_broadcaster',
        })
    assert sorted(manager['required_controllers']) == sorted(expected)
    assert sorted(manager['required_hardware']) == sorted(c.get('name') for c in components)
    clock = "gpio[@name='led']/state_interface[@name='Millis']"
    assert (sensor.find(clock) is not None) == (mock == 'false' and not mobile)
    if mock == 'false':
        for component in components:
            enabled, = component.findall("hardware/param[@name='diagnostics_enabled']")
            assert enabled.text == 'true'
            evidence = component.findtext(
                "hardware/param[@name='diagnostics_response_evidence_enabled']")
            if component.get('name') == 'w2_hx5_follower':
                assert evidence == 'true'
            else:
                assert evidence is None
            assert component.find('gpio/state_interface') is not None
            # HealthChannel counts every distinct (comm_id, ID), including init-only
            # GPIOs. An oversized reporter throws before the component can start.
            direct = component.findtext(
                "hardware/param[@name='diagnostics_device_scope']") == 'direct_motors'
            devices = set()
            for gpio in component.findall('gpio'):
                if direct and gpio.findtext("param[@name='type']") != 'dxl':
                    continue
                device = gpio.findtext("param[@name='ID']")
                devices.add((gpio.findtext("param[@name='comm_id']", device), device))
            assert 0 < len(devices) <= 32
            if component.get('name') == 'w2_hx5_follower':
                assert direct
                assert len(devices) == 20
                assert all(comm == device for comm, device in devices)
        assert all(ports) and len(set(ports)) == len(ports)

    monkeypatch.delenv('AI_WORKER_DHI2')
    for component in systems():
        assert component.find("hardware/param[@name='recovery_enabled']") is None
        assert component.find('gpio/' + tick) is None
        assert component.find("hardware/param[@name='ffw_watchdog_source']") is None
        assert component.find("hardware/param[@name='diagnostics_response_evidence_enabled']") is None
        assert component.find("hardware/param[@name='on_change_byte_gpio']") is None
        if mock == 'false':
            assert component.find("hardware/param[@name='set_dxl_torque_srv_name']") is not None

    monkeypatch.setenv('AI_WORKER_DHI2', 'true')
    options['use_sim'] = 'true'
    for component in systems():
        assert component.find("hardware/param[@name='recovery_enabled']") is None
        assert component.find('gpio/' + tick) is None


def test_dhi2_claims_led_before_arm_controller_setup(monkeypatch):
    controls = ['arm_l_controller', 'arm_r_controller']
    monkeypatch.setenv('AI_WORKER_DHI2', 'true')
    assert managed_controllers(controls) == ['ffw_robot_manager', *controls]
    monkeypatch.delenv('AI_WORKER_DHI2')
    assert managed_controllers(controls) == [*controls, 'ffw_robot_manager']
