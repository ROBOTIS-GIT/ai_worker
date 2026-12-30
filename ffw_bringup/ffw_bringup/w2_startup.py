# Copyright 2026 ROBOTIS CO., LTD.
# SPDX-License-Identifier: Apache-2.0
"""One-shot W2 activation client for the dedicated W2 container."""

import fcntl
import os
from pathlib import Path
import socket
import subprocess
import sys


COMPONENTS = ('w2_sensor', 'w2_follower', 'w2_base')
HX5_COMPONENTS = ('w2_hx5_sensor', 'w2_hx5_follower', 'w2_hx5_base')
_MANAGER = '/controller_manager/'


def preflight(context):
    """Keep a launch-scoped lock and reject an existing controller manager."""
    lock = open('/tmp/ai_worker_dhi2_w2.lock', 'a', encoding='utf-8')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        context.extend_globals({'dhi2_w2_lock': lock})
        if os.environ.get('AI_WORKER_W2_LIVE') == 'true':
            if not Path('/tmp/dhi2-w2-ready').is_file():
                raise RuntimeError('W2 overlay build has not completed')
            for path in ('/dev/follower', '/dev/ttyUSB0', '/dev/ttyUSB1'):
                if not Path(path).is_char_device() or not os.access(path, os.R_OK | os.W_OK):
                    raise RuntimeError(f'W2 device missing or inaccessible: {path}')
            with socket.create_connection(('127.0.0.1', 7447), timeout=1):
                pass
        subprocess.run([sys.executable, '-m', __name__, 'check'], check=True, timeout=9)
    except BlockingIOError as exc:
        lock.close()
        raise RuntimeError('A W2 launch is already running in this container') from exc
    except BaseException:
        lock.close()
        raise


def _check(node):
    from controller_manager_msgs.srv import ListHardwareComponents

    listing = node.create_client(ListHardwareComponents, _MANAGER + 'list_hardware_components')
    if (listing.wait_for_service(timeout_sec=1.0) or
            ('controller_manager', '/') in node.get_node_names_and_namespaces() or
            node.count_publishers('/robot_description')):
        raise RuntimeError('Existing controller manager or robot description. Stop it first.')


def _activate(node, components=COMPONENTS):
    from controller_manager_msgs.srv import ListHardwareComponents, SetHardwareComponentState
    from lifecycle_msgs.msg import State
    import rclpy

    listing = node.create_client(ListHardwareComponents, _MANAGER + 'list_hardware_components')
    setting = node.create_client(
        SetHardwareComponentState, _MANAGER + 'set_hardware_component_state')

    def call(client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
        if not future.done():
            raise TimeoutError(client.srv_name)
        return future.result()

    def states():
        result = call(listing, ListHardwareComponents.Request())
        if len(result.component) != len(components):
            raise RuntimeError('Unexpected W2 hardware count')
        return {item.name: item.state.label for item in result.component}

    def change(name, target):
        request = SetHardwareComponentState.Request()
        request.name = name
        state_id = (State.PRIMARY_STATE_ACTIVE if target == 'active'
                    else State.PRIMARY_STATE_INACTIVE)
        request.target_state = State(id=state_id, label=target)
        response = call(setting, request)
        if not response.ok or response.state.id != state_id or response.state.label != target:
            raise RuntimeError(f'{name} could not enter {target}, got {response.state.label}')
        print(f'W2 startup: {name} -> {target}', flush=True)

    if not listing.wait_for_service(timeout_sec=15) or not setting.wait_for_service(timeout_sec=3):
        raise TimeoutError('W2 controller manager did not start')
    expected = dict.fromkeys(components, 'unconfigured')
    initial = states()
    if initial != expected:
        raise RuntimeError(f'Unexpected initial W2 components: {initial}')
    attempted = []
    try:
        for name in components:
            attempted.append(name)
            change(name, 'active')
            expected[name] = 'active'
            actual = states()
            if actual != expected:
                raise RuntimeError(f'Unexpected W2 activation state: {actual}')
    except Exception:
        # Never change an unexpected or unrelated manager's components.
        for name in reversed(attempted):
            try:
                if states().get(name) == 'active':
                    change(name, 'inactive')
            except Exception as exc:
                print(f'W2 rollback failed for {name}: {exc}', file=sys.stderr, flush=True)
        print('W2 startup failed. Check actual torque state before retrying.',
              file=sys.stderr, flush=True)
        raise


def main():
    """Use existing controller_manager services and exit before controllers start."""
    import rclpy

    action = {
        'check': _check,
        'activate': _activate,
        'activate-hx5': lambda node: _activate(node, HX5_COMPONENTS),
    }[sys.argv[1]]
    rclpy.init(args=[])
    node = rclpy.create_node('dhi2_w2_startup', start_parameter_services=False)
    try:
        action(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
