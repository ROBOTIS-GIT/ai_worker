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

from unittest.mock import Mock

from ffw_bringup.joint_trajectory_executor import JointTrajectoryExecutor
import pytest
from sensor_msgs.msg import JointState


def make_executor():
    node = object.__new__(JointTrajectoryExecutor)
    node.joint_names = ['joint']
    node.current_step = 0
    node.positions_list = [[0.0], [0.5]]
    node.position_tolerance = 0.01
    node.velocity_tolerance = 0.01
    node.num_points = 4
    node.duration = 1.0
    node.goal_handle = None
    node._send_goal_future = None
    node.reached_target = False
    node.get_logger = Mock()
    node.action_client = Mock()
    node.shutdown_node = Mock()
    return node


def state(position):
    return JointState(name=['joint'], position=[position], velocity=[0.0])


def test_only_one_goal_per_step_while_waiting_for_acceptance():
    node = make_executor()
    send = node.action_client.send_goal_async
    for pos in (0.4, 0.3, 0.2, 0.1, 0.0):
        node.joint_state_callback(state(pos))
    send.assert_called_once()
    assert node.current_step == 0
    assert send.call_args.args[0].trajectory.points[0].positions[0] == pytest.approx(0.4)
    send.return_value.result.return_value.accepted = True
    node.goal_response_callback(send.return_value)
    node.joint_state_callback(state(0.0))
    assert node.current_step == 1
    for pos in (0.0, 0.2, 0.5):
        node.joint_state_callback(state(pos))
    assert send.call_count == 2
    assert send.call_args.args[0].trajectory.points[-1].positions[0] == pytest.approx(0.5)
    node.shutdown_node.assert_not_called()
    node.goal_response_callback(send.return_value)
    node.joint_state_callback(state(0.5))
    node.shutdown_node.assert_called_once_with()


@pytest.mark.parametrize('failed_response', [False, True])
def test_no_success_at_target_before_goal_acceptance(failed_response):
    node = make_executor()
    node.positions_list = [[0.0]]
    node.joint_state_callback(state(0.0))
    node.shutdown_node.assert_not_called()
    node.joint_state_callback(state(0.0))
    node.shutdown_node.assert_not_called()
    send = node.action_client.send_goal_async
    send.assert_called_once()
    if failed_response:
        send.return_value.result.side_effect = RuntimeError('server unavailable')
    else:
        send.return_value.result.return_value.accepted = False
    node.goal_response_callback(send.return_value)
    node.shutdown_node.assert_called_once_with(1)
    assert node.current_step == 0
    assert node.goal_handle is None
    node.joint_state_callback(state(0.0))
    send.assert_called_once()
