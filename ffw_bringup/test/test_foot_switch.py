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

from unittest.mock import Mock, patch

from ffw_bringup.foot_switch import (
    EV_KEY, EV_SYN, FootSwitch, KEY_LEFT, KEY_MIDDLE, KEY_RIGHT, SYN_DROPPED, SYN_REPORT,
)


def reader():
    switch = object.__new__(FootSwitch)
    switch.keys = set()
    switch.sync_lost = False
    switch.middle = Mock()
    switch.heartbeat = Mock()
    switch.preset = Mock()
    switch.get_logger = Mock()
    switch.fd = 5
    return switch


def test_only_forward_leader_heartbeat_while_pedal_is_connected_and_synced():
    switch = reader()
    message = object()
    switch.publish_middle()
    switch.heartbeat.publish.assert_not_called()
    switch.forward_heartbeat(message)
    switch.on_event(EV_SYN, SYN_DROPPED, 0)
    switch.forward_heartbeat(message)
    switch.sync_lost = False
    switch.fd = None
    switch.forward_heartbeat(message)
    switch.heartbeat.publish.assert_called_once_with(message)


def test_side_pedals_send_one_ready_request_per_press_to_the_correct_arm():
    switch = reader()
    for key in (KEY_LEFT, KEY_RIGHT):
        for value in (1, 2, 1, 0, 0):
            switch.on_event(EV_KEY, key, value)
    requests = [call.args[0] for call in switch.preset.call_async.call_args_list]
    assert [(r.target_arm, r.left_preset_id, r.right_preset_id) for r in requests] == [
        ('left', 1, 0), ('right', 0, 1)]
    switch.middle.publish.assert_not_called()


def test_middle_only_changes_the_modifier_and_missing_service_does_not_replay():
    switch = reader()
    for value in (1, 2, 0):
        switch.on_event(EV_KEY, KEY_MIDDLE, value)
    assert [c.args[0].data for c in switch.middle.publish.call_args_list] == [True, False]
    switch.preset.service_is_ready.return_value = False
    switch.on_event(EV_KEY, KEY_LEFT, 1)
    switch.preset.service_is_ready.return_value = True
    switch.on_event(EV_KEY, KEY_LEFT, 2)
    switch.on_event(EV_KEY, KEY_LEFT, 0)
    switch.preset.call_async.assert_not_called()


def test_resync_reads_held_keys_without_replaying_a_preset():
    switch = reader()

    def read_keys(fd, request, bits, mutate):
        for key in (KEY_MIDDLE, KEY_LEFT):
            bits[key // 8] |= 1 << (key % 8)

    switch.on_event(EV_SYN, SYN_DROPPED, 0)
    switch.on_event(EV_KEY, KEY_RIGHT, 1)
    with patch('ffw_bringup.foot_switch.fcntl.ioctl', side_effect=read_keys):
        switch.on_event(EV_SYN, SYN_REPORT, 0)
    switch.on_event(EV_KEY, KEY_LEFT, 1)
    switch.preset.call_async.assert_not_called()
    assert switch.middle.publish.call_args.args[0].data
