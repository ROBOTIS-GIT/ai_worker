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
    switch.device = 'mock'
    switch.keys = set()
    switch.sync_lost = False
    switch.state_pub = Mock()
    switch.heartbeat = Mock()
    switch.fd = 5
    return switch


def test_only_forward_leader_heartbeat_while_pedal_is_connected_and_synced():
    switch = reader()
    message = object()
    switch.publish_state()
    switch.heartbeat.publish.assert_not_called()
    switch.forward_heartbeat(message)
    switch.on_event(EV_SYN, SYN_DROPPED, 0)
    switch.forward_heartbeat(message)
    switch.sync_lost = False
    switch.fd = None
    switch.forward_heartbeat(message)
    switch.heartbeat.publish.assert_called_once_with(message)


def test_all_pedal_combinations_and_releases():
    switch = reader()
    switch.publish_state()
    for key in (KEY_LEFT, KEY_MIDDLE, KEY_RIGHT):
        for value in (1, 2, 1, 0, 0):
            switch.on_event(EV_KEY, key, value)
    for key in (KEY_LEFT, KEY_RIGHT, KEY_MIDDLE):
        switch.on_event(EV_KEY, key, 1)
    switch.on_event(EV_KEY, KEY_LEFT, 0)
    switch.on_event(EV_KEY, KEY_RIGHT, 0)
    switch.on_event(EV_KEY, KEY_LEFT, 1)
    assert [c.args[0].data for c in switch.state_pub.publish.call_args_list] == [
        0, 1, 0, 2, 0, 4, 0, 1, 5, 7, 6, 2, 3]


def test_resync_reports_held_keys_without_replaying_events():
    switch = reader()

    def read_keys(fd, request, bits, mutate):
        for key in (KEY_MIDDLE, KEY_LEFT):
            bits[key // 8] |= 1 << (key % 8)

    switch.on_event(EV_SYN, SYN_DROPPED, 0)
    switch.on_event(EV_KEY, KEY_RIGHT, 1)
    with patch('ffw_bringup.foot_switch.fcntl.ioctl', side_effect=read_keys):
        switch.on_event(EV_SYN, SYN_REPORT, 0)
    switch.on_event(EV_KEY, KEY_LEFT, 1)
    switch.state_pub.publish.assert_called_once()
    assert switch.state_pub.publish.call_args.args[0].data == 3


def test_disconnect_stops_updates_and_reopen_clears_old_pedals():
    switch = reader()
    switch.on_event(EV_KEY, KEY_RIGHT, 1)
    switch.get_logger = Mock()
    with patch('ffw_bringup.foot_switch.os.read', return_value=b''), \
            patch('ffw_bringup.foot_switch.os.close'):
        switch.poll()
    assert switch.fd is None
    switch.forward_heartbeat(object())
    switch.heartbeat.publish.assert_not_called()
    switch.next_open = 0.0
    with patch('ffw_bringup.foot_switch.os.open', return_value=6), \
            patch('ffw_bringup.foot_switch.fcntl.ioctl'), \
            patch('ffw_bringup.foot_switch.os.read', side_effect=BlockingIOError):
        switch.poll()
    assert [c.args[0].data for c in switch.state_pub.publish.call_args_list] == [4, 0]
