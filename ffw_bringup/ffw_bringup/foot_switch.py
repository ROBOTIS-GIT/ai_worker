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

"""PCsensor three-pedal keyboard input for the leader."""

import fcntl
import os
import struct
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robotis_interfaces.srv import SetPreset
from std_msgs.msg import Bool, Empty


DEVICE = '/dev/input/by-id/usb-PCsensor_FootSwitch-event-kbd'
EVENT = struct.Struct('@llHHi')
EVIOCGRAB = 0x40044590
EVIOCGKEY = 0x80004518
KEY_LEFT, KEY_MIDDLE, KEY_RIGHT = 30, 48, 46  # A, B, C
EV_SYN, EV_KEY = 0, 1
SYN_REPORT, SYN_DROPPED = 0, 3


class FootSwitch(Node):

    def __init__(self):
        super().__init__('foot_switch')
        self.device = self.declare_parameter('device', DEVICE).value
        self.middle = self.create_publisher(Bool, 'foot_switch/middle_pedal', 1)
        self.preset = self.create_client(SetPreset, '/set_preset')
        self.fd = None
        self.keys = set()
        self.sync_lost = False
        self.next_open = 0.0
        self.next_heartbeat = 0.0
        # Data Factory only: never generate a leader heartbeat from the pedal timer.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.heartbeat = self.create_publisher(Empty, 'heartbeat', qos)
        self.create_subscription(
            Empty, 'foot_switch/leader_heartbeat', self.forward_heartbeat, qos)
        self.create_timer(0.01, self.poll)

    def forward_heartbeat(self, msg):
        if self.fd is not None and not self.sync_lost:
            self.heartbeat.publish(msg)

    def close(self):
        if self.fd is not None:
            os.close(self.fd)  # Also releases EVIOCGRAB.
            self.fd = None

    def publish_middle(self):
        self.middle.publish(Bool(data=KEY_MIDDLE in self.keys))
        self.next_heartbeat = time.monotonic() + 0.05

    def sync_keys(self):
        bits = bytearray(max(KEY_LEFT, KEY_MIDDLE, KEY_RIGHT) // 8 + 1)
        fcntl.ioctl(self.fd, EVIOCGKEY | (len(bits) << 16), bits, True)
        self.keys = {key for key in (KEY_LEFT, KEY_MIDDLE, KEY_RIGHT)
                     if bits[key // 8] & (1 << (key % 8))}
        self.sync_lost = False
        self.publish_middle()

    def on_event(self, kind, code, value):
        if kind == EV_SYN and code == SYN_DROPPED:
            self.sync_lost = True
            return
        if self.sync_lost:
            if kind == EV_SYN and code == SYN_REPORT:
                self.sync_keys()
            return
        if kind != EV_KEY or code not in (KEY_LEFT, KEY_MIDDLE, KEY_RIGHT):
            return
        if value not in (0, 1) or bool(value) == (code in self.keys):
            return
        if value:
            self.keys.add(code)
        else:
            self.keys.discard(code)
        if code == KEY_MIDDLE:
            self.publish_middle()
        elif value:
            arm = 'left' if code == KEY_LEFT else 'right'
            if not self.preset.service_is_ready():
                self.get_logger().warning(f'Skipping {arm} READY: /set_preset unavailable')
                return
            request = SetPreset.Request(target_arm=arm)
            if code == KEY_LEFT:
                request.left_preset_id = 1
            else:
                request.right_preset_id = 1
            self.preset.call_async(request).add_done_callback(self.preset_result)

    def preset_result(self, future):
        try:
            response = future.result()
        except Exception as error:
            self.get_logger().warning(f'/set_preset failed: {error}')
            return
        if not response.accepted:
            self.get_logger().warning(response.message)

    def poll(self):
        now = time.monotonic()
        try:
            if self.fd is None:
                if now < self.next_open:
                    return
                self.fd = os.open(self.device, os.O_RDONLY | os.O_NONBLOCK)
                fcntl.ioctl(self.fd, EVIOCGRAB, 1)
                self.sync_keys()
                self.get_logger().info(f'Opened foot switch {self.device}')
            while True:
                try:
                    data = os.read(self.fd, EVENT.size * 64)
                except BlockingIOError:
                    break
                if not data or len(data) % EVENT.size:
                    raise OSError('Incomplete input event stream')
                for _, _, kind, code, value in EVENT.iter_unpack(data):
                    self.on_event(kind, code, value)
            if not self.sync_lost and now >= self.next_heartbeat:
                self.publish_middle()
        except OSError as error:
            self.close()
            # Allow the follower watchdog (1 s timeout, 100 ms tick) to trip before reopen.
            self.next_open = time.monotonic() + 1.25
            self.get_logger().warning(
                f'Foot switch unavailable ({self.device}): {error}', throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = FootSwitch()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
