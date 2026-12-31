#!/usr/bin/env python3

# Copyright 2026 Duatic AG
#
# Redistribution and use in source and binary forms, with or without modification, are permitted provided that
# the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice, this list of conditions, and
#    the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions, and
#    the following disclaimer in the documentation and/or other materials provided with the distribution.
#
# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or
#    promote products derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED
# WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
# PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
# ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
# TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
# HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
# NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import os
import threading
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import Joy


class GamepadNode(Node):
    """
    Reads the gamepad. What the input does is up to the derived node.

    :ivar latest_joy_msg: Last received gamepad state, None before the first one.
    :ivar latest_joy_time: When it was received, in seconds of ``time.monotonic()``.
    :ivar joy_lock: Guards the two above.
    :ivar deadman_active: Whether the deadman switch is held. Kept by the derived node.
    :ivar button_mapping: Joy button index of each function.
    :ivar axis_mapping: Joy axis indices of the sticks and triggers.
    :ivar dpad_mapping: Joy indices of the D-pad and the component each direction focuses.
    """

    def __init__(self) -> None:
        """Load the gamepad mapping and subscribe to ``joy``."""
        super().__init__("gamepad_interface")

        self.latest_joy_msg = None
        self.latest_joy_time = 0.0
        self.joy_lock = threading.Lock()
        self.deadman_active = False

        # Load gamepad mappings from YAML
        config_path = os.path.join(
            get_package_share_directory("duatic_teleop_gamepad"),
            "config",
            "gamepad_config.yaml",
        )
        with open(config_path) as file:
            config = yaml.safe_load(file)["gamepad_node"]["ros__parameters"]

        # Load configurations
        self.button_mapping = config["button_mapping"]
        self.axis_mapping = config["axis_mapping"]
        self.dpad_mapping = config.get("dpad_mapping", {})
        self.get_logger().info(f"Loaded gamepad config: {self.button_mapping}, {self.axis_mapping}")

        self.create_subscription(Joy, "joy", self.joy_callback, 10)

    def _button(self, msg, name, default=0):
        """Safely read a mapped button value, returning default if out of range.

        Guards against gamepads that report fewer buttons than the config maps,
        which would otherwise raise IndexError and kill the teleop callback.
        """
        idx = self.button_mapping.get(name)
        if idx is None or idx >= len(msg.buttons):
            return default
        return msg.buttons[idx]

    def joy_callback(self, msg: Joy):
        """Store latest joystick message."""
        with self.joy_lock:
            self.latest_joy_msg = msg
            self.latest_joy_time = time.monotonic()
