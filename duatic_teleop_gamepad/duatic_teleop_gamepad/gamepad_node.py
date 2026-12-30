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
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from sensor_msgs.msg import Joy

# A gamepad that is silent for this long counts as released.
JOY_TIMEOUT_S = 0.3
PROCESS_RATE_HZ = 100.0


class GamepadNode(Node):
    """
    Reads the gamepad and its deadman button. A mode derives from it and acts on them.

    :ivar button_mapping: Joy button index of each function.
    :ivar axis_mapping: Joy axis indices of the sticks and the triggers.
    :ivar dpad_mapping: Joy indices of the D-pad and the component each direction focuses.
    :ivar deadman_active: Whether the deadman button was held at the last processing step.
    """

    def __init__(self) -> None:
        """Load the gamepad mapping and listen to joy. Nothing is processed before start()."""
        super().__init__("gamepad_interface")

        config_path = os.path.join(
            get_package_share_directory("duatic_teleop_gamepad"),
            "config",
            "gamepad_config.yaml",
        )
        with open(config_path) as file:
            config = yaml.safe_load(file)["gamepad_node"]["ros__parameters"]
        self.button_mapping = config["button_mapping"]
        self.axis_mapping = config["axis_mapping"]
        self.dpad_mapping = config["dpad_mapping"]

        self.latest_joy_msg: Joy | None = None
        self.joy_received_at = 0.0
        self.deadman_active = False
        self.create_subscription(Joy, "joy", self.joy_callback, 10)

    def start(self) -> None:
        """Start processing the joy messages."""
        self.create_timer(1.0 / PROCESS_RATE_HZ, self.process_joy_input)

    def joy_callback(self, msg: Joy) -> None:
        """
        Keep the message for the next processing step.

        :param msg: Current gamepad state.
        """
        self.latest_joy_msg = msg
        self.joy_received_at = time.monotonic()

    def process_joy_input(self) -> None:
        """Hand the latest joy message to the mode, once there is one."""
        msg = self.latest_joy_msg
        if msg is None:
            return
        # A gamepad that went silent no longer holds the deadman.
        fresh = time.monotonic() - self.joy_received_at <= JOY_TIMEOUT_S
        was_active = self.deadman_active
        self.deadman_active = fresh and self.button(msg, "dead_man_switch") == 1
        self.update(msg, self.deadman_active != was_active)

    def button(self, msg: Joy, name: str) -> int:
        """
        Read a mapped button.

        :param msg: Gamepad state.
        :param name: Function of the button in ``button_mapping``.
        :returns: 1 while it is pressed, else 0. 0 as well when the gamepad has no such button.
        """
        index = self.button_mapping.get(name)
        if index is None or index >= len(msg.buttons):
            return 0
        return msg.buttons[index]

    def update(self, msg: Joy, deadman_changed: bool) -> None:
        """
        Act on the gamepad state. Called at ``PROCESS_RATE_HZ``.

        :param msg: Latest gamepad state, which may be old while the deadman is not held.
        :param deadman_changed: Whether ``deadman_active`` changed since the last call.
        """
        raise NotImplementedError

    def stop(self) -> None:
        """Command standstill if the deadman is held. Called once before the node ends."""
        raise NotImplementedError
