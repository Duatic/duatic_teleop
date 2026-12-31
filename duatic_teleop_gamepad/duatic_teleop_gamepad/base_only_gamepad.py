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

import time

from duatic_teleop_gamepad.controllers.platform_drive_controller import PlatformDriveController
from duatic_teleop_gamepad.gamepad_node import GamepadNode

# A gamepad that is silent for this long counts as released.
JOY_TIMEOUT_S = 0.3


class BaseOnlyGamepad(GamepadNode):
    """Drives the mobile base and does nothing else. It never contacts controller_manager."""

    def __init__(self) -> None:
        """Set up the base drive and process the gamepad at 100 Hz."""
        super().__init__()
        self.platform_drive = PlatformDriveController(self, None, None)
        self.create_timer(1.0 / 100.0, self.process_joy_input)

    def process_joy_input(self) -> None:
        """Drive the base while the deadman is held, and command standstill once on release."""
        with self.joy_lock:
            msg = self.latest_joy_msg
            fresh = time.monotonic() - self.latest_joy_time < JOY_TIMEOUT_S
        if msg is None:
            return

        held = fresh and self._button(msg, "dead_man_switch") == 1
        if held != self.deadman_active:
            self.deadman_active = held
            self.platform_drive.reset()
        if held:
            self.platform_drive.process_input(msg)
