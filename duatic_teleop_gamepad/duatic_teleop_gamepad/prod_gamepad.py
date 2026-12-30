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

from sensor_msgs.msg import Joy

from duatic_teleop_gamepad.gamepad_node import GamepadNode
from duatic_teleop_gamepad.platform_drive import PlatformDrive


class ProdGamepad(GamepadNode):
    """Turns joy messages into velocity commands for the mobile base and does nothing else."""

    def __init__(self) -> None:
        """Set up the base drive."""
        super().__init__()
        self.platform_drive = PlatformDrive(self, self.axis_mapping)
        self.get_logger().info("Gamepad ready in prod mode: hold the deadman button to drive.")

    def update(self, msg: Joy, deadman_changed: bool) -> None:
        """
        Command the base while the deadman is held, and standstill once on press and release.

        :param msg: Latest gamepad state.
        :param deadman_changed: Whether the deadman was just pressed or released.
        """
        if deadman_changed:
            self.platform_drive.reset()
        if self.deadman_active:
            self.platform_drive.process_input(msg)

    def stop(self) -> None:
        """Command standstill if the deadman is held."""
        if self.deadman_active:
            self.platform_drive.reset()
