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

from duatic_teleop_gamepad.controllers.base_controller import BaseController
from duatic_teleop_gamepad.platform_drive import PlatformDrive


class PlatformDriveController(BaseController):
    """Handles platform drive mode."""

    def __init__(self, node, duatic_robots_helper, controller_helper=None):
        super().__init__(node, duatic_robots_helper, controller_helper)
        self.needed_capabilities = ["mobility"]
        self.drive = PlatformDrive(node, node.axis_mapping)

        # At least one of these must be present: used as a hard requirement
        self.base_needed_llcs = ["platform_velocity_controller", "mecanum_drive_controller"]
        self.potential_jtc_llcs = [
            "joint_trajectory_controller",
            "joint_trajectory_controller_hip",
            "joint_trajectory_controller_arm_left",
            "joint_trajectory_controller_arm_right",
        ]

    def get_low_level_controllers(self):
        """Returns the names of low-level controllers needed for platform drive mode."""
        found_base = self.duatic_controller_helper.get_all_controllers(self.base_needed_llcs)
        needed = found_base if found_base else [self.base_needed_llcs[0]]

        available_jtcs = self.duatic_controller_helper.get_all_controllers(self.potential_jtc_llcs)
        needed.extend(available_jtcs)

        return needed

    def reset(self) -> None:
        """Command standstill at once."""
        self.drive.reset()

    def process_input(self, joy_msg: Joy) -> None:
        """
        Drive the base while the deadman is held.

        :param joy_msg: Latest gamepad state.
        """
        if self.node.deadman_active:
            self.drive.process_input(joy_msg)
