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

import math
from typing import Any

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Joy


class PlatformDrive:
    """Turns stick positions into acceleration limited velocity commands for a mobile base."""

    def __init__(self, node: Node, axis_mapping: dict[str, Any]) -> None:
        """
        Declare the drive parameters on the node and create the publisher and subscription.

        :param node: Node that owns the parameters, the publisher and the subscription.
        :param axis_mapping: Joy axis indices, as ``axis_mapping`` in ``gamepad_config.yaml``.
        """
        self.node = node
        self.axis_mapping = axis_mapping

        # Create publisher for platform drive
        self.twist_publisher = self.node.create_publisher(TwistStamped, "cmd_vel_smoothed", 10)

        # Get control parameters from ROS parameters
        self.max_vel = self.node.declare_parameter("max_vel", 1.2).value  # m/s
        self.accel_limit = self.node.declare_parameter("accel_limit", 0.5).value  # m/s²
        self.decel_limit = self.node.declare_parameter("decel_limit", 1.5).value  # m/s²
        self.deadzone = self.node.declare_parameter("deadzone", 0.05).value
        # How far the commanded velocity may lead the measured velocity, expressed in time
        self.feedback_lead_time = self.node.declare_parameter("feedback_lead_time", 0.2).value  # s

        # Ramp state: the last velocity that was commanded, not what the platform reached
        self.cmd_linear_x = 0.0
        self.cmd_linear_y = 0.0
        self.cmd_angular_z = 0.0

        # Measured body velocity, used to keep the ramp state from running away from reality
        self.measured_linear_x = 0.0
        self.measured_linear_y = 0.0
        self.measured_angular_z = 0.0

        # Time tracking for acceleration calculations
        self.last_time = self.node.get_clock().now()

        self.node.create_subscription(Odometry, "odometry/filtered", self._odometry_callback, 1)

    def _is_valid_float(self, value):
        """Check if a value is a valid finite float."""
        return isinstance(value, (int, float)) and math.isfinite(value)

    def _clamp_value(self, value, min_val=-1.0, max_val=1.0):
        """Clamp value to specified range and ensure it's valid."""
        if not self._is_valid_float(value):
            return 0.0
        return max(min_val, min(max_val, value))

    def reset(self) -> None:
        """Command standstill at once and start the next ramp from zero."""
        self.cmd_linear_x = 0.0
        self.cmd_linear_y = 0.0
        self.cmd_angular_z = 0.0
        self._send_twist_command(0.0, 0.0, 0.0)

    def _odometry_callback(self, msg):
        """Store the platform's measured body velocity."""
        linear_x = msg.twist.twist.linear.x
        linear_y = msg.twist.twist.linear.y
        angular_z = msg.twist.twist.angular.z

        if not all(self._is_valid_float(v) for v in (linear_x, linear_y, angular_z)):
            return

        self.measured_linear_x = linear_x
        self.measured_linear_y = linear_y
        self.measured_angular_z = angular_z

    def _anchor_to_measured(self, cmd_vel, measured_vel):
        """Limit how far the ramp state may lead the velocity the platform actually reached."""
        lead = abs(self.accel_limit * self.feedback_lead_time)
        # A braking command shall never be limited.
        reached = max(0.0, measured_vel if cmd_vel >= 0.0 else -measured_vel)
        bound = reached + lead
        return self._clamp_value(cmd_vel, -bound, bound)

    def _anchor_ramp_to_odometry(self):
        """Pull the ramp state back towards the measured velocity before ramping again."""
        self.cmd_linear_x = self._anchor_to_measured(self.cmd_linear_x, self.measured_linear_x)
        self.cmd_linear_y = self._anchor_to_measured(self.cmd_linear_y, self.measured_linear_y)
        self.cmd_angular_z = self._anchor_to_measured(self.cmd_angular_z, self.measured_angular_z)

    def _apply_acceleration_limit(self, target_vel, current_vel, dt):
        """Apply acceleration limiting to smooth velocity changes."""
        if not self._is_valid_float(target_vel):
            target_vel = 0.0
        if not self._is_valid_float(current_vel):
            current_vel = 0.0
        if not self._is_valid_float(dt) or dt <= 0:
            return current_vel

        if abs(target_vel) < abs(current_vel) or target_vel * current_vel < 0:
            max_vel_change = self.decel_limit * dt
        else:
            max_vel_change = self.accel_limit * dt

        vel_diff = target_vel - current_vel

        if not self._is_valid_float(vel_diff) or not self._is_valid_float(max_vel_change):
            return 0.0

        if abs(vel_diff) <= max_vel_change:
            return target_vel
        else:
            result = current_vel + math.copysign(max_vel_change, vel_diff)
            return result if self._is_valid_float(result) else 0.0

    def process_input(self, joy_msg: Joy) -> None:
        """
        Publish the next velocity command towards the stick positions.

        The caller decides whether the base may move: this never checks the deadman. Commands
        standstill when the message lacks a mapped axis.

        :param joy_msg: Gamepad state. The left stick translates the base, the right stick's x
            axis turns it.
        """
        current_time = self.node.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        self.last_time = current_time

        if dt <= 0.001 or dt > 0.1:
            dt = 0.02

        am = self.axis_mapping
        try:
            left_stick_x = self._clamp_value(joy_msg.axes[am["left_joystick"]["x"]])  # strafe l/r
            left_stick_y = self._clamp_value(joy_msg.axes[am["left_joystick"]["y"]])  # fwd/back
            right_stick_x = self._clamp_value(joy_msg.axes[am["right_joystick"]["x"]])  # rotation
        except (IndexError, TypeError, KeyError) as e:
            self.node.get_logger().warn(f"Error reading joystick axes: {e}")
            self.reset()
            return

        if abs(left_stick_x) < self.deadzone:
            left_stick_x = 0.0
        if abs(left_stick_y) < self.deadzone:
            left_stick_y = 0.0
        if abs(right_stick_x) < self.deadzone:
            right_stick_x = 0.0

        target_linear_x = left_stick_y * self.max_vel
        target_linear_y = left_stick_x * self.max_vel
        target_angular_z = right_stick_x * self.max_vel

        self._anchor_ramp_to_odometry()

        self.cmd_linear_x = self._apply_acceleration_limit(target_linear_x, self.cmd_linear_x, dt)
        self.cmd_linear_y = self._apply_acceleration_limit(target_linear_y, self.cmd_linear_y, dt)
        self.cmd_angular_z = self._apply_acceleration_limit(
            target_angular_z, self.cmd_angular_z, dt
        )

        if not (
            self._is_valid_float(self.cmd_linear_x)
            and self._is_valid_float(self.cmd_linear_y)
            and self._is_valid_float(self.cmd_angular_z)
        ):
            self.node.get_logger().warn("Invalid velocity values calculated, sending zero command.")
            self.reset()
            return

        self._send_twist_command(self.cmd_linear_x, self.cmd_linear_y, self.cmd_angular_z)

    def _send_twist_command(self, linear_x, linear_y, angular_z):
        """Send a twist command with proper validation."""
        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.node.get_clock().now().to_msg()
        twist_msg.header.frame_id = "base_link"

        twist_msg.twist.linear.x = linear_x
        twist_msg.twist.linear.y = linear_y
        twist_msg.twist.linear.z = 0.0

        twist_msg.twist.angular.x = 0.0
        twist_msg.twist.angular.y = 0.0
        twist_msg.twist.angular.z = angular_z

        self.twist_publisher.publish(twist_msg)
