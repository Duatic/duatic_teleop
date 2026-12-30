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

import signal
import subprocess
import sys
import time
from unittest.mock import MagicMock

import pytest
import rclpy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import Joy

from duatic_teleop_gamepad import debug_gamepad, gamepad_node
from duatic_teleop_gamepad.controllers.platform_drive_controller import PlatformDriveController
from duatic_teleop_gamepad.debug_gamepad import DebugGamepad
from duatic_teleop_gamepad.gamepad_node import JOY_TIMEOUT_S
from duatic_teleop_gamepad.prod_gamepad import ProdGamepad

DEADMAN = 10
MENU = 6
HOME = 3
STANDSTILL = (0.0, 0.0, 0.0)


class FakeClock:
    """Stands in for ``time`` in the node. ``now`` is the monotonic time in seconds."""

    now = 100.0

    def monotonic(self) -> float:
        """
        Read the clock.

        :returns: The value of ``now``.
        """
        return self.now


@pytest.fixture
def clock(monkeypatch):
    fake = FakeClock()
    monkeypatch.setattr(gamepad_node, "time", fake)
    return fake


@pytest.fixture
def node(clock):
    rclpy.init(args=["--ros-args", "-r", "__ns:=/gamepad_interface_test"])
    node = ProdGamepad()
    node.platform_drive.twist_publisher = MagicMock()
    yield node
    node.destroy_node()
    rclpy.shutdown()


@pytest.fixture
def debug(clock, monkeypatch):
    """
    Create the debug mode on a robot that is not frozen and is in platform drive mode.

    :returns: The node. Its controller manager is a mock, its base drive is real.
    """
    rclpy.init(args=["--ros-args", "-r", "__ns:=/gamepad_interface_test"])
    monkeypatch.setattr(debug_gamepad, "DuaticRobotsHelper", MagicMock())
    monkeypatch.setattr(debug_gamepad, "ControllerManager", MagicMock())
    node = DebugGamepad()
    node.controller_manager.is_freeze_active = False
    controller = PlatformDriveController(node, MagicMock(), MagicMock())
    controller.drive.twist_publisher = MagicMock()
    node.platform_drive = controller.drive
    node.controller_manager.get_current_controller.return_value = controller
    yield node
    node.destroy_node()
    rclpy.shutdown()


def step(node, held=True, axes=(0.0, 1.0, 0.0, 0.0), buttons=15, also=()):
    """
    Feed one joy message and process it.

    :param node: Node under test.
    :param held: Whether the deadman button is pressed, if the message has that many buttons.
    :param axes: Stick positions, -1 to 1.
    :param buttons: Number of buttons the gamepad reports.
    :param also: Indices of further buttons that are pressed.
    """
    pressed = [int(i in also) for i in range(buttons)]
    if DEADMAN < buttons:
        pressed[DEADMAN] = int(held)
    node.joy_callback(Joy(axes=[float(a) for a in axes], buttons=pressed))
    node.process_joy_input()


def sent(node):
    """
    List the velocities published since the last call.

    :param node: Node under test.
    :returns: One (linear x, linear y, angular z) per message, in m/s and rad/s.
    """
    publish = node.platform_drive.twist_publisher.publish
    twists = [call.args[0].twist for call in publish.call_args_list]
    publish.reset_mock()
    return [(t.linear.x, t.linear.y, t.angular.z) for t in twists]


def drive(node):
    """
    Drive forward until the base is commanded to move.

    :param node: Node under test.
    """
    for _ in range(3):
        step(node)
    assert sent(node)[-1][0] > 0.0


@pytest.mark.parametrize(
    "axes, moving",
    [((0, 1, 0, 0), 0), ((1, 0, 0, 0), 1), ((0, 0, 1, 0), 2), ((0, 0, 0, 1), None)],
)
def test_each_stick_axis_moves_its_own_direction(node, axes, moving):
    for _ in range(3):
        step(node, axes=axes)
    assert [v > 0.0 for v in sent(node)[-1]] == [i == moving for i in range(3)]


def test_nothing_is_sent_without_the_deadman(node):
    step(node, held=False)
    assert sent(node) == []


def test_releasing_the_deadman_commands_standstill_once(node):
    drive(node)
    step(node, held=False)
    step(node, held=False)
    assert sent(node) == [STANDSTILL]


def test_a_silent_gamepad_commands_standstill(node, clock):
    drive(node)
    clock.now += JOY_TIMEOUT_S + 0.01
    node.process_joy_input()
    node.process_joy_input()
    assert sent(node) == [STANDSTILL]


def test_pressing_the_deadman_again_ramps_up_from_zero(node):
    drive(node)
    step(node, held=False)
    sent(node)
    step(node)
    standstill, first = sent(node)
    assert standstill == STANDSTILL
    assert 0.0 < first[0] <= node.platform_drive.accel_limit * 0.1


def test_a_gamepad_without_the_mapped_button_never_drives(node):
    step(node, buttons=DEADMAN)
    assert sent(node) == []


def test_a_gamepad_without_the_mapped_axes_commands_standstill(node):
    step(node, axes=(0.0, 1.0))
    assert set(sent(node)) == {STANDSTILL}


def test_debug_drives_and_stops_on_release_and_silence(debug, clock):
    drive(debug)
    step(debug, held=False)
    assert sent(debug) == [STANDSTILL]
    drive(debug)
    clock.now += JOY_TIMEOUT_S + 0.01
    debug.process_joy_input()
    assert sent(debug) == [STANDSTILL]


def test_debug_stops_when_the_robot_freezes(debug):
    drive(debug)
    debug.controller_manager.is_freeze_active = True
    step(debug)
    step(debug)
    assert sent(debug) == [STANDSTILL]


def test_debug_switches_controllers_once_per_press_of_the_menu_button(debug):
    step(debug, held=False, also=[MENU])
    step(debug, held=False, also=[MENU])
    debug.controller_manager.switch_to_next_controller.assert_called_once_with()


def test_debug_moves_home_only_while_the_deadman_is_held(debug):
    debug.move_home_pub = MagicMock()
    step(debug, held=False, also=[HOME])
    debug.move_home_pub.publish.assert_not_called()
    step(debug, also=[HOME])
    step(debug, held=False, also=[HOME])
    assert [c.args[0].data for c in debug.move_home_pub.publish.call_args_list] == [True, False]


def test_prod_loads_nothing_that_could_switch_controllers():
    code = (
        "import sys; import duatic_teleop_gamepad.main, duatic_teleop_gamepad.prod_gamepad;"
        "sys.exit(any('controller' in m for m in sys.modules if m.startswith('duatic')))"
    )
    assert subprocess.run([sys.executable, "-c", code]).returncode == 0


@pytest.fixture
def robot():
    """
    Stand in for a robot with a gamepad held at full forward.

    :returns: The node to spin, and the list its received forward velocities in m/s are added to.
    """
    rclpy.init(args=["--ros-args", "-r", "__ns:=/gamepad_interface_test"])
    robot = rclpy.create_node("robot")
    velocities = []
    robot.create_subscription(
        TwistStamped, "cmd_vel_smoothed", lambda msg: velocities.append(msg.twist.linear.x), 10
    )
    joy = robot.create_publisher(Joy, "joy", 10)
    held = Joy(axes=[0.0, 1.0, 0.0, 0.0], buttons=[int(i == DEADMAN) for i in range(15)])
    robot.create_timer(0.02, lambda: joy.publish(held))
    yield robot, velocities
    robot.destroy_node()
    rclpy.shutdown()


@pytest.mark.parametrize("signum", [signal.SIGINT, signal.SIGTERM])
def test_stopping_the_node_while_driving_commands_standstill(robot, signum):
    robot, velocities = robot
    process = subprocess.Popen(
        [sys.executable, "-c", "from duatic_teleop_gamepad.main import main; main()"]
        + ["--ros-args", "-r", "__ns:=/gamepad_interface_test"]
    )
    try:
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline and not (velocities and velocities[-1] > 0.0):
            rclpy.spin_once(robot, timeout_sec=0.1)
        assert velocities[-1] > 0.0

        process.send_signal(signum)
        while time.monotonic() < deadline and velocities[-1] != 0.0:
            rclpy.spin_once(robot, timeout_sec=0.1)
        assert velocities[-1] == 0.0
        assert process.wait(timeout=5.0) == 0
    finally:
        process.kill()
        process.wait()
