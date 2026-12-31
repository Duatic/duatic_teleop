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

from unittest.mock import MagicMock

import pytest
import rclpy
from sensor_msgs.msg import Joy

from duatic_teleop_gamepad import main
from duatic_teleop_gamepad.base_only_gamepad import JOY_TIMEOUT_S, BaseOnlyGamepad

DEADMAN = 10
STANDSTILL = 0.0


@pytest.fixture
def node():
    rclpy.init(args=["--ros-args", "-r", "__ns:=/base_only_test"])
    node = BaseOnlyGamepad()
    node.platform_drive.twist_publisher = MagicMock()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def step(node, held):
    """
    Process one joy message with the left stick fully forward.

    :param node: Node under test.
    :param held: Whether the deadman button is pressed.
    :returns: The forward velocities published for it, in m/s.
    """
    node.joy_callback(
        Joy(axes=[0.0, 1.0, 0.0, 0.0], buttons=[int(held and i == DEADMAN) for i in range(15)])
    )
    return process(node)


def process(node):
    """
    Run one processing step.

    :param node: Node under test.
    :returns: The forward velocities published in it, in m/s.
    """
    publish = node.platform_drive.twist_publisher.publish
    publish.reset_mock()
    node.process_joy_input()
    return [call.args[0].twist.linear.x for call in publish.call_args_list]


def test_drives_only_while_the_deadman_is_held(node):
    assert process(node) == []
    assert step(node, held=False) == []
    step(node, held=True)
    assert step(node, held=True)[-1] > 0.0
    assert step(node, held=False) == [STANDSTILL]
    assert step(node, held=False) == []


def test_a_silent_gamepad_stops_the_base(node):
    step(node, held=True)
    assert step(node, held=True)[-1] > 0.0
    node.latest_joy_time -= JOY_TIMEOUT_S
    assert process(node) == [STANDSTILL]


def test_never_contacts_controller_manager(node):
    assert list(node.clients) == []


@pytest.mark.parametrize(
    "arguments, started",
    [
        (["--robot", "dxtr"], "BaseOnlyGamepad"),
        (["--robot", "dxtr", "--debug"], "GamepadInterface"),
        (["--robot", "duarover"], "GamepadInterface"),
        (["--robot", "duatorso"], "GamepadInterface"),
        (["--robot", "dynaarm"], "GamepadInterface"),
    ],
)
def test_only_dxtr_without_debug_is_base_only(monkeypatch, arguments, started):
    fakes = {name: MagicMock() for name in ("BaseOnlyGamepad", "GamepadInterface")}
    for name, fake in {**fakes, "EventsExecutor": MagicMock(), "rclpy": MagicMock()}.items():
        monkeypatch.setattr(main, name, fake)
    monkeypatch.setattr("sys.argv", ["gamepad_interface", *arguments])
    main.main()
    assert [name for name, fake in fakes.items() if fake.called] == [started]
