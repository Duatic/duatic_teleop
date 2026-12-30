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

import argparse
import signal
import sys

import rclpy
from rclpy.experimental.events_executor import EventsExecutor
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future

from duatic_teleop_gamepad.gamepad_node import GamepadNode


def create_node(mode: str) -> GamepadNode:
    """
    Create the node of a mode.

    :param mode: ``prod`` or ``debug``.
    :returns: The node, not processing joy messages yet.
    """
    # Imported here, so prod needs neither the code nor the dependencies of debug.
    if mode == "debug":
        from duatic_teleop_gamepad.debug_gamepad import DebugGamepad

        return DebugGamepad()
    from duatic_teleop_gamepad.prod_gamepad import ProdGamepad

    return ProdGamepad()


def main() -> None:
    """Run the mode named on the command line until SIGINT or SIGTERM, then stop the robot."""
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mode",
        choices=["prod", "debug"],
        default="prod",
        help="prod only drives the base, debug also moves arms and switches controllers",
    )
    options, ros_args = parser.parse_known_args()

    # rclpy's own handlers shut the context down first, and then the last command cannot be sent.
    rclpy.init(args=sys.argv[:1] + ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = create_node(options.mode)
    stop = Future()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set_result(None))
    node.start()

    # The SingleThreadedExecutor rebuilds its wait set in Python on every wakeup, which costs more
    # CPU than the work itself at the joy rate.
    executor = EventsExecutor()
    executor.add_node(node)

    try:
        executor.spin_until_future_complete(stop)
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
