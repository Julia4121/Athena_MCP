"""The Offboard heartbeat example is standalone PX4 code that stamps PX4 time."""

from __future__ import annotations

import ast
import runpy
import time
from pathlib import Path

import rclpy
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus

EXAMPLE = Path(__file__).resolve().parents[1] / "skills/ros2-gazebo-testing/assets/offboard-heartbeat"
NODE = EXAMPLE / "athena_offboard_heartbeat/heartbeat.py"


def test_heartbeat_needs_only_rclpy_and_px4_msgs() -> None:
    modules = {
        (node.module if isinstance(node, ast.ImportFrom) else alias.name).split(".")[0]
        for node in ast.walk(ast.parse(NODE.read_text(encoding="utf-8")))
        if isinstance(node, ast.Import | ast.ImportFrom) for alias in node.names
    }
    assert modules <= {"__future__", "re", "time", "rclpy", "px4_msgs"}
    manifest = (EXAMPLE / "package.xml").read_text(encoding="utf-8")
    assert "<exec_depend>sim_bringup</exec_depend>" not in manifest


class _Recorder:
    def __init__(self) -> None:
        self.messages: list = []

    def publish(self, message) -> None:
        self.messages.append(message)


def test_heartbeat_primes_always_and_holds_position_only_in_offboard() -> None:
    example = runpy.run_path(str(NODE))
    rclpy.init()
    node = example["Heartbeat"]()
    try:
        node.subscribed = True
        node._tick()
        assert node.mode_publisher is None  # No PX4 time yet.
        position = VehicleStatus.NAVIGATION_STATE_POSCTL
        offboard = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        node._on_status(VehicleStatus(timestamp=5_000_000, nav_state=position))
        node._on_position(VehicleLocalPosition(xy_valid=True, z_valid=True, x=1.0, y=2.0, z=-3.0, heading=0.5))
        node._tick()
        assert node.mode_publisher.topic_name == "/fmu/in/offboard_control_mode"
        assert node.setpoint_publisher.topic_name == "/fmu/in/trajectory_setpoint"
        heartbeats, setpoints = node.mode_publisher, node.setpoint_publisher = _Recorder(), _Recorder()
        node._tick()
        # Position mode: the heartbeat primes Offboard, but no setpoint mixes into Position.
        assert len(heartbeats.messages) == 1 and node.mode.position and node.mode.timestamp >= 5_000_000
        assert setpoints.messages == [] and node.setpoint is None

        node._on_status(VehicleStatus(timestamp=5_100_000, nav_state=offboard))
        node._tick()
        held = setpoints.messages[-1]
        assert list(held.position) == [1.0, 2.0, -3.0] and held.yaw == 0.5
        assert held.timestamp == node.mode.timestamp >= 5_100_000

        # Leaving Offboard stops the setpoints on the next tick; the heartbeat goes on.
        node._on_status(VehicleStatus(timestamp=5_200_000, nav_state=position))
        sent = len(setpoints.messages)
        node._tick()
        assert len(setpoints.messages) == sent and node.setpoint is None
        assert len(heartbeats.messages) == 3

        # The next engagement holds where it starts.
        node._on_position(VehicleLocalPosition(xy_valid=True, z_valid=True, x=4.0, y=2.0, z=-3.0, heading=0.5))
        node._on_status(VehicleStatus(timestamp=5_300_000, nav_state=offboard))
        node._tick()
        assert list(setpoints.messages[-1].position) == [4.0, 2.0, -3.0]

        # Stale PX4 telemetry stops the whole stream instead of guessing a time.
        node.px4_clock._received_ns = time.monotonic_ns() - 3_000_000_000
        assert node.px4_clock.now_us() is None
        counts = len(heartbeats.messages), len(setpoints.messages)
        node._tick()
        assert (len(heartbeats.messages), len(setpoints.messages)) == counts
    finally:
        node.destroy_node()
        rclpy.shutdown()
