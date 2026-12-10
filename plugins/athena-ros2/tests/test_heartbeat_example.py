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


def test_heartbeat_holds_position_in_fresh_px4_time_only() -> None:
    example = runpy.run_path(str(NODE))
    rclpy.init()
    node = example["Heartbeat"]()
    try:
        node.subscribed = True
        node._tick()
        assert node.setpoint is None
        node.px4_clock.observe(VehicleStatus(timestamp=5_000_000))
        node._on_position(VehicleLocalPosition(xy_valid=True, z_valid=True, x=1.0, y=2.0, z=-3.0, heading=0.5))
        node._tick()
        assert list(node.setpoint.position) == [1.0, 2.0, -3.0]
        assert node.setpoint.yaw == 0.5
        assert node.mode.position and node.mode.timestamp == node.setpoint.timestamp >= 5_000_000
        assert node.mode_publisher.topic_name == "/fmu/in/offboard_control_mode"
        assert node.setpoint_publisher.topic_name == "/fmu/in/trajectory_setpoint"
        # Stale PX4 telemetry stops the stream instead of guessing a time.
        node.px4_clock._received_ns = time.monotonic_ns() - 3_000_000_000
        assert node.px4_clock.now_us() is None
        stamped = node.setpoint.timestamp
        node._tick()
        assert node.setpoint.timestamp == stamped
    finally:
        node.destroy_node()
        rclpy.shutdown()
