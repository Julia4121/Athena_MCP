"""Publish a stationary Offboard setpoint using PX4's own boot clock.

This is ordinary PX4 ROS 2 code that needs only rclpy and px4_msgs, so it runs
unchanged on the vehicle once testing is over. During an Athena test, Athena
launches it through a wrapper that remaps its ``/fmu/in/*`` topics to the
test's FlightSession; the node itself knows nothing about Athena.
"""

from __future__ import annotations

import re
import time

import rclpy
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# PX4's uXRCE-DDS telemetry publishers are best effort and transient local.
PX4_TELEMETRY_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
RATE_HZ = 20
# Stop stamping setpoints when PX4 telemetry is older than this.
STALE_TELEMETRY_NS = 2_000_000_000


def published_px4_topic(node: Node, base: str) -> str | None:
    """The published PX4 topic for ``base``: the exact name or its highest ``_vN`` version."""

    pattern = re.compile(re.escape(base) + r"(?:_v(\d+))?")
    found = [
        (int(match.group(1) or 0), name)
        for name, _types in node.get_topic_names_and_types()
        if (match := pattern.fullmatch(name)) and node.count_publishers(name) > 0
    ]
    return max(found)[1] if found else None


class Px4Clock:
    """PX4 boot time in microseconds, estimated from the latest PX4 telemetry."""

    def __init__(self) -> None:
        self._timestamp_us: int | None = None
        self._received_ns = 0

    def observe(self, message: VehicleStatus) -> None:
        if message.timestamp > 0:
            self._timestamp_us = int(message.timestamp)
            self._received_ns = time.monotonic_ns()

    def now_us(self) -> int | None:
        """PX4 time now, or None while PX4 telemetry is missing or stale."""

        age_ns = time.monotonic_ns() - self._received_ns
        if self._timestamp_us is None or not 0 <= age_ns <= STALE_TELEMETRY_NS:
            return None
        return self._timestamp_us + age_ns // 1000


class Heartbeat(Node):
    def __init__(self) -> None:
        super().__init__("athena_offboard_heartbeat")
        self.px4_clock = Px4Clock()
        self.position: VehicleLocalPosition | None = None
        self.subscribed = False
        self.mode = OffboardControlMode(position=True)
        self.setpoint: TrajectorySetpoint | None = None
        self.mode_publisher = None
        self.setpoint_publisher = None
        # A steady timer keeps the stream regular even when no ROS clock runs.
        self.create_timer(1.0 / RATE_HZ, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_position(self, message: VehicleLocalPosition) -> None:
        if message.xy_valid and message.z_valid:
            self.position = message

    def _subscribe_when_published(self) -> None:
        status_topic = published_px4_topic(self, "/fmu/out/vehicle_status")
        position_topic = published_px4_topic(self, "/fmu/out/vehicle_local_position")
        if status_topic and position_topic:
            self.create_subscription(VehicleStatus, status_topic, self.px4_clock.observe, PX4_TELEMETRY_QOS)
            self.create_subscription(VehicleLocalPosition, position_topic, self._on_position, PX4_TELEMETRY_QOS)
            self.subscribed = True

    def _tick(self) -> None:
        if not self.subscribed:
            self._subscribe_when_published()
            return
        now_us = self.px4_clock.now_us()
        if now_us is None:
            return
        if self.setpoint is None:
            if self.position is None:
                return
            # Hold the position where the stream starts.
            self.setpoint = TrajectorySetpoint(
                position=[self.position.x, self.position.y, self.position.z], yaw=self.position.heading,
            )
            self.mode_publisher = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
            self.setpoint_publisher = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10)
            self.get_logger().info("Publishing a stationary PX4-timed Offboard stream.")
        self.mode.timestamp = self.setpoint.timestamp = now_us
        self.mode_publisher.publish(self.mode)
        self.setpoint_publisher.publish(self.setpoint)


def main() -> None:
    rclpy.init()
    node = Heartbeat()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
