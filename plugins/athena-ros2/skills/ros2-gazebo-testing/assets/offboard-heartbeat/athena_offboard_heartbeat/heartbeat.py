"""Prime PX4's Offboard mode and hold position in it, using PX4's own boot clock.

The node streams ``OffboardControlMode`` all the time, which lets the pilot
(or Atlas) switch to Offboard, and sends a ``TrajectorySetpoint`` only while
PX4 is in Offboard. PX4's position controller takes the latest
``trajectory_setpoint`` in every mode, Position included, so a setpoint sent
outside Offboard would mix into whoever is flying. During an Athena test,
Atlas kills a feature that does that while the drone is armed.

This is ordinary PX4 ROS 2 code that needs only rclpy and px4_msgs, so it runs
unchanged on the vehicle once testing is over. It publishes to PX4's
``/fmu/in/*`` topics during an Athena test too; Athena only watches it and
kills it if the test's FlightSession takes over. The node knows nothing about
Athena.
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
        self.nav_state: int | None = None
        self.subscribed = False
        self.mode = OffboardControlMode(position=True)
        self.setpoint: TrajectorySetpoint | None = None
        self.mode_publisher = None
        self.setpoint_publisher = None
        # A steady timer keeps the stream regular even when no ROS clock runs.
        self.create_timer(1.0 / RATE_HZ, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _on_status(self, message: VehicleStatus) -> None:
        self.px4_clock.observe(message)
        self.nav_state = int(message.nav_state)

    def _on_position(self, message: VehicleLocalPosition) -> None:
        if message.xy_valid and message.z_valid:
            self.position = message

    def _subscribe_when_published(self) -> None:
        status_topic = published_px4_topic(self, "/fmu/out/vehicle_status")
        position_topic = published_px4_topic(self, "/fmu/out/vehicle_local_position")
        if status_topic and position_topic:
            self.create_subscription(VehicleStatus, status_topic, self._on_status, PX4_TELEMETRY_QOS)
            self.create_subscription(VehicleLocalPosition, position_topic, self._on_position, PX4_TELEMETRY_QOS)
            self.subscribed = True

    def _tick(self) -> None:
        if not self.subscribed:
            self._subscribe_when_published()
            return
        now_us = self.px4_clock.now_us()
        if now_us is None or self.position is None:
            return
        if self.mode_publisher is None:
            self.mode_publisher = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
            self.setpoint_publisher = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10)
            self.get_logger().info("Publishing a PX4-timed Offboard heartbeat.")
        # The heartbeat alone primes Offboard; PX4 ignores it in other modes.
        self.mode.timestamp = now_us
        self.mode_publisher.publish(self.mode)
        if self.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            # Setpoints only in Offboard: in any other mode they would fight
            # whoever is flying. Hold a new position at the next engagement.
            self.setpoint = None
            return
        if self.setpoint is None:
            # Hold the position where Offboard starts.
            self.setpoint = TrajectorySetpoint(
                position=[self.position.x, self.position.y, self.position.z], yaw=self.position.heading,
            )
        self.setpoint.timestamp = now_us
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
