"""Republish PX4's local position as a stamped ENU pose.

The node only moves data between ROS and pose_logic. It needs rclpy, px4_msgs
and geometry_msgs, so it runs unchanged on the vehicle. Athena's test
packages are not installed there; only test/ may use them.
"""

from __future__ import annotations

import re
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from athena_feature_template.pose_logic import (
    enu_yaw_from_ned_heading,
    is_fresh,
    ned_to_enu,
    yaw_quaternion,
)

# PX4's uXRCE-DDS telemetry publishers are best effort and transient local.
PX4_TELEMETRY_QOS = QoSProfile(
    depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def published_px4_topic(node: Node, base: str) -> str | None:
    """The published PX4 topic for base: the exact name or its highest _vN version."""

    pattern = re.compile(re.escape(base) + r"(?:_v(\d+))?")
    found = [
        (int(match.group(1) or 0), name)
        for name, _types in node.get_topic_names_and_types()
        if (match := pattern.fullmatch(name)) and node.count_publishers(name) > 0
    ]
    return max(found)[1] if found else None


class PoseNode(Node):
    def __init__(self) -> None:
        super().__init__("feature_pose")
        rate_hz = self.declare_parameter("publish_rate_hz", 10.0).value
        self.stale_timeout_s = self.declare_parameter("stale_timeout_s", 0.5).value
        self.frame_id = self.declare_parameter("frame_id", "px4_local_enu").value
        if rate_hz <= 0 or self.stale_timeout_s <= 0:
            raise ValueError("publish_rate_hz and stale_timeout_s must be positive")
        self.publisher = self.create_publisher(PoseStamped, "~/pose_enu", 10)
        self.subscribed = False
        self.latest: VehicleLocalPosition | None = None
        self.latest_received_s: float | None = None
        # The ROS clock follows /clock under use_sim_time:=true; it never advances without one.
        self.create_timer(1.0 / rate_hz, self._tick)

    def _on_position(self, message: VehicleLocalPosition) -> None:
        # Ignore reordered samples and invalid estimates.
        if self.latest is not None and message.timestamp < self.latest.timestamp:
            return
        if message.xy_valid and message.z_valid:
            self.latest = message
            self.latest_received_s = time.monotonic()

    def _tick(self) -> None:
        if not self.subscribed:
            topic = published_px4_topic(self, "/fmu/out/vehicle_local_position")
            if topic is None:
                return
            self.create_subscription(VehicleLocalPosition, topic, self._on_position, PX4_TELEMETRY_QOS)
            self.subscribed = True
            self.get_logger().info(f"Republishing {topic} as an ENU pose.")
        if self.latest is None or not is_fresh(self.latest_received_s, time.monotonic(), self.stale_timeout_s):
            # Publish nothing rather than a stale pose; consumers judge freshness by arrival.
            return
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = self.frame_id
        position = self.latest
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = ned_to_enu(position.x, position.y, position.z)
        orientation = pose.pose.orientation
        orientation.x, orientation.y, orientation.z, orientation.w = yaw_quaternion(
            enu_yaw_from_ned_heading(position.heading),
        )
        self.publisher.publish(pose)


def main() -> None:
    rclpy.init()
    node = PoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
