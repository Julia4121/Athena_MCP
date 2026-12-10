"""ROS 2 subscriber and HTTP bridge for Atlas scenario progress."""

from __future__ import annotations

import json
import math
import os
import threading

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    BatteryStatus,
    FailsafeFlags,
    VehicleControlMode,
    VehicleLocalPosition,
)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .config import (
    BRIDGE_BIND_HOST_DEFAULT,
    BRIDGE_BIND_HOST_ENVIRONMENT_VARIABLE,
    BRIDGE_PORT_DEFAULT,
    BRIDGE_PORT_ENVIRONMENT_VARIABLE,
    DASHBOARD_POSE_TOPIC_DEFAULT,
    DASHBOARD_PROGRESS_TOPIC,
    DASHBOARD_ROOM,
    DASHBOARD_VEHICLE_CONTROL_MODE_TOPIC_DEFAULT,
)
from .dashboard import DashboardHTTPServer, DashboardState
from .px4_topics import px4_topic_for_message


class DashboardBridgeNode(Node):
    """Subscribe to live PX4 control and runner progress for the dashboard."""

    def __init__(self) -> None:
        super().__init__("atlas_dashboard_bridge")
        self.declare_parameter("pose_topic", DASHBOARD_POSE_TOPIC_DEFAULT)
        self.declare_parameter(
            "vehicle_control_mode_topic",
            DASHBOARD_VEHICLE_CONTROL_MODE_TOPIC_DEFAULT,
        )
        pose_topic = str(self.get_parameter("pose_topic").value)
        control_topic = str(self.get_parameter("vehicle_control_mode_topic").value)
        bind_host = os.getenv(
            BRIDGE_BIND_HOST_ENVIRONMENT_VARIABLE,
            BRIDGE_BIND_HOST_DEFAULT,
        )
        try:
            bind_port = int(
                os.getenv(
                    BRIDGE_PORT_ENVIRONMENT_VARIABLE,
                    str(BRIDGE_PORT_DEFAULT),
                )
            )
        except ValueError as exc:
            raise ValueError("ATLAS_DASHBOARD_PORT must be an integer.") from exc
        if not 1 <= bind_port <= 65535:
            raise ValueError("ATLAS_DASHBOARD_PORT must be between 1 and 65535.")

        self.dashboard_state = DashboardState(DASHBOARD_ROOM, bridge_id=os.environ.get("ATHENA_ATLAS_BRIDGE_ID"))
        self.dashboard_server = DashboardHTTPServer(
            (bind_host, bind_port), self.dashboard_state
        )
        self.dashboard_thread = threading.Thread(
            target=self.dashboard_server.serve_forever,
            name="atlas-dashboard-http",
            daemon=True,
        )
        self.dashboard_thread.start()

        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
        self.progress_subscription = self.create_subscription(
            String,
            DASHBOARD_PROGRESS_TOPIC,
            self._progress_callback,
            qos,
        )
        self.pose_subscription = self.create_subscription(
            PoseStamped,
            pose_topic,
            self._pose_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.control_subscription = self.create_subscription(
            VehicleControlMode,
            px4_topic_for_message(control_topic, VehicleControlMode),
            self._control_callback,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.telemetry_subscriptions = [
            self.create_subscription(cls, px4_topic_for_message(topic, cls), callback, sensor_qos)
            for cls, topic, callback in (
                (BatteryStatus, "/fmu/out/battery_status", self._battery_callback),
                (VehicleLocalPosition, "/fmu/out/vehicle_local_position", self._local_callback),
                (FailsafeFlags, "/fmu/out/failsafe_flags", self._failsafe_callback),
            )
        ]
        self.get_logger().info(
            f"Atlas dashboard bridge listening on {bind_host}:{bind_port}; "
            f"pose={pose_topic}"
        )

    def _pose_callback(self, message: PoseStamped) -> None:
        point, q = message.pose.position, message.pose.orientation
        norm_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        yaw_deg = None
        if 0.8 <= norm_squared <= 1.2:
            # Match the preflight quaternion tolerance and account for its scale.
            yaw_deg = math.degrees(math.atan2(
                2 * (q.w * q.z + q.x * q.y), norm_squared - 2 * (q.y * q.y + q.z * q.z),
            ))
        self.dashboard_state.update_pose(
            point.x, point.y, point.z, message.header.frame_id, yaw_deg=yaw_deg,
        )

    def _control_callback(self, message: VehicleControlMode) -> None:
        if message.flag_control_offboard_enabled:
            mode = "Offboard"
        elif message.flag_control_auto_enabled:
            mode = "Auto"
        elif message.flag_control_position_enabled:
            mode = "Position"
        else:
            mode = "Manual"
        self.dashboard_state.update_status(bool(message.flag_armed), mode)

    def _battery_callback(self, message: BatteryStatus) -> None:
        self.dashboard_state.update_battery(message.remaining, message.connected)

    def _local_callback(self, message: VehicleLocalPosition) -> None:
        valid = (message.xy_valid and message.z_valid and message.v_xy_valid
                 and message.v_z_valid and not message.dead_reckoning)
        self.dashboard_state.update_speed(message.vx, message.vy, message.vz, valid)

    def _failsafe_callback(self, message: FailsafeFlags) -> None:
        self.dashboard_state.update_rc_signal(message.manual_control_signal_lost)

    def _progress_callback(self, message: String) -> None:
        try:
            value = json.loads(message.data)
        except (TypeError, json.JSONDecodeError):
            self.get_logger().warning("Ignoring malformed Atlas dashboard JSON.")
            return
        if isinstance(value, dict) and value.get("kind") == "preflight_readiness":
            accepted, error = self.dashboard_state.update_readiness(value)
        elif isinstance(value, dict) and value.get("kind") == "operator_notice":
            self.dashboard_state.add_notice(str(value.get("message", "")))
            return
        else:
            accepted, error = self.dashboard_state.update_scenario_progress(value)
        if not accepted:
            self.get_logger().warning(
                f"Ignoring invalid Atlas dashboard message: {error}"
            )

    def close_dashboard_server(self) -> None:
        self.dashboard_server.shutdown()
        self.dashboard_server.server_close()
        self.dashboard_thread.join(timeout=2.0)


def main(args: list[str] | None = None) -> None:
    import rclpy
    from rclpy.executors import ExternalShutdownException

    rclpy.init(args=args)
    node = None
    try:
        node = DashboardBridgeNode()
        rclpy.spin(node)
    except (ExternalShutdownException, KeyboardInterrupt):
        pass
    finally:
        if node is not None:
            node.close_dashboard_server()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
