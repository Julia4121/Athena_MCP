"""ROS 2 subscriber and HTTP bridge for Atlas scenario progress."""

from __future__ import annotations

import json
import os
import threading

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleControlMode
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .config import (
    DASHBOARD_BIND_HOST_DEFAULT,
    DASHBOARD_BIND_HOST_ENVIRONMENT_VARIABLE,
    DASHBOARD_PORT_DEFAULT,
    DASHBOARD_PORT_ENVIRONMENT_VARIABLE,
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
            DASHBOARD_BIND_HOST_ENVIRONMENT_VARIABLE,
            DASHBOARD_BIND_HOST_DEFAULT,
        )
        try:
            bind_port = int(
                os.getenv(
                    DASHBOARD_PORT_ENVIRONMENT_VARIABLE,
                    str(DASHBOARD_PORT_DEFAULT),
                )
            )
        except ValueError as exc:
            raise ValueError("ATLAS_DASHBOARD_PORT must be an integer.") from exc
        if not 1 <= bind_port <= 65535:
            raise ValueError("ATLAS_DASHBOARD_PORT must be between 1 and 65535.")

        self.dashboard_state = DashboardState(DASHBOARD_ROOM)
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
        self.get_logger().info(
            f"Atlas dashboard bridge listening on {bind_host}:{bind_port}; "
            f"pose={pose_topic}"
        )

    def _pose_callback(self, message: PoseStamped) -> None:
        point = message.pose.position
        self.dashboard_state.update_pose(
            point.x, point.y, point.z, message.header.frame_id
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
        self.dashboard_state.update_status(
            bool(message.flag_armed), None, mode,
        )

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
