"""Publish the simulated drone's Gazebo pose as the Vicon pose Atlas reads at AAA.

Gazebo world coordinates (ENU) stand in for the AAA Vicon map frame, so a
scenario that reads Vicon runs unchanged in simulation. Like the Vicon
receiver, the relay stamps each pose with the ROS clock when it arrives.

AAA's px4_ros_bridge vicon-px4-bridge turns that pose into PX4 external
vision, in simulation as at AAA. With --ekf-origin, the relay also sets PX4's
global origin to the AAA Vicon origin, as AAA preparation does over MAVLink,
and reports ready once PX4 estimates position, height, and yaw from vision.
"""

from __future__ import annotations

import argparse
import threading
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GazeboNode
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from sim_bringup.topics import ATHENA_TOOL_COMPONENT_ID

VICON_POSE_TOPIC = "/vicon/tas/tas"
VICON_FRAME_ID = "map"


def pose_message(pose, stamp, frame_id: str = VICON_FRAME_ID) -> PoseStamped:
    message = PoseStamped()
    message.header.stamp = stamp
    message.header.frame_id = frame_id
    message.pose.position.x = pose.position.x
    message.pose.position.y = pose.position.y
    message.pose.position.z = pose.position.z
    message.pose.orientation.x = pose.orientation.x
    message.pose.orientation.y = pose.orientation.y
    message.pose.orientation.z = pose.orientation.z
    message.pose.orientation.w = pose.orientation.w
    return message


def model_pose(poses, model: str):
    """Return the model's world pose; its links follow it relative to the model."""

    return next((pose for pose in poses if pose.name == model), None)


def _px4_topic(base: str, message_type) -> str:
    version = getattr(message_type, "MESSAGE_VERSION", 0)
    return f"{base}_v{version}" if version else base


def vision_issue(local, flags, origin: tuple[float, float, float]) -> str | None:
    """Why PX4 is not yet estimating from vision at the AAA origin, or None."""

    if local is None or flags is None:
        return "waiting for PX4 local position and estimator flags"
    if not (local.xy_global and local.z_global) or abs(local.ref_lat - origin[0]) > 1e-6 or abs(
        local.ref_lon - origin[1]
    ) > 1e-6:
        return f"PX4 origin is {local.ref_lat:.7f}, {local.ref_lon:.7f}, not the AAA Vicon origin"
    if not (local.xy_valid and local.z_valid and local.heading_good_for_control):
        return "PX4 local position or heading is not valid"
    missing = [name for name in ("cs_ev_pos", "cs_ev_hgt", "cs_ev_yaw") if not getattr(flags, name)]
    if missing:
        return "PX4 is not fusing vision: " + ", ".join(missing)
    return None


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", default="environment")
    parser.add_argument("--model", default="drone")
    parser.add_argument("--topic", default=VICON_POSE_TOPIC)
    parser.add_argument("--ready-file", type=Path)
    parser.add_argument("--ekf-origin", type=float, nargs=3, metavar=("LAT", "LON", "ALT"))
    args = parser.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("athena_sim_vicon")
    publisher = node.create_publisher(PoseStamped, args.topic, 10)
    state = {"pose_seen": False, "stamp_us": None, "local": None, "flags": None, "issue": "no pose yet"}
    lock = threading.Lock()
    if args.ekf_origin is not None:
        from px4_msgs.msg import (
            EstimatorStatusFlags,
            VehicleCommand,
            VehicleLocalPosition,
        )

        command = node.create_publisher(VehicleCommand, _px4_topic("/fmu/in/vehicle_command", VehicleCommand), 10)
        for key, base, message_type in (
            ("local", "/fmu/out/vehicle_local_position", VehicleLocalPosition),
            ("flags", "/fmu/out/estimator_status_flags", EstimatorStatusFlags),
        ):
            node.create_subscription(
                message_type, _px4_topic(base, message_type),
                lambda message, key=key: state.__setitem__(key, message), qos_profile_sensor_data,
            )

        def converge() -> None:
            nonlocal command
            with lock:
                stamp = state["stamp_us"]
            issue = vision_issue(state["local"], state["flags"], args.ekf_origin)
            origin_set = issue is None or not issue.startswith(("PX4 origin", "waiting"))
            if command is not None and not origin_set and stamp is not None:
                # PX4's SITL clock is Gazebo's sim time, which also stamps the pose.
                message = VehicleCommand(
                    timestamp=stamp, command=VehicleCommand.VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN,
                    param5=args.ekf_origin[0], param6=args.ekf_origin[1], param7=args.ekf_origin[2],
                    target_system=1, target_component=1, source_system=1, source_component=ATHENA_TOOL_COMPONENT_ID,
                    from_external=True,
                )
                command.publish(message)
            elif command is not None and origin_set:
                # Atlas must be the only publisher of PX4 commands once the test starts.
                node.destroy_publisher(command)
                command = None
            if issue != state["issue"]:
                print(f"vicon_relay: {issue or 'PX4 is estimating from simulated Vicon'}", flush=True)
            state["issue"] = issue
            if issue is None and command is None and args.ready_file is not None and not args.ready_file.exists():
                args.ready_file.touch()

        node.create_timer(0.5, converge)

    def receive(message: Pose_V) -> None:
        pose = model_pose(message.pose, args.model)
        if pose is None:
            return
        publisher.publish(pose_message(pose, node.get_clock().now().to_msg()))
        if args.ekf_origin is not None:
            stamp = message.header.stamp
            with lock:
                state["stamp_us"] = stamp.sec * 1_000_000 + stamp.nsec // 1000
        elif args.ready_file is not None and not args.ready_file.exists():
            args.ready_file.touch()

    gazebo = GazeboNode()
    topic = f"/world/{args.world}/dynamic_pose/info"
    if not gazebo.subscribe(Pose_V, topic, receive):
        raise SystemExit(f"Could not subscribe to Gazebo {topic}")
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
