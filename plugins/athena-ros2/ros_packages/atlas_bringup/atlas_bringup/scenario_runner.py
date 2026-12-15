"""Supervise one real-drone scenario attempt inside the drone-aaa container.

The runner owns preflight, dashboard approval, arming, recording, the child
watchdog, and landing. Scenario modules never receive an arm capability.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shlex
import signal
import subprocess
import sys
import threading
import time
from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import Any
from urllib.request import urlopen

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    BatteryStatus,
    EstimatorStatusFlags,
    FailsafeFlags,
    ManualControlSetpoint,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleControlMode,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleOdometry,
    VehicleStatus,
)
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .config import (
    BRIDGE_URL,
    DASHBOARD_POSE_TOPIC_DEFAULT,
    DASHBOARD_PROGRESS_TOPIC,
    DASHBOARD_UI_URL,
    DEFAULT_FENCE_PROFILE,
    EMERGENCY_LAND_CONFIRM_TIMEOUT_SECONDS,
    FENCE_CONFIG_NAME,
    PX4_ARM_BATTERY_MIN_PERCENT,
    PX4_FAILSAFE_STALE_SECONDS,
    PX4_STALE_SECONDS,
    RUNNER_ARM_AUTH_TIMEOUT_SECONDS,
    isolated_simulation_directory,
    px4_health_url,
)
from .dashboard import SNAPSHOT_PATH, DashboardProgressReporter, utc_timestamp
from .feature_guard import FEATURE_SUPERVISOR_TOPIC
from .preflight import (
    PreflightMonitor,
    Readiness,
    flight_fault,
    unexpected_offboard_publisher,
)
from .px4_topics import ATHENA_TOOL_COMPONENT_ID, publisher_name, px4_topic_for_message, vehicle_command
from .scenario_plan import ATLAS_CHILD_NODE, portable_digest, publisher_issue

MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
PX4_CUSTOM_MAIN_MODE_POSCTL = 3
POSITION_RETRY_SECONDS = 10.0
BRIDGE_UNAVAILABLE_LIMIT_SECONDS = 30.0
VICON_ADVANCE_STALE_SECONDS = 0.5
LANDING_CONFIRM_SECONDS = 90.0
MAX_HORIZONTAL_SPEED_MPS = 2.0
MAX_VERTICAL_SPEED_MPS = 1.0
SPEED_SAMPLE_MAX_AGE_SECONDS = 0.5
LAND_RETRY_SECONDS = 0.2
LAND_STATUS_MAX_AGE_SECONDS = 3.0
TOUCHDOWN_DISARM_DWELL_SECONDS = 3.0


class _Cancelled(Exception):
    """The operator cancelled the scenario on the dashboard before arming."""


class BatteryChangeRequired(RuntimeError):
    def __init__(self, percent: float) -> None:
        self.percent = percent
        self.checked_at = utc_timestamp()
        shown = int(percent * 10) / 10
        super().__init__(
            f"PX4 refuses to arm: battery {shown:.1f}% is below its "
            f"{PX4_ARM_BATTERY_MIN_PERCENT:.0f}% arming minimum."
        )


class FlightSupervisor(Node):
    """Collect live PX4/Vicon samples while the runner waits on the operator."""

    def __init__(self, pose_topic: str = DASHBOARD_POSE_TOPIC_DEFAULT) -> None:
        super().__init__("atlas_scenario_supervisor")
        self.pose_topic = pose_topic
        self.monitor = PreflightMonitor()
        self.fence_profile = DEFAULT_FENCE_PROFILE
        self.portable_maneuvers = False
        self.feature_node: str | None = None
        self.speed_guard_event: dict[str, Any] | None = None
        self.position_retry_at = 0.0
        self.position_request_at: float | None = None
        self.position_failure_reported = False
        self.arm_ack: tuple[VehicleCommandAck, float] | None = None
        self.progress = self.create_publisher(String, DASHBOARD_PROGRESS_TOPIC, 10)
        self.commands = self.create_publisher(
            VehicleCommand,
            px4_topic_for_message("/fmu/in/vehicle_command", VehicleCommand),
            10,
        )
        topics = (
            (pose_topic, PoseStamped, self.monitor.accept_pose),
            ("/fmu/out/vehicle_status", VehicleStatus, self.monitor.accept_status),
            ("/fmu/out/vehicle_command_ack", VehicleCommandAck, self.accept_arm_ack),
            ("/fmu/out/vehicle_control_mode", VehicleControlMode, self.monitor.accept_control),
            ("/fmu/out/failsafe_flags", FailsafeFlags, self.monitor.accept_failsafe),
            ("/fmu/out/battery_status", BatteryStatus, self.monitor.accept_battery),
            ("/fmu/out/manual_control_setpoint", ManualControlSetpoint, self.monitor.accept_manual),
            (
                "/fmu/out/vehicle_land_detected",
                VehicleLandDetected,
                self.monitor.accept_landed,
            ),
            (
                "/fmu/out/vehicle_local_position",
                VehicleLocalPosition,
                self.monitor.accept_local,
            ),
            (
                "/fmu/out/estimator_status_flags",
                EstimatorStatusFlags,
                self.monitor.accept_estimator,
            ),
        )
        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._atlas_subscriptions = [
            self.create_subscription(
                cls,
                px4_topic_for_message(topic, cls)
                if topic.startswith("/fmu/")
                else topic,
                callback,
                state_qos if cls in (VehicleStatus, VehicleControlMode) else qos_profile_sensor_data,
            )
            for topic, cls, callback in topics
        ]

    def publish(self, payload: dict[str, Any]) -> None:
        message = String()
        message.data = json.dumps(payload, allow_nan=False)
        self.progress.publish(message)

    def command(self, command: int, *parameters: float) -> None:
        timestamp_us = self.get_clock().now().nanoseconds // 1000
        self.commands.publish(
            vehicle_command(VehicleCommand, command, timestamp_us, parameters)
        )

    def accept_arm_ack(self, message: VehicleCommandAck) -> None:
        if (
            message.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
            and (message.target_system, message.target_component) == (1, ATHENA_TOOL_COMPONENT_ID)
        ):
            self.arm_ack = message, time.monotonic()

    def disarmed_and_landed(self) -> bool:
        monitor = self.monitor
        now = time.monotonic()
        return bool(
            monitor.control is not None
            and now - monitor.control_at < PX4_STALE_SECONDS
            and not monitor.control.flag_armed
            and monitor.landed is not None
            and now - monitor.landed_at < PX4_STALE_SECONDS
            and monitor.landed.landed
        )

    def armed(self) -> bool:
        return bool(
            self.monitor.control is not None
            and time.monotonic() - self.monitor.control_at < PX4_STALE_SECONDS
            and self.monitor.control.flag_armed
        )


@contextmanager
def _supervisor(pose_topic: str = DASHBOARD_POSE_TOPIC_DEFAULT) -> Iterator[FlightSupervisor]:
    """Spin a FlightSupervisor in the background for the duration of a run."""

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = FlightSupervisor(pose_topic)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spin = threading.Thread(target=executor.spin, daemon=True)
        spin.start()
        try:
            yield node
        finally:
            executor.shutdown(timeout_sec=2)
            spin.join(timeout=2)
            node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def _notify(node: FlightSupervisor, message: str, **extra: str) -> None:
    """Add an operator notice to the dashboard event log."""

    node.publish(
        {
            "schema_version": 1,
            "kind": "operator_notice",
            "timestamp": utc_timestamp(),
            **extra,
            "message": message,
        }
    )


def _write_json(path: Path, value: dict[str, Any]) -> None:
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def _snapshot(url: str) -> dict[str, Any]:
    with urlopen(f"{url.rstrip('/')}{SNAPSHOT_PATH}", timeout=2) as response:
        return json.load(response)


class _BridgeSnapshots:
    """Read bridge snapshots, failing once the bridge stays unreachable too long."""

    def __init__(self, url: str) -> None:
        self.url = url
        self.unavailable_since: float | None = None

    def read(self) -> dict[str, Any] | None:
        try:
            snapshot = _snapshot(self.url)
        except (OSError, ValueError):
            now = time.monotonic()
            if self.unavailable_since is None:
                self.unavailable_since = now
            elif now - self.unavailable_since > BRIDGE_UNAVAILABLE_LIMIT_SECONDS:
                raise RuntimeError(
                    "Atlas dashboard bridge has been unavailable for "
                    f"{BRIDGE_UNAVAILABLE_LIMIT_SECONDS:g} seconds"
                ) from None
            return None
        self.unavailable_since = None
        return snapshot


def _cancelled(snapshot: dict[str, Any], run_id: str, scenario_id: str) -> bool:
    scenario = snapshot.get("scenario") or {}
    return bool(
        scenario.get("run_id") == run_id
        and scenario.get("scenario_id") == scenario_id
        and scenario.get("confirmation_status") == "cancelled"
    )


def _publish_readiness(
    node: FlightSupervisor,
    run_id: str,
    scenario_id: str,
    extra_reasons: tuple[str, ...] = (),
) -> bool:
    readiness = _readiness(node)
    reasons = [*readiness.reasons, *extra_reasons]
    node.publish(
        {
            "schema_version": 1,
            "kind": "preflight_readiness",
            "timestamp": utc_timestamp(),
            "run_id": run_id,
            "scenario_id": scenario_id,
            "ready": not reasons,
            "reasons": reasons,
            "x_m": readiness.x_m,
            "y_m": readiness.y_m,
            "yaw_deg": readiness.yaw_deg,
        }
    )
    return not reasons


def _px4_probe(check: str, fence_profile: str = DEFAULT_FENCE_PROFILE) -> dict[str, Any]:
    """Ask the laptop dashboard to run the platform's read-only MAVLink probe."""

    url = px4_health_url(fence_profile) if check != "disarmed" else f"{DASHBOARD_UI_URL}/api/atlas/px4-disarmed"
    with urlopen(url, timeout=18) as response:
        payload = json.load(response)
    if not isinstance(payload, dict) or payload.get("ok") is not True:
        raise RuntimeError(f"PX4 {check} check failed: {payload}")
    if payload.get("armed") is not (check == "flight_health"):
        raise RuntimeError(f"PX4 {check} check reported unexpected arming state: {payload}")
    return payload


def _landing_confirmed(node: FlightSupervisor) -> bool:
    if node.disarmed_and_landed():
        return True
    monitor = node.monitor
    if monitor.control is not None and time.monotonic() - monitor.control_at < PX4_STALE_SECONDS:
        return False
    if (
        monitor.landed is None
        or time.monotonic() - monitor.landed_at >= PX4_STALE_SECONDS
        or not monitor.landed.landed
    ):
        return False
    try:
        # Require a fresh MAVLink disarm check when ROS control mode is stale.
        return _px4_probe("disarmed")["armed"] is False
    except (OSError, ValueError, RuntimeError, KeyError):
        return False


def _auto_land_confirmed(node: FlightSupervisor, now: float) -> bool:
    status = node.monitor.status
    control = node.monitor.control
    return bool(
        status is not None
        and now - node.monitor.status_at <= LAND_STATUS_MAX_AGE_SECONDS
        and status.nav_state == status.NAVIGATION_STATE_AUTO_LAND
        and control is not None
        and now - node.monitor.control_at <= LAND_STATUS_MAX_AGE_SECONDS
        and control.flag_control_auto_enabled
    )


def _continue_landing(node: FlightSupervisor, now: float) -> None:
    if not _auto_land_confirmed(node, now):
        node.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        return
    monitor = node.monitor
    if (
        monitor.control.flag_armed
        and monitor.stable_touchdown(now, TOUCHDOWN_DISARM_DWELL_SECONDS)
    ):
        # PX4 normally auto-disarms. A standard disarm request is safe only after settled touchdown.
        node.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)


def _readiness(node: FlightSupervisor) -> Readiness:
    """Include publisher topology in each live takeoff pose check."""

    ev_topic = px4_topic_for_message(
        "/fmu/in/vehicle_visual_odometry", VehicleOdometry
    )
    issues = (
        _offboard_publisher_issue(node), _manual_input_issue(node), _feature_publisher_issue(node),
        _supervisor_issue(node),
    )
    return node.monitor.evaluate(
        pose_publishers=node.count_publishers(node.pose_topic),
        ev_publishers=node.count_publishers(ev_topic),
        extra_reasons=tuple(issue for issue in issues if issue),
    )


def _offboard_publisher_issue(node: FlightSupervisor, *, in_flight: bool = False) -> str | None:
    """Only the approved feature, and in flight Atlas's scenario child, may publish setpoints.

    The feature publishes to PX4 directly from its start; Atlas's guard judges what it sends.
    """

    allowed = {node.feature_node} if node.feature_node else set()
    if in_flight:
        allowed.add(ATLAS_CHILD_NODE)
    publishers = {}
    for topic, message_type in (
        ("/fmu/in/offboard_control_mode", OffboardControlMode),
        ("/fmu/in/trajectory_setpoint", TrajectorySetpoint),
    ):
        resolved = px4_topic_for_message(topic, message_type)
        names = {publisher_name(info) for info in node.get_publishers_info_by_topic(resolved)}
        publishers[resolved] = sorted(names - allowed)
    return unexpected_offboard_publisher(publishers)


def _manual_input_issue(node: FlightSupervisor) -> str | None:
    topic = px4_topic_for_message("/fmu/in/manual_control_input", ManualControlSetpoint)
    publishers = node.get_publishers_info_by_topic(topic)
    if len(publishers) != 1 or publishers[0].node_name != "atlas_scenario_child":
        return "Expected one Atlas scenario-child joystick publisher."
    sample = node.monitor.manual
    if (
        sample is None
        or time.monotonic() - node.monitor.manual_at > 1
        or not sample.valid
        or sample.data_source != ManualControlSetpoint.SOURCE_MAVLINK_0
    ):
        return "PX4 has not selected Atlas's fresh joystick input."
    return None


def _supervisor_issue(node: FlightSupervisor) -> str | None:
    """The feature's supervisor kills it on any arm until it hears the scenario child's heartbeat."""

    if node.count_subscribers(FEATURE_SUPERVISOR_TOPIC) < 1 or node.count_publishers(FEATURE_SUPERVISOR_TOPIC) < 1:
        return "The feature supervisor and Atlas's scenario child have not discovered each other yet."
    return None


def _feature_publisher_issue(node: FlightSupervisor) -> str | None:
    if node.portable_maneuvers or node.feature_node:
        return publisher_issue(node, node.feature_node)
    return None


def _maybe_request_position(node: FlightSupervisor) -> None:
    """Select Position while PX4 is landed, disarmed and healthy in another mode.

    PX4 ignores the RC mode switch at AAA (COM_RC_IN_MODE=1), so Atlas selects
    Position for the operator. PX4 needs Atlas's joystick before it accepts
    Position and decides itself whether to accept it; the PX4 health probe runs
    after approval, just before arming. An unconfirmed request waits
    POSITION_RETRY_SECONDS before the next attempt, and only the first failure
    in a row is reported.
    """

    now = time.monotonic()
    status = node.monitor.status
    if status is not None and status.nav_state == status.NAVIGATION_STATE_POSCTL:
        node.position_failure_reported = False
    if node.position_request_at is not None:
        if now - node.position_request_at < 3:
            return
        node.position_request_at = None
        if node.monitor.can_request_position(now):
            _report_position_failure(
                node, "PX4 did not confirm Atlas's Position request. Check PX4 Messages in QGroundControl."
            )
    if now < node.position_retry_at or not node.monitor.can_request_position(now):
        return
    if _manual_input_issue(node) is not None:
        return
    node.command(
        VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
        MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        PX4_CUSTOM_MAIN_MODE_POSCTL,
    )
    node.position_request_at = now
    node.position_retry_at = now + POSITION_RETRY_SECONDS
    if not node.position_failure_reported:
        _notify(node, "Requested Position mode while landed and disarmed; waiting for PX4 confirmation.")


def _report_position_failure(node: FlightSupervisor, message: str) -> None:
    if not node.position_failure_reported:
        node.position_failure_reported = True
        _notify(node, message)


def _recover_ros_component(
    node: FlightSupervisor, artifact_dir: Path, component: str
) -> str:
    """Restart one known AAA ROS launch process while landed and disarmed."""

    if not _landing_confirmed(node):
        return "Recovery requires confirmed disarm and landing."
    expected = {
        "receiver": ("vicon_receiver", "client.launch.py"),
        "bridge": ("px4_ros_bridge", "vicon.launch.py"),
    }[component]
    pattern = (
        f"^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch {expected[0]} {expected[1]}"
    )
    found = subprocess.run(
        ["pgrep", "-fa", pattern], capture_output=True, text=True, check=False
    )
    matches = found.stdout.splitlines()
    if len(matches) != 1:
        return f"Cannot identify one {component} to restart: {matches}. Check AAA logs."
    pid, command = matches[0].split(" ", 1)
    arguments = shlex.split(command)
    if not pid.isdigit() or arguments[2:5] != ["launch", *expected]:
        return f"Unexpected {component} launch command; inspect AAA logs."
    try:
        os.kill(int(pid), signal.SIGINT)
    except OSError as exc:
        return f"Cannot restart {component}: {exc}. Ask the operator to inspect AAA logs."
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        if subprocess.run(
            ["kill", "-0", pid], capture_output=True, check=False
        ).returncode:
            break
        time.sleep(0.2)
    else:
        return f"The old {component} launch did not stop; inspect AAA logs."
    log = (artifact_dir / f"{component}-recovery.log").open("a", encoding="utf-8")
    try:
        subprocess.Popen(
            arguments, stdout=log, stderr=subprocess.STDOUT, start_new_session=True
        )
    finally:
        log.close()
    return f"Restarted the stalled {component} once. Check occlusion or connection if data remain invalid."


def _battery_refusal(node: FlightSupervisor) -> None:
    """Explain PX4's arming refusal as a battery change when the battery caused it.

    PX4 decides (COM_ARM_BAT_MIN). Atlas only names the cause once PX4 has
    refused, so the operator is asked to change the battery instead of retrying.
    """

    percent = node.monitor.battery_percent()
    if (
        percent is not None
        and percent < PX4_ARM_BATTERY_MIN_PERCENT
        and node.monitor.prearm_issue()
        and _landing_confirmed(node)
    ):
        raise BatteryChangeRequired(percent)


def _check_prearm(node: FlightSupervisor, child: subprocess.Popen[str]) -> None:
    _battery_refusal(node)
    if child.poll() is not None:
        raise RuntimeError("Atlas joystick child exited before arming; inspect scenario-child.log")


def _wait_ready(
    node: FlightSupervisor,
    run_id: str,
    scenario_id: str,
    bridge_url: str,
    artifact_dir: Path,
    child: subprocess.Popen[str],
) -> None:
    """Publish readiness until the drone is ready; raise _Cancelled on cancel."""

    recovery_at = time.monotonic() + 30
    recovered = False
    last_report = 0.0
    bridge = _BridgeSnapshots(bridge_url)
    while True:
        if node.armed():
            raise RuntimeError("PX4 armed unexpectedly during takeoff readiness")
        _check_prearm(node, child)
        _maybe_request_position(node)
        now = time.monotonic()
        if now - last_report >= 0.2:
            # The disarmed health probe runs after dashboard approval and just
            # before arming; a blocking shell probe here would stale the card.
            child_reasons = () if (artifact_dir / "control_ready.flag").is_file() else (
                "Waiting for the Atlas child to confirm joystick feedback.",
            )
            ready = _publish_readiness(node, run_id, scenario_id, child_reasons)
            last_report = now
            if ready:
                return
        snapshot = bridge.read()
        if snapshot is not None and _cancelled(snapshot, run_id, scenario_id):
            raise _Cancelled
        if now >= recovery_at and not recovered and _landing_confirmed(node):
            reasons = _readiness(node).reasons
            if any(
                "Vicon pose is missing" in reason
                or "Vicon pose has an invalid" in reason
                or "Vicon pose publisher; found 0" in reason
                for reason in reasons
            ):
                diagnosis = _recover_ros_component(node, artifact_dir, "receiver")
            elif any(
                "accepting Vicon" in reason
                or "external-vision bridge publisher; found 0" in reason
                for reason in reasons
            ):
                diagnosis = _recover_ros_component(node, artifact_dir, "bridge")
            else:
                diagnosis = (
                    "PX4 or placement is not ready. Check the listed preflight issues."
                )
            _notify(node, diagnosis)
            recovered = True
        time.sleep(0.1)


def _wait_for_approval(
    node: FlightSupervisor,
    reporter: DashboardProgressReporter,
    scenario_id: str,
    bridge_url: str,
    nonce: str,
    child: subprocess.Popen[str],
) -> None:
    """Wait for the operator to approve this request; raise _Cancelled on cancel."""

    bridge = _BridgeSnapshots(bridge_url)
    while True:
        if node.armed():
            raise RuntimeError("PX4 armed unexpectedly before current confirmation")
        _check_prearm(node, child)
        _maybe_request_position(node)
        # Keep readiness fresh while waiting for the operator. A synchronous
        # MAVLink probe can outlast the dashboard's one-second freshness gate;
        # PX4 health is checked again after approval, just before arming.
        _publish_readiness(node, reporter.run_id, scenario_id)
        scenario = (bridge.read() or {}).get("scenario") or {}
        if (
            scenario.get("run_id") == reporter.run_id
            and scenario.get("scenario_id") == scenario_id
        ):
            if scenario.get("confirmation_status") == "cancelled":
                raise _Cancelled
            if (
                scenario.get("confirmation_id") == nonce
                and scenario.get("confirmation_status") == "approved"
            ):
                reporter.confirmation_received()
                return
        time.sleep(0.2)


def _checked_before_arming(
    node: FlightSupervisor,
) -> tuple[Readiness, dict[str, Any]] | None:
    """Re-check readiness and PX4 health after approval; None asks again."""

    if not _readiness(node).ready:
        return None
    try:
        health = _px4_probe("health", node.fence_profile)
    except (OSError, ValueError, RuntimeError) as exc:
        _notify(node, f"PX4 fence or RC health changed before arming: {exc}")
        return None
    # The health probe can take seconds; sample both ground baselines only
    # after readiness is still valid, immediately before arming.
    readiness = _readiness(node)
    return (readiness, health) if readiness.ready else None


def _arm_timeout_evidence(node: FlightSupervisor, requested_at: float) -> dict[str, Any]:
    ack = node.arm_ack
    result = ack[0].result if ack is not None and ack[1] >= requested_at else None
    preflight_passed = getattr(node.monitor.status, "pre_flight_checks_pass", None)
    issue = node.monitor.prearm_issue()
    if issue:
        message = f"Atlas did not observe PX4 arming. {issue}"
    elif result is None:
        message = "PX4 arm acknowledgement was not observed. Check PX4 Messages and SH authorization."
    elif result in (VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS):
        message = "PX4 acknowledged the request, but Atlas did not observe arming in time. Check PX4 Messages."
    else:
        message = f"PX4 rejected the arm request (result {result}). Check PX4 Messages in QGroundControl."
    return {"ack_result": result, "px4_preflight_passed": preflight_passed, "message": message}


def _preflight_record(
    node: FlightSupervisor,
    readiness: Readiness,
    health: dict[str, Any],
    approval_id: str,
) -> dict[str, Any]:
    pose = node.monitor.pose
    local = node.monitor.local
    if pose is None or local is None:
        raise RuntimeError("Approved Vicon or PX4 position is unavailable")
    return {
        "ready": True,
        "x_m": readiness.x_m,
        "y_m": readiness.y_m,
        "yaw_deg": readiness.yaw_deg,
        "vicon_ground_m": {
            "x": float(pose.pose.position.x),
            "y": float(pose.pose.position.y),
            "z": float(pose.pose.position.z),
        },
        "px4_local_ground_ned_m": {
            "x": float(local.x),
            "y": float(local.y),
            "z": float(local.z),
            "heading_rad": float(local.heading),
        },
        "px4_health": health,
        "battery_percent": node.monitor.battery_percent(),
        "checked_at": utc_timestamp(),
        "approval_id": approval_id,
        "checked_at_monotonic": time.monotonic(),
    }


def _recording_topics(
    manifest: dict[str, Any], pose_topic: str = DASHBOARD_POSE_TOPIC_DEFAULT,
) -> list[str]:
    from rosidl_runtime_py.utilities import get_message

    topics: list[str] = []
    for item in manifest["recording_topics"]:
        topic = str(item["topic"])
        if topic == DASHBOARD_POSE_TOPIC_DEFAULT:
            topic = pose_topic
        elif topic.startswith("/fmu/"):
            topic = px4_topic_for_message(topic, get_message(str(item["message_type"])))
        if topic not in topics:
            topics.append(topic)
    safety_topics = (
        ("/fmu/out/battery_status", BatteryStatus),
        ("/fmu/out/vehicle_local_position", VehicleLocalPosition),
        ("/fmu/out/vehicle_land_detected", VehicleLandDetected),
        ("/fmu/out/vehicle_status", VehicleStatus),
        ("/fmu/out/vehicle_command_ack", VehicleCommandAck),
        ("/fmu/out/vehicle_control_mode", VehicleControlMode),
        ("/fmu/out/manual_control_setpoint", ManualControlSetpoint),
        ("/fmu/out/failsafe_flags", FailsafeFlags),
        ("/fmu/in/vehicle_command", VehicleCommand),
    )
    return list(dict.fromkeys([
        *topics, pose_topic, *(px4_topic_for_message(topic, cls) for topic, cls in safety_topics),
    ]))


def _start_recorder(
    manifest: dict[str, Any], artifact_dir: Path, pose_topic: str = DASHBOARD_POSE_TOPIC_DEFAULT,
) -> subprocess.Popen[str]:
    log = (artifact_dir / "rosbag.log").open("a", encoding="utf-8")
    process = subprocess.Popen(
        [
            "ros2",
            "bag",
            "record",
            "--output",
            str(artifact_dir / "rosbag"),
            "--topics", *_recording_topics(manifest, pose_topic),
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    time.sleep(1)
    if process.poll() is not None:
        raise RuntimeError(
            f"rosbag exited before arming; inspect {artifact_dir / 'rosbag.log'}"
        )
    return process


def _stop_process(process: subprocess.Popen[Any] | None, timeout: float = 8) -> None:
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            return
        process.wait(timeout=3)


def _finish_recording(process: subprocess.Popen[str], artifact_dir: Path) -> Path:
    """Stop the recorder after landing and verify it wrote core flight telemetry."""

    if process.poll() is not None:
        raise RuntimeError("Rosbag exited before the flight ended. Inspect rosbag.log.")
    _stop_process(process)
    bag = artifact_dir / "rosbag"
    try:
        metadata = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
        files = metadata["relative_file_paths"]
        recorded = {
            item["topic_metadata"]["name"] for item in metadata["topics_with_message_count"]
            if item["message_count"] > 0
        }
        required = {
            px4_topic_for_message("/fmu/out/vehicle_status", VehicleStatus),
            px4_topic_for_message("/fmu/out/vehicle_land_detected", VehicleLandDetected),
            px4_topic_for_message("/fmu/out/vehicle_local_position", VehicleLocalPosition),
        }
        if not files or not all((bag / name).stat().st_size > 0 for name in files) or required - recorded:
            raise ValueError("Missing bag files or core PX4 samples")
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        raise RuntimeError(f"Rosbag could not be verified: {exc}. Inspect rosbag.log.") from exc
    return bag


def _flight_evidence_issue(result: dict[str, Any], recorder: subprocess.Popen[str], artifact_dir: Path) -> str | None:
    try:
        result["bag"] = str(_finish_recording(recorder, artifact_dir))
    except (RuntimeError, subprocess.TimeoutExpired) as exc:
        return str(exc)
    if not result["airborne_observed"]:
        return "PX4 never reported an airborne state after arming."
    return None


def _land_and_wait(
    node: FlightSupervisor, reporter: DashboardProgressReporter, reason: str | None,
    artifact_dir: Path, child: subprocess.Popen[str] | None,
) -> bool:
    """Request landing and hold until PX4 confirms touchdown and disarm."""

    (artifact_dir / "abort.flag").touch()
    if reason and child is not None and child.poll() is None and not (artifact_dir / "child_result.json").is_file():
        # Interrupt scripted flight actions while the child's timer parks the controls.
        try:
            os.killpg(child.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    if reason:
        reporter.finish_scenario(succeeded=False, message=f"Failsafe landing requested: {reason}")
    deadline = time.monotonic() + LANDING_CONFIRM_SECONDS
    while True:
        if _landing_confirmed(node):
            (artifact_dir / "release.flag").touch()
            return True
        now = time.monotonic()
        _continue_landing(node, now)
        if now > deadline:
            _notify(
                node,
                "Landing or disarm is unconfirmed. Attend the drone; Atlas is holding.",
            )
            deadline = float("inf")
        time.sleep(0.2)


def _fail_in_flight(
    node: FlightSupervisor,
    reporter: DashboardProgressReporter,
    result: dict[str, Any],
    error: str, artifact_dir: Path, child: subprocess.Popen[str] | None,
) -> dict[str, Any]:
    result.update(status="failed", flight_started=True, error=error)
    result["landing_confirmed"] = _land_and_wait(node, reporter, error, artifact_dir, child)
    return result


def _in_flight_fault(monitor: PreflightMonitor, now: float) -> str | None:
    """Return why PX4 or Vicon state is unsafe before touchdown, or None."""

    control = monitor.control
    if control is None or now - monitor.control_at > PX4_STALE_SECONDS:
        return "PX4 control mode became stale during flight"
    if not control.flag_armed:
        return "PX4 disarmed before confirmed touchdown"
    if (
        monitor.failsafe is None
        or now - monitor.failsafe_at > PX4_FAILSAFE_STALE_SECONDS
    ):
        return "PX4 failsafe flags became stale during flight"
    if fault := flight_fault(monitor.failsafe):
        return fault
    if (
        monitor.status is not None
        and now - monitor.status_at < PX4_STALE_SECONDS
        and monitor.status.failsafe
    ):
        return "PX4 reported failsafe"
    if monitor.pose is None or now - monitor.pose_advanced_at > VICON_ADVANCE_STALE_SECONDS:
        return "Vicon pose stopped advancing during flight"
    local = monitor.local
    if local is None or now - monitor.local_at > PX4_STALE_SECONDS:
        return "PX4 local position became stale during flight"
    if not local.xy_valid or not local.z_valid or local.dead_reckoning:
        return "PX4 local position fusion became invalid during flight"
    estimator = monitor.estimator
    if estimator is None or now - monitor.estimator_at > PX4_STALE_SECONDS:
        return "PX4 estimator status became stale during flight"
    if (
        not estimator.cs_ev_pos
        or not estimator.cs_ev_yaw
        or not estimator.cs_ev_hgt
        or estimator.reject_hor_pos
        or estimator.reject_ver_pos
        or estimator.reject_yaw
    ):
        return "PX4 external-vision fusion became invalid during flight"
    return None


def _speed_guard_fault(monitor: PreflightMonitor, now: float) -> dict[str, Any] | None:
    if (
        monitor.pose is None
        or now - monitor.pose_advanced_at >= SPEED_SAMPLE_MAX_AGE_SECONDS
    ):
        return {
            "axis": "tracking",
            "speed_mps": None,
            "reason": (
                f"Vicon pose has not advanced for {SPEED_SAMPLE_MAX_AGE_SECONDS:.2f} s"
            ),
        }
    local = monitor.local
    if local is None or now - monitor.local_at >= SPEED_SAMPLE_MAX_AGE_SECONDS:
        return {
            "axis": "velocity",
            "speed_mps": None,
            "reason": "PX4 local velocity is missing or stale",
        }
    if (
        not local.xy_valid
        or not local.z_valid
        or not local.v_xy_valid
        or not local.v_z_valid
        or local.dead_reckoning
        or not all(math.isfinite(value) for value in (local.vx, local.vy, local.vz))
    ):
        return {
            "axis": "velocity",
            "speed_mps": None,
            "reason": "PX4 local velocity is invalid",
        }
    horizontal_speed = math.hypot(local.vx, local.vy)
    vertical_speed = abs(local.vz)
    if vertical_speed >= MAX_VERTICAL_SPEED_MPS:
        axis = "up" if local.vz < 0 else "down"
        return {
            "axis": axis,
            "speed_mps": vertical_speed,
            "threshold_mps": MAX_VERTICAL_SPEED_MPS,
            "reason": (
                f"{axis}ward speed {vertical_speed:.2f} m/s reached the "
                f"{MAX_VERTICAL_SPEED_MPS:.2f} m/s limit"
            ),
        }
    if horizontal_speed >= MAX_HORIZONTAL_SPEED_MPS:
        return {
            "axis": "horizontal",
            "speed_mps": horizontal_speed,
            "threshold_mps": MAX_HORIZONTAL_SPEED_MPS,
            "reason": (
                f"horizontal speed {horizontal_speed:.2f} m/s reached the "
                f"{MAX_HORIZONTAL_SPEED_MPS:.2f} m/s limit"
            ),
        }
    return None


def _speed_guard_enabled(
    monitor: PreflightMonitor, airborne_seen: bool, touchdown_confirmed: bool
) -> bool:
    status = getattr(monitor, "status", None)
    return bool(
        airborne_seen
        and not touchdown_confirmed
        and status is not None
        and status.nav_state
        not in {
            status.NAVIGATION_STATE_AUTO_TAKEOFF,
            status.NAVIGATION_STATE_AUTO_LAND,
        }
    )


def _start_child(
    scenario_id: str, manifest_path: Path, artifact_dir: Path, run_id: str, pose_topic: str,
    *, check_startup: bool = False,
) -> subprocess.Popen:
    log = (artifact_dir / "scenario-child.log").open("a", encoding="utf-8")
    try:
        return subprocess.Popen(
            [
                sys.executable,
                "-m",
                "atlas_bringup.scenario_child",
                "--scenario-id",
                scenario_id,
                "--manifest",
                str(manifest_path),
                "--artifact-dir",
                str(artifact_dir),
                "--run-id",
                run_id,
                "--vicon-pose-topic",
                pose_topic,
                *(["--check-startup"] if check_startup else []),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
    finally:
        log.close()


def _manifest_scenario(manifest: dict[str, Any], scenario_id: str) -> dict[str, Any]:
    for item in manifest["scenarios"]:
        if item["scenario_id"] == scenario_id:
            return item
    raise ValueError(f"Unknown scenario {scenario_id}")


def _check_simulated_startup(args: argparse.Namespace) -> None:
    directory = isolated_simulation_directory()
    if directory is None or not args.artifact_dir.resolve().is_relative_to(directory):
        raise ValueError("--check-startup requires Athena's isolated simulation artifact directory")
    args.artifact_dir.mkdir(parents=True, exist_ok=True)
    scenario = _manifest_scenario(json.loads(args.manifest.read_text(encoding="utf-8")), args.scenario_id)
    with _supervisor(args.vicon_pose_topic) as node:
        # The application already runs and publishes to PX4 directly.
        node.feature_node = scenario.get("feature_node")
        deadline = time.monotonic() + 8
        while not node.disarmed_and_landed():
            if time.monotonic() >= deadline:
                raise RuntimeError("Atlas did not receive grounded, disarmed PX4 telemetry in SITL")
            time.sleep(0.1)
        child = _start_child(
            args.scenario_id, args.manifest, args.artifact_dir, args.run_id, node.pose_topic, check_startup=True,
        )
        try:
            # Discover the application's endpoints before accepting their absence.
            discovery_until = time.monotonic() + 3
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                if issue := _offboard_publisher_issue(node):
                    raise RuntimeError(issue)
                code = child.poll()
                if code not in (None, 0):
                    raise RuntimeError("Atlas scenario child could not start; inspect scenario-child.log")
                if code == 0 and time.monotonic() >= discovery_until and node.disarmed_and_landed():
                    return
                time.sleep(0.1)
            raise TimeoutError("Atlas startup did not complete with disarmed SITL telemetry")
        finally:
            _stop_process(child)


def _watch_child(
    node: FlightSupervisor,
    reporter: DashboardProgressReporter,
    scenario: dict[str, Any],
    process: subprocess.Popen[str],
    artifact_dir: Path,
) -> str | None:
    health_error: list[str] = []
    health_stop = threading.Event()

    def check_health() -> None:
        while not health_stop.is_set():
            try:
                _px4_probe("flight_health", node.fence_profile)
            except (OSError, ValueError, RuntimeError) as exc:
                health_error.append(f"PX4 RC or fence health changed in flight: {exc}")
                return
            (artifact_dir / "flight_health_ready.flag").touch()
            health_stop.wait(5)

    if node.portable_maneuvers or scenario.get("monitor_flight_health") is True:
        threading.Thread(target=check_health, daemon=True).start()
    try:
        error = _watch_flight(node, reporter, scenario, process, artifact_dir, health_error)
    finally:
        health_stop.set()
    result_path = artifact_dir / "child_result.json"
    if error is None:
        try:
            result = json.loads(result_path.read_text(encoding="utf-8"))
            if not result.get("passed"):
                error = str(result.get("error") or "Scenario child failed")
        except (OSError, ValueError):
            error = f"Scenario child exited {process.returncode} without a valid result"
    return error


def _watch_flight(
    node: FlightSupervisor, reporter: DashboardProgressReporter, scenario: dict[str, Any],
    process: subprocess.Popen[str], artifact_dir: Path, health_error: list[str],
) -> str | None:
    events = artifact_dir / "steps.jsonl"
    offset = 0
    started = time.monotonic()
    active: tuple[str, float] | None = None
    budgets = {step["step_id"]: step["time_budget_seconds"] for step in scenario["steps"]}
    airborne_seen = False
    touchdown_confirmed = False
    # Every arm after a touchdown needs an operator decision (D15). The child
    # records it as a "rearm_confirmed" event before it sends the arm command.
    rearm_confirmed = False
    while process.poll() is None:
        now = time.monotonic()
        landed = node.monitor.landed
        if (
            landed is not None
            and now - node.monitor.landed_at < PX4_STALE_SECONDS
            and not landed.landed
        ):
            airborne_seen = True
        # The vehicle reports landed before takeoff. It is touchdown evidence
        # only after this attempt has reported an airborne state.
        touchdown_confirmed = touchdown_confirmed or (
            airborne_seen and _landing_confirmed(node)
        )
        if events.exists():
            with events.open(encoding="utf-8") as stream:
                stream.seek(offset)
                while line := stream.readline():
                    try:
                        event = json.loads(line)
                    except ValueError:
                        continue
                    step_id = event.get("step_id")
                    if event.get("kind") == "rearm_confirmed" and touchdown_confirmed:
                        rearm_confirmed = True
                    elif event.get("kind") == "step_started" and step_id in budgets:
                        active = step_id, now
                        reporter.start_step(step_id)
                    elif (
                        event.get("kind") in {"step_completed", "step_failed"}
                        and step_id in budgets
                    ):
                        reporter.finish_step(
                            step_id,
                            succeeded=event["kind"] == "step_completed",
                            message=event.get("message") or step_id,
                        )
                        active = None
                offset = stream.tell()
        if touchdown_confirmed and node.armed():
            if not rearm_confirmed:
                return "PX4 re-armed without operator confirmation"
            # A confirmed re-arm starts a new flight: watch it like the first.
            airborne_seen = touchdown_confirmed = rearm_confirmed = False
        if _speed_guard_enabled(node.monitor, airborne_seen, touchdown_confirmed) and (
            fault := _speed_guard_fault(node.monitor, now)
        ):
            node.speed_guard_event = fault
            return f"Velocity safety guard: {fault['reason']}"
        if not touchdown_confirmed and health_error:
            return health_error[0]
        error = (
            _offboard_publisher_issue(node, in_flight=True)
            or _feature_publisher_issue(node)
        )
        if not error and now - started > scenario["scenario_deadline_seconds"]:
            error = "Scenario deadline exceeded"
        if not error and active and now - active[1] > budgets[active[0]]:
            error = f"Step {active[0]} exceeded its {budgets[active[0]]}s budget"
        if not error and not touchdown_confirmed:
            error = _in_flight_fault(node.monitor, now) or _manual_input_issue(node)
        if error or (artifact_dir / "child_result.json").is_file():
            return error
        time.sleep(0.1)
    return None


def run_attempt(args: argparse.Namespace) -> dict[str, Any]:
    artifact_dir = args.artifact_dir.resolve()
    artifact_dir.mkdir(parents=True, exist_ok=True)
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    fence = json.loads(args.manifest.with_name(FENCE_CONFIG_NAME).read_text(encoding="utf-8"))
    scenario = _manifest_scenario(manifest, args.scenario_id)
    result: dict[str, Any] = {
        "scenario_id": args.scenario_id,
        "attempt": args.attempt,
        "status": "pending",
        "flight_started": False,
        "airborne_observed": False,
        "landing_confirmed": False,
        "artifact_dir": str(artifact_dir),
        "operator_waits": [],
    }
    with _supervisor(args.vicon_pose_topic) as node:
        node.fence_profile = fence["profile"]
        node.portable_maneuvers = portable_digest(scenario) is not None
        node.feature_node = scenario.get("feature_node")
        node.monitor.takeoff_pose = tuple(fence["takeoff_pose"])
        reporter = DashboardProgressReporter(
            manifest["scenarios"], args.run_id, node.publish
        )

        def request_confirmation() -> tuple[str, int]:
            """Show a fresh approval request and wait for live readiness."""

            nonce = reporter.request_scenario_confirmation(args.scenario_id)
            if not nonce:
                raise ValueError(f"Unknown scenario {args.scenario_id}")
            _wait_ready(
                node, args.run_id, args.scenario_id, args.bridge_url, artifact_dir, child
            )
            return nonce, time.time_ns()

        recorder: subprocess.Popen[str] | None = None
        child: subprocess.Popen[str] | None = None
        try:
            # A volatile ROS progress event sent before discovery is lost, leaving
            # the dashboard without the confirmation card for this run.
            bridge_deadline = time.monotonic() + 5
            while node.count_subscribers(DASHBOARD_PROGRESS_TOPIC) < 1:
                if time.monotonic() >= bridge_deadline:
                    raise RuntimeError(
                        "Atlas dashboard bridge is not subscribed to scenario progress"
                    )
                time.sleep(0.1)
            child = _start_child(args.scenario_id, args.manifest, artifact_dir, args.run_id, node.pose_topic)
            nonce, approval_started_ns = request_confirmation()
            recorder = _start_recorder(manifest, artifact_dir, node.pose_topic)
            while not result["flight_started"]:
                approval = "failed"
                try:
                    _wait_for_approval(node, reporter, args.scenario_id, args.bridge_url, nonce, child)
                    approval = "complete"
                except _Cancelled:
                    approval = "cancelled"
                    raise
                finally:
                    result["operator_waits"].append({
                        "wait": "dashboard_approval", "started_ns": approval_started_ns,
                        "finished_ns": time.time_ns(), "outcome": approval,
                    })
                checked = _checked_before_arming(node)
                if checked is None:
                    nonce, approval_started_ns = request_confirmation()
                    continue
                result["preflight"] = _preflight_record(node, *checked, nonce)
                result["preflight"]["fence"] = fence
                _write_json(artifact_dir / "preflight.json", result["preflight"])
                _check_prearm(node, child)
                battery_percent = node.monitor.battery_percent()
                if battery_percent is None or node.monitor.prearm_issue():
                    nonce, approval_started_ns = request_confirmation()
                    continue
                if recorder.poll() is not None:
                    raise RuntimeError("Rosbag exited before arming. Inspect rosbag.log.")
                arm_requested_at = time.monotonic()
                node.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                reporter.arm_requested()
                arming_wait_started_ns = time.time_ns()
                arm_deadline = time.monotonic() + RUNNER_ARM_AUTH_TIMEOUT_SECONDS
                while (
                    time.monotonic() < arm_deadline
                    and node.monitor.armed_seen_at < arm_requested_at
                ):
                    time.sleep(0.1)
                result["operator_waits"].append({
                    "wait": "arming_acknowledgment", "started_ns": arming_wait_started_ns,
                    "finished_ns": time.time_ns(),
                    "outcome": "complete" if node.monitor.armed_seen_at >= arm_requested_at else "timeout",
                })
                if node.monitor.armed_seen_at >= arm_requested_at:
                    if not node.armed():
                        return _fail_in_flight(
                            node,
                            reporter,
                            result,
                            "PX4 armed but disarmed before scenario startup", artifact_dir, child,
                        )
                    result["flight_started"] = True
                    break
                arm_failure = _arm_timeout_evidence(node, arm_requested_at)
                result.setdefault("arm_failures", []).append(arm_failure)
                reporter.finish_scenario(succeeded=False, message=arm_failure["message"])
                if node.armed():
                    return _fail_in_flight(
                        node,
                        reporter,
                        result,
                        "PX4 armed after the SH acknowledgement deadline", artifact_dir, child,
                    )
                if not _landing_confirmed(node):
                    _land_and_wait(node, reporter, "Arm status uncertain after SH timeout", artifact_dir, child)
                    raise RuntimeError("Arm status was uncertain after the SH timeout")
                _battery_refusal(node)
                nonce, approval_started_ns = request_confirmation()
            reporter.start_scenario(args.scenario_id)
            (artifact_dir / "start.flag").touch()
            error = _watch_child(node, reporter, scenario, child, artifact_dir)
            if error:
                return _fail_in_flight(node, reporter, result, error, artifact_dir, child)
            _land_and_wait(node, reporter, None, artifact_dir, child)
            result["landing_confirmed"] = True
            result["airborne_observed"] = node.monitor.airborne_seen_at >= arm_requested_at
            if evidence_issue := _flight_evidence_issue(result, recorder, artifact_dir):
                result.update(status="failed", error=evidence_issue)
                reporter.finish_scenario(succeeded=False, message=evidence_issue)
                return result
            result["status"] = "passed"
            reporter.finish_scenario(succeeded=True)
            return result
        except BatteryChangeRequired as exc:
            result.update(status="battery_change_required", error=str(exc), battery_percent=exc.percent,
                          landing_confirmed=True)
            return result
        except _Cancelled:
            result["status"] = "cancelled"
            if issue := node.monitor.prearm_issue():
                result["error"] = issue
            return result
        except (Exception, KeyboardInterrupt) as exc:  # noqa: BLE001 - landing must run for unexpected runtime faults.
            error = f"{type(exc).__name__}: {exc}"
            if result["flight_started"] or node.armed():
                return _fail_in_flight(node, reporter, result, error, artifact_dir, child)
            result["status"] = "startup_failed"
            result["error"] = error
            result["landing_confirmed"] = _landing_confirmed(node)
            return result
        finally:
            if node.speed_guard_event is not None:
                result["speed_guard"] = node.speed_guard_event
            (artifact_dir / "release.flag").touch()
            if child is not None and (artifact_dir / "start.flag").is_file():
                try:
                    child.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    pass
            _stop_process(child)
            _stop_process(recorder)
            _write_json(artifact_dir / "result.json", result)


def emergency_land(
    artifact_dir: Path, run_id: str, scenario_id: str, pose_topic: str = DASHBOARD_POSE_TOPIC_DEFAULT,
) -> dict[str, Any]:
    """Request landing after a runner crash and report whether PX4 confirms it."""

    artifact_dir.mkdir(parents=True, exist_ok=True)
    result: dict[str, Any] = {
        "scenario_id": scenario_id,
        "status": "failed",
        "flight_started": True,  # Unknown after a runner crash; count conservatively.
        "landing_confirmed": False,
        "error": "Scenario runner exited without a reliable result",
        "artifact_dir": str(artifact_dir),
    }
    with _supervisor(pose_topic) as node:
        try:
            deadline = time.monotonic() + EMERGENCY_LAND_CONFIRM_TIMEOUT_SECONDS
            next_command = 0.0
            _notify(node, "Atlas runner failed; failsafe landing requested. Inspect the drone.",
                    run_id=run_id, scenario_id=scenario_id)
            while time.monotonic() < deadline:
                if _landing_confirmed(node):
                    result["landing_confirmed"] = True
                    break
                now = time.monotonic()
                if now >= next_command:
                    _continue_landing(node, now)
                    next_command = now + LAND_RETRY_SECONDS
                time.sleep(0.2)
            if not result["landing_confirmed"]:
                result["error"] += "; landing or disarm could not be confirmed"
            return result
        finally:
            _write_json(artifact_dir / "emergency_result.json", result)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--scenario-id")
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--attempt", type=int, default=1)
    parser.add_argument("--artifact-dir", type=Path, required=True)
    parser.add_argument(
        "--bridge-url",
        default=BRIDGE_URL,
        help="Atlas dashboard bridge (port 8765) used for approval and cancellation.",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--confirm-flight", action="store_true")
    mode.add_argument("--check-startup", action="store_true")
    mode.add_argument("--emergency-land", action="store_true")
    parser.add_argument("--vicon-pose-topic", default=DASHBOARD_POSE_TOPIC_DEFAULT)
    args = parser.parse_args()
    if args.emergency_land:
        if not args.scenario_id or args.confirm_flight:
            parser.error("--emergency-land needs a scenario ID and no flight confirmation")
        result = emergency_land(args.artifact_dir, args.run_id, args.scenario_id, args.vicon_pose_topic)
        print(json.dumps(result), flush=True)
        return 0 if result["landing_confirmed"] else 1
    if args.manifest is None or not args.scenario_id:
        parser.error("--manifest and --scenario-id are required for a scenario")
    if args.check_startup:
        _check_simulated_startup(args)
        return 0
    if not args.confirm_flight:
        parser.error("--confirm-flight is required for real-drone execution")
    try:
        result = run_attempt(args)
    except Exception as exc:  # noqa: BLE001 - preserve a result the graph can diagnose.
        args.artifact_dir.mkdir(parents=True, exist_ok=True)
        result = {
            "scenario_id": args.scenario_id,
            "attempt": args.attempt,
            "status": "startup_failed",
            "flight_started": False,
            "landing_confirmed": False,
            "error": f"{type(exc).__name__}: {exc}",
            "artifact_dir": str(args.artifact_dir),
        }
        _write_json(args.artifact_dir / "result.json", result)
    print(json.dumps(result), flush=True)
    return 0 if result["status"] in {"passed", "cancelled", "battery_change_required"} else 1


if __name__ == "__main__":
    raise SystemExit(main())
