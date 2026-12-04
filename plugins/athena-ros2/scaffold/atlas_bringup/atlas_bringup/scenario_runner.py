"""Supervise one real-drone scenario attempt inside the drone-aaa container.

The runner owns preflight, dashboard approval, arming, recording, the child
watchdog, and landing. Scenario modules never receive an arm capability.
"""

from __future__ import annotations

import argparse
import json
import os
import shlex
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import Any
from urllib.request import urlopen

import rclpy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    EstimatorStatusFlags,
    FailsafeFlags,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleControlMode,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleOdometry,
    VehicleStatus,
)
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from .config import (
    DASHBOARD_PROGRESS_TOPIC,
    DASHBOARD_UI_URL,
    EMERGENCY_LAND_CONFIRM_TIMEOUT_SECONDS,
    PX4_FAILSAFE_STALE_SECONDS,
    RUNNER_ARM_AUTH_TIMEOUT_SECONDS,
    RUNNER_DASHBOARD_BRIDGE_URL,
)
from .dashboard import SNAPSHOT_PATH, DashboardProgressReporter, utc_timestamp
from .preflight import (
    PreflightMonitor,
    Readiness,
    flight_fault,
    unexpected_offboard_publisher,
)
from .px4_topics import px4_topic_for_message

MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
PX4_CUSTOM_MAIN_MODE_POSCTL = 3


class FlightSupervisor(Node):
    """Collect live PX4/Vicon samples while the runner waits on the operator."""

    def __init__(self) -> None:
        super().__init__("atlas_scenario_supervisor")
        self.monitor = PreflightMonitor()
        self.position_request_attempted = False
        self.position_health_checked_at: float | None = None
        self.position_request_at: float | None = None
        self.progress = self.create_publisher(String, DASHBOARD_PROGRESS_TOPIC, 10)
        self.commands = self.create_publisher(
            VehicleCommand,
            px4_topic_for_message("/fmu/in/vehicle_command", VehicleCommand),
            10,
        )
        topics = (
            ("/vicon/tas/tas", PoseStamped, self.monitor.accept_pose),
            ("/fmu/out/vehicle_status", VehicleStatus, self.monitor.accept_status),
            ("/fmu/out/vehicle_control_mode", VehicleControlMode, self.monitor.accept_control),
            ("/fmu/out/failsafe_flags", FailsafeFlags, self.monitor.accept_failsafe),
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
        self._atlas_subscriptions = [
            self.create_subscription(
                cls,
                px4_topic_for_message(topic, cls)
                if topic.startswith("/fmu/")
                else topic,
                callback,
                qos_profile_sensor_data,
            )
            for topic, cls, callback in topics
        ]

    def publish(self, payload: dict[str, Any]) -> None:
        message = String()
        message.data = json.dumps(payload, allow_nan=False)
        self.progress.publish(message)

    def command(self, command: int, param1: float = 0.0, param2: float = 0.0) -> None:
        message = VehicleCommand()
        message.timestamp = self.get_clock().now().nanoseconds // 1000
        message.command = command
        message.param1 = param1
        message.param2 = param2
        message.target_system = message.target_component = 1
        message.source_system = message.source_component = 1
        message.from_external = True
        self.commands.publish(message)

    def disarmed_and_landed(self) -> bool:
        monitor = self.monitor
        now = time.monotonic()
        return bool(
            monitor.control is not None
            and now - monitor.control_at < 3
            and not monitor.control.flag_armed
            and monitor.landed is not None
            and now - monitor.landed_at < 3
            and monitor.landed.landed
        )

    def armed(self) -> bool:
        return bool(
            self.monitor.control is not None
            and time.monotonic() - self.monitor.control_at < 3
            and self.monitor.control.flag_armed
        )


def _snapshot(url: str) -> dict[str, Any]:
    with urlopen(f"{url.rstrip('/')}{SNAPSHOT_PATH}", timeout=2) as response:
        return json.load(response)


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


def _px4_probe(check: str) -> dict[str, Any]:
    """Ask the laptop dashboard to run the platform's read-only MAVLink probe."""

    route = "/api/atlas/px4-health" if check == "health" else "/api/atlas/px4-disarmed"
    with urlopen(DASHBOARD_UI_URL.rstrip("/") + route, timeout=18) as response:
        payload = json.load(response)
    if not isinstance(payload, dict) or payload.get("ok") is not True:
        raise RuntimeError(f"PX4 {check} check failed: {payload}")
    if check == "health" and payload.get("armed") is not False:
        raise RuntimeError(f"PX4 health check did not confirm disarm: {payload}")
    if check == "disarmed" and payload.get("armed") is not False:
        raise RuntimeError(f"PX4 disarmed check did not confirm disarm: {payload}")
    return payload


def _landing_confirmed(node: FlightSupervisor) -> bool:
    if node.disarmed_and_landed():
        return True
    monitor = node.monitor
    if monitor.control is not None and time.monotonic() - monitor.control_at < 3:
        return False
    if (
        monitor.landed is None
        or time.monotonic() - monitor.landed_at >= 3
        or not monitor.landed.landed
    ):
        return False
    try:
        # Require a fresh MAVLink disarm check when ROS control mode is stale.
        return _px4_probe("disarmed")["armed"] is False
    except (OSError, ValueError, RuntimeError, KeyError):
        return False


def _readiness(node: FlightSupervisor) -> Readiness:
    """Include publisher topology in each live origin check."""

    ev_topic = px4_topic_for_message(
        "/fmu/in/vehicle_visual_odometry", VehicleOdometry
    )
    offboard_issue = _offboard_publisher_issue(node)
    return node.monitor.evaluate(
        pose_publishers=node.count_publishers("/vicon/tas/tas"),
        ev_publishers=node.count_publishers(ev_topic),
        extra_reasons=(offboard_issue,) if offboard_issue else (),
    )


def _offboard_publisher_issue(
    node: FlightSupervisor, *, max_publishers: int = 0
) -> str | None:
    publishers = {}
    for topic, message_type in (
        ("/fmu/in/offboard_control_mode", OffboardControlMode),
        ("/fmu/in/trajectory_setpoint", TrajectorySetpoint),
    ):
        resolved = px4_topic_for_message(topic, message_type)
        publishers[resolved] = [
            info.node_name for info in node.get_publishers_info_by_topic(resolved)
        ]
    return unexpected_offboard_publisher(publishers, max_publishers=max_publishers)


def _maybe_request_position(node: FlightSupervisor) -> None:
    """Request Position once if a healthy, disarmed PX4 is left in Auto Land."""

    now = time.monotonic()
    if not node.position_request_attempted and node.monitor.can_request_position(now):
        if (
            node.position_health_checked_at is None
            or now - node.position_health_checked_at > 10
        ):
            try:
                _px4_probe("health")
            except (OSError, ValueError, RuntimeError) as exc:
                node.position_request_attempted = True
                node.publish({
                    "schema_version": 1,
                    "kind": "operator_notice",
                    "timestamp": utc_timestamp(),
                    "message": f"PX4 health blocked the Position mode request: {exc}",
                })
            else:
                node.position_health_checked_at = time.monotonic()
        # The probe can outlast sparse PX4 control messages. Wait for a fresh
        # ground-state sample before sending the single mode request.
        if (
            not node.position_request_attempted
            and node.position_health_checked_at is not None
            and time.monotonic() - node.position_health_checked_at <= 10
            and node.monitor.can_request_position()
        ):
            node.command(
                VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                PX4_CUSTOM_MAIN_MODE_POSCTL,
            )
            node.position_request_attempted = True
            node.position_request_at = time.monotonic()
            node.publish({
                "schema_version": 1,
                "kind": "operator_notice",
                "timestamp": utc_timestamp(),
                "message": "Requested Position mode while landed and disarmed; waiting for PX4 confirmation.",
            })
    if node.position_request_at is not None and now - node.position_request_at >= 3:
        node.position_request_at = None
        control = node.monitor.control
        if (
            control is None
            or now - node.monitor.control_at > 3
            or control.flag_control_auto_enabled
            or not control.flag_control_position_enabled
        ):
            node.publish({
                "schema_version": 1,
                "kind": "operator_notice",
                "timestamp": utc_timestamp(),
                "message": "PX4 did not confirm Position mode. Select Position on the RC before confirming.",
            })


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


def _wait_ready(
    node: FlightSupervisor,
    run_id: str,
    scenario_id: str,
    dashboard_url: str,
    artifact_dir: Path,
) -> bool:
    recovery_at = time.monotonic() + 30
    recovered = False
    last_report = 0.0
    dashboard_unavailable_since: float | None = None
    while True:
        if node.armed():
            raise RuntimeError("PX4 armed unexpectedly during origin readiness")
        _maybe_request_position(node)
        now = time.monotonic()
        if now - last_report >= 0.2:
            # The disarmed health probe runs after dashboard approval and just
            # before arming; a blocking shell probe here would stale the card.
            ready = _publish_readiness(node, run_id, scenario_id)
            last_report = now
            if ready:
                return True
        try:
            if _cancelled(_snapshot(dashboard_url), run_id, scenario_id):
                return False
            dashboard_unavailable_since = None
        except (OSError, ValueError):
            if dashboard_unavailable_since is None:
                dashboard_unavailable_since = now
            elif now - dashboard_unavailable_since > 30:
                raise RuntimeError(
                    "Atlas dashboard bridge has been unavailable for 30 seconds"
                )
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
            node.publish(
                {
                    "schema_version": 1,
                    "kind": "operator_notice",
                    "timestamp": utc_timestamp(),
                    "message": diagnosis,
                }
            )
            recovered = True
        time.sleep(0.1)


def _wait_for_approval(
    node: FlightSupervisor,
    reporter: DashboardProgressReporter,
    scenario_id: str,
    dashboard_url: str,
    nonce: str,
) -> bool:
    dashboard_unavailable_since: float | None = None
    while True:
        if node.armed():
            raise RuntimeError("PX4 armed unexpectedly before current confirmation")
        _maybe_request_position(node)
        # Keep readiness fresh while waiting for the operator. A synchronous
        # MAVLink probe can outlast the dashboard's one-second freshness gate;
        # PX4 health is checked again after approval, just before arming.
        _publish_readiness(node, reporter.run_id, scenario_id)
        try:
            scenario = _snapshot(dashboard_url).get("scenario") or {}
        except (OSError, ValueError):
            if dashboard_unavailable_since is None:
                dashboard_unavailable_since = time.monotonic()
            elif time.monotonic() - dashboard_unavailable_since > 30:
                raise RuntimeError(
                    "Atlas dashboard bridge has been unavailable for 30 seconds"
                )
            time.sleep(0.2)
            continue
        dashboard_unavailable_since = None
        if (
            scenario.get("run_id") == reporter.run_id
            and scenario.get("scenario_id") == scenario_id
        ):
            if scenario.get("confirmation_status") == "cancelled":
                return False
            if (
                scenario.get("confirmation_id") == nonce
                and scenario.get("confirmation_status") == "approved"
            ):
                reporter.confirmation_received()
                return True
        time.sleep(0.2)


def _recording_topics(manifest: dict[str, Any]) -> list[str]:
    from rosidl_runtime_py.utilities import get_message

    topics: list[str] = []
    for item in manifest["recording_topics"]:
        topic = str(item["topic"])
        if topic.startswith("/fmu/"):
            topic = px4_topic_for_message(topic, get_message(str(item["message_type"])))
        if topic not in topics:
            topics.append(topic)
    return topics


def _start_recorder(
    manifest: dict[str, Any], artifact_dir: Path
) -> subprocess.Popen[str]:
    log = (artifact_dir / "rosbag.log").open("a", encoding="utf-8")
    process = subprocess.Popen(
        [
            "ros2",
            "bag",
            "record",
            "--output",
            str(artifact_dir / "rosbag"),
            *_recording_topics(manifest),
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


def _land_and_wait(
    node: FlightSupervisor,
    reporter: DashboardProgressReporter,
    reason: str,
    dashboard_url: str,
    scenario_id: str,
) -> bool:
    node.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
    reporter.finish_scenario(
        succeeded=False, message=f"Failsafe landing requested: {reason}"
    )
    deadline = time.monotonic() + 90
    while True:
        if _landing_confirmed(node):
            return True
        if time.monotonic() > deadline:
            node.publish(
                {
                    "schema_version": 1,
                    "kind": "operator_notice",
                    "timestamp": utc_timestamp(),
                    "message": "Landing or disarm is unconfirmed. Attend the drone; Atlas is holding.",
                }
            )
            deadline = float("inf")
        time.sleep(0.2)


def _watch_child(
    node: FlightSupervisor,
    reporter: DashboardProgressReporter,
    scenario: dict[str, Any],
    manifest_path: Path,
    artifact_dir: Path,
) -> str | None:
    scenario_id = str(scenario["scenario_id"])
    log = (artifact_dir / "scenario-child.log").open("a", encoding="utf-8")
    try:
        process = subprocess.Popen(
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
                reporter.run_id,
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        )
    finally:
        log.close()
    events = artifact_dir / "steps.jsonl"
    offset = 0
    started = time.monotonic()
    active: tuple[str, float] | None = None
    budgets = {
        str(step["step_id"]): int(step["time_budget_seconds"])
        for step in scenario["steps"]
    }
    error: str | None = None
    airborne_seen = False
    touchdown_confirmed = False
    while process.poll() is None:
        now = time.monotonic()
        landed = node.monitor.landed
        if landed is not None and now - node.monitor.landed_at < 3 and not landed.landed:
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
                    if event.get("kind") == "step_started" and step_id in budgets:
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
        if issue := _offboard_publisher_issue(node, max_publishers=1):
            error = issue
        elif now - started > int(scenario["scenario_deadline_seconds"]):
            error = "Scenario deadline exceeded"
        elif active and now - active[1] > budgets[active[0]]:
            error = f"Step {active[0]} exceeded its {budgets[active[0]]}s budget"
        elif not touchdown_confirmed and (
            node.monitor.control is None or now - node.monitor.control_at > 3
        ):
            error = "PX4 control mode became stale during flight"
        elif not touchdown_confirmed and not node.monitor.control.flag_armed:
            error = "PX4 disarmed before confirmed touchdown"
        elif not touchdown_confirmed and (
            node.monitor.failsafe is None
            or now - node.monitor.failsafe_at > PX4_FAILSAFE_STALE_SECONDS
        ):
            error = "PX4 failsafe flags became stale during flight"
        elif not touchdown_confirmed and (fault := flight_fault(node.monitor.failsafe)):
            error = fault
        elif not touchdown_confirmed and node.monitor.status is not None and now - node.monitor.status_at < 3 and node.monitor.status.failsafe:
            error = "PX4 reported failsafe"
        elif not touchdown_confirmed and (
            node.monitor.pose is None or now - node.monitor.pose_advanced_at > 0.5
        ):
            error = "Vicon pose stopped advancing during flight"
        elif not touchdown_confirmed and (
            node.monitor.local is None
            or now - node.monitor.local_at > 3
        ):
            error = "PX4 local position became stale during flight"
        elif not touchdown_confirmed and (
            not node.monitor.local.xy_valid
            or not node.monitor.local.z_valid
            or node.monitor.local.dead_reckoning
        ):
            error = "PX4 local position fusion became invalid during flight"
        elif not touchdown_confirmed and (
            node.monitor.estimator is None
            or now - node.monitor.estimator_at > 3
        ):
            error = "PX4 estimator status became stale during flight"
        elif not touchdown_confirmed and (
            not node.monitor.estimator.cs_ev_pos
            or not node.monitor.estimator.cs_ev_yaw
            or not node.monitor.estimator.cs_ev_hgt
            or node.monitor.estimator.reject_hor_pos
            or node.monitor.estimator.reject_ver_pos
            or node.monitor.estimator.reject_yaw
        ):
            error = "PX4 external-vision fusion became invalid during flight"
        if error:
            _stop_process(process)
            break
        time.sleep(0.1)
    result_path = artifact_dir / "child_result.json"
    if error is None:
        try:
            result = json.loads(result_path.read_text(encoding="utf-8"))
            if not result.get("passed"):
                error = str(result.get("error") or "Scenario child failed")
        except (OSError, ValueError):
            error = f"Scenario child exited {process.returncode} without a valid result"
    return error


def run_attempt(args: argparse.Namespace) -> dict[str, Any]:
    artifact_dir = args.artifact_dir.resolve()
    artifact_dir.mkdir(parents=True, exist_ok=True)
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    scenario = next(
        (
            item
            for item in manifest["scenarios"]
            if item["scenario_id"] == args.scenario_id
        ),
        None,
    )
    if scenario is None:
        raise ValueError(f"Unknown scenario {args.scenario_id}")
    result: dict[str, Any] = {
        "scenario_id": args.scenario_id,
        "attempt": args.attempt,
        "status": "pending",
        "flight_started": False,
        "landing_confirmed": False,
        "artifact_dir": str(artifact_dir),
    }
    rclpy.init()
    node = FlightSupervisor()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    import threading

    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    reporter = DashboardProgressReporter(
        manifest["scenarios"], args.run_id, node.publish
    )
    recorder: subprocess.Popen[str] | None = None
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
        nonce = reporter.request_scenario_confirmation(args.scenario_id)
        if not nonce:
            raise ValueError(f"Unknown scenario {args.scenario_id}")
        if not _wait_ready(
            node, args.run_id, args.scenario_id, args.dashboard_url, artifact_dir
        ):
            result["status"] = "cancelled"
            return result
        recorder = _start_recorder(manifest, artifact_dir)
        while True:
            if not _wait_for_approval(
                node, reporter, args.scenario_id, args.dashboard_url, nonce
            ):
                result["status"] = "cancelled"
                return result
            preflight = _readiness(node)
            if not preflight.ready:
                nonce = reporter.request_scenario_confirmation(args.scenario_id)
                if not _wait_ready(node, args.run_id, args.scenario_id, args.dashboard_url, artifact_dir):
                    result["status"] = "cancelled"
                    return result
                continue
            try:
                px4_health = _px4_probe("health")
            except (OSError, ValueError, RuntimeError) as exc:
                node.publish({
                    "schema_version": 1,
                    "kind": "operator_notice",
                    "timestamp": utc_timestamp(),
                    "message": f"PX4 fence or RC health changed before arming: {exc}",
                })
                nonce = reporter.request_scenario_confirmation(args.scenario_id)
                if not _wait_ready(node, args.run_id, args.scenario_id, args.dashboard_url, artifact_dir):
                    result["status"] = "cancelled"
                    return result
                continue
            # The health probe can take seconds; sample both ground baselines
            # only after readiness is still valid, immediately before arming.
            preflight = _readiness(node)
            if not preflight.ready:
                nonce = reporter.request_scenario_confirmation(args.scenario_id)
                if not _wait_ready(node, args.run_id, args.scenario_id, args.dashboard_url, artifact_dir):
                    result["status"] = "cancelled"
                    return result
                continue
            pose = node.monitor.pose
            local = node.monitor.local
            if pose is None or local is None:
                raise RuntimeError("Approved Vicon or PX4 position is unavailable")
            result["preflight"] = {
                "ready": True,
                "x_m": preflight.x_m,
                "y_m": preflight.y_m,
                "yaw_deg": preflight.yaw_deg,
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
                "px4_health": px4_health,
                "checked_at": utc_timestamp(),
            }
            result["preflight"]["approval_id"] = nonce
            result["preflight"]["checked_at_monotonic"] = time.monotonic()
            (artifact_dir / "preflight.json").write_text(
                json.dumps(result["preflight"], indent=2) + "\n", encoding="utf-8"
            )
            arm_requested_at = time.monotonic()
            node.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
            reporter.arm_requested()
            arm_deadline = time.monotonic() + RUNNER_ARM_AUTH_TIMEOUT_SECONDS
            while time.monotonic() < arm_deadline and node.monitor.armed_seen_at < arm_requested_at:
                time.sleep(0.1)
            if node.monitor.armed_seen_at >= arm_requested_at and node.armed():
                result["flight_started"] = True
                break
            if node.monitor.armed_seen_at >= arm_requested_at:
                result["flight_started"] = True
                result["status"] = "failed"
                result["error"] = "PX4 armed but disarmed before scenario startup"
                result["landing_confirmed"] = _land_and_wait(
                    node, reporter, result["error"], args.dashboard_url, args.scenario_id
                )
                return result
            reporter.finish_scenario(
                succeeded=False,
                message="PX4 did not arm in 10 seconds. Check PX4 Messages and SH authorization before confirming again.",
            )
            if node.armed():
                result["flight_started"] = True
                result["status"] = "failed"
                result["error"] = "PX4 armed after the SH acknowledgement deadline"
                result["landing_confirmed"] = _land_and_wait(
                    node, reporter, result["error"], args.dashboard_url, args.scenario_id
                )
                return result
            if not _landing_confirmed(node):
                _land_and_wait(
                    node,
                    reporter,
                    "Arm status uncertain after SH timeout",
                    args.dashboard_url,
                    args.scenario_id,
                )
            nonce = reporter.request_scenario_confirmation(args.scenario_id)
            if not _wait_ready(
                node, args.run_id, args.scenario_id, args.dashboard_url, artifact_dir
            ):
                result["status"] = "cancelled"
                return result
        reporter.start_scenario(args.scenario_id)
        error = _watch_child(node, reporter, scenario, args.manifest, artifact_dir)
        if error:
            result["status"] = "failed"
            result["error"] = error
            result["landing_confirmed"] = _land_and_wait(
                node, reporter, error, args.dashboard_url, args.scenario_id
            )
        else:
            landing_confirmed = _landing_confirmed(node)
            if not landing_confirmed:
                node.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            deadline = time.monotonic() + 90
            while not landing_confirmed and time.monotonic() < deadline:
                time.sleep(0.2)
                landing_confirmed = _landing_confirmed(node)
            if landing_confirmed:
                result["status"] = "passed"
                result["landing_confirmed"] = True
                reporter.finish_scenario(succeeded=True)
            else:
                result["status"] = "failed"
                result["error"] = (
                    "Scenario ended but landing or disarm was not confirmed"
                )
                result["landing_confirmed"] = _land_and_wait(
                    node,
                    reporter,
                    result["error"],
                    args.dashboard_url,
                    args.scenario_id,
                )
        return result
    except (Exception, KeyboardInterrupt) as exc:  # noqa: BLE001 - landing must run for unexpected runtime faults.
        result["status"] = (
            "failed" if result["flight_started"] or node.armed() else "startup_failed"
        )
        result["error"] = f"{type(exc).__name__}: {exc}"
        if result["status"] == "failed":
            result["flight_started"] = True
            result["landing_confirmed"] = _land_and_wait(
                node, reporter, result["error"], args.dashboard_url, args.scenario_id
            )
        else:
            result["landing_confirmed"] = _landing_confirmed(node)
        return result
    finally:
        _stop_process(recorder)
        (artifact_dir / "result.json").write_text(
            json.dumps(result, indent=2) + "\n", encoding="utf-8"
        )
        executor.shutdown(timeout_sec=2)
        spin.join(timeout=2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def emergency_land(artifact_dir: Path, run_id: str, scenario_id: str) -> dict[str, Any]:
    """Request landing after a runner crash and report whether PX4 confirms it."""

    import threading

    artifact_dir.mkdir(parents=True, exist_ok=True)
    result: dict[str, Any] = {
        "scenario_id": scenario_id,
        "status": "failed",
        "flight_started": True,  # Unknown after a runner crash; count conservatively.
        "landing_confirmed": False,
        "error": "Scenario runner exited without a reliable result",
        "artifact_dir": str(artifact_dir),
    }
    rclpy.init()
    node = FlightSupervisor()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        deadline = time.monotonic() + EMERGENCY_LAND_CONFIRM_TIMEOUT_SECONDS
        next_command = 0.0
        while time.monotonic() < deadline:
            if _landing_confirmed(node):
                result["landing_confirmed"] = True
                break
            now = time.monotonic()
            if now >= next_command:
                node.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                node.publish({
                    "schema_version": 1,
                    "kind": "operator_notice",
                    "timestamp": utc_timestamp(),
                    "run_id": run_id,
                    "scenario_id": scenario_id,
                    "message": "Atlas runner failed; failsafe landing requested. Inspect the drone.",
                })
                next_command = now + 2.0
            time.sleep(0.2)
        if not result["landing_confirmed"]:
            result["error"] += "; landing or disarm could not be confirmed"
        return result
    finally:
        (artifact_dir / "emergency_result.json").write_text(
            json.dumps(result, indent=2) + "\n", encoding="utf-8"
        )
        executor.shutdown(timeout_sec=2)
        spin.join(timeout=2)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--scenario-id")
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--attempt", type=int, default=1)
    parser.add_argument("--artifact-dir", type=Path, required=True)
    parser.add_argument("--dashboard-url", default=RUNNER_DASHBOARD_BRIDGE_URL)
    parser.add_argument("--confirm-flight", action="store_true")
    parser.add_argument("--emergency-land", action="store_true")
    args = parser.parse_args()
    if args.emergency_land:
        if not args.scenario_id or args.confirm_flight:
            parser.error("--emergency-land needs a scenario ID and no flight confirmation")
        result = emergency_land(args.artifact_dir, args.run_id, args.scenario_id)
        print(json.dumps(result), flush=True)
        return 0 if result["landing_confirmed"] else 1
    if args.manifest is None or not args.scenario_id:
        parser.error("--manifest and --scenario-id are required for a scenario")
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
        (args.artifact_dir / "result.json").write_text(
            json.dumps(result, indent=2) + "\n", encoding="utf-8"
        )
    print(json.dumps(result), flush=True)
    return 0 if result["status"] in {"passed", "cancelled"} else 1


if __name__ == "__main__":
    raise SystemExit(main())
