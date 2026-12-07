"""Supervised 0.75 m vertical AAA takeoff, hover, and landing."""

from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any
from urllib.request import urlopen

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    FailsafeFlags,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleControlMode,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.qos import qos_profile_sensor_data

from atlas_bringup.config import DASHBOARD_UI_URL, px4_health_url
from atlas_bringup.preflight import flight_fault
from atlas_bringup.px4_topics import px4_topic_for_message

AAA_SCRIPTS = Path("/opt/drone_platform/scripts/aaa_launching")
ROS_CHECK = AAA_SCRIPTS / "aaa_ros_check.py"
ORIGINAL_FENCE_PLAN = AAA_SCRIPTS.parents[1] / "config/platforms/prototype-uav-01/px4/original_fence.plan"
PX4_DISARMED_ENDPOINT = DASHBOARD_UI_URL.rstrip("/") + "/api/atlas/px4-disarmed"


def _read_json_result(command: list[str], timeout: float) -> dict[str, Any]:
    result = subprocess.run(
        command,
        check=False,
        capture_output=True,
        text=True,
        timeout=timeout,
    )
    lines = [line for line in result.stdout.splitlines() if line.strip()]
    if not lines:
        raise RuntimeError(
            f"Health probe produced no JSON (exit={result.returncode}): "
            f"{result.stderr.strip()}"
        )
    try:
        payload = json.loads(lines[-1])
    except json.JSONDecodeError as exc:
        raise RuntimeError(
            f"Health probe returned invalid JSON: {lines[-1]!r}; "
            f"stderr={result.stderr.strip()}"
        ) from exc
    if not isinstance(payload, dict):
        raise TypeError("Health probe JSON result was not an object")
    if result.returncode != 0 or payload.get("ok") is not True:
        details = payload.get("issues", payload.get("errors", payload))
        raise RuntimeError(f"AAA health probe failed: {details}")
    return payload


def _dashboard_px4_probe(endpoint: str, timeout: float = 18.0) -> dict[str, Any]:
    """Use the laptop dashboard proxy for read-only Pi MAVLink health checks."""
    with urlopen(endpoint, timeout=timeout) as response:
        payload = json.load(response)
    if not isinstance(payload, dict):
        raise TypeError(f"PX4 health endpoint returned a non-object: {payload!r}")
    if payload.get("ok") is not True:
        details = payload.get("issues", payload.get("errors", payload))
        raise RuntimeError(f"PX4 health endpoint reported failure: {details}")
    return payload


def _health_probe(timeout: float = 18.0) -> dict[str, Any]:
    payload = _dashboard_px4_probe(px4_health_url("original"), timeout)
    if not isinstance(payload.get("armed"), bool):
        raise TypeError(f"PX4 health response omitted armed state: {payload}")
    return payload


def _disarmed_probe(timeout: float = 8.0) -> dict[str, Any]:
    payload = _dashboard_px4_probe(PX4_DISARMED_ENDPOINT, timeout)
    if payload.get("armed") is not False:
        raise RuntimeError(f"PX4 disarmed endpoint did not confirm disarm: {payload}")
    return payload


def _ros_monitor(timeout: float = 9.0, *, post_touchdown: bool = False) -> dict[str, Any]:
    mode = "readiness" if post_touchdown else "monitor"
    return _read_json_result(
        [
            sys.executable,
            str(ROS_CHECK),
            mode,
            "--plan",
            str(ORIGINAL_FENCE_PLAN),
            "--agreement",
            "0.5",
            *(["--stable", "1.0"] if post_touchdown else []),
            "--timeout",
            "6.0",
        ],
        timeout,
    )


class LiveSignals:
    """Fresh PX4/Vicon signals and samples collected by the scenario process."""

    def __init__(self, context: Any) -> None:
        self.lock = threading.Lock()
        self.pose: PoseStamped | None = None
        self.pose_at = 0.0
        self.local: VehicleLocalPosition | None = None
        self.local_at = 0.0
        self.status: VehicleStatus | None = None
        self.status_at = 0.0
        self.control: VehicleControlMode | None = None
        self.control_at = 0.0
        self.failsafe: FailsafeFlags | None = None
        self.failsafe_at = 0.0
        self.landed: VehicleLandDetected | None = None
        self.landed_at = 0.0
        self.heartbeat_at = 0.0
        self.heartbeat_first_at = 0.0
        self.heartbeat_count = 0
        self.heartbeat_timestamp = 0
        self.setpoint_at = 0.0
        self.setpoint_first_at = 0.0
        self.setpoint_count = 0
        self.setpoint_timestamp = 0
        self.acks: deque[VehicleCommandAck] = deque(maxlen=100)
        self.pose_samples: deque[tuple[float, PoseStamped]] = deque(maxlen=6000)
        self.local_samples: deque[tuple[float, VehicleLocalPosition]] = deque(maxlen=6000)

        self._subscriptions = [
            context.node.create_subscription(
                PoseStamped, "/vicon/tas/tas", self._pose, qos_profile_sensor_data
            ),
            context.node.create_subscription(
                VehicleLocalPosition,
                px4_topic_for_message(
                    "/fmu/out/vehicle_local_position", VehicleLocalPosition
                ),
                self._local,
                qos_profile_sensor_data,
            ),
            context.node.create_subscription(
                VehicleStatus,
                px4_topic_for_message("/fmu/out/vehicle_status_v1", VehicleStatus),
                self._status,
                qos_profile_sensor_data,
            ),
            context.node.create_subscription(
                VehicleControlMode,
                px4_topic_for_message("/fmu/out/vehicle_control_mode", VehicleControlMode),
                self._control,
                qos_profile_sensor_data,
            ),
            context.node.create_subscription(
                FailsafeFlags,
                px4_topic_for_message("/fmu/out/failsafe_flags", FailsafeFlags),
                self._failsafe,
                qos_profile_sensor_data,
            ),
            context.node.create_subscription(
                VehicleLandDetected,
                px4_topic_for_message(
                    "/fmu/out/vehicle_land_detected", VehicleLandDetected
                ),
                self._landed,
                qos_profile_sensor_data,
            ),
            context.node.create_subscription(
                OffboardControlMode,
                px4_topic_for_message(
                    "/fmu/in/offboard_control_mode", OffboardControlMode
                ),
                self._heartbeat,
                qos_profile_sensor_data,
            ),
            context.node.create_subscription(
                TrajectorySetpoint,
                px4_topic_for_message(
                    "/fmu/in/trajectory_setpoint", TrajectorySetpoint
                ),
                self._setpoint,
                qos_profile_sensor_data,
            ),
            context.node.create_subscription(
                VehicleCommandAck,
                px4_topic_for_message(
                    "/fmu/out/vehicle_command_ack_v1", VehicleCommandAck
                ),
                self._ack,
                qos_profile_sensor_data,
            ),
        ]

    def _pose(self, message: PoseStamped) -> None:
        now = time.monotonic()
        with self.lock:
            self.pose, self.pose_at = message, now
            self.pose_samples.append((now, message))

    def _local(self, message: VehicleLocalPosition) -> None:
        now = time.monotonic()
        with self.lock:
            self.local, self.local_at = message, now
            self.local_samples.append((now, message))

    def _status(self, message: VehicleStatus) -> None:
        with self.lock:
            self.status, self.status_at = message, time.monotonic()

    def _control(self, message: VehicleControlMode) -> None:
        with self.lock:
            self.control, self.control_at = message, time.monotonic()

    def _failsafe(self, message: FailsafeFlags) -> None:
        with self.lock:
            self.failsafe, self.failsafe_at = message, time.monotonic()

    def _landed(self, message: VehicleLandDetected) -> None:
        with self.lock:
            self.landed, self.landed_at = message, time.monotonic()

    def _heartbeat(self, message: OffboardControlMode) -> None:
        with self.lock:
            timestamp = int(message.timestamp)
            if timestamp > self.heartbeat_timestamp:
                now = time.monotonic()
                if not self.heartbeat_count:
                    self.heartbeat_first_at = now
                self.heartbeat_count += 1
                self.heartbeat_timestamp = timestamp
                self.heartbeat_at = now

    def _setpoint(self, message: TrajectorySetpoint) -> None:
        with self.lock:
            timestamp = int(message.timestamp)
            if timestamp > self.setpoint_timestamp:
                now = time.monotonic()
                if not self.setpoint_count:
                    self.setpoint_first_at = now
                self.setpoint_count += 1
                self.setpoint_timestamp = timestamp
                self.setpoint_at = now

    def _ack(self, message: VehicleCommandAck) -> None:
        with self.lock:
            self.acks.append(message)

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            return {
                "pose": self.pose,
                "pose_at": self.pose_at,
                "local": self.local,
                "local_at": self.local_at,
                "status": self.status,
                "status_at": self.status_at,
                "control": self.control,
                "control_at": self.control_at,
                "failsafe": self.failsafe,
                "failsafe_at": self.failsafe_at,
                "landed": self.landed,
                "landed_at": self.landed_at,
                "heartbeat_at": self.heartbeat_at,
                "heartbeat_first_at": self.heartbeat_first_at,
                "heartbeat_count": self.heartbeat_count,
                "setpoint_at": self.setpoint_at,
                "setpoint_first_at": self.setpoint_first_at,
                "setpoint_count": self.setpoint_count,
                "acks": list(self.acks),
                "pose_samples": list(self.pose_samples),
                "local_samples": list(self.local_samples),
            }


def _assert_flight_state(
    signals: LiveSignals, *, require_offboard: bool = False,
    require_armed: bool = True,
) -> VehicleControlMode:
    snapshot = signals.snapshot()
    now = time.monotonic()
    control = snapshot["control"]
    if control is None or now - snapshot["control_at"] > 2.0:
        raise RuntimeError("PX4 control mode is missing or stale")
    if require_armed and not control.flag_armed:
        raise RuntimeError("PX4 disarmed before confirmed touchdown")
    flags = snapshot["failsafe"]
    if flags is None or now - snapshot["failsafe_at"] > 2.0:
        raise RuntimeError("PX4 failsafe flags are missing or stale")
    if fault := flight_fault(flags):
        raise RuntimeError(fault)
    status = snapshot["status"]
    if status is not None and now - snapshot["status_at"] <= 3.0 and status.failsafe:
        raise RuntimeError("PX4 reports failsafe")
    if require_offboard and not control.flag_control_offboard_enabled:
        raise RuntimeError("PX4 is not in Offboard mode")
    return control


def _assert_live_positions(signals: LiveSignals) -> tuple[PoseStamped, VehicleLocalPosition]:
    snapshot = signals.snapshot()
    now = time.monotonic()
    pose, local = snapshot["pose"], snapshot["local"]
    if pose is None or now - snapshot["pose_at"] > 0.5:
        raise RuntimeError("Vicon pose is missing, stale, or not advancing")
    if local is None or now - snapshot["local_at"] > 3.0:
        raise RuntimeError("PX4 local-position telemetry is missing or stale")
    if pose.header.frame_id != "map":
        raise RuntimeError(f"Vicon frame must be map, got {pose.header.frame_id!r}")
    if not all(
        math.isfinite(float(value))
        for value in (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)
    ):
        raise RuntimeError("Vicon position contains a non-finite value")
    if not (
        local.xy_valid
        and local.z_valid
        and local.heading_good_for_control
        and not local.dead_reckoning
    ):
        raise RuntimeError("PX4 fused local-position validity flags are not acceptable")
    return pose, local


def _check_hover_sample(
    pose: PoseStamped,
    local: VehicleLocalPosition,
    ground_vicon: tuple[float, float, float],
    ground_local: tuple[float, float, float],
) -> None:
    vp = pose.pose.position
    vicon_xy = math.hypot(vp.x - ground_vicon[0], vp.y - ground_vicon[1])
    vicon_height = vp.z - ground_vicon[2]
    px4_xy = math.hypot(local.x - ground_local[0], local.y - ground_local[1])
    px4_height = ground_local[2] - local.z  # PX4 local frame is NED.
    if vicon_xy > 0.15 or px4_xy > 0.15:
        raise RuntimeError(
            f"Horizontal hold exceeded 0.15 m: Vicon={vicon_xy:.3f} m, "
            f"PX4={px4_xy:.3f} m"
        )
    if abs(vicon_height - 0.75) > 0.15 or abs(px4_height - 0.75) > 0.15:
        raise RuntimeError(
            f"0.75 m hover tolerance exceeded: Vicon={vicon_height:.3f} m, "
            f"PX4={px4_height:.3f} m"
        )


class OffboardSetpointStream:
    """Publish this scenario's fixed PX4 local-position target at 20 Hz."""

    def __init__(self, context: Any, local: VehicleLocalPosition) -> None:
        self.node = context.node
        self.lock = threading.Lock()
        self.target = (float(local.x), float(local.y), float(local.z), float(local.heading))
        if not all(math.isfinite(value) for value in self.target):
            raise RuntimeError("PX4 local takeoff setpoint is not finite")
        self.active = True
        self.mode_publisher = self.node.create_publisher(
            OffboardControlMode,
            px4_topic_for_message("/fmu/in/offboard_control_mode", OffboardControlMode),
            10,
        )
        self.target_publisher = self.node.create_publisher(
            TrajectorySetpoint,
            px4_topic_for_message("/fmu/in/trajectory_setpoint", TrajectorySetpoint),
            10,
        )
        self.timer = self.node.create_timer(0.05, self.publish)

    def climb(self, height_m: float) -> None:
        with self.lock:
            x, y, ground_z, yaw = self.target
            self.target = (x, y, ground_z - height_m, yaw)

    def publish(self) -> None:
        with self.lock:
            if not self.active:
                return
            x, y, z, yaw = self.target
        timestamp = self.node.get_clock().now().nanoseconds // 1000
        mode = OffboardControlMode()
        mode.timestamp = timestamp
        mode.position = True
        target = TrajectorySetpoint()
        target.timestamp = timestamp
        target.position = [x, y, z]
        target.velocity = [math.nan] * 3
        target.acceleration = [math.nan] * 3
        target.jerk = [math.nan] * 3
        target.yaw = yaw
        target.yawspeed = math.nan
        self.mode_publisher.publish(mode)
        self.target_publisher.publish(target)

    def stop(self) -> None:
        with self.lock:
            self.active = False
        self.timer.cancel()


class HealthSampler:
    """Keep the maintained AAA ROS and PX4 health probes running in flight."""

    def __init__(self, context: Any) -> None:
        self.context = context
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.failures: list[str] = []
        self.health_count = 0
        self.ros_count = 0
        self.health_started_at = 0.0
        self.health_completed_at = 0.0
        self.ros_completed_at = 0.0
        self.flight_started_at: float | None = None
        self.flight_health_count = 0
        self.flight_ros_count = 0
        self.touchdown_at: float | None = None
        self.post_touchdown_health = False
        self.post_touchdown_ros = False
        self.threads: list[threading.Thread] = []

    def start(self) -> None:
        # The parent's saved pre-arm record already includes PX4 health. Begin
        # the continuous ROS monitor now; start the first flight health probe
        # when Atlas begins streaming setpoints.
        thread = threading.Thread(target=self._ros_loop, daemon=True)
        self.threads.append(thread)
        thread.start()

    def _record(self, name: str, started: float, payload: dict[str, Any]) -> None:
        completed = time.monotonic()
        with self.lock:
            if name == "px4_health":
                self.health_count += 1
                self.health_started_at = started
                self.health_completed_at = completed
                if self.flight_started_at is not None and started >= self.flight_started_at:
                    self.flight_health_count += 1
                if self.touchdown_at is not None and started >= self.touchdown_at:
                    self.post_touchdown_health = True
            else:
                self.ros_count += 1
                self.ros_completed_at = completed
                if self.flight_started_at is not None and started >= self.flight_started_at:
                    self.flight_ros_count += 1
                if self.touchdown_at is not None and started >= self.touchdown_at:
                    self.post_touchdown_ros = True
        path = self.context.artifact_dir / "aaa-live-probes.jsonl"
        entry = {
            "probe": name,
            "started_monotonic": started,
            "completed_monotonic": completed,
            "result": payload,
        }
        with path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(entry, allow_nan=False) + "\n")
            stream.flush()
            os.fsync(stream.fileno())

    def _failure(self, name: str, exc: Exception) -> None:
        message = f"{name} probe failed: {type(exc).__name__}: {exc}"
        with self.lock:
            self.failures.append(message)
        try:
            self.context.event("health_probe_failed", message=message)
        except OSError:
            pass

    def _health_loop(self) -> None:
        while not self.stop_event.is_set():
            started = time.monotonic()
            try:
                payload = _health_probe(timeout=14.0)
                self._record("px4_health", started, payload)
            except Exception as exc:  # noqa: BLE001 - fail closed on unavailable fence evidence
                self._failure("PX4/MAVLink health", exc)
                return
            self.stop_event.wait(2.0)

    def _ros_loop(self) -> None:
        while not self.stop_event.is_set():
            started = time.monotonic()
            with self.lock:
                post_touchdown = self.touchdown_at is not None
            try:
                payload = _ros_monitor(timeout=9.0, post_touchdown=post_touchdown)
                self._record("aaa_ros_monitor", started, payload)
            except Exception as exc:  # noqa: BLE001 - stale/missing agreement evidence is unsafe
                self._failure("AAA ROS position monitor", exc)
                return
            self.stop_event.wait(0.5)

    def assert_healthy(self) -> None:
        with self.lock:
            if self.failures:
                raise RuntimeError("; ".join(self.failures))

    def wait_for_initial(
        self, context: Any, timeout: float = 16.0, *, require_health: bool = True
    ) -> None:
        def received() -> bool:
            self.assert_healthy()
            with self.lock:
                return self.ros_count >= 1 and (
                    not require_health or self.health_count >= 1
                )

        context.wait_for_condition(
            received,
            timeout_seconds=timeout,
            description="initial AAA PX4 fence and Vicon/PX4 agreement probes",
        )
        self.assert_healthy()

    def mark_flight_start(self, started_at: float) -> None:
        with self.lock:
            if self.flight_started_at is None:
                self.flight_started_at = started_at
                thread = threading.Thread(target=self._health_loop, daemon=True)
                self.threads.append(thread)
                thread.start()

    def mark_touchdown(self) -> None:
        with self.lock:
            self.touchdown_at = time.monotonic()

    def wait_for_post_touchdown_evidence(self, context: Any, timeout: float) -> None:
        def received() -> bool:
            self.assert_healthy()
            with self.lock:
                return self.post_touchdown_health and self.post_touchdown_ros

        context.wait_for_condition(
            received,
            timeout_seconds=timeout,
            description="post-touchdown PX4 fence-health and AAA position-monitor probes",
        )
        self.assert_healthy()

    def stop(self) -> None:
        self.stop_event.set()


def run(context: Any, scenario: dict[str, Any]) -> None:
    """Run the ordered plan with Atlas-owned PX4 Offboard setpoints."""

    signals = LiveSignals(context)
    sampler = HealthSampler(context)
    stream: OffboardSetpointStream | None = None
    baseline: dict[str, tuple[float, float, float]] = {}
    timeline_started_at: list[float | None] = [None]
    hold_sample_indices: dict[str, int] = {"pose": 0, "local": 0}
    land_ack_index = 0

    def preflight() -> None:
        # The maintained parent runner owns all pre-arm checks, dashboard approval,
        # and the arm request. Inspect its fresh artifact rather than repeating any
        # preflight action after this child has started.
        preflight_path = context.artifact_dir / "preflight.json"
        try:
            record = json.loads(preflight_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise RuntimeError(f"Runner preflight record is unavailable: {exc}") from exc
        if not isinstance(record, dict) or record.get("ready") is not True:
            raise RuntimeError(f"Runner preflight record is not ready: {record!r}")
        if not isinstance(record.get("approval_id"), str) or not record["approval_id"]:
            raise RuntimeError("Runner preflight record has no dashboard approval ID")
        checked_at = record.get("checked_at_monotonic")
        age = time.monotonic() - checked_at if isinstance(checked_at, (int, float)) else math.inf
        if not 0 <= age <= 20:
            raise RuntimeError(f"Runner preflight record is stale or invalid (age={age:.1f}s)")
        health_record = record.get("px4_health")
        if (
            not isinstance(health_record, dict)
            or health_record.get("ok") is not True
            or health_record.get("armed") is not False
        ):
            raise RuntimeError(
                f"Pre-arm dashboard PX4 health evidence is missing or failed: {health_record!r}"
            )
        for coordinate in ("x_m", "y_m"):
            value = record.get(coordinate)
            if not isinstance(value, (int, float)) or not math.isfinite(float(value)):
                raise RuntimeError(f"Runner preflight omitted finite {coordinate}")
        if math.hypot(float(record["x_m"]), float(record["y_m"])) > 0.15:
            raise RuntimeError("Runner preflight origin check exceeded 0.15 m")
        context.event(
            "runner_preflight_record_verified",
            step_id="preflight",
            message=json.dumps(record, allow_nan=False),
        )

        def initial_telemetry_ready() -> bool:
            snapshot = signals.snapshot()
            now = time.monotonic()
            control = snapshot["control"]
            landed = snapshot["landed"]
            if control is not None and now - snapshot["control_at"] <= 2.0 and not control.flag_armed:
                raise RuntimeError("PX4 disarmed during telemetry startup")
            if landed is not None and now - snapshot["landed_at"] <= 3.0 and not landed.landed:
                raise RuntimeError("PX4 no longer reports landed during telemetry startup")
            # DDS discovery can lag the child's first Vicon callback. Give all
            # required PX4 subscriptions a short window before validating them.
            return all(
                snapshot[name] is not None and now - snapshot[f"{name}_at"] <= age
                for name, age in (
                    ("pose", 0.5), ("local", 3.0), ("control", 2.0),
                    ("failsafe", 2.0), ("landed", 3.0),
                )
            )

        context.wait_for_condition(
            initial_telemetry_ready,
            timeout_seconds=3.0,
            description="fresh Vicon pose and PX4 local, control, failsafe, and landed telemetry",
        )
        pose, local = _assert_live_positions(signals)
        snapshot = signals.snapshot()
        landed = snapshot["landed"]
        now = time.monotonic()
        _assert_flight_state(signals)
        if landed is None or now - snapshot["landed_at"] > 3.0 or not landed.landed:
            raise RuntimeError("PX4 must report landed before Offboard setpoints start")
        point = pose.pose.position
        if math.hypot(point.x, point.y) > 0.15:
            raise RuntimeError(
                f"Vicon takeoff position is outside the 0.15 m origin check: "
                f"x={point.x:.3f}, y={point.y:.3f}"
            )
        baseline["vicon"] = (float(point.x), float(point.y), float(point.z))
        baseline["local"] = (float(local.x), float(local.y), float(local.z))
        sampler.start()
        sampler.wait_for_initial(context, timeout=9.0, require_health=False)

    def takeoff_and_start_stream() -> None:
        nonlocal stream
        _assert_flight_state(signals)
        pose, local = _assert_live_positions(signals)
        if math.hypot(
            pose.pose.position.x - baseline["vicon"][0],
            pose.pose.position.y - baseline["vicon"][1],
        ) > 0.15:
            raise RuntimeError("Drone moved from the approved Vicon takeoff point")
        stream = OffboardSetpointStream(context, local)
        sampler.mark_flight_start(time.monotonic())

        def offboard_stream_primed() -> bool:
            sampler.assert_healthy()
            _assert_flight_state(signals)
            _assert_live_positions(signals)
            snap = signals.snapshot()
            now = time.monotonic()
            return bool(
                snap["heartbeat_at"] and snap["setpoint_at"]
                and snap["heartbeat_count"] >= 10 and snap["setpoint_count"] >= 10
                and now - snap["heartbeat_first_at"] >= 1.0
                and now - snap["setpoint_first_at"] >= 1.0
                and now - snap["heartbeat_at"] < 0.25
                and now - snap["setpoint_at"] < 0.25
            )

        context.wait_for_condition(
            offboard_stream_primed,
            timeout_seconds=5.0,
            description="one second of Atlas Offboard heartbeats and position setpoints",
        )
        context.flight_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0
        )
        context.event(
            "offboard_mode_requested", step_id="arm-offboard-takeoff",
            message="Requested PX4 Offboard after one second of live Atlas setpoints.",
        )

        def offboard_selected() -> bool:
            sampler.assert_healthy()
            control = _assert_flight_state(signals)
            current = signals.snapshot()
            if any(
                ack.command == VehicleCommand.VEHICLE_CMD_DO_SET_MODE
                and ack.result not in {
                    VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
                    VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS,
                }
                for ack in current["acks"]
            ):
                raise RuntimeError("PX4 rejected the Offboard mode request")
            return control.flag_control_offboard_enabled

        context.wait_for_condition(
            offboard_selected,
            timeout_seconds=5.0,
            description="PX4 Offboard mode after the guarded mode request",
        )
        stream.climb(0.75)
        context.event(
            "takeoff_target_published", step_id="arm-offboard-takeoff",
            message="Atlas began streaming a fixed 0.75 m target above the approved origin.",
        )

        def takeoff_target_reached() -> bool:
            sampler.assert_healthy()
            _assert_flight_state(signals, require_offboard=True)
            pose, local = _assert_live_positions(signals)
            vicon = pose.pose.position
            vicon_height = vicon.z - baseline["vicon"][2]
            local_height = baseline["local"][2] - local.z
            if (
                math.hypot(vicon.x - baseline["vicon"][0], vicon.y - baseline["vicon"][1]) > 0.15
                or math.hypot(local.x - baseline["local"][0], local.y - baseline["local"][1]) > 0.15
            ):
                raise RuntimeError("Horizontal motion exceeded 0.15 m during takeoff")
            if vicon_height > 0.9 or local_height > 0.9:
                raise RuntimeError("Takeoff exceeded the 0.75 +/- 0.15 m height envelope")
            if vicon_height >= 0.6 and local_height >= 0.6:
                _check_hover_sample(pose, local, baseline["vicon"], baseline["local"])
                return True
            return False

        context.wait_for_condition(
            takeoff_target_reached,
            timeout_seconds=10.0,
            description="0.75 m takeoff target in Vicon and PX4 local position",
        )
        timeline_started_at[0] = time.monotonic()
        current = signals.snapshot()
        hold_sample_indices["pose"] = len(current["pose_samples"])
        hold_sample_indices["local"] = len(current["local_samples"])
        context.event(
            "takeoff_setpoint_reached", step_id="arm-offboard-takeoff",
            message="Live Vicon and PX4 local position confirmed the 0.75 m target.",
        )

    def hover_for_three_seconds() -> None:
        nonlocal land_ack_index
        started = timeline_started_at[0]
        if started is None:
            raise RuntimeError("Atlas takeoff target was not reached")
        last_pose_index = hold_sample_indices["pose"]
        last_local_index = hold_sample_indices["local"]
        last_pose_hold_at = started
        last_local_hold_at = started

        def hold_complete() -> bool:
            nonlocal last_pose_index, last_local_index
            nonlocal last_pose_hold_at, last_local_hold_at
            sampler.assert_healthy()
            _assert_flight_state(signals, require_offboard=True)
            _assert_live_positions(signals)
            current = signals.snapshot()
            now = time.monotonic()
            for sample_time, sample in current["pose_samples"][last_pose_index:]:
                if sample_time < started:
                    continue
                last_pose_hold_at = max(last_pose_hold_at, sample_time)
                if sample.header.frame_id != "map":
                    raise RuntimeError("Vicon sample left map frame during hover")
                vp = sample.pose.position
                if not all(math.isfinite(float(value)) for value in (vp.x, vp.y, vp.z)):
                    raise RuntimeError("Non-finite Vicon position during hover")
                if abs((vp.z - baseline["vicon"][2]) - 0.75) > 0.15:
                    raise RuntimeError("Vicon height left the 0.75 +/- 0.15 m hover envelope")
                if math.hypot(vp.x - baseline["vicon"][0], vp.y - baseline["vicon"][1]) > 0.15:
                    raise RuntimeError("Vicon horizontal hold exceeded 0.15 m")
            for sample_time, sample in current["local_samples"][last_local_index:]:
                if sample_time < started:
                    continue
                last_local_hold_at = max(last_local_hold_at, sample_time)
                if not (
                    sample.xy_valid and sample.z_valid
                    and sample.heading_good_for_control and not sample.dead_reckoning
                ):
                    raise RuntimeError("PX4 local position became invalid during hover")
                if abs((baseline["local"][2] - sample.z) - 0.75) > 0.15:
                    raise RuntimeError("PX4 height left the 0.75 +/- 0.15 m hover envelope")
                if math.hypot(sample.x - baseline["local"][0], sample.y - baseline["local"][1]) > 0.15:
                    raise RuntimeError("PX4 horizontal hold exceeded 0.15 m")
            last_pose_index = len(current["pose_samples"])
            last_local_index = len(current["local_samples"])
            if now - started >= 3.0:
                if now - started > 3.5:
                    raise RuntimeError("Atlas held beyond the planned three seconds")
                if last_pose_hold_at < started + 2.8 or last_local_hold_at < started + 2.8:
                    raise RuntimeError("Position samples did not cover the full three-second hover")
                return True
            return False

        context.wait_for_condition(
            hold_complete,
            timeout_seconds=3.6,
            description="three continuous seconds at the 0.75 m hover target",
        )
        land_ack_index = len(signals.snapshot()["acks"])
        context.request_land()
        context.event(
            "landing_requested", step_id="hover-three-seconds",
            message="Atlas requested PX4 Land after three seconds of live hover evidence.",
        )

    def land_and_verify_health() -> None:
        sampler.assert_healthy()

        def land_acknowledged() -> bool:
            sampler.assert_healthy()
            _assert_flight_state(signals)
            current_acks = signals.snapshot()["acks"][land_ack_index:]
            accepted = {
                VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
                VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS,
            }
            for ack in current_acks:
                if ack.command == VehicleCommand.VEHICLE_CMD_NAV_LAND:
                    if ack.result not in accepted:
                        raise RuntimeError("PX4 rejected the NAV_LAND request")
                    return True
            return False

        context.wait_for_condition(
            land_acknowledged,
            timeout_seconds=5.0,
            description="PX4 acknowledgement of Atlas NAV_LAND request",
        )

        def land_mode_active() -> bool:
            sampler.assert_healthy()
            current = signals.snapshot()
            control = _assert_flight_state(signals, require_armed=False)
            if not control.flag_armed and current["landed"] is not None and current["landed"].landed:
                return True
            if control.flag_control_offboard_enabled:
                return False
            if not control.flag_control_auto_enabled:
                raise RuntimeError("PX4 left Offboard without entering automatic Land")
            return True

        context.wait_for_condition(
            land_mode_active,
            timeout_seconds=5.0,
            description="PX4 automatic Land mode after the accepted request",
        )
        if stream is not None:
            stream.stop()

        def touchdown() -> bool:
            sampler.assert_healthy()
            current = signals.snapshot()
            touched = bool(
                current["landed"] is not None
                and time.monotonic() - current["landed_at"] < 3.0
                and current["landed"].landed
            )
            _assert_flight_state(signals, require_armed=not touched)
            return touched

        context.wait_for_condition(
            touchdown,
            timeout_seconds=15.0,
            description="PX4 VehicleLandDetected landed=true after Atlas NAV_LAND",
        )
        sampler.mark_touchdown()
        _assert_flight_state(signals, require_armed=False)
        sampler.wait_for_post_touchdown_evidence(context, timeout=14.0)
        sampler.assert_healthy()
        with sampler.lock:
            if sampler.flight_health_count < 1:
                raise RuntimeError("PX4 fence health probe did not run during flight")
            if sampler.flight_ros_count < 1:
                raise RuntimeError("AAA ROS position monitor did not poll during flight")
        sampler.stop()
        context.event(
            "touchdown_and_health_verified",
            step_id="land",
            message="PX4 touchdown, accepted Atlas NAV_LAND, post-touchdown fence health, and AAA position monitor verified.",
        )

    def confirm_disarm() -> None:
        def ros_disarm_observed_after_flight() -> bool:
            current = signals.snapshot()
            control = current["control"]
            return bool(
                control is not None
                and not control.flag_armed
                and current["control_at"] >= sampler.flight_started_at
                and time.monotonic() - current["control_at"] < 2.0
                and current["landed"] is not None
                and current["landed"].landed
                and time.monotonic() - current["landed_at"] < 3.0
            )

        context.wait_for_condition(
            ros_disarm_observed_after_flight,
            timeout_seconds=7.0,
            description="PX4 control-mode disarm after flight with fresh landed detection",
        )
        result = _disarmed_probe(timeout=8.0)
        context.event(
            "px4_disarmed_probe",
            step_id="confirm-disarm",
            message=json.dumps(result, allow_nan=False),
        )
    try:
        context.run_step("preflight", preflight)
        context.run_step("arm-offboard-takeoff", takeoff_and_start_stream)
        context.run_step("hover-three-seconds", hover_for_three_seconds)
        context.run_step("land", land_and_verify_health)
        context.run_step("confirm-disarm", confirm_disarm)
    except Exception:
        # The parent runner also requests landing, but issue it immediately
        # from this live ROS context if a scenario check fails in flight.
        try:
            context.request_land()
        except Exception as land_error:  # noqa: BLE001 - preserve the flight failure.
            context.event("landing_request_failed", message=str(land_error))
        raise
    finally:
        sampler.stop()
        if stream is not None:
            stream.stop()
