"""Supervised AAA heading-line flight with independent Vicon/PX4 evidence."""

from __future__ import annotations

import json
import math
import threading
import time
from collections import deque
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
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.qos import qos_profile_sensor_data

from atlas_bringup.config import px4_health_url
from atlas_bringup.preflight import flight_fault
from atlas_bringup.px4_topics import px4_topic_for_message


EXPECTED_HOME_CEILING_M = 2.0
ROUTE_MARGIN_M = 0.5
POSITION_TOLERANCE_M = 0.15
YAW_TOLERANCE_RAD = math.radians(10.0)
EARTH_RADIUS_M = 6_378_137.0


def _finite(*values: float) -> bool:
    return all(math.isfinite(float(value)) for value in values)


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _pose_yaw(pose: PoseStamped) -> float:
    q = pose.pose.orientation
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not 0.8 <= norm <= 1.2:
        raise RuntimeError("Vicon orientation quaternion is invalid")
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def _stamp_ns(pose: PoseStamped) -> int:
    return int(pose.header.stamp.sec) * 1_000_000_000 + int(
        pose.header.stamp.nanosec
    )


def _record_finite_point(value: Any, keys: tuple[str, ...], label: str) -> tuple[float, ...]:
    if not isinstance(value, dict):
        raise RuntimeError(f"Runner preflight omitted {label}")
    try:
        point = tuple(float(value[key]) for key in keys)
    except (KeyError, TypeError, ValueError) as exc:
        raise RuntimeError(f"Runner preflight has invalid {label}: {value!r}") from exc
    if not _finite(*point):
        raise RuntimeError(f"Runner preflight has non-finite {label}")
    return point


class LiveSignals:
    """Fresh ROS position/control samples; no separate ROS node is started."""

    def __init__(self, context: Any) -> None:
        self.lock = threading.Lock()
        self.pose: PoseStamped | None = None
        self.pose_at = 0.0
        self.pose_advanced_at = 0.0
        self.pose_stamp = 0
        self.pose_advances = 0
        self.pose_samples: deque[tuple[float, int, PoseStamped]] = deque(maxlen=12_000)
        self.local: VehicleLocalPosition | None = None
        self.local_at = 0.0
        self.local_advanced_at = 0.0
        self.local_stamp = 0
        self.local_advances = 0
        self.local_samples: deque[tuple[float, int, VehicleLocalPosition]] = deque(maxlen=12_000)
        self.control: VehicleControlMode | None = None
        self.control_at = 0.0
        self.failsafe: FailsafeFlags | None = None
        self.failsafe_at = 0.0
        self.status: VehicleStatus | None = None
        self.status_at = 0.0
        self.acks: deque[tuple[float, VehicleCommandAck]] = deque(maxlen=200)
        self.heartbeat_at = 0.0
        self.heartbeat_first_at = 0.0
        self.heartbeat_count = 0
        self.heartbeat_timestamp = 0
        self.setpoint_at = 0.0
        self.setpoint_first_at = 0.0
        self.setpoint_count = 0
        self.setpoint_timestamp = 0
        node = context.node
        self.subscriptions = [
            node.create_subscription(
                PoseStamped, "/vicon/tas/tas", self._pose, qos_profile_sensor_data
            ),
            node.create_subscription(
                VehicleLocalPosition,
                px4_topic_for_message(
                    "/fmu/out/vehicle_local_position", VehicleLocalPosition
                ),
                self._local,
                qos_profile_sensor_data,
            ),
            node.create_subscription(
                VehicleControlMode,
                px4_topic_for_message(
                    "/fmu/out/vehicle_control_mode", VehicleControlMode
                ),
                self._control,
                qos_profile_sensor_data,
            ),
            node.create_subscription(
                FailsafeFlags,
                px4_topic_for_message("/fmu/out/failsafe_flags", FailsafeFlags),
                self._failsafe,
                qos_profile_sensor_data,
            ),
            node.create_subscription(
                VehicleStatus,
                px4_topic_for_message("/fmu/out/vehicle_status", VehicleStatus),
                self._status,
                qos_profile_sensor_data,
            ),
            node.create_subscription(
                VehicleCommandAck,
                px4_topic_for_message(
                    "/fmu/out/vehicle_command_ack", VehicleCommandAck
                ),
                self._ack,
                qos_profile_sensor_data,
            ),
            node.create_subscription(
                OffboardControlMode,
                px4_topic_for_message(
                    "/fmu/in/offboard_control_mode", OffboardControlMode
                ),
                self._heartbeat,
                qos_profile_sensor_data,
            ),
            node.create_subscription(
                TrajectorySetpoint,
                px4_topic_for_message(
                    "/fmu/in/trajectory_setpoint", TrajectorySetpoint
                ),
                self._setpoint,
                qos_profile_sensor_data,
            ),
        ]

    def _pose(self, message: PoseStamped) -> None:
        now = time.monotonic()
        stamp = _stamp_ns(message)
        with self.lock:
            self.pose, self.pose_at = message, now
            if stamp > self.pose_stamp:
                self.pose_stamp = stamp
                self.pose_advanced_at = now
                self.pose_advances += 1
                self.pose_samples.append((now, stamp, message))

    def _local(self, message: VehicleLocalPosition) -> None:
        now = time.monotonic()
        stamp = int(message.timestamp)
        with self.lock:
            self.local, self.local_at = message, now
            if stamp > self.local_stamp:
                self.local_stamp = stamp
                self.local_advanced_at = now
                self.local_advances += 1
                self.local_samples.append((now, stamp, message))

    def _control(self, message: VehicleControlMode) -> None:
        with self.lock:
            self.control, self.control_at = message, time.monotonic()

    def _failsafe(self, message: FailsafeFlags) -> None:
        with self.lock:
            self.failsafe, self.failsafe_at = message, time.monotonic()

    def _status(self, message: VehicleStatus) -> None:
        with self.lock:
            self.status, self.status_at = message, time.monotonic()

    def _ack(self, message: VehicleCommandAck) -> None:
        with self.lock:
            self.acks.append((time.monotonic(), message))

    def _heartbeat(self, message: OffboardControlMode) -> None:
        now = time.monotonic()
        with self.lock:
            if int(message.timestamp) > self.heartbeat_timestamp:
                if not self.heartbeat_count:
                    self.heartbeat_first_at = now
                self.heartbeat_timestamp = int(message.timestamp)
                self.heartbeat_count += 1
                self.heartbeat_at = now

    def _setpoint(self, message: TrajectorySetpoint) -> None:
        now = time.monotonic()
        with self.lock:
            if int(message.timestamp) > self.setpoint_timestamp:
                if not self.setpoint_count:
                    self.setpoint_first_at = now
                self.setpoint_timestamp = int(message.timestamp)
                self.setpoint_count += 1
                self.setpoint_at = now

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            return {
                "pose": self.pose,
                "pose_at": self.pose_at,
                "pose_advanced_at": self.pose_advanced_at,
                "pose_advances": self.pose_advances,
                "pose_samples": list(self.pose_samples),
                "local": self.local,
                "local_at": self.local_at,
                "local_advanced_at": self.local_advanced_at,
                "local_advances": self.local_advances,
                "local_samples": list(self.local_samples),
                "control": self.control,
                "control_at": self.control_at,
                "failsafe": self.failsafe,
                "failsafe_at": self.failsafe_at,
                "status": self.status,
                "status_at": self.status_at,
                "acks": list(self.acks),
                "heartbeat_at": self.heartbeat_at,
                "heartbeat_first_at": self.heartbeat_first_at,
                "heartbeat_count": self.heartbeat_count,
                "setpoint_at": self.setpoint_at,
                "setpoint_first_at": self.setpoint_first_at,
                "setpoint_count": self.setpoint_count,
            }


class OffboardSetpointStream:
    """Publish position-mode heartbeats and local NED targets at 20 Hz."""

    def __init__(self, context: Any, local: VehicleLocalPosition) -> None:
        self.node = context.node
        self.lock = threading.Lock()
        self.target = tuple(
            float(value) for value in (local.x, local.y, local.z, local.heading)
        )
        if not _finite(*self.target):
            raise RuntimeError("PX4 local takeoff setpoint is not finite")
        self.active = True
        self.mode_publisher = self.node.create_publisher(
            OffboardControlMode,
            px4_topic_for_message(
                "/fmu/in/offboard_control_mode", OffboardControlMode
            ),
            10,
        )
        self.target_publisher = self.node.create_publisher(
            TrajectorySetpoint,
            px4_topic_for_message("/fmu/in/trajectory_setpoint", TrajectorySetpoint),
            10,
        )
        self.timer = self.node.create_timer(0.05, self.publish)

    def set_target(self, x: float, y: float, z: float, yaw: float) -> None:
        target = (float(x), float(y), float(z), float(yaw))
        if not _finite(*target):
            raise RuntimeError("Refusing a non-finite PX4 position setpoint")
        with self.lock:
            self.target = target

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


class Px4HealthMonitor:
    """Poll the fixed laptop dashboard proxy for in-flight fence/RC health."""

    def __init__(self, context: Any) -> None:
        self.context = context
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.latest: dict[str, Any] | None = None
        self.completed_at = 0.0
        self.started_at = 0.0
        self.failures: list[str] = []
        self.thread: threading.Thread | None = None

    def start(self, fence_profile: str) -> None:
        self.started_at = time.monotonic()
        self.thread = threading.Thread(target=self._loop, args=(px4_health_url(fence_profile),), daemon=True)
        self.thread.start()

    def _log(self, entry: dict[str, Any]) -> None:
        path = self.context.artifact_dir / "px4-health-probes.jsonl"
        with path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(entry, allow_nan=False) + "\n")
            stream.flush()

    def _loop(self, health_url: str) -> None:
        while not self.stop_event.is_set():
            started = time.monotonic()
            try:
                with urlopen(health_url, timeout=15.0) as response:
                    payload = json.load(response)
                if not isinstance(payload, dict) or payload.get("ok") is not True:
                    raise RuntimeError(f"PX4 health endpoint returned failure: {payload!r}")
                if payload.get("armed") is not True:
                    raise RuntimeError(
                        f"PX4 health endpoint did not confirm armed flight state: {payload!r}"
                    )
                completed = time.monotonic()
                with self.lock:
                    self.latest = payload
                    self.completed_at = completed
                self._log(
                    {
                        "started_monotonic": started,
                        "completed_monotonic": completed,
                        "result": payload,
                    }
                )
                self.context.node.get_logger().info(
                    "Live PX4 fence/RC health probe passed: "
                    + json.dumps(payload, allow_nan=False)
                )
            except Exception as exc:  # fail closed; runner owns safety response
                message = f"PX4 fence/RC health probe failed: {type(exc).__name__}: {exc}"
                with self.lock:
                    self.failures.append(message)
                self._log(
                    {
                        "started_monotonic": started,
                        "completed_monotonic": time.monotonic(),
                        "error": message,
                    }
                )
                try:
                    self.context.event("px4_health_probe_failed", message=message)
                    self.context.node.get_logger().error(message)
                except (OSError, RuntimeError):
                    pass
                return
            self.stop_event.wait(1.5)

    def assert_healthy(self, *, max_age: float = 20.0, allow_pending: bool = False) -> None:
        with self.lock:
            latest = self.latest
            completed_at = self.completed_at
            failures = list(self.failures)
        if failures:
            raise RuntimeError("; ".join(failures))
        if latest is None:
            # The runner checked fence and RC health immediately before arming.
            # Let the first in-flight probe run while takeoff begins; waiting for
            # its MAVLink round trip on the ground can trigger PX4 auto-disarm.
            if allow_pending and self.started_at and time.monotonic() - self.started_at < 8.0:
                return
            raise RuntimeError("No successful in-flight PX4 fence/RC health probe yet")
        age = time.monotonic() - completed_at
        if age < 0 or age > max_age:
            raise RuntimeError(f"PX4 fence/RC health probe is stale ({age:.1f}s old)")
        if latest.get("ok") is not True or latest.get("armed") is not True:
            raise RuntimeError(f"PX4 fence/RC health probe is not clear: {latest!r}")

    def wait_for_initial(self, context: Any, timeout: float = 16.0) -> None:
        context.wait_for_condition(
            lambda: self._received_or_failed(),
            timeout_seconds=timeout,
            description="live PX4 fence and RC health probe",
        )
        self.assert_healthy()

    def _received_or_failed(self) -> bool:
        with self.lock:
            if self.failures:
                raise RuntimeError("; ".join(self.failures))
            return self.latest is not None

    def stop(self) -> None:
        self.stop_event.set()
        if self.thread is not None and self.thread.is_alive():
            self.thread.join(timeout=1.0)


def _local_xy_valid(local: VehicleLocalPosition) -> bool:
    return bool(
        local.xy_valid
        and local.z_valid
        and local.heading_good_for_control
        and not local.dead_reckoning
        and _finite(local.x, local.y, local.z, local.heading)
    )


def _fresh_pair(signals: LiveSignals) -> tuple[PoseStamped, VehicleLocalPosition]:
    snap = signals.snapshot()
    now = time.monotonic()
    pose, local = snap["pose"], snap["local"]
    if (
        pose is None
        or now - snap["pose_advanced_at"] > 0.5
        or snap["pose_advances"] < 1
    ):
        raise RuntimeError("Vicon pose is missing, stale, or not advancing")
    if pose.header.frame_id != "map":
        raise RuntimeError(f"Vicon frame must be map, got {pose.header.frame_id!r}")
    p = pose.pose.position
    if not _finite(p.x, p.y, p.z) or _stamp_ns(pose) <= 0:
        raise RuntimeError("Vicon map pose has invalid position or timestamp")
    _pose_yaw(pose)
    if (
        local is None
        or now - snap["local_advanced_at"] > 3.0
        or snap["local_advances"] < 1
        or not _local_xy_valid(local)
    ):
        raise RuntimeError("PX4 local position/heading is stale or invalid")
    return pose, local


def _check_safety(
    signals: LiveSignals,
    health: Px4HealthMonitor,
    *,
    require_offboard: bool,
) -> tuple[PoseStamped, VehicleLocalPosition]:
    snap = signals.snapshot()
    now = time.monotonic()
    control = snap["control"]
    if control is None or now - snap["control_at"] > 2.0:
        raise RuntimeError("PX4 VehicleControlMode is missing or stale")
    if not control.flag_armed:
        raise RuntimeError("PX4 disarmed before the planned profile completed")
    failsafe = snap["failsafe"]
    if failsafe is None or now - snap["failsafe_at"] > 10.0:
        raise RuntimeError("PX4 failsafe flags are missing or stale")
    if fault := flight_fault(failsafe):
        raise RuntimeError(fault)
    if failsafe.local_position_accuracy_low:
        raise RuntimeError("PX4 reports low local-position accuracy")
    status = snap["status"]
    if status is not None and now - snap["status_at"] <= 3.0 and status.failsafe:
        raise RuntimeError("PX4 VehicleStatus supplement reports failsafe")
    if require_offboard and not control.flag_control_offboard_enabled:
        raise RuntimeError("PX4 left Offboard during the commanded profile")
    health.assert_healthy(allow_pending=True)
    return _fresh_pair(signals)


def _indices(signals: LiveSignals) -> tuple[int, int]:
    snap = signals.snapshot()
    return len(snap["pose_samples"]), len(snap["local_samples"])


def _projection(
    x: float, y: float, base_x: float, base_y: float, heading: float
) -> tuple[float, float]:
    dx, dy = x - base_x, y - base_y
    along = dx * math.cos(heading) + dy * math.sin(heading)
    cross = -dx * math.sin(heading) + dy * math.cos(heading)
    return along, cross


def _sample_error(
    *,
    source: str,
    message: Any,
    base: tuple[float, float, float],
    heading: float,
    target_along_m: float,
) -> dict[str, float]:
    if source == "vicon":
        x, y, z = (
            float(message.pose.position.x),
            float(message.pose.position.y),
            float(message.pose.position.z),
        )
        yaw = _pose_yaw(message)
        height = z - base[2]
    else:
        x, y, z = float(message.x), float(message.y), float(message.z)
        yaw = float(message.heading)
        height = base[2] - z
    along, cross = _projection(x, y, base[0], base[1], heading)
    return {
        "x_m": x,
        "y_m": y,
        "z_m": z,
        "along_track_m": along,
        "cross_track_m": cross,
        "along_track_error_m": along - target_along_m,
        "height_above_ground_m": height,
        "height_error_m": height - 1.0,
        "yaw_rad": yaw,
        "yaw_error_rad": _wrap_angle(yaw - heading),
    }


def _assert_endpoint(
    signals: LiveSignals,
    health: Px4HealthMonitor,
    bases: dict[str, tuple[float, float, float]],
    headings: dict[str, float],
    target_along_m: float,
) -> bool:
    pose, local = _check_safety(signals, health, require_offboard=True)
    vicon = _sample_error(
        source="vicon",
        message=pose,
        base=bases["vicon"],
        heading=headings["vicon"],
        target_along_m=target_along_m,
    )
    px4 = _sample_error(
        source="px4",
        message=local,
        base=bases["px4"],
        heading=headings["px4"],
        target_along_m=target_along_m,
    )
    return all(
        abs(error[key]) <= tolerance
        for error in (vicon, px4)
        for key, tolerance in (
            ("along_track_error_m", POSITION_TOLERANCE_M),
            ("cross_track_m", POSITION_TOLERANCE_M),
            ("height_error_m", POSITION_TOLERANCE_M),
            ("yaw_error_rad", YAW_TOLERANCE_RAD),
        )
    )


def _assert_motion_envelope(
    signals: LiveSignals,
    health: Px4HealthMonitor,
    bases: dict[str, tuple[float, float, float]],
    headings: dict[str, float],
    *,
    start_along_m: float,
    target_along_m: float,
    vertical: bool = False,
) -> None:
    pose, local = _check_safety(signals, health, require_offboard=True)
    values = (
        _sample_error(
            source="vicon",
            message=pose,
            base=bases["vicon"],
            heading=headings["vicon"],
            target_along_m=target_along_m,
        ),
        _sample_error(
            source="px4",
            message=local,
            base=bases["px4"],
            heading=headings["px4"],
            target_along_m=target_along_m,
        ),
    )
    for error in values:
        if abs(error["yaw_error_rad"]) > YAW_TOLERANCE_RAD:
            raise RuntimeError("Takeoff yaw changed by more than 10 degrees")
        if vertical:
            if (
                abs(error["along_track_m"]) > POSITION_TOLERANCE_M
                or abs(error["cross_track_m"]) > POSITION_TOLERANCE_M
                or error["height_above_ground_m"] < -0.15
                or error["height_above_ground_m"] > 1.20
            ):
                raise RuntimeError("Vertical takeoff left its position/height envelope")
        else:
            lower = min(start_along_m, target_along_m) - 0.30
            upper = max(start_along_m, target_along_m) + 0.30
            if (
                error["along_track_m"] < lower
                or error["along_track_m"] > upper
                or abs(error["cross_track_m"]) > 0.30
                or abs(error["height_error_m"]) > 0.30
            ):
                raise RuntimeError("Horizontal motion left the planned line/envelope")


def _assert_sample_motion_envelope(
    error: dict[str, float],
    *,
    start_along_m: float,
    target_along_m: float,
    vertical: bool,
) -> None:
    if abs(error["yaw_error_rad"]) > YAW_TOLERANCE_RAD:
        raise RuntimeError("Takeoff yaw changed by more than 10 degrees")
    if vertical:
        if (
            abs(error["along_track_m"]) > POSITION_TOLERANCE_M
            or abs(error["cross_track_m"]) > POSITION_TOLERANCE_M
            or error["height_above_ground_m"] < -0.15
            or error["height_above_ground_m"] > 1.20
        ):
            raise RuntimeError("Vertical takeoff left its position/height envelope")
        return
    lower = min(start_along_m, target_along_m) - 0.30
    upper = max(start_along_m, target_along_m) + 0.30
    if (
        error["along_track_m"] < lower
        or error["along_track_m"] > upper
        or abs(error["cross_track_m"]) > 0.30
        or abs(error["height_error_m"]) > 0.30
    ):
        raise RuntimeError("Horizontal motion left the planned line/envelope")


def _validate_new_motion_samples(
    signals: LiveSignals,
    cursors: list[int],
    bases: dict[str, tuple[float, float, float]],
    headings: dict[str, float],
    *,
    start_along_m: float,
    target_along_m: float,
    vertical: bool,
) -> None:
    snap = signals.snapshot()
    for _, _, sample in snap["pose_samples"][cursors[0] :]:
        if sample.header.frame_id != "map":
            raise RuntimeError("Vicon sample left map frame during trajectory")
        error = _sample_error(
            source="vicon",
            message=sample,
            base=bases["vicon"],
            heading=headings["vicon"],
            target_along_m=target_along_m,
        )
        _assert_sample_motion_envelope(
            error,
            start_along_m=start_along_m,
            target_along_m=target_along_m,
            vertical=vertical,
        )
    for _, _, sample in snap["local_samples"][cursors[1] :]:
        if not _local_xy_valid(sample):
            raise RuntimeError("PX4 local position became invalid during trajectory")
        error = _sample_error(
            source="px4",
            message=sample,
            base=bases["px4"],
            heading=headings["px4"],
            target_along_m=target_along_m,
        )
        _assert_sample_motion_envelope(
            error,
            start_along_m=start_along_m,
            target_along_m=target_along_m,
            vertical=vertical,
        )
    cursors[:] = [len(snap["pose_samples"]), len(snap["local_samples"])]


def _hold_for_two_seconds(
    context: Any,
    signals: LiveSignals,
    health: Px4HealthMonitor,
    bases: dict[str, tuple[float, float, float]],
    headings: dict[str, float],
    target_along_m: float,
    *,
    timeout: float = 3.0,
) -> None:
    pose_start, local_start = _indices(signals)
    started = time.monotonic()
    previous_pose = pose_start
    previous_local = local_start

    def hold_complete() -> bool:
        nonlocal previous_pose, previous_local
        _check_safety(signals, health, require_offboard=True)
        snap = signals.snapshot()
        for index, (sample_at, _, sample) in enumerate(snap["pose_samples"]):
            if index < previous_pose or sample_at < started:
                continue
            error = _sample_error(
                source="vicon",
                message=sample,
                base=bases["vicon"],
                heading=headings["vicon"],
                target_along_m=target_along_m,
            )
            if any(
                abs(error[key]) > tolerance
                for key, tolerance in (
                    ("along_track_error_m", POSITION_TOLERANCE_M),
                    ("cross_track_m", POSITION_TOLERANCE_M),
                    ("height_error_m", POSITION_TOLERANCE_M),
                    ("yaw_error_rad", YAW_TOLERANCE_RAD),
                )
            ):
                raise RuntimeError("Vicon left the commanded 2 s hover envelope")
        for index, (sample_at, _, sample) in enumerate(snap["local_samples"]):
            if index < previous_local or sample_at < started:
                continue
            if not _local_xy_valid(sample):
                raise RuntimeError("PX4 local position became invalid during hover")
            error = _sample_error(
                source="px4",
                message=sample,
                base=bases["px4"],
                heading=headings["px4"],
                target_along_m=target_along_m,
            )
            if any(
                abs(error[key]) > tolerance
                for key, tolerance in (
                    ("along_track_error_m", POSITION_TOLERANCE_M),
                    ("cross_track_m", POSITION_TOLERANCE_M),
                    ("height_error_m", POSITION_TOLERANCE_M),
                    ("yaw_error_rad", YAW_TOLERANCE_RAD),
                )
            ):
                raise RuntimeError("PX4 left the commanded 2 s hover envelope")
        previous_pose = len(snap["pose_samples"])
        previous_local = len(snap["local_samples"])
        pose_samples = [
            item for item in snap["pose_samples"][pose_start:] if item[0] >= started
        ]
        local_samples = [
            item for item in snap["local_samples"][local_start:] if item[0] >= started
        ]
        now = time.monotonic()
        if now - started < 2.0:
            return False
        if now - started > timeout:
            raise TimeoutError("Could not evidence two continuous seconds of hover samples")
        if not pose_samples or not local_samples:
            return False
        if (
            pose_samples[0][0] > started + 0.20
            or local_samples[0][0] > started + 0.35
            or pose_samples[-1][0] < started + 1.90
            or local_samples[-1][0] < started + 1.85
            or pose_samples[-1][0] - pose_samples[0][0] < 1.80
            or local_samples[-1][0] - local_samples[0][0] < 1.75
        ):
            return False
        if any(
            later[0] - earlier[0] > 0.50
            for earlier, later in zip(pose_samples, pose_samples[1:])
        ):
            raise RuntimeError("Vicon samples had a gap during the continuous hover")
        if any(
            later[0] - earlier[0] > 1.0
            for earlier, later in zip(local_samples, local_samples[1:])
        ):
            raise RuntimeError("PX4 local-position samples had a gap during hover")
        return True

    context.wait_for_condition(
        hold_complete,
        timeout_seconds=timeout,
        description="both position streams in tolerance for a continuous 2 s hold",
    )


def _move_target(
    context: Any,
    stream: OffboardSetpointStream,
    signals: LiveSignals,
    health: Px4HealthMonitor,
    bases: dict[str, tuple[float, float, float]],
    headings: dict[str, float],
    *,
    start_along_m: float,
    target_along_m: float,
    target_z: float,
    vertical: bool = False,
) -> None:
    snap = signals.snapshot()
    local = snap["local"]
    if local is None:
        raise RuntimeError("PX4 position is missing before trajectory")
    start = (float(local.x), float(local.y), float(local.z))
    target_x = bases["px4"][0] + target_along_m * math.cos(headings["px4"])
    target_y = bases["px4"][1] + target_along_m * math.sin(headings["px4"])
    target = (target_x, target_y, target_z)
    distance = math.sqrt(sum((b - a) ** 2 for a, b in zip(start, target)))
    duration = max(0.8, 1.5 * distance / 0.35)
    started = time.monotonic()
    cursors = list(_indices(signals))
    deadline = started + duration + 0.25
    while True:
        elapsed = time.monotonic() - started
        fraction = min(1.0, elapsed / duration)
        eased = fraction * fraction * (3.0 - 2.0 * fraction)
        current = tuple(a + (b - a) * eased for a, b in zip(start, target))
        stream.set_target(*current, headings["px4"])
        _validate_new_motion_samples(
            signals,
            cursors,
            bases,
            headings,
            start_along_m=start_along_m,
            target_along_m=target_along_m,
            vertical=vertical,
        )
        _assert_motion_envelope(
            signals,
            health,
            bases,
            headings,
            start_along_m=start_along_m,
            target_along_m=target_along_m,
            vertical=vertical,
        )
        if fraction >= 1.0:
            break
        if time.monotonic() >= deadline:
            raise TimeoutError("Rate-limited PX4 trajectory exceeded its time allowance")
        time.sleep(0.05)


def _wait_for_endpoint(
    context: Any,
    signals: LiveSignals,
    health: Px4HealthMonitor,
    bases: dict[str, tuple[float, float, float]],
    headings: dict[str, float],
    *,
    start_along_m: float,
    target_along_m: float,
    vertical: bool,
    timeout: float,
) -> None:
    cursors = list(_indices(signals))

    def reached() -> bool:
        _validate_new_motion_samples(
            signals,
            cursors,
            bases,
            headings,
            start_along_m=start_along_m,
            target_along_m=target_along_m,
            vertical=vertical,
        )
        _assert_motion_envelope(
            signals,
            health,
            bases,
            headings,
            start_along_m=start_along_m,
            target_along_m=target_along_m,
            vertical=vertical,
        )
        return _assert_endpoint(
            signals, health, bases, headings, target_along_m=target_along_m
        )

    context.wait_for_condition(
        reached,
        timeout_seconds=timeout,
        description=f"independent position streams at {target_along_m:+.1f} m endpoint",
    )


def _point_in_polygon(point: tuple[float, float], polygon: list[tuple[float, float]]) -> bool:
    x, y = point
    inside = False
    for index, (x1, y1) in enumerate(polygon):
        x2, y2 = polygon[(index + 1) % len(polygon)]
        if (y1 > y) != (y2 > y):
            crossing_x = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < crossing_x:
                inside = not inside
    return inside


def _edge_distance(point: tuple[float, float], polygon: list[tuple[float, float]]) -> float:
    px, py = point
    best = math.inf
    for index, (x1, y1) in enumerate(polygon):
        x2, y2 = polygon[(index + 1) % len(polygon)]
        dx, dy = x2 - x1, y2 - y1
        denominator = dx * dx + dy * dy
        fraction = 0.0 if denominator == 0 else max(
            0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / denominator)
        )
        best = min(best, math.hypot(px - (x1 + fraction * dx), py - (y1 + fraction * dy)))
    return best


def _fence_clearances(
    points: list[tuple[float, float]],
    inclusion: list[list[tuple[float, float]]],
    exclusion: list[list[tuple[float, float]]],
    *, frame: str,
) -> list[float]:
    clearances = []
    for point in points:
        containing = [polygon for polygon in inclusion if _point_in_polygon(point, polygon)]
        if not containing:
            raise RuntimeError(f"Planned {frame} route exits the saved fence at {point!r}")
        if any(_point_in_polygon(point, polygon) for polygon in exclusion):
            raise RuntimeError(f"Planned {frame} route intersects a saved exclusion zone at {point!r}")
        margin = max(_edge_distance(point, polygon) for polygon in containing)
        if margin < ROUTE_MARGIN_M:
            raise RuntimeError(f"Planned {frame} route has only {margin:.2f} m saved-fence margin")
        clearances.append(margin)
    return clearances


def _route_fence_check(
    *, plan: dict[str, Any], local: VehicleLocalPosition,
    home_vicon_xy: tuple[float, float],
    vicon_xy: tuple[float, float], vicon_yaw: float, distance_samples: list[float],
) -> tuple[dict[str, Any], list[dict[str, float]]]:
    home = plan.get("mission", {}).get("plannedHomePosition")
    if not isinstance(home, list) or len(home) < 2:
        raise RuntimeError("Saved PX4 fence plan omitted its Home latitude/longitude")
    home_lat, home_lon = float(home[0]), float(home[1])
    if not _finite(home_lat, home_lon):
        raise RuntimeError("Saved PX4 fence Home is non-finite")
    if not local.xy_global or not _finite(local.ref_lat, local.ref_lon, local.x, local.y):
        raise RuntimeError(
            "PX4 local position has no valid global reference for mapping the saved fence"
        )
    polygons = plan.get("geoFence", {}).get("polygons", [])
    inclusion: list[list[tuple[float, float]]] = []
    exclusion: list[list[tuple[float, float]]] = []
    scale_e = math.pi / 180.0 * EARTH_RADIUS_M * math.cos(math.radians(home_lat))
    scale_n = math.pi / 180.0 * EARTH_RADIUS_M
    for entry in polygons:
        raw = entry.get("polygon") if isinstance(entry, dict) else None
        if not isinstance(raw, list) or len(raw) < 3:
            raise RuntimeError("Saved PX4 fence contains an invalid polygon")
        converted = []
        for vertex in raw:
            if not isinstance(vertex, list) or len(vertex) < 2:
                raise RuntimeError("Saved PX4 fence vertex is malformed")
            lat, lon = float(vertex[0]), float(vertex[1])
            if not _finite(lat, lon):
                raise RuntimeError("Saved PX4 fence contains a non-finite vertex")
            converted.append(((lon - home_lon) * scale_e, (lat - home_lat) * scale_n))
        (inclusion if entry.get("inclusion") is True else exclusion).append(converted)
    if not inclusion:
        raise RuntimeError("Saved PX4 fence has no inclusion polygon")

    reference_lat = float(local.ref_lat)
    reference_lon = float(local.ref_lon)
    origin_north = (reference_lat - home_lat) * scale_n + float(local.x)
    origin_east = (reference_lon - home_lon) * scale_e + float(local.y)
    points: list[tuple[float, float]] = []
    for distance in distance_samples:
        north = origin_north + distance * math.cos(float(local.heading))
        east = origin_east + distance * math.sin(float(local.heading))
        points.append((east, north))
    clearances = _fence_clearances(points, inclusion, exclusion, frame="PX4")

    # The saved polygon is in metres relative to Home, while Vicon reports map coordinates.
    vicon_points = [
        (vicon_xy[0] + distance * math.cos(vicon_yaw), vicon_xy[1] + distance * math.sin(vicon_yaw))
        for distance in distance_samples
    ]
    home_x, home_y = home_vicon_xy
    vicon_clearances = _fence_clearances(
        [(x - home_x, y - home_y) for x, y in vicon_points], inclusion, exclusion, frame="Vicon",
    )
    return {
        "frame": "PX4 local NED projected through ref_lat/ref_lon onto saved QGC fence",
        "home_lat_lon": [home_lat, home_lon],
        "local_reference_lat_lon": [reference_lat, reference_lon],
        "route_points_east_north_m": [list(point) for point in points],
        "point_clearances_m": clearances,
        "minimum_saved_polygon_margin_m": min(clearances),
    }, [
        {"x_m": x, "y_m": y, "boundary_margin_m": margin}
        for (x, y), margin in zip(vicon_points, vicon_clearances)
    ]


def _write_segment_evidence(
    context: Any,
    signals: LiveSignals,
    step_id: str,
    indices: tuple[int, int],
    bases: dict[str, tuple[float, float, float]],
    headings: dict[str, float],
    target_along_m: float,
) -> None:
    snap = signals.snapshot()
    pose_samples = snap["pose_samples"][indices[0] :]
    local_samples = snap["local_samples"][indices[1] :]
    if not pose_samples or not local_samples:
        raise RuntimeError(f"No independent Vicon/PX4 samples captured for {step_id}")

    def encode(
        samples: list[tuple[float, int, Any]], source: str, base_key: str, heading_key: str
    ) -> list[dict[str, Any]]:
        entries = []
        for received, stamp, message in samples:
            error = _sample_error(
                source=source,
                message=message,
                base=bases[base_key],
                heading=headings[heading_key],
                target_along_m=target_along_m,
            )
            if source == "px4":
                error["xy_valid"] = bool(message.xy_valid)
                error["z_valid"] = bool(message.z_valid)
                error["heading_good_for_control"] = bool(
                    message.heading_good_for_control
                )
                error["dead_reckoning"] = bool(message.dead_reckoning)
            else:
                error["frame_id"] = message.header.frame_id
            entries.append(
                {
                    "received_monotonic": received,
                    "message_timestamp_ns": stamp,
                    **error,
                }
            )
        return entries

    payload = {
        "step_id": step_id,
        "topic_evidence": {
            "vicon": "/vicon/tas/tas geometry_msgs/msg/PoseStamped",
            "px4": "/fmu/out/vehicle_local_position px4_msgs/msg/VehicleLocalPosition",
        },
        "baseline_vicon_map_m": list(bases["vicon"]),
        "baseline_px4_local_ned_m": list(bases["px4"]),
        "takeoff_heading_vicon_rad": headings["vicon"],
        "takeoff_heading_px4_ned_rad": headings["px4"],
        "target_along_track_m": target_along_m,
        "vicon_samples": encode(pose_samples, "vicon", "vicon", "vicon"),
        "px4_local_position_samples": encode(
            local_samples, "px4", "px4", "px4"
        ),
    }
    directory = context.artifact_dir / "position_evidence"
    directory.mkdir(parents=True, exist_ok=True)
    (directory / f"{step_id}.json").write_text(
        json.dumps(payload, indent=2, allow_nan=False) + "\n", encoding="utf-8"
    )


def run(context: Any, scenario: dict[str, Any]) -> None:
    """Run every ordered plan step; landing remains owned by the fixed runner."""

    signals = LiveSignals(context)
    health = Px4HealthMonitor(context)
    stream: OffboardSetpointStream | None = None
    bases: dict[str, tuple[float, float, float]] = {}
    headings: dict[str, float] = {}
    fence_geometry: dict[str, Any] = {}

    def preflight_route() -> None:
        path = context.artifact_dir / "preflight.json"
        try:
            record = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise RuntimeError(f"Runner preflight record is unavailable: {exc}") from exc
        if not isinstance(record, dict) or record.get("ready") is not True:
            raise RuntimeError(f"Runner preflight record is not ready: {record!r}")
        if not isinstance(record.get("approval_id"), str) or not record["approval_id"]:
            raise RuntimeError("Runner preflight record has no dashboard approval ID")
        checked_at = record.get("checked_at_monotonic")
        age = (
            time.monotonic() - float(checked_at)
            if isinstance(checked_at, (int, float))
            else math.inf
        )
        if not 0.0 <= age <= 20.0:
            raise RuntimeError(f"Runner preflight record is stale or invalid (age={age:.1f}s)")
        px4_health = record.get("px4_health")
        if (
            not isinstance(px4_health, dict)
            or px4_health.get("ok") is not True
            or px4_health.get("armed") is not False
        ):
            raise RuntimeError(f"Runner pre-arm PX4 health evidence failed: {px4_health!r}")
        bases["vicon"] = _record_finite_point(
            record.get("vicon_ground_m"), ("x", "y", "z"), "Vicon ground baseline"
        )
        local_baseline = _record_finite_point(
            record.get("px4_local_ground_ned_m"),
            ("x", "y", "z", "heading_rad"),
            "PX4 local ground baseline",
        )
        bases["px4"] = local_baseline[:3]
        heading_deg = record.get("yaw_deg")
        if not isinstance(heading_deg, (int, float)) or not math.isfinite(float(heading_deg)):
            raise RuntimeError("Runner preflight omitted a finite Vicon takeoff yaw")
        headings["vicon"] = math.radians(float(heading_deg))
        headings["px4"] = local_baseline[3]

        def first_samples_ready() -> bool:
            snap = signals.snapshot()
            now = time.monotonic()
            control = snap["control"]
            if control is not None and now - snap["control_at"] <= 2.0 and not control.flag_armed:
                raise RuntimeError("PX4 disarmed during scenario telemetry startup")
            return bool(
                snap["pose"] is not None
                and now - snap["pose_advanced_at"] <= 0.5
                and snap["local"] is not None
                and now - snap["local_advanced_at"] <= 3.0
                and control is not None
                and now - snap["control_at"] <= 2.0
                and snap["failsafe"] is not None
                and now - snap["failsafe_at"] <= 10.0
            )

        context.wait_for_condition(
            first_samples_ready,
            timeout_seconds=4.0,
            description="fresh advancing Vicon and PX4 telemetry after subscriptions",
        )
        pose, local = _fresh_pair(signals)
        snap = signals.snapshot()
        if not snap["control"].flag_armed:
            raise RuntimeError("Runner did not complete its arm/SH authorization gate")
        if fault := flight_fault(snap["failsafe"]):
            raise RuntimeError(fault)
        if snap["failsafe"].local_position_accuracy_low:
            raise RuntimeError("PX4 reports low local-position accuracy")
        vicon_now = pose.pose.position
        if math.hypot(vicon_now.x - bases["vicon"][0], vicon_now.y - bases["vicon"][1]) > 0.15:
            raise RuntimeError("Vicon moved over 0.15 m from runner's measured ground baseline")
        if abs(vicon_now.z - bases["vicon"][2]) > 0.15:
            raise RuntimeError("Vicon altitude changed before planned takeoff")
        if abs(_wrap_angle(_pose_yaw(pose) - headings["vicon"])) > YAW_TOLERANCE_RAD:
            raise RuntimeError("Takeoff yaw differs from the runner's approved baseline")
        if math.hypot(local.x - bases["px4"][0], local.y - bases["px4"][1]) > 0.15:
            raise RuntimeError("PX4 local position moved over 0.15 m from ground baseline")
        if abs(local.z - bases["px4"][2]) > 0.15:
            raise RuntimeError("PX4 local altitude changed before planned takeoff")
        if abs(_wrap_angle(local.heading - headings["px4"])) > YAW_TOLERANCE_RAD:
            raise RuntimeError("PX4 takeoff heading differs from approved ground baseline")

        fence = record["fence"]
        home_x, home_y, _ = fence["takeoff_pose"]
        local_route, map_route = _route_fence_check(
            plan=fence["plan"],
            local=local,
            home_vicon_xy=(home_x, home_y),
            vicon_xy=(bases["vicon"][0], bases["vicon"][1]),
            vicon_yaw=headings["vicon"],
            distance_samples=[-2.0 + index * 0.05 for index in range(81)],
        )
        ceiling_margin = EXPECTED_HOME_CEILING_M - (1.0 + POSITION_TOLERANCE_M)
        if ceiling_margin < 0.25:
            raise RuntimeError("1.0 m target and tolerance violate Home-relative ceiling margin")
        fence_geometry.update(
            {
                "fence_profile": fence["profile"],
                "px4_saved_polygon_check": local_route,
                "vicon_map_route_points": map_route,
                "vicon_map_minimum_boundary_margin_m": min(
                    point["boundary_margin_m"] for point in map_route
                ),
                "home_relative_ceiling_m": EXPECTED_HOME_CEILING_M,
                "maximum_target_height_with_tolerance_m": 1.0 + POSITION_TOLERANCE_M,
                "ceiling_margin_m": ceiling_margin,
                "live_prearm_px4_health": px4_health,
                "dashboard_approval_id": record["approval_id"],
                "physical_corridor_clearance": "Operator/spotter visual verification is a required pre-arm dashboard gate; no ROS sensor can infer obstruction clearance.",
            }
        )
        (context.artifact_dir / "route_preflight.json").write_text(
            json.dumps(fence_geometry, indent=2, allow_nan=False) + "\n",
            encoding="utf-8",
        )
        context.event(
            "runner_preflight_and_route_verified",
            step_id="preflight-route",
            message=json.dumps(
                {
                    "approval_id": record["approval_id"],
                    "preflight_age_seconds": age,
                    "vicon_ground_m": list(bases["vicon"]),
                    "px4_local_ground_ned_m": list(bases["px4"]),
                    "vicon_heading_rad": headings["vicon"],
                    "px4_heading_rad": headings["px4"],
                    "minimum_saved_polygon_margin_m": local_route[
                        "minimum_saved_polygon_margin_m"
                    ],
                    "ceiling_margin_m": ceiling_margin,
                },
                allow_nan=False,
            ),
        )
        health.start(fence["profile"])

    def offboard_takeoff_hover() -> None:
        nonlocal stream
        pose, local = _check_safety(signals, health, require_offboard=False)
        evidence_indices = _indices(signals)
        stream = OffboardSetpointStream(context, local)
        primed_at = time.monotonic()

        def primed() -> bool:
            _check_safety(signals, health, require_offboard=False)
            snap = signals.snapshot()
            return bool(
                snap["heartbeat_count"] >= 10
                and snap["setpoint_count"] >= 10
                and snap["heartbeat_first_at"] >= primed_at
                and snap["setpoint_first_at"] >= primed_at
                and time.monotonic() - snap["heartbeat_first_at"] >= 1.0
                and time.monotonic() - snap["setpoint_first_at"] >= 1.0
                and time.monotonic() - snap["heartbeat_at"] < 0.25
                and time.monotonic() - snap["setpoint_at"] < 0.25
            )

        context.wait_for_condition(
            primed,
            timeout_seconds=5.0,
            description="one second of fresh Atlas Offboard heartbeat and ground-position setpoints",
        )
        ack_start = len(signals.snapshot()["acks"])
        context.flight_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0
        )
        context.event(
            "offboard_mode_requested",
            step_id="offboard-takeoff-hover",
            message="PX4 DO_SET_MODE(1,6) requested after one second of Atlas setpoint priming.",
        )

        accepted_results = {
            VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
            VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS,
        }

        def offboard_acknowledged() -> bool:
            snap = signals.snapshot()
            for _, ack in snap["acks"][ack_start:]:
                if ack.command != VehicleCommand.VEHICLE_CMD_DO_SET_MODE:
                    continue
                if ack.result not in accepted_results:
                    raise RuntimeError(
                        f"PX4 rejected DO_SET_MODE: result={ack.result}"
                    )
                control = snap["control"]
                if (
                    control is not None
                    and time.monotonic() - snap["control_at"] <= 2.0
                    and control.flag_control_offboard_enabled
                ):
                    _check_safety(signals, health, require_offboard=True)
                    return True
            _check_safety(signals, health, require_offboard=False)
            return False

        context.wait_for_condition(
            offboard_acknowledged,
            timeout_seconds=5.0,
            description="accepted PX4 Offboard mode command and live Offboard control flag",
        )
        takeoff_z = bases["px4"][2] - 1.0
        _move_target(
            context,
            stream,
            signals,
            health,
            bases,
            headings,
            start_along_m=0.0,
            target_along_m=0.0,
            target_z=takeoff_z,
            vertical=True,
        )
        _wait_for_endpoint(
            context,
            signals,
            health,
            bases,
            headings,
            start_along_m=0.0,
            target_along_m=0.0,
            vertical=True,
            timeout=7.0,
        )
        _hold_for_two_seconds(context, signals, health, bases, headings, 0.0)
        health.wait_for_initial(context, timeout=6.0)
        _write_segment_evidence(
            context,
            signals,
            "offboard-takeoff-hover",
            evidence_indices,
            bases,
            headings,
            0.0,
        )

    def horizontal_segment(step_id: str, target: float, start: float) -> None:
        if stream is None:
            raise RuntimeError("Offboard setpoint stream is not active")
        evidence_indices = _indices(signals)
        _move_target(
            context,
            stream,
            signals,
            health,
            bases,
            headings,
            start_along_m=start,
            target_along_m=target,
            target_z=bases["px4"][2] - 1.0,
        )
        _wait_for_endpoint(
            context,
            signals,
            health,
            bases,
            headings,
            start_along_m=start,
            target_along_m=target,
            vertical=False,
            timeout=5.0,
        )
        _hold_for_two_seconds(context, signals, health, bases, headings, target)
        _write_segment_evidence(
            context, signals, step_id, evidence_indices, bases, headings, target
        )
        context.event(
            "position_segment_evidence_saved",
            step_id=step_id,
            message=f"Saved separate Vicon/PX4 samples for target {target:+.1f} m.",
        )

    try:
        context.run_step("preflight-route", preflight_route)
        context.run_step("offboard-takeoff-hover", offboard_takeoff_hover)
        context.run_step(
            "forward-2m-hover",
            lambda: horizontal_segment("forward-2m-hover", 2.0, 0.0),
        )
        context.run_step(
            "backward-4m-hover",
            lambda: horizontal_segment("backward-4m-hover", -2.0, 2.0),
        )
        context.run_step(
            "return-2m-hover",
            lambda: horizontal_segment("return-2m-hover", 0.0, -2.0),
        )
        health.assert_healthy(max_age=20.0)
        if stream is None:
            raise RuntimeError("Offboard setpoint stream unexpectedly stopped")
        _check_safety(signals, health, require_offboard=True)
        context.event(
            "flight_profile_complete_runner_landing_pending",
            step_id="return-2m-hover",
            message="Final 2 s hold verified; no landing command issued by the scenario. Fixed runner owns NAV_LAND and landing/disarm confirmation.",
        )
    finally:
        health.stop()
        if stream is not None:
            stream.stop()
