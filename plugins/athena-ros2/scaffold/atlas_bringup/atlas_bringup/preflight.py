"""Shared live preflight evaluation for the Atlas runner and dashboard bridge."""

from __future__ import annotations

import math
import time
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any

from .config import (
    ORIGIN_HORIZONTAL_TOLERANCE_M,
    ORIGIN_STABLE_SECONDS,
    ORIGIN_YAW_TOLERANCE_DEG,
    PX4_FAILSAFE_STALE_SECONDS,
    PX4_STALE_SECONDS,
    VICON_STALE_SECONDS,
)


@dataclass(frozen=True)
class Readiness:
    ready: bool
    reasons: tuple[str, ...]
    x_m: float | None = None
    y_m: float | None = None
    yaw_deg: float | None = None


def unexpected_offboard_publisher(
    publishers: Mapping[str, Sequence[str]], *, max_publishers: int = 0
) -> str | None:
    """Reject setpoint sources before arming and competing sources during flight."""

    for topic, nodes in publishers.items():
        if len(nodes) > max_publishers:
            return (
                f"Unexpected Offboard publishers on {topic}: "
                f"found {len(nodes)}, allowed {max_publishers} ({', '.join(nodes)})."
            )
    return None


def flight_fault(flags: Any) -> str | None:
    """Report live PX4 failure flags that make this indoor flight unsafe."""

    if flags.manual_control_signal_lost:
        return "PX4 RC signal is lost."
    if flags.geofence_breached:
        return "PX4 geofence is breached."
    if flags.local_position_invalid:
        return "PX4 local position is invalid."
    if flags.fd_critical_failure or flags.fd_motor_failure:
        return "PX4 reports a critical or motor failure."
    if flags.battery_unhealthy or flags.battery_low_remaining_time:
        return "PX4 battery health is unsafe."
    return None


@dataclass
class PreflightMonitor:
    """Track fresh samples and a continuously valid origin hold."""

    pose: Any | None = None
    pose_at: float = 0.0
    pose_stamp_ns: int = 0
    pose_advances: int = 0
    pose_advanced_at: float = 0.0
    status: Any | None = None
    status_at: float = 0.0
    control: Any | None = None
    control_at: float = 0.0
    armed_seen_at: float = 0.0
    failsafe: Any | None = None
    failsafe_at: float = 0.0
    landed: Any | None = None
    landed_at: float = 0.0
    local: Any | None = None
    local_at: float = 0.0
    estimator: Any | None = None
    estimator_at: float = 0.0
    origin_valid_since: float | None = None
    _last_reasons: tuple[str, ...] = field(default_factory=tuple)

    def accept_pose(self, message: Any, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        stamp = message.header.stamp
        stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        if stamp_ns > self.pose_stamp_ns:
            self.pose_advances += 1
            self.pose_advanced_at = now
        self.pose_stamp_ns = max(self.pose_stamp_ns, stamp_ns)
        self.pose = message
        self.pose_at = now

    def accept_status(self, message: Any, now: float | None = None) -> None:
        self.status, self.status_at = message, time.monotonic() if now is None else now

    def accept_control(self, message: Any, now: float | None = None) -> None:
        self.control, self.control_at = message, time.monotonic() if now is None else now
        if message.flag_armed:
            self.armed_seen_at = self.control_at

    def accept_failsafe(self, message: Any, now: float | None = None) -> None:
        self.failsafe, self.failsafe_at = message, time.monotonic() if now is None else now

    def accept_landed(self, message: Any, now: float | None = None) -> None:
        self.landed, self.landed_at = message, time.monotonic() if now is None else now

    def accept_local(self, message: Any, now: float | None = None) -> None:
        self.local, self.local_at = message, time.monotonic() if now is None else now

    def accept_estimator(self, message: Any, now: float | None = None) -> None:
        self.estimator, self.estimator_at = (
            message,
            time.monotonic() if now is None else now,
        )

    def can_request_position(self, now: float | None = None) -> bool:
        """Allow one ground-only recovery from PX4's automatic Land mode."""

        now = time.monotonic() if now is None else now
        return bool(
            self.control is not None
            and now - self.control_at <= PX4_STALE_SECONDS
            and not self.control.flag_armed
            and self.control.flag_control_auto_enabled
            and self.status is not None
            and now - self.status_at <= PX4_FAILSAFE_STALE_SECONDS
            and self.status.arming_state == self.status.ARMING_STATE_DISARMED
            and self.status.nav_state == self.status.NAVIGATION_STATE_AUTO_LAND
            and not self.status.failsafe
            and self.landed is not None
            and now - self.landed_at <= PX4_STALE_SECONDS
            and self.landed.landed
            and self.failsafe is not None
            and now - self.failsafe_at <= PX4_FAILSAFE_STALE_SECONDS
            and flight_fault(self.failsafe) is None
            and self.local is not None
            and now - self.local_at <= PX4_STALE_SECONDS
            and self.local.xy_valid
            and self.local.z_valid
            and not self.local.dead_reckoning
            and all(
                math.isfinite(float(value))
                for value in (self.local.x, self.local.y, self.local.z)
            )
        )

    def evaluate(
        self,
        *,
        now: float | None = None,
        pose_publishers: int | None = None,
        ev_publishers: int | None = None,
        extra_reasons: Sequence[str] = (),
    ) -> Readiness:
        now = time.monotonic() if now is None else now
        reasons: list[str] = list(extra_reasons)
        x = y = yaw_deg = None
        if pose_publishers is not None and pose_publishers != 1:
            reasons.append(
                f"Expected one Vicon pose publisher; found {pose_publishers}."
            )
        if ev_publishers is not None and ev_publishers != 1:
            reasons.append(
                f"Expected one external-vision bridge publisher; found {ev_publishers}."
            )
        if (
            self.pose is None
            or now - self.pose_at > VICON_STALE_SECONDS
            or now - self.pose_advanced_at > VICON_STALE_SECONDS
            or self.pose_advances < 3
        ):
            reasons.append(
                "Vicon pose is missing or stale; check connection or occlusion."
            )
        else:
            pose = self.pose
            point, q = pose.pose.position, pose.pose.orientation
            values = (point.x, point.y, point.z, q.x, q.y, q.z, q.w)
            norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
            if (
                pose.header.frame_id != "map"
                or self.pose_stamp_ns <= 0
                or not all(math.isfinite(value) for value in values)
                or not 0.8 <= norm <= 1.2
            ):
                reasons.append(
                    "Vicon pose has an invalid frame, timestamp, position, or orientation."
                )
            else:
                x, y = float(point.x), float(point.y)
                yaw = math.atan2(
                    2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
                )
                yaw_deg = math.degrees(math.atan2(math.sin(yaw), math.cos(yaw)))
                if math.hypot(x, y) > ORIGIN_HORIZONTAL_TOLERANCE_M:
                    reasons.append(
                        f"Place the drone at Vicon origin (x={x:.2f}, y={y:.2f} m)."
                    )
                if abs(yaw_deg) > ORIGIN_YAW_TOLERANCE_DEG:
                    reasons.append(
                        f"Face the drone along Vicon +x (yaw={yaw_deg:.1f}°)."
                    )
        if self.control is None or now - self.control_at > PX4_STALE_SECONDS:
            reasons.append("PX4 control mode is missing or stale.")
        elif self.control.flag_armed:
            reasons.append("PX4 must be disarmed before confirmation.")
        elif self.control.flag_control_offboard_enabled:
            # Scenario setpoints start only after the runner arms the vehicle.
            reasons.append("Leave Offboard mode before arming; select the planned flight mode on the RC.")
        elif self.control.flag_control_auto_enabled:
            reasons.append("PX4 is in an automatic mode such as Land; Position mode is required before arming.")
        elif not self.control.flag_control_position_enabled:
            reasons.append("Select Position mode before arming.")
        if self.failsafe is None or now - self.failsafe_at > PX4_FAILSAFE_STALE_SECONDS:
            reasons.append("PX4 failsafe flags are missing or stale.")
        elif fault := flight_fault(self.failsafe):
            reasons.append(fault)
        # VehicleStatus may pause; fresh control mode, failsafe flags, and the
        # runner's MAVLink health probe remain required for confirmation.
        if self.status is not None and now - self.status_at <= PX4_STALE_SECONDS and (
            self.status.arming_state != self.status.ARMING_STATE_DISARMED
            or self.status.failsafe
        ):
            reasons.append(
                "PX4 must be disarmed and clear of failsafe before confirmation."
            )
        if (
            self.landed is None
            or now - self.landed_at > PX4_STALE_SECONDS
            or not self.landed.landed
        ):
            reasons.append("PX4 must report the vehicle landed.")
        if self.local is None or now - self.local_at > PX4_STALE_SECONDS:
            reasons.append("PX4 local position is missing or stale.")
        elif (
            not (
                self.local.xy_valid
                and self.local.z_valid
                and self.local.heading_good_for_control
            )
            or self.local.dead_reckoning
            or not all(
                math.isfinite(float(value))
                for value in (
                    self.local.x,
                    self.local.y,
                    self.local.z,
                    self.local.heading,
                )
            )
        ):
            reasons.append("PX4 fused local position or heading is invalid.")
        if self.estimator is None or now - self.estimator_at > PX4_STALE_SECONDS:
            reasons.append("PX4 estimator status is missing or stale.")
        elif (
            not (
                self.estimator.cs_ev_pos
                and self.estimator.cs_ev_yaw
                and self.estimator.cs_ev_hgt
            )
            or self.estimator.reject_hor_pos
            or self.estimator.reject_ver_pos
            or self.estimator.reject_yaw
        ):
            reasons.append("PX4 is not accepting Vicon position, height, and yaw.")
        instantaneous = tuple(reasons)
        if instantaneous:
            self.origin_valid_since = None
        elif self.origin_valid_since is None:
            self.origin_valid_since = now
        if (
            not reasons
            and now
            - (self.origin_valid_since if self.origin_valid_since is not None else now)
            < ORIGIN_STABLE_SECONDS
        ):
            reasons.append(
                "Hold the drone still at origin while Vicon and PX4 stabilize."
            )
        self._last_reasons = tuple(reasons)
        return Readiness(not reasons, tuple(reasons), x, y, yaw_deg)
