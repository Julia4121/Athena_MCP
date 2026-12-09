"""Shared live preflight evaluation for the Atlas runner and dashboard bridge."""

from __future__ import annotations

import math
import time
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

from .config import (
    BATTERY_MIN_PERCENT,
    BATTERY_STALE_SECONDS,
    TOUCHDOWN_SAMPLE_MAX_AGE_SECONDS,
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
    """Track fresh samples and a continuously valid hold at the takeoff pose."""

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
    battery: Any | None = None
    battery_at: float = 0.0
    manual: Any | None = None
    manual_at: float = 0.0
    _landed_interval: tuple[float, float] | None = None
    landed: Any | None = None
    landed_at: float = 0.0
    local: Any | None = None
    local_at: float = 0.0
    estimator: Any | None = None
    estimator_at: float = 0.0
    takeoff_valid_since: float | None = None
    takeoff_pose: tuple[float, float, float] = (0.0, 0.0, 0.0)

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

    def prearm_issue(self) -> str | None:
        # VehicleStatus can go quiet. A reported failure needs a subsequent
        # passing sample before Atlas can consider another arm request.
        if getattr(self.status, "pre_flight_checks_pass", None) is False:
            return "PX4 reports failed pre-arm checks. Check PX4 Messages in QGroundControl."
        return None

    def accept_control(self, message: Any, now: float | None = None) -> None:
        self.control, self.control_at = message, time.monotonic() if now is None else now
        if message.flag_armed:
            self.armed_seen_at = self.control_at

    def accept_failsafe(self, message: Any, now: float | None = None) -> None:
        self.failsafe, self.failsafe_at = message, time.monotonic() if now is None else now

    def accept_battery(self, message: Any, now: float | None = None) -> None:
        self.battery, self.battery_at = message, time.monotonic() if now is None else now

    def battery_percent(self, now: float | None = None) -> float | None:
        """Return a recent, connected PX4 percentage or fail closed."""

        now = time.monotonic() if now is None else now
        if self.battery is None or now - self.battery_at > BATTERY_STALE_SECONDS:
            return None
        remaining = self.battery.remaining
        if (
            self.battery.connected is not True
            or isinstance(remaining, bool)
            or not isinstance(remaining, (int, float))
            or not math.isfinite(remaining)
            or not 0 <= remaining <= 1
        ):
            return None
        return float(remaining) * 100

    def accept_landed(self, message: Any, now: float | None = None) -> None:
        now = time.monotonic() if now is None else now
        interval = self._landed_interval
        timestamp = getattr(message, "timestamp", 0)
        previous_timestamp = getattr(self.landed, "timestamp", 0)
        if not (message.landed and getattr(message, "at_rest", False)) or timestamp <= previous_timestamp:
            self._landed_interval = None
        elif interval is None or now - interval[1] > TOUCHDOWN_SAMPLE_MAX_AGE_SECONDS:
            self._landed_interval = (now, now)
        else:
            self._landed_interval = (interval[0], now)
        self.landed, self.landed_at = message, now

    def stable_touchdown(self, now: float, dwell_seconds: float) -> bool:
        interval = self._landed_interval
        return bool(
            interval is not None
            and now - interval[1] <= TOUCHDOWN_SAMPLE_MAX_AGE_SECONDS
            and interval[1] - interval[0] >= dwell_seconds
        )

    def accept_local(self, message: Any, now: float | None = None) -> None:
        self.local, self.local_at = message, time.monotonic() if now is None else now

    def accept_estimator(self, message: Any, now: float | None = None) -> None:
        self.estimator, self.estimator_at = (
            message,
            time.monotonic() if now is None else now,
        )

    def accept_manual(self, message: Any, now: float | None = None) -> None:
        self.manual, self.manual_at = message, time.monotonic() if now is None else now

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
                target_x, target_y, target_yaw = self.takeoff_pose
                if math.hypot(x - target_x, y - target_y) > ORIGIN_HORIZONTAL_TOLERANCE_M:
                    reasons.append(
                        f"Place the drone at Vicon x={target_x:.2f}, y={target_y:.2f} m "
                        f"(current x={x:.2f}, y={y:.2f} m)."
                    )
                yaw_error = (yaw_deg - target_yaw + 180.0) % 360.0 - 180.0
                if abs(yaw_error) > ORIGIN_YAW_TOLERANCE_DEG:
                    reasons.append(
                        f"Face the drone at Vicon yaw {target_yaw:.0f}° (current yaw {yaw_deg:.1f}°)."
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
        battery_percent = self.battery_percent(now)
        if battery_percent is None:
            reasons.append("PX4 battery percentage is missing, invalid, disconnected, or stale.")
        elif battery_percent < BATTERY_MIN_PERCENT:
            shown = math.floor(battery_percent * 10) / 10
            reasons.append(f"PX4 battery is below 15% ({shown:.1f}%).")
        if issue := self.prearm_issue():
            reasons.append(issue)
        # Fresh control mode and failsafe flags still matter when VehicleStatus pauses.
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
        if reasons:
            self.takeoff_valid_since = None
        else:
            if self.takeoff_valid_since is None:
                self.takeoff_valid_since = now
            if now - self.takeoff_valid_since < ORIGIN_STABLE_SECONDS:
                reasons.append("Hold the drone still at the takeoff pose while Vicon and PX4 stabilize.")
        return Readiness(not reasons, tuple(reasons), x, y, yaw_deg)
