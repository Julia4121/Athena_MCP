"""PX4 building blocks for the flight session, with no session state.

Frames, the PX4 mode table, message builders, mode confirmation and the path
geometry used by ``FlightSession``. Everything here is a pure function or a
constant, so Gazebo tests, the AAA replay and AAA flights share one version.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise
from typing import Any, Literal

FlightMode = Literal["offboard", "position", "altitude", "stabilized"]

# VEHICLE_CMD_DO_SET_MODE param2 (PX4 main mode) for each session mode.
MODE_PARAMS: dict[str, float] = {
    "offboard": 6.0,
    "position": 3.0,
    "altitude": 2.0,
    "stabilized": 7.0,
}
MANUAL_MODES = frozenset({"position", "altitude", "stabilized"})

# PX4 defaults for Position/Altitude throttle shaping (Sticks.cpp and
# FlightTaskManualAltitude): vertical velocity is
# MPC_Z_VEL_MAX_UP/DN * expo(deadzone(stick, MPC_HOLD_DZ), MPC_Z_MAN_EXPO).
HOLD_DEADZONE = 0.1
VERTICAL_EXPO = 0.6
VERTICAL_SPEED_MAX_UP_MPS = 3.0
VERTICAL_SPEED_MAX_DOWN_MPS = 1.5


@dataclass(frozen=True)
class Pose:
    """Launch-relative north, east, up metres and optional NED yaw radians."""

    north_m: float
    east_m: float
    up_m: float
    yaw_rad: float | None = None

    def __post_init__(self) -> None:
        if not all(
            math.isfinite(value) for value in (self.north_m, self.east_m, self.up_m)
        ):
            raise ValueError("Pose coordinates must be finite")
        if self.yaw_rad is not None and not math.isfinite(self.yaw_rad):
            raise ValueError("Pose yaw must be finite")


def pose_from_forward_right(
    forward_m: float,
    right_m: float,
    up_m: float,
    launch_heading_rad: float,
    yaw_rad: float | None = None,
) -> Pose:
    """Convert launch-facing coordinates to PX4's local North/East/Up frame."""

    if not math.isfinite(launch_heading_rad):
        raise ValueError("Launch heading must be finite.")
    if not all(math.isfinite(value) for value in (forward_m, right_m, up_m)):
        raise ValueError("Forward, right, and up coordinates must be finite.")
    cosine, sine = math.cos(launch_heading_rad), math.sin(launch_heading_rad)
    return Pose(
        forward_m * cosine - right_m * sine,
        forward_m * sine + right_m * cosine,
        up_m,
        yaw_rad,
    )


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def body_velocity(north: float, east: float, heading: float) -> tuple[float, float]:
    """Convert local N/E motion into pilot forward/right axes."""

    return (
        north * math.cos(heading) + east * math.sin(heading),
        -north * math.sin(heading) + east * math.cos(heading),
    )


def finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def vertical_stick(up_velocity: float) -> float:
    """Position-mode throttle stick that requests up_velocity from PX4.

    PX4 ignores sticks inside the hold deadzone and applies expo, so a linear
    mapping requests far less climb than intended. This inverts that shaping.
    """

    if abs(up_velocity) < 1e-3:
        return 0.0
    maximum = VERTICAL_SPEED_MAX_UP_MPS if up_velocity > 0 else VERTICAL_SPEED_MAX_DOWN_MPS
    fraction = min(1.0, abs(up_velocity) / maximum)
    # Solve (1 - e) u + e u^3 = fraction; the left side is monotonic on [0, 1].
    e = VERTICAL_EXPO
    shaped = fraction
    for _ in range(8):
        error = (1.0 - e) * shaped + e * shaped**3 - fraction
        shaped = min(1.0, max(0.0, shaped - error / ((1.0 - e) + 3.0 * e * shaped**2)))
    return math.copysign(HOLD_DEADZONE + shaped * (1.0 - HOLD_DEADZONE), up_velocity)


def launch_altitude_above_home(
    global_alt_m: float, home_alt_m: float, vicon_ground_up_m: float
) -> float:
    """Cross-check the launch height and keep the conservative fence margin."""

    launch_alt_m = global_alt_m - home_alt_m
    # Home is the Vicon floor reference; the drone's position is above it
    # even while its landing gear is on the floor.
    if abs(launch_alt_m - vicon_ground_up_m) > 0.15:
        raise RuntimeError("PX4 ground altitude disagrees with Vicon ground height")
    return max(launch_alt_m, vicon_ground_up_m)


def manual_message(cls: Any, axes: tuple[float, float, float, float], timestamp: int) -> Any:
    """One ManualControlSetpoint from Atlas's MAVLINK_0 joystick source."""

    message = cls()
    message.timestamp = timestamp
    message.timestamp_sample = timestamp
    message.valid = True
    message.data_source = cls.SOURCE_MAVLINK_0
    message.roll, message.pitch, message.yaw, message.throttle = axes
    message.sticks_moving = any(abs(value) > 1e-4 for value in axes)
    message.flaps = math.nan
    for name in ("aux1", "aux2", "aux3", "aux4", "aux5", "aux6"):
        setattr(message, name, math.nan)
    return message


def position_setpoint(cls: Any, target: Sequence[float], timestamp: int) -> Any:
    """A position-only TrajectorySetpoint for (north, east, down, yaw)."""

    point = cls()
    point.timestamp = timestamp
    point.position = [float(value) for value in target[:3]]
    point.velocity = [math.nan] * 3
    point.acceleration = [math.nan] * 3
    point.jerk = [math.nan] * 3
    point.yaw = float(target[3])
    point.yawspeed = 0.0
    return point


def mode_confirmed(control: Any, mode: str) -> bool:
    """Whether PX4's VehicleControlMode flags show the session mode."""

    if control is None:
        return False
    if mode == "offboard":
        return bool(control.flag_control_offboard_enabled)
    if control.flag_control_auto_enabled or control.flag_control_offboard_enabled:
        return False
    if mode == "position":
        return bool(control.flag_control_position_enabled)
    if mode == "altitude":
        return bool(
            control.flag_control_altitude_enabled
            and not control.flag_control_position_enabled
        )
    if mode == "stabilized":
        return bool(
            control.flag_control_attitude_enabled
            and not control.flag_control_altitude_enabled
            and not control.flag_control_position_enabled
        )
    return False


def verify_offboard_handoff(
    last_setpoint: Any,
    *,
    position_report: Any,
    control_exit: Any,
    max_after_control_exit_us: int,
    max_after_position_report_us: int,
    max_report_gap_us: int = 500_000,
) -> dict[str, int]:
    """Check the last setpoint and first exit reports from the same Offboard leg.

    Use the top-level DDS timestamps, which share the ROS time base when
    synchronized. VehicleStatus.nav_state_timestamp stays in PX4 boot time.
    Collect setpoints through the post-handback observation window before
    selecting the last setpoint for this check.
    """
    if (
        position_report.nav_state != position_report.NAVIGATION_STATE_POSCTL
        or not control_exit.flag_armed
        or control_exit.flag_control_offboard_enabled
    ):
        raise RuntimeError("Expected a Position report and an armed Offboard exit")
    position_us = position_report.timestamp
    control_us = control_exit.timestamp
    setpoint_us = last_setpoint.timestamp
    if min(position_us, control_us, setpoint_us) <= 0:
        raise RuntimeError("Offboard handback evidence is missing a message timestamp")
    if abs(control_us - position_us) > max_report_gap_us:
        raise RuntimeError("PX4 control and Position reports do not describe the same handback")
    after_control_us = setpoint_us - control_us
    after_position_us = setpoint_us - position_us
    if after_control_us > max_after_control_exit_us or after_position_us > max_after_position_report_us:
        raise RuntimeError(
            "Trajectory commands continued after PX4 handed back control "
            f"({after_control_us} µs after control exit, {after_position_us} µs after Position report)"
        )
    return {
        "last_setpoint_after_control_exit_us": after_control_us,
        "last_setpoint_after_position_report_us": after_position_us,
    }


def valid_position(position: Any, *, simulation: bool) -> bool:
    """A local position fit for control.

    Gazebo models can report a usable heading while heading_good_for_control
    stays false, so simulation does not require that flag.
    """

    return bool(
        position.xy_valid
        and position.z_valid
        and (position.heading_good_for_control or simulation)
        and not position.dead_reckoning
        and all(
            finite(value)
            for value in (
                position.x, position.y, position.z, position.vx, position.vy,
                position.vz, position.z_deriv, position.heading,
            )
        )
    )


def within_target_tolerance(
    current: Any,
    target: Sequence[float],
    tolerance_m: float,
    height_tolerance_m: float | None,
) -> bool:
    if height_tolerance_m is None:
        return math.dist((current.x, current.y, current.z), tuple(target[:3])) <= tolerance_m
    return (
        math.hypot(current.x - target[0], current.y - target[1]) <= tolerance_m
        and abs(current.z - target[2]) <= height_tolerance_m
    )


def route_lengths(points: Sequence[tuple[float, float, float]]) -> list[float]:
    lengths = [0.0]
    for start, end in pairwise(points):
        length = math.dist(start, end)
        if length <= 1e-6:
            raise ValueError(
                "Consecutive path points must have different positions; use turn_to for an in-place turn."
            )
        lengths.append(lengths[-1] + length)
    return lengths


def estimate_path_budget(
    points: Sequence[Pose], *, mode: str, speed_mps: float
) -> dict[str, float]:
    """Give a geometric lower bound and a conservative path budget."""

    if mode not in MODE_PARAMS:
        raise ValueError(f"Unsupported PX4 mode {mode!r}.")
    if not math.isfinite(speed_mps) or speed_mps <= 0:
        raise ValueError("speed_mps must be positive and finite.")
    if len(points) < 2:
        raise ValueError("A path needs at least two poses.")
    length_m = route_lengths([(point.north_m, point.east_m, point.up_m) for point in points])[-1]
    # Manual-mode stick input often yields substantially less ground speed than
    # the requested path speed, especially around turns and altitude changes.
    efficiency = 0.8 if mode == "offboard" else 0.35
    return {
        "length_m": length_m,
        "minimum_seconds": length_m / speed_mps + 2.0,
        "recommended_seconds": length_m / (speed_mps * efficiency) + 10.0,
    }


def route_pose(
    points: Sequence[tuple[float, float, float]],
    yaws: Sequence[float],
    lengths: Sequence[float],
    progress_m: float,
) -> tuple[tuple[float, float, float], float]:
    progress_m = min(lengths[-1], max(0.0, progress_m))
    for index in range(len(points) - 1):
        if progress_m <= lengths[index + 1] or index == len(points) - 2:
            fraction = (progress_m - lengths[index]) / (lengths[index + 1] - lengths[index])
            position = tuple(
                a + fraction * (b - a) for a, b in zip(points[index], points[index + 1])
            )
            yaw = yaws[index] + fraction * wrap(yaws[index + 1] - yaws[index])
            return position, wrap(yaw)
    return points[-1], yaws[-1]


def project_progress(
    position: tuple[float, float, float],
    points: Sequence[tuple[float, float, float]],
    lengths: Sequence[float],
    minimum_m: float,
    maximum_m: float,
) -> tuple[float, float]:
    """Project only onto nearby ordered segments, avoiding jumps at crossings."""

    best_progress = minimum_m
    best_error = math.inf
    for index, (start, end) in enumerate(pairwise(points)):
        segment_start, segment_end = lengths[index], lengths[index + 1]
        if segment_end < minimum_m or segment_start > maximum_m:
            continue
        vector = tuple(b - a for a, b in zip(start, end))
        squared = sum(component * component for component in vector)
        fraction = sum((p - a) * component for p, a, component in zip(position, start, vector)) / squared
        lower = max(0.0, (minimum_m - segment_start) / (segment_end - segment_start))
        upper = min(1.0, (maximum_m - segment_start) / (segment_end - segment_start))
        fraction = max(lower, min(upper, fraction))
        projected = tuple(a + fraction * component for a, component in zip(start, vector))
        error = math.dist(position, projected)
        if error < best_error:
            best_error = error
            best_progress = segment_start + fraction * (segment_end - segment_start)
    return best_progress, best_error
