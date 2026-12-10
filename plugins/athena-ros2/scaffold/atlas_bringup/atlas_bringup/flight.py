"""Small PX4 flight session shared by generated Atlas scenarios."""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, ClassVar, Literal

from .fence import FENCE_MARGIN_M, FenceArea

FlightMode = Literal["offboard", "position", "altitude", "stabilized"]

# A feature never writes PX4 control topics in a shared flight. Its launch
# remaps them to these gate topics; Atlas forwards validated Offboard traffic
# only while it has handed Offboard to the feature and drops vehicle commands.
FEATURE_GATE_TOPICS: Mapping[str, str] = {
    "/fmu/in/offboard_control_mode": "/atlas/feature/offboard_control_mode",
    "/fmu/in/trajectory_setpoint": "/atlas/feature/trajectory_setpoint",
    "/fmu/in/vehicle_command": "/atlas/feature/vehicle_command",
}
FEATURE_MIN_UP_M = 0.3
# Measured position may trail the commanded region by this much.
FEATURE_TRACKING_MARGIN_M = 0.3
FEATURE_MAX_SETPOINT_HORIZONTAL_SPEED_MPS = 1.0
FEATURE_MAX_SETPOINT_VERTICAL_SPEED_MPS = 0.5
# Measured limits sit below the runner's 2 m/s and 1 m/s landing guard.
FEATURE_MAX_HORIZONTAL_SPEED_MPS = 1.5
FEATURE_MAX_VERTICAL_SPEED_MPS = 0.8
FEATURE_BRAKING_SECONDS = 0.5
FEATURE_MAX_DURATION_SECONDS = 90.0
# PX4 needs a live OffboardControlMode stream before it accepts Offboard.
FEATURE_PRIMING_SECONDS = 1.5
FEATURE_PRIMING_MESSAGES = 18
# Keep the drone from hovering for a whole step budget behind a silent feature.
FEATURE_PRIMING_TIMEOUT_SECONDS = 6.0
# Atlas takes over before PX4's 1 s Offboard-loss failsafe would.
FEATURE_STREAM_TIMEOUT_SECONDS = 0.5
# A feature_flight step budget adds this to its duration for priming and return.
FEATURE_HANDOVER_SECONDS = 15.0


def feature_gate_remaps() -> list[str]:
    """ROS arguments that route a feature's PX4 control topics through Atlas."""

    arguments: list[str] = []
    for px4_topic, gate_topic in FEATURE_GATE_TOPICS.items():
        arguments += ["-r", f"{px4_topic}:={gate_topic}"]
    return arguments


@dataclass(frozen=True)
class FeatureRegion:
    """Launch-relative cylinder that bounds every feature setpoint."""

    radius_m: float
    min_up_m: float
    max_up_m: float
    center_north_m: float = 0.0
    center_east_m: float = 0.0

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> FeatureRegion:
        return cls(
            radius_m=float(value["radius_m"]),
            min_up_m=float(value["min_up_m"]),
            max_up_m=float(value["max_up_m"]),
            center_north_m=float(value.get("center_north_m", 0.0)),
            center_east_m=float(value.get("center_east_m", 0.0)),
        )

    def issues(self, *, max_horizontal_m: float | None, max_up_m: float) -> list[str]:
        """Check the region's own limits; None skips the launch circle where the saved fence applies."""

        values = (
            self.radius_m, self.min_up_m, self.max_up_m,
            self.center_north_m, self.center_east_m,
        )
        if not all(math.isfinite(value) for value in values):
            return ["Feature region values must be finite."]
        issues = []
        if self.radius_m <= 0:
            issues.append("Feature region radius must be positive.")
        if max_horizontal_m is not None and (
            math.hypot(self.center_north_m, self.center_east_m) + self.radius_m > max_horizontal_m
        ):
            issues.append(
                f"Feature region must stay within {max_horizontal_m:g} m of launch."
            )
        if not FEATURE_MIN_UP_M <= self.min_up_m < self.max_up_m <= max_up_m:
            issues.append(
                f"Feature region heights must satisfy {FEATURE_MIN_UP_M:g} m <= "
                f"min_up_m < max_up_m <= {max_up_m:g} m."
            )
        return issues

    def offset(self, north_m: float, east_m: float) -> float:
        return math.hypot(north_m - self.center_north_m, east_m - self.center_east_m)


def _finite(value: Any) -> bool:
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def feature_mode_violation(message: Any) -> str | None:
    """Reject Offboard control levels that bypass PX4's position controller."""

    bypass = [
        name for name in ("attitude", "body_rate", "thrust_and_torque", "direct_actuator")
        if getattr(message, name, False)
    ]
    if bypass:
        return "The feature requested Offboard " + ", ".join(bypass) + " control."
    if not (getattr(message, "position", False) or getattr(message, "velocity", False)):
        return "The feature's Offboard stream enables neither position nor velocity control."
    return None


def feature_setpoint_violation(
    message: Any,
    *,
    origin: tuple[float, float, float],
    region: FeatureRegion,
    max_up_m: float,
) -> str | None:
    """Check one feature TrajectorySetpoint against its approved region."""

    position = [float(value) for value in message.position]
    velocity = [float(value) for value in message.velocity]
    if not any(math.isfinite(value) for value in position + velocity):
        return "The feature sent a setpoint without a position or velocity."
    if all(math.isfinite(value) for value in position[:2]):
        offset = region.offset(position[0] - origin[0], position[1] - origin[1])
        if offset > region.radius_m + 1e-6:
            return (
                f"The feature commanded a position {offset:.2f} m from the region "
                f"centre; the approved radius is {region.radius_m:.2f} m."
            )
    elif any(math.isfinite(value) for value in position[:2]):
        return "The feature commanded only one horizontal position axis."
    if math.isfinite(position[2]):
        up_m = origin[2] - position[2]
        ceiling = min(region.max_up_m, max_up_m)
        if not region.min_up_m - 1e-6 <= up_m <= ceiling + 1e-6:
            return (
                f"The feature commanded {up_m:.2f} m above launch; the approved band is "
                f"{region.min_up_m:.2f}–{ceiling:.2f} m."
            )
    horizontal = [value for value in velocity[:2] if math.isfinite(value)]
    if horizontal and math.hypot(*horizontal) > FEATURE_MAX_SETPOINT_HORIZONTAL_SPEED_MPS + 1e-6:
        return (
            f"The feature commanded {math.hypot(*horizontal):.2f} m/s horizontally; the limit "
            f"is {FEATURE_MAX_SETPOINT_HORIZONTAL_SPEED_MPS:g} m/s."
        )
    if math.isfinite(velocity[2]) and abs(velocity[2]) > FEATURE_MAX_SETPOINT_VERTICAL_SPEED_MPS + 1e-6:
        return (
            f"The feature commanded {abs(velocity[2]):.2f} m/s vertically; the limit is "
            f"{FEATURE_MAX_SETPOINT_VERTICAL_SPEED_MPS:g} m/s."
        )
    return None


def feature_position_violation(
    position: Any,
    *,
    origin: tuple[float, float, float],
    region: FeatureRegion,
    max_horizontal_m: float,
    max_up_m: float,
    fence: FenceArea | None = None,
) -> str | None:
    """Check the measured vehicle state while a feature has Offboard.

    With a saved fence, the braking-projected position must stay inside it;
    otherwise it must stay within max_horizontal_m of launch.
    """

    north = position.x - origin[0]
    east = position.y - origin[1]
    up_m = origin[2] - position.z
    horizontal_speed = math.hypot(position.vx, position.vy)
    offset = region.offset(north, east)
    if offset > region.radius_m + FEATURE_TRACKING_MARGIN_M:
        return f"The drone is {offset:.2f} m from the feature region centre."
    if not (
        region.min_up_m - FEATURE_TRACKING_MARGIN_M
        <= up_m
        <= min(region.max_up_m, max_up_m) + FEATURE_TRACKING_MARGIN_M
    ):
        return f"The drone left the feature region height band at {up_m:.2f} m."
    if horizontal_speed > FEATURE_MAX_HORIZONTAL_SPEED_MPS:
        return f"The drone reached {horizontal_speed:.2f} m/s horizontally."
    if abs(position.vz) > FEATURE_MAX_VERTICAL_SPEED_MPS:
        return f"The drone reached {abs(position.vz):.2f} m/s vertically."
    projected_north = north + position.vx * FEATURE_BRAKING_SECONDS
    projected_east = east + position.vy * FEATURE_BRAKING_SECONDS
    projected_up = up_m - position.vz * FEATURE_BRAKING_SECONDS
    outside = (
        fence.clearance_m(projected_north, projected_east) < 0 if fence is not None
        else math.hypot(projected_north, projected_east) > max_horizontal_m
    )
    if (
        outside
        or projected_up > max_up_m
        or projected_up < FEATURE_MIN_UP_M / 2
    ):
        return "The drone is heading out of the Atlas flight envelope."
    return None


@dataclass
class _FeatureGate:
    """Forward one feature's Offboard traffic while Atlas allows it."""

    region: FeatureRegion
    open: bool = True
    offboard_requested: bool = False
    mode_times: deque[float] = field(default_factory=lambda: deque(maxlen=200))
    last_mode_at: float | None = None
    offboard_confirmed_at: float | None = None
    last_setpoint_at: float | None = None
    forwarded_modes: int = 0
    forwarded_setpoints: int = 0
    dropped_setpoints: int = 0
    dropped_commands: int = 0
    fault: str | None = None
    subscriptions: list[Any] = field(default_factory=list)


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


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def _body_velocity(north: float, east: float, heading: float) -> tuple[float, float]:
    """Convert local N/E motion into pilot forward/right axes."""

    return (
        north * math.cos(heading) + east * math.sin(heading),
        -north * math.sin(heading) + east * math.cos(heading),
    )


def _launch_altitude_above_home(
    global_alt_m: float, home_alt_m: float, vicon_ground_up_m: float
) -> float:
    """Cross-check the launch height and keep the conservative fence margin."""

    launch_alt_m = global_alt_m - home_alt_m
    # Home is the Vicon floor reference; the drone's position is above it
    # even while its landing gear is on the floor.
    if abs(launch_alt_m - vicon_ground_up_m) > 0.15:
        raise RuntimeError("PX4 ground altitude disagrees with Vicon ground height")
    return max(launch_alt_m, vicon_ground_up_m)


class FlightSession:
    """Own one joystick stream and, when selected, one Offboard stream.

    ScenarioContext spins the ROS node on a background executor. This class
    keeps its timer independent of blocking scenario measurements and actions.
    """

    RATE_HZ = 20
    MAX_STICK = 0.5
    POSITION_STICK_MIN = 0.14
    POSITION_ERROR_DEADBAND_M = 0.05
    POSITION_HEIGHT_DEADBAND_M = 0.08
    POSITION_HEIGHT_RECOVERY_M = 0.20
    POSITION_HEIGHT_PULSE_STICK = 0.24
    POSITION_HEIGHT_PULSE_SECONDS = 0.55
    POSITION_HEIGHT_RETRY_SECONDS = 1.8
    POSITION_STICK_SLEW_PER_S = 0.7
    MAX_POSITION_THROTTLE = 0.35
    MIN_STABILIZED_THROTTLE = -0.15
    MAX_STABILIZED_THROTTLE = 0.05
    STABILIZED_MIN_THRUST = 0.08
    STABILIZED_TRIM_LIMIT = 0.008
    STABILIZED_TRIM_GAIN = 0.04
    HOLD_SETTLED_HORIZONTAL_SPEED_MPS = 0.10
    HOLD_SETTLED_VERTICAL_SPEED_MPS = 0.15
    STABILIZED_ENTRY_MAX_VERTICAL_SPEED_MPS = 0.20
    STABILIZED_ENTRY_MAX_HEIGHT_DRIFT_M = 0.15
    LAND_RETRY_SECONDS = 0.2
    MAX_SPEED_MPS = 1.0
    MAX_UP_M = 1.8  # Leave 0.2 m below AAA's 2 m vertical fence.
    # Without a saved fence, targets stay inside a circle that fits the original
    # AAA fence. With one, every target is checked against the actual polygon.
    MAX_HORIZONTAL_M = 3.0
    ARM_TIMEOUT_SECONDS = 8.0
    # A manual stick pulse can keep drifting after neutral; reserve this much travel.
    STICK_BRAKING_SECONDS = 1.0
    _MODE_PARAMS: ClassVar[dict[str, float]] = {
        "offboard": 6.0,
        "position": 3.0,
        "altitude": 2.0,
        "stabilized": 7.0,
    }

    def __init__(
        self,
        node: Any,
        topic_for_message: Any,
        abort_path: Path | None = None,
        motion_ready_path: Path | None = None,
        *,
        simulation: bool = False,
    ) -> None:
        from px4_msgs.msg import (
            HomePosition,
            ManualControlSetpoint,
            OffboardControlMode,
            TrajectorySetpoint,
            VehicleCommand,
            VehicleCommandAck,
            VehicleControlMode,
            VehicleGlobalPosition,
            VehicleLandDetected,
            VehicleLocalPosition,
            VehicleStatus,
        )
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import (
            DurabilityPolicy,
            QoSProfile,
            ReliabilityPolicy,
            qos_profile_sensor_data,
        )

        self.node = node
        self.types = {
            "home": HomePosition,
            "manual": ManualControlSetpoint,
            "offboard": OffboardControlMode,
            "trajectory": TrajectorySetpoint,
            "command": VehicleCommand,
            "ack": VehicleCommandAck,
            "control": VehicleControlMode,
            "global": VehicleGlobalPosition,
            "landed": VehicleLandDetected,
            "local": VehicleLocalPosition,
            "status": VehicleStatus,
        }
        self._topic = topic_for_message
        self._abort_path = abort_path
        self._motion_ready_path = motion_ready_path
        self._simulation = simulation
        self._abort_seen = False
        self._samples: dict[str, tuple[Any, float]] = {}
        self._px4_stamp: tuple[int, float] | None = None
        self._acks: dict[int, tuple[Any, float]] = {}
        self._origin: tuple[float, float, float] | None = None
        self._verified_home_alt: float | None = None
        self._vicon_ground_up_m: float | None = None
        self._launch_alt_above_home_m: float | None = None
        self.fence: FenceArea | None = None
        self._mode: str | None = None
        self._target: tuple[float, float, float, float] | None = None
        self._override: tuple[float, float, float, float] | None = None
        self._override_until = 0.0
        self._stabilized_hover_thrust_mpc: float | None = None
        self._stabilized_thrust_trim = 0.0
        self._stabilized_trim_at = time.monotonic()
        self._stabilized_transition = False
        self._position_height_move = False
        self._position_height_pulse_axis = 0.0
        self._position_height_pulse_until = 0.0
        self._position_height_retry_at = 0.0
        self._position_axes = (0.0, 0.0, 0.0, 0.0)
        self._position_axes_at = time.monotonic()
        self._offboard_enabled = False
        self._offboard_started_at = 0.0
        self._manual_cycles = 0
        self._published_manual_stamps: deque[int] = deque(maxlen=40)
        self._joystick_feedback_failure: dict[str, Any] | None = None
        self._offboard_cycles = 0
        self._fault: str | None = None
        self._closed = False
        self._feature_gate: _FeatureGate | None = None
        self._gate_lock = threading.Lock()
        self._manual_publisher = node.create_publisher(
            ManualControlSetpoint,
            self._topic("/fmu/in/manual_control_input", ManualControlSetpoint),
            10,
        )
        self._command_publisher = node.create_publisher(
            VehicleCommand, self._topic("/fmu/in/vehicle_command", VehicleCommand), 10
        )
        self._offboard_publisher: Any | None = None
        self._trajectory_publisher: Any | None = None
        sources = (
            ("home", "/fmu/out/home_position", HomePosition),
            ("manual", "/fmu/out/manual_control_setpoint", ManualControlSetpoint),
            ("global", "/fmu/out/vehicle_global_position", VehicleGlobalPosition),
            ("landed", "/fmu/out/vehicle_land_detected", VehicleLandDetected),
            ("local", "/fmu/out/vehicle_local_position", VehicleLocalPosition),
            ("status", "/fmu/out/vehicle_status", VehicleStatus),
            ("control", "/fmu/out/vehicle_control_mode", VehicleControlMode),
            ("ack", "/fmu/out/vehicle_command_ack", VehicleCommandAck),
        )
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._subscriptions = [
            node.create_subscription(
                message_type,
                self._topic(topic, message_type),
                lambda message, key=key: self._accept(key, message),
                state_qos if key in {"control", "status"} else qos_profile_sensor_data,
            )
            for key, topic, message_type in sources
        ]
        self._timer = node.create_timer(
            1 / self.RATE_HZ,
            self._publish,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    def _accept(self, key: str, message: Any) -> None:
        now = time.monotonic()
        self._samples[key] = (message, now)
        if key == "ack":
            self._acks[int(message.command)] = message, now
        timestamp = int(getattr(message, "timestamp", 0))
        if timestamp > 0 and (
            self._px4_stamp is None or timestamp >= self._px4_stamp[0]
        ):
            self._px4_stamp = timestamp, now

    def _sample(self, key: str, max_age: float | None = None) -> Any | None:
        entry = self._samples.get(key)
        if entry is None or (
            max_age is not None and time.monotonic() - entry[1] > max_age
        ):
            return None
        return entry[0]

    def _now_us(self) -> int | None:
        stamp = self._px4_stamp
        if stamp is None or time.monotonic() - stamp[1] > 2.0:
            return None
        return stamp[0] + int((time.monotonic() - stamp[1]) * 1_000_000)

    def manual_ready(self) -> bool:
        entry = self._samples.get("manual")
        selected, age = (entry[0], time.monotonic() - entry[1]) if entry else (None, None)
        cycles = self._manual_cycles
        expected_source = self.types["manual"].SOURCE_MAVLINK_0
        # SITL rebases DDS timestamps against its advancing simulation clock.
        tolerance_us = 20_000 if self._simulation else 0
        offset_us = None
        if selected is not None:
            # The executor publishes concurrently, so match against a stable window.
            stamps = self._published_manual_stamps.copy()
            timestamp = int(selected.timestamp_sample)
            offset_us = (
                0 if timestamp in stamps
                else min((abs(timestamp - stamp) for stamp in stamps), default=None)
            )
        if cycles < 10:
            reason = "stream_not_primed"
        elif selected is None:
            reason = "feedback_missing"
        elif age is not None and age > 1.0:
            reason = "feedback_stale"
        elif not selected.valid:
            reason = "feedback_invalid"
        elif selected.data_source != expected_source:
            reason = "unexpected_input_source"
        elif offset_us is None or offset_us > tolerance_us:
            reason = "timestamp_mismatch"
        else:
            self._joystick_feedback_failure = None
            return True
        self._joystick_feedback_failure = {
            "reason": reason,
            "feedback_age_seconds": age,
            "input_source": selected.data_source if selected is not None else None,
            "expected_input_source": expected_source,
            "feedback_valid": selected.valid if selected is not None else None,
            "published_cycles": cycles,
            "nearest_timestamp_offset_us": offset_us,
            "timestamp_tolerance_us": tolerance_us,
        }
        return False

    def _joystick_error(
        self, error: RuntimeError | TimeoutError
    ) -> RuntimeError | TimeoutError:
        if self._joystick_feedback_failure is not None:
            error.diagnostic_snapshot = {
                "joystick_feedback": self._joystick_feedback_failure,
            }
        return error

    def wait_manual_ready(self, timeout_seconds: float = 15) -> None:
        deadline = self._deadline(timeout_seconds)
        while time.monotonic() < deadline:
            if self.manual_ready():
                return
            time.sleep(0.05)
        raise self._joystick_error(
            TimeoutError("PX4 did not select Atlas's neutral joystick stream")
        )

    def px4_time_us(self) -> int | None:
        """PX4's current time in microseconds, or None while its clock is stale."""

        return self._now_us()

    def arm_in_position(
        self, before_arming: Callable[[], None] | None = None
    ) -> tuple[Any, Any]:
        """Arm on the ground in Position, as the AAA pilot does; simulation only.

        At AAA the safety pilot arms and Atlas's runner confirms it. Athena's
        scenario replay has no pilot, so it arms through this session: Atlas's
        joystick stream, Position mode, PX4 pre-arm health, before_arming, a
        fresh landed state, the arm command, and a valid Home. Returns PX4's
        grounded local position and its Home.
        """

        if not self._simulation:
            raise RuntimeError(
                "Atlas arms PX4 only in simulation; at AAA the safety pilot arms"
            )
        self.wait_manual_ready()
        deadline = self._deadline(5)
        commands = self.types["command"]
        self._command(
            commands.VEHICLE_CMD_DO_SET_MODE,
            (1.0, self._MODE_PARAMS["position"]),
            deadline,
        )
        self._await(lambda: self._mode_confirmed("position"), 5, "PX4 Position mode")
        self._await(
            lambda: bool(getattr(self._sample("status", 3), "pre_flight_checks_pass", False)),
            8,
            "PX4 pre-arm health",
        )
        if before_arming is not None:
            before_arming()
        # Native takeoff needs fresh landed evidence, so arm only once PX4 reports it.
        self._await(
            lambda: getattr(self._sample("landed", 3), "landed", False) is True,
            5,
            "PX4 landed state",
        )
        ground = self._require_position()
        # The pre-arm waits above have their own timeouts; arming gets a fresh deadline.
        arm_deadline = self._deadline(self.ARM_TIMEOUT_SECONDS)
        self._command(commands.VEHICLE_CMD_COMPONENT_ARM_DISARM, (1.0,), arm_deadline)
        self._wait_armed(arm_deadline)
        self._await(self._valid_home, 5, "PX4 Home")
        return ground, self._sample("home")

    def _valid_home(self) -> bool:
        home = self._sample("home")
        return bool(
            home is not None
            and home.valid_alt
            and home.valid_hpos
            and math.isfinite(home.alt)
        )

    def _await(self, condition: Callable[[], bool], seconds: float, description: str) -> None:
        deadline = self._deadline(seconds)
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(0.05)
        raise TimeoutError(f"Timed out waiting for {description}")

    def _wait_manual_neutral(self, deadline: float) -> None:
        settled_at: float | None = None
        while time.monotonic() < deadline:
            selected = self._sample("manual", 1.0)
            if (
                self.manual_ready()
                and selected is not None
                and not selected.sticks_moving
            ):
                settled_at = settled_at or time.monotonic()
                if time.monotonic() - settled_at >= 0.2:
                    return
            else:
                settled_at = None
            time.sleep(0.05)
        raise TimeoutError("PX4 did not confirm neutral joystick input")

    def start(
        self,
        ground_ned: tuple[float, float, float],
        home_alt_amsl_m: float,
        *,
        vicon_ground_up_m: float,
        stabilized_hover_thrust_mpc: float | None = None,
        fence: FenceArea | None = None,
    ) -> None:
        """Begin flight actions only after the runner confirms SH-authorized arming.

        At AAA and in its simulated replay, `fence` is the saved fence around the launch point.
        """

        self._wait_armed(self._deadline(5))
        if not self.manual_ready():
            raise self._joystick_error(RuntimeError("Atlas joystick stream is not selected"))
        if not all(math.isfinite(value) for value in ground_ned):
            raise ValueError("Invalid pre-arm ground position")
        if not math.isfinite(home_alt_amsl_m):
            raise ValueError("Invalid verified Home altitude")
        if not math.isfinite(vicon_ground_up_m):
            raise ValueError("Invalid pre-arm Vicon ground height")
        if stabilized_hover_thrust_mpc is not None and (
            not math.isfinite(stabilized_hover_thrust_mpc)
            or not 0.2 <= stabilized_hover_thrust_mpc <= 0.6
        ):
            raise ValueError("Invalid verified Stabilized hover thrust")
        self._origin = ground_ned
        self._verified_home_alt = home_alt_amsl_m
        self._vicon_ground_up_m = vicon_ground_up_m
        self._stabilized_hover_thrust_mpc = stabilized_hover_thrust_mpc
        self.fence = fence
        position = self._require_position()
        self.launch_heading_rad = position.heading
        self._mode = "position"
        self._target = (position.x, position.y, position.z, position.heading)

    @property
    def mode(self) -> str | None:
        return self._mode

    def pose(self) -> Pose:
        current = self._require_active()
        assert self._origin is not None
        return Pose(
            current.x - self._origin[0], current.y - self._origin[1],
            self._origin[2] - current.z, current.heading,
        )

    def _manual_message(
        self, axes: tuple[float, float, float, float], timestamp: int
    ) -> Any:
        cls = self.types["manual"]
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

    def _position_stick(self, error_m: float) -> float:
        # PX4's MPC_HOLD_DZ is 0.1 in AAA. A smaller command is discarded, so
        # a target can otherwise remain outside goto's 3D settling tolerance.
        if abs(error_m) <= self.POSITION_ERROR_DEADBAND_M:
            return 0.0
        return math.copysign(
            min(self.MAX_STICK, max(self.POSITION_STICK_MIN, abs(error_m) / 3.0)),
            error_m,
        )

    def _position_height_stick(
        self, error_m: float, down_position_rate_mps: float
    ) -> float:
        # Deliberate height changes need a continuous command until PX4 reaches
        # the new target. The hold path below leaves PX4's height loop alone.
        if abs(error_m) <= self.POSITION_HEIGHT_DEADBAND_M:
            return 0.0
        correction = error_m + 0.6 * down_position_rate_mps
        if (
            correction * error_m <= 0
            or abs(correction) <= self.POSITION_HEIGHT_DEADBAND_M
        ):
            return 0.0
        return math.copysign(
            min(
                self.MAX_POSITION_THROTTLE,
                self.POSITION_STICK_MIN
                + abs(correction)
                - self.POSITION_HEIGHT_DEADBAND_M,
            ),
            correction,
        )

    def _position_hold_height_stick(self, error_m: float, target_up_m: float) -> float:
        # Position and Altitude modes capture a height hold at centered
        # throttle. Brief pulses recover drift without continually moving that
        # setpoint during horizontal travel. Limit the trigger near the floor
        # or operational ceiling so a correction has clearance.
        now = time.monotonic()
        trigger_m = min(
            self.POSITION_HEIGHT_RECOVERY_M,
            max(0.0, target_up_m) / 2,
            max(0.0, self._max_up_from_launch() - target_up_m) / 2,
        )
        if trigger_m <= 0:
            return 0.0
        if now < self._position_height_pulse_until:
            if (
                abs(error_m) <= trigger_m / 2
                or error_m * self._position_height_pulse_axis <= 0
            ):
                self._position_height_pulse_until = 0.0
                return 0.0
            return self._position_height_pulse_axis
        if now < self._position_height_retry_at or abs(error_m) < trigger_m:
            return 0.0
        self._position_height_pulse_axis = math.copysign(
            self.POSITION_HEIGHT_PULSE_STICK, error_m
        )
        self._position_height_pulse_until = now + self.POSITION_HEIGHT_PULSE_SECONDS
        self._position_height_retry_at = now + self.POSITION_HEIGHT_RETRY_SECONDS
        return self._position_height_pulse_axis

    def _control_axes(self) -> tuple[float, float, float, float]:
        now = time.monotonic()
        if self._override is not None and now < self._override_until:
            return self._override
        self._override = None
        mode = self._mode
        if getattr(self, "_stabilized_transition", False):
            if not self._mode_confirmed("stabilized"):
                # MPC_THR_CURVE=2 makes center the calibrated hover thrust.
                return (0.0, 0.0, 0.0, 0.0)
            mode = "stabilized"
        if (
            mode not in {"position", "altitude", "stabilized"}
            or self._target is None
        ):
            return (0.0, 0.0, 0.0, 0.0)
        if not self._mode_confirmed(mode):
            return (0.0, 0.0, 0.0, 0.0)
        if mode == "position":
            landed = self._sample("landed", 3.0)
            if landed is None or landed.landed:
                # Position correction while armed on the ground can set the
                # moving-sticks flag and cancel native PX4 takeoff.
                return (0.0, 0.0, 0.0, 0.0)
        position = self._sample("local", 1.0)
        if position is None or not self._valid_position(position):
            self._fault = "PX4 local position is stale or invalid"
            return (0.0, 0.0, 0.0, 0.0)
        north, east, down, yaw = self._target
        dn, de, dz = north - position.x, east - position.y, down - position.z
        yaw_axis = _clamp(1.2 * _wrap(yaw - position.heading), 0.35)
        if mode in {"position", "altitude"}:
            height_error = -dz
            throttle = (
                self._position_height_stick(height_error, position.z_deriv)
                if self._position_height_move
                else self._position_hold_height_stick(
                    height_error, self._origin[2] - down
                )
            )
        if mode == "position":
            forward, right = _body_velocity(
                _clamp(dn, 1.0), _clamp(de, 1.0), position.heading
            )
            return (
                self._position_stick(right),
                self._position_stick(forward),
                yaw_axis,
                throttle,
            )
        # Altitude and Stabilized need measured braking because neutral lateral
        # sticks do not hold X/Y. Altitude can leave height holding to PX4;
        # Stabilized needs continuous height input.
        north_acc = _clamp(2.0 * (_clamp(dn, 0.8) - position.vx), 1.0)
        east_acc = _clamp(2.0 * (_clamp(de, 0.8) - position.vy), 1.0)
        forward, right = _body_velocity(north_acc, east_acc, position.heading)
        stick_acc = 9.81 * math.tan(math.radians(35))
        if mode == "stabilized":
            # PX4 maps centered throttle to MPC_THR_HOVER. Integrate only a
            # small, near-level height error to track slow changes in the
            # required hover thrust without widening the stick safety limits.
            height_error = position.z - down
            hover = self._stabilized_hover_thrust_mpc
            lower_slope = hover - self.STABILIZED_MIN_THRUST
            upper_slope = 1.0 - hover
            elapsed = max(0.0, min(0.1, now - self._stabilized_trim_at))
            self._stabilized_trim_at = now
            correction_thrust = lower_slope * (height_error + 0.5 * position.vz)
            total_thrust = correction_thrust + self._stabilized_thrust_trim
            if (
                abs(height_error) <= 0.12
                and abs(position.vz) <= 0.15
                and self.MIN_STABILIZED_THROTTLE * lower_slope
                < total_thrust
                < self.MAX_STABILIZED_THROTTLE * upper_slope
            ):
                self._stabilized_thrust_trim = _clamp(
                    self._stabilized_thrust_trim
                    + self.STABILIZED_TRIM_GAIN * height_error * elapsed,
                    self.STABILIZED_TRIM_LIMIT,
                )
                total_thrust = correction_thrust + self._stabilized_thrust_trim
            throttle = max(
                self.MIN_STABILIZED_THROTTLE,
                min(
                    self.MAX_STABILIZED_THROTTLE,
                    total_thrust / (lower_slope if total_thrust <= 0 else upper_slope),
                ),
            )
        return (
            _clamp(right / stick_acc, self.MAX_STICK),
            _clamp(forward / stick_acc, self.MAX_STICK),
            yaw_axis,
            throttle,
        )

    def _slew_position_axes(
        self, desired: tuple[float, float, float, float]
    ) -> tuple[float, float, float, float]:
        now = time.monotonic()
        elapsed = max(0.0, min(0.1, now - self._position_axes_at))
        step = self.POSITION_STICK_SLEW_PER_S * elapsed
        self._position_axes = tuple(
            current + _clamp(target - current, step)
            for current, target in zip(self._position_axes, desired)
        )
        self._position_axes_at = now
        return self._position_axes

    def _publish(self) -> None:
        if self._closed:
            return
        if (
            not self._abort_seen
            and self._abort_path is not None
            and self._abort_path.exists()
        ):
            self._abort_seen = True
            self.park()
        timestamp = self._now_us()
        if timestamp is None:
            if self._origin is not None:
                self._fault = "PX4 timestamp became stale"
            return
        override_active = (
            self._override is not None and time.monotonic() < self._override_until
        )
        axes = self._control_axes()
        if (
            self._mode in {"position", "altitude"}
            and self._mode_confirmed(self._mode)
            and self._fault is None
            and not self._abort_seen
            and not override_active
        ):
            # The minimum stick needed to clear PX4's deadzone is a step.
            # Ramp that step so small corrections do not jerk the vehicle.
            axes = self._slew_position_axes(axes)
        else:
            self._position_axes = axes
            self._position_axes_at = time.monotonic()
        self._manual_publisher.publish(self._manual_message(axes, timestamp))
        self._published_manual_stamps.append(timestamp)
        self._manual_cycles += 1
        if not self._offboard_enabled or self._target is None:
            return
        mode = self.types["offboard"]()
        mode.timestamp = timestamp
        mode.position = True
        point = self.types["trajectory"]()
        point.timestamp = timestamp
        point.position = list(self._target[:3])
        point.velocity = [math.nan] * 3
        point.acceleration = [math.nan] * 3
        point.jerk = [math.nan] * 3
        point.yaw = self._target[3]
        point.yawspeed = 0.0
        self._offboard_publisher.publish(mode)
        self._trajectory_publisher.publish(point)
        self._offboard_cycles += 1

    @staticmethod
    def _deadline(seconds: float) -> float:
        if not math.isfinite(seconds) or seconds <= 0:
            raise ValueError("Timeout must be positive and finite")
        return time.monotonic() + seconds

    def _valid_position(self, position: Any) -> bool:
        return bool(
            position.xy_valid
            and position.z_valid
            and (position.heading_good_for_control or self._simulation)
            and not position.dead_reckoning
            and all(
                math.isfinite(float(value))
                for value in (
                    position.x,
                    position.y,
                    position.z,
                    position.vx,
                    position.vy,
                    position.vz,
                    position.z_deriv,
                    position.heading,
                )
            )
        )

    def _require_position(self) -> Any:
        position = self._sample("local", 1.0)
        if position is None or not self._valid_position(position):
            raise RuntimeError("PX4 local position or heading is stale or invalid")
        return position

    def _require_airborne(self) -> None:
        landed = self._sample("landed", 3)
        if landed is None or landed.landed:
            raise RuntimeError("Flight motion requires a confirmed airborne state")

    def _require_active(self, *, check_mode: bool = True) -> Any:
        if self._abort_seen:
            raise RuntimeError("Runner requested landing")
        if self._fault:
            raise RuntimeError(self._fault)
        if self._origin is None:
            raise RuntimeError("Flight session has not started")
        control = self._sample("control")
        status = self._sample("status", 15)
        if (
            control is None
            or not control.flag_armed
            or (status is not None and status.failsafe)
        ):
            raise RuntimeError(
                "PX4 is disarmed, in failsafe, or control mode is unavailable"
            )
        if not self.manual_ready():
            raise self._joystick_error(RuntimeError("Atlas joystick input is no longer selected"))
        if (
            check_mode
            and self._mode in self._MODE_PARAMS
            and not self._mode_confirmed(self._mode)
        ):
            raise RuntimeError(f"PX4 left {self._mode} mode")
        return self._require_position()

    def _wait_motion_ready(self, deadline: float) -> None:
        if self._motion_ready_path is None:
            return
        while time.monotonic() < deadline:
            self._require_active()
            if self._motion_ready_path.exists():
                return
            time.sleep(0.05)
        raise TimeoutError("PX4 in-flight RC and fence health was not confirmed")

    def _mode_confirmed(self, mode: str) -> bool:
        control = self._sample("control")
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

    def _wait_armed(self, deadline: float) -> None:
        while time.monotonic() < deadline:
            control = self._sample("control", 3)
            if control is not None and control.flag_armed:
                return
            time.sleep(0.05)
        raise TimeoutError("PX4 did not report armed status to the scenario child")

    def _command(
        self,
        command: int,
        parameters: Sequence[float],
        deadline: float,
        on_wait: Callable[[], None] | None = None,
    ) -> bool:
        sent_at = time.monotonic()
        ack_deadline = min(deadline, sent_at + 3)
        next_publish = sent_at
        while time.monotonic() < ack_deadline:
            if on_wait is not None:
                on_wait()
            now = time.monotonic()
            if now >= next_publish:
                timestamp = self._now_us()
                if timestamp is None:
                    raise TimeoutError("No fresh PX4 time for vehicle command")
                message = self.types["command"]()
                message.timestamp = timestamp
                message.command = command
                for number, value in enumerate(parameters, 1):
                    setattr(message, f"param{number}", float(value))
                message.target_system = message.target_component = 1
                message.source_system = message.source_component = 1
                message.from_external = True
                self._command_publisher.publish(message)
                next_publish = now + 0.75
            ack = self._acks.get(command)
            if ack is not None and ack[1] >= sent_at:
                if ack[0].result not in (
                    self.types["ack"].VEHICLE_CMD_RESULT_ACCEPTED,
                    self.types["ack"].VEHICLE_CMD_RESULT_IN_PROGRESS,
                ):
                    raise RuntimeError(
                        f"PX4 rejected command {command}: result {ack[0].result}"
                    )
                return True
            time.sleep(0.05)
        return False

    def _wait_mode(
        self,
        mode: str,
        deadline: float,
        requested_at: float,
        on_wait: Callable[[], None] | None = None,
    ) -> None:
        while time.monotonic() < deadline:
            if on_wait is not None:
                on_wait()
            sample = self._samples.get("control")
            if (
                sample is not None
                and sample[1] >= requested_at
                and self._mode_confirmed(mode)
            ):
                return
            if self._fault:
                raise RuntimeError(self._fault)
            time.sleep(0.05)
        raise TimeoutError(f"PX4 did not confirm {mode} mode")

    def _absolute(self, pose: Pose) -> tuple[float, float, float, float]:
        if self._origin is None:
            raise RuntimeError("Flight session has not started")
        max_up_m = self._max_up_from_launch()
        if pose.up_m < 0 or pose.up_m > max_up_m:
            raise ValueError(f"Target height must be within 0–{max_up_m:.2f} m")
        if self.fence is not None:
            if issue := self.fence.target_issue(pose.north_m, pose.east_m):
                raise ValueError(issue)
        elif math.hypot(pose.north_m, pose.east_m) > self.MAX_HORIZONTAL_M:
            raise ValueError(
                f"Target must be within {self.MAX_HORIZONTAL_M} m of launch"
            )
        yaw = self._require_position().heading if pose.yaw_rad is None else pose.yaw_rad
        return (
            self._origin[0] + pose.north_m,
            self._origin[1] + pose.east_m,
            self._origin[2] - pose.up_m,
            yaw,
        )

    def _max_up_from_launch(self) -> float:
        # The AAA Home altitude can be below the drone's physical launch point.
        # Keep the same 0.2 m margin below the Home-relative 2 m fence.
        return self.MAX_UP_M - max(0.0, self._launch_alt_above_home_m or 0.0)

    def _native_takeoff_started(self) -> bool:
        """Confirm PX4 accepted takeoff when its command ACK is missing."""

        status = self._sample("status", 3)
        control = self._sample("control", 3)
        landed = self._sample("landed", 3)
        return bool(
            status is not None
            and status.arming_state == status.ARMING_STATE_ARMED
            and status.nav_state
            in {
                status.NAVIGATION_STATE_AUTO_TAKEOFF,
                status.NAVIGATION_STATE_AUTO_LOITER,
            }
            and control is not None
            and control.flag_armed
            and control.flag_control_auto_enabled
            and landed is not None
            and not landed.landed
        )

    @staticmethod
    def _within_target_tolerance(
        current: Any,
        target: tuple[float, float, float, float],
        tolerance_m: float,
        height_tolerance_m: float | None,
    ) -> bool:
        if height_tolerance_m is None:
            return (
                math.dist((current.x, current.y, current.z), target[:3]) <= tolerance_m
            )
        return (
            math.hypot(current.x - target[0], current.y - target[1]) <= tolerance_m
            and abs(current.z - target[2]) <= height_tolerance_m
        )

    def _settled_stabilized_entry(self, deadline: float) -> Any:
        stable_at: float | None = None
        while time.monotonic() < deadline:
            position = self._require_active(check_mode=False)
            up_m = self._origin[2] - position.z
            if not 0.5 <= up_m <= self._max_up_from_launch() - 0.4:
                raise RuntimeError("Stabilized entry needs ground and fence clearance")
            if abs(position.vz) <= 0.15 and math.hypot(position.vx, position.vy) <= 0.2:
                stable_at = stable_at or time.monotonic()
                if time.monotonic() - stable_at >= 0.8:
                    return position
            else:
                stable_at = None
            time.sleep(0.05)
        raise TimeoutError("PX4 did not settle before Stabilized entry")

    def _guard_stabilized_entry(self, entry_z: float) -> None:
        position = self._require_active(check_mode=False)
        height_drift = abs(position.z - entry_z)
        if (
            height_drift > self.STABILIZED_ENTRY_MAX_HEIGHT_DRIFT_M
            or position.vz < -self.STABILIZED_ENTRY_MAX_VERTICAL_SPEED_MPS
            or position.vz > self.STABILIZED_ENTRY_MAX_VERTICAL_SPEED_MPS
        ):
            raise RuntimeError(
                "Stabilized entry exceeded safe height or vertical speed "
                f"(drift={height_drift:.3f} m, vz={position.vz:.3f} m/s)"
            )

    def _watch_stabilized_entry(
        self, guard: Callable[[], None], deadline: float
    ) -> None:
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            if time.monotonic() >= deadline:
                raise TimeoutError("Stabilized entry check exceeded deadline")
            guard()
            time.sleep(0.05)

    def set_mode(
        self, mode: FlightMode, *, timeout_seconds: float = 12
    ) -> dict[str, Any]:
        if mode not in self._MODE_PARAMS:
            raise ValueError(f"Unsupported PX4 mode {mode!r}")
        entering_stabilized = mode == "stabilized" and not (
            self._mode == "stabilized" and self._mode_confirmed("stabilized")
        )
        if mode == "stabilized" and getattr(self, "_stabilized_hover_thrust_mpc", None) is None:
            raise RuntimeError("Stabilized mode requires verified PX4 hover calibration")
        deadline = self._deadline(timeout_seconds)
        position = self._require_active(check_mode=False)
        self._require_airborne()
        # PX4's native takeoff may still be settling when it confirms the
        # requested height. Hand Position mode the measured height so the
        # manual controller does not add a second climb at the mode change.
        self._target = (position.x, position.y, position.z, position.heading)
        self._override = None
        self._position_height_move = False
        self._position_height_pulse_until = 0.0
        self._position_height_retry_at = 0.0
        if entering_stabilized:
            self._stabilized_thrust_trim = 0.0
            self._stabilized_trim_at = time.monotonic()
            try:
                control = self._sample("control")
                if control is not None and control.flag_control_auto_enabled:
                    # The AAA Auto Loiter -> Stabilized requests caused an
                    # upward climb before PX4 confirmed the new mode.
                    raise RuntimeError(
                        "Direct automatic-to-Stabilized transition is blocked "
                        "pending safety review"
                    )
                position = self._settled_stabilized_entry(deadline)
                self._target = (position.x, position.y, position.z, position.heading)
                entry_z = float(position.z)
                self._stabilized_transition = True
                guard = lambda: self._guard_stabilized_entry(entry_z)
                requested_at = time.monotonic()
                self._command(
                    self.types["command"].VEHICLE_CMD_DO_SET_MODE,
                    (1.0, self._MODE_PARAMS[mode]),
                    deadline,
                    on_wait=guard,
                )
                self._wait_mode(mode, deadline, requested_at, on_wait=guard)
                self._mode = mode
                self._offboard_enabled = False
                self._stabilized_transition = False
                # Keep supervising the first seconds of closed-loop stick flight.
                self._watch_stabilized_entry(guard, deadline)
            except (RuntimeError, TimeoutError) as exc:
                self._stabilized_transition = False
                self.park()
                self._fault = str(exc)
                try:
                    self._command(
                        self.types["command"].VEHICLE_CMD_NAV_LAND,
                        (),
                        time.monotonic() + self.LAND_RETRY_SECONDS,
                    )
                except (RuntimeError, TimeoutError) as land_exc:
                    raise RuntimeError(
                        f"{exc}; immediate Land request failed: {land_exc}"
                    ) from exc
                raise
            return {"mode": mode, "hover_thrust_mpc": self._stabilized_hover_thrust_mpc}
        if mode == "offboard":
            self._ensure_offboard_publishers()
            self._offboard_enabled = True
            primed_at = time.monotonic()
            start_cycles = self._offboard_cycles
            while (
                time.monotonic() - primed_at < 1.1
                or self._offboard_cycles - start_cycles < 20
            ):
                if time.monotonic() >= deadline:
                    raise TimeoutError("Offboard stream did not prime before deadline")
                self._require_active(check_mode=False)
                time.sleep(0.05)
        if self._mode != mode or not self._mode_confirmed(mode):
            requested_at = time.monotonic()
            self._command(
                self.types["command"].VEHICLE_CMD_DO_SET_MODE,
                (1.0, self._MODE_PARAMS[mode]),
                deadline,
            )
            self._wait_mode(mode, deadline, requested_at)
        self._mode = mode
        if mode != "offboard":
            self._offboard_enabled = False
        return {"mode": mode}

    def _ensure_offboard_publishers(self) -> None:
        if self._offboard_publisher is not None:
            return
        self._offboard_publisher = self.node.create_publisher(
            self.types["offboard"],
            self._topic("/fmu/in/offboard_control_mode", self.types["offboard"]),
            10,
        )
        self._trajectory_publisher = self.node.create_publisher(
            self.types["trajectory"],
            self._topic("/fmu/in/trajectory_setpoint", self.types["trajectory"]),
            10,
        )

    def feature_flight(
        self,
        duration_seconds: float,
        region: FeatureRegion,
        *,
        return_mode: FlightMode = "position",
        timeout_seconds: float,
    ) -> dict[str, Any]:
        """Let the approved feature fly in Offboard inside its region, then take control back.

        Atlas stays the only PX4 publisher. It forwards the feature's
        OffboardControlMode stream and, while PX4 is in Offboard, each
        TrajectorySetpoint that stays inside the region and speed limits.
        Any violation, a stalled stream, or a mode change ends the handover:
        Atlas holds the current position with its own Offboard stream and the
        scenario fails so the runner can land.
        """

        if (
            not math.isfinite(duration_seconds)
            or not 0 < duration_seconds <= FEATURE_MAX_DURATION_SECONDS
        ):
            raise ValueError(
                f"Feature flight must last (0, {FEATURE_MAX_DURATION_SECONDS:g}] seconds"
            )
        if return_mode not in {"position", "altitude"}:
            raise ValueError("Feature flight must return to Position or Altitude mode")
        issues = region.issues(
            max_horizontal_m=None if self.fence is not None else self.MAX_HORIZONTAL_M,
            max_up_m=self._max_up_from_launch(),
        )
        # The farthest tolerated position, radius plus tracking margin, stays the fence margin inside.
        if self.fence is not None and (issue := self.fence.target_issue(
            region.center_north_m, region.center_east_m,
            region.radius_m + FEATURE_TRACKING_MARGIN_M + FENCE_MARGIN_M,
        )):
            issues.append(f"The feature region does not fit: {issue}")
        if issues:
            raise ValueError(" ".join(issues))
        deadline = self._deadline(timeout_seconds)
        if self._mode not in {"position", "altitude"} or not self._mode_confirmed(self._mode):
            raise RuntimeError("Feature handover requires confirmed Position or Altitude mode")
        current = self._require_active()
        self._require_airborne()
        if outside := feature_position_violation(
            current, origin=self._origin, region=region,
            max_horizontal_m=self.MAX_HORIZONTAL_M, max_up_m=self._max_up_from_launch(), fence=self.fence,
        ):
            raise RuntimeError(f"Feature handover cannot start here: {outside}")
        self._wait_motion_ready(deadline)
        self._ensure_offboard_publishers()
        gate = self._open_feature_gate(region)
        stats: dict[str, Any] = {"return_mode": return_mode}
        try:
            self._prime_feature_gate(gate, deadline)
            gate.offboard_requested = True
            requested_at = time.monotonic()
            self._command(
                self.types["command"].VEHICLE_CMD_DO_SET_MODE,
                (1.0, self._MODE_PARAMS["offboard"]),
                deadline,
                on_wait=lambda: self._check_feature_gate(gate),
            )
            self._wait_mode(
                "offboard", deadline, requested_at,
                on_wait=lambda: self._check_feature_gate(gate),
            )
            self._mode = "offboard"
            self._offboard_enabled = False
            gate.offboard_confirmed_at = time.monotonic()
            while gate.last_setpoint_at is None:
                if time.monotonic() >= deadline:
                    raise TimeoutError("The feature sent no Offboard trajectory setpoint")
                self._check_feature_gate(gate)
                time.sleep(0.05)
            entry = self._require_active()
            started_us = int(entry.timestamp_sample)
            if started_us <= 0:
                raise RuntimeError("PX4 position has no sample time for feature flight")
            last_sample_us = started_us
            feature_seconds = 0.0
            maximum_offset = 0.0
            maximum_horizontal = 0.0
            maximum_vertical = 0.0
            horizontal_drift = 0.0
            vertical_drift = 0.0
            heights: list[float] = []
            while feature_seconds < duration_seconds:
                if time.monotonic() >= deadline:
                    raise TimeoutError("Feature flight exceeded its step deadline")
                self._check_feature_gate(gate)
                position = self._require_active()
                sample_us = int(position.timestamp_sample)
                if sample_us <= 0 or sample_us < last_sample_us:
                    raise RuntimeError("PX4 position sample time reset during feature flight")
                last_sample_us = sample_us
                feature_seconds = (sample_us - started_us) / 1_000_000
                if violation := feature_position_violation(
                    position, origin=self._origin, region=region,
                    max_horizontal_m=self.MAX_HORIZONTAL_M,
                    max_up_m=self._max_up_from_launch(), fence=self.fence,
                ):
                    self._take_over_feature(gate, violation)
                    raise RuntimeError(violation)
                maximum_offset = max(maximum_offset, region.offset(
                    position.x - self._origin[0], position.y - self._origin[1]
                ))
                maximum_horizontal = max(maximum_horizontal, math.hypot(position.vx, position.vy))
                maximum_vertical = max(maximum_vertical, abs(position.vz))
                horizontal_drift = max(horizontal_drift, math.hypot(position.x - entry.x, position.y - entry.y))
                vertical_drift = max(vertical_drift, abs(position.z - entry.z))
                heights.append(self._origin[2] - position.z)
                time.sleep(0.05)
            self._check_feature_gate(gate)
            stats.update(
                feature_seconds=feature_seconds,
                maximum_region_offset_m=maximum_offset,
                maximum_horizontal_drift_m=horizontal_drift,
                maximum_vertical_drift_m=vertical_drift,
                minimum_up_m=min(heights, default=None),
                maximum_up_m=max(heights, default=None),
                maximum_horizontal_speed_mps=maximum_horizontal,
                maximum_vertical_speed_mps=maximum_vertical,
            )
            # The gate keeps forwarding until PX4 confirms the return mode.
            self.set_mode(
                return_mode, timeout_seconds=max(0.001, deadline - time.monotonic())
            )
        except BaseException as exc:
            self._take_over_feature(gate, f"{type(exc).__name__}: {exc}")
            raise
        finally:
            self._close_feature_gate(gate)
            stats.update(
                forwarded_mode_messages=gate.forwarded_modes,
                forwarded_setpoints=gate.forwarded_setpoints,
                dropped_setpoints=gate.dropped_setpoints,
                dropped_vehicle_commands=gate.dropped_commands,
            )
        return stats

    def _open_feature_gate(self, region: FeatureRegion) -> _FeatureGate:
        if self._feature_gate is not None:
            raise RuntimeError("A feature handover is already active")
        from rclpy.qos import qos_profile_sensor_data

        for px4_topic in ("/fmu/in/offboard_control_mode", "/fmu/in/trajectory_setpoint"):
            topic = FEATURE_GATE_TOPICS[px4_topic]
            nodes = {
                info.node_name for info in self.node.get_publishers_info_by_topic(topic)
            }
            if len(nodes) > 1:
                raise RuntimeError(f"More than one node publishes {topic}: {sorted(nodes)}")
        gate = _FeatureGate(region=region)
        with self._gate_lock:
            self._feature_gate = gate
        handlers = (
            ("/fmu/in/offboard_control_mode", "offboard", self._forward_feature_mode),
            ("/fmu/in/trajectory_setpoint", "trajectory", self._forward_feature_setpoint),
            ("/fmu/in/vehicle_command", "command", self._drop_feature_command),
        )
        gate.subscriptions = [
            self.node.create_subscription(
                self.types[key], FEATURE_GATE_TOPICS[px4_topic], handler,
                qos_profile_sensor_data,
            )
            for px4_topic, key, handler in handlers
        ]
        return gate

    def _forward_feature_mode(self, message: Any) -> None:
        with self._gate_lock:
            gate = self._feature_gate
            if gate is None or not gate.open:
                return
            if violation := feature_mode_violation(message):
                self._take_over_feature_locked(gate, violation)
                return
            timestamp = self._now_us()
            if timestamp is None:
                return
            message.timestamp = timestamp
            self._offboard_publisher.publish(message)
            now = time.monotonic()
            gate.mode_times.append(now)
            gate.last_mode_at = now
            gate.forwarded_modes += 1

    def _forward_feature_setpoint(self, message: Any) -> None:
        with self._gate_lock:
            gate = self._feature_gate
            if gate is None or not gate.open:
                return
            # PX4 reads trajectory setpoints in every mode, so only Offboard gets them.
            if not gate.offboard_requested or not self._mode_confirmed("offboard"):
                gate.dropped_setpoints += 1
                return
            if violation := feature_setpoint_violation(
                message, origin=self._origin, region=gate.region,
                max_up_m=self._max_up_from_launch(),
            ):
                self._take_over_feature_locked(gate, violation)
                return
            timestamp = self._now_us()
            if timestamp is None:
                return
            message.timestamp = timestamp
            self._trajectory_publisher.publish(message)
            gate.last_setpoint_at = time.monotonic()
            gate.forwarded_setpoints += 1

    def _drop_feature_command(self, _message: Any) -> None:
        with self._gate_lock:
            if self._feature_gate is not None:
                self._feature_gate.dropped_commands += 1

    def _prime_feature_gate(self, gate: _FeatureGate, deadline: float) -> None:
        started = time.monotonic()
        priming_deadline = min(deadline, started + FEATURE_PRIMING_TIMEOUT_SECONDS)
        while True:
            self._check_feature_gate(gate)
            self._require_active()
            now = time.monotonic()
            recent = [stamp for stamp in list(gate.mode_times) if stamp >= started]
            if (
                len(recent) >= FEATURE_PRIMING_MESSAGES
                and recent[-1] - recent[0] >= FEATURE_PRIMING_SECONDS
                and now - recent[-1] <= FEATURE_STREAM_TIMEOUT_SECONDS
            ):
                return
            if now >= priming_deadline:
                span = recent[-1] - recent[0] if len(recent) > 1 else 0.0
                error = TimeoutError(
                    "The feature's Offboard stream did not prime for "
                    f"{FEATURE_PRIMING_SECONDS:g} seconds within {now - started:.1f} s: "
                    f"OffboardControlMode {len(recent)} messages over {span:.1f} s"
                )
                error.diagnostic_snapshot = {
                    "offboard_priming": {
                        "waited_seconds": round(now - started, 3),
                        "required_messages": FEATURE_PRIMING_MESSAGES,
                        "required_span_seconds": FEATURE_PRIMING_SECONDS,
                        "streams": {
                            "OffboardControlMode": {
                                "messages": len(recent),
                                "span_seconds": round(span, 3),
                            }
                        },
                    }
                }
                raise error
            time.sleep(0.05)

    def _check_feature_gate(self, gate: _FeatureGate) -> None:
        if gate.fault:
            raise RuntimeError(gate.fault)
        if (
            gate.offboard_requested
            and gate.last_mode_at is not None
            and time.monotonic() - gate.last_mode_at > FEATURE_STREAM_TIMEOUT_SECONDS
        ):
            reason = "The feature stopped streaming OffboardControlMode."
            self._take_over_feature(gate, reason)
            raise RuntimeError(reason)
        setpoint_at = gate.last_setpoint_at or gate.offboard_confirmed_at
        if setpoint_at is not None and time.monotonic() - setpoint_at > FEATURE_STREAM_TIMEOUT_SECONDS:
            reason = "The feature stopped streaming TrajectorySetpoint."
            self._take_over_feature(gate, reason)
            raise RuntimeError(reason)

    def _take_over_feature(self, gate: _FeatureGate, reason: str) -> None:
        with self._gate_lock:
            self._take_over_feature_locked(gate, reason)

    def _take_over_feature_locked(self, gate: _FeatureGate, reason: str) -> None:
        if not gate.open:
            return
        gate.open = False
        gate.fault = gate.fault or reason
        if not gate.offboard_requested:
            return
        # Hold where the drone is with Atlas's own stream; PX4 stays in Offboard.
        current = self._sample("local", 1)
        if current is not None and self._valid_position(current):
            self._target = (current.x, current.y, current.z, current.heading)
        self._mode = "offboard"
        self._offboard_enabled = True

    def _close_feature_gate(self, gate: _FeatureGate) -> None:
        with self._gate_lock:
            gate.open = False
            if self._feature_gate is gate:
                self._feature_gate = None
        for subscription in gate.subscriptions:
            self.node.destroy_subscription(subscription)
        gate.subscriptions = []

    def takeoff(self, up_m: float, *, timeout_seconds: float = 30) -> dict[str, Any]:
        if not math.isfinite(up_m) or not 0 < up_m <= self.MAX_UP_M:
            raise ValueError(f"Takeoff height must be within (0, {self.MAX_UP_M}] m")
        deadline = self._deadline(timeout_seconds)
        self._require_active(check_mode=False)
        landed = self._sample("landed", 3)
        home = self._sample("home")
        global_position = self._sample("global", 3)
        if landed is None or not landed.landed:
            raise RuntimeError("Native takeoff requires confirmed landed state")
        home_alt = self._verified_home_alt
        if home_alt is None or not math.isfinite(home_alt):
            raise RuntimeError("Pre-arm PX4 Home altitude is unavailable")
        if self._vicon_ground_up_m is None:
            raise RuntimeError("Pre-arm Vicon ground height is unavailable")
        # Home is event-driven on PX4's ROS bridge. Cross-check a ROS update
        # when one arrives; otherwise use the MAVLink Home readback taken just
        # before the runner requested arming.
        if home is not None and (
            not home.valid_alt
            or not home.valid_hpos
            or not math.isfinite(home.alt)
            or abs(home.alt - home_alt) > 0.01
        ):
            raise RuntimeError("PX4 Home changed after pre-arm verification")
        if (
            global_position is None
            or not global_position.alt_valid
            or not math.isfinite(global_position.alt)
        ):
            raise RuntimeError("PX4 global altitude is unavailable")
        launch_alt_above_home = _launch_altitude_above_home(
            global_position.alt, home_alt, self._vicon_ground_up_m
        )
        if launch_alt_above_home + up_m > self.MAX_UP_M:
            raise ValueError("Takeoff height exceeds the AAA fence margin")
        self._launch_alt_above_home_m = launch_alt_above_home
        self._mode = "takeoff"
        self._target = None
        self._wait_manual_neutral(deadline)
        # Home is anchored to the Vicon floor. Use the same launch reference
        # for the native altitude command and the measured hover height.
        target_alt_m = home_alt + self._vicon_ground_up_m + up_m
        acknowledged = self._command(
            self.types["command"].VEHICLE_CMD_NAV_TAKEOFF,
            (0, 0, 0, math.nan, math.nan, math.nan, target_alt_m),
            deadline,
        )
        if not acknowledged and not self._native_takeoff_started():
            raise TimeoutError("PX4 did not acknowledge native takeoff")
        goal_z = self._origin[2] - up_m
        # PX4 can settle slightly short of its AMSL setpoint. Confirm a stable
        # measured climb without making this helper stricter than routine
        # scenario height criteria or accepting a fence-margin overshoot.
        height_tolerance_m = min(0.15, 0.25 * up_m)
        min_up_m = up_m - height_tolerance_m
        max_up_m = min(self._max_up_from_launch(), up_m + height_tolerance_m)
        reached_at: float | None = None
        while time.monotonic() < deadline:
            current = self._require_active(check_mode=False)
            measured_up_m = self._origin[2] - current.z
            if min_up_m <= measured_up_m <= max_up_m and abs(current.vz) <= 0.15:
                reached_at = reached_at or time.monotonic()
                if time.monotonic() - reached_at >= 0.5:
                    self._target = (current.x, current.y, goal_z, current.heading)
                    return {"up_m": up_m, "measured_up_m": measured_up_m}
            else:
                reached_at = None
            time.sleep(0.05)
        raise TimeoutError(f"PX4 native takeoff did not reach {up_m:.2f} m")

    def goto(
        self,
        pose: Pose,
        *,
        speed_mps: float = 0.5,
        tolerance_m: float = 0.25,
        height_tolerance_m: float | None = None,
        timeout_seconds: float = 30,
        settling_seconds: float = 0.5,
    ) -> dict[str, Any]:
        if not math.isfinite(speed_mps) or not 0 < speed_mps <= self.MAX_SPEED_MPS:
            raise ValueError("Speed is outside the Atlas flight limit")
        if not math.isfinite(tolerance_m) or not 0 < tolerance_m <= 0.5:
            raise ValueError("Position tolerance must be within (0, 0.5] m")
        if height_tolerance_m is not None and (
            not math.isfinite(height_tolerance_m) or not 0 < height_tolerance_m <= 0.5
        ):
            raise ValueError("Height tolerance must be within (0, 0.5] m")
        deadline = self._deadline(timeout_seconds)
        self._wait_motion_ready(deadline)
        current = self._require_active()
        self._require_airborne()
        target = self._absolute(pose)
        start = (current.x, current.y, current.z)
        horizontal_distance = math.hypot(target[0] - start[0], target[1] - start[1])
        vertical_distance = abs(target[2] - start[2])
        self._position_height_move = (
            self._mode in {"position", "altitude"} and vertical_distance > 0.15
        )
        if self._position_height_move:
            self._position_height_pulse_until = 0.0
            self._position_height_retry_at = 0.0
        started = time.monotonic()
        settled_at: float | None = None
        maximum_error = 0.0
        try:
            while time.monotonic() < deadline:
                current = self._require_active()
                progress_m = speed_mps * (time.monotonic() - started)
                horizontal_fraction = (
                    1.0
                    if horizontal_distance < 1e-6
                    else min(1.0, progress_m / horizontal_distance)
                )
                vertical_fraction = (
                    1.0
                    if vertical_distance < 1e-6
                    else min(1.0, progress_m / vertical_distance)
                )
                # A small height correction should finish promptly instead of
                # being stretched across an entire horizontal leg.
                self._target = (
                    start[0] + horizontal_fraction * (target[0] - start[0]),
                    start[1] + horizontal_fraction * (target[1] - start[1]),
                    start[2] + vertical_fraction * (target[2] - start[2]),
                    target[3],
                )
                error = math.dist((current.x, current.y, current.z), target[:3])
                maximum_error = max(maximum_error, error)
                speed = math.sqrt(current.vx**2 + current.vy**2 + current.vz**2)
                yaw_error = abs(_wrap(target[3] - current.heading))
                if (
                    horizontal_fraction >= 1
                    and vertical_fraction >= 1
                    and self._within_target_tolerance(
                        current, target, tolerance_m, height_tolerance_m
                    )
                    and speed <= 0.2
                    and yaw_error <= math.radians(10)
                ):
                    settled_at = settled_at or time.monotonic()
                    if time.monotonic() - settled_at >= settling_seconds:
                        return {
                            "position_error_m": error,
                            "maximum_error_m": maximum_error,
                            "elapsed_s": time.monotonic() - started,
                        }
                else:
                    settled_at = None
                time.sleep(0.05)
            raise TimeoutError("Flight target did not settle before its deadline")
        except Exception:
            self._target = (current.x, current.y, current.z, current.heading)
            raise
        finally:
            self._position_height_move = False

    def follow_path(
        self,
        points: Sequence[Pose],
        *,
        speed_mps: float = 0.5,
        tolerance_m: float = 0.25,
        height_tolerance_m: float | None = None,
        timeout_seconds: float = 60,
    ) -> list[dict[str, Any]]:
        if not points:
            raise ValueError("Path needs at least one target")
        deadline = self._deadline(timeout_seconds)
        return [
            self.goto(
                point,
                speed_mps=speed_mps,
                tolerance_m=tolerance_m,
                height_tolerance_m=height_tolerance_m,
                timeout_seconds=max(0.001, deadline - time.monotonic()),
            )
            for point in points
        ]

    def turn_to(
        self, yaw_rad: float, *, timeout_seconds: float = 15, tolerance_degrees: float = 5,
    ) -> dict[str, Any]:
        if not math.isfinite(yaw_rad):
            raise ValueError("Yaw must be finite")
        current = self._require_active()
        self._require_airborne()
        self._target = (current.x, current.y, current.z, _wrap(yaw_rad))
        deadline = self._deadline(timeout_seconds)
        settled_at: float | None = None
        while time.monotonic() < deadline:
            current = self._require_active()
            if abs(_wrap(yaw_rad - current.heading)) <= math.radians(tolerance_degrees):
                settled_at = settled_at or time.monotonic()
                if time.monotonic() - settled_at >= 0.5:
                    return {"heading_rad": current.heading}
            else:
                settled_at = None
            time.sleep(0.05)
        raise TimeoutError("Heading did not settle before deadline")

    def hold(
        self,
        duration_seconds: float,
        *,
        tolerance_m: float = 0.25,
        height_tolerance_m: float | None = None,
        timeout_seconds: float | None = None,
    ) -> dict[str, Any]:
        if not math.isfinite(duration_seconds) or duration_seconds <= 0:
            raise ValueError("Hold duration must be positive")
        if not math.isfinite(tolerance_m) or not 0 < tolerance_m <= 0.5:
            raise ValueError("Hold tolerance must be within (0, 0.5] m")
        if height_tolerance_m is not None and (
            not math.isfinite(height_tolerance_m) or not 0 < height_tolerance_m <= 0.5
        ):
            raise ValueError("Height tolerance must be within (0, 0.5] m")
        deadline = self._deadline(
            duration_seconds + 5 if timeout_seconds is None else timeout_seconds
        )
        current = self._require_active()
        self._require_airborne()
        # Keep a preceding goto endpoint; settling can finish short of it.
        target = self._target or (current.x, current.y, current.z, current.heading)
        self._target = target
        started = time.monotonic()
        inside_since: float | None = None
        maximum_drift = 0.0
        maximum_speed = 0.0
        maximum_horizontal_speed = 0.0
        maximum_vertical_speed = 0.0
        while time.monotonic() < deadline:
            current = self._require_active()
            drift = math.dist((current.x, current.y, current.z), target[:3])
            horizontal_speed = math.hypot(current.vx, current.vy)
            vertical_speed = abs(current.vz)
            speed = math.hypot(horizontal_speed, vertical_speed)
            maximum_drift = max(maximum_drift, drift)
            maximum_speed = max(maximum_speed, speed)
            maximum_horizontal_speed = max(maximum_horizontal_speed, horizontal_speed)
            maximum_vertical_speed = max(maximum_vertical_speed, vertical_speed)
            if self._within_target_tolerance(
                current, target, tolerance_m, height_tolerance_m
            ) and (
                horizontal_speed <= self.HOLD_SETTLED_HORIZONTAL_SPEED_MPS
                and vertical_speed <= self.HOLD_SETTLED_VERTICAL_SPEED_MPS
            ):
                if inside_since is None:
                    inside_since = time.monotonic()
                if time.monotonic() - inside_since >= duration_seconds:
                    return {
                        "maximum_drift_m": maximum_drift,
                        "maximum_speed_mps": maximum_speed,
                        "maximum_horizontal_speed_mps": maximum_horizontal_speed,
                        "maximum_vertical_speed_mps": maximum_vertical_speed,
                        "duration_seconds": duration_seconds,
                        "settling_seconds": inside_since - started,
                        "elapsed_s": time.monotonic() - started,
                    }
            else:
                inside_since = None
            time.sleep(0.05)
        raise TimeoutError("Continuous hold did not complete before deadline")

    def set_offboard_target(self, pose: Pose) -> None:
        self._require_active()
        self._require_airborne()
        if self._mode != "offboard":
            raise RuntimeError("An Offboard target requires Offboard mode")
        self._wait_motion_ready(self._deadline(5))
        self._target = self._absolute(pose)

    def _beyond_horizontal_boundary(self, x: float, y: float) -> bool:
        """Whether a local position is outside the saved fence, or the launch circle without one."""

        north, east = x - self._origin[0], y - self._origin[1]
        if self.fence is not None:
            return self.fence.clearance_m(north, east) < 0
        return math.hypot(north, east) > self.MAX_HORIZONTAL_M

    def set_sticks(
        self, *, roll: float, pitch: float, yaw: float, throttle: float
    ) -> None:
        current = self._require_active()
        self._require_airborne()
        if self._mode not in {"position", "altitude", "stabilized"}:
            raise RuntimeError("Stick input requires a manual flight mode")
        self._wait_motion_ready(self._deadline(5))
        if (
            self._origin[2] - current.z > self._max_up_from_launch()
            or self._beyond_horizontal_boundary(current.x, current.y)
        ):
            raise RuntimeError("Stick input reached the Atlas flight boundary")
        axes = (roll, pitch, yaw, throttle)
        if any(
            not math.isfinite(value) or abs(value) > self.MAX_STICK for value in axes
        ):
            raise ValueError("Stick axes must be finite and within ±0.5")
        self._override = axes
        self._override_until = time.monotonic() + 0.2

    def stick(
        self,
        *,
        roll: float,
        pitch: float,
        yaw: float,
        throttle: float,
        duration_seconds: float,
        max_displacement_m: float,
        timeout_seconds: float,
    ) -> dict[str, Any]:
        if not math.isfinite(duration_seconds) or not 0 < duration_seconds <= 5:
            raise ValueError("Stick pulse must last at most five seconds")
        if not math.isfinite(max_displacement_m) or max_displacement_m <= 0:
            raise ValueError("Stick pulse needs a positive displacement limit")
        deadline = self._deadline(timeout_seconds)
        self._wait_motion_ready(deadline)
        current = self._require_active()
        self._require_airborne()
        start = (current.x, current.y, current.z)
        pulse_end = time.monotonic() + duration_seconds
        peak = 0.0
        try:
            while time.monotonic() < pulse_end:
                if time.monotonic() >= deadline:
                    raise TimeoutError("Stick pulse exceeded its deadline")
                self.set_sticks(roll=roll, pitch=pitch, yaw=yaw, throttle=throttle)
                current = self._require_position()
                displacement = math.dist(start, (current.x, current.y, current.z))
                peak = max(peak, displacement)
                speed = math.sqrt(current.vx**2 + current.vy**2 + current.vz**2)
                # A manual pulse can keep drifting after sticks return to
                # neutral, so reserve one second of travel for braking.
                if (
                    displacement + speed > max_displacement_m
                    or self._beyond_horizontal_boundary(
                        current.x + current.vx * self.STICK_BRAKING_SECONDS,
                        current.y + current.vy * self.STICK_BRAKING_SECONDS,
                    )
                    or self._origin[2] - current.z - min(current.vz, 0)
                    > self._max_up_from_launch()
                ):
                    raise RuntimeError("Stick pulse exceeded its displacement limit")
                time.sleep(0.05)
        finally:
            self._override = None
            current = self._sample("local", 1)
            if current is not None and self._valid_position(current):
                self._target = (current.x, current.y, current.z, current.heading)
        self.hold(0.5, timeout_seconds=max(0.001, deadline - time.monotonic()))
        current = self._require_position()
        final_displacement = math.dist(start, (current.x, current.y, current.z))
        if final_displacement > max_displacement_m:
            raise RuntimeError(
                "Stick pulse exceeded its displacement limit while braking"
            )
        return {
            "pulse_peak_displacement_m": peak,
            "final_displacement_m": final_displacement,
            "duration_seconds": duration_seconds,
        }

    def land(self, *, timeout_seconds: float = 90) -> dict[str, Any]:
        deadline = self._deadline(timeout_seconds)
        self.park()
        self._mode = None
        next_request = 0.0
        land_seen = False
        last_command_error: str | None = None
        while time.monotonic() < deadline:
            now = time.monotonic()
            status = self._sample("status", 1)
            control = self._sample("control", 1)
            auto_land = bool(
                control is not None
                and control.flag_control_auto_enabled
                and (
                    (
                        status is not None
                        and status.nav_state == status.NAVIGATION_STATE_AUTO_LAND
                    )
                    or (status is None and land_seen)
                )
            )
            if auto_land:
                land_seen = True
                self._offboard_enabled = False
            if self.landed_and_disarmed():
                if land_seen:
                    return {"landed": True, "disarmed": True}
                raise RuntimeError("PX4 disarmed before Auto Land was confirmed")
            if not auto_land and now >= next_request:
                # An accepted command can still fail to select Land, or a
                # queued stick message can cancel it. Mode is authoritative.
                try:
                    self._command(
                        self.types["command"].VEHICLE_CMD_NAV_LAND,
                        (),
                        min(deadline, now + self.LAND_RETRY_SECONDS),
                    )
                except (RuntimeError, TimeoutError) as exc:
                    last_command_error = str(exc)
                next_request = now + self.LAND_RETRY_SECONDS
            time.sleep(0.05)
        if not land_seen:
            detail = f": {last_command_error}" if last_command_error else ""
            raise TimeoutError(f"PX4 did not confirm Auto Land{detail}")
        raise TimeoutError("PX4 did not confirm landing and disarming")

    def park(self) -> None:
        """Hold Offboard or neutralize manual sticks while Land is requested."""

        self._override = None
        gate = getattr(self, "_feature_gate", None)
        if gate is not None:
            self._take_over_feature(gate, "Atlas parked the flight")
        if self._mode != "offboard":
            # A moving manual stick can cancel PX4 Auto Land and return to
            # Position mode, even after PX4 accepted the Land command.
            self._target = None
            return
        current = self._sample("local", 1)
        if current is not None and self._valid_position(current):
            self._target = (current.x, current.y, current.z, current.heading)

    def landed_and_disarmed(self) -> bool:
        status = self._sample("status", 3)
        control = self._sample("control", 3)
        landed = self._sample("landed", 3)
        if landed is None or not landed.landed:
            return False
        # Control mode publishes the armed bit more promptly than VehicleStatus
        # on this PX4 bridge. Prefer it when both streams are fresh.
        if control is not None:
            return not control.flag_armed
        return bool(
            status is not None
            and status.arming_state == status.ARMING_STATE_DISARMED
        )

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._feature_gate is not None:
            self._close_feature_gate(self._feature_gate)
        self.node.destroy_timer(self._timer)
        for subscription in self._subscriptions:
            self.node.destroy_subscription(subscription)
        for publisher in (
            self._manual_publisher,
            self._command_publisher,
            self._offboard_publisher,
            self._trajectory_publisher,
        ):
            if publisher is not None:
                self.node.destroy_publisher(publisher)
