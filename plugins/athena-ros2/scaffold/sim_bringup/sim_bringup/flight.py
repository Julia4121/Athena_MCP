"""Small, synchronous PX4 flight actions for simulation scenario scripts.

The caller owns the ROS node and must not spin it in another executor while an
action is running. Feature assertions belong to the scenario, not this module.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from itertools import pairwise
from typing import Any, ClassVar, Self


@dataclass(frozen=True)
class Pose:
    """Launch-relative north/east/up metres and optional absolute NED yaw."""

    north_m: float
    east_m: float
    up_m: float
    yaw_rad: float | None = None

    def __post_init__(self) -> None:
        values = (self.north_m, self.east_m, self.up_m)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("Pose coordinates must be finite.")
        if self.yaw_rad is not None and not math.isfinite(self.yaw_rad):
            raise ValueError("Pose yaw must be finite when supplied.")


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


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def _distance(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.dist(a, b)


def _route_lengths(points: Sequence[tuple[float, float, float]]) -> list[float]:
    lengths = [0.0]
    for start, end in pairwise(points):
        length = _distance(start, end)
        if length <= 1e-6:
            raise ValueError(
                "Consecutive path points must have different positions; use turn_to for an in-place turn."
            )
        lengths.append(lengths[-1] + length)
    return lengths


def estimate_path_budget(
    points: Sequence[Pose], *, mode: str, speed_mps: float
) -> dict[str, float]:
    """Give a geometric lower bound and a conservative SITL path budget."""

    if mode not in {"offboard", "position", "altitude", "stabilized"}:
        raise ValueError(f"Unsupported PX4 mode {mode!r}.")
    if not math.isfinite(speed_mps) or speed_mps <= 0:
        raise ValueError("speed_mps must be positive and finite.")
    if len(points) < 2:
        raise ValueError("A path needs at least two poses.")
    length_m = _route_lengths(
        [(point.north_m, point.east_m, point.up_m) for point in points]
    )[-1]
    # Manual-mode stick input often yields substantially less ground speed than
    # the requested path speed, especially around turns and altitude changes.
    efficiency = 0.8 if mode == "offboard" else 0.35
    return {
        "length_m": length_m,
        "minimum_seconds": length_m / speed_mps + 2.0,
        "recommended_seconds": length_m / (speed_mps * efficiency) + 10.0,
    }


def _route_pose(
    points: Sequence[tuple[float, float, float]],
    yaws: Sequence[float],
    lengths: Sequence[float],
    progress_m: float,
) -> tuple[tuple[float, float, float], float]:
    progress_m = min(lengths[-1], max(0.0, progress_m))
    for index in range(len(points) - 1):
        if progress_m <= lengths[index + 1] or index == len(points) - 2:
            fraction = (progress_m - lengths[index]) / (
                lengths[index + 1] - lengths[index]
            )
            position = tuple(
                a + fraction * (b - a) for a, b in zip(points[index], points[index + 1])
            )
            yaw = yaws[index] + fraction * _wrap(yaws[index + 1] - yaws[index])
            return position, _wrap(yaw)
    return points[-1], yaws[-1]


def _project_progress(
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
        fraction = (
            sum((p - a) * component for p, a, component in zip(position, start, vector))
            / squared
        )
        lower = max(0.0, (minimum_m - segment_start) / (segment_end - segment_start))
        upper = min(1.0, (maximum_m - segment_start) / (segment_end - segment_start))
        fraction = max(lower, min(upper, fraction))
        projected = tuple(
            a + fraction * component for a, component in zip(start, vector)
        )
        error = _distance(position, projected)
        if error < best_error:
            best_error = error
            best_progress = segment_start + fraction * (segment_end - segment_start)
    return best_progress, best_error


class FlightSession:
    """Fly one PX4 SITL vehicle from a test-owned ROS node.

    Calls spin the node synchronously. The session keeps neutral manual input
    flowing through mode changes and uses a steady-time Offboard stream.
    """

    _mode_states: ClassVar[dict[str, str]] = {
        "offboard": "NAVIGATION_STATE_OFFBOARD",
        "position": "NAVIGATION_STATE_POSCTL",
        "altitude": "NAVIGATION_STATE_ALTCTL",
        "stabilized": "NAVIGATION_STATE_STAB",
    }
    _mode_params: ClassVar[dict[str, float]] = {
        "offboard": 6.0,
        "position": 3.0,
        "altitude": 2.0,
        "stabilized": 7.0,
    }
    # PX4 defaults for Position/Altitude throttle shaping (Sticks.cpp and
    # FlightTaskManualAltitude): vertical velocity is
    # MPC_Z_VEL_MAX_UP/DN * expo(deadzone(stick, MPC_HOLD_DZ), MPC_Z_MAN_EXPO).
    _hold_deadzone: ClassVar[float] = 0.1
    _vertical_expo: ClassVar[float] = 0.6
    _vertical_speed_max_up: ClassVar[float] = 3.0
    _vertical_speed_max_down: ClassVar[float] = 1.5
    # Height above the launch point where land() hands over to PX4 Auto Land.
    # Lower Position-mode holds hunt near the floor as PX4's land detector
    # reacts to low thrust, so stop the approach here.
    _landing_approach_m: ClassVar[float] = 1.0
    _manual_input_limit: ClassVar[float] = 0.5
    _stabilized_takeoff_input_limit: ClassVar[float] = 0.5
    _manual_takeoff_ramp_seconds: ClassVar[float] = 1.0
    # Keep bounded takeoff input past the rail-clearance threshold so a short
    # estimator dip does not send the climb back below 0.5 m AGL.
    _manual_takeoff_liftoff_m: ClassVar[float] = 0.7
    # PX4's state topic is slower than local position; bound loss without
    # requiring a new state sample for every fresh position update.
    _status_max_age_seconds: ClassVar[float] = 15.0
    # PX4 accepts Offboard only after the application has streamed for a while.
    _application_prime_seconds: ClassVar[float] = 1.0

    def __init__(self, node: Any) -> None:
        import rclpy
        import rclpy.qos
        from px4_msgs.msg import (
            ManualControlSetpoint,
            OffboardControlMode,
            TrajectorySetpoint,
            VehicleCommand,
            VehicleCommandAck,
            VehicleLandDetected,
            VehicleLocalPosition,
            VehicleStatus,
        )

        from . import test_support

        self.node = node
        self._rclpy = rclpy
        self._support = test_support
        self._types = {
            "manual": ManualControlSetpoint,
            "offboard": OffboardControlMode,
            "setpoint": TrajectorySetpoint,
            "command": VehicleCommand,
            "ack": VehicleCommandAck,
            "land": VehicleLandDetected,
            "position": VehicleLocalPosition,
            "status": VehicleStatus,
        }
        self._clock = test_support.Px4Time()
        self._subscriptions: list[Any] = []
        self._status: Any | None = None
        self._position: Any | None = None
        self._land: Any | None = None
        self._status_received_ns = 0
        self._position_received_ns = 0
        self._land_received_ns = 0
        self._origin: tuple[float, float, float] | None = None
        self._launch_heading_rad: float | None = None
        self._held_yaw = 0.0
        self._mode: str | None = None
        self._arming_stabilized = False
        self._manual_stream: Any | None = None
        self._offboard_stream: Any | None = None
        self._manual_publisher: Any | None = None
        self._offboard_publishers: list[Any] = []
        self._command_publisher: Any | None = None
        self._command_acks: list[Any] = []
        self._closed = False

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    @staticmethod
    def _deadline(timeout_seconds: float) -> float:
        if not math.isfinite(timeout_seconds) or timeout_seconds <= 0:
            raise ValueError("timeout_seconds must be positive and finite.")
        return time.monotonic() + timeout_seconds

    @staticmethod
    def _remaining(deadline: float) -> float:
        return max(0.0, deadline - time.monotonic())

    def _state(
        self,
        target: tuple[float, float, float] | None = None,
        progress: float | None = None,
    ) -> str:
        position = self._position
        status = self._status
        return (
            f"mode={self._mode}, nav_state={getattr(status, 'nav_state', None)}, "
            f"armed={getattr(status, 'arming_state', None)}, failsafe={getattr(status, 'failsafe', None)}, "
            f"preflight={getattr(status, 'pre_flight_checks_pass', None)}, "
            f"status_age_s={(time.monotonic_ns() - self._status_received_ns) / 1e9 if self._status_received_ns else None}, "
            f"position={None if position is None else (position.x, position.y, position.z)}, "
            f"position_age_s={(time.monotonic_ns() - self._position_received_ns) / 1e9 if self._position_received_ns else None}, "
            f"heading_ready={getattr(position, 'heading_good_for_control', None)}, "
            f"landed={getattr(self._land, 'landed', None)}, "
            f"target_ned={target}, progress_m={progress}"
        )

    def _spin(self, deadline: float) -> None:
        if time.monotonic() >= deadline:
            raise TimeoutError(f"Flight action deadline expired; {self._state()}")
        try:
            self._rclpy.spin_once(
                self.node, timeout_sec=min(0.05, self._remaining(deadline))
            )
        except Exception:
            self._neutral_manual()
            raise

    def _on_status(self, message: Any) -> None:
        self._status = message
        self._status_received_ns = time.monotonic_ns()
        self._clock.observe(message)
        if self._mode in {"position", "altitude", "stabilized"}:
            expected = getattr(self._types["status"], self._mode_states[self._mode])
            if (
                message.nav_state != expected
                or message.arming_state != self._types["status"].ARMING_STATE_ARMED
                or message.failsafe
            ):
                if not (
                    self._arming_stabilized
                    and message.arming_state != self._types["status"].ARMING_STATE_ARMED
                    and message.nav_state == expected
                    and not message.failsafe
                ):
                    self._neutral_manual()

    def _on_position(self, message: Any) -> None:
        self._position = message
        self._position_received_ns = time.monotonic_ns()
        self._clock.observe(message)

    def _on_land(self, message: Any) -> None:
        self._land = message
        self._land_received_ns = time.monotonic_ns()

    def _fresh(self, received_ns: int, maximum_seconds: float = 3.0) -> bool:
        return (
            received_ns > 0
            and time.monotonic_ns() - received_ns <= maximum_seconds * 1e9
        )

    def _valid_position(self) -> bool:
        message = self._position
        return bool(
            message is not None
            and self._fresh(self._position_received_ns, 1.5)
            and message.xy_valid
            and message.z_valid
            and message.v_xy_valid
            and message.v_z_valid
            # This SITL model can report a finite, usable heading while the
            # separate heading_good_for_control flag remains false.
            and all(
                math.isfinite(float(getattr(message, field)))
                for field in ("x", "y", "z", "vx", "vy", "vz", "heading")
            )
        )

    def wait_ready(self, timeout_seconds: float = 30) -> dict[str, Any]:
        """Discover PX4 telemetry and capture the initial launch pose."""

        if self._closed:
            raise RuntimeError("FlightSession is closed.")
        if self._origin is not None:
            return self._snapshot()
        deadline = self._deadline(timeout_seconds)
        qos = self._support.px4_subscription_qos()
        for name, base, callback in (
            ("status", "/fmu/out/vehicle_status", self._on_status),
            ("position", "/fmu/out/vehicle_local_position", self._on_position),
            ("land", "/fmu/out/vehicle_land_detected", self._on_land),
        ):
            topic = self._support.resolve_px4_topic(
                self.node, base, self._remaining(deadline)
            )
            self._subscriptions.append(
                self.node.create_subscription(self._types[name], topic, callback, qos)
            )
        # Discover the command channel now, so land() can request Auto Land
        # right after it stops the manual stream, before PX4's manual-loss timer trips.
        self._ensure_command_channel(deadline)
        while time.monotonic() < deadline:
            if (
                self._status is not None
                and self._fresh(self._status_received_ns)
                and self._status.pre_flight_checks_pass
                and self._valid_position()
                and self._land is not None
                and self._fresh(self._land_received_ns)
            ):
                p = self._position
                self._origin = (float(p.x), float(p.y), float(p.z))
                self._launch_heading_rad = float(p.heading)
                self._held_yaw = float(p.heading)
                return self._snapshot()
            self._spin(deadline)
        raise TimeoutError(
            f"PX4 flight telemetry or pre-arm checks did not become ready; {self._state()}"
        )

    def _snapshot(self) -> dict[str, Any]:
        position = self._position
        status = self._status
        return {
            "mode": self._mode,
            "nav_state": None if status is None else int(status.nav_state),
            "arming_state": None if status is None else int(status.arming_state),
            "position_ned": None
            if position is None
            else [float(position.x), float(position.y), float(position.z)],
            "velocity_ned": None
            if position is None
            else [float(position.vx), float(position.vy), float(position.vz)],
            "heading_rad": None if position is None else float(position.heading),
        }

    def _require_ready(self) -> None:
        if self._origin is None:
            raise RuntimeError("Call wait_ready before flight actions.")
        if self._closed:
            raise RuntimeError("FlightSession is closed.")

    def _require_active(self, target: tuple[float, float, float] | None = None) -> None:
        self._require_ready()
        status = self._status
        if (
            not self._fresh(self._status_received_ns, self._status_max_age_seconds)
            or not self._valid_position()
        ):
            self._neutral_manual()
            raise RuntimeError(
                f"PX4 status or local position is stale or invalid; {self._state(target)}"
            )
        expected = (
            getattr(self._types["status"], self._mode_states[self._mode])
            if self._mode
            else None
        )
        # PX4 may retain the user-took-over flag after recovery; current
        # failsafe and nav state decide whether manual control can continue.
        if (
            status.arming_state != self._types["status"].ARMING_STATE_ARMED
            or status.nav_state != expected
            or status.failsafe
        ):
            self._neutral_manual()
            raise RuntimeError(
                f"PX4 left the commanded armed mode{self._mode_loss_cause(status)}; "
                f"{self._state(target)}"
            )

    def _mode_loss_cause(self, status: Any) -> str:
        """Explain an unexpected PX4 state in words, for the common causes."""

        types = self._types["status"]
        if status.arming_state != types.ARMING_STATE_ARMED:
            return ": PX4 disarmed"
        if status.failsafe:
            return ": PX4 entered a failsafe; see the flight report's failsafe flags"
        offboard = getattr(types, "NAVIGATION_STATE_OFFBOARD", None)
        if offboard is not None and status.nav_state == offboard and self._mode != "offboard":
            return (
                f": PX4 switched to Offboard while the pilot held {self._mode} mode, so another "
                "node requested Offboard. An application must never command PX4 modes; it "
                "streams setpoints and waits for the pilot's switch, and it stops steering "
                "when the pilot takes control back"
            )
        return f": PX4 switched to nav_state {status.nav_state} without a request from this session"

    def _absolute(self, pose: Pose) -> tuple[float, float, float]:
        self._require_ready()
        x, y, z = self._origin
        return (x + pose.north_m, y + pose.east_m, z - pose.up_m)

    def _anchor_origin_at_arming(self) -> None:
        # PX4's local estimate can shift during preflight. Flight measurements
        # start when arming, so use the position at that boundary for routes.
        if not self._valid_position():
            raise RuntimeError(f"PX4 position is invalid at arming; {self._state()}")
        self._origin = self._position_tuple()
        if self._offboard_stream is not None:
            self._offboard_stream.update(
                1, self._offboard_setpoint(self._origin, self._held_yaw)
            )

    def forward_right_pose(
        self, forward_m: float, right_m: float, up_m: float,
        yaw_rad: float | None = None,
    ) -> Pose:
        """Return a launch-relative pose using the heading captured by wait_ready."""

        self._require_ready()
        if self._launch_heading_rad is None:
            raise RuntimeError("Launch heading is unavailable; call wait_ready first.")
        return pose_from_forward_right(
            forward_m, right_m, up_m, self._launch_heading_rad, yaw_rad
        )

    def _position_timestamp_us(self) -> int:
        try:
            return max(0, int(getattr(self._position, "timestamp", 0) or 0))
        except (TypeError, ValueError):
            return 0

    def _position_tuple(self) -> tuple[float, float, float]:
        p = self._position
        return (float(p.x), float(p.y), float(p.z))

    def _next_position(self, previous_ns: int, deadline: float) -> Any:
        while time.monotonic() < deadline:
            if self._position_received_ns > previous_ns:
                self._require_active()
                return self._position
            if not self._fresh(self._position_received_ns, 1.5):
                self._neutral_manual()
                raise RuntimeError(
                    f"PX4 local position stopped updating; {self._state()}"
                )
            self._spin(deadline)
        self._neutral_manual()
        raise TimeoutError(
            f"Flight action timed out waiting for position; {self._state()}"
        )

    def _wait_state(self, predicate: Any, deadline: float, label: str) -> None:
        while time.monotonic() < deadline:
            if self._fresh(self._status_received_ns) and predicate(self._status):
                return
            self._spin(deadline)
        self._neutral_manual()
        raise TimeoutError(f"PX4 did not confirm {label}; {self._state()}")

    def _wait_preflight_checks(self, deadline: float) -> None:
        """Keep the neutral manual input flowing until PX4 accepts pre-arm checks."""

        while time.monotonic() < deadline:
            if not self._fresh(
                self._status_received_ns, self._status_max_age_seconds
            ):
                self._neutral_manual()
                raise RuntimeError(
                    f"PX4 status stopped updating while waiting for pre-arm checks; {self._state()}"
                )
            if self._status.failsafe or self._status.failsafe_and_user_took_over:
                self._neutral_manual()
                raise RuntimeError(
                    f"PX4 entered failsafe while waiting for pre-arm checks; {self._state()}"
                )
            if self._status.pre_flight_checks_pass:
                return
            self._spin(deadline)
        self._neutral_manual()
        raise TimeoutError(
            f"PX4 pre-arm checks did not pass after mode selection; {self._state()}"
        )

    def _arm_until_confirmed(self, deadline: float) -> None:
        def armed(status: Any) -> bool:
            return status.arming_state == self._types["status"].ARMING_STATE_ARMED

        for attempt in range(2):
            try:
                self._command(
                    self._types["command"].VEHICLE_CMD_COMPONENT_ARM_DISARM,
                    (1.0,),
                    deadline,
                )
                break
            except TimeoutError:
                # A lost command acknowledgment can follow a successful arm.
                if self._fresh(self._status_received_ns) and armed(self._status):
                    break
                if attempt == 1:
                    raise
        self._wait_state(armed, deadline, "arming")

    def _ensure_command_channel(self, deadline: float) -> None:
        """Create the VehicleCommand publisher and ack subscription once, and wait for PX4 to match."""

        if getattr(self, "_command_publisher", None) is None:
            ack_topic = self._support.resolve_px4_topic(
                self.node, "/fmu/out/vehicle_command_ack", self._remaining(deadline)
            )
            self._command_acks = []
            self._subscriptions.append(
                self.node.create_subscription(
                    self._types["ack"], ack_topic, self._command_acks.append,
                    self._support.px4_subscription_qos(),
                )
            )
            self._command_publisher = self.node.create_publisher(
                self._types["command"], "/fmu/in/vehicle_command", 10
            )
        while self._command_publisher.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f"PX4 did not subscribe to /fmu/in/vehicle_command; {self._state()}"
                )
            self._spin(deadline)

    def _command(
        self, command: int, parameters: Sequence[float], deadline: float
    ) -> None:
        if self._remaining(deadline) <= 0:
            raise TimeoutError(
                f"No time left to send PX4 command {command}; {self._state()}"
            )
        if len(parameters) > 7 or any(not math.isfinite(float(value)) for value in parameters):
            raise ValueError("VehicleCommand needs at most seven finite parameters.")
        self._ensure_command_channel(deadline)
        message = self._types["command"]()
        message.timestamp = self._clock.now_us()
        message.command = command
        for index, value in enumerate(parameters, start=1):
            setattr(message, f"param{index}", float(value))
        message.target_system = 1
        message.target_component = 1
        message.source_system = 1
        message.source_component = 1
        message.from_external = True
        self._command_acks.clear()
        self._command_publisher.publish(message)
        ack_window = min(5.0, self._remaining(deadline))
        ack_deadline = time.monotonic() + ack_window
        while True:
            ack = next((item for item in self._command_acks if item.command == command), None)
            if ack is not None:
                break
            if time.monotonic() >= ack_deadline:
                raise TimeoutError(
                    f"PX4 did not acknowledge command {command} within {ack_window:.1f} seconds; "
                    f"{self._state()}"
                )
            self._spin(deadline)
        if ack.result not in (
            self._types["ack"].VEHICLE_CMD_RESULT_ACCEPTED,
            self._types["ack"].VEHICLE_CMD_RESULT_IN_PROGRESS,
        ):
            raise RuntimeError(
                f"PX4 rejected command {command} with result {ack.result}; {self._state()}"
            )

    def _manual_message(
        self,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
        throttle: float = 0.0,
    ) -> Any:
        message = self._types["manual"]()
        message.valid = True
        message.data_source = self._types["manual"].SOURCE_MAVLINK_0
        message.roll, message.pitch, message.yaw = (
            _clamp(float(value), self._manual_input_limit)
            for value in (roll, pitch, yaw)
        )
        # Stabilized arming requires minimum throttle, below the normal flight
        # input bound. Keep positive flight input bounded as before.
        message.throttle = max(-1.0, min(self._manual_input_limit, float(throttle)))
        message.sticks_moving = any(
            abs(value) > 1e-4
            for value in (message.roll, message.pitch, message.yaw, message.throttle)
        )
        message.flaps = math.nan
        for field in ("aux1", "aux2", "aux3", "aux4", "aux5", "aux6"):
            setattr(message, field, math.nan)
        return message

    def _neutral_manual(self) -> None:
        if self._manual_stream is not None:
            self._manual_stream.update(0, self._manual_message())

    def _set_manual(
        self,
        *,
        roll: float = 0.0,
        pitch: float = 0.0,
        yaw: float = 0.0,
        throttle: float = 0.0,
    ) -> None:
        if self._manual_stream is None:
            raise RuntimeError("Manual control stream is not active.")
        self._manual_stream.update(0, self._manual_message(roll, pitch, yaw, throttle))

    def _prime(self, stream: Any, cycles: int, deadline: float) -> None:
        target = stream.cycles_sent + cycles
        while stream.cycles_sent < target:
            self._spin(deadline)

    def _ensure_manual_stream(self, deadline: float) -> None:
        if self._manual_stream is None:
            self._manual_publisher = self.node.create_publisher(
                self._types["manual"], "/fmu/in/manual_control_input", 10
            )
            self._manual_stream = self._support.ControlStream(
                self.node,
                [(self._manual_publisher, self._manual_message())],
                timestamp_source=self._clock.now_us,
            )
            self._prime(self._manual_stream, 12, deadline)
        else:
            self._neutral_manual()

    def _offboard_setpoint(
        self, position: tuple[float, float, float], yaw: float
    ) -> Any:
        message = self._types["setpoint"]()
        message.position = list(position)
        message.velocity = [math.nan] * 3
        message.acceleration = [math.nan] * 3
        message.jerk = [math.nan] * 3
        message.yaw = _wrap(yaw)
        message.yawspeed = 0.0
        return message

    def _ensure_offboard_stream(self, deadline: float) -> None:
        if self._offboard_stream is not None:
            return
        self._ensure_manual_stream(deadline)
        mode = self._types["offboard"]()
        mode.position = True
        mode_publisher = self.node.create_publisher(
            self._types["offboard"], "/fmu/in/offboard_control_mode", 10
        )
        setpoint_publisher = self.node.create_publisher(
            self._types["setpoint"], "/fmu/in/trajectory_setpoint", 10
        )
        self._offboard_publishers = [mode_publisher, setpoint_publisher]
        self._offboard_stream = self._support.ControlStream(
            self.node,
            [
                (mode_publisher, mode),
                (
                    setpoint_publisher,
                    self._offboard_setpoint(self._position_tuple(), self._held_yaw),
                ),
            ],
            timestamp_source=self._clock.now_us,
        )
        self._prime(self._offboard_stream, 22, deadline)

    def _stop_offboard(self) -> None:
        if self._offboard_stream is not None:
            self._offboard_stream.close()
            self._offboard_stream = None
        for publisher in self._offboard_publishers:
            self.node.destroy_publisher(publisher)
        self._offboard_publishers.clear()

    def stop_offboard_stream(self) -> dict[str, Any]:
        """Stop the test's own Offboard setpoints to provoke PX4's loss failsafe.

        For a ``test_kind="failsafe"`` scenario after ``set_mode("offboard")``.
        The pilot's neutral stick input keeps running. PX4's configured
        failsafe now decides the mode, so the session stops claiming one;
        observe the response with your own subscriptions while spinning the
        node, then call ``land()``, which requests Auto Land directly. Returns
        the state with ``stopped_px4_us``, the PX4 time of the stop.
        """

        self._require_active()
        if self._mode != "offboard" or self._offboard_stream is None:
            raise RuntimeError(
                "stop_offboard_stream needs the test's own Offboard stream from "
                f"set_mode('offboard'); {self._state()}"
            )
        self._stop_offboard()
        self._mode = None
        return {**self._snapshot(), "stopped_px4_us": self._clock.now_us()}

    def arm(self, timeout_seconds: float = 15) -> dict[str, Any]:
        """Enter Offboard with a stationary setpoint, then arm PX4."""

        self._require_ready()
        deadline = self._deadline(timeout_seconds)
        if (
            self._fresh(self._status_received_ns)
            and self._status.arming_state == self._types["status"].ARMING_STATE_ARMED
        ):
            return self._snapshot()
        self.set_mode("offboard", timeout_seconds=self._remaining(deadline))
        if not self._status.pre_flight_checks_pass:
            raise RuntimeError(f"PX4 pre-arm checks are not passing; {self._state()}")
        self._arm_until_confirmed(deadline)
        self._anchor_origin_at_arming()
        return self._snapshot()

    def set_mode(self, mode: str, timeout_seconds: float = 15) -> dict[str, Any]:
        """Prime the required control stream and confirm the actual PX4 mode."""

        self._require_ready()
        if mode not in self._mode_states:
            raise ValueError(f"Unsupported PX4 mode {mode!r}.")
        deadline = self._deadline(timeout_seconds)
        self._ensure_manual_stream(deadline)
        restore_offboard = mode != "offboard" and getattr(self, "_offboard_stream", None) is not None
        if mode == "offboard":
            self._ensure_offboard_stream(deadline)
        else:
            self._neutral_manual()
            self._prime(self._manual_stream, 12, deadline)
        expected = getattr(self._types["status"], self._mode_states[mode])
        def confirmed() -> bool:
            return self._fresh(self._status_received_ns) and self._status.nav_state == expected

        try:
            if not confirmed():
                for _ in range(2):
                    try:
                        self._command(
                            self._types["command"].VEHICLE_CMD_DO_SET_MODE,
                            (1.0, self._mode_params[mode]),
                            deadline,
                        )
                        break
                    except TimeoutError:
                        if confirmed():
                            break
                else:
                    if restore_offboard:
                        # Keep Offboard healthy if DDS lost both mode commands.
                        raise TimeoutError(
                            f"PX4 did not acknowledge {mode} mode; {self._state()}"
                        )
            if restore_offboard:
                # Request the manual mode before removing Offboard's heartbeat;
                # otherwise its loss failsafe can take over during DDS discovery.
                self._stop_offboard()
            if not confirmed():
                self._wait_state(
                    lambda status: status.nav_state == expected, deadline, f"{mode} mode"
                )
        except Exception:
            if restore_offboard:
                self._ensure_offboard_stream(self._deadline(5))
            raise
        self._mode = mode
        return self._snapshot()

    def _vertical_stick(self, up_velocity: float) -> float:
        """Return the Position-mode throttle stick that requests up_velocity.

        PX4 ignores sticks inside the hold deadzone and applies expo, so a
        linear velocity/3 mapping requests about a quarter of the intended
        climb and nothing below 0.3 m/s; the vehicle then creeps toward the
        target. Invert that shaping so the requested speed is what PX4 flies.
        """

        if abs(up_velocity) < 1e-3:
            return 0.0
        maximum = (
            self._vertical_speed_max_up if up_velocity > 0 else self._vertical_speed_max_down
        )
        fraction = min(1.0, abs(up_velocity) / maximum)
        # Solve (1 - e) u + e u^3 = fraction; the left side is monotonic on [0, 1].
        e = self._vertical_expo
        shaped = fraction
        for _ in range(8):
            error = (1.0 - e) * shaped + e * shaped**3 - fraction
            shaped = min(1.0, max(0.0, shaped - error / ((1.0 - e) + 3.0 * e * shaped**2)))
        stick = self._hold_deadzone + shaped * (1.0 - self._hold_deadzone)
        return math.copysign(stick, up_velocity)

    def _control(
        self, target: tuple[float, float, float], yaw: float, speed_mps: float
    ) -> None:
        sample = self._position
        current = self._position_tuple()
        delta = tuple(goal - actual for goal, actual in zip(target, current))
        distance = math.sqrt(sum(value * value for value in delta))
        if self._mode == "offboard":
            if self._offboard_stream is None:
                raise RuntimeError(
                    "The application owns Offboard setpoints after offboard_handover(); "
                    "switch back with set_mode() before test-owned moves."
                )
            self._offboard_stream.update(1, self._offboard_setpoint(target, yaw))
            return
        heading = float(sample.heading)
        yaw_input = _clamp(1.2 * _wrap(yaw - heading), 0.35)
        if self._mode == "position":
            speed = min(speed_mps, math.sqrt(2.0 * max(distance - 0.08, 0.0)))
            north_velocity = delta[0] * speed / distance if distance > 1e-6 else 0.0
            east_velocity = delta[1] * speed / distance if distance > 1e-6 else 0.0
            up_velocity = -delta[2] * speed / distance if distance > 1e-6 else 0.0
            forward = north_velocity * math.cos(heading) + east_velocity * math.sin(
                heading
            )
            right = -north_velocity * math.sin(heading) + east_velocity * math.cos(
                heading
            )
            self._set_manual(
                roll=right / 3.0,
                pitch=forward / 3.0,
                yaw=yaw_input,
                throttle=self._vertical_stick(up_velocity),
            )
            return
        vx, vy, vz = float(sample.vx), float(sample.vy), float(sample.vz)
        horizontal = math.hypot(delta[0], delta[1])
        desired_speed = min(speed_mps, math.sqrt(2.0 * max(horizontal - 0.08, 0.0)))
        desired_north = (
            delta[0] * desired_speed / horizontal if horizontal > 1e-6 else 0.0
        )
        desired_east = (
            delta[1] * desired_speed / horizontal if horizontal > 1e-6 else 0.0
        )
        north_accel = _clamp(2.0 * (desired_north - vx), 1.0)
        east_accel = _clamp(2.0 * (desired_east - vy), 1.0)
        magnitude = math.hypot(north_accel, east_accel)
        if magnitude > 1.0:
            north_accel /= magnitude
            east_accel /= magnitude
        forward_accel = north_accel * math.cos(heading) + east_accel * math.sin(heading)
        right_accel = -north_accel * math.sin(heading) + east_accel * math.cos(heading)
        # Altitude keeps height when centered; Stabilized needs this vertical loop continuously.
        throttle = _clamp(1.4 * (current[2] - target[2]) + 0.6 * vz, 0.5)
        stick_accel = 9.81 * math.tan(math.radians(35))
        self._set_manual(
            roll=right_accel / stick_accel,
            pitch=forward_accel / stick_accel,
            yaw=yaw_input,
            throttle=throttle,
        )

    def _navigate(
        self,
        points: Sequence[tuple[float, float, float]],
        yaws: Sequence[float],
        *,
        speed_mps: float,
        tolerance_m: float,
        deadline: float,
    ) -> dict[str, Any]:
        if not math.isfinite(speed_mps) or speed_mps <= 0:
            raise ValueError("speed_mps must be positive and finite.")
        if not math.isfinite(tolerance_m) or tolerance_m <= 0:
            raise ValueError("tolerance_m must be positive and finite.")
        lengths = _route_lengths(points)
        total = lengths[-1]
        progress = 0.0
        max_error = 0.0
        started = time.monotonic()
        last_progress_m = 0.0
        last_progress_at = started
        last_position_ns = self._position_received_ns
        settled_since: float | None = None
        try:
            while time.monotonic() < deadline:
                self._require_active(points[-1])
                try:
                    sample = self._next_position(last_position_ns, deadline)
                except TimeoutError as exc:
                    raise TimeoutError(
                        f"Flight path did not settle before deadline; "
                        f"{self._state(points[-1], progress)}, length_m={total}, "
                        f"maximum_cross_track_error_m={max_error}"
                    ) from exc
                last_position_ns = self._position_received_ns
                current = self._position_tuple()
                lookahead = max(tolerance_m, min(0.7, speed_mps * 0.6))
                projected, cross_track = _project_progress(
                    current,
                    points,
                    lengths,
                    max(0.0, progress - tolerance_m),
                    min(total, progress + lookahead + tolerance_m),
                )
                if cross_track <= max(2.0 * tolerance_m, 0.4):
                    progress = max(progress, projected)
                max_error = max(max_error, cross_track)
                scheduled = min(total, speed_mps * (time.monotonic() - started))
                target_progress = min(total, scheduled, progress + lookahead)
                if self._mode == "stabilized" and points[0][2] - points[-1][2] >= 0.5:
                    # The takeoff ramp can leave the vehicle climbing quickly.
                    # Lead that climb so the new path does not command a descent.
                    target_progress = min(total, progress + max(lookahead, 0.7))
                target, yaw = _route_pose(points, yaws, lengths, target_progress)
                remaining = max(0.0, total - progress)
                local_speed = min(
                    speed_mps, math.sqrt(2.0 * max(remaining - tolerance_m * 0.5, 0.0))
                )
                if target_progress >= total - 1e-6:
                    # Route progress can finish while cross-track error remains.
                    # Keep position control active until the endpoint settles.
                    endpoint_distance = _distance(current, points[-1])
                    local_speed = min(
                        speed_mps,
                        max(
                            local_speed,
                            math.sqrt(2.0 * max(endpoint_distance - tolerance_m * 0.5, 0.0)),
                        ),
                    )
                self._control(target, yaw, local_speed)
                endpoint_error = _distance(current, points[-1])
                velocity = math.sqrt(
                    sample.vx * sample.vx
                    + sample.vy * sample.vy
                    + sample.vz * sample.vz
                )
                now = time.monotonic()
                if progress >= last_progress_m + 0.1:
                    last_progress_m = progress
                    last_progress_at = now
                elif (
                    now - last_progress_at >= 12.0
                    and progress < total - tolerance_m
                    and endpoint_error > max(tolerance_m, 0.4)
                ):
                    raise TimeoutError(
                        f"Flight path stalled for {now - last_progress_at:.1f}s; "
                        f"{self._state(points[-1], progress)}, length_m={total:.2f}, "
                        f"endpoint_error_m={endpoint_error:.2f}, "
                        f"speed_mps={velocity:.2f}, cross_track_error_m={cross_track:.2f}"
                    )
                yaw_error = abs(_wrap(yaws[-1] - sample.heading))
                settled = (
                    target_progress >= total - 1e-6
                    and progress >= total - tolerance_m
                    and endpoint_error <= tolerance_m
                    and velocity <= 0.12
                    and yaw_error <= math.radians(10)
                )
                if settled:
                    settled_since = settled_since or time.monotonic()
                    if time.monotonic() - settled_since >= 0.5:
                        self._held_yaw = yaws[-1]
                        if self._mode != "offboard":
                            self._neutral_manual()
                        return {
                            **self._snapshot(),
                            "progress_m": progress,
                            "path_length_m": total,
                            "maximum_cross_track_error_m": max_error,
                            "endpoint_error_m": endpoint_error,
                            "duration_seconds": time.monotonic() - started,
                        }
                else:
                    settled_since = None
            raise TimeoutError(
                f"Flight path did not settle before deadline; {self._state(points[-1], progress)}, "
                f"length_m={total}, maximum_cross_track_error_m={max_error}"
            )
        except Exception:
            self._neutral_manual()
            raise

    def goto(
        self,
        pose: Pose,
        *,
        speed_mps: float = 0.7,
        tolerance_m: float = 0.25,
        timeout_seconds: float = 30,
    ) -> dict[str, Any]:
        """Reach one launch-relative pose and remain settled for 0.5 seconds."""

        self._require_active()
        deadline = self._deadline(timeout_seconds)
        target = self._absolute(pose)
        yaw = float(self._position.heading) if pose.yaw_rad is None else pose.yaw_rad
        start = self._position_tuple()
        if _distance(start, target) <= 1e-6:
            if abs(_wrap(yaw - self._position.heading)) > math.radians(5):
                self.turn_to(yaw, timeout_seconds=self._remaining(deadline))
            return self._hold(target, yaw, 0.5, deadline)
        return self._navigate(
            [start, target],
            [float(self._position.heading), yaw],
            speed_mps=speed_mps,
            tolerance_m=tolerance_m,
            deadline=deadline,
        )

    def follow_path(
        self,
        points: Sequence[Pose],
        *,
        speed_mps: float = 0.7,
        tolerance_m: float = 0.35,
        timeout_seconds: float = 60,
    ) -> dict[str, Any]:
        """Track an ordered geometric path without dwelling at its vertices."""

        self._require_active()
        if len(points) < 2:
            raise ValueError(
                "follow_path needs at least two poses; use goto for one pose."
            )
        deadline = self._deadline(timeout_seconds)
        absolute = [self._absolute(pose) for pose in points]
        yaws: list[float] = []
        last_yaw = float(self._position.heading)
        for pose in points:
            if pose.yaw_rad is not None:
                last_yaw = pose.yaw_rad
            yaws.append(last_yaw)
        _route_lengths(absolute)
        if _distance(self._position_tuple(), absolute[0]) > tolerance_m:
            approach = Pose(
                points[0].north_m, points[0].east_m, points[0].up_m, points[0].yaw_rad
            )
            self.goto(
                approach,
                speed_mps=speed_mps,
                tolerance_m=tolerance_m,
                timeout_seconds=self._remaining(deadline),
            )
        return self._navigate(
            absolute,
            yaws,
            speed_mps=speed_mps,
            tolerance_m=tolerance_m,
            deadline=deadline,
        )

    def _manual_takeoff_until_liftoff(self, deadline: float) -> float:
        """Ramp bounded climb input until fresh position data confirms ascent."""

        try:
            self._require_active()
            input_limit = (
                self._stabilized_takeoff_input_limit
                if self._mode == "stabilized"
                else self._manual_input_limit
            )
            start_z = float(self._position.z)
            last_position_ns = self._position_received_ns
            started = time.monotonic()
            while time.monotonic() < deadline:
                sample = self._next_position(last_position_ns, deadline)
                last_position_ns = self._position_received_ns
                climbed_m = start_z - float(sample.z)
                if climbed_m >= self._manual_takeoff_liftoff_m:
                    return climbed_m
                ramp = min(
                    1.0,
                    max(0.0, (time.monotonic() - started) / self._manual_takeoff_ramp_seconds),
                )
                self._set_manual(throttle=ramp * input_limit)
            raise TimeoutError(
                f"PX4 position did not confirm liftoff before deadline; {self._state()}"
            )
        except Exception:
            # Keep the manual stream alive and neutral while the test inspects the failure.
            self._neutral_manual()
            raise

    def takeoff(
        self,
        up_m: float,
        *,
        speed_mps: float = 0.7,
        timeout_seconds: float | None = None,
        mode: str | None = None,
    ) -> dict[str, Any]:
        """Arm if necessary, then climb relative to wait_ready in the selected mode."""

        if not math.isfinite(up_m) or up_m <= 0:
            raise ValueError("takeoff up_m must be positive and finite.")
        if mode is not None and mode not in self._mode_states:
            raise ValueError(f"Unsupported PX4 mode {mode!r}.")
        if timeout_seconds is None:
            # Manual-mode climbs in this SITL model can be much slower than the
            # requested speed. Scale the default with height; explicit limits win.
            timeout_seconds = (
                max(35.0, 20.0 + 12.0 * up_m)
                if (mode or self._mode) in {"position", "altitude", "stabilized"}
                else 35.0
            )
        deadline = self._deadline(timeout_seconds)
        if mode is None:
            if (
                self._status is None
                or self._status.arming_state != self._types["status"].ARMING_STATE_ARMED
            ):
                self.arm(timeout_seconds=self._remaining(deadline))
        else:
            status_type = self._types["status"]
            status_fresh = (
                self._status is not None
                and self._fresh(self._status_received_ns)
            )
            already_armed = (
                status_fresh
                and self._status.arming_state == status_type.ARMING_STATE_ARMED
            )
            if not status_fresh:
                raise RuntimeError(f"PX4 status is stale before mode selection; {self._state()}")
            self.set_mode(mode, timeout_seconds=self._remaining(deadline))
            if not already_armed:
                try:
                    if mode == "stabilized":
                        self._arming_stabilized = True
                        self._set_manual(throttle=-1.0)
                        self._prime(self._manual_stream, 12, deadline)
                    self._wait_preflight_checks(deadline)
                    self._arm_until_confirmed(deadline)
                except Exception:
                    self._neutral_manual()
                    raise
                finally:
                    self._arming_stabilized = False
                self._anchor_origin_at_arming()
            if mode in {"position", "altitude", "stabilized"}:
                self._manual_takeoff_until_liftoff(deadline)
        try:
            return self.goto(
                Pose(0.0, 0.0, up_m),
                speed_mps=speed_mps,
                tolerance_m=0.1 if (mode or self._mode) == "stabilized" else 0.25,
                timeout_seconds=self._remaining(deadline),
            )
        except TimeoutError as exc:
            raise TimeoutError(f"{self._takeoff_shortfall(up_m)}; {exc}") from exc

    def _takeoff_shortfall(self, up_m: float) -> str:
        """Say how far a timed-out takeoff got, so tuning starts from the altitude gap."""

        if self._origin is None or self._position is None:
            return f"Takeoff to {up_m:.2f} m did not settle"
        reached_m = self._origin[2] - float(self._position.z)
        climb_mps = -float(getattr(self._position, "vz", math.nan))
        return (
            f"Takeoff reached {reached_m:.2f} m of {up_m:.2f} m "
            f"({up_m - reached_m:.2f} m short, climbing {climb_mps:.2f} m/s) in {self._mode} mode. "
            "A near-zero climb below the target means the vehicle cannot sustain the "
            "commanded climb; check the model's thrust and MPC_THR_HOVER before raising the timeout"
        )

    def _hold(
        self,
        target: tuple[float, float, float],
        yaw: float,
        duration_seconds: float,
        deadline: float,
    ) -> dict[str, Any]:
        # Count the hold in PX4 time, the clock test assertions use; Gazebo can
        # run slower than real time, so a wall-clock hold comes up short.
        started = time.monotonic()
        start_us = self._position_timestamp_us()
        last_ns = self._position_received_ns
        maximum_drift = 0.0
        elapsed = 0.0
        try:
            while elapsed < duration_seconds:
                self._require_active(target)
                self._next_position(last_ns, deadline)
                last_ns = self._position_received_ns
                self._control(target, yaw, 0.0)
                maximum_drift = max(
                    maximum_drift, _distance(self._position_tuple(), target)
                )
                now_us = self._position_timestamp_us()
                elapsed = (
                    (now_us - start_us) / 1e6
                    if start_us and now_us
                    else time.monotonic() - started
                )
                if elapsed < duration_seconds and time.monotonic() >= deadline:
                    raise TimeoutError(f"Hold timed out; {self._state(target)}")
            self._held_yaw = yaw
            if self._mode != "offboard":
                self._neutral_manual()
            return {
                **self._snapshot(),
                "maximum_drift_m": maximum_drift,
                "duration_seconds": elapsed,
                "wall_seconds": time.monotonic() - started,
            }
        except Exception:
            self._neutral_manual()
            raise

    def turn_to(
        self,
        yaw_rad: float,
        *,
        timeout_seconds: float = 15,
        tolerance_rad: float = math.radians(5),
    ) -> dict[str, Any]:
        self._require_active()
        if (
            not math.isfinite(yaw_rad)
            or not math.isfinite(tolerance_rad)
            or tolerance_rad <= 0
        ):
            raise ValueError(
                "yaw_rad and tolerance_rad must be finite; tolerance_rad must be positive."
            )
        deadline = self._deadline(timeout_seconds)
        target = self._position_tuple()
        settled_since: float | None = None
        last_ns = self._position_received_ns
        try:
            while time.monotonic() < deadline:
                self._next_position(last_ns, deadline)
                last_ns = self._position_received_ns
                self._control(target, yaw_rad, 0.0)
                if abs(_wrap(yaw_rad - self._position.heading)) <= tolerance_rad:
                    settled_since = settled_since or time.monotonic()
                    if time.monotonic() - settled_since >= 0.5:
                        self._held_yaw = yaw_rad
                        if self._mode != "offboard":
                            self._neutral_manual()
                        return self._snapshot()
                else:
                    settled_since = None
            raise TimeoutError(
                f"Yaw did not settle before deadline; {self._state(target)}"
            )
        except Exception:
            self._neutral_manual()
            raise

    def hover(
        self, duration_seconds: float, *, timeout_seconds: float | None = None
    ) -> dict[str, Any]:
        """Hold current pose and report drift; the scenario sets its pass limit.

        ``duration_seconds`` counts PX4 time from local-position timestamps, so
        the hold lasts as long in the recorded telemetry even when Gazebo runs
        slower than real time. ``timeout_seconds`` is a wall-clock bound and
        defaults to twice the duration plus 5 s.
        """

        self._require_active()
        if not math.isfinite(duration_seconds) or duration_seconds <= 0:
            raise ValueError("duration_seconds must be positive and finite.")
        deadline = self._deadline(
            timeout_seconds if timeout_seconds is not None else 2 * duration_seconds + 5
        )
        return self._hold(
            self._position_tuple(),
            float(self._position.heading),
            duration_seconds,
            deadline,
        )

    def _wait_application_offboard(self, deadline: float) -> None:
        """Wait until the application has streamed OffboardControlMode for about a second."""

        stream = getattr(self, "_application_offboard", None)
        if stream is None:
            stream = self._application_offboard = {"first": None, "last": None}

            def record(_message: Any) -> None:
                now = time.monotonic()
                if stream["last"] is None or now - stream["last"] > 0.5:
                    stream["first"] = now
                stream["last"] = now

            self._subscriptions.append(
                self.node.create_subscription(
                    self._types["offboard"], "/fmu/in/offboard_control_mode",
                    # Best effort and volatile, so any application publisher matches.
                    record, self._rclpy.qos.qos_profile_sensor_data,
                )
            )
        started = time.monotonic()
        while time.monotonic() < deadline:
            now = time.monotonic()
            if (
                stream["last"] is not None
                and now - stream["last"] <= 0.5
                and now - stream["first"] >= self._application_prime_seconds
            ):
                return
            self._spin(deadline)
        self._neutral_manual()
        waited = time.monotonic() - started
        publishers = self.node.count_publishers("/fmu/in/offboard_control_mode")
        if stream["last"] is None:
            detail = "never published OffboardControlMode"
        else:
            detail = f"stopped publishing OffboardControlMode {time.monotonic() - stream['last']:.1f} s ago"
        raise TimeoutError(
            f"Within {waited:.0f} s, the application {detail} on /fmu/in/offboard_control_mode "
            f"({publishers} publisher(s)), so the pilot cannot switch to Offboard. "
            "Check the application's own readiness conditions in its log; PX4 was "
            f"hovering in {self._mode} mode; {self._state()}"
        )

    def offboard_handover(
        self,
        until: Callable[[Any, Any], bool],
        *,
        timeout_seconds: float,
        on_sample: Callable[[Any, Any], None] | None = None,
        return_mode: str = "position",
        stream_timeout_seconds: float = 15.0,
    ) -> dict[str, Any]:
        """Let an application fly in Offboard, as a pilot would, then take control back.

        The application streams OffboardControlMode and setpoints; this
        session publishes none. It waits until that stream has run for about a
        second, raising with the publisher count if it has not started within
        stream_timeout_seconds (part of timeout_seconds), then
        switches PX4 to Offboard, keeps the
        pilot's neutral stick input flowing, and calls on_sample(position,
        status) for every fresh local-position sample. When until(position,
        status) returns true, it switches PX4 to return_mode. PX4 leaving
        Offboard, a failsafe, or the timeout raises. Keep both callbacks cheap:
        this loop also keeps the pilot input alive, and a pause of more than
        about half a second can trigger PX4's manual-control-loss failsafe.
        The result reports priming_to_offboard_seconds, the PX4 timestamp of
        Offboard entry, offboard_seconds, and return_seconds for checkpoint
        budgets, so tests never need to command modes themselves.
        Record samples and analyze them after land(). For a timed hold, feed
        sim_bringup.checks.HoldMonitor from on_sample once the vehicle arrives,
        and pass its done flag as until; the hold ends its duration after arrival.
        """

        if self._offboard_stream is not None:
            raise RuntimeError(
                "This session already publishes Offboard setpoints; use set_mode('offboard') "
                "for test-owned control or offboard_handover() for application control, not both."
            )
        if not math.isfinite(stream_timeout_seconds) or stream_timeout_seconds <= 0:
            raise ValueError("stream_timeout_seconds must be a positive number of seconds.")
        if return_mode not in self._mode_states or return_mode == "offboard":
            raise ValueError(f"Unsupported return mode {return_mode!r}.")
        self._require_active()
        deadline = self._deadline(timeout_seconds)
        self._ensure_manual_stream(deadline)
        self._neutral_manual()
        offboard = self._types["status"].NAVIGATION_STATE_OFFBOARD
        if self._status.nav_state != offboard:
            self._wait_application_offboard(
                min(deadline, time.monotonic() + stream_timeout_seconds)
            )
            try:
                self._command(
                    self._types["command"].VEHICLE_CMD_DO_SET_MODE,
                    (1.0, self._mode_params["offboard"]),
                    deadline,
                )
            except RuntimeError as exc:
                raise RuntimeError(
                    "PX4 refused Offboard. The application must stream OffboardControlMode "
                    f"and setpoints for about a second before the switch; {exc}"
                ) from exc
            self._wait_state(lambda status: status.nav_state == offboard, deadline, "offboard mode")
        self._mode = "offboard"
        started = time.monotonic()
        stream = getattr(self, "_application_offboard", None)
        priming_to_offboard = (
            started - stream["first"] if stream and stream.get("first") is not None else None
        )
        entry_timestamp_us = int(getattr(self._status, "timestamp", 0) or 0)
        samples = 0
        last_ns = self._position_received_ns
        try:
            while True:
                self._require_active()
                self._next_position(last_ns, deadline)
                last_ns = self._position_received_ns
                samples += 1
                if on_sample is not None:
                    on_sample(self._position, self._status)
                if until(self._position, self._status):
                    break
        except TimeoutError as exc:
            raise TimeoutError(
                f"Application Offboard phase did not finish within {timeout_seconds:g} s; {exc}"
            ) from exc
        offboard_seconds = time.monotonic() - started
        returning = time.monotonic()
        self.set_mode(return_mode, timeout_seconds=max(5.0, self._remaining(deadline)))
        return {
            **self._snapshot(),
            "offboard_seconds": offboard_seconds,
            "samples": samples,
            # Time from the application's first Offboard heartbeat to PX4 confirming Offboard.
            "priming_to_offboard_seconds": priming_to_offboard,
            "offboard_entry_timestamp_us": entry_timestamp_us,
            # Time from until() becoming true to PX4 confirming return_mode.
            "return_seconds": time.monotonic() - returning,
        }

    def _approach_landing(self, deadline: float) -> None:
        """Descend under session control to just above the floor before Auto Land.

        Without a distance sensor, PX4 Auto Land keeps its full descent speed
        down to the floor. From a few metres the Dev drone touches down at
        over 1 m/s, bounces, and the land detector does not settle within
        a normal landing budget.
        """

        test_owned = self._mode == "position" or (
            self._mode == "offboard" and self._offboard_stream is not None
        )
        if self._px4_failsafe():
            # PX4 owns the vehicle during a failsafe and refuses session control.
            return
        if (
            not test_owned
            or getattr(self, "_origin", None) is None
            or getattr(self, "_position", None) is None
            or not self._valid_position()
        ):
            return
        x, y, z = self._position_tuple()
        if self._origin[2] - z <= self._landing_approach_m + 0.3:
            return
        self.goto(
            Pose(x - self._origin[0], y - self._origin[1], self._landing_approach_m),
            speed_mps=0.7,
            tolerance_m=0.35,
            timeout_seconds=self._remaining(deadline),
        )

    def _px4_failsafe(self) -> bool:
        status = getattr(self, "_status", None)
        return bool(
            status is not None
            and self._fresh(self._status_received_ns)
            and getattr(status, "failsafe", False)
        )

    def land(self, timeout_seconds: float = 45) -> dict[str, Any]:
        """Descend to 1 m in the current test-owned mode, then use PX4 Auto Land.

        Waits for landed and disarmed telemetry. A vehicle that is already low,
        in a mode this session does not control, or in a PX4 failsafe goes
        straight to Auto Land.
        """

        self._require_ready()
        deadline = self._deadline(timeout_seconds)
        status_type = self._types["status"]
        if (
            self._fresh(self._status_received_ns)
            and self._status.arming_state == status_type.ARMING_STATE_DISARMED
        ):
            if (
                self._land is not None
                and self._fresh(self._land_received_ns)
                and self._land.landed
            ):
                return {**self._snapshot(), "landed": True, "disarmed": True}
            raise RuntimeError(
                f"PX4 is disarmed without fresh landed evidence; {self._state()}"
            )
        if self._mode in {"altitude", "stabilized"} and not self._px4_failsafe():
            self.set_mode("position", timeout_seconds=self._remaining(deadline))
        self._approach_landing(deadline)
        self._neutral_manual()
        if self._manual_stream is not None:
            self._prime(self._manual_stream, 12, deadline)
            # PX4 treats even centered manual samples as pilot takeover after
            # Auto Land starts, so stop the stream before requesting Land.
            self._stop_manual()
        observation_deadline = deadline
        missing_land_ack = False
        try:
            self._command(self._types["command"].VEHICLE_CMD_NAV_LAND, (), deadline)
        except TimeoutError:
            # PX4 can enter Auto Land even when its command acknowledgement is
            # lost. Accept only a fresh observed transition, never the send alone.
            missing_land_ack = True
            observation_deadline = min(deadline, time.monotonic() + 5.0)
        def landed_or_landing(status: Any) -> bool:
            return (
                status.nav_state == status_type.NAVIGATION_STATE_AUTO_LAND
                or (
                    status.arming_state == status_type.ARMING_STATE_DISARMED
                    and self._land is not None
                    and self._fresh(self._land_received_ns)
                    and self._land.landed
                )
            )

        try:
            self._wait_state(landed_or_landing, observation_deadline, "Auto Land")
        except TimeoutError:
            if not missing_land_ack:
                raise
            # A recovered manual takeover can also lose NAV_LAND entirely.
            # Request Auto Land once by mode, then still require PX4 telemetry.
            try:
                self._command(
                    self._types["command"].VEHICLE_CMD_DO_SET_MODE,
                    (1.0, 4.0, 6.0),
                    deadline,
                )
            except TimeoutError:
                pass
            self._wait_state(landed_or_landing, deadline, "Auto Land")
        self._mode = None
        self._stop_offboard()
        while time.monotonic() < deadline:
            landed = (
                self._land is not None
                and self._fresh(self._land_received_ns)
                and self._land.landed
            )
            if (
                landed
                and self._fresh(self._status_received_ns)
                and self._status.arming_state == status_type.ARMING_STATE_DISARMED
            ):
                self._stop_manual()
                return {**self._snapshot(), "landed": True, "disarmed": True}
            self._spin(deadline)
        raise TimeoutError(f"PX4 did not confirm touchdown and disarm; {self._state()}")

    def _stop_manual(self) -> None:
        if self._manual_stream is not None:
            self._neutral_manual()
            self._manual_stream.close()
            self._manual_stream = None
        if self._manual_publisher is not None:
            self.node.destroy_publisher(self._manual_publisher)
            self._manual_publisher = None

    def close(self) -> None:
        """Stop helper-owned streams; landing remains an explicit scenario action."""

        if self._closed:
            return
        self._closed = True
        self._stop_offboard()
        self._stop_manual()
        if getattr(self, "_command_publisher", None) is not None:
            self.node.destroy_publisher(self._command_publisher)
            self._command_publisher = None
        for subscription in self._subscriptions:
            self.node.destroy_subscription(subscription)
        self._subscriptions.clear()
