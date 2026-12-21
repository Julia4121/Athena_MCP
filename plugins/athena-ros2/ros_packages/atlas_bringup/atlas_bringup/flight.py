"""One PX4 flight session for Gazebo tests, the AAA replay and AAA flights.

``FlightSession`` acts as the pilot over ROS 2. It owns a background executor
and a 20 Hz steady-clock timer that always sends the joystick stream (and
Atlas's own Offboard stream when Atlas flies in Offboard). Flight actions block
and poll on the caller's thread while the executor services ROS callbacks.

The safety rules come from a ``FlightPolicy``: ``FlightPolicy.AAA`` (the
default, for AAA flights and their Gazebo replays) or ``FlightPolicy.open()``
(simulation-only Gazebo tests, no geofence or limits). A feature publishes
to PX4 directly; the session's ``FeatureGuard`` watches what it sends and,
when the feature breaks a rule, stops it and takes over.
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque
from collections.abc import Callable, Iterable, Sequence
from pathlib import Path
from typing import Any, ClassVar

from .feature_guard import (
    ATLAS_COMPONENT_ID,
    COMMAND_TOPICS,
    FORCE_ARM_DISARM_MAGIC,
    FEATURE_PRIMING_MESSAGES,
    FEATURE_PRIMING_SECONDS,
    FEATURE_REQUEST_TOPIC,
    FEATURE_MODES,
    FeatureGuard,
    FeaturePhaseState,
    FeatureRegion,
    GuardState,
    NAV_STATE_MODES,
    allowed_feature_modes,
    count_totals,
    permitted_px4_modes,
    measured_violation,
)
from .fence import FenceArea
from .flight_policy import FlightPolicy
from .flight_px4 import (
    MANUAL_MODES,
    MODE_PARAMS,
    FlightMode,
    Pose,
    body_velocity,
    clamp,
    estimate_path_budget,
    launch_altitude_above_home,
    manual_message,
    mode_confirmed,
    pose_from_forward_right,
    position_setpoint,
    project_progress,
    route_lengths,
    route_pose,
    valid_position,
    vertical_stick,
    within_target_tolerance,
    wrap,
)
from .px4_topics import ATHENA_TOOL_COMPONENT_ID, px4_topic_for_message

__all__ = [
    "FEATURE_MODES",
    "FEATURE_REQUEST_TOPIC",
    "FeatureRegion",
    "FlightMode",
    "FlightPolicy",
    "FlightSession",
    "Pose",
    "estimate_path_budget",
    "pose_from_forward_right",
]

# Kept for existing callers; the shared helpers live in flight_px4.
_clamp = clamp
_wrap = wrap
_body_velocity = body_velocity
_launch_altitude_above_home = launch_altitude_above_home

# A feature phase's measured position may not be heading out of the envelope this far ahead.
FEATURE_BRAKING_SECONDS = 0.5
# A feature_phase step budget adds this to its duration for priming and return.
FEATURE_HANDOVER_SECONDS = 15.0
# Without Offboard priming or a flight command by then, the feature phase fails.
FEATURE_START_TIMEOUT_SECONDS = 15.0
# After a takeover Atlas leaves PX4 in these modes; it selects Position from any other.
_TAKEOVER_MODES = frozenset({"offboard", "position", "hold", "land", "precland"})
# PX4 may still be switching to the mode the feature requested when Atlas takes
# over, so Atlas watches the mode this long and resends Position at most this often.
TAKEOVER_WATCH_SECONDS = 3.0
TAKEOVER_COMMAND_INTERVAL_SECONDS = 0.75


class FlightSession:
    """Own one joystick stream and, when selected, one Offboard stream.

    Typical Gazebo test::

        with FlightSession(node, policy=FlightPolicy.open()) as flight:
            flight.wait_ready()
            flight.takeoff(2.0, mode="position")
            flight.goto(Pose(1.0, 0.0, 2.0))
            flight.land()

    At AAA the safety pilot arms and Atlas's runner confirms it before
    ``start()``. In the AAA replay, ``arm()`` stands in for the pilot.
    """

    RATE_HZ = 20
    SITL_JOYSTICK_TIMESTAMP_GRACE_SECONDS = 0.1
    MAX_STICK = 0.5
    POSITION_STICK_MIN = 0.14
    POSITION_ERROR_DEADBAND_M = 0.05
    POSITION_HEIGHT_DEADBAND_M = 0.08
    POSITION_HEIGHT_RECOVERY_M = 0.25
    POSITION_HEIGHT_DRIFT_SECONDS = 1.5
    POSITION_HEIGHT_RECOVERY_SPEED_MPS = 0.15
    POSITION_HEIGHT_PULSE_SECONDS = 2.0
    POSITION_HEIGHT_RETRY_SECONDS = 5.0
    ALTITUDE_HEIGHT_RECOVERY_M = 0.20
    ALTITUDE_HEIGHT_PULSE_STICK = 0.24
    ALTITUDE_HEIGHT_PULSE_SECONDS = 0.55
    ALTITUDE_HEIGHT_RETRY_SECONDS = 1.8
    POSITION_STICK_SLEW_PER_S = 0.7
    MAX_POSITION_THROTTLE = 0.35
    MIN_STABILIZED_THROTTLE = -0.15
    MAX_STABILIZED_THROTTLE = 0.05
    STABILIZED_MIN_THRUST = 0.08
    STABILIZED_TRIM_LIMIT = 0.008
    STABILIZED_TRIM_GAIN = 0.04
    # PX4's default MPC_THR_HOVER, used for Stabilized under the Open policy without a calibration.
    DEFAULT_HOVER_THRUST_MPC = 0.5
    HOLD_SETTLED_HORIZONTAL_SPEED_MPS = 0.10
    HOLD_SETTLED_VERTICAL_SPEED_MPS = 0.15
    STABILIZED_ENTRY_MAX_VERTICAL_SPEED_MPS = 0.20
    STABILIZED_ENTRY_MAX_HEIGHT_DRIFT_M = 0.15
    LAND_RETRY_SECONDS = 0.2
    # Height above launch where land() hands over to PX4 Auto Land. Without a
    # distance sensor, Auto Land keeps its full descent speed to the floor.
    LANDING_APPROACH_M = 1.0
    # The AAA policy's limits, for callers that validate plans before flying.
    MAX_SPEED_MPS = FlightPolicy.AAA.max_speed_mps
    MAX_UP_M = FlightPolicy.AAA.max_up_m
    MAX_HORIZONTAL_M = FlightPolicy.AAA.max_horizontal_m
    ARM_TIMEOUT_SECONDS = 8.0
    # A manual stick pulse can keep drifting after neutral; reserve this much travel.
    STICK_BRAKING_SECONDS = 1.0
    # Stick takeoff: ramp to the stick limit over this time, until this climb.
    STICK_TAKEOFF_RAMP_SECONDS = 1.0
    STICK_TAKEOFF_LIFTOFF_M = 0.7
    STABILIZED_TAKEOFF_LIFTOFF_M = 0.15
    STABILIZED_LIFTOFF_DAMPING = 0.4
    TAKEOFF_THROTTLE_BLEND_SECONDS = 0.35
    TAKEOFF_CLIMB_LEAD_SECONDS = 1.25
    # A native takeoff has settled once the height stays within this band for
    # this long: PX4's 0.02 m/s final approach at AAA leaves it, the
    # 0.007 m/s drift of an AAA Position hover does not.
    TAKEOFF_SETTLED_BAND_M = 0.02
    TAKEOFF_SETTLED_SECONDS = 1.5
    TAKEOFF_SETTLED_SPEED_MPS = 0.05
    STICK_TAKEOFF_RELEASE_MARGIN_M = 0.10
    STICK_TAKEOFF_MIN_RELEASE_TOLERANCE_M = 0.10
    _MODE_PARAMS: ClassVar[dict[str, float]] = MODE_PARAMS

    # Defaults, so a partly built session (as in unit tests) reads sensible values.
    policy: FlightPolicy = FlightPolicy.AAA
    fence: FenceArea | None = None
    launch_heading_rad: float | None = None
    _simulation = False
    _guard: FeatureGuard | None = None
    _phase: FeaturePhaseState | None = None
    _origin: tuple[float, float, float] | None = None
    _origin_source: str | None = None
    _confirm_rearm: Callable[[str], bool] | None = None
    _on_event: Callable[[str, str], None] | None = None
    _rtl_altitudes_m: tuple[float, float] | None = None
    _launch_alt_above_home_m: float | None = None
    _verified_home_alt: float | None = None
    _vicon_ground_up_m: float | None = None
    _arming_throttle = False
    _abort_seen = False
    _fault: str | None = None
    _executor: Any | None = None
    _takeover_until = 0.0
    _takeover_command_at = 0.0

    def __init__(
        self,
        node: Any,
        topic_for_message: Callable[[str, Any], str] = px4_topic_for_message,
        abort_path: Path | None = None,
        motion_ready_path: Path | None = None,
        *,
        simulation: bool = False,
        policy: FlightPolicy | None = None,
        spin: bool = True,
        confirm_rearm: Callable[[str], bool] | None = None,
        on_event: Callable[[str, str], None] | None = None,
        vicon_pose_topic: str | None = None,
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
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import (
            DurabilityPolicy,
            QoSProfile,
            ReliabilityPolicy,
            qos_profile_sensor_data,
        )

        self.node = node
        self.policy = policy or FlightPolicy.AAA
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
        self.topic_for_message = topic_for_message
        self._topic = topic_for_message
        self._abort_path = abort_path
        self._motion_ready_path = motion_ready_path
        # The Open policy exists only in simulation.
        self._simulation = simulation or self.policy.is_open
        self._confirm_rearm = confirm_rearm
        self._on_event = on_event
        self._abort_seen = False
        self._samples: dict[str, tuple[Any, float]] = {}
        self._px4_stamp: tuple[int, float] | None = None
        self._acks: dict[int, tuple[Any, float]] = {}
        self._origin = None
        self._origin_source = None
        self._verified_home_alt = None
        self._vicon_ground_up_m = None
        self._launch_alt_above_home_m = None
        self._rtl_altitudes_m = None
        self.fence = None
        self.launch_heading_rad = None
        self._mode: str | None = None
        self._target: tuple[float, float, float, float] | None = None
        self._override: tuple[float, float, float, float] | None = None
        self._override_until = 0.0
        self._takeoff_handoff: tuple[float, float] | None = None
        self._arming_throttle = False
        self._stabilized_hover_thrust_mpc: float | None = None
        self._stabilized_thrust_trim = 0.0
        self._stabilized_trim_at = time.monotonic()
        self._stabilized_transition = False
        self._position_height_move = False
        self._position_height_drift: tuple[float, float] | None = None
        self._position_height_pulse_axis = 0.0
        self._position_height_pulse_until = 0.0
        self._position_height_retry_at = 0.0
        self._position_axes = (0.0, 0.0, 0.0, 0.0)
        self._position_axes_at = time.monotonic()
        self._offboard_enabled = False
        self._manual_cycles = 0
        self._published_manual_stamps: deque[int] = deque(maxlen=40)
        self._last_matched_manual_at: float | None = None
        # The feature guard skips Atlas's own setpoints and commands on the shared /fmu/in topics.
        self._published_setpoint_stamps: deque[int] = deque(maxlen=40)
        self._published_commands: deque[tuple[int, int]] = deque(maxlen=40)
        self._joystick_feedback_failure: dict[str, Any] | None = None
        self._offboard_cycles = 0
        self._fault = None
        self._closed = False
        self._phase = None
        self._group = MutuallyExclusiveCallbackGroup()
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
                callback_group=self._group,
            )
            for key, topic, message_type in sources
        ]
        self._vicon_pose_topic = vicon_pose_topic
        if vicon_pose_topic is not None:
            from geometry_msgs.msg import PoseStamped

            self._subscriptions.append(node.create_subscription(
                PoseStamped, vicon_pose_topic, lambda message: self._accept("vicon", message),
                qos_profile_sensor_data, callback_group=self._group,
            ))
        self._timer = node.create_timer(
            1 / self.RATE_HZ,
            self._publish,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
            callback_group=self._group,
        )
        self._guard = FeatureGuard(self, on_event=on_event)
        self._guard.start()
        self._spin_thread: threading.Thread | None = None
        if spin:
            from rclpy.executors import SingleThreadedExecutor

            # With Fast DDS on Jazzy, multithreaded dispatch can stall the pilot timer.
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(node)
            self._spin_thread = threading.Thread(
                target=self._executor.spin, name="atlas-flight-session", daemon=True
            )
            self._spin_thread.start()

    def __enter__(self) -> FlightSession:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    # State -----------------------------------------------------------------

    def _accept(self, key: str, message: Any) -> None:
        now = time.monotonic()
        if key == "ack":
            guard = getattr(self, "_guard", None)
            if guard is not None:
                # The guard cross-checks every ack against the commands it saw.
                guard.on_ack(message)
            # PX4 addresses each ack to the command's source component, so a
            # feature's ack for the same command ID is never mistaken for Atlas's.
            if int(getattr(message, "target_component", ATLAS_COMPONENT_ID)) != ATLAS_COMPONENT_ID:
                return
            self._acks[int(message.command)] = message, now
        self._samples[key] = (message, now)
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

    def _px4_link_fresh(self, seconds: float) -> bool:
        """Whether PX4's local position, its fastest telemetry, arrived within ``seconds``."""

        return self._sample("local", seconds) is not None

    def _now_us(self) -> int | None:
        stamp = self._px4_stamp
        if stamp is None or time.monotonic() - stamp[1] > 2.0:
            return None
        return stamp[0] + int((time.monotonic() - stamp[1]) * 1_000_000)

    def px4_time_us(self) -> int | None:
        """PX4's current time in microseconds, or None while its clock is stale."""

        return self._now_us()

    def _event(self, kind: str, message: str) -> None:
        if self._on_event is not None:
            self._on_event(kind, message)

    def _state(self, target: Sequence[float] | None = None) -> str:
        """PX4 and session state for error messages."""

        status = self._sample("status")
        control = self._sample("control")
        position = self._sample("local")
        landed = self._sample("landed")
        ages = {
            key: round(time.monotonic() - entry[1], 2) for key, entry in self._samples.items()
            if key in {"status", "local", "control", "landed"}
        }
        guard = self._guard
        return (
            f"mode={self._mode}, nav_state={getattr(status, 'nav_state', None)}, "
            f"arming_state={getattr(status, 'arming_state', None)}, failsafe={getattr(status, 'failsafe', None)}, "
            f"armed={getattr(control, 'flag_armed', None)}, landed={getattr(landed, 'landed', None)}, "
            f"position={None if position is None else (round(position.x, 2), round(position.y, 2), round(position.z, 2))}, "
            f"position_valid={position is not None and self._valid_position(position)}, "
            f"origin={self._origin}, target={None if target is None else tuple(round(v, 2) for v in target)}, "
            f"ages_s={ages}, policy={self.policy.name}"
            + (f", guard_fault={guard.fault!r}" if guard is not None and guard.fault else "")
        )

    def _snapshot(self) -> dict[str, Any]:
        position = self._sample("local")
        status = self._sample("status")
        return {
            "mode": self._mode,
            "nav_state": None if status is None else int(status.nav_state),
            "arming_state": None if status is None else int(status.arming_state),
            "position_ned": None if position is None else [float(position.x), float(position.y), float(position.z)],
            "velocity_ned": None if position is None else [float(position.vx), float(position.vy), float(position.vz)],
            "heading_rad": None if position is None else float(position.heading),
        }

    def wait_for(
        self, predicate: Callable[[], bool], timeout_seconds: float, description: str = "condition"
    ) -> None:
        """Poll predicate until true; the session keeps flying meanwhile.

        Replaces hand-written ``rclpy.spin_once`` loops: the session's
        executor already delivers callbacks of the caller's subscriptions.
        """

        deadline = self._deadline(timeout_seconds)
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.05)
        raise TimeoutError(f"Timed out waiting for {description}; {self._state()}")

    # Joystick --------------------------------------------------------------

    def manual_ready(self, *, allow_timestamp_grace: bool = False) -> bool:
        selected, received_at = self._samples.get("manual", (None, None))
        now = time.monotonic()
        age = now - received_at if received_at is not None else None
        cycles = self._manual_cycles
        expected_source = self.types["manual"].SOURCE_MAVLINK_0
        # DDS time synchronization can shift a sample timestamp on its round trip.
        # SITL needs a wider window because it rebases against the advancing simulation clock.
        tolerance_us = 20_000 if self._simulation else 100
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
            last_match = self._last_matched_manual_at
            if (
                allow_timestamp_grace and self._simulation and last_match is not None
                and now - last_match <= self.SITL_JOYSTICK_TIMESTAMP_GRACE_SECONDS
            ):
                self._joystick_feedback_failure = None
                return True
            reason = "timestamp_mismatch"
        else:
            # A repeated check of the same feedback must not extend the grace period.
            self._last_matched_manual_at = received_at
            self._joystick_feedback_failure = None
            return True
        if reason != "timestamp_mismatch":
            self._last_matched_manual_at = None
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

    # Starting --------------------------------------------------------------

    def wait_ready(
        self, timeout_seconds: float = 30, *, stabilized_hover_thrust_mpc: float | None = None
    ) -> dict[str, Any]:
        """Wait for PX4 telemetry and capture the launch pose (Gazebo tests).

        At AAA, ``start()`` sets the launch pose from the verified pre-arm
        ground position instead.
        """

        if self._closed:
            raise RuntimeError("FlightSession is closed.")
        if stabilized_hover_thrust_mpc is not None:
            self._stabilized_hover_thrust_mpc = self._checked_hover_thrust(stabilized_hover_thrust_mpc)
        deadline = self._deadline(timeout_seconds)
        while time.monotonic() < deadline:
            position = self._sample("local", 1.5)
            if (
                self._sample("status", 3) is not None
                and self._sample("landed", 3) is not None
                and self._now_us() is not None
                and position is not None
                and self._valid_position(position)
            ):
                if self._origin is None:
                    self._set_origin(position, "ready")
                return self._snapshot()
            time.sleep(0.05)
        raise TimeoutError(f"PX4 flight telemetry did not become ready; {self._state()}")

    def _set_origin(self, position: Any, source: str) -> None:
        self._origin = (float(position.x), float(position.y), float(position.z))
        self._origin_source = source
        heading = getattr(position, "heading", None)
        self.launch_heading_rad = None if heading is None else float(heading)

    @staticmethod
    def _checked_hover_thrust(value: float) -> float:
        if not math.isfinite(value) or not 0.2 <= value <= 0.6:
            raise ValueError("Invalid verified Stabilized hover thrust")
        return float(value)

    def start(
        self,
        ground_ned: tuple[float, float, float],
        home_alt_amsl_m: float,
        *,
        vicon_ground_up_m: float,
        stabilized_hover_thrust_mpc: float | None = None,
        fence: FenceArea | None = None,
        rtl_altitudes_m: tuple[float, float] | None = None,
    ) -> None:
        """Begin flight actions only after the runner confirms SH-authorized arming.

        At AAA and in its simulated replay, ``fence`` is the saved fence around
        the launch point and ``rtl_altitudes_m`` are PX4's RTL_RETURN_ALT and
        RTL_DESCEND_ALT read back before flight.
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
        if stabilized_hover_thrust_mpc is not None:
            stabilized_hover_thrust_mpc = self._checked_hover_thrust(stabilized_hover_thrust_mpc)
        if rtl_altitudes_m is not None and not all(math.isfinite(value) for value in rtl_altitudes_m):
            raise ValueError("Invalid PX4 return altitudes")
        self._origin = ground_ned
        self._origin_source = "start"
        self._verified_home_alt = home_alt_amsl_m
        self._vicon_ground_up_m = vicon_ground_up_m
        self._stabilized_hover_thrust_mpc = stabilized_hover_thrust_mpc
        self._rtl_altitudes_m = None if rtl_altitudes_m is None else tuple(rtl_altitudes_m)
        self.fence = fence
        position = self._require_position()
        self.launch_heading_rad = position.heading
        self._mode = "position"
        self._target = (position.x, position.y, position.z, position.heading)

    @property
    def mode(self) -> str | None:
        return self._mode

    def armed(self) -> bool:
        """Whether PX4 currently reports armed."""

        control = self._sample("control", 3)
        return bool(control is not None and control.flag_armed)

    def pose(self) -> Pose:
        current = self._require_active(check_mode=False)
        assert self._origin is not None
        return Pose(
            current.x - self._origin[0], current.y - self._origin[1],
            self._origin[2] - current.z, current.heading,
        )

    def forward_right_pose(
        self, forward_m: float, right_m: float, up_m: float, yaw_rad: float | None = None,
    ) -> Pose:
        """A launch-relative pose from the launch heading's forward and right."""

        if self.launch_heading_rad is None:
            raise RuntimeError("Launch heading is unavailable; call wait_ready or start first.")
        return pose_from_forward_right(forward_m, right_m, up_m, self.launch_heading_rad, yaw_rad)

    # Arming ----------------------------------------------------------------

    def arm(
        self,
        mode: FlightMode = "position",
        *,
        before_arming: Callable[[], None] | None = None,
    ) -> dict[str, Any]:
        """Arm on the ground in ``mode``.

        In simulation the session stands in for the pilot. On hardware the
        safety pilot arms first; afterwards the session may re-arm only with
        a fresh operator confirmation (D15). The steps: Atlas's joystick
        stream, the arming mode, PX4 pre-arm health, ``before_arming``, a fresh
        landed state, the arm command, and a valid Home. Returns the state with
        ``ground_ned`` (PX4's grounded local position) and ``home_alt_amsl_m``.
        """

        if mode not in MODE_PARAMS:
            raise ValueError(f"Unsupported PX4 mode {mode!r}")
        if not self._simulation:
            if self._origin_source != "start":
                raise RuntimeError("At AAA the safety pilot arms; Atlas may only re-arm after its first flight")
            message = f"Atlas asks to re-arm the drone in {mode} for the next scenario step."
            if self._confirm_rearm is None or not self._confirm_rearm(message):
                raise RuntimeError("Re-arming needs a fresh operator confirmation")
            self._event("rearm_confirmed", message)
        control = self._sample("control", 3)
        if control is not None and control.flag_armed:
            return {**self._snapshot(), "already_armed": True}
        self.wait_manual_ready()
        if mode == "stabilized" and not self.policy.is_open:
            raise RuntimeError("Arming in Stabilized is allowed only in simulation-only tests")
        deadline = self._deadline(10)
        self._select_mode_on_ground(mode, deadline)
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
        try:
            self._arming_throttle = mode == "stabilized"
            if self._arming_throttle:
                # PX4 checks the selected stick sample at the arm command.
                # Wait for the low-throttle publication to reach PX4 first.
                self._await(
                    lambda: (
                        self.manual_ready()
                        and (selected := self._sample("manual", 1.0)) is not None
                        and selected.throttle <= -0.95
                    ),
                    max(0.001, min(3.0, arm_deadline - time.monotonic())),
                    "PX4 selection of minimum arming throttle",
                )
            acknowledged = self._command(
                self.types["command"].VEHICLE_CMD_COMPONENT_ARM_DISARM, (1.0,), arm_deadline
            )
            if not acknowledged:
                # A lost acknowledgment can follow a successful arm.
                self._command(self.types["command"].VEHICLE_CMD_COMPONENT_ARM_DISARM, (1.0,), arm_deadline)
            self._wait_armed(arm_deadline)
        finally:
            self._arming_throttle = False
        self._await(self._valid_home, 5, "PX4 Home")
        if self._origin_source in {None, "ready"}:
            # PX4's estimate can shift during preflight; flights start at arming.
            self._set_origin(ground, "armed" if self._origin_source is None else "ready")
        self._mode = mode
        self._target = (ground.x, ground.y, ground.z, getattr(ground, "heading", 0.0))
        home = self._sample("home")
        return {
            **self._snapshot(),
            "ground_ned": (float(ground.x), float(ground.y), float(ground.z)),
            "home_alt_amsl_m": float(home.alt),
        }

    def arm_in_position(
        self, before_arming: Callable[[], None] | None = None
    ) -> tuple[Any, Any]:
        """Arm in Position, as the AAA pilot does; returns PX4's ground position and Home."""

        if not self._simulation:
            raise RuntimeError("Atlas arms PX4 only in simulation; at AAA the safety pilot arms")
        self.arm("position", before_arming=before_arming)
        ground = self._require_position()
        return ground, self._sample("home")

    def _select_mode_on_ground(self, mode: str, deadline: float) -> None:
        if mode == "offboard":
            position = self._require_position()
            self._target = (position.x, position.y, position.z, position.heading)
            self._prime_own_offboard(deadline)
        self._command(
            self.types["command"].VEHICLE_CMD_DO_SET_MODE, (1.0, MODE_PARAMS[mode]), deadline
        )
        self._await(lambda: self._mode_confirmed(mode), max(0.001, deadline - time.monotonic()), f"PX4 {mode} mode")
        self._mode = mode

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

    # Control laws (run in the 20 Hz timer) ----------------------------------

    def _manual_message(
        self, axes: tuple[float, float, float, float], timestamp: int
    ) -> Any:
        return manual_message(self.types["manual"], axes, timestamp)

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
        if abs(error_m) <= self.POSITION_HEIGHT_DEADBAND_M:
            return 0.0
        correction = error_m + 0.6 * down_position_rate_mps
        if (
            correction * error_m <= 0
            or abs(correction) <= self.POSITION_HEIGHT_DEADBAND_M
        ):
            return 0.0
        demand = abs(correction) - self.POSITION_HEIGHT_DEADBAND_M
        if self._mode == "position":
            # Match PX4's stick shaping so an intentional height change can
            # slow down near the target without a minimum climb-rate step.
            return clamp(vertical_stick(math.copysign(demand, error_m)), self.MAX_POSITION_THROTTLE)
        return math.copysign(
            min(self.MAX_POSITION_THROTTLE, self.POSITION_STICK_MIN + demand),
            correction,
        )

    def _position_hold_height_stick(self, error_m: float, target_up_m: float) -> float:
        # PX4 holds height at centered throttle. Correct persistent Position
        # drift slowly and leave PX4 time to settle before checking again.
        # Keep the correction trigger inside the floor and ceiling margins.
        position = self._mode == "position"
        now = time.monotonic()
        trigger_m = min(
            self.POSITION_HEIGHT_RECOVERY_M if position else self.ALTITUDE_HEIGHT_RECOVERY_M,
            max(0.0, target_up_m) / 2,
            max(0.0, self._max_up_from_launch() - target_up_m) / 2,
        )
        if trigger_m <= 0:
            self._position_height_drift = None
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
            self._position_height_drift = None
            return 0.0
        if position:
            direction = math.copysign(1.0, error_m)
            drift = self._position_height_drift
            if drift is None or drift[0] != direction:
                self._position_height_drift = (direction, now)
                return 0.0
            if now - drift[1] < self.POSITION_HEIGHT_DRIFT_SECONDS:
                return 0.0
            self._position_height_drift = None
            self._position_height_pulse_axis = vertical_stick(direction * self.POSITION_HEIGHT_RECOVERY_SPEED_MPS)
            self._position_height_pulse_until = now + self.POSITION_HEIGHT_PULSE_SECONDS
            self._position_height_retry_at = self._position_height_pulse_until + self.POSITION_HEIGHT_RETRY_SECONDS
        else:
            self._position_height_pulse_axis = math.copysign(self.ALTITUDE_HEIGHT_PULSE_STICK, error_m)
            self._position_height_pulse_until = now + self.ALTITUDE_HEIGHT_PULSE_SECONDS
            self._position_height_retry_at = now + self.ALTITUDE_HEIGHT_RETRY_SECONDS
        return self._position_height_pulse_axis

    def _hover_thrust(self) -> float | None:
        hover = getattr(self, "_stabilized_hover_thrust_mpc", None)
        if hover is None and self.policy.is_open:
            return self.DEFAULT_HOVER_THRUST_MPC
        return hover

    def _control_axes(self) -> tuple[float, float, float, float]:
        now = time.monotonic()
        if getattr(self, "_arming_throttle", False):
            # Stabilized arming needs minimum throttle.
            return (0.0, 0.0, 0.0, -1.0)
        if self._override is not None and now < self._override_until:
            return self._override
        self._override = None
        mode = self._mode
        if getattr(self, "_stabilized_transition", False):
            if not self._mode_confirmed("stabilized"):
                # MPC_THR_CURVE=2 makes center the calibrated hover thrust.
                return (0.0, 0.0, 0.0, 0.0)
            mode = "stabilized"
        if mode not in MANUAL_MODES or self._target is None:
            return (0.0, 0.0, 0.0, 0.0)
        if not self._mode_confirmed(mode):
            return (0.0, 0.0, 0.0, 0.0)
        landed = self._sample("landed", 3.0)
        if mode == "position" and (landed is None or landed.landed):
            # Position correction while armed on the ground can set the
            # moving-sticks flag and cancel native PX4 takeoff.
            return (0.0, 0.0, 0.0, 0.0)
        if mode == "stabilized" and (landed is None or landed.landed):
            # Centered Stabilized throttle is hover thrust; never on the ground.
            return (0.0, 0.0, 0.0, -1.0) if landed is not None else (0.0, 0.0, 0.0, 0.0)
        position = self._sample("local", 1.0)
        if position is None or not self._valid_position(position):
            self._fault = "PX4 local position is stale or invalid"
            return (0.0, 0.0, 0.0, 0.0)
        north, east, down, yaw = self._target
        dn, de, dz = north - position.x, east - position.y, down - position.z
        yaw_axis = clamp(1.2 * wrap(yaw - position.heading), 0.35)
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
            forward, right = body_velocity(
                clamp(dn, 1.0), clamp(de, 1.0), position.heading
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
        north_acc = clamp(2.0 * (clamp(dn, 0.8) - position.vx), 1.0)
        east_acc = clamp(2.0 * (clamp(de, 0.8) - position.vy), 1.0)
        forward, right = body_velocity(north_acc, east_acc, position.heading)
        stick_acc = 9.81 * math.tan(math.radians(35))
        if mode == "stabilized":
            # PX4 maps centered throttle to MPC_THR_HOVER. Integrate only a
            # small, near-level height error to track slow changes in the
            # required hover thrust without widening the stick safety limits.
            height_error = position.z - down
            hover = self._hover_thrust()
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
                self._stabilized_thrust_trim = clamp(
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
            clamp(right / stick_acc, self.MAX_STICK),
            clamp(forward / stick_acc, self.MAX_STICK),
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
            current + clamp(target - current, step)
            for current, target in zip(self._position_axes, desired)
        )
        self._position_axes_at = now
        return self._position_axes

    def _publish(self) -> None:
        if self._closed:
            return
        if self._takeover_until:
            self._enforce_takeover()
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
        handoff = self._takeoff_handoff
        if (
            handoff is not None
            and self._target is not None
            and self._fault is None
            and not self._abort_seen
            and not self._arming_throttle
            and not override_active
            and self._is_landed() is False
            and self._mode in MANUAL_MODES
            and self._mode_confirmed(self._mode)
        ):
            started, initial_throttle = handoff
            blend = min(1.0, (time.monotonic() - started) / self.TAKEOFF_THROTTLE_BLEND_SECONDS)
            # A smoothstep starts and finishes without a sudden throttle change.
            blend = blend * blend * (3.0 - 2.0 * blend)
            axes = (*axes[:3], initial_throttle + blend * (axes[3] - initial_throttle))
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
        target = self._target
        if not self._offboard_enabled or target is None:
            return
        mode = self.types["offboard"]()
        mode.timestamp = timestamp
        mode.position = True
        self._published_setpoint_stamps.append(timestamp)
        self._offboard_publisher.publish(mode)
        self._trajectory_publisher.publish(position_setpoint(self.types["trajectory"], target, timestamp))
        self._offboard_cycles += 1

    # Checks ----------------------------------------------------------------

    @staticmethod
    def _deadline(seconds: float) -> float:
        if not math.isfinite(seconds) or seconds <= 0:
            raise ValueError("Timeout must be positive and finite")
        return time.monotonic() + seconds

    def _valid_position(self, position: Any) -> bool:
        return valid_position(position, simulation=self._simulation)

    def _require_position(self) -> Any:
        position = self._sample("local", 1.0)
        if position is None or not self._valid_position(position):
            raise RuntimeError("PX4 local position or heading is stale or invalid")
        return position

    def _require_airborne(self) -> None:
        landed = self._sample("landed", 3)
        if landed is None or landed.landed:
            raise RuntimeError("Flight motion requires a confirmed airborne state")

    def _is_landed(self) -> bool | None:
        landed = self._sample("landed", 3)
        return None if landed is None else bool(landed.landed)

    def _require_active(self, *, check_mode: bool = True) -> Any:
        if self._abort_seen:
            raise RuntimeError("Runner requested landing")
        if self._fault:
            raise RuntimeError(self._fault)
        guard = self._guard
        if guard is not None and guard.fault:
            raise RuntimeError(guard.fault)
        if guard is not None and guard.land_requested:
            raise RuntimeError(f"The feature requested landing ({guard.land_requested}) while Atlas was flying")
        if self._origin is None:
            raise RuntimeError("Flight session has not started; call wait_ready() or start() first")
        control = self._sample("control")
        status = self._sample("status", 15)
        if (
            control is None
            or not control.flag_armed
            or (status is not None and status.failsafe)
        ):
            raise RuntimeError(
                "PX4 is disarmed, in failsafe, or control mode is unavailable"
                f"{self._mode_loss_cause(status, control)}; {self._state()}"
            )
        if not self.manual_ready(allow_timestamp_grace=True):
            raise self._joystick_error(RuntimeError("Atlas joystick input is no longer selected"))
        if (
            check_mode
            and self._mode in MODE_PARAMS
            and not self._mode_confirmed(self._mode)
        ):
            raise RuntimeError(
                f"PX4 left {self._mode} mode{self._mode_loss_cause(status, control)}; {self._state()}"
            )
        return self._require_position()

    def _mode_loss_cause(self, status: Any, control: Any) -> str:
        """Explain an unexpected PX4 state in words, for the common causes."""

        if control is not None and not control.flag_armed:
            return ": PX4 disarmed"
        if status is None:
            return ""
        if status.failsafe:
            return ": PX4 entered a failsafe; see the flight report's failsafe flags"
        offboard = getattr(status, "NAVIGATION_STATE_OFFBOARD", None)
        if offboard is not None and status.nav_state == offboard and self._mode != "offboard":
            return (
                f": PX4 switched to Offboard while Atlas held {self._mode} mode, so another node "
                "requested Offboard. A feature commands modes only inside a feature phase"
            )
        return f": PX4 switched to nav_state {status.nav_state} without a request from this session"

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
        return mode_confirmed(self._sample("control"), mode)

    def _wait_armed(self, deadline: float) -> None:
        while time.monotonic() < deadline:
            control = self._sample("control", 3)
            if control is not None and control.flag_armed:
                return
            time.sleep(0.05)
        raise TimeoutError("PX4 did not report armed status to the flight session")

    def _command(
        self,
        command: int,
        parameters: Sequence[float],
        deadline: float,
        on_wait: Callable[[], None] | None = None,
    ) -> bool:
        """Send a command, re-sending every 0.75 s, until PX4 acknowledges it.

        Returns False without an ack, so callers can confirm from PX4 state.
        """

        sent_at = time.monotonic()
        # Atlas's own command decides the mode from here on.
        self._takeover_until = 0.0
        ack_deadline = min(deadline, sent_at + 3)
        next_publish = sent_at
        while time.monotonic() < ack_deadline:
            if on_wait is not None:
                on_wait()
            now = time.monotonic()
            if now >= next_publish:
                if not self._send_command(command, parameters):
                    raise TimeoutError("No fresh PX4 time for vehicle command")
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

    def _send_command(self, command: int, parameters: Sequence[float]) -> bool:
        """Publish one vehicle command without waiting; False without fresh PX4 time."""

        timestamp = self._now_us()
        if timestamp is None:
            return False
        message = self.types["command"]()
        message.timestamp = timestamp
        message.command = command
        for number, value in enumerate(parameters, 1):
            setattr(message, f"param{number}", float(value))
        message.target_system = message.target_component = 1
        message.source_system = 1
        message.source_component = ATLAS_COMPONENT_ID
        message.from_external = True
        self.note_own_command(message)
        self._command_publisher.publish(message)
        return True

    def note_own_command(self, message: Any) -> None:
        """Record a command this process publishes, so the feature guard does not judge it."""

        self._published_commands.append((int(message.command), int(message.timestamp)))
        guard = self._guard
        if guard is not None:
            # The guard's own subscription delivers it too; this covers a lost local delivery.
            guard.note_command(message)

    def px4_identity(self) -> tuple[int, int]:
        """PX4's own MAVLink system and component IDs, from its vehicle status."""

        status = self._sample("status")
        system = int(getattr(status, "system_id", 0) or 0)
        component = int(getattr(status, "component_id", 0) or 0)
        return system or 1, component or 1

    def _athena_tool_command(self, message: Any) -> bool:
        """A command from Athena's runner (component 190), which this process cannot match by stamp.

        Simulation-only tests may send anything through Athena's test tools. Under
        the AAA policy, component 190 vouches only for what the runner and the
        simulated Vicon relay send, so a feature that copies the ID gains nothing.
        """

        if self.policy.is_open:
            return True
        command = int(message.command)
        types = self.types["command"]
        if command == types.VEHICLE_CMD_COMPONENT_ARM_DISARM:
            # The runner's arm needs SH; its disarm is a normal one.
            return float(message.param1) in (0.0, 1.0) and float(message.param2) != FORCE_ARM_DISARM_MAGIC
        if command == types.VEHICLE_CMD_NAV_LAND:
            return True
        if command == types.VEHICLE_CMD_DO_SET_MODE:
            # The runner only ever asks for Position (main mode 3) on the ground.
            return float(message.param1) == 1.0 and float(message.param2) == MODE_PARAMS["position"]
        if command == types.VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN:
            control = self._sample("control", 3)
            return control is not None and not control.flag_armed
        return False

    def _wait_mode(
        self,
        mode: str,
        deadline: float,
        requested_at: float,
        on_wait: Callable[[], None] | None = None,
        *,
        require_fresh: bool = True,
    ) -> None:
        while time.monotonic() < deadline:
            if on_wait is not None:
                on_wait()
            sample = self._samples.get("control")
            if (
                sample is not None
                and (sample[1] >= requested_at or not require_fresh)
                and self._mode_confirmed(mode)
            ):
                return
            if self._fault:
                raise RuntimeError(self._fault)
            if self._phase is not None and self._guard is not None and self._guard.fault:
                # The feature changed PX4's mode under Atlas's own switch; report the feature's fault.
                raise RuntimeError(self._guard.fault)
            time.sleep(0.05)
        raise TimeoutError(f"PX4 did not confirm {mode} mode; {self._state()}")

    def _ceiling(self) -> float | None:
        ceiling = self._max_up_from_launch()
        return None if math.isinf(ceiling) else ceiling

    def _max_up_from_launch(self) -> float:
        # The AAA Home altitude can be below the drone's physical launch point.
        # Keep the same 0.2 m margin below the Home-relative 2 m fence.
        if self.policy.max_up_m is None:
            return math.inf
        return self.policy.max_up_m - max(0.0, self._launch_alt_above_home_m or 0.0)

    def _absolute(self, pose: Pose) -> tuple[float, float, float, float]:
        if self._origin is None:
            raise RuntimeError("Flight session has not started")
        max_up_m = self._max_up_from_launch()
        if pose.up_m < 0 or pose.up_m > max_up_m:
            raise ValueError(f"Target height must be within 0–{max_up_m:.2f} m")
        if self.fence is not None:
            if issue := self.fence.target_issue(pose.north_m, pose.east_m, self.policy.fence_tolerance_m):
                raise ValueError(issue)
        elif (
            self.policy.max_horizontal_m is not None
            and math.hypot(pose.north_m, pose.east_m) > self.policy.max_horizontal_m
        ):
            raise ValueError(
                f"Target must be within {self.policy.max_horizontal_m} m of launch"
            )
        yaw = self._require_position().heading if pose.yaw_rad is None else pose.yaw_rad
        return (
            self._origin[0] + pose.north_m,
            self._origin[1] + pose.east_m,
            self._origin[2] - pose.up_m,
            yaw,
        )

    def _check_speed(self, speed_mps: float) -> None:
        limit = self.policy.max_speed_mps
        if not math.isfinite(speed_mps) or speed_mps <= 0 or (limit is not None and speed_mps > limit):
            raise ValueError("Speed is outside the Atlas flight limit")

    def _check_tolerance(self, value: float | None, name: str, *, required: bool = True) -> None:
        if value is None and not required:
            return
        limit = self.policy.max_tolerance_m
        if value is None or not math.isfinite(value) or value <= 0 or (limit is not None and value > limit):
            bound = f"(0, {limit:g}] m" if limit is not None else "positive and finite"
            raise ValueError(f"{name} must be {'within ' if limit is not None else ''}{bound}")

    def _require_flying_mode(self) -> None:
        if self._mode not in {"position", "altitude", "stabilized", "offboard"}:
            raise RuntimeError(
                f"Atlas flies targets in Position, Altitude, Stabilized or Offboard, not {self._mode}; "
                "call set_mode() first"
            )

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
        return within_target_tolerance(current, target, tolerance_m, height_tolerance_m)

    # Modes -----------------------------------------------------------------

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
        self, mode: FlightMode, *, timeout_seconds: float = 12, neutral_sticks: bool = False,
    ) -> dict[str, Any]:
        """Select an Atlas-flown PX4 mode and confirm it from PX4's control flags.

        On the ground, Position, Altitude and Offboard can be selected before
        arming or takeoff; Stabilized is entered only in the air.
        """

        if mode not in MODE_PARAMS:
            raise ValueError(f"Unsupported PX4 mode {mode!r}")
        if neutral_sticks and mode != "position":
            raise ValueError("A neutral-stick handoff requires Position mode")
        if self._is_landed() is True and self._origin is not None:
            if mode == "stabilized":
                raise RuntimeError("Stabilized is entered only in the air; use arm('stabilized') in simulation")
            self._select_mode_on_ground(mode, self._deadline(timeout_seconds))
            position = self._require_position()
            self._target = None if neutral_sticks else (position.x, position.y, position.z, position.heading)
            if mode != "offboard":
                self._offboard_enabled = False
            return {"mode": mode, **self._snapshot()}
        entering_stabilized = mode == "stabilized" and not (
            self._mode == "stabilized" and self._mode_confirmed("stabilized")
        )
        if mode == "stabilized" and self._hover_thrust() is None:
            raise RuntimeError("Stabilized mode requires verified PX4 hover calibration")
        deadline = self._deadline(timeout_seconds)
        position = self._require_active(check_mode=False)
        self._require_airborne()
        # PX4's native takeoff may still be settling when it confirms the
        # requested height. Hand the mode the measured height so the
        # manual controller does not add a second climb at the mode change.
        self._target = None if neutral_sticks else (position.x, position.y, position.z, position.heading)
        self._override = None
        self._position_height_move = False
        self._position_height_drift = None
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
                    (1.0, MODE_PARAMS[mode]),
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
            return {"mode": mode, "hover_thrust_mpc": self._hover_thrust()}
        if mode == "offboard":
            self._prime_own_offboard(deadline)
        if self._mode != mode or not self._mode_confirmed(mode):
            requested_at = time.monotonic()
            self._command(
                self.types["command"].VEHICLE_CMD_DO_SET_MODE,
                (1.0, MODE_PARAMS[mode]),
                deadline,
            )
            self._wait_mode(mode, deadline, requested_at)
        self._mode = mode
        if mode != "offboard":
            self._offboard_enabled = False
        return {"mode": mode}

    def _prime_own_offboard(self, deadline: float) -> None:
        """Stream Atlas's own Offboard setpoints long enough for PX4 to accept Offboard."""

        self._ensure_offboard_publishers()
        if self._offboard_enabled:
            return
        self._offboard_enabled = True
        primed_at = time.monotonic()
        start_cycles = self._offboard_cycles
        while (
            time.monotonic() - primed_at < 1.1
            or self._offboard_cycles - start_cycles < 20
        ):
            if time.monotonic() >= deadline:
                raise TimeoutError("Offboard stream did not prime before deadline")
            if self._origin is not None and self._is_landed() is False:
                self._require_active(check_mode=False)
            time.sleep(0.05)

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

    def stop_offboard_stream(self) -> dict[str, Any]:
        """Stop Atlas's own Offboard setpoints to provoke PX4's loss failsafe.

        Simulation-only tests (the Open policy), after ``set_mode("offboard")``.
        The neutral joystick stream keeps running. PX4's failsafe now decides
        the mode, so the session stops claiming one; observe the response with
        your own subscriptions and ``wait_for``, then call ``land()``. Returns
        the state with ``stopped_px4_us``, the PX4 time of the stop.
        """

        if not self.policy.failsafe_tools:
            raise RuntimeError("stop_offboard_stream is a simulation-only failsafe tool")
        self._require_active()
        if self._mode != "offboard" or not self._offboard_enabled:
            raise RuntimeError(
                "stop_offboard_stream needs Atlas's own Offboard stream from set_mode('offboard'); "
                + self._state()
            )
        self._offboard_enabled = False
        self._mode = None
        self._target = None
        return {**self._snapshot(), "stopped_px4_us": self._now_us()}

    # Feature guard ---------------------------------------------------------

    def confirm_feature_supervisor(self, timeout_seconds: float = 2.0) -> bool:
        """Whether the feature supervisor has Atlas's heartbeat, so it no longer kills the feature on arming."""

        guard = self._guard
        return guard is not None and guard.confirm_supervisor(timeout_seconds)

    def published_by_atlas(self, name: str, message: Any) -> bool:
        """Whether a message on a PX4 input topic came from Atlas or Athena's own tools."""

        if name in COMMAND_TOPICS:
            # The source component alone proves nothing: any publisher can set it.
            if (int(message.command), int(message.timestamp)) in self._published_commands:
                return True
            return int(message.source_component) == ATHENA_TOOL_COMPONENT_ID and self._athena_tool_command(message)
        if name in {"offboard_control_mode", "trajectory_setpoint"}:
            # Atlas stamps its setpoints with PX4 time; a feature's stamps never match them exactly.
            return int(getattr(message, "timestamp", 0)) in self._published_setpoint_stamps
        return False

    def guard_state(self, phase: FeaturePhaseState | None) -> GuardState:
        """Cached state for the feature guard's rules; never blocks."""

        control = self._sample("control", 3)
        landed = self._sample("landed", 3)
        position = self._sample("local", 1.0)
        if position is not None and not self._valid_position(position):
            position = None
        home = self._sample("home")
        home_tuple = None
        if home is not None and home.valid_hpos and all(
            math.isfinite(float(value)) for value in (home.lat, home.lon, home.x, home.y, home.z)
        ):
            home_tuple = (float(home.lat), float(home.lon), float(home.x), float(home.y), float(home.z))
        return GuardState(
            policy=self.policy,
            phase=phase is not None,
            armed=None if control is None else bool(control.flag_armed),
            landed=None if landed is None else bool(landed.landed),
            offboard_primed=self._guard is not None and self._guard.offboard_primed(phase),
            origin=self._origin,
            position=position,
            ceiling_up_m=self._ceiling(),
            fence=self.fence,
            region=None if phase is None else phase.region,
            allowed_modes=frozenset() if phase is None else phase.allowed_modes,
            launch_amsl_m=self._launch_amsl(home),
            home=home_tuple,
            rtl_altitudes_m=self._rtl_altitudes_m,
            launch_alt_above_home_m=max(0.0, self._launch_alt_above_home_m or 0.0),
        )

    def _launch_amsl(self, home: Any | None) -> float | None:
        """AMSL altitude of the launch reference, which takeoff heights count from."""

        if self._verified_home_alt is not None and self._vicon_ground_up_m is not None:
            above = self._launch_alt_above_home_m
            return self._verified_home_alt + (self._vicon_ground_up_m if above is None else above)
        if home is None or not home.valid_alt or self._origin is None or not math.isfinite(home.alt):
            return None
        # A point higher than Home has a smaller NED down coordinate.
        return float(home.alt) - (self._origin[2] - float(home.z))

    def take_over_feature(self, reason: str, *, stop_feature: bool = True) -> None:
        """Stop the feature and hold the drone; called by the guard on a refusal. Never blocks.

        The feature's messages already reached PX4, so Atlas has the feature
        supervisor kill it (``stop_feature``) and keeps Offboard with its own
        setpoints where the drone is. For the next few seconds the session
        timer selects Position whenever PX4 is in any other mode than Offboard,
        Position, Hold, Land or Precision Land, unless PX4 is in a failsafe:
        PX4 may still be switching to what the feature requested.
        """

        guard = self._guard
        if guard is None:
            return
        if stop_feature:
            guard.stop_feature(reason)
        if self._phase is None:
            # Atlas is flying this step; its own checks fail on the guard's fault.
            return
        guard.end_phase()
        control = self._sample("control", 1)
        current = self._sample("local", 1)
        if (
            control is not None
            and control.flag_control_offboard_enabled
            and current is not None
            and self._valid_position(current)
        ):
            # Hold where the drone is with Atlas's own stream; PX4 stays in Offboard.
            self._target = (current.x, current.y, current.z, current.heading)
            self._ensure_offboard_publishers()
            self._mode = "offboard"
            self._offboard_enabled = True
        else:
            # Neutral sticks: Position and Hold keep the drone in place.
            self._mode = None
            self._target = None
        if stop_feature:
            self._takeover_command_at = 0.0
            self._takeover_until = time.monotonic() + TAKEOVER_WATCH_SECONDS

    def _enforce_takeover(self) -> None:
        """Select Position if PX4 ended up in a mode Atlas cannot hold; never fight a failsafe."""

        now = time.monotonic()
        if now >= self._takeover_until:
            self._takeover_until = 0.0
            return
        status = self._sample("status", 3)
        control = self._sample("control", 3)
        if status is None or control is None or not control.flag_armed or status.failsafe:
            return
        if NAV_STATE_MODES.get(int(status.nav_state)) in _TAKEOVER_MODES:
            return
        # Atlas's Offboard hold is moot once PX4 has left Offboard.
        self._mode = None
        self._target = None
        self._offboard_enabled = False
        if now - self._takeover_command_at >= TAKEOVER_COMMAND_INTERVAL_SECONDS:
            self._takeover_command_at = now
            self._send_command(self.types["command"].VEHICLE_CMD_DO_SET_MODE, (1.0, MODE_PARAMS["position"]))

    # Takeoff ---------------------------------------------------------------

    def takeoff(
        self,
        up_m: float,
        *,
        method: str = "native",
        mode: FlightMode | None = None,
        speed_mps: float | None = None,
        height_tolerance_m: float | None = None,
        timeout_seconds: float | None = None,
    ) -> dict[str, Any]:
        """Climb up_m above launch, arming first in simulation.

        ``method="native"`` uses PX4's NAV_TAKEOFF (Home and Vicon cross-check
        at AAA) and leaves PX4 in Auto Loiter unless ``mode`` selects a mode
        afterwards. A native handoff to Position centers Atlas's sticks and
        verifies the achieved height. Pass ``height_tolerance_m`` to set the
        native settle band, capped at a quarter of the climb. ``method="stick"``
        arms in ``mode`` (Position by default),
        ramps throttle until liftoff, then climbs with ``goto``; in Offboard the
        climb uses Atlas's own position setpoints. In Position, stick takeoff
        also verifies a continuous neutral-stick hover at the requested height.
        ``height_tolerance_m`` sets the hover band for a stick takeoff in Position.
        """

        ceiling = self.policy.max_up_m
        if not math.isfinite(up_m) or up_m <= 0 or (ceiling is not None and up_m > ceiling):
            limit = f"(0, {ceiling}] m" if ceiling is not None else "positive"
            raise ValueError(f"Takeoff height must be within {limit}")
        if method not in {"native", "stick"}:
            raise ValueError("Takeoff method must be 'native' or 'stick'")
        if mode is not None and mode not in MODE_PARAMS:
            raise ValueError(f"Unsupported PX4 mode {mode!r}")
        self._check_tolerance(height_tolerance_m, "Takeoff height tolerance", required=False)
        stick_mode = (mode or self._mode or "position") if method == "stick" else None
        if stick_mode not in {None, "position"} and height_tolerance_m is not None:
            raise ValueError("An explicit stick takeoff height tolerance requires Position mode")
        if timeout_seconds is None:
            timeout_seconds = 30.0 if method == "native" else max(35.0, 20.0 + 12.0 * up_m)
        deadline = self._deadline(timeout_seconds)
        control = self._sample("control", 3)
        if control is None or not control.flag_armed:
            if not self._simulation:
                raise RuntimeError("PX4 is not armed; at AAA the safety pilot arms")
            if method == "stick" and mode == "stabilized" and not self.policy.is_open:
                raise RuntimeError("A Stabilized stick takeoff is allowed only in simulation-only tests")
            self.arm("position" if method == "native" else (mode or "position"))
        if method == "native":
            default_tolerance = 0.25 if mode in MANUAL_MODES else 0.15
            tolerance = min(height_tolerance_m or default_tolerance, 0.25 * up_m)
            result = self._native_takeoff(up_m, deadline, height_tolerance_m=tolerance)
            if mode is not None:
                result["mode_change"] = self.set_mode(
                    mode, timeout_seconds=max(0.001, deadline - time.monotonic()),
                    neutral_sticks=mode == "position",
                )
            if mode == "position":
                measured_up_m = self.pose().up_m
                if abs(measured_up_m - up_m) > tolerance or measured_up_m > self._max_up_from_launch():
                    raise RuntimeError(
                        f"Position handoff at {measured_up_m:.3f} m is outside the takeoff band "
                        f"for {up_m:.3f} m (tolerance {tolerance:.3f} m or fence limit)"
                    )
                result["position_handoff_up_m"] = measured_up_m
            return result
        return self._stick_takeoff(up_m, stick_mode, speed_mps, deadline, height_tolerance_m)

    def _native_takeoff(
        self, up_m: float, deadline: float, *, height_tolerance_m: float
    ) -> dict[str, Any]:
        self._require_active(check_mode=False)
        landed = self._sample("landed", 3)
        home = self._sample("home")
        global_position = self._sample("global", 3)
        if landed is None or not landed.landed:
            raise RuntimeError("Native takeoff requires confirmed landed state")
        if (
            global_position is None
            or not global_position.alt_valid
            or not math.isfinite(global_position.alt)
        ):
            raise RuntimeError("PX4 global altitude is unavailable")
        home_alt = self._verified_home_alt
        if home_alt is not None:
            if not math.isfinite(home_alt):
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
            # PX4's height estimate can sag 8-9 cm when the motors spin up,
            # while the drone is still on the pad (AAA, 9 Dec). The sag moves
            # its altitude and local z together, so undo it: compare Vicon with
            # the altitude PX4 had at the pre-arm ground point.
            local = self._sample("local", 3)
            if local is None or not math.isfinite(local.z):
                raise RuntimeError("PX4 local position is unavailable")
            pre_arm_alt = float(global_position.alt) + float(local.z) - self._origin[2]
            launch_alt_above_home = _launch_altitude_above_home(
                pre_arm_alt, home_alt, self._vicon_ground_up_m
            )
            # Home is anchored to the Vicon floor. Use the same launch reference
            # for the native altitude command and the measured hover height.
            target_alt_m = home_alt + self._vicon_ground_up_m + up_m
        else:
            # Without a Vicon reference (simulation-only tests), PX4's Home is the reference.
            if self._verified_home_alt is None and not self._simulation:
                raise RuntimeError("Pre-arm PX4 Home altitude is unavailable")
            if home is None or not home.valid_alt or not math.isfinite(home.alt):
                raise RuntimeError("PX4 Home altitude is unavailable")
            launch_alt_above_home = float(global_position.alt) - float(home.alt)
            target_alt_m = float(global_position.alt) + up_m
        if self.policy.max_up_m is not None and launch_alt_above_home + up_m > self.policy.max_up_m:
            raise ValueError("Takeoff height exceeds the AAA fence margin")
        self._launch_alt_above_home_m = launch_alt_above_home
        self._mode = "takeoff"
        self.park()
        self._wait_manual_neutral(deadline)
        acknowledged = self._command(
            self.types["command"].VEHICLE_CMD_NAV_TAKEOFF,
            (0, 0, 0, math.nan, math.nan, math.nan, target_alt_m),
            deadline,
        )
        if not acknowledged and not self._native_takeoff_started():
            raise TimeoutError("PX4 did not acknowledge native takeoff")
        goal_z = self._origin[2] - up_m
        min_up_m = up_m - height_tolerance_m
        max_up_m = min(self._max_up_from_launch(), up_m + height_tolerance_m)
        # Return only once the climb has stopped. PX4 approaches the takeoff
        # height slowly (0.02-0.04 m/s over the last 10-15 cm at AAA), and a
        # following Position switch holds whatever height the drone has then.
        settled_since_us: int | None = None
        settled_up_m = 0.0
        last_sample_us = 0
        airborne_seen = False
        while time.monotonic() < deadline:
            current = self._require_active(check_mode=False)
            airborne = self._native_takeoff_started()
            if airborne_seen and not airborne:
                raise RuntimeError(f"PX4 left native takeoff or Hold before settling; {self._state()}")
            airborne_seen = airborne
            measured_up_m = self._origin[2] - current.z
            sample_us = int(current.timestamp_sample)
            if sample_us != last_sample_us:
                if sample_us < last_sample_us or sample_us - last_sample_us > 1_000_000:
                    settled_since_us = None
                last_sample_us = sample_us
                if (
                    not airborne or not min_up_m <= measured_up_m <= max_up_m
                    or abs(current.vz) > self.TAKEOFF_SETTLED_SPEED_MPS
                ):
                    settled_since_us = None
                elif settled_since_us is None or abs(measured_up_m - settled_up_m) > self.TAKEOFF_SETTLED_BAND_M:
                    settled_since_us, settled_up_m = sample_us, measured_up_m
                elif (sample_us - settled_since_us) / 1e6 >= self.TAKEOFF_SETTLED_SECONDS:
                    self._target = (current.x, current.y, goal_z, current.heading)
                    return {"up_m": up_m, "measured_up_m": measured_up_m, "method": "native"}
            time.sleep(0.05)
        raise TimeoutError(self._takeoff_shortfall(up_m, "native"))

    def _stick_takeoff(
        self, up_m: float, mode: str, speed_mps: float | None, deadline: float,
        height_tolerance_m: float | None,
    ) -> dict[str, Any]:
        if mode not in MODE_PARAMS:
            raise ValueError("A stick takeoff needs Position, Altitude, Stabilized or Offboard")
        if mode == "stabilized" and not self.policy.is_open:
            raise RuntimeError("A Stabilized stick takeoff is allowed only in simulation-only tests")
        speed = speed_mps if speed_mps is not None else min(0.7, self.policy.max_speed_mps or 0.7)
        self._check_speed(speed)
        if not self._mode_confirmed(mode):
            self.set_mode(mode, timeout_seconds=max(0.001, deadline - time.monotonic()))
        current = self._require_active()
        global_position = self._sample("global", 3)
        home = self._sample("home")
        if (
            self._launch_alt_above_home_m is None
            and self._verified_home_alt is None
            and global_position is not None
            and home is not None
            and home.valid_alt
        ):
            self._launch_alt_above_home_m = float(global_position.alt) - float(home.alt)
        if self.policy.max_up_m is not None and up_m > self._max_up_from_launch():
            raise ValueError("Takeoff height exceeds the AAA fence margin")
        tolerance_m = 0.30 if mode in MANUAL_MODES else 0.25
        if self.policy.max_tolerance_m is not None:
            tolerance_m = min(tolerance_m, self.policy.max_tolerance_m)
        climb_settling = {}
        if mode == "position":
            height_tolerance_m = height_tolerance_m or min(0.20, 0.25 * up_m, tolerance_m)
            # Leave room for the remaining height change after centering the
            # sticks. Keep the release band reachable with Position's deadband.
            climb_settling = {
                "height_tolerance_m": min(
                    height_tolerance_m,
                    max(
                        self.STICK_TAKEOFF_MIN_RELEASE_TOLERANCE_M,
                        height_tolerance_m - self.STICK_TAKEOFF_RELEASE_MARGIN_M,
                    ),
                ),
                "settling_seconds": self.TAKEOFF_SETTLED_SECONDS,
                "settling_vertical_speed_mps": self.TAKEOFF_SETTLED_SPEED_MPS,
            }
        if mode in MANUAL_MODES and self._is_landed() is not False:
            current = self._ramp_stick_takeoff(up_m, mode, current, deadline)
        try:
            if self._takeoff_handoff is not None:
                self._await(
                    lambda: self._is_landed() is False,
                    max(0.001, min(3.0, deadline - time.monotonic())),
                    "PX4 airborne state after liftoff",
                )
            result = self.goto(
                Pose(current.x - self._origin[0], current.y - self._origin[1], up_m),
                speed_mps=speed,
                tolerance_m=tolerance_m,
                timeout_seconds=max(0.001, deadline - time.monotonic()),
                **climb_settling,
            )
        except TimeoutError as exc:
            raise TimeoutError(f"{self._takeoff_shortfall(up_m, 'stick')}; {exc}") from exc
        finally:
            self._takeoff_handoff = None
        if mode == "position":
            result["neutral_hover"] = self.observe_position_hover(
                self.TAKEOFF_SETTLED_SECONDS,
                tolerance_m=tolerance_m,
                height_tolerance_m=height_tolerance_m,
                altitude_up_m=up_m,
                timeout_seconds=max(0.001, deadline - time.monotonic()),
            )
        return {**result, "up_m": up_m, "method": "stick", "mode": mode}

    def _ramp_stick_takeoff(self, up_m: float, mode: str, current: Any, deadline: float) -> Any:
        stabilized = mode == "stabilized"
        threshold = self.STABILIZED_TAKEOFF_LIFTOFF_M if stabilized else self.STICK_TAKEOFF_LIFTOFF_M
        liftoff_m = min(threshold, 0.6 * up_m)
        start_z = float(current.z)
        started = time.monotonic()
        try:
            while True:
                if time.monotonic() >= deadline:
                    raise TimeoutError(self._takeoff_shortfall(up_m, "stick"))
                current = self._require_active()
                if start_z - float(current.z) >= liftoff_m:
                    self._target = (current.x, current.y, current.z, current.heading)
                    self._takeoff_handoff = (time.monotonic(), self._position_axes[3])
                    return current
                ramp = min(1.0, (time.monotonic() - started) / self.STICK_TAKEOFF_RAMP_SECONDS)
                throttle = ramp * self.MAX_STICK
                if stabilized:
                    # Stabilized stick commands thrust directly. Ease off as
                    # soon as the drone climbs so it carries less speed into the handoff.
                    throttle = max(0.0, throttle - self.STABILIZED_LIFTOFF_DAMPING * max(0.0, -current.vz))
                self._override = (0.0, 0.0, 0.0, throttle)
                self._override_until = time.monotonic() + 0.2
                time.sleep(0.05)
        finally:
            self._override = None

    def _takeoff_shortfall(self, up_m: float, method: str) -> str:
        """Say how far a timed-out takeoff got, so tuning starts from the altitude gap."""

        position = self._sample("local")
        if self._origin is None or position is None:
            return f"Takeoff to {up_m:.2f} m did not settle"
        reached_m = self._origin[2] - float(position.z)
        return (
            f"{method.capitalize()} takeoff reached {reached_m:.2f} m of {up_m:.2f} m "
            f"({up_m - reached_m:.2f} m short, climbing {-float(position.vz):.2f} m/s) in {self._mode} mode. "
            "A near-zero climb below the target means the vehicle cannot sustain the "
            f"commanded climb; check the model's thrust and MPC_THR_HOVER; {self._state()}"
        )

    # Moving ----------------------------------------------------------------

    def goto(
        self,
        pose: Pose,
        *,
        speed_mps: float = 0.5,
        tolerance_m: float = 0.25,
        height_tolerance_m: float | None = None,
        timeout_seconds: float = 30,
        settling_seconds: float = 0.5,
        settling_vertical_speed_mps: float | None = None,
    ) -> dict[str, Any]:
        """Move to ``pose`` and optionally require a lower vertical speed while settling."""

        self._check_speed(speed_mps)
        self._check_tolerance(tolerance_m, "Position tolerance")
        self._check_tolerance(height_tolerance_m, "Height tolerance", required=False)
        if settling_vertical_speed_mps is not None:
            self._check_speed(settling_vertical_speed_mps)
        deadline = self._deadline(timeout_seconds)
        self._wait_motion_ready(deadline)
        current = self._require_active()
        self._require_flying_mode()
        if self._mode != "offboard":
            self._require_airborne()
        target = self._absolute(pose)
        start_down = current.z
        if self._takeoff_handoff is not None and target[2] < start_down:
            # The liftoff ramp already has the drone climbing. Start the
            # height target ahead of it so feedback keeps climbing through the blend.
            lead_m = self.TAKEOFF_CLIMB_LEAD_SECONDS * max(0.0, -current.vz)
            start_down = max(target[2], start_down - lead_m)
        start = (current.x, current.y, start_down)
        horizontal_distance = math.hypot(target[0] - start[0], target[1] - start[1])
        target_down = target[2]
        if (
            self._mode == "position"
            and horizontal_distance > tolerance_m
            and height_tolerance_m is not None
            and abs(target_down - start[2]) <= height_tolerance_m
        ):
            # Fly at the current height if the caller already accepts it.
            # The final check still uses the requested waypoint and tolerance.
            target_down = start[2]
        vertical_distance = abs(target_down - start[2])
        self._position_height_move = (
            self._mode in {"position", "altitude"} and abs(target_down - current.z) > 0.15
        )
        if self._position_height_move:
            self._position_height_drift = None
            self._position_height_pulse_until = 0.0
            if self._mode == "altitude":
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
                    start[2] + vertical_fraction * (target_down - start[2]),
                    target[3],
                )
                error = math.dist((current.x, current.y, current.z), target[:3])
                maximum_error = max(maximum_error, error)
                speed = math.sqrt(current.vx**2 + current.vy**2 + current.vz**2)
                yaw_error = abs(wrap(target[3] - current.heading))
                if (
                    horizontal_fraction >= 1
                    and vertical_fraction >= 1
                    and self._within_target_tolerance(
                        current, target, tolerance_m, height_tolerance_m
                    )
                    and speed <= 0.2
                    and (
                        settling_vertical_speed_mps is None
                        or (
                            abs(current.vz) <= settling_vertical_speed_mps
                            and abs(current.z_deriv) <= settling_vertical_speed_mps
                        )
                    )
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
            raise TimeoutError(f"Flight target did not settle before its deadline; {self._state(target)}")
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
        tolerance_m: float = 0.35,
        height_tolerance_m: float | None = None,
        timeout_seconds: float = 60,
    ) -> dict[str, Any]:
        """Track an ordered path continuously, without dwelling at its corners.

        Every point is checked against the policy before the drone moves. The
        target advances along the path at ``speed_mps`` but never more than a
        short lookahead ahead of the drone's progress, so corners are flown,
        not cut. The path ends once the drone settles at its last point.
        """

        if not points:
            raise ValueError("Path needs at least one target")
        self._check_speed(speed_mps)
        self._check_tolerance(tolerance_m, "Path tolerance")
        self._check_tolerance(height_tolerance_m, "Height tolerance", required=False)
        deadline = self._deadline(timeout_seconds)
        self._wait_motion_ready(deadline)
        current = self._require_active()
        self._require_flying_mode()
        if self._mode != "offboard":
            self._require_airborne()
        absolute = [self._absolute(point) for point in points]
        route = [(current.x, current.y, current.z)]
        yaws = [float(current.heading)]
        for target in absolute:
            if math.dist(route[-1], target[:3]) > 1e-6:
                route.append(target[:3])
                yaws.append(target[3])
            else:
                yaws[-1] = target[3]
        if len(route) == 1:
            return {**self.goto(points[-1], speed_mps=speed_mps, tolerance_m=tolerance_m,
                                height_tolerance_m=height_tolerance_m,
                                timeout_seconds=max(0.001, deadline - time.monotonic())),
                    "path_length_m": 0.0}
        lengths = route_lengths(route)
        total = lengths[-1]
        self._position_height_move = self._mode in {"position", "altitude"} and any(
            abs(a[2] - b[2]) > 0.15 for a, b in zip(route, route[1:])
        )
        if self._position_height_move:
            self._position_height_drift = None
            self._position_height_pulse_until = 0.0
        lookahead = max(tolerance_m, min(1.0, 1.5 * speed_mps))
        progress = 0.0
        maximum_error = 0.0
        started = time.monotonic()
        last_progress_m = 0.0
        last_progress_at = started
        settled_at: float | None = None
        end = absolute[-1]
        try:
            while time.monotonic() < deadline:
                current = self._require_active()
                position = (current.x, current.y, current.z)
                projected, cross_track = project_progress(
                    position, route, lengths,
                    max(0.0, progress - tolerance_m), min(total, progress + lookahead + tolerance_m),
                )
                if cross_track <= max(2.0 * tolerance_m, 0.4):
                    progress = max(progress, projected)
                maximum_error = max(maximum_error, cross_track)
                scheduled = min(total, speed_mps * (time.monotonic() - started))
                target_progress = min(total, scheduled, progress + lookahead)
                point, yaw = route_pose(route, yaws, lengths, target_progress)
                self._target = (*point, yaw)
                now = time.monotonic()
                endpoint_error = math.dist(position, end[:3])
                if progress >= last_progress_m + 0.1:
                    last_progress_m, last_progress_at = progress, now
                elif (
                    now - last_progress_at >= 12.0
                    and progress < total - tolerance_m
                    and endpoint_error > max(tolerance_m, 0.4)
                ):
                    raise TimeoutError(
                        f"Flight path stalled for {now - last_progress_at:.1f} s at {progress:.2f} of "
                        f"{total:.2f} m, cross-track {cross_track:.2f} m; {self._state(self._target)}"
                    )
                speed = math.sqrt(current.vx**2 + current.vy**2 + current.vz**2)
                if (
                    target_progress >= total - 1e-6
                    and self._within_target_tolerance(current, end, tolerance_m, height_tolerance_m)
                    and speed <= 0.2
                    and abs(wrap(end[3] - current.heading)) <= math.radians(10)
                ):
                    settled_at = settled_at or now
                    if now - settled_at >= 0.5:
                        return {
                            "path_length_m": total,
                            "progress_m": progress,
                            "maximum_cross_track_error_m": maximum_error,
                            "endpoint_error_m": endpoint_error,
                            "elapsed_s": now - started,
                            "points": len(points),
                        }
                else:
                    settled_at = None
                time.sleep(0.05)
            raise TimeoutError(
                f"Flight path did not settle before its deadline at {progress:.2f} of {total:.2f} m; "
                + self._state(end)
            )
        except Exception:
            self._target = (current.x, current.y, current.z, current.heading)
            raise
        finally:
            self._position_height_move = False

    def turn_to(
        self,
        yaw_rad: float,
        *,
        timeout_seconds: float = 15,
        tolerance_degrees: float = 5,
        tolerance_rad: float | None = None,
    ) -> dict[str, Any]:
        if not math.isfinite(yaw_rad):
            raise ValueError("Yaw must be finite")
        tolerance = tolerance_rad if tolerance_rad is not None else math.radians(tolerance_degrees)
        if not math.isfinite(tolerance) or tolerance <= 0:
            raise ValueError("Yaw tolerance must be positive and finite")
        current = self._require_active()
        self._require_flying_mode()
        self._require_airborne()
        self._target = (current.x, current.y, current.z, wrap(yaw_rad))
        deadline = self._deadline(timeout_seconds)
        settled_at: float | None = None
        while time.monotonic() < deadline:
            current = self._require_active()
            if abs(wrap(yaw_rad - current.heading)) <= tolerance:
                settled_at = settled_at or time.monotonic()
                if time.monotonic() - settled_at >= 0.5:
                    return {"heading_rad": current.heading, **self._snapshot()}
            else:
                settled_at = None
            time.sleep(0.05)
        raise TimeoutError(f"Heading did not settle before deadline; {self._state()}")

    def hold(
        self,
        duration_seconds: float,
        *,
        tolerance_m: float | None = None,
        height_tolerance_m: float | None = None,
        timeout_seconds: float | None = None,
    ) -> dict[str, Any]:
        """Hold the current target for ``duration_seconds`` of PX4 time.

        Gazebo can run slower than real time, so the hold counts PX4's
        position timestamps, the clock test assertions use. Without a
        tolerance the hold only reports drift. With one, the drone must stay
        inside it, settled, for the whole duration (the timer restarts when it
        leaves). ``timeout_seconds`` is a wall-clock bound.
        """

        if not math.isfinite(duration_seconds) or duration_seconds <= 0:
            raise ValueError("Hold duration must be positive")
        self._check_tolerance(tolerance_m, "Hold tolerance", required=False)
        self._check_tolerance(height_tolerance_m, "Height tolerance", required=False)
        deadline = self._deadline(
            (2 * duration_seconds + 5) if timeout_seconds is None else timeout_seconds
        )
        current = self._require_active()
        self._require_flying_mode()
        if self._mode != "offboard":
            self._require_airborne()
        # Keep a preceding goto endpoint; settling can finish short of it.
        target = self._target or (current.x, current.y, current.z, current.heading)
        self._target = target
        started = time.monotonic()
        inside_since_us: int | None = None
        first_us = int(current.timestamp_sample) or None
        maximum_drift = 0.0
        maximum_speed = 0.0
        maximum_horizontal_speed = 0.0
        maximum_vertical_speed = 0.0
        while time.monotonic() < deadline:
            current = self._require_active()
            sample_us = int(current.timestamp_sample)
            drift = math.dist((current.x, current.y, current.z), target[:3])
            horizontal_speed = math.hypot(current.vx, current.vy)
            vertical_speed = abs(current.vz)
            speed = math.hypot(horizontal_speed, vertical_speed)
            maximum_drift = max(maximum_drift, drift)
            maximum_speed = max(maximum_speed, speed)
            maximum_horizontal_speed = max(maximum_horizontal_speed, horizontal_speed)
            maximum_vertical_speed = max(maximum_vertical_speed, vertical_speed)
            if tolerance_m is None:
                inside = True
            else:
                inside = self._within_target_tolerance(
                    current, target, tolerance_m, height_tolerance_m
                ) and (
                    horizontal_speed <= self.HOLD_SETTLED_HORIZONTAL_SPEED_MPS
                    and vertical_speed <= self.HOLD_SETTLED_VERTICAL_SPEED_MPS
                )
            if inside and sample_us > 0:
                if inside_since_us is None:
                    inside_since_us = sample_us
                if (sample_us - inside_since_us) / 1e6 >= duration_seconds:
                    return {
                        **self._snapshot(),
                        "maximum_drift_m": maximum_drift,
                        "maximum_speed_mps": maximum_speed,
                        "maximum_horizontal_speed_mps": maximum_horizontal_speed,
                        "maximum_vertical_speed_mps": maximum_vertical_speed,
                        "duration_seconds": duration_seconds,
                        "settling_seconds": (inside_since_us - first_us) / 1e6 if first_us else 0.0,
                        "elapsed_s": time.monotonic() - started,
                    }
            else:
                inside_since_us = None
            time.sleep(0.05)
        raise TimeoutError(f"Continuous hold did not complete before deadline; {self._state(target)}")

    def hover(self, duration_seconds: float, *, timeout_seconds: float | None = None) -> dict[str, Any]:
        """Hold the current pose and report drift; the caller sets its pass limit."""

        current = self._require_active()
        self._target = (current.x, current.y, current.z, current.heading)
        return self.hold(duration_seconds, timeout_seconds=timeout_seconds)

    def observe_position_hover(
        self,
        duration_seconds: float,
        *,
        tolerance_m: float,
        height_tolerance_m: float | None = None,
        altitude_up_m: float | None = None,
        timeout_seconds: float | None = None,
    ) -> dict[str, Any]:
        """Verify a continuous PX4 Position hover with Atlas's sticks centered.

        Keep any preceding waypoint as the scoring reference. With a configured
        Vicon feed, independently check horizontal drift and height above the
        verified Vicon launch point. Leave the sticks centered on return.
        """

        if not math.isfinite(duration_seconds) or duration_seconds <= 0:
            raise ValueError("Hover duration must be positive and finite")
        self._check_tolerance(tolerance_m, "Hover tolerance")
        self._check_tolerance(height_tolerance_m, "Hover height tolerance", required=False)
        deadline = self._deadline(2 * duration_seconds + 5 if timeout_seconds is None else timeout_seconds)
        if self._mode != "position":
            raise RuntimeError("Neutral-stick hover requires Position mode")
        current = self._require_active()
        self._require_airborne()
        reference = self._target or (current.x, current.y, current.z, current.heading)
        if altitude_up_m is not None:
            if not math.isfinite(altitude_up_m) or not 0 < altitude_up_m <= self._max_up_from_launch():
                raise ValueError("Hover altitude is outside the flight limits")
            reference = (reference[0], reference[1], self._origin[2] - altitude_up_m, reference[3])
        self.park()

        vicon_reference = None
        if self._vicon_pose_topic is not None:
            _, vicon_reference = self._hover_vicon_sample()
            if altitude_up_m is not None:
                if self._vicon_ground_up_m is None:
                    raise RuntimeError("Hover altitude requires the verified Vicon launch height")
                vicon_reference = (*vicon_reference[:2], self._vicon_ground_up_m + altitude_up_m)

        inside_since = None
        last_stamps = None
        max_drift = max_speed = max_horizontal_speed = max_vertical_speed = max_vicon_drift = 0.0
        reason = "waiting for fresh telemetry"
        started = time.monotonic()
        first_sample_us = int(current.timestamp_sample)
        while time.monotonic() < deadline:
            current = self._require_active()
            self._require_airborne()
            if self._sample("control", 3.0) is None:
                raise RuntimeError("PX4 Position mode feedback is stale")
            selected = self._sample("manual", 1.0)
            stamps = (int(current.timestamp_sample) * 1_000,)
            drift = math.dist((current.x, current.y, current.z), reference[:3])
            horizontal_speed = math.hypot(current.vx, current.vy)
            vertical_speed = abs(current.vz)
            max_drift = max(max_drift, drift)
            max_horizontal_speed = max(max_horizontal_speed, horizontal_speed)
            max_vertical_speed = max(max_vertical_speed, vertical_speed)
            max_speed = max(max_speed, math.hypot(horizontal_speed, vertical_speed))
            vicon_inside = True
            if vicon_reference is not None:
                vicon_stamp, point = self._hover_vicon_sample()
                stamps = (*stamps, vicon_stamp)
                horizontal = math.dist(point[:2], vicon_reference[:2])
                vertical = abs(point[2] - vicon_reference[2])
                vicon_drift = math.hypot(horizontal, vertical)
                max_vicon_drift = max(max_vicon_drift, vicon_drift)
                vicon_inside = (
                    vicon_drift <= tolerance_m if height_tolerance_m is None
                    else horizontal <= tolerance_m and vertical <= height_tolerance_m
                )

            neutral = selected is not None and not selected.sticks_moving and not any(
                (selected.roll, selected.pitch, selected.yaw, selected.throttle)
            )
            if not neutral:
                reason = "PX4 did not confirm centered sticks"
            elif not self._within_target_tolerance(current, reference, tolerance_m, height_tolerance_m):
                reason = "PX4 position was outside the hover band"
            elif not vicon_inside:
                reason = "Vicon position was outside the hover band"
            elif (
                horizontal_speed > self.HOLD_SETTLED_HORIZONTAL_SPEED_MPS
                or vertical_speed > self.HOLD_SETTLED_VERTICAL_SPEED_MPS
            ):
                reason = "PX4 speed exceeded the settling limit"
            else:
                reason = "the continuous hover window was incomplete"
                if any(stamp <= 0 for stamp in stamps) or (last_stamps is not None and any(
                    not 0 <= stamp - last <= 1_000_000_000 for stamp, last in zip(stamps, last_stamps)
                )):
                    inside_since = None
                elif inside_since is None:
                    inside_since = stamps
                elif min(stamp - start for stamp, start in zip(stamps, inside_since)) / 1e9 >= duration_seconds:
                    result = {
                        **self._snapshot(),
                        "neutral_sticks": True,
                        "measured_up_m": self._origin[2] - current.z,
                        "duration_seconds": duration_seconds,
                        "elapsed_s": time.monotonic() - started,
                        "settling_seconds": (inside_since[0] / 1_000 - first_sample_us) / 1e6,
                        "maximum_drift_m": max_drift,
                        "maximum_speed_mps": max_speed,
                        "maximum_horizontal_speed_mps": max_horizontal_speed,
                        "maximum_vertical_speed_mps": max_vertical_speed,
                    }
                    if vicon_reference is not None:
                        result["maximum_vicon_drift_m"] = max_vicon_drift
                    return result
                last_stamps = stamps
                time.sleep(0.05)
                continue
            inside_since = None
            last_stamps = stamps
            time.sleep(0.05)
        raise TimeoutError(f"Neutral Position hover did not settle: {reason}; {self._state(reference)}")

    def _hover_vicon_sample(self) -> tuple[int, tuple[float, float, float]]:
        message = self._sample("vicon", 1.0)
        if message is None:
            raise RuntimeError("Vicon pose is stale or unavailable during Position hover")
        stamp = message.header.stamp
        point = message.pose.position
        stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        position = (point.x, point.y, point.z)
        if stamp_ns <= 0 or not all(math.isfinite(value) for value in position):
            raise RuntimeError("Vicon pose or timestamp is invalid during Position hover")
        return stamp_ns, position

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
        limit = self.policy.max_horizontal_m
        return limit is not None and math.hypot(north, east) > limit

    def set_sticks(
        self, *, roll: float, pitch: float, yaw: float, throttle: float
    ) -> None:
        current = self._require_active()
        self._require_airborne()
        if self._mode not in MANUAL_MODES:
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
        self.hold(0.5, tolerance_m=0.25, timeout_seconds=max(0.001, deadline - time.monotonic()))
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

    # Feature phases --------------------------------------------------------

    def feature_phase(
        self,
        region: FeatureRegion | None = None,
        *,
        timeout_seconds: float,
        return_mode: FlightMode = "position",
        duration_seconds: float | None = None,
        until: Callable[[Any, Any], bool] | None = None,
        on_sample: Callable[[Any, Any], None] | None = None,
        start_timeout_seconds: float | None = FEATURE_START_TIMEOUT_SECONDS,
        switch_to_offboard: bool = True,
        allowed_modes: Iterable[str] | None = None,
    ) -> dict[str, Any]:
        """Let the approved feature fly, then take control back.

        ``allowed_modes`` names the PX4 modes the feature itself may select,
        from ``FEATURE_MODES``: ``offboard``, ``position``, ``hold``, ``land``,
        ``precland``, ``return``, ``takeoff``, ``orbit`` and ``external``.
        Commands that change the mode implicitly count too (``NAV_LAND`` is
        ``land``, ``NAV_TAKEOFF`` is ``takeoff``, ``DO_ORBIT`` is ``orbit``,
        ``DO_REPOSITION`` and ``DO_CHANGE_ALTITUDE`` are ``hold``). By default
        the feature may not change modes. Atlas's own Offboard switch
        (``switch_to_offboard``) needs no entry. Any other mode, requested by
        the feature or entered by PX4 without a failsafe, makes Atlas take over
        and fails the phase.

        The feature publishes to PX4 directly. While the phase runs, the
        feature guard accepts its mode, takeoff, landing, reposition, orbit,
        speed and setpoint traffic that stays inside ``region`` (by default
        the whole room: the saved fence minus the 0.3 m tolerance, from the
        floor to the ceiling) and the speed limits. For apps that wait for the
        pilot, Atlas switches PX4 to Offboard once the feature's stream is
        primed (``switch_to_offboard``).

        The phase ends successfully when the feature publishes ``done``
        (Atlas takes back control in ``return_mode``) or ``land_request``
        (Atlas lands) on ``/atlas/feature/request`` (optional, test-only), when the feature lands
        and PX4 disarms, when ``duration_seconds`` of PX4 time pass, or when
        ``until(position, status)`` is true. ``on_sample`` gets every fresh
        local position. A refused message, a limit, a stream loss, a PX4
        failsafe or the timeout ends it with an error: Atlas has the feature
        supervisor kill the feature, holds the drone, and no later phase can
        run in this session. The result's ``ended_by`` says how it ended.
        """

        guard = self._guard
        if guard is None:
            raise RuntimeError("This flight session has no feature guard")
        if return_mode not in {"position", "altitude"}:
            raise ValueError("A feature phase must return to Position or Altitude mode")
        if duration_seconds is not None and (not math.isfinite(duration_seconds) or duration_seconds <= 0):
            raise ValueError("Feature phase duration must be positive and finite")
        if start_timeout_seconds is not None and (
            not math.isfinite(start_timeout_seconds) or start_timeout_seconds <= 0
        ):
            raise ValueError("start_timeout_seconds must be positive and finite")
        allowed = allowed_feature_modes(allowed_modes)
        region = region or FeatureRegion()
        if issues := region.issues(
            ceiling_m=self._ceiling(), fence=self.fence, tolerance_m=self.policy.fence_tolerance_m,
        ):
            raise ValueError(" ".join(issues))
        deadline = self._deadline(timeout_seconds)
        landed_at_start = self._is_landed()
        control = self._sample("control", 3)
        armed_at_start = bool(control is not None and control.flag_armed)
        if not armed_at_start and landed_at_start is True and self.policy.is_open:
            # Simulation-only tests: an app that arms and takes off by itself.
            if self._origin is None:
                raise RuntimeError("Call wait_ready() before a feature phase")
            self.wait_manual_ready(max(0.001, min(15.0, deadline - time.monotonic())))
            current = self._require_position()
        else:
            current = self._require_active(check_mode=False)
        if landed_at_start is not True:
            if self._mode not in {"position", "altitude"} or not self._mode_confirmed(self._mode):
                raise RuntimeError("A feature phase in the air starts from confirmed Position or Altitude mode")
            if outside := measured_violation(
                current, self.guard_state(FeaturePhaseState(region)), braking_seconds=FEATURE_BRAKING_SECONDS,
            ):
                raise RuntimeError(f"Feature phase cannot start here: {outside}")
        self._wait_motion_ready(deadline)
        counts_before = dict(guard.counts)
        start_status = self._sample("status", 15)
        start_mode = None if start_status is None else NAV_STATE_MODES.get(int(start_status.nav_state))
        # PX4 may stay in the mode it started in, enter Offboard when Atlas
        # switches for the feature, and enter what the phase allows.
        permitted = permitted_px4_modes(allowed) | {start_mode} | ({"offboard"} if switch_to_offboard else set())
        phase = guard.begin_phase(region, allowed)
        self._phase = phase
        atlas_mode = self._mode
        # Atlas stops flying: neutral sticks. Position and Hold keep the drone in place.
        self._mode = "feature"
        self._target = None
        self._override = None
        self._offboard_enabled = False
        stats: dict[str, Any] = {
            "return_mode": return_mode, "region": region.as_mapping(), "allowed_modes": sorted(allowed),
        }
        ended_by: str | None = None
        airborne_seen = landed_at_start is False
        offboard_requested = False
        offboard_entered_at: float | None = None
        offboard_entry_us: int | None = None
        started = time.monotonic()
        started_us: int | None = None
        last_sample_us = 0
        samples = 0
        feature_seconds = 0.0
        maxima = {"horizontal_speed": 0.0, "vertical_speed": 0.0}
        heights: list[float] = []
        stream_timeout = self.policy.feature_stream_timeout_seconds
        try:
            while True:
                now = time.monotonic()
                if now >= deadline:
                    raise TimeoutError(f"The feature phase exceeded its step deadline; {self._state()}")
                if self._abort_seen:
                    raise RuntimeError("Runner requested landing")
                if guard.fault:
                    raise RuntimeError(guard.fault)
                control = self._sample("control", 3)
                status = self._sample("status", 15)
                if control is None:
                    raise RuntimeError(f"PX4 control mode is unavailable; {self._state()}")
                if status is not None and status.failsafe:
                    # Never fight PX4: stop following the feature and report PX4's reason.
                    raise RuntimeError(f"PX4 entered a failsafe during the feature phase; {self._state()}")
                if status is not None and (mode := NAV_STATE_MODES.get(int(status.nav_state))) not in permitted:
                    raise RuntimeError(
                        f"PX4 entered {mode or f'nav_state {int(status.nav_state)}'} during the feature phase, "
                        f"which it does not allow (allowed_modes: {', '.join(sorted(allowed)) or 'none'}); "
                        f"{self._state()}"
                    )
                if not self.manual_ready():
                    raise self._joystick_error(RuntimeError("Atlas joystick input is no longer selected"))
                armed = bool(control.flag_armed)
                landed = self._is_landed()
                if landed is False:
                    airborne_seen = True
                if not armed and landed is True and (airborne_seen or armed_at_start):
                    ended_by = "landed"
                    break
                if not armed and landed is not True:
                    raise RuntimeError(f"PX4 disarmed in the air during the feature phase; {self._state()}")
                if phase.requests:
                    ended_by = phase.requests[0]
                    break
                if control.flag_control_offboard_enabled and offboard_entered_at is None:
                    offboard_entered_at = now
                    offboard_entry_us = int(getattr(status, "timestamp", 0) or 0) or None
                position = self._sample("local", 1.0)
                if position is not None and self._valid_position(position):
                    sample_us = int(position.timestamp_sample)
                    if sample_us > last_sample_us:
                        last_sample_us = sample_us
                        started_us = started_us or sample_us
                        feature_seconds = (sample_us - started_us) / 1e6
                        samples += 1
                        if on_sample is not None:
                            on_sample(position, status)
                    if landed is False and armed:
                        violation = measured_violation(
                            position, self.guard_state(phase), braking_seconds=FEATURE_BRAKING_SECONDS,
                        )
                        if violation:
                            raise RuntimeError(violation)
                    maxima["horizontal_speed"] = max(maxima["horizontal_speed"], math.hypot(position.vx, position.vy))
                    maxima["vertical_speed"] = max(maxima["vertical_speed"], abs(position.vz))
                    heights.append(self._origin[2] - position.z)
                elif armed and landed is False:
                    raise RuntimeError(f"PX4 local position is stale or invalid; {self._state()}")
                if duration_seconds is not None and feature_seconds >= duration_seconds:
                    ended_by = "duration"
                    break
                if until is not None and position is not None and until(position, status):
                    ended_by = "until"
                    break
                feature_flying = (
                    phase.flight_commands > 0
                    or offboard_entered_at is not None
                    or (atlas_mode in MODE_PARAMS and not self._mode_confirmed(atlas_mode) and armed)
                )
                if (
                    switch_to_offboard
                    and not offboard_requested
                    and offboard_entered_at is None
                    and landed is False
                    and guard.offboard_primed(phase)
                ):
                    # For apps that wait for the pilot's switch.
                    offboard_requested = True
                    requested_at = time.monotonic()
                    self._command(
                        self.types["command"].VEHICLE_CMD_DO_SET_MODE, (1.0, MODE_PARAMS["offboard"]), deadline,
                    )
                    self._wait_mode("offboard", deadline, requested_at)
                    continue
                if (
                    start_timeout_seconds is not None
                    and not feature_flying
                    and now - phase.started_at > start_timeout_seconds
                ):
                    raise self._priming_error(phase, now)
                if (
                    stream_timeout is not None and control.flag_control_offboard_enabled and landed is not True
                    # A gap that PX4's own telemetry shares is the Wi-Fi link, not the feature:
                    # PX4's Offboard-loss failsafe, the stale-position check above and the
                    # supervisor's watchdog cover a link that stays down.
                    and self._px4_link_fresh(stream_timeout / 2)
                ):
                    last_mode = phase.offboard.last_at
                    if last_mode is None or now - last_mode > stream_timeout:
                        raise RuntimeError("The feature stopped streaming OffboardControlMode.")
                    last_setpoint = max(
                        stamp for stamp in (phase.setpoints.last_at, offboard_entered_at) if stamp is not None
                    )
                    if now - last_setpoint > stream_timeout:
                        raise RuntimeError("The feature stopped streaming setpoints.")
                time.sleep(0.05)
            stats.update(ended_by=ended_by, airborne_seen=airborne_seen)
            returning = time.monotonic()
            if ended_by == "landed":
                self._mode = None
                self._target = None
            elif ended_by == "land_request":
                self.take_over_feature("The feature requested landing", stop_feature=False)
                stats["landing"] = self.land(timeout_seconds=max(0.001, deadline - time.monotonic()))
            elif self._is_landed() is True:
                self._mode = None
                self._target = None
            else:
                # The guard keeps judging the feature until PX4 confirms the return mode.
                self.set_mode(return_mode, timeout_seconds=max(0.001, deadline - time.monotonic()))
            stats["return_seconds"] = time.monotonic() - returning
        except BaseException as exc:
            self.take_over_feature(f"{type(exc).__name__}: {exc}")
            raise
        finally:
            guard.end_phase()
            self._phase = None
            after = dict(guard.counts)
            changes = {key: after[key] - counts_before.get(key, 0) for key in after if after[key] != counts_before.get(key, 0)}
            totals = count_totals(changes)
            stats.update(
                feature_seconds=feature_seconds,
                samples=samples,
                elapsed_s=time.monotonic() - started,
                first_offboard_heartbeat_seconds=(
                    phase.offboard.times[0] - phase.started_at if phase.offboard.times else None
                ),
                offboard_entry_seconds=None if offboard_entered_at is None else offboard_entered_at - phase.started_at,
                offboard_entry_timestamp_us=offboard_entry_us,
                atlas_switched_to_offboard=offboard_requested,
                feature_flight_commands=phase.flight_commands,
                minimum_up_m=min(heights, default=None),
                maximum_up_m=max(heights, default=None),
                maximum_horizontal_speed_mps=maxima["horizontal_speed"],
                maximum_vertical_speed_mps=maxima["vertical_speed"],
                allowed_messages=totals["allowed"],
                refused_messages=totals["refused"],
                idle_messages=totals["idle"],
                messages_by_topic=changes,
                feature_stopped=guard.stopped,
            )
        return stats

    def _priming_error(self, phase: FeaturePhaseState, now: float) -> TimeoutError:
        recent = list(phase.offboard.times)
        span = recent[-1] - recent[0] if len(recent) > 1 else 0.0
        waited = now - phase.started_at
        topic = self._topic("/fmu/in/offboard_control_mode", self.types["offboard"])
        publishers = len(self.node.get_publishers_info_by_topic(topic)) - (self._offboard_publisher is not None)
        error = TimeoutError(
            f"Within {waited:.0f} s the feature neither streamed OffboardControlMode for "
            f"{FEATURE_PRIMING_SECONDS:g} s ({len(recent)} messages over {span:.1f} s, "
            f"{publishers} other publisher(s) on {topic}) nor sent a flight command. "
            f"Check the feature's own readiness conditions in its log; {self._state()}"
        )
        error.diagnostic_snapshot = {
            "offboard_priming": {
                "waited_seconds": round(waited, 3),
                "required_messages": FEATURE_PRIMING_MESSAGES,
                "required_span_seconds": FEATURE_PRIMING_SECONDS,
                "streams": {"OffboardControlMode": {"messages": len(recent), "span_seconds": round(span, 3)}},
            }
        }
        return error

    def offboard_handover(
        self,
        until: Callable[[Any, Any], bool],
        *,
        timeout_seconds: float,
        on_sample: Callable[[Any, Any], None] | None = None,
        return_mode: FlightMode = "position",
        stream_timeout_seconds: float = FEATURE_START_TIMEOUT_SECONDS,
    ) -> dict[str, Any]:
        """A feature phase that ends when ``until(position, status)`` is true.

        Kept for Gazebo tests written before ``feature_phase``. The result
        also reports ``offboard_seconds`` and ``priming_to_offboard_seconds``.
        """

        result = self.feature_phase(
            None, timeout_seconds=timeout_seconds, return_mode=return_mode, until=until,
            on_sample=on_sample, start_timeout_seconds=stream_timeout_seconds,
        )
        entry = result.get("offboard_entry_seconds")
        heartbeat = result.get("first_offboard_heartbeat_seconds")
        return {
            **result,
            "offboard_seconds": None if entry is None else result["elapsed_s"] - entry - result.get("return_seconds", 0.0),
            "priming_to_offboard_seconds": None if entry is None or heartbeat is None else entry - heartbeat,
        }

    # Landing ---------------------------------------------------------------

    def _approach_landing(self, deadline: float) -> None:
        """Descend under Atlas's control to 1 m above launch before Auto Land."""

        if self._mode not in {"position", "offboard"} or self._origin is None:
            return
        status = self._sample("status", 3)
        if status is not None and status.failsafe:
            # PX4 owns the vehicle during a failsafe.
            return
        position = self._sample("local", 1.0)
        if position is None or not self._valid_position(position) or not self._mode_confirmed(self._mode):
            return
        if self._origin[2] - position.z <= self.LANDING_APPROACH_M + 0.3:
            return
        speed = min(0.5, self.policy.max_speed_mps or 0.5)
        try:
            self.goto(
                Pose(position.x - self._origin[0], position.y - self._origin[1], self.LANDING_APPROACH_M),
                speed_mps=speed,
                tolerance_m=0.35 if self.policy.max_tolerance_m is None else min(0.35, self.policy.max_tolerance_m),
                timeout_seconds=max(0.001, min(deadline - time.monotonic(), 30)),
            )
        except (RuntimeError, TimeoutError, ValueError):
            # Landing must not depend on the approach; Auto Land takes over from here.
            return

    def land(self, *, timeout_seconds: float = 90) -> dict[str, Any]:
        """Descend to 1 m in Position or Atlas's Offboard, then use PX4 Auto Land.

        Waits for landed and disarmed telemetry. From Altitude, Stabilized, a
        failsafe or any other mode, Atlas requests Auto Land directly.
        """

        deadline = self._deadline(timeout_seconds)
        if self.landed_and_disarmed():
            self._mode = None
            self._offboard_enabled = False
            return {"landed": True, "disarmed": True, "already_landed": True}
        if not self._abort_seen and self._fault is None and not (self._guard and self._guard.fault):
            self._approach_landing(deadline)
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
                        and status.nav_state in {
                            status.NAVIGATION_STATE_AUTO_LAND,
                            getattr(status, "NAVIGATION_STATE_AUTO_PRECLAND", -1),
                        }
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
            raise TimeoutError(f"PX4 did not confirm Auto Land{detail}; {self._state()}")
        raise TimeoutError(f"PX4 did not confirm landing and disarming; {self._state()}")

    def park(self) -> None:
        """Hold Offboard or neutralize manual sticks while Land is requested."""

        self._override = None
        self._takeoff_handoff = None
        if getattr(self, "_phase", None) is not None:
            self.take_over_feature("Atlas parked the flight")
        if self._mode != "offboard":
            # A moving manual stick can cancel PX4 Auto Land and return to
            # Position mode, even after PX4 accepted the Land command.
            self._target = None
            self._position_height_drift = None
            self._position_height_pulse_until = 0.0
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
        """Stop the session's streams; landing remains an explicit action."""

        if self._closed:
            return
        self._closed = True
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=2)
            if self._spin_thread is not None:
                self._spin_thread.join(timeout=2)
        if self._guard is not None:
            self._guard.close()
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
