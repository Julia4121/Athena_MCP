"""Atlas's rules for a feature that flies PX4 directly.

The feature publishes to PX4's ``/fmu/in/*`` topics exactly as it does without
Athena; Athena adds no remaps. During a test, Athena starts the feature through
``sim_bringup/feature_supervisor.py``, and the guard, which runs inside Atlas's
flight session, watches the feature's setpoints, vehicle commands and
external-mode messages as PX4 receives them. Each topic and each
``VehicleCommand`` ID has a fixed rule here. A rule returns *allow* (the
message is fine), *drop* (normal traffic that has no effect right now, such as
the Offboard heartbeat outside a feature phase) or *refuse with a reason*.
Anything without a rule is refused.

PX4 has already received a message when the guard judges it, so a refusal
cannot block it. Instead Atlas stops the feature (the supervisor kills its
process group) and takes over: it holds the drone and fails the step. PX4's
own failsafes and the measured limits in ``measured_violation`` stay in place
the whole time.

Three general rules decide every message:

1. Judge the consequence, not the type (a takeoff to 1.2 m is fine, one to
   5 m is not; a normal disarm is fine because PX4 refuses it in the air).
2. Respect who is flying: while Atlas flies, the feature's flight-state
   commands are refused; payload and sensor traffic is fine at any time.
   During a phase, the feature may select only the modes the phase allows
   (``allowed_modes``), whether by DO_SET_MODE or by a command that switches
   modes implicitly, such as NAV_LAND. Setpoints outside a phase reach
   PX4's position controller while Atlas flies, so they are refused while
   the drone is armed, after a short grace period at the end of a phase
   (``OUTSIDE_PHASE_GRACE_SECONDS``). While the drone is disarmed they are
   only reported as findings.
3. Unknown means refused.

Atlas's own messages on the same topics are recognised and skipped: the
session remembers the command IDs and timestamps of its own commands and the
timestamps of its own setpoints. A source component proves nothing, since any
publisher can set it; under the AAA policy, component 190 (Athena's runner)
vouches only for the runner's own commands (an unforced arm, a disarm, land,
Position, and the simulated Vicon relay's GPS origin while disarmed).

The guard also cross-checks PX4's command acks: an ack for a command it
never saw means the command reached PX4 unjudged (through PX4's
``/fmu/vehicle_command`` service, or lost on the link). An accepted one
stops the feature like a refusal; others are findings (``ACK_MATCH_SECONDS``,
``MAVLINK_PEER_SYSTEMS``, ``PX4_INTERNAL_COMMANDS``).
Rules never block. They read only cached telemetry and settings read before
flight.

The module imports no ROS packages at load time, so preparation code can use
the region and the rules without a ROS installation.
"""

from __future__ import annotations

import math
import threading
import time
from collections import Counter, deque
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass, field, replace
from typing import Any

from .fence import FenceArea, _metres_per_degree, polygon_clearance
from .flight_policy import FlightPolicy
from .px4_topics import publisher_name

FEATURE_PREFIX = "/atlas/feature"
FEATURE_REQUEST_TOPIC = f"{FEATURE_PREFIX}/request"
FEATURE_REQUESTS = ("done", "land_request")
# Atlas's heartbeat and stop orders to sim_bringup/feature_supervisor.py, which
# keeps its own copy of these values because it runs on the Pi without Atlas
# (tests/test_feature_supervisor.py checks that they match).
FEATURE_SUPERVISOR_TOPIC = f"{FEATURE_PREFIX}/supervisor"
SUPERVISOR_HEARTBEAT = "run"
SUPERVISOR_RELEASE = "release"
SUPERVISOR_STOP_PREFIX = "stop:"
SUPERVISOR_HEARTBEAT_SECONDS = 0.2

# Every PX4 input topic (PX4 dds_topics.yaml) with its message type and rule.
# PX4's input messages are MESSAGE_VERSION 0, so the topic names carry no suffix.
SETPOINT, COMMAND, EXTERNAL_MODE, SENSOR, ESTIMATOR, REFUSED = (
    "setpoint", "command", "external_mode", "sensor", "estimator", "refused",
)
FEATURE_TOPICS: Mapping[str, tuple[str, str]] = {
    "offboard_control_mode": ("OffboardControlMode", SETPOINT),
    "trajectory_setpoint": ("TrajectorySetpoint", SETPOINT),
    "goto_setpoint": ("GotoSetpoint", SETPOINT),
    "vehicle_command": ("VehicleCommand", COMMAND),
    "vehicle_command_mode_executor": ("VehicleCommand", COMMAND),
    "register_ext_component_request": ("RegisterExtComponentRequest", EXTERNAL_MODE),
    "unregister_ext_component": ("UnregisterExtComponent", EXTERNAL_MODE),
    "arming_check_reply": ("ArmingCheckReply", EXTERNAL_MODE),
    "mode_completed": ("ModeCompleted", EXTERNAL_MODE),
    "config_overrides_request": ("ConfigOverrides", EXTERNAL_MODE),
    "config_control_setpoints": ("VehicleControlMode", EXTERNAL_MODE),
    "message_format_request": ("MessageFormatRequest", EXTERNAL_MODE),
    "distance_sensor": ("DistanceSensor", SENSOR),
    "obstacle_distance": ("ObstacleDistance", SENSOR),
    "sensor_optical_flow": ("SensorOpticalFlow", SENSOR),
    "onboard_computer_status": ("OnboardComputerStatus", SENSOR),
    "vehicle_visual_odometry": ("VehicleOdometry", ESTIMATOR),
    "vehicle_mocap_odometry": ("VehicleOdometry", ESTIMATOR),
    "aux_global_position": ("VehicleGlobalPosition", ESTIMATOR),
    # Low-level control is refused for now (D14).
    "vehicle_attitude_setpoint": ("VehicleAttitudeSetpoint", REFUSED),
    "vehicle_rates_setpoint": ("VehicleRatesSetpoint", REFUSED),
    "vehicle_thrust_setpoint": ("VehicleThrustSetpoint", REFUSED),
    "vehicle_torque_setpoint": ("VehicleTorqueSetpoint", REFUSED),
    "actuator_motors": ("ActuatorMotors", REFUSED),
    "actuator_servos": ("ActuatorServos", REFUSED),
    # Atlas owns the pilot joystick input and the ground-station heartbeat.
    "manual_control_input": ("ManualControlSetpoint", REFUSED),
    "telemetry_status": ("TelemetryStatus", REFUSED),
}
REFUSED_TOPIC_REASONS: Mapping[str, str] = {
    "manual_control_input": "Atlas owns the pilot joystick input",
    "telemetry_status": "a feature's ground-station heartbeat would hide a lost ground station",
}
ESTIMATOR_TOPICS = frozenset(name for name, (_, kind) in FEATURE_TOPICS.items() if kind == ESTIMATOR)
SENSOR_TOPICS = frozenset(name for name, (_, kind) in FEATURE_TOPICS.items() if kind == SENSOR)
# Atlas publishes these itself; only the graph check (scenario_plan.publisher_issue)
# can tell who else does.
ATLAS_INPUT_TOPICS = frozenset(REFUSED_TOPIC_REASONS)
# Topics the guard watches. Sensor inputs are always fine, and the Vicon bridge
# or the simulation feeds the estimator inputs, so the graph check covers both.
OBSERVED_TOPICS = tuple(
    name for name, (_, kind) in FEATURE_TOPICS.items()
    if kind in {SETPOINT, COMMAND, EXTERNAL_MODE, REFUSED} and name not in ATLAS_INPUT_TOPICS
)
SETPOINT_TOPICS = frozenset({"trajectory_setpoint", "goto_setpoint"})

# Modes a feature phase may allow the feature to select. Modes flown on the
# pilot sticks (Altitude, Stabilized, Acro, Manual), missions and termination
# are refused whatever a phase allows.
FEATURE_MODES = frozenset({"offboard", "position", "hold", "land", "precland", "return", "takeoff", "orbit", "external"})
# PX4 moves on by itself after some modes: Takeoff ends in Hold, a precision
# landing without its target falls back to Land.
FEATURE_MODE_FOLLOW_UPS: Mapping[str, frozenset[str]] = {
    "takeoff": frozenset({"hold"}),
    "precland": frozenset({"land"}),
}
# PX4 VehicleStatus.nav_state values and the mode names the guard uses.
NAV_STATE_MODES: Mapping[int, str] = {
    0: "manual", 1: "altitude", 2: "position", 3: "mission", 4: "hold", 5: "return", 6: "position_slow",
    10: "acro", 12: "descend", 13: "termination", 14: "offboard", 15: "stabilized", 17: "takeoff",
    18: "land", 19: "follow_target", 20: "precland", 21: "orbit", 22: "vtol_takeoff",
    **{state: "external" for state in range(23, 31)},
}


def allowed_feature_modes(modes: Iterable[str] | None) -> frozenset[str]:
    """Validate a feature phase's ``allowed_modes``; no modes means the feature may not change modes."""

    if modes is None:
        return frozenset()
    if isinstance(modes, str):
        raise TypeError("allowed_modes must be a list of mode names, not a string.")
    allowed = frozenset(modes)
    if unknown := sorted(str(mode) for mode in allowed - FEATURE_MODES):
        raise ValueError(
            f"allowed_modes may only name {', '.join(sorted(FEATURE_MODES))}; got {', '.join(unknown)}."
        )
    return allowed


def permitted_px4_modes(allowed: frozenset[str]) -> frozenset[str]:
    """PX4 modes a phase accepts from the feature, including where PX4 moves on by itself."""

    return allowed.union(*(FEATURE_MODE_FOLLOW_UPS.get(mode, frozenset()) for mode in allowed))


# Within this distance of the current height near the ground, a position
# setpoint counts as a gentle step; a deeper one would command a fast descent.
TOUCHDOWN_POSITION_STEP_M = 0.15
# A feature's Offboard stream must run this long before Atlas or the feature selects Offboard.
FEATURE_PRIMING_SECONDS = 1.5
FEATURE_PRIMING_MESSAGES = 18
# After a phase ends, the feature has this long to stop its setpoints before
# they count as fighting Atlas: it may first have to see PX4 leave Offboard.
# Measured on the feature's own message timestamps when they advance, so a
# setpoint sent in time but delayed on Wi-Fi is not refused; otherwise on arrival.
OUTSIDE_PHASE_GRACE_SECONDS = 0.5
FORCE_ARM_DISARM_MAGIC = 21196
# Atlas's own commands use this source component, so its acks and the
# feature's acks for the same command ID stay apart (PX4 addresses the ack to
# the command's source component).
ATLAS_COMPONENT_ID = 191
# Athena's runner, scenario scripts and test helpers use ATHENA_TOOL_COMPONENT_ID
# (px4_topics.vehicle_command, sim_bringup's test_support and vicon_relay).

# The ack cross-check. PX4 acknowledges every command it handles on
# /fmu/out/vehicle_command_ack, addressed to the command's source system and
# component. An ack for a command the guard never saw means a command reached
# PX4 unjudged: through the /fmu/vehicle_command service, or lost on the way
# to the laptop. An ack may overtake its command over Wi-Fi, so the guard
# waits this long before it judges an ack.
ACK_MATCH_SECONDS = 1.0
# An ack matches a command the guard saw up to this long before it.
SEEN_COMMAND_SECONDS = 10.0
# PX4 publishes these commands itself, as its own system and component (1, 1).
# Their acks are addressed to (1, 1) too, so such an ack proves nothing.
PX4_INTERNAL_COMMANDS = frozenset({
    "NAV_RETURN_TO_LAUNCH", "MISSION_START", "DO_REPOSITION", "DO_ORBIT", "DO_CHANGE_SPEED",
    "DO_PARACHUTE", "PREFLIGHT_CALIBRATION", "FIXED_MAG_CAL_YAW", "RUN_PREARM_CHECKS",
    "INJECT_FAILURE", "ARM_AUTHORIZATION_REQUEST", "START_RX_PAIR",
    "EXTERNAL_POSITION_ESTIMATE", "EXTERNAL_WIND_ESTIMATE", "SET_GPS_GLOBAL_ORIGIN",
    "SET_CAMERA_MODE", "IMAGE_START_CAPTURE", "VIDEO_START_CAPTURE", "VIDEO_STOP_CAPTURE",
    "DO_DIGICAM_CONTROL", "DO_TRIGGER_CONTROL", "DO_SET_CAM_TRIGG_DIST", "DO_SET_CAM_TRIGG_INTERVAL",
    "DO_MOUNT_CONFIGURE", "DO_MOUNT_CONTROL", "GIMBAL_DEVICE_INFORMATION", "REQUEST_MESSAGE",
    "DO_GIMBAL_MANAGER_CONFIGURE", "DO_GIMBAL_MANAGER_PITCHYAW",
    "CONTROL_HIGH_LATENCY", "LOGGING_START", "LOGGING_STOP", "PX4_INTERNAL_START",
})
# MAVLink systems that command PX4 at AAA: QGroundControl (255), the Pi's arm
# authorizer (10; drone_platform scripts/onboard/px4_arm_authorizer.py, which
# also relays the kill switch as DO_FLIGHTTERMINATION) and drone_platform's
# preparation tools in scripts/aaa_launching (250 prepare_px4_vicon_room,
# 247 aaa_px4_check, 246 upload_vicon_room_fence). Acks to them are skipped;
# an ack to any other system must match a command the guard saw.
MAVLINK_PEER_SYSTEMS = frozenset({255, 10, 250, 247, 246})
COMMAND_TOPICS = frozenset({"vehicle_command", "vehicle_command_mode_executor"})
# PX4 serves this ROS service (uxrce_dds_client/vehicle_command_srv.cpp); a
# request becomes a vehicle command without passing /fmu/in/vehicle_command.
VEHICLE_COMMAND_SERVICE = "/fmu/vehicle_command"


def px4_topic(name: str) -> str:
    return f"/fmu/in/{name}"


@dataclass(frozen=True)
class FeatureRegion:
    """Where a feature may fly: a launch-relative polygon and an optional height band.

    ``polygon`` is (north, east) metres from launch; None means the whole room
    (the saved fence minus the planning tolerance). Heights are metres above
    launch; None means the floor and the ceiling.
    """

    polygon: tuple[tuple[float, float], ...] | None = None
    min_up_m: float | None = None
    max_up_m: float | None = None

    @classmethod
    def circle(
        cls,
        radius_m: float,
        *,
        center_north_m: float = 0.0,
        center_east_m: float = 0.0,
        min_up_m: float | None = None,
        max_up_m: float | None = None,
        sides: int = 16,
    ) -> FeatureRegion:
        """A circle as the inscribed polygon, so the polygon never exceeds it."""

        if not math.isfinite(radius_m) or radius_m <= 0:
            raise ValueError("Feature region radius must be positive and finite.")
        return cls(
            tuple(
                (
                    center_north_m + radius_m * math.cos(2 * math.pi * index / sides),
                    center_east_m + radius_m * math.sin(2 * math.pi * index / sides),
                )
                for index in range(sides)
            ),
            min_up_m,
            max_up_m,
        )

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any] | None) -> FeatureRegion:
        """Read ``{"polygon": [[n, e], ...]}`` or ``{"radius_m": r, ...}`` plus optional heights."""

        if value is None:
            return cls()
        if not isinstance(value, Mapping):
            raise TypeError("A feature region must be a mapping.")

        def optional(key: str) -> float | None:
            return None if value.get(key) is None else float(value[key])

        if "radius_m" in value:
            return cls.circle(
                float(value["radius_m"]),
                center_north_m=float(value.get("center_north_m", 0.0)),
                center_east_m=float(value.get("center_east_m", 0.0)),
                min_up_m=optional("min_up_m"),
                max_up_m=optional("max_up_m"),
            )
        polygon = value.get("polygon")
        return cls(
            None if polygon is None else tuple((float(n), float(e)) for n, e in polygon),
            optional("min_up_m"),
            optional("max_up_m"),
        )

    def issues(self, *, ceiling_m: float | None, fence: FenceArea | None, tolerance_m: float) -> list[str]:
        """Check the region's own values and that its corners keep the tolerance inside the fence."""

        issues = []
        values = [value for vertex in (self.polygon or ()) for value in vertex]
        values += [value for value in (self.min_up_m, self.max_up_m) if value is not None]
        if not all(math.isfinite(value) for value in values):
            return ["Feature region values must be finite."]
        if self.polygon is not None and len(self.polygon) < 3:
            issues.append("A feature region polygon needs at least three corners.")
        low = 0.0 if self.min_up_m is None else self.min_up_m
        high = ceiling_m if self.max_up_m is None else self.max_up_m
        if low < 0:
            issues.append("Feature region min_up_m must not be negative.")
        if high is not None and low >= high:
            issues.append("Feature region min_up_m must be below max_up_m.")
        if ceiling_m is not None and high is not None and high > ceiling_m + 1e-9:
            issues.append(f"Feature region max_up_m must be at most {ceiling_m:.2f} m.")
        if fence is not None and self.polygon is not None:
            for north, east in self.polygon:
                if issue := fence.target_issue(north, east, tolerance_m):
                    issues.append(f"The feature region does not fit: {issue}")
                    break
        return issues

    def clearance_m(self, north_m: float, east_m: float) -> float:
        """Distance inside the region polygon (negative outside); infinite without one."""

        if self.polygon is None:
            return math.inf
        return polygon_clearance(self.polygon, north_m, east_m)

    def as_mapping(self) -> dict[str, Any]:
        return {
            "polygon": None if self.polygon is None else [list(vertex) for vertex in self.polygon],
            "min_up_m": self.min_up_m,
            "max_up_m": self.max_up_m,
        }


@dataclass(frozen=True)
class Verdict:
    action: str  # allow, drop or refuse
    reason: str = ""


ALLOW = Verdict("allow")


def drop(reason: str) -> Verdict:
    return Verdict("drop", reason)


def refuse(reason: str) -> Verdict:
    return Verdict("refuse", reason)


@dataclass(frozen=True)
class GuardState:
    """Everything a rule may use, read from cache when the message arrives."""

    policy: FlightPolicy
    phase: bool = False
    # Within OUTSIDE_PHASE_GRACE_SECONDS after a phase ended.
    phase_grace: bool = False
    armed: bool | None = None
    landed: bool | None = None
    offboard_primed: bool = False
    # Launch point in PX4 local NED; None before the session starts.
    origin: tuple[float, float, float] | None = None
    position: Any | None = None
    ceiling_up_m: float | None = None
    fence: FenceArea | None = None
    region: FeatureRegion | None = None
    # Modes the running phase lets the feature select (see FEATURE_MODES).
    allowed_modes: frozenset[str] = frozenset()
    # AMSL altitude of the launch reference, for commands with AMSL altitudes.
    launch_amsl_m: float | None = None
    # Home latitude, longitude and local NED position, for commands with global positions.
    home: tuple[float, float, float, float, float] | None = None
    # PX4's RTL_RETURN_ALT and RTL_DESCEND_ALT read back before flight.
    rtl_altitudes_m: tuple[float, float] | None = None
    launch_alt_above_home_m: float = 0.0

    @property
    def tolerance_m(self) -> float:
        return self.policy.fence_tolerance_m


def horizontal_issue(state: GuardState, north_m: float, east_m: float, extra_m: float = 0.0) -> str | None:
    """Launch-relative point (plus a radius) inside the region and the fence tolerance."""

    if not (math.isfinite(north_m) and math.isfinite(east_m)):
        return "a horizontal position is not finite"
    if state.region is not None and state.region.clearance_m(north_m, east_m) < extra_m - 1e-9:
        return f"{north_m:.2f} m north, {east_m:.2f} m east is outside the approved feature region"
    if state.fence is not None:
        if issue := state.fence.target_issue(north_m, east_m, state.tolerance_m + extra_m):
            return issue
    elif state.policy.max_horizontal_m is not None:
        distance = math.hypot(north_m, east_m) + extra_m
        if distance > state.policy.max_horizontal_m + 1e-9:
            return f"{distance:.2f} m from launch exceeds the {state.policy.max_horizontal_m:g} m limit"
    return None


def height_issue(state: GuardState, up_m: float) -> str | None:
    if not math.isfinite(up_m):
        return "a height is not finite"
    region = state.region or FeatureRegion()
    low = region.min_up_m
    high = state.ceiling_up_m
    if region.max_up_m is not None:
        high = region.max_up_m if high is None else min(high, region.max_up_m)
    if low is not None and up_m < low - 1e-6:
        return f"{up_m:.2f} m above launch is below the region's {low:.2f} m"
    if high is not None and up_m > high + 1e-6:
        return f"{up_m:.2f} m above launch is above the {high:.2f} m limit"
    return None


def _relative(state: GuardState, x: float, y: float, z: float) -> tuple[float, float, float]:
    assert state.origin is not None
    return x - state.origin[0], y - state.origin[1], state.origin[2] - z


def _global_to_relative(state: GuardState, latitude: float, longitude: float) -> tuple[float, float] | None:
    if state.home is None or state.origin is None:
        return None
    home_lat, home_lon, home_x, home_y, _ = state.home
    north_scale, east_scale = _metres_per_degree(home_lat)
    x = home_x + (latitude - home_lat) * north_scale
    y = home_y + (longitude - home_lon) * east_scale
    return x - state.origin[0], y - state.origin[1]


def _amsl_to_up(state: GuardState, altitude_m: float) -> float | None:
    if state.launch_amsl_m is None:
        return None
    return altitude_m - state.launch_amsl_m


def _current_relative(state: GuardState) -> tuple[float, float, float] | None:
    position = state.position
    if position is None or state.origin is None:
        return None
    return _relative(state, position.x, position.y, position.z)


# --- Setpoints -------------------------------------------------------------


def offboard_mode_verdict(message: Any) -> Verdict:
    """Position or velocity control only (D14)."""

    bypass = [
        name for name in ("attitude", "body_rate", "thrust_and_torque", "direct_actuator")
        if getattr(message, name, False)
    ]
    if bypass:
        return refuse("The feature requested Offboard " + ", ".join(bypass) + " control, which is refused for now.")
    if not (getattr(message, "position", False) or getattr(message, "velocity", False)):
        return refuse("The feature's Offboard stream enables neither position nor velocity control.")
    return ALLOW


def _touchdown_issue(state: GuardState, setpoint_up_m: float | None, descent_mps: float | None) -> str | None:
    """Within the touchdown band, commanded descent stays gentle (D13).

    ``descent_mps`` is the commanded downward speed, if the setpoint has one.
    A position far below the drone also commands a fast descent, because PX4
    drives the position error regardless of the velocity feedforward.
    """

    policy = state.policy
    current = _current_relative(state)
    if policy.touchdown_band_m is None or current is None or current[2] > policy.touchdown_band_m:
        return None
    limit = policy.touchdown_setpoint_descent_mps
    if descent_mps is not None and limit is not None and descent_mps > limit + 1e-6:
        return (
            f"The feature commanded {descent_mps:.2f} m/s descent {current[2]:.2f} m above the ground; "
            f"near the ground the limit is {limit:g} m/s."
        )
    if setpoint_up_m is not None and setpoint_up_m < current[2] - TOUCHDOWN_POSITION_STEP_M:
        return (
            f"The feature commanded a position {current[2] - setpoint_up_m:.2f} m below the drone "
            f"{current[2]:.2f} m above the ground; descend there in steps of at most "
            f"{TOUCHDOWN_POSITION_STEP_M:g} m at {limit:g} m/s, or with NAV_LAND."
        )
    return None


def outside_phase_setpoint_verdict(name: str, state: GuardState) -> Verdict:
    """A setpoint while Atlas flies: refused once the drone is armed and the grace period is over.

    PX4's position controller reads the setpoint in every position-controlled
    mode, so the feature's targets mix with Atlas's own during takeoff,
    moves and landing.
    """

    if state.armed is not True or state.phase_grace:
        return drop("no feature phase")
    return refuse(
        f"The feature published {px4_topic(name)} outside a feature phase while the drone is armed. "
        "PX4's position controller reads it in every mode, so it fights Atlas's flight. Publish "
        "setpoints only during a feature phase (for example only while PX4 is in Offboard) and stop "
        f"within {OUTSIDE_PHASE_GRACE_SECONDS:g} s after it ends."
    )


def trajectory_verdict(message: Any, state: GuardState) -> Verdict:
    # PX4's position controller reads this topic in every position-controlled
    # mode, so a phase judges it whether or not PX4 is in Offboard yet.
    if not state.phase:
        return outside_phase_setpoint_verdict("trajectory_setpoint", state)
    position = [float(value) for value in message.position]
    velocity = [float(value) for value in message.velocity]
    if not any(math.isfinite(value) for value in position + velocity):
        return refuse("The feature sent a setpoint without a position or velocity.")
    setpoint_up = None
    if all(math.isfinite(value) for value in position[:2]):
        north, east, _ = _relative(state, position[0], position[1], 0.0)
        if issue := horizontal_issue(state, north, east):
            return refuse(f"The feature commanded a position where {issue}.")
    elif any(math.isfinite(value) for value in position[:2]):
        return refuse("The feature commanded only one horizontal position axis.")
    if math.isfinite(position[2]):
        setpoint_up = state.origin[2] - position[2]
        if issue := height_issue(state, setpoint_up):
            return refuse(f"The feature commanded a height where {issue}.")
    policy = state.policy
    horizontal = [value for value in velocity[:2] if math.isfinite(value)]
    limit = policy.feature_setpoint_horizontal_mps
    if limit is not None and horizontal and math.hypot(*horizontal) > limit + 1e-6:
        return refuse(
            f"The feature commanded {math.hypot(*horizontal):.2f} m/s horizontally; the limit is {limit:g} m/s."
        )
    limit = policy.feature_setpoint_vertical_mps
    if limit is not None and math.isfinite(velocity[2]) and abs(velocity[2]) > limit + 1e-6:
        return refuse(
            f"The feature commanded {abs(velocity[2]):.2f} m/s vertically; the limit is {limit:g} m/s."
        )
    descent = velocity[2] if math.isfinite(velocity[2]) else None
    if issue := _touchdown_issue(state, setpoint_up, descent):
        return refuse(issue)
    return ALLOW


def goto_verdict(message: Any, state: GuardState) -> Verdict:
    if not state.phase:
        return outside_phase_setpoint_verdict("goto_setpoint", state)
    position = [float(value) for value in message.position]
    if not all(math.isfinite(value) for value in position):
        return refuse("The feature sent a goto setpoint without a full position.")
    north, east, up = _relative(state, *position)
    if issue := horizontal_issue(state, north, east) or height_issue(state, up):
        return refuse(f"The feature commanded a goto position where {issue}.")
    policy = state.policy
    for flag, value, limit, axis in (
        ("flag_set_max_horizontal_speed", "max_horizontal_speed", policy.feature_setpoint_horizontal_mps, "horizontal"),
        ("flag_set_max_vertical_speed", "max_vertical_speed", policy.feature_setpoint_vertical_mps, "vertical"),
    ):
        if limit is None:
            continue
        speed = float(getattr(message, value)) if getattr(message, flag) else math.nan
        if not math.isfinite(speed) or speed > limit + 1e-6:
            return refuse(
                f"A goto setpoint must set its {axis} speed limit to at most {limit:g} m/s; "
                "PX4's default cruise speed is faster."
            )
    if issue := _touchdown_issue(state, up, None):
        return refuse(issue)
    return ALLOW


def control_config_verdict(message: Any) -> Verdict:
    """An external mode's controller configuration: position or velocity control only (D14)."""

    if message.flag_control_position_enabled or message.flag_control_velocity_enabled:
        return ALLOW
    return refuse("The feature's external mode bypasses PX4's position controller, which is refused for now.")


def external_mode_verdict(name: str, message: Any, state: GuardState) -> Verdict:
    if name == "register_ext_component_request":
        if getattr(message, "enable_replace_internal_mode", False):
            return refuse(
                "The feature tried to replace a PX4 mode; Atlas and the safety pilot rely on PX4's own modes."
            )
        if getattr(message, "activate_mode_immediately", False) and not state.phase:
            return refuse("The feature tried to activate its mode while Atlas is flying.")
        return ALLOW
    if name == "config_overrides_request":
        if getattr(message, "defer_failsafes", False):
            return refuse("The feature tried to defer PX4 failsafes.")
        return ALLOW
    if name == "config_control_setpoints":
        return control_config_verdict(message)
    return ALLOW


def topic_verdict(name: str, message: Any, state: GuardState) -> Verdict:
    """The rule for one message on one feature topic, other than vehicle commands."""

    if name not in FEATURE_TOPICS:
        return refuse(f"No guard rule for /fmu/in/{name}.")
    kind = FEATURE_TOPICS[name][1]
    if kind == REFUSED:
        return refuse(REFUSED_TOPIC_REASONS.get(name, f"Low-level control on /fmu/in/{name} is refused for now."))
    # The guard does not subscribe to sensor or estimator topics (OBSERVED_TOPICS):
    # scenario_plan.publisher_issue checks who publishes them. Their rules stay
    # so that every PX4 input topic has one.
    if kind == SENSOR:
        return ALLOW
    if kind == ESTIMATOR:
        return _estimator_verdict(state, f"/fmu/in/{name} is refused")
    if kind == EXTERNAL_MODE:
        return external_mode_verdict(name, message, state)
    if name == "offboard_control_mode":
        # Streaming the heartbeat outside a phase is harmless: PX4 follows it only in Offboard.
        if not state.phase:
            return drop("no feature phase")
        return offboard_mode_verdict(message)
    if name == "trajectory_setpoint":
        return trajectory_verdict(message, state)
    if name == "goto_setpoint":
        return goto_verdict(message, state)
    return refuse(f"No guard rule for /fmu/in/{name}.")


# --- Vehicle commands ------------------------------------------------------

# Commands that change who flies or where; allowed only during a feature phase.
CommandRule = Callable[[Any, GuardState], Verdict]


def _always(reason: str) -> CommandRule:
    return lambda _message, _state: refuse(reason)


def _allow(_message: Any, _state: GuardState) -> Verdict:
    return ALLOW


_MISSION = "Missions are uploaded over MAVLink, not ROS, so Atlas cannot check their waypoints."
_FIXED_WING = "This command is for fixed-wing or VTOL vehicles."
_CONFIGURATION = "Feature commands must not change PX4's configuration, calibration or estimator origin."
_INTERNAL = "This command is internal to PX4."


def _flight_state(rule: CommandRule) -> CommandRule:
    """Respect who is flying: flight-state commands only during a feature phase."""

    def guarded(message: Any, state: GuardState) -> Verdict:
        if not state.phase:
            return refuse("Atlas is flying this step; the feature's flight commands would fight it.")
        return rule(message, state)

    guarded.__name__ = getattr(rule, "__name__", "flight_state")
    return guarded


def _unexpected_mode(mode: str, state: GuardState, detail: str) -> Verdict | None:
    """Refuse a mode the running phase does not allow; Atlas then takes over."""

    if mode in state.allowed_modes:
        return None
    allowed = ", ".join(sorted(state.allowed_modes)) or "none"
    return refuse(
        f"{detail} selects {mode}, which this feature phase does not allow (allowed_modes: {allowed})."
    )


def _landing(mode: str, command: str) -> CommandRule:
    def rule(_message: Any, state: GuardState) -> Verdict:
        # Outside a phase, landing moves toward safety: it is allowed and fails Atlas's step.
        if state.phase and (verdict := _unexpected_mode(mode, state, command)):
            return verdict
        return ALLOW

    rule.__name__ = f"_{mode}"
    return rule


# PX4 custom main modes (px4_custom_mode.h) and Auto sub modes for DO_SET_MODE.
_MAIN_MODES = {1: "manual", 2: "altitude", 3: "position", 5: "acro", 6: "offboard", 7: "stabilized", 10: "termination"}
_AUTO_SUB_MODES = {0: "mission", 2: "takeoff", 3: "hold", 4: "mission", 5: "return", 6: "land", 9: "precland"}
_EXTERNAL_SUB_MODES = range(11, 19)  # PX4_CUSTOM_SUB_MODE_EXTERNAL1..8
# MAV_STANDARD_MODE values for DO_SET_STANDARD_MODE.
_STANDARD_MODES = {1: "position", 4: "altitude", 5: "return", 6: "mission", 7: "land", 8: "takeoff"}


def _integer(value: Any) -> int | None:
    number = float(value)
    return int(number) if math.isfinite(number) and number == int(number) else None


def _target_mode(message: Any) -> str | None:
    """The mode a DO_SET_MODE selects, or None when no rule covers it."""

    base, main, sub = (_integer(getattr(message, f"param{n}")) for n in (1, 2, 3))
    if base is None or not base & 1:  # Only PX4 custom modes (MAV_MODE_FLAG_CUSTOM_MODE_ENABLED).
        return None
    if main == 4:  # Auto
        if sub in _EXTERNAL_SUB_MODES:
            return "external"
        return _AUTO_SUB_MODES.get(sub or 0)
    return _MAIN_MODES.get(main)


def _mode_verdict(mode: str | None, state: GuardState, detail: str) -> Verdict:
    if mode in FEATURE_MODES and (verdict := _unexpected_mode(mode, state, detail)):
        return verdict
    if mode in {"position", "hold", "land", "precland", "external"}:
        return ALLOW
    if mode == "offboard":
        if state.offboard_primed:
            return ALLOW
        return refuse(
            f"The feature requested Offboard before streaming OffboardControlMode for {FEATURE_PRIMING_SECONDS:g} s."
        )
    if mode in {"altitude", "stabilized", "acro", "manual"}:
        return refuse(
            f"{detail}: {mode} flies on the pilot sticks, which Atlas holds neutral during a feature phase."
        )
    if mode == "return":
        return _return_verdict(state)
    if mode == "mission":
        return refuse(_MISSION)
    if mode == "takeoff":
        return refuse("Takeoff mode climbs to PX4's MIS_TAKEOFF_ALT; send NAV_TAKEOFF with an altitude.")
    if mode == "termination":
        return refuse("Flight termination is refused.")
    return refuse(f"{detail}: no guard rule for this mode.")


def _set_mode(message: Any, state: GuardState) -> Verdict:
    mode = _target_mode(message)
    return _mode_verdict(
        mode, state,
        f"DO_SET_MODE ({float(message.param1):g}, {float(message.param2):g}, {float(message.param3):g})",
    )


def _set_standard_mode(message: Any, state: GuardState) -> Verdict:
    standard = float(message.param1)
    mode = _STANDARD_MODES.get(_integer(standard))
    if mode is None:
        return refuse(f"DO_SET_STANDARD_MODE {standard:g}: no guard rule for this mode; use DO_ORBIT for orbits.")
    return _mode_verdict(mode, state, f"DO_SET_STANDARD_MODE {standard:g}")


def _return_verdict(state: GuardState) -> Verdict:
    if state.ceiling_up_m is None:
        return ALLOW
    if state.rtl_altitudes_m is None:
        return refuse("Return is refused: PX4's return altitudes were not read back before flight.")
    highest = max(state.rtl_altitudes_m) - state.launch_alt_above_home_m
    if highest > state.ceiling_up_m + 1e-6:
        return refuse(
            f"Return is refused: PX4 returns at {max(state.rtl_altitudes_m):.2f} m above Home "
            f"(RTL_RETURN_ALT, RTL_DESCEND_ALT), above the {state.ceiling_up_m:.2f} m ceiling."
        )
    return ALLOW


def _speed_issue(state: GuardState, speed: float, what: str, *, default_ok: bool = False) -> str | None:
    limit = state.policy.max_speed_mps
    if limit is None:
        return None
    if not math.isfinite(speed) or speed < 0:
        if default_ok:
            return None
        return f"{what} must set a speed of at most {limit:g} m/s; PX4's default is faster"
    if speed > limit + 1e-6:
        return f"{what} speed {speed:.2f} m/s exceeds {limit:g} m/s"
    return None


def _takeoff(message: Any, state: GuardState) -> Verdict:
    if verdict := _unexpected_mode("takeoff", state, "NAV_TAKEOFF"):
        return verdict
    if state.landed is not True or state.armed is not True:
        return refuse("NAV_TAKEOFF is allowed only when the drone is landed and armed.")
    altitude = float(message.param7)
    if state.ceiling_up_m is not None:
        up = _amsl_to_up(state, altitude) if math.isfinite(altitude) else None
        if up is None:
            return refuse("NAV_TAKEOFF must give its altitude (param7, AMSL); PX4's default may exceed the ceiling.")
        if issue := height_issue(state, up):
            return refuse(f"NAV_TAKEOFF target: {issue}.")
    latitude, longitude = float(message.param5), float(message.param6)
    if math.isfinite(latitude) and math.isfinite(longitude):
        relative = _global_to_relative(state, latitude, longitude)
        if relative is None:
            return refuse("NAV_TAKEOFF with a position needs PX4's Home.")
        if issue := horizontal_issue(state, *relative):
            return refuse(f"NAV_TAKEOFF target: {issue}.")
    return ALLOW


def _target_position(message: Any, state: GuardState) -> tuple[float, float, float] | Verdict:
    """Launch-relative target of a command with lat (5), lon (6) and AMSL altitude (7)."""

    current = _current_relative(state)
    if current is None:
        return refuse("Atlas has no current position to check this command.")
    latitude, longitude, altitude = (float(getattr(message, f"param{n}")) for n in (5, 6, 7))
    north, east = current[:2]
    if math.isfinite(latitude) and math.isfinite(longitude):
        relative = _global_to_relative(state, latitude, longitude)
        if relative is None:
            return refuse("A command with a global position needs PX4's Home.")
        north, east = relative
    up = current[2]
    if math.isfinite(altitude):
        converted = _amsl_to_up(state, altitude)
        if converted is None:
            return refuse("A command with an AMSL altitude needs the launch altitude.")
        up = converted
    return north, east, up


def _reposition(message: Any, state: GuardState) -> Verdict:
    # PX4 switches to Hold when the change-mode flag (param2 bit 0) is set and rejects it otherwise.
    flags = _integer(message.param2)
    if flags is not None and flags & 1 and (verdict := _unexpected_mode("hold", state, "DO_REPOSITION")):
        return verdict
    target = _target_position(message, state)
    if isinstance(target, Verdict):
        return target
    if issue := horizontal_issue(state, target[0], target[1]) or height_issue(state, target[2]):
        return refuse(f"DO_REPOSITION target: {issue}.")
    if issue := _speed_issue(state, float(message.param1), "DO_REPOSITION"):
        return refuse(issue + ".")
    return ALLOW


def _change_altitude(message: Any, state: GuardState) -> Verdict:
    # PX4 switches to Hold to change altitude.
    if verdict := _unexpected_mode("hold", state, "DO_CHANGE_ALTITUDE"):
        return verdict
    altitude = float(message.param1)
    up = _amsl_to_up(state, altitude) if math.isfinite(altitude) else None
    if up is None:
        return refuse("DO_CHANGE_ALTITUDE needs a finite AMSL altitude and the launch altitude.")
    if issue := height_issue(state, up):
        return refuse(f"DO_CHANGE_ALTITUDE target: {issue}.")
    return ALLOW


def _orbit(message: Any, state: GuardState) -> Verdict:
    if verdict := _unexpected_mode("orbit", state, "DO_ORBIT"):
        return verdict
    radius = float(message.param1)
    if not math.isfinite(radius) or radius == 0:
        return refuse("DO_ORBIT must give its radius (param1).")
    target = _target_position(message, state)
    if isinstance(target, Verdict):
        return target
    if issue := horizontal_issue(state, target[0], target[1], abs(radius)) or height_issue(state, target[2]):
        return refuse(f"DO_ORBIT circle: {issue}.")
    if issue := _speed_issue(state, abs(float(message.param2)), "DO_ORBIT"):
        return refuse(issue + ".")
    return ALLOW


def _change_speed(message: Any, state: GuardState) -> Verdict:
    if issue := _speed_issue(state, float(message.param2), "DO_CHANGE_SPEED"):
        return refuse(issue + ".")
    return ALLOW


def _pause_continue(message: Any, _state: GuardState) -> Verdict:
    if float(message.param1) == 0:
        return ALLOW  # Pause holds position.
    return refuse(_MISSION)


def _arm_disarm(message: Any, state: GuardState) -> Verdict:
    action, magic = float(message.param1), float(message.param2)
    if magic == FORCE_ARM_DISARM_MAGIC:
        return refuse("Forced arming or disarming bypasses PX4's checks and is refused.")
    if action == 0:
        return ALLOW  # PX4 refuses a normal disarm in the air.
    if action != 1:
        return refuse(f"COMPONENT_ARM_DISARM with param1 {action:g}: no guard rule.")
    if state.armed is True:
        return ALLOW
    if state.landed is not True:
        return refuse("Arming is allowed only on the ground.")
    if state.policy.rearm_confirmation:
        # PX4 acts on the command before Atlas sees it, so nobody can confirm it first.
        return refuse("At AAA only the safety pilot, or Atlas after an operator confirmation, may arm.")
    return ALLOW


def _estimator_verdict(state: GuardState, detail: str | None = None) -> Verdict:
    if state.policy.estimator_inputs:
        return ALLOW
    return refuse("The Vicon bridge owns PX4's estimator inputs at AAA" + (f"; {detail}." if detail else "."))


def _estimator(_message: Any, state: GuardState) -> Verdict:
    return _estimator_verdict(state)


# Payload, camera, gimbal and diagnostics: allowed at any time.
_ANYTIME = (
    "DO_SET_ACTUATOR",  # PX4 drives only outputs assigned to "Actuator Set", never motors.
    "DO_GRIPPER", "DO_WINCH",
    "DO_CONTROL_VIDEO", "DO_DIGICAM_CONTROL", "DO_MOUNT_CONFIGURE", "DO_MOUNT_CONTROL",
    "DO_MOUNT_CONTROL_QUAT", "DO_SET_CAM_TRIGG_DIST", "DO_SET_CAM_TRIGG_INTERVAL",
    "DO_TRIGGER_CONTROL", "IMAGE_START_CAPTURE", "VIDEO_START_CAPTURE", "VIDEO_STOP_CAPTURE",
    "REQUEST_CAMERA_INFORMATION", "SET_CAMERA_MODE", "SET_CAMERA_ZOOM", "SET_CAMERA_FOCUS",
    "DO_GIMBAL_MANAGER_PITCHYAW", "DO_GIMBAL_MANAGER_CONFIGURE", "GIMBAL_DEVICE_INFORMATION",
    "NAV_ROI", "DO_SET_ROI", "DO_SET_ROI_LOCATION", "DO_SET_ROI_WPNEXT_OFFSET", "DO_SET_ROI_NONE",
    "REQUEST_MESSAGE", "LOGGING_START", "LOGGING_STOP", "RUN_PREARM_CHECKS",
)

# Flight-state commands change who flies or where; allowed only during a feature phase.
_FLIGHT_STATE_RULES: dict[str, CommandRule] = {
    "DO_SET_MODE": _set_mode,
    "DO_SET_STANDARD_MODE": _set_standard_mode,
    "NAV_TAKEOFF": _takeoff,
    "NAV_RETURN_TO_LAUNCH": lambda _message, state: (
        _unexpected_mode("return", state, "NAV_RETURN_TO_LAUNCH") or _return_verdict(state)
    ),
    "DO_REPOSITION": _reposition,
    "DO_CHANGE_ALTITUDE": _change_altitude,
    "DO_ORBIT": _orbit,
    "DO_CHANGE_SPEED": _change_speed,
    "DO_PAUSE_CONTINUE": _pause_continue,
    "COMPONENT_ARM_DISARM": _arm_disarm,
}
FLIGHT_STATE_COMMANDS = frozenset(_FLIGHT_STATE_RULES)

COMMAND_RULES: dict[str, CommandRule] = {
    **{name: _allow for name in _ANYTIME},
    # Landing always moves toward safety, so it is allowed in any step.
    "NAV_LAND": _landing("land", "NAV_LAND"),
    "NAV_PRECLAND": _landing("precland", "NAV_PRECLAND"),
    **{name: _flight_state(rule) for name, rule in _FLIGHT_STATE_RULES.items()},
    "EXTERNAL_POSITION_ESTIMATE": _estimator,
    "EXTERNAL_WIND_ESTIMATE": _estimator,
    # Missions and mission items.
    **{name: _always(_MISSION) for name in (
        "MISSION_START", "NAV_WAYPOINT", "NAV_LOITER_UNLIM", "NAV_LOITER_TURNS", "NAV_LOITER_TIME",
        "NAV_DELAY", "NAV_LAST", "NAV_PATHPLANNING", "NAV_GUIDED_LIMITS", "NAV_GUIDED_MASTER",
        "DO_GUIDED_LIMITS", "DO_GUIDED_MASTER", "CONDITION_DELAY", "CONDITION_CHANGE_ALT",
        "CONDITION_DISTANCE", "CONDITION_YAW", "CONDITION_LAST", "CONDITION_GATE", "DO_JUMP",
        "DO_LAND_START", "DO_LAST", "OBLIQUE_SURVEY", "PAYLOAD_PREPARE_DEPLOY",
        "PAYLOAD_CONTROL_DEPLOY",
    )},
    **{name: _always(_FIXED_WING) for name in (
        "DO_FIGUREEIGHT", "NAV_VTOL_TAKEOFF", "NAV_VTOL_LAND", "DO_VTOL_TRANSITION", "DO_GO_AROUND",
        "DO_INVERTED_FLIGHT",
    )},
    # Always refused: they remove control, safety or the references Atlas's limits depend on.
    "DO_FLIGHTTERMINATION": _always("Flight termination is refused."),
    "DO_PARACHUTE": _always("Parachute commands are refused."),
    "PREFLIGHT_REBOOT_SHUTDOWN": _always("Reboot and shutdown are refused."),
    "DO_MOTOR_TEST": _always("Motor tests are refused."),
    "ACTUATOR_TEST": _always("Actuator tests are refused."),
    "CONFIGURE_ACTUATOR": _always(_CONFIGURATION),
    "DO_SET_HOME": _always("Moving Home is refused; Atlas's height limits depend on it."),
    "DO_FENCE_ENABLE": _always("Changing PX4's geofence is refused."),
    "DO_SET_PARAMETER": _always(_CONFIGURATION),
    "PREFLIGHT_CALIBRATION": _always(_CONFIGURATION),
    "PREFLIGHT_SET_SENSOR_OFFSETS": _always(_CONFIGURATION),
    "PREFLIGHT_UAVCAN": _always(_CONFIGURATION),
    "PREFLIGHT_STORAGE": _always(_CONFIGURATION),
    "FIXED_MAG_CAL_YAW": _always(_CONFIGURATION),
    "SET_GPS_GLOBAL_ORIGIN": _always(_CONFIGURATION),
    "START_RX_PAIR": _always(_CONFIGURATION),
    "INJECT_FAILURE": _always("Injecting failures is refused."),
    "ARM_AUTHORIZATION_REQUEST": _always("Arming authorization belongs to the AAA arming authorizer."),
    "CONTROL_HIGH_LATENCY": _always("Changing PX4's telemetry link is refused."),
    "DO_SET_RELAY": _always("Relays have no guard rule yet; use DO_SET_ACTUATOR."),
    "DO_REPEAT_RELAY": _always("Relays have no guard rule yet; use DO_SET_ACTUATOR."),
    "DO_REPEAT_SERVO": _always("Servo commands have no guard rule yet; use DO_SET_ACTUATOR."),
    "CUSTOM_0": _always("Custom commands have no guard rule."),
    "CUSTOM_1": _always("Custom commands have no guard rule."),
    "CUSTOM_2": _always("Custom commands have no guard rule."),
    "PX4_INTERNAL_START": _always(_INTERNAL),
    "SET_NAV_STATE": _always(_INTERNAL),
}

def command_names(message_type: Any) -> dict[int, str]:
    """VehicleCommand IDs to names without the VEHICLE_CMD_ prefix."""

    return {
        int(getattr(message_type, attribute)): attribute.removeprefix("VEHICLE_CMD_")
        for attribute in dir(message_type)
        if attribute.startswith("VEHICLE_CMD_")
        and not attribute.startswith("VEHICLE_CMD_RESULT_")
        and isinstance(getattr(message_type, attribute), int)
    }


def command_verdict(message: Any, state: GuardState, names: Mapping[int, str]) -> Verdict:
    command = int(message.command)
    name = names.get(command)
    rule = COMMAND_RULES.get(name) if name is not None else None
    if rule is None:
        return refuse(f"No guard rule for vehicle command {command}" + (f" ({name})" if name else "") + ".")
    verdict = rule(message, state)
    if verdict.action == "refuse" and name:
        return refuse(f"{name}: {verdict.reason}")
    return verdict


# --- Measured state during a feature phase --------------------------------


def measured_violation(position: Any, state: GuardState, *, braking_seconds: float) -> str | None:
    """Region, speed, touchdown and braking-projection checks on the measured drone."""

    north, east, up = _relative(state, position.x, position.y, position.z)
    policy = state.policy
    tolerance = state.tolerance_m
    region = state.region or FeatureRegion()
    if region.polygon is not None and region.clearance_m(north, east) < -tolerance:
        return f"The drone left the feature region at {north:.2f} m north, {east:.2f} m east."
    ceiling = state.ceiling_up_m
    limits = [value for value in (ceiling, region.max_up_m) if value is not None]
    high = min(limits) if limits else None
    if high is not None and up > high + tolerance:
        return f"The drone climbed to {up:.2f} m, above the {high:.2f} m limit."
    if region.min_up_m is not None and state.landed is False and up < region.min_up_m - tolerance:
        return f"The drone descended to {up:.2f} m, below the region's {region.min_up_m:.2f} m."
    horizontal_speed = math.hypot(position.vx, position.vy)
    limit = policy.feature_measured_horizontal_mps
    if limit is not None and horizontal_speed > limit:
        return f"The drone reached {horizontal_speed:.2f} m/s horizontally."
    limit = policy.feature_measured_vertical_mps
    if limit is not None and abs(position.vz) > limit:
        return f"The drone reached {abs(position.vz):.2f} m/s vertically."
    if (
        policy.touchdown_band_m is not None
        and up <= policy.touchdown_band_m
        and state.landed is False
        and position.vz > (policy.touchdown_measured_descent_mps or math.inf)
    ):
        return (
            f"The drone descended at {position.vz:.2f} m/s {up:.2f} m above the ground; "
            f"touchdowns are limited to {policy.touchdown_measured_descent_mps:g} m/s."
        )
    projected_north = north + position.vx * braking_seconds
    projected_east = east + position.vy * braking_seconds
    projected_up = up - position.vz * braking_seconds
    if state.fence is not None:
        outside = state.fence.clearance_m(projected_north, projected_east) < 0
    elif policy.max_horizontal_m is not None:
        outside = math.hypot(projected_north, projected_east) > policy.max_horizontal_m
    else:
        outside = False
    if outside or (ceiling is not None and projected_up > ceiling):
        return "The drone is heading out of the Atlas flight envelope."
    return None


# --- The guard -------------------------------------------------------------

COUNT_KINDS = ("allowed", "refused", "idle", "outside_phase")


def count_totals(counts: Mapping[str, int]) -> dict[str, int]:
    """Totals of the guard's ``<kind>:<topic>`` counters for each kind in ``COUNT_KINDS``."""

    return {kind: sum(v for k, v in counts.items() if k.startswith(f"{kind}:")) for kind in COUNT_KINDS}



@dataclass
class _Stream:
    times: deque[float] = field(default_factory=lambda: deque(maxlen=200))
    last_at: float | None = None


@dataclass
class FeaturePhaseState:
    """The guard's view of one running feature phase."""

    region: FeatureRegion | None
    allowed_modes: frozenset[str] = frozenset()
    started_at: float = field(default_factory=time.monotonic)
    offboard: _Stream = field(default_factory=_Stream)
    setpoints: _Stream = field(default_factory=_Stream)
    flight_commands: int = 0
    requests: list[str] = field(default_factory=list)


class FeatureGuard:
    """Watch one feature's PX4 inputs and stop the feature when it breaks a rule.

    The guard subscribes to the ``/fmu/in/*`` topics in ``OBSERVED_TOPICS``
    for the whole session, on its own callback group, so its rules never wait
    behind the 20 Hz pilot stream. It sends the feature supervisor a heartbeat
    while the session is open. ``session`` supplies the cached state and
    recognises Atlas's own messages.
    """

    def __init__(self, session: Any, *, on_event: Callable[[str, str], None] | None = None) -> None:
        self._session = session
        self._on_event = on_event
        self._lock = threading.RLock()
        self._subscriptions: list[Any] = []
        self._supervisor: Any | None = None
        self._heartbeat: Any | None = None
        import px4_msgs.msg as px4

        self._names: dict[int, str] = command_names(px4.VehicleCommand)
        self._types: dict[str, Any] = {
            name: getattr(px4, FEATURE_TOPICS[name][0]) for name in OBSERVED_TOPICS
            if hasattr(px4, FEATURE_TOPICS[name][0])
        }
        self.phase: FeaturePhaseState | None = None
        self.fault: str | None = None
        self.stopped: str | None = None
        self.counts: Counter[str] = Counter()
        self.last_refusals: deque[str] = deque(maxlen=10)
        self.land_requested: str | None = None
        self._phase_ended_at: float | None = None
        # First and last timestamps of the setpoints the last phase accepted, in the feature's own clock.
        self._phase_stamps: tuple[int, int] | None = None
        # The ack cross-check: when each (command, source system, source
        # component) was last seen, and the acks still waiting to be judged.
        # A mode executor's commands are keyed with system None: PX4 replaces
        # their source system with its own.
        self._seen_commands: dict[tuple[int, int | None, int], float] = {}
        self._pending_acks: list[tuple[float, Any]] = []
        self._started_at = time.monotonic()
        self._closed = False

    # Setup -----------------------------------------------------------------

    def start(self) -> None:
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from std_msgs.msg import String

        node = self._session.node
        group = MutuallyExclusiveCallbackGroup()
        # Best effort matches every publisher; commands get enough depth for a burst.
        command_qos = QoSProfile(depth=20, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name, message_type in self._types.items():
            qos = qos_profile_sensor_data if FEATURE_TOPICS[name][1] == SETPOINT else command_qos
            self._subscriptions.append(node.create_subscription(
                message_type, self._session.topic_for_message(px4_topic(name), message_type),
                lambda message, name=name: self.receive(name, message), qos, callback_group=group,
            ))
        self._subscriptions.append(node.create_subscription(
            String, FEATURE_REQUEST_TOPIC, self._on_request, command_qos, callback_group=group,
        ))
        reliable = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
        self._supervisor = node.create_publisher(String, FEATURE_SUPERVISOR_TOPIC, reliable)
        self._started_at = time.monotonic()
        self._heartbeat = node.create_timer(
            SUPERVISOR_HEARTBEAT_SECONDS, self._tick,
            clock=Clock(clock_type=ClockType.STEADY_TIME), callback_group=group,
        )

    def _tick(self) -> None:
        self.check_acks()
        if self.stopped is None:
            self._tell_supervisor(SUPERVISOR_HEARTBEAT)

    def close(self) -> None:
        with self._lock:
            self._closed = True
            self.phase = None
        node = self._session.node
        if self._heartbeat is not None:
            node.destroy_timer(self._heartbeat)
            self._heartbeat = None
        if self._supervisor is not None and self.stopped is None:
            # The session ends cleanly: the feature may keep running without a heartbeat.
            self._tell_supervisor(SUPERVISOR_RELEASE)
            try:
                from rclpy.duration import Duration

                self._supervisor.wait_for_all_acked(Duration(seconds=0.5))
            except Exception:  # noqa: BLE001, S110 - best effort; the runner stops the feature anyway.
                pass
        for subscription in self._subscriptions:
            node.destroy_subscription(subscription)
        if self._supervisor is not None:
            node.destroy_publisher(self._supervisor)
        self._subscriptions = []
        self._supervisor = None

    def confirm_supervisor(self, timeout_seconds: float = 2.0) -> bool:
        """Whether the feature supervisor has received a heartbeat; blocks up to ``timeout_seconds``.

        The supervisor stops watching PX4's arming on Atlas's first heartbeat
        (``--kill-on-arm-without-atlas``), so arming must wait for it.
        """

        from rclpy.duration import Duration

        publisher = self._supervisor
        if publisher is None or self.stopped is not None:
            return False
        deadline = time.monotonic() + timeout_seconds
        while publisher.get_subscription_count() < 1:
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.05)
        self._tell_supervisor(SUPERVISOR_HEARTBEAT)
        remaining = max(0.0, deadline - time.monotonic())
        return bool(publisher.wait_for_all_acked(Duration(seconds=remaining)))

    def _tell_supervisor(self, text: str) -> None:
        from std_msgs.msg import String

        publisher = self._supervisor
        if publisher is not None:
            publisher.publish(String(data=text))

    def stop_feature(self, reason: str) -> None:
        """Have the supervisor kill the feature; Atlas takes over. Never blocks."""

        with self._lock:
            if self.stopped is not None:
                return
            self.stopped = reason
            if self._heartbeat is not None:
                self._heartbeat.cancel()
        self._tell_supervisor(SUPERVISOR_STOP_PREFIX + " ".join(reason.split())[:400])
        self._event("feature_stopped", reason)

    # Phases ----------------------------------------------------------------

    def begin_phase(
        self, region: FeatureRegion | None, allowed_modes: Iterable[str] | None = None,
    ) -> FeaturePhaseState:
        with self._lock:
            if self.phase is not None:
                raise RuntimeError("A feature phase is already running")
            if self.stopped is not None:
                raise RuntimeError(f"Atlas stopped the feature earlier in this session: {self.stopped}")
            self.phase = FeaturePhaseState(region, allowed_feature_modes(allowed_modes))
            self.land_requested = None
            self._phase_stamps = None
            return self.phase

    def end_phase(self) -> None:
        with self._lock:
            if self.phase is not None:
                self._phase_ended_at = time.monotonic()
            self.phase = None

    def _in_grace(self, message: Any) -> bool:
        """Whether a setpoint outside a phase belongs to the phase that just ended.

        A setpoint stamped within the grace period after the phase's last
        accepted one was sent in time, however late Wi-Fi delivers it. Stamps
        count only if they advanced during the phase; a feature that stamps 0
        or a constant is judged on arrival instead.
        """

        ended = self._phase_ended_at
        if ended is None:
            return False
        if time.monotonic() - ended <= OUTSIDE_PHASE_GRACE_SECONDS:
            return True
        stamps = self._phase_stamps
        stamp = int(getattr(message, "timestamp", 0))
        return (
            stamps is not None and stamps[1] > stamps[0] and stamp > 0
            and stamp <= stamps[1] + int(OUTSIDE_PHASE_GRACE_SECONDS * 1_000_000)
        )

    def offboard_primed(self, phase: FeaturePhaseState | None = None) -> bool:
        phase = phase or self.phase
        if phase is None:
            return False
        now = time.monotonic()
        # Each phase has its own stream, so every time in it is from this phase.
        recent = list(phase.offboard.times)
        timeout = self._session.policy.feature_stream_timeout_seconds or 1.0
        return (
            len(recent) >= FEATURE_PRIMING_MESSAGES
            and recent[-1] - recent[0] >= FEATURE_PRIMING_SECONDS
            and now - recent[-1] <= timeout
        )

    # Messages --------------------------------------------------------------

    def _on_request(self, message: Any) -> None:
        request = str(message.data).strip()
        with self._lock:
            if self.phase is None:
                return
            if request not in FEATURE_REQUESTS:
                self._refuse("request", f"Unknown feature request {request!r}; use done or land_request.")
                return
            self.phase.requests.append(request)

    def receive(self, name: str, message: Any) -> None:
        if name in COMMAND_TOPICS:
            # Atlas's own commands count too: their acks must find them.
            self.note_command(message, mode_executor=name == "vehicle_command_mode_executor")
        if self._session.published_by_atlas(name, message):
            return
        with self._lock:
            if self._closed:
                return
            state = self._session.guard_state(self.phase)
            if self.phase is None and name in SETPOINT_TOPICS and self._in_grace(message):
                state = replace(state, phase_grace=True)
            if name in COMMAND_TOPICS:
                verdict = command_verdict(message, state, self._names)
            else:
                verdict = topic_verdict(name, message, state)
            if verdict.action == "allow":
                self._allowed(name, message)
            elif verdict.action == "drop":
                if name in SETPOINT_TOPICS and not state.phase:
                    self._finding(name)
                else:
                    self.counts[f"idle:{name}"] += 1
            else:
                self._refuse(name, verdict.reason)

    # The ack cross-check ---------------------------------------------------

    def note_command(self, message: Any, *, mode_executor: bool = False) -> None:
        """Remember a vehicle command PX4 may acknowledge."""

        system = None if mode_executor else int(message.source_system)
        key = int(message.command), system, int(message.source_component)
        now = time.monotonic()
        with self._lock:
            self._seen_commands[key] = now
            if len(self._seen_commands) > 256:
                cutoff = now - SEEN_COMMAND_SECONDS - ACK_MATCH_SECONDS
                self._seen_commands = {k: at for k, at in self._seen_commands.items() if at >= cutoff}

    def on_ack(self, ack: Any) -> None:
        """Queue one PX4 vehicle_command_ack; ``check_acks`` judges it later."""

        if bool(getattr(ack, "from_external", False)):
            # A MAVLink component answering one of PX4's own commands.
            return
        with self._lock:
            if not self._closed:
                self._pending_acks.append((time.monotonic(), ack))

    def check_acks(self, now: float | None = None) -> None:
        """Judge the acks that had ``ACK_MATCH_SECONDS`` for their command to arrive."""

        now = time.monotonic() if now is None else now
        with self._lock:
            if self._closed:
                return
            due = [(at, ack) for at, ack in self._pending_acks if now - at >= ACK_MATCH_SECONDS]
            self._pending_acks = [(at, ack) for at, ack in self._pending_acks if now - at < ACK_MATCH_SECONDS]
            unseen = [ack for at, ack in due if self._unseen_ack(at, ack)]
        for ack in unseen:
            self._unseen_command(ack)

    def _unseen_ack(self, at: float, ack: Any) -> bool:
        if at - self._started_at < ACK_MATCH_SECONDS:
            # The command may have been sent before the guard subscribed.
            return False
        identity = getattr(self._session, "px4_identity", None)
        own_system, own_component = identity() if identity is not None else (1, 1)
        system, component = int(ack.target_system), int(ack.target_component)
        if system in MAVLINK_PEER_SYSTEMS:
            # The ground station's or the arm authorizer's command. A feature
            # may not talk MAVLink (aaa_workflow's standalone check).
            return False
        command = int(ack.command)
        if (system, component) == (own_system, own_component) and self._names.get(command) in PX4_INTERNAL_COMMANDS:
            return False
        for key in ((command, system, component), (command, None, component)):
            seen = self._seen_commands.get(key)
            if seen is not None and seen >= at - SEEN_COMMAND_SECONDS:
                return False
        return True

    def _unseen_command(self, ack: Any) -> None:
        command = int(ack.command)
        name = self._names.get(command, str(command))
        source = f"system {int(ack.target_system)}, component {int(ack.target_component)}"
        accepted = int(ack.result) in (0, 5)  # VEHICLE_CMD_RESULT_ACCEPTED, _IN_PROGRESS
        text = (
            f"PX4 {'accepted' if accepted else f'answered (result {int(ack.result)})'} vehicle command "
            f"{name} from {source}, but Atlas never received that command on /fmu/in/vehicle_command. "
            f"It reached PX4 unjudged: sent through PX4's {VEHICLE_COMMAND_SERVICE} service, or lost "
            "on the link to Atlas. Publish vehicle commands to /fmu/in/vehicle_command only."
        )
        with self._lock:
            self.counts[f"unseen:{name}"] += 1
            if accepted and name not in _ANYTIME:
                self._fail("refused:unseen_command", text)
                return
        self._event("feature_finding", text)

    def _allowed(self, name: str, message: Any) -> None:
        if self.phase is not None:
            # Offboard priming and stream loss count only messages a phase accepts.
            stream = (
                self.phase.offboard if name == "offboard_control_mode"
                else self.phase.setpoints if name in SETPOINT_TOPICS
                else None
            )
            if stream is not None:
                now = time.monotonic()
                stream.times.append(now)
                stream.last_at = now
            if name in SETPOINT_TOPICS and (stamp := int(getattr(message, "timestamp", 0))) > 0:
                first = stamp if self._phase_stamps is None else self._phase_stamps[0]
                last = stamp if self._phase_stamps is None else max(stamp, self._phase_stamps[1])
                self._phase_stamps = (first, last)
        if FEATURE_TOPICS[name][1] == COMMAND:
            command = self._names.get(int(message.command), str(message.command))
            if self.phase is not None and command in FLIGHT_STATE_COMMANDS:
                self.phase.flight_commands += 1
            if command in {"NAV_LAND", "NAV_PRECLAND"} and self.phase is None:
                self.land_requested = command
            self._event("feature_command", command)
        self.counts[f"allowed:{name}"] += 1

    def _finding(self, name: str) -> None:
        """Setpoints outside a phase while disarmed or just after a phase: harmless, but reported."""

        key = f"outside_phase:{name}"
        if not self.counts[key]:
            self._event(
                "feature_finding",
                f"The feature published {px4_topic(name)} outside a feature phase while the drone was "
                f"disarmed or within {OUTSIDE_PHASE_GRACE_SECONDS:g} s after a phase. Atlas refuses "
                "such setpoints while the drone is armed, because PX4's position controller reads them "
                "in every mode.",
            )
        self.counts[key] += 1

    def _publishers(self, name: str) -> list[str]:
        if name == "request":
            topic = FEATURE_REQUEST_TOPIC
        else:
            topic = self._session.topic_for_message(px4_topic(name), self._types[name])
        node = self._session.node
        own = f"{node.get_namespace().rstrip('/')}/{node.get_name()}"
        try:
            return sorted({publisher_name(info) for info in node.get_publishers_info_by_topic(topic)} - {own})
        except Exception:  # noqa: BLE001 - the refusal must not depend on the graph query.
            return []

    def _refuse(self, name: str, reason: str) -> None:
        topic = FEATURE_REQUEST_TOPIC if name == "request" else px4_topic(name)
        nodes = self._publishers(name)
        text = f"Atlas refused {topic} from {', '.join(nodes) or 'an unknown node'}: {reason}"
        self._fail(f"refused:{name}", text)

    def _fail(self, key: str, text: str) -> None:
        self.counts[key] += 1
        self.last_refusals.append(text)
        if self.fault is None:
            self.fault = text
            self._event("feature_refused", text)
            self._session.take_over_feature(text)

    def _event(self, kind: str, message: str) -> None:
        if self._on_event is not None:
            try:
                self._on_event(kind, message)
            except Exception:  # noqa: BLE001, S110 - events are diagnostics; the guard keeps running.
                pass

    def stats(self) -> dict[str, Any]:
        with self._lock:
            return {
                **count_totals(self.counts),
                "by_topic": dict(sorted(self.counts.items())),
                "refusals": list(self.last_refusals),
                "stopped": self.stopped,
            }
