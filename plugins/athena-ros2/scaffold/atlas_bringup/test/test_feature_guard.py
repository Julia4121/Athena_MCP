"""Atlas's feature guard: every PX4 input a feature sends has a rule, and harmful ones are refused."""

from __future__ import annotations

import math
import threading
import time
from types import SimpleNamespace

import pytest
from atlas_bringup import feature_guard as guard_module
from atlas_bringup.feature_guard import (
    COMMAND_RULES,
    ESTIMATOR_TOPICS,
    FEATURE_TOPICS,
    FORCE_ARM_DISARM_MAGIC,
    SIMULATION_FEATURE_TOPICS,
    FeatureGuard,
    FeatureRegion,
    GuardState,
    command_names,
    command_verdict,
    feature_remap_arguments,
    topic_verdict,
)
from atlas_bringup.flight_policy import FlightPolicy
from atlas_bringup.portable_maneuvers import maneuver_diagnostics
from atlas_bringup.scenario_plan import publisher_issue
from px4_msgs import msg as px4_msg
from px4_msgs.msg import (
    GotoSetpoint,
    OffboardControlMode,
    RegisterExtComponentRequest,
    TrajectorySetpoint,
    VehicleCommand,
)

from .fake_px4 import ISOLATED_ENVIRONMENT

NAMES = command_names(VehicleCommand)
AAA = FlightPolicy.AAA


@pytest.fixture
def isolated(monkeypatch, tmp_path):
    monkeypatch.setenv("ATHENA_SIMULATION_RUN_DIR", str(tmp_path))
    for key, value in ISOLATED_ENVIRONMENT.items():
        monkeypatch.setenv(key, value)


def _position(north=0.0, east=0.0, up=1.0, vx=0.0, vy=0.0, vz=0.0):
    return SimpleNamespace(x=north, y=east, z=-up, vx=vx, vy=vy, vz=vz)


def _state(policy=AAA, **overrides) -> GuardState:
    values = {
        "policy": policy, "phase": True, "armed": True, "landed": False, "nav_state": 14,
        "feature_setpoints_active": True, "offboard_primed": True, "origin": (0.0, 0.0, 0.0),
        "position": _position(), "ceiling_up_m": None if policy.max_up_m is None else 1.8,
        "launch_amsl_m": 400.0, "home": (47.0, 8.0, 0.0, 0.0, 0.0), "rtl_altitudes_m": (1.5, 1.5),
    }
    return GuardState(**{**values, **overrides})


def _command(name: str, *parameters: float) -> VehicleCommand:
    message = VehicleCommand(command=getattr(VehicleCommand, f"VEHICLE_CMD_{name}"))
    for number in range(1, 8):
        setattr(message, f"param{number}", math.nan)
    for number, value in enumerate(parameters, 1):
        setattr(message, f"param{number}", float(value))
    return message


def _verdict(name: str, *parameters: float, **state):
    return command_verdict(_command(name, *parameters), _state(**state), NAMES)


def _setpoint(north=0.0, east=0.0, up=1.0, velocity=(math.nan,) * 3):
    return TrajectorySetpoint(position=[north, east, -up], velocity=list(velocity), acceleration=[math.nan] * 3)


# Coverage --------------------------------------------------------------------


def test_every_px4_vehicle_command_has_a_rule():
    missing = sorted(set(NAMES.values()) - set(COMMAND_RULES))
    assert not missing, f"No guard rule for {missing}"
    assert len(NAMES) > 100


def test_an_unknown_command_id_is_refused_loudly():
    verdict = command_verdict(VehicleCommand(command=60_123), _state(), NAMES)
    assert verdict.action == "refuse" and "60123" in verdict.reason


def test_every_feature_topic_is_a_px4_input_message():
    for name, (message_type, _kind) in FEATURE_TOPICS.items():
        assert hasattr(px4_msg, message_type), name
    remaps = feature_remap_arguments()
    assert "/fmu/in/trajectory_setpoint:=/atlas/feature/trajectory_setpoint" in remaps


def test_simulation_remaps_control_but_leaves_sensors_and_estimator_inputs_to_px4():
    assert "trajectory_setpoint" in SIMULATION_FEATURE_TOPICS
    assert "vehicle_command" in SIMULATION_FEATURE_TOPICS
    assert "manual_control_input" in SIMULATION_FEATURE_TOPICS  # Remapped so it is refused.
    assert not ESTIMATOR_TOPICS & set(SIMULATION_FEATURE_TOPICS)
    assert ESTIMATOR_TOPICS


# Who is flying ----------------------------------------------------------------


@pytest.mark.parametrize("name", ["DO_SET_MODE", "NAV_TAKEOFF", "DO_REPOSITION", "COMPONENT_ARM_DISARM"])
def test_flight_commands_are_refused_while_atlas_flies(name):
    verdict = _verdict(name, 1, 3, phase=False)
    assert verdict.action == "refuse" and "would fight it" in verdict.reason


@pytest.mark.parametrize("name", ["NAV_LAND", "NAV_PRECLAND"])
def test_landing_is_forwarded_at_any_time(name):
    assert _verdict(name, phase=False).action == "forward"


def test_payload_commands_are_forwarded_and_dangerous_ones_never_are():
    assert _verdict("DO_SET_ACTUATOR", 0.5, phase=False).action == "forward"
    assert _verdict("IMAGE_START_CAPTURE", phase=False).action == "forward"
    for name in ("DO_FLIGHTTERMINATION", "DO_SET_HOME", "DO_SET_PARAMETER", "DO_MOTOR_TEST", "MISSION_START"):
        assert _verdict(name, 1).action == "refuse", name


# Modes -------------------------------------------------------------------------


def test_mode_changes_follow_the_mode_rules():
    assert _verdict("DO_SET_MODE", 1, 3).action == "forward"  # Position
    assert _verdict("DO_SET_MODE", 1, 4, 6).action == "forward"  # Auto Land
    assert _verdict("DO_SET_MODE", 1, 4, 3).action == "forward"  # Auto Hold
    assert _verdict("DO_SET_MODE", 1, 4, 11).action == "forward"  # External mode 1
    assert _verdict("DO_SET_MODE", 1, 6).action == "forward"  # Offboard, primed
    assert "streaming" in _verdict("DO_SET_MODE", 1, 6, offboard_primed=False).reason
    assert "pilot sticks" in _verdict("DO_SET_MODE", 1, 2).reason  # Altitude
    assert "termination" in _verdict("DO_SET_MODE", 1, 10).reason
    assert "MIS_TAKEOFF_ALT" in _verdict("DO_SET_STANDARD_MODE", 8).reason
    assert _verdict("DO_SET_STANDARD_MODE", 7).action == "forward"


def test_return_is_forwarded_only_below_the_ceiling():
    assert _verdict("NAV_RETURN_TO_LAUNCH").action == "forward"
    # The AAA launcher's values: return at 1.5 m, descend to 1.0 m above Home.
    assert _verdict("NAV_RETURN_TO_LAUNCH", rtl_altitudes_m=(1.5, 1.0), launch_alt_above_home_m=0.2).action == "forward"
    refused = _verdict("NAV_RETURN_TO_LAUNCH", rtl_altitudes_m=(2.5, 2.5))
    assert refused.action == "refuse" and "ceiling" in refused.reason
    assert "read back" in _verdict("DO_SET_MODE", 1, 4, 5, rtl_altitudes_m=None).reason
    assert _verdict("NAV_RETURN_TO_LAUNCH", policy=FlightPolicy.AAA, ceiling_up_m=None).action == "forward"


# Takeoff, arming, moves --------------------------------------------------------


def test_takeoff_is_forwarded_on_the_ground_with_an_altitude_under_the_ceiling():
    ground = {"landed": True, "armed": True}
    assert _verdict("NAV_TAKEOFF", 0, 0, 0, math.nan, math.nan, math.nan, 401.2, **ground).action == "forward"
    assert "ceiling" in _verdict("NAV_TAKEOFF", **ground).reason
    assert "limit" in _verdict("NAV_TAKEOFF", 0, 0, 0, math.nan, math.nan, math.nan, 402.5, **ground).reason
    assert "landed and armed" in _verdict("NAV_TAKEOFF", 0, 0, 0, math.nan, math.nan, math.nan, 401.0).reason


def test_arming_rules(isolated):
    ground = {"landed": True, "armed": False}
    assert _verdict("COMPONENT_ARM_DISARM", 1, **ground).action == "confirm"
    assert _verdict("COMPONENT_ARM_DISARM", 1, policy=FlightPolicy.open(), **ground).action == "forward"
    assert "ground" in _verdict("COMPONENT_ARM_DISARM", 1, landed=False, armed=False).reason
    assert "Forced" in _verdict("COMPONENT_ARM_DISARM", 0, FORCE_ARM_DISARM_MAGIC).reason
    assert _verdict("COMPONENT_ARM_DISARM", 0).action == "forward"  # PX4 refuses it in the air.


def test_reposition_orbit_and_speed_stay_inside_the_limits():
    assert _verdict("DO_REPOSITION", 0.5).action == "forward"
    assert "speed" in _verdict("DO_REPOSITION").reason  # PX4's default speed is faster.
    assert "exceeds" in _verdict("DO_REPOSITION", 1.5).reason
    assert _verdict("DO_ORBIT", 1.0, 0.5).action == "forward"
    assert "limit" in _verdict("DO_ORBIT", 3.5, 0.5).reason  # Circle beyond 3 m.
    assert _verdict("DO_CHANGE_SPEED", 1, 0.8).action == "forward"
    assert _verdict("DO_CHANGE_SPEED", 1, 2.0).action == "refuse"
    assert "limit" in _verdict("DO_CHANGE_ALTITUDE", 402.0).reason


# Setpoints and topics -----------------------------------------------------------


def test_setpoints_follow_the_region_speed_and_touchdown_rules():
    state = _state(region=FeatureRegion.circle(1.0))
    assert topic_verdict("trajectory_setpoint", _setpoint(0.5), state).action == "forward"
    assert "feature region" in topic_verdict("trajectory_setpoint", _setpoint(1.5), state).reason
    assert "above" in topic_verdict("trajectory_setpoint", _setpoint(up=2.0), state).reason
    fast = _setpoint(velocity=(1.2, 0.0, math.nan))
    assert "horizontally" in topic_verdict("trajectory_setpoint", fast, state).reason
    assert topic_verdict("trajectory_setpoint", _setpoint(), _state(phase=False)).action == "drop"
    assert topic_verdict("trajectory_setpoint", _setpoint(), _state(feature_setpoints_active=False)).action == "drop"
    low = _state(position=_position(up=0.3))
    assert "below the drone" in topic_verdict("trajectory_setpoint", _setpoint(up=0.0), low).reason
    assert topic_verdict("trajectory_setpoint", _setpoint(up=0.2), low).action == "forward"
    descend = _setpoint(velocity=(math.nan, math.nan, 0.4))
    descend.position = [math.nan] * 3
    assert "descent" in topic_verdict("trajectory_setpoint", descend, low).reason


def test_open_setpoints_have_no_limits(isolated):
    state = _state(policy=FlightPolicy.open())
    assert topic_verdict("trajectory_setpoint", _setpoint(20.0, up=8.0, velocity=(5.0, 0, 0)), state).action == "forward"


def test_goto_setpoints_must_bound_their_speed_at_aaa():
    goto = GotoSetpoint(position=[0.5, 0.0, -1.0])
    assert "speed limit" in topic_verdict("goto_setpoint", goto, _state()).reason
    goto.flag_set_max_horizontal_speed = goto.flag_set_max_vertical_speed = True
    goto.max_horizontal_speed, goto.max_vertical_speed = 0.8, 0.4
    assert topic_verdict("goto_setpoint", goto, _state()).action == "forward"


def test_low_level_and_pilot_inputs_are_refused(isolated):
    assert "attitude" in topic_verdict("offboard_control_mode", OffboardControlMode(attitude=True), _state()).reason
    assert topic_verdict("offboard_control_mode", OffboardControlMode(position=True), _state()).action == "forward"
    assert "joystick" in topic_verdict("manual_control_input", object(), _state(policy=FlightPolicy.open())).reason
    replace = RegisterExtComponentRequest(enable_replace_internal_mode=True)
    assert "replace" in topic_verdict("register_ext_component_request", replace, _state()).reason


def test_estimator_inputs_belong_to_the_vicon_bridge_at_aaa(isolated):
    name = sorted(ESTIMATOR_TOPICS)[0]
    assert "Vicon bridge" in topic_verdict(name, object(), _state()).reason
    assert topic_verdict(name, object(), _state(policy=FlightPolicy.open())).action == "forward"


# The guard itself -----------------------------------------------------------------


class _Session:
    """What the guard needs from FlightSession."""

    def __init__(self, state: GuardState) -> None:
        self.state, self.policy, self.taken_over = state, state.policy, []
        self.node = SimpleNamespace(
            create_publisher=lambda *_args: SimpleNamespace(publish=self.published.append),
            get_publishers_info_by_topic=lambda _topic: [SimpleNamespace(node_namespace="/", node_name="app")],
        )
        self.published = []

    def topic_for_message(self, topic, _type):
        return topic

    def guard_state(self, phase):
        return GuardState(**{**self.state.__dict__, "phase": phase is not None})

    def px4_time_us(self):
        return 5_000_000

    def take_over_feature(self, reason):
        self.taken_over.append(reason)


def test_a_refusal_names_the_node_and_hands_control_to_atlas():
    session = _Session(_state())
    guard = FeatureGuard(session)
    guard.begin_phase(None)
    guard.receive("vehicle_command", _command("DO_FLIGHTTERMINATION", 1))
    assert "from /app" in guard.fault and "termination" in guard.fault
    assert session.taken_over == [guard.fault] and not session.published


def test_forwarded_commands_are_restamped_and_addressed_to_px4():
    session = _Session(_state())
    guard = FeatureGuard(session)
    command = _command("NAV_LAND")
    command.source_component = 1000  # A mode executor keeps its source.
    guard.receive("vehicle_command", command)
    (forwarded,) = session.published
    assert forwarded.timestamp == 5_000_000 and forwarded.source_component == 1000
    assert (forwarded.target_system, forwarded.target_component, forwarded.from_external) == (1, 1, True)
    assert guard.land_requested == "NAV_LAND"


def test_a_feature_rearm_waits_for_the_operator():
    session = _Session(_state(landed=True, armed=False))
    asked, events = threading.Event(), []
    answer = threading.Event()

    def confirm(_reason):
        asked.set()
        answer.wait(5)
        return True

    guard = FeatureGuard(session, confirm_rearm=confirm, on_event=lambda kind, _message: events.append(kind))
    guard.begin_phase(None)
    guard.receive("vehicle_command", _command("COMPONENT_ARM_DISARM", 1))
    assert asked.wait(5) and not session.published  # Held, and nothing else waits.
    guard.receive("vehicle_command", _command("NAV_LAND"))
    assert len(session.published) == 1
    answer.set()
    deadline = time.monotonic() + 5
    while len(session.published) < 2 and time.monotonic() < deadline:
        time.sleep(0.01)
    assert session.published[-1].command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
    assert events[:2] == ["rearm_requested", "feature_command"] and "rearm_confirmed" in events


def test_without_an_operator_a_feature_rearm_is_refused():
    session = _Session(_state(landed=True, armed=False))
    guard = FeatureGuard(session)
    guard.begin_phase(None)
    guard.receive("vehicle_command", _command("COMPONENT_ARM_DISARM", 1))
    assert "Nobody can confirm" in guard.fault


def test_guard_module_has_no_rule_waits():
    # Rules read cached state only; the operator prompt runs on its own thread.
    assert "sleep" not in guard_module.command_verdict.__code__.co_names


# Scenario rules ---------------------------------------------------------------------


class _Graph:
    def __init__(self, publishers):
        self.publishers = publishers

    def get_topic_names_and_types(self):
        return [(topic, []) for topic in self.publishers]

    def get_publishers_info_by_topic(self, topic):
        return [SimpleNamespace(node_namespace="/", node_name=name.lstrip("/")) for name in self.publishers[topic]]


def test_only_atlas_publishes_px4_inputs_and_only_the_feature_publishes_its_topics():
    feature = "/inspection_app"
    clean = _Graph({
        "/fmu/in/vehicle_command": ["/atlas_scenario_child"],
        "/fmu/in/vehicle_visual_odometry": ["/vicon_bridge"],
        "/atlas/feature/trajectory_setpoint": [feature],
    })
    assert publisher_issue(clean, feature) is None
    direct = _Graph({"/fmu/in/trajectory_setpoint": [feature]})
    assert "Only Atlas" in publisher_issue(direct, feature)
    estimator = _Graph({"/fmu/in/vehicle_visual_odometry": [feature]})
    assert "estimator" in publisher_issue(estimator, feature)
    stranger = _Graph({"/atlas/feature/vehicle_command": ["/other"]})
    assert "approved feature" in publisher_issue(stranger, feature)


def _scenario(*steps):
    return {"scenario_id": "inspect", "steps": [
        {"step_id": f"s{index}", "time_budget_seconds": 120, "action": maneuver}
        for index, maneuver in enumerate(steps)
    ]}


def test_a_hardware_scenario_starts_on_the_ground_and_ends_landed():
    takeoff = {"kind": "takeoff", "mode": "position", "altitude_up_m": 1.0}
    assert maneuver_diagnostics(_scenario(takeoff, {"kind": "feature_phase"}, {"kind": "land"})) == []
    # The feature takes off, inspects the room and lands by itself.
    assert maneuver_diagnostics(_scenario({"kind": "feature_phase", "ends_landed": True})) == []
    errors = maneuver_diagnostics(_scenario(takeoff, {"kind": "feature_phase"}))
    assert any("must end landed" in error for error in errors)
    errors = maneuver_diagnostics(_scenario({"kind": "feature_flight"}))
    assert any("replaced by feature_phase" in error for error in errors)
    short = _scenario({"kind": "feature_phase", "ends_landed": True, "duration_seconds": 110})
    assert any("step budget" in error for error in maneuver_diagnostics(short))
