"""Atlas's feature guard: every PX4 input a feature sends has a rule, and a harmful one stops the feature."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from atlas_bringup import feature_guard as guard_module
from atlas_bringup.feature_guard import (
    COMMAND_RULES,
    ESTIMATOR_TOPICS,
    FEATURE_MODES,
    FEATURE_TOPICS,
    FORCE_ARM_DISARM_MAGIC,
    OBSERVED_TOPICS,
    SENSOR_TOPICS,
    FeatureGuard,
    FeatureRegion,
    GuardState,
    allowed_feature_modes,
    command_names,
    command_verdict,
    permitted_px4_modes,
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
    VehicleCommandAck,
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
        "policy": policy, "phase": True, "armed": True, "landed": False,
        "offboard_primed": True, "origin": (0.0, 0.0, 0.0),
        "position": _position(), "ceiling_up_m": None if policy.max_up_m is None else 1.8,
        "launch_amsl_m": 400.0, "home": (47.0, 8.0, 0.0, 0.0, 0.0), "rtl_altitudes_m": (1.5, 1.5),
        # Rule tests allow every mode; the allowed-mode tests narrow it.
        "allowed_modes": FEATURE_MODES,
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


def test_the_guard_watches_control_topics_and_leaves_the_rest_to_the_graph_check():
    assert {"trajectory_setpoint", "vehicle_command", "register_ext_component_request"} <= set(OBSERVED_TOPICS)
    assert "vehicle_rates_setpoint" in OBSERVED_TOPICS  # Any message there is refused.
    # Atlas publishes these itself, the Vicon bridge feeds the estimator, and sensors are always fine.
    assert not {"manual_control_input", "telemetry_status"} & set(OBSERVED_TOPICS)
    assert ESTIMATOR_TOPICS and SENSOR_TOPICS
    assert not (ESTIMATOR_TOPICS | SENSOR_TOPICS) & set(OBSERVED_TOPICS)


# Who is flying ----------------------------------------------------------------


@pytest.mark.parametrize("name", ["DO_SET_MODE", "NAV_TAKEOFF", "DO_REPOSITION", "COMPONENT_ARM_DISARM"])
def test_flight_commands_are_refused_while_atlas_flies(name):
    verdict = _verdict(name, 1, 3, phase=False)
    assert verdict.action == "refuse" and "would fight it" in verdict.reason


@pytest.mark.parametrize("name", ["NAV_LAND", "NAV_PRECLAND"])
def test_landing_is_allowed_at_any_time(name):
    assert _verdict(name, phase=False).action == "allow"


def test_payload_commands_are_allowed_and_dangerous_ones_never_are():
    assert _verdict("DO_SET_ACTUATOR", 0.5, phase=False).action == "allow"
    assert _verdict("IMAGE_START_CAPTURE", phase=False).action == "allow"
    for name in ("DO_FLIGHTTERMINATION", "DO_SET_HOME", "DO_SET_PARAMETER", "DO_MOTOR_TEST", "MISSION_START"):
        assert _verdict(name, 1).action == "refuse", name


# Modes -------------------------------------------------------------------------


def test_mode_changes_follow_the_mode_rules():
    assert _verdict("DO_SET_MODE", 1, 3).action == "allow"  # Position
    assert _verdict("DO_SET_MODE", 1, 4, 6).action == "allow"  # Auto Land
    assert _verdict("DO_SET_MODE", 1, 4, 3).action == "allow"  # Auto Hold
    assert _verdict("DO_SET_MODE", 1, 4, 11).action == "allow"  # External mode 1
    assert _verdict("DO_SET_MODE", 1, 6).action == "allow"  # Offboard, primed
    assert "streaming" in _verdict("DO_SET_MODE", 1, 6, offboard_primed=False).reason
    assert "pilot sticks" in _verdict("DO_SET_MODE", 1, 2).reason  # Altitude
    assert "termination" in _verdict("DO_SET_MODE", 1, 10).reason
    assert "MIS_TAKEOFF_ALT" in _verdict("DO_SET_STANDARD_MODE", 8).reason
    assert _verdict("DO_SET_STANDARD_MODE", 7).action == "allow"


def test_return_is_allowed_only_below_the_ceiling():
    assert _verdict("NAV_RETURN_TO_LAUNCH").action == "allow"
    # The AAA launcher's values: return at 1.5 m, descend to 1.0 m above Home.
    assert _verdict("NAV_RETURN_TO_LAUNCH", rtl_altitudes_m=(1.5, 1.0), launch_alt_above_home_m=0.2).action == "allow"
    refused = _verdict("NAV_RETURN_TO_LAUNCH", rtl_altitudes_m=(2.5, 2.5))
    assert refused.action == "refuse" and "ceiling" in refused.reason
    assert "read back" in _verdict("DO_SET_MODE", 1, 4, 5, rtl_altitudes_m=None).reason
    assert _verdict("NAV_RETURN_TO_LAUNCH", policy=FlightPolicy.AAA, ceiling_up_m=None).action == "allow"


def test_a_phase_refuses_every_mode_change_it_does_not_allow():
    none = {"allowed_modes": frozenset()}
    for name, parameters in {
        "DO_SET_MODE": (1, 3),  # Position
        "DO_SET_STANDARD_MODE": (7,),  # Land
        "NAV_LAND": (),
        "NAV_PRECLAND": (),
        "NAV_TAKEOFF": (0, 0, 0, math.nan, math.nan, math.nan, 401.2),
        "NAV_RETURN_TO_LAUNCH": (),
        "DO_ORBIT": (1.0, 0.5),
        "DO_CHANGE_ALTITUDE": (401.0,),
        "DO_REPOSITION": (0.5, 1),  # The change-mode flag switches PX4 to Hold.
    }.items():
        verdict = _verdict(name, *parameters, landed=name == "NAV_TAKEOFF", **none)
        assert verdict.action == "refuse" and "does not allow" in verdict.reason, name
    assert "does not allow" in _verdict("DO_SET_MODE", 1, 6, **none).reason  # The feature's own Offboard.
    # Outside a phase, landing still moves toward safety.
    assert _verdict("NAV_LAND", phase=False, **none).action == "allow"


def test_an_allowed_mode_is_accepted_and_still_checked():
    land = {"allowed_modes": frozenset({"land"})}
    assert _verdict("NAV_LAND", **land).action == "allow"
    assert _verdict("DO_SET_MODE", 1, 4, 6, **land).action == "allow"
    assert "does not allow" in _verdict("DO_SET_MODE", 1, 4, 3, **land).reason  # Hold
    # Allowing a mode never lifts its safety rule.
    unprimed = _verdict("DO_SET_MODE", 1, 6, offboard_primed=False, allowed_modes=frozenset({"offboard"}))
    assert "streaming" in unprimed.reason
    assert "pilot sticks" in _verdict("DO_SET_MODE", 1, 2, **land).reason


def test_allowed_modes_are_validated():
    assert allowed_feature_modes(None) == frozenset()
    assert allowed_feature_modes(["land", "hold"]) == {"land", "hold"}
    with pytest.raises(ValueError, match="altitude"):
        allowed_feature_modes(["altitude"])
    with pytest.raises(TypeError):
        allowed_feature_modes("land")
    # PX4 holds after its takeoff, and falls back to Land without a precision target.
    assert permitted_px4_modes(frozenset({"takeoff", "precland"})) == {"takeoff", "hold", "precland", "land"}


def test_an_unexpected_mode_request_hands_control_to_atlas():
    session = _Session(_state())
    guard = FeatureGuard(session)
    guard.begin_phase(None, ["land"])
    guard.receive("vehicle_command", _command("NAV_LAND"))
    assert guard.counts["allowed:vehicle_command"] == 1 and guard.fault is None
    guard.receive("vehicle_command", _command("DO_SET_MODE", 1, 4, 3))
    assert "does not allow" in guard.fault and session.taken_over == [guard.fault]


# Takeoff, arming, moves --------------------------------------------------------


def test_takeoff_is_allowed_on_the_ground_with_an_altitude_under_the_ceiling():
    ground = {"landed": True, "armed": True}
    assert _verdict("NAV_TAKEOFF", 0, 0, 0, math.nan, math.nan, math.nan, 401.2, **ground).action == "allow"
    assert "ceiling" in _verdict("NAV_TAKEOFF", **ground).reason
    assert "limit" in _verdict("NAV_TAKEOFF", 0, 0, 0, math.nan, math.nan, math.nan, 402.5, **ground).reason
    assert "landed and armed" in _verdict("NAV_TAKEOFF", 0, 0, 0, math.nan, math.nan, math.nan, 401.0).reason


def test_arming_rules(isolated):
    ground = {"landed": True, "armed": False}
    # PX4 arms on the feature's command itself, so at AAA nobody could confirm it first.
    assert "safety pilot" in _verdict("COMPONENT_ARM_DISARM", 1, **ground).reason
    assert _verdict("COMPONENT_ARM_DISARM", 1, policy=FlightPolicy.open(), **ground).action == "allow"
    assert "ground" in _verdict("COMPONENT_ARM_DISARM", 1, landed=False, armed=False).reason
    assert "Forced" in _verdict("COMPONENT_ARM_DISARM", 0, FORCE_ARM_DISARM_MAGIC).reason
    assert _verdict("COMPONENT_ARM_DISARM", 0).action == "allow"  # PX4 refuses it in the air.


def test_reposition_orbit_and_speed_stay_inside_the_limits():
    assert _verdict("DO_REPOSITION", 0.5).action == "allow"
    assert "speed" in _verdict("DO_REPOSITION").reason  # PX4's default speed is faster.
    assert "exceeds" in _verdict("DO_REPOSITION", 1.5).reason
    assert _verdict("DO_ORBIT", 1.0, 0.5).action == "allow"
    assert "limit" in _verdict("DO_ORBIT", 3.5, 0.5).reason  # Circle beyond 3 m.
    assert _verdict("DO_CHANGE_SPEED", 1, 0.8).action == "allow"
    assert _verdict("DO_CHANGE_SPEED", 1, 2.0).action == "refuse"
    assert "limit" in _verdict("DO_CHANGE_ALTITUDE", 402.0).reason


# Setpoints and topics -----------------------------------------------------------


def test_setpoints_follow_the_region_speed_and_touchdown_rules():
    state = _state(region=FeatureRegion.circle(1.0))
    assert topic_verdict("trajectory_setpoint", _setpoint(0.5), state).action == "allow"
    assert "feature region" in topic_verdict("trajectory_setpoint", _setpoint(1.5), state).reason
    assert "above" in topic_verdict("trajectory_setpoint", _setpoint(up=2.0), state).reason
    fast = _setpoint(velocity=(1.2, 0.0, math.nan))
    assert "horizontally" in topic_verdict("trajectory_setpoint", fast, state).reason
    assert topic_verdict("trajectory_setpoint", _setpoint(), _state(phase=False, armed=False)).action == "drop"
    assert topic_verdict("trajectory_setpoint", _setpoint(), _state(phase=False, phase_grace=True)).action == "drop"
    assert "while the drone is armed" in topic_verdict("trajectory_setpoint", _setpoint(), _state(phase=False)).reason
    goto = GotoSetpoint(position=[0.0, 0.0, -1.0])
    assert "/fmu/in/goto_setpoint outside a feature phase" in topic_verdict("goto_setpoint", goto, _state(phase=False)).reason
    # PX4's position controller reads the topic in Position too, so a phase judges it before Offboard.
    priming = _state(region=FeatureRegion.circle(1.0))
    assert "feature region" in topic_verdict("trajectory_setpoint", _setpoint(1.5), priming).reason
    low = _state(position=_position(up=0.3))
    assert "below the drone" in topic_verdict("trajectory_setpoint", _setpoint(up=0.0), low).reason
    assert topic_verdict("trajectory_setpoint", _setpoint(up=0.2), low).action == "allow"
    descend = _setpoint(velocity=(math.nan, math.nan, 0.4))
    descend.position = [math.nan] * 3
    assert "descent" in topic_verdict("trajectory_setpoint", descend, low).reason


def test_open_setpoints_have_no_limits(isolated):
    state = _state(policy=FlightPolicy.open())
    assert topic_verdict("trajectory_setpoint", _setpoint(20.0, up=8.0, velocity=(5.0, 0, 0)), state).action == "allow"


def test_goto_setpoints_must_bound_their_speed_at_aaa():
    goto = GotoSetpoint(position=[0.5, 0.0, -1.0])
    assert "speed limit" in topic_verdict("goto_setpoint", goto, _state()).reason
    goto.flag_set_max_horizontal_speed = goto.flag_set_max_vertical_speed = True
    goto.max_horizontal_speed, goto.max_vertical_speed = 0.8, 0.4
    assert topic_verdict("goto_setpoint", goto, _state()).action == "allow"


def test_low_level_and_pilot_inputs_are_refused(isolated):
    assert "attitude" in topic_verdict("offboard_control_mode", OffboardControlMode(attitude=True), _state()).reason
    assert topic_verdict("offboard_control_mode", OffboardControlMode(position=True), _state()).action == "allow"
    assert "joystick" in topic_verdict("manual_control_input", object(), _state(policy=FlightPolicy.open())).reason
    replace = RegisterExtComponentRequest(enable_replace_internal_mode=True)
    assert "replace" in topic_verdict("register_ext_component_request", replace, _state()).reason


def test_estimator_inputs_belong_to_the_vicon_bridge_at_aaa(isolated):
    name = sorted(ESTIMATOR_TOPICS)[0]
    assert "Vicon bridge" in topic_verdict(name, object(), _state()).reason
    assert topic_verdict(name, object(), _state(policy=FlightPolicy.open())).action == "allow"


# The guard itself -----------------------------------------------------------------


class _Session:
    """What the guard needs from FlightSession."""

    def __init__(self, state: GuardState) -> None:
        self.state, self.policy, self.taken_over = state, state.policy, []
        self.node = SimpleNamespace(
            get_name=lambda: "atlas_scenario_child",
            get_namespace=lambda: "/",
            get_publishers_info_by_topic=lambda _topic: [
                SimpleNamespace(node_namespace="/", node_name=name) for name in ("app", "atlas_scenario_child")
            ],
        )
        self.atlas_stamps: set[int] = set()

    def topic_for_message(self, topic, _type):
        return topic

    def guard_state(self, phase):
        return GuardState(**{
            **self.state.__dict__, "phase": phase is not None,
            "allowed_modes": frozenset() if phase is None else phase.allowed_modes,
        })

    def published_by_atlas(self, name, message):
        if name == "vehicle_command":
            return message.source_component in {190, 191}
        return message.timestamp in self.atlas_stamps

    def take_over_feature(self, reason, *, stop_feature=True):
        self.taken_over.append(reason)


class _Supervisor:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message.data)


def test_a_refusal_names_the_feature_node_and_hands_control_to_atlas():
    session = _Session(_state())
    guard = FeatureGuard(session)
    guard.begin_phase(None)
    guard.receive("vehicle_command", _command("DO_FLIGHTTERMINATION", 1))
    assert "/fmu/in/vehicle_command from /app:" in guard.fault and "termination" in guard.fault
    assert session.taken_over == [guard.fault]


def test_atlas_and_athena_tools_are_not_judged_as_the_feature():
    session = _Session(_state())
    guard = FeatureGuard(session)
    for component in (190, 191):
        command = _command("DO_FLIGHTTERMINATION", 1)
        command.source_component = component
        guard.receive("vehicle_command", command)
    session.atlas_stamps.add(7)
    guard.receive("trajectory_setpoint", TrajectorySetpoint(timestamp=7, position=[50.0, 0.0, -1.0]))
    assert guard.fault is None and not guard.counts


def test_a_feature_landing_outside_a_phase_fails_atlas_step():
    session = _Session(_state())
    guard = FeatureGuard(session)
    command = _command("NAV_LAND")
    command.source_component = 1000  # A mode executor keeps its own component.
    guard.receive("vehicle_command", command)
    assert guard.land_requested == "NAV_LAND" and guard.fault is None


def test_setpoints_outside_a_phase_are_findings_while_disarmed():
    session = _Session(_state(armed=False, landed=True))
    events = []
    guard = FeatureGuard(session, on_event=lambda kind, message: events.append((kind, message)))
    for _ in range(3):
        guard.receive("trajectory_setpoint", _setpoint())
        guard.receive("offboard_control_mode", OffboardControlMode(position=True))
    assert guard.fault is None and not session.taken_over
    assert guard.counts["outside_phase:trajectory_setpoint"] == 3
    assert guard.counts["idle:offboard_control_mode"] == 3  # The Offboard heartbeat alone is harmless.
    assert [kind for kind, _ in events] == ["feature_finding"]  # Reported once per topic.
    assert guard.stats()["outside_phase"] == 3


def test_setpoints_while_atlas_flies_armed_stop_the_feature():
    session = _Session(_state())
    guard = FeatureGuard(session)
    guard.receive("offboard_control_mode", OffboardControlMode(position=True))
    assert guard.fault is None  # Priming with the heartbeat alone is fine.
    guard.receive("trajectory_setpoint", _setpoint())
    assert "outside a feature phase while the drone is armed" in guard.fault
    assert session.taken_over == [guard.fault]


def test_setpoints_get_a_grace_period_after_a_phase(monkeypatch):
    session = _Session(_state())
    guard = FeatureGuard(session)
    clock = [100.0]
    monkeypatch.setattr(guard_module.time, "monotonic", lambda: clock[0])
    guard.begin_phase(None)
    guard.receive("trajectory_setpoint", _setpoint())
    guard.end_phase()
    clock[0] += guard_module.OUTSIDE_PHASE_GRACE_SECONDS - 0.1
    guard.receive("trajectory_setpoint", _setpoint())
    assert guard.fault is None and guard.counts["outside_phase:trajectory_setpoint"] == 1
    clock[0] += 0.2
    guard.receive("trajectory_setpoint", _setpoint())
    assert "outside a feature phase" in guard.fault


def _stamped(stamp_us: int) -> TrajectorySetpoint:
    message = _setpoint()
    message.timestamp = stamp_us
    return message


def test_the_grace_period_follows_the_features_own_timestamps(monkeypatch):
    session = _Session(_state())
    guard = FeatureGuard(session)
    clock = [100.0]
    monkeypatch.setattr(guard_module.time, "monotonic", lambda: clock[0])
    guard.begin_phase(None)
    for stamp in (1_000_000, 1_500_000, 2_000_000):
        guard.receive("trajectory_setpoint", _stamped(stamp))
    guard.end_phase()
    # Two seconds of Wi-Fi delay: a setpoint sent 0.3 s after the phase's last one is still in time.
    clock[0] += 2.0
    guard.receive("trajectory_setpoint", _stamped(2_300_000))
    assert guard.fault is None and guard.counts["outside_phase:trajectory_setpoint"] == 1
    guard.receive("trajectory_setpoint", _stamped(2_600_000))
    assert "outside a feature phase" in guard.fault


def test_constant_timestamps_fall_back_to_arrival_time(monkeypatch):
    session = _Session(_state())
    guard = FeatureGuard(session)
    clock = [100.0]
    monkeypatch.setattr(guard_module.time, "monotonic", lambda: clock[0])
    guard.begin_phase(None)
    for _ in range(3):
        guard.receive("trajectory_setpoint", _stamped(7))  # A feature that never advances its stamp.
    guard.end_phase()
    clock[0] += guard_module.OUTSIDE_PHASE_GRACE_SECONDS + 0.1
    guard.receive("trajectory_setpoint", _stamped(7))
    assert "outside a feature phase" in guard.fault


class _AckingSupervisor(_Supervisor):
    def __init__(self, subscribers: int, acked: bool = True) -> None:
        super().__init__()
        self.subscribers, self.acked = subscribers, acked

    def get_subscription_count(self) -> int:
        return self.subscribers

    def wait_for_all_acked(self, _timeout) -> bool:
        return self.acked


def test_arming_waits_for_the_supervisor_to_acknowledge_atlas():
    guard = FeatureGuard(_Session(_state()))
    guard._supervisor = _AckingSupervisor(subscribers=1)
    assert guard.confirm_supervisor(0.2) and guard._supervisor.messages == ["run"]
    guard._supervisor = _AckingSupervisor(subscribers=0)
    assert not guard.confirm_supervisor(0.2)  # Not discovered: the supervisor would kill on arming.
    guard._supervisor = _AckingSupervisor(subscribers=1, acked=False)
    assert not guard.confirm_supervisor(0.2)


def test_a_feature_rearm_at_aaa_stops_the_feature():
    session = _Session(_state(landed=True, armed=False))
    guard = FeatureGuard(session)
    guard.begin_phase(None)
    guard.receive("vehicle_command", _command("COMPONENT_ARM_DISARM", 1))
    assert "safety pilot" in guard.fault and session.taken_over == [guard.fault]


def test_stopping_the_feature_tells_its_supervisor_once():
    session = _Session(_state())
    events = []
    guard = FeatureGuard(session, on_event=lambda kind, _message: events.append(kind))
    guard._supervisor = _Supervisor()
    guard.stop_feature("Atlas refused   a\ncommand")
    guard.stop_feature("again")
    assert guard._supervisor.messages == ["stop:Atlas refused a command"] and events == ["feature_stopped"]
    with pytest.raises(RuntimeError, match="stopped the feature"):
        guard.begin_phase(None)


def test_guard_module_has_no_rule_waits():
    # Rules read cached state only.
    assert "sleep" not in guard_module.command_verdict.__code__.co_names


# The ack cross-check ---------------------------------------------------------------


def test_every_px4_internal_command_is_a_px4_command():
    assert guard_module.PX4_INTERNAL_COMMANDS <= set(NAMES.values())


def _ack_guard(monkeypatch, state=None):
    clock = [100.0]
    monkeypatch.setattr(guard_module.time, "monotonic", lambda: clock[0])
    session = _Session(state or _state())
    events = []
    guard = FeatureGuard(session, on_event=lambda kind, message: events.append((kind, message)))
    clock[0] += 2 * guard_module.ACK_MATCH_SECONDS  # Past the start-up window.
    return guard, session, events, clock


def _sent(name, system=1, component=1, *parameters):
    command = _command(name, *parameters)
    command.source_system, command.source_component = system, component
    return command


def _ack(name, system=1, component=1, result=VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, **fields):
    return VehicleCommandAck(
        command=getattr(VehicleCommand, f"VEHICLE_CMD_{name}"), result=result,
        target_system=system, target_component=component, **fields,
    )


def _settle(guard, clock):
    clock[0] += guard_module.ACK_MATCH_SECONDS
    guard.check_acks()


def test_acks_for_commands_the_guard_saw_are_fine(monkeypatch):
    guard, session, events, clock = _ack_guard(monkeypatch)
    guard.receive("vehicle_command", _sent("NAV_LAND"))
    guard.on_ack(_ack("NAV_LAND"))
    # Over Wi-Fi the ack may arrive before its command.
    guard.on_ack(_ack("NAV_LAND", 1, 2))
    clock[0] += 0.5
    guard.receive("vehicle_command", _sent("NAV_LAND", 1, 2))
    # Atlas's own commands are skipped by the rules but still recorded.
    guard.receive("vehicle_command", _sent("DO_SET_MODE", 1, 191, 1, 3))
    guard.on_ack(_ack("DO_SET_MODE", 1, 191))
    # PX4 rewrites a mode executor's source system to its own.
    guard.receive("vehicle_command_mode_executor", _sent("NAV_LAND", 0, 1000))
    guard.on_ack(_ack("NAV_LAND", 1, 1000))
    _settle(guard, clock)
    assert guard.fault is None and not session.taken_over
    assert not [kind for kind, _ in events if kind == "feature_finding"]


def test_an_accepted_ack_for_an_unseen_command_stops_the_feature(monkeypatch):
    guard, session, _events, clock = _ack_guard(monkeypatch)
    guard.on_ack(_ack("DO_SET_MODE", 1, 1))
    guard.check_acks()
    assert guard.fault is None  # The command may still be on its way.
    _settle(guard, clock)
    assert "PX4 accepted vehicle command DO_SET_MODE from system 1, component 1" in guard.fault
    assert "/fmu/vehicle_command service" in guard.fault
    assert session.taken_over == [guard.fault]
    assert guard.stats()["refused"] == 1


def test_an_old_sighting_does_not_cover_a_new_ack(monkeypatch):
    guard, _session, _events, clock = _ack_guard(monkeypatch)
    guard.receive("vehicle_command", _sent("NAV_LAND"))
    clock[0] += guard_module.SEEN_COMMAND_SECONDS + 1
    guard.on_ack(_ack("NAV_LAND"))
    _settle(guard, clock)
    assert "NAV_LAND" in guard.fault


def test_denied_or_harmless_unseen_commands_are_findings(monkeypatch):
    guard, session, events, clock = _ack_guard(monkeypatch)
    guard.on_ack(_ack("COMPONENT_ARM_DISARM", result=VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED))
    guard.on_ack(_ack("DO_SET_ACTUATOR"))
    _settle(guard, clock)
    assert guard.fault is None and not session.taken_over
    findings = [message for kind, message in events if kind == "feature_finding"]
    assert len(findings) == 2 and "answered (result" in findings[0] and "DO_SET_ACTUATOR" in findings[1]
    assert guard.counts["unseen:COMPONENT_ARM_DISARM"] == 1


def test_acks_for_px4s_own_and_mavlink_peers_commands_are_ignored(monkeypatch):
    guard, _session, _events, clock = _ack_guard(monkeypatch)
    guard.on_ack(_ack("NAV_RETURN_TO_LAUNCH", 1, 1))  # PX4's failsafe Return.
    guard.on_ack(_ack("COMPONENT_ARM_DISARM", 255, 190))  # The ground station.
    guard.on_ack(_ack("DO_FLIGHTTERMINATION", 10, 191))  # The arm authorizer relays the kill switch.
    guard.on_ack(_ack("ARM_AUTHORIZATION_REQUEST", 1, 1, from_external=True))  # Its answer to PX4.
    _settle(guard, clock)
    assert guard.fault is None and not guard.counts


def test_a_feature_cannot_hide_behind_its_own_source_system(monkeypatch):
    guard, _session, _events, clock = _ack_guard(monkeypatch)
    guard.on_ack(_ack("DO_SET_MODE", 42, 7))
    _settle(guard, clock)
    assert "from system 42, component 7" in guard.fault


def test_acks_right_after_the_guard_starts_are_ignored(monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(guard_module.time, "monotonic", lambda: clock[0])
    guard = FeatureGuard(_Session(_state()))
    guard.on_ack(_ack("COMPONENT_ARM_DISARM", 1, 190))  # The runner armed just before.
    _settle(guard, clock)
    assert guard.fault is None


def test_a_vehicle_command_service_client_is_refused_before_flight():
    graph = _Graph({})
    graph.count_clients = lambda service: int(service == "/fmu/vehicle_command")
    graph.get_node_names_and_namespaces = lambda: [("atlas_scenario_child", "/"), ("app", "/")]
    graph.get_client_names_and_types_by_node = lambda name, _namespace: (
        [("/fmu/vehicle_command", ["px4_msgs/srv/VehicleCommand"])] if name == "app" else []
    )
    assert "/app is a client of PX4's /fmu/vehicle_command service" in publisher_issue(graph, "/app")
    graph.count_clients = lambda _service: 0
    assert publisher_issue(graph, "/app") is None


# Scenario rules ---------------------------------------------------------------------


class _Graph:
    def __init__(self, publishers):
        self.publishers = publishers

    def get_topic_names_and_types(self):
        return [(topic, []) for topic in self.publishers]

    def get_publishers_info_by_topic(self, topic):
        return [SimpleNamespace(node_namespace="/", node_name=name.lstrip("/")) for name in self.publishers[topic]]


def test_the_feature_publishes_to_px4_and_nobody_else_does():
    feature = "/inspection_app"
    clean = _Graph({
        "/fmu/in/trajectory_setpoint": [feature, "/atlas_scenario_child"],
        "/fmu/in/vehicle_command": [feature, "/atlas_scenario_supervisor"],
        "/fmu/in/distance_sensor": [feature],
        "/fmu/in/manual_control_input": ["/atlas_scenario_child"],
        "/fmu/in/vehicle_visual_odometry": ["/vicon_bridge"],
        "/atlas/feature/request": [feature],
        "/atlas/feature/supervisor": ["/atlas_scenario_child"],
    })
    assert publisher_issue(clean, feature) is None
    stranger = _Graph({"/fmu/in/trajectory_setpoint": [feature, "/other"]})
    assert "found /other" in publisher_issue(stranger, feature)
    joystick = _Graph({"/fmu/in/manual_control_input": [feature]})
    assert "Only Atlas" in publisher_issue(joystick, feature)
    estimator = _Graph({"/fmu/in/vehicle_visual_odometry": [feature]})
    assert "estimator" in publisher_issue(estimator, feature)
    low_level = _Graph({"/fmu/in/vehicle_rates_setpoint": [feature]})
    assert "Nobody" in publisher_issue(low_level, feature)
    request = _Graph({"/atlas/feature/request": ["/other"]})
    assert "approved feature" in publisher_issue(request, feature)
    supervisor = _Graph({"/atlas/feature/supervisor": [feature]})
    assert "Only Atlas" in publisher_issue(supervisor, feature)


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


def test_a_feature_phase_declares_the_modes_its_feature_may_select():
    takeoff = {"kind": "takeoff", "mode": "position", "altitude_up_m": 1.0}
    landing = {"kind": "feature_phase", "ends_landed": True, "allowed_modes": ["land"]}
    assert maneuver_diagnostics(_scenario(takeoff, landing)) == []
    for allowed, message in ((["altitude"], "may only name"), ("land", "list of mode names")):
        errors = maneuver_diagnostics(_scenario(takeoff, {**landing, "allowed_modes": allowed}))
        assert any(message in error for error in errors), allowed
