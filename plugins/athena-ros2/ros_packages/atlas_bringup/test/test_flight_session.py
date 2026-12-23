"""The merged FlightSession, flown against a fake PX4.

These replace the white-box tests of the former sim_bringup session: the
same behaviors, checked through the one session Gazebo tests and AAA share.
"""

from __future__ import annotations

import math
import threading
import time
from types import SimpleNamespace

import pytest
from atlas_bringup import flight as atlas_flight
from atlas_bringup.feature_guard import ACK_MATCH_SECONDS, OUTSIDE_PHASE_GRACE_SECONDS
from atlas_bringup.flight import FeatureRegion, FlightPolicy, FlightSession, Pose
from atlas_bringup.flight_px4 import (
    estimate_path_budget,
    manual_message,
    pose_from_forward_right,
    project_progress,
    route_lengths,
    route_pose,
    vertical_stick,
)
from atlas_bringup.portable_maneuvers import execute_maneuver
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    ManualControlSetpoint,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
)
from std_msgs.msg import String

from .fake_px4 import ISOLATED_ENVIRONMENT, FakeNode, FakePX4, flight_session

ARM = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
SET_MODE = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
LAND = VehicleCommand.VEHICLE_CMD_NAV_LAND


@pytest.fixture
def isolated(monkeypatch, tmp_path):
    """The environment Athena's Gazebo runner gives a simulation-only test."""

    monkeypatch.setenv("ATHENA_SIMULATION_RUN_DIR", str(tmp_path))
    for key, value in ISOLATED_ENVIRONMENT.items():
        monkeypatch.setenv(key, value)


def _aaa_replay_start(session: FlightSession) -> None:
    armed = session.arm("position")
    session.start(armed["ground_ned"], armed["home_alt_amsl_m"], vicon_ground_up_m=0.0)


class _Feature:
    """Publish like an Offboard app straight to PX4, at 20 Hz, until Atlas has it killed.

    The Offboard heartbeat streams all the time; setpoints only while
    ``setpoints_when()`` holds, by default while PX4 is in Offboard, as the
    guard requires once the drone is armed.
    """

    def __init__(self, node, px4, target_ned, *, setpoints_when=None):
        self.node, self.target = node, list(target_ned)
        self.setpoints_when = setpoints_when or (lambda: px4.mode == "offboard")
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def _run(self) -> None:
        while not self.stop.is_set() and not self.node.feature_stopped():
            self.node.feature("offboard_control_mode", OffboardControlMode(position=True))
            if self.setpoints_when():
                self.node.feature("trajectory_setpoint", TrajectorySetpoint(
                    position=self.target, velocity=[math.nan] * 3, acceleration=[math.nan] * 3, yaw=0.0,
                ))
            time.sleep(0.05)

    def command(self, command: int, *parameters: float) -> None:
        message = VehicleCommand(command=command, source_system=1, source_component=1)
        if self.node.feature_stopped():
            return
        for number, value in enumerate(parameters, 1):
            setattr(message, f"param{number}", float(value))
        self.node.feature("vehicle_command", message)

    def request(self, text: str) -> None:
        self.node.feature("request", String(data=text))

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *_exc):
        self.stop.set()
        self.thread.join(timeout=2)


def _wait(condition, seconds: float = 10.0) -> None:
    deadline = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < deadline, "condition not reached"
        time.sleep(0.02)


# Policies -------------------------------------------------------------------


def test_the_open_policy_exists_only_in_isolated_simulation(monkeypatch, isolated):
    assert FlightPolicy.open().max_up_m is None
    monkeypatch.delenv("ATHENA_SIMULATION_RUN_DIR")
    with pytest.raises(RuntimeError):
        FlightPolicy.open()


def test_the_aaa_policy_bounds_targets_speed_and_stabilized(isolated):
    session = FlightSession.__new__(FlightSession)
    session._origin = (5.0, -2.0, 0.3)
    assert session._absolute(Pose(1.0, 2.0, 1.5, 0.0)) == (6.0, 0.0, -1.2, 0.0)
    assert session._absolute(Pose(0.0, 0.0, 1.9, 0.0)) == pytest.approx((5.0, -2.0, -1.6, 0.0))
    with pytest.raises(ValueError, match="height"):
        session._absolute(Pose(0.0, 0.0, 2.31, 0.0))
    with pytest.raises(ValueError, match="3.0 m of launch"):
        session._absolute(Pose(3.1, 0.0, 1.0, 0.0))
    with pytest.raises(ValueError, match="Speed"):
        session._check_speed(1.2)
    with pytest.raises(RuntimeError, match="simulation-only"):
        session.stop_offboard_stream()

    session.policy = FlightPolicy.open()
    assert session._absolute(Pose(10.0, 0.0, 5.0, 0.0)) == (15.0, -2.0, -4.7, 0.0)
    session._check_speed(3.0)


# Geometry and control laws -------------------------------------------------


def test_pose_rejects_nonfinite_values_and_forward_right_uses_the_launch_heading():
    with pytest.raises(ValueError, match="finite"):
        Pose(math.nan, 0, 1)
    pose = pose_from_forward_right(4.0, 1.0, 3.0, math.pi / 2)
    assert (pose.north_m, pose.east_m, pose.up_m) == pytest.approx((-1.0, 4.0, 3.0))
    with pytest.raises(ValueError, match="heading"):
        pose_from_forward_right(1.0, 0.0, 1.0, math.nan)


def test_path_budget_projection_and_yaw():
    points = [Pose(0, 0, 2), Pose(3, 4, 2)]
    manual = estimate_path_budget(points, mode="position", speed_mps=0.7)
    offboard = estimate_path_budget(points, mode="offboard", speed_mps=0.7)
    assert manual["length_m"] == pytest.approx(5.0)
    assert manual["minimum_seconds"] == pytest.approx(5 / 0.7 + 2)
    assert manual["recommended_seconds"] > offboard["recommended_seconds"]
    with pytest.raises(ValueError, match="different positions"):
        estimate_path_budget([points[0], points[0]], mode="position", speed_mps=0.7)

    crossing = [(-1.0, -1.0, 0.0), (1.0, 1.0, 0.0), (-1.0, 1.0, 0.0), (1.0, -1.0, 0.0)]
    lengths = route_lengths(crossing)
    early, _ = project_progress((0, 0, 0), crossing, lengths, 0, 1.8)
    late, _ = project_progress((0, 0, 0), crossing, lengths, 5.5, 6.8)
    assert early == pytest.approx(math.sqrt(2))
    assert late > 6.0

    _, yaw = route_pose([(0, 0, 0), (1, 0, 0)], [math.radians(170), math.radians(-170)], [0, 1], 0.5)
    assert abs(yaw) == pytest.approx(math.pi)


def _px4_vertical_speed(stick: float) -> float:
    """PX4 Position-mode climb rate for a throttle stick, with default parameters."""

    magnitude = max(0.0, (abs(stick) - 0.1) / 0.9)
    shaped = 0.4 * magnitude + 0.6 * magnitude**3
    return math.copysign(shaped * (3.0 if stick > 0 else 1.5), stick)


@pytest.mark.parametrize("up_velocity", [0.05, 0.3, 0.6, -0.1, -0.7, -1.2])
def test_position_throttle_requests_the_intended_vertical_speed(up_velocity):
    assert _px4_vertical_speed(vertical_stick(up_velocity)) == pytest.approx(up_velocity, abs=1e-4)
    assert vertical_stick(0.0) == 0.0


@pytest.mark.parametrize("direction", [-1, 1])
def test_position_corrects_sustained_height_drift_with_one_long_input(monkeypatch, direction):
    clock = SimpleNamespace(now=0.0)
    monkeypatch.setattr(atlas_flight, "time", SimpleNamespace(monotonic=lambda: clock.now))
    with FlightSession(FakeNode(), simulation=True, spin=False) as session:
        session._mode = "position"

        def throttle(now, error):
            clock.now = now
            return session._position_hold_height_stick(direction * error, 1.0)

        assert throttle(0.0, 0.20) == 0.0
        assert throttle(1.0, 0.30) == 0.0
        assert throttle(2.0, 0.24) == 0.0
        assert throttle(3.0, 0.30) == 0.0
        assert throttle(4.49, 0.30) == 0.0
        correction = throttle(4.5, 0.30)
        assert _px4_vertical_speed(correction) == pytest.approx(direction * 0.15)
        assert throttle(6.25, 0.16) == correction
        assert throttle(6.5, 0.30) == 0.0
        assert throttle(11.5, 0.30) == 0.0
        assert throttle(13.0, 0.30) == correction
        assert throttle(13.5, 0.10) == 0.0


def test_position_height_change_tapers_to_a_small_climb_rate():
    with FlightSession(FakeNode(), simulation=True, spin=False) as session:
        session._mode = "position"
        faster = _px4_vertical_speed(session._position_height_stick(0.20, 0.0))
        slower = _px4_vertical_speed(session._position_height_stick(0.09, 0.0))
        assert faster == pytest.approx(0.12)
        assert slower == pytest.approx(0.01)
        assert session._position_height_stick(0.07, 0.0) == 0.0


def test_manual_messages_come_from_atlas_and_allow_minimum_arming_throttle():
    message = manual_message(ManualControlSetpoint, (0.0, 0.0, 0.0, -1.0), 123)
    assert message.throttle == -1.0 and message.sticks_moving
    assert message.data_source == ManualControlSetpoint.SOURCE_MAVLINK_0
    assert message.timestamp_sample == 123


@pytest.fixture
def joystick_session(monkeypatch):
    clock = SimpleNamespace(now=10.0)
    monkeypatch.setattr(atlas_flight, "time", SimpleNamespace(monotonic=lambda: clock.now))
    node = FakeNode()
    with FlightSession(node, simulation=True, spin=False) as session:
        px4 = FakePX4(node, session)
        px4.armed = True
        px4.publish()
        session._origin = (0.0, 0.0, 0.0)
        session._manual_cycles = 10
        session._published_manual_stamps.append(1_000_000)

        def feedback(stamp, *, valid=True, source=ManualControlSetpoint.SOURCE_MAVLINK_0):
            session._accept("manual", ManualControlSetpoint(timestamp_sample=stamp, valid=valid, data_source=source))

        yield session, clock, feedback


@pytest.mark.parametrize("offset_us", [-100, -19, 18, 100])
def test_hardware_joystick_accepts_small_timestamp_offsets(joystick_session, offset_us):
    session, _, feedback = joystick_session
    session._simulation = False
    feedback(1_000_000 + offset_us)

    assert session.manual_ready()
    session._require_active()


@pytest.mark.parametrize(("offset_us", "age", "valid", "source", "reason"), [
    (101, 0.0, True, ManualControlSetpoint.SOURCE_MAVLINK_0, "timestamp_mismatch"),
    (19, 1.1, True, ManualControlSetpoint.SOURCE_MAVLINK_0, "feedback_stale"),
    (19, 0.0, False, ManualControlSetpoint.SOURCE_MAVLINK_0, "feedback_invalid"),
    (19, 0.0, True, ManualControlSetpoint.SOURCE_RC, "unexpected_input_source"),
])
def test_hardware_joystick_rejects_unusable_feedback(joystick_session, offset_us, age, valid, source, reason):
    session, clock, feedback = joystick_session
    session._simulation = False
    feedback(1_000_000)
    session._require_active()

    feedback(1_000_000 + offset_us, valid=valid, source=source)
    clock.now += age
    with pytest.raises(RuntimeError, match="joystick input is no longer selected") as failure:
        session._require_active()
    assert failure.value.diagnostic_snapshot["joystick_feedback"]["reason"] == reason


def test_active_sitl_flight_tolerates_one_joystick_timestamp_mismatch(joystick_session):
    session, clock, feedback = joystick_session
    feedback(1_000_000)
    session._require_active()

    clock.now += 0.05
    feedback(1_041_000)
    assert not session.manual_ready()
    session._require_active()

    clock.now += 0.04
    session._published_manual_stamps.append(1_090_000)
    feedback(1_090_000)
    assert session.manual_ready()
    session._require_active()


def test_active_sitl_joystick_grace_expires_from_the_last_matching_receipt(joystick_session):
    session, clock, feedback = joystick_session
    feedback(1_000_000)
    session._require_active()

    clock.now += 0.04
    session._require_active()  # Rechecking the same sample must not extend the grace period.
    clock.now += 0.04
    feedback(1_050_000)
    session._require_active()

    clock.now += 0.03
    feedback(1_080_000)
    with pytest.raises(RuntimeError, match="joystick input is no longer selected") as failure:
        session._require_active()
    assert failure.value.diagnostic_snapshot["joystick_feedback"]["reason"] == "timestamp_mismatch"


@pytest.mark.parametrize("reason", ["unexpected_input_source", "feedback_invalid", "hardware", "no_prior_match"])
def test_joystick_grace_requires_previously_matched_valid_sitl_feedback(joystick_session, reason):
    session, clock, feedback = joystick_session
    session._simulation = reason != "hardware"
    if reason != "no_prior_match":
        feedback(1_000_000)
        session._require_active()

    clock.now += 0.05
    source = (
        ManualControlSetpoint.SOURCE_RC if reason == "unexpected_input_source" else ManualControlSetpoint.SOURCE_MAVLINK_0
    )
    feedback(1_041_000, valid=reason != "feedback_invalid", source=source)
    with pytest.raises(RuntimeError, match="joystick input is no longer selected") as failure:
        session._require_active()
    expected = "timestamp_mismatch" if reason in {"hardware", "no_prior_match"} else reason
    assert failure.value.diagnostic_snapshot["joystick_feedback"]["reason"] == expected


# Starting and arming -------------------------------------------------------


def test_wait_ready_captures_the_launch_pose_before_prearm_checks_pass(isolated):
    def setup(px4):
        px4.preflight = False
        px4.x, px4.y, px4.heading = 1.0, 2.0, 0.5

    with flight_session(FlightPolicy.open(), setup=setup) as (session, _px4, _node):
        assert session.wait_ready()["position_ned"] == pytest.approx([1.0, 2.0, 0.0])
        assert session.launch_heading_rad == 0.5
        assert session.forward_right_pose(1.0, 0.0, 1.0).north_m == pytest.approx(math.cos(0.5))


def test_arming_recovers_from_a_lost_acknowledgement(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        px4.drop_acks[ARM] = 1
        session.wait_ready()
        armed = session.arm("position")
        assert px4.armed and armed["ground_ned"] == pytest.approx((0.0, 0.0, 0.0))
        assert sum(message.command == ARM for message in px4.commands) >= 2
        assert {message.source_component for message in node.published("/fmu/in/vehicle_command")} == {191}


def test_stabilized_arming_waits_for_selected_low_throttle(isolated):
    def setup(px4):
        missed_low_samples = 0

        def publish(topic, message):
            nonlocal missed_low_samples
            if topic.startswith("/fmu/in/manual_control_input") and message.throttle == -1.0:
                if missed_low_samples < 5:
                    missed_low_samples += 1
                    return
            if topic.startswith("/fmu/in/vehicle_command") and message.command == ARM:
                assert px4.manual.throttle == -1.0
            px4.on_publish(topic, message)

        px4.node.on_publish = publish

    with flight_session(FlightPolicy.open(), setup=setup) as (session, px4, _node):
        session.wait_ready()
        session.arm("stabilized")
        assert px4.armed and px4.mode == "stabilized"


def test_only_acknowledgements_addressed_to_atlas_count(isolated):
    with flight_session(FlightPolicy.open()) as (session, _px4, _node):
        session._accept("ack", VehicleCommandAck(command=LAND, target_component=1))
        assert LAND not in session._acks
        session._accept("ack", VehicleCommandAck(command=LAND, target_component=191))
        assert LAND in session._acks


def test_a_rejected_command_fails_with_px4s_result(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, _node):
        px4.reject.add(SET_MODE)
        session.wait_ready()
        with pytest.raises(RuntimeError, match="rejected command"):
            session.arm("position")
        assert not px4.armed


def test_on_hardware_the_pilot_arms_and_atlas_rearms_only_with_confirmation():
    events = []
    with flight_session(simulation=False, on_event=lambda kind, message: events.append(kind)) as (
        session, px4, _node,
    ):
        with pytest.raises(RuntimeError, match="safety pilot arms"):
            session.arm("position")
        session._origin_source = "start"  # The first flight has started.
        with pytest.raises(RuntimeError, match="operator confirmation"):
            session.arm("position")
        session._confirm_rearm = lambda _reason: False
        with pytest.raises(RuntimeError, match="operator confirmation"):
            session.arm("position")
        assert not px4.armed
        session._confirm_rearm = lambda _reason: True
        session.arm("position")
        assert px4.armed and events == ["rearm_confirmed"]


def test_the_aaa_replay_refuses_stabilized_arming():
    with flight_session() as (session, px4, _node):
        with pytest.raises(RuntimeError, match="simulation-only"):
            session.arm("stabilized")
        assert not px4.armed


# Flying --------------------------------------------------------------------


def test_a_gazebo_flight_takes_off_moves_holds_and_lands(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        takeoff = session.takeoff(1.5, mode="position")
        assert takeoff["method"] == "native" and takeoff["measured_up_m"] == pytest.approx(1.5, abs=0.15)
        session.goto(Pose(1.0, 0.0, 1.5), speed_mps=1.0, timeout_seconds=15)
        assert (px4.x, -px4.z) == pytest.approx((1.0, 1.5), abs=0.25)
        assert session.hold(1.0, tolerance_m=0.25)["maximum_drift_m"] < 0.25
        assert session.land(timeout_seconds=20)["landed"]
        assert px4.landed and not px4.armed
        assert {message.source_component for message in node.published("/fmu/in/vehicle_command")} == {191}


def test_level_position_goto_accepts_height_within_the_requested_band(isolated, monkeypatch):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        hover_down = px4.z
        original_goal = px4._goal

        def level_goal():
            goal = original_goal()
            if goal is not None:
                # Model PX4 retaining its entry altitude during lateral travel.
                return goal[0], goal[1], hover_down, goal[3]
            return None

        monkeypatch.setattr(px4, "_goal", level_goal)
        before = len(node.published("/fmu/in/manual_control_input"))
        session.goto(
            Pose(0.5, 0.0, 1.26), tolerance_m=0.12, height_tolerance_m=0.30, settling_seconds=2.0,
        )
        sticks = node.published("/fmu/in/manual_control_input")[before:]
        assert sticks and px4.x == pytest.approx(0.5, abs=0.12)
        assert all(message.throttle == 0.0 for message in sticks)


def test_a_stick_takeoff_confirms_neutral_hover_after_settling_drop(monkeypatch):
    with flight_session(time_scale=4.0) as (session, px4, node):
        _aaa_replay_start(session)
        park = session.park
        release_height = None
        release_speed = None

        def park_with_settling_drop():
            nonlocal release_height, release_speed
            release_height = session.pose().up_m
            location = session._sample("local")
            release_speed = max(abs(location.vz), abs(location.z_deriv))
            park()
            px4.z += 0.07

        monkeypatch.setattr(session, "park", park_with_settling_drop)
        result = execute_maneuver(
            session, {"kind": "takeoff", "method": "stick", "mode": "position",
                      "altitude_up_m": 1.0, "height_tolerance_m": 0.20},
            time.monotonic() + 10.0,
        )
        assert result["method"] == "stick" and result["mode"] == "position"
        assert release_height == pytest.approx(1.0, abs=0.10)
        assert release_speed <= 0.05
        hover = result["neutral_hover"]
        assert hover["neutral_sticks"] and hover["duration_seconds"] == 1.5
        assert hover["measured_up_m"] == pytest.approx(1.0, abs=0.20)
        assert -px4.z == pytest.approx(1.0, abs=0.20)
        assert session._target is None
        manual = node.published("/fmu/in/manual_control_input")
        assert any(message.throttle > 0 for message in manual)
        assert manual[-1].throttle == 0.0


def test_stick_takeoff_rejects_a_height_shortfall_after_centering_sticks(monkeypatch):
    with flight_session(time_scale=4.0) as (session, px4, _node):
        _aaa_replay_start(session)
        park = session.park

        def park_below_band():
            park()
            px4.z = -0.75

        monkeypatch.setattr(session, "park", park_below_band)
        with pytest.raises(TimeoutError, match="PX4 position was outside the hover band"):
            session.takeoff(1.0, method="stick", height_tolerance_m=0.20, timeout_seconds=5.0)
        assert session._target is None


@pytest.mark.parametrize("mode", ["position", "altitude", "stabilized"])
def test_stick_takeoff_blends_into_the_height_controller(isolated, monkeypatch, mode):
    with flight_session(FlightPolicy.open()) as (session, _px4, node):
        session.wait_ready()
        goto = session.goto
        manual_topic = "/fmu/in/manual_control_input"

        def goto_after_liftoff(*args, **kwargs):
            if mode == "stabilized":
                assert 0.15 <= session.pose().up_m <= 0.25
            before = node.published(manual_topic)
            result = goto(*args, **kwargs)
            after = node.published(manual_topic)[len(before):]
            assert after
            assert after[0].throttle == pytest.approx(before[-1].throttle, abs=0.08)
            return result

        monkeypatch.setattr(session, "goto", goto_after_liftoff)
        result = session.takeoff(1.0, method="stick", mode=mode)
        assert result["mode"] == mode
        assert session._takeoff_handoff is None


@pytest.mark.parametrize("portable", [False, True], ids=["python", "portable"])
def test_native_takeoff_hands_off_to_position_from_a_settled_hover_short_of_target(
    isolated, monkeypatch, portable
):
    with flight_session(FlightPolicy.open()) as (session, px4, _node):
        original_goal = px4._goal

        def goal():
            target = original_goal()
            if px4.mode == "takeoff":
                return target[0], target[1], target[2] + 0.20, target[3]
            return target

        monkeypatch.setattr(px4, "_goal", goal)
        if portable:
            takeoff = execute_maneuver(
                session, {"kind": "takeoff", "altitude_up_m": 1.0, "mode": "position"},
                time.monotonic() + 8.0,
            )
        else:
            takeoff = session.takeoff(1.0, mode="position", timeout_seconds=8.0)
        assert takeoff["measured_up_m"] == pytest.approx(0.80, abs=0.01)
        assert takeoff["mode_change"]["mode"] == "position"
        assert session.pose().up_m == pytest.approx(0.80, abs=0.01)
        assert px4.mode == "position"


def test_native_takeoff_refuses_position_handoff_outside_the_requested_height_band(monkeypatch):
    with flight_session(time_scale=4.0) as (session, px4, _node):
        original_goal = px4._goal

        def goal():
            target = original_goal()
            if px4.mode == "takeoff":
                return target[0], target[1], target[2] + 0.12, target[3]
            return target

        monkeypatch.setattr(px4, "_goal", goal)
        _aaa_replay_start(session)
        with pytest.raises(TimeoutError, match="reached 0.58 m of 0.70 m"):
            execute_maneuver(
                session, {"kind": "takeoff", "altitude_up_m": 0.70, "mode": "position",
                          "height_tolerance_m": 0.05},
                time.monotonic() + 2.5,
            )
        assert px4.mode == "takeoff"
        assert session.land()["disarmed"]


@pytest.mark.parametrize("vicon_fault", [None, "drift", "frozen"])
def test_portable_position_hover_observes_with_neutral_sticks(vicon_fault, monkeypatch):
    vicon_topic = "/vicon/test"
    with flight_session(time_scale=4.0, vicon_pose_topic=vicon_topic) as (session, px4, node):
        _aaa_replay_start(session)
        session.takeoff(0.70, mode="position", height_tolerance_m=0.05)
        original_publish = px4.publish
        frozen_stamp = px4.time_us

        def publish():
            original_publish()
            vicon = PoseStamped()
            stamp_us = frozen_stamp if vicon_fault == "frozen" else px4.time_us
            vicon.header.stamp.sec, us = divmod(stamp_us, 1_000_000)
            vicon.header.stamp.nanosec = us * 1_000
            vicon.pose.position.z = 0.5 if vicon_fault == "drift" else -px4.z
            node.subscriptions[vicon_topic](vicon)

        monkeypatch.setattr(px4, "publish", publish)
        _wait(lambda: session._sample("vicon", 1) is not None)
        maneuver = {"kind": "hover", "mode": "position", "duration_seconds": 0.6,
                    "maximum_drift_m": 0.15, "height_tolerance_m": 0.05, "altitude_up_m": 0.70}
        manual_topic = "/fmu/in/manual_control_input"
        before = len(node.published(manual_topic))
        if vicon_fault is None:
            result = execute_maneuver(session, maneuver, time.monotonic() + 1.2)
            assert result["neutral_sticks"]
            assert result["maximum_vicon_drift_m"] < 0.01
        else:
            reason = "Vicon position was outside" if vicon_fault == "drift" else "window was incomplete"
            with pytest.raises(TimeoutError, match=reason):
                execute_maneuver(session, maneuver, time.monotonic() + 1.2)
        sticks = node.published(manual_topic)[before:]
        assert sticks and all(not message.sticks_moving and message.throttle == 0.0 for message in sticks)
        assert session._target is None


def test_hold_counts_px4_time_not_wall_time(isolated):
    with flight_session(FlightPolicy.open(), time_scale=4.0) as (session, _px4, _node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        result = session.hold(2.0)
        assert result["duration_seconds"] == 2.0
        assert result["elapsed_s"] < 1.5


def test_landing_when_already_landed_returns_at_once(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, _node):
        session.wait_ready()
        assert session.land()["already_landed"]
        assert not any(message.command == LAND for message in px4.commands)


# Feature phases -------------------------------------------------------------


def test_a_feature_phase_follows_a_primed_app_and_atlas_takes_back_control(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        with _Feature(node, px4, [0.5, 0.0, -1.0]) as feature:
            def done_near_target() -> None:
                _wait(lambda: px4.x > 0.45)
                feature.request("done")

            threading.Thread(target=done_near_target, daemon=True).start()
            result = session.feature_phase(timeout_seconds=20)
            # The app stops its setpoints once PX4 leaves Offboard, inside the grace period.
            time.sleep(OUTSIDE_PHASE_GRACE_SECONDS + 0.3)
        assert result["ended_by"] == "done"
        assert result["atlas_switched_to_offboard"]
        assert result["refused_messages"] == 0 and result["allowed_messages"] > 0
        assert result["feature_stopped"] is None
        assert px4.mode == "position" and session.mode == "position"
        # Atlas's own commands and setpoints on the shared topics were never judged as the feature's.
        assert not any(key.startswith("refused:") for key in session._guard.counts)
        assert session._guard.fault is None and not node.feature_stopped()


def test_a_feature_that_streams_setpoints_after_its_phase_is_killed(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        phase_seen = threading.Event()

        def streaming() -> bool:
            # Starts with the phase and never stops: it ignores the handback to Position.
            if session._phase is not None:
                phase_seen.set()
            return phase_seen.is_set()

        with _Feature(node, px4, [0.5, 0.0, -1.0], setpoints_when=streaming) as feature:
            def done_near_target() -> None:
                _wait(lambda: px4.x > 0.45)
                feature.request("done")

            threading.Thread(target=done_near_target, daemon=True).start()
            assert session.feature_phase(timeout_seconds=20)["ended_by"] == "done"
            _wait(node.feature_stopped, 3)
        assert "outside a feature phase while the drone is armed" in session._guard.fault
        with pytest.raises(RuntimeError, match="outside a feature phase"):
            session.goto(Pose(0.0, 0.0, 1.0))


def test_px4_entering_a_mode_the_phase_does_not_allow_hands_control_to_atlas(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        with _Feature(node, px4, [0.5, 0.0, -1.0]):
            def leave_offboard() -> None:
                _wait(lambda: px4.mode == "offboard")
                time.sleep(0.5)  # Let Atlas confirm its own Offboard switch first.
                with px4.lock:
                    px4.mode = "loiter"  # Not requested through the guard, and no failsafe.

            threading.Thread(target=leave_offboard, daemon=True).start()
            with pytest.raises(RuntimeError, match="PX4 entered hold during the feature phase"):
                session.feature_phase(timeout_seconds=20)


def test_an_allowed_mode_change_keeps_the_phase_running(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        with _Feature(node, px4, [0.5, 0.0, -1.0]) as feature:
            def hold_then_done() -> None:
                _wait(lambda: px4.mode == "offboard")
                time.sleep(0.5)  # Let Atlas confirm its own Offboard switch first.
                feature.command(SET_MODE, 1, 4, 3)  # Auto Hold
                _wait(lambda: px4.mode == "loiter")
                time.sleep(0.3)
                feature.request("done")

            threading.Thread(target=hold_then_done, daemon=True).start()
            result = session.feature_phase(timeout_seconds=20, allowed_modes=["hold"])
        assert result["ended_by"] == "done" and result["allowed_modes"] == ["hold"]
        assert px4.mode == "position"


def test_a_feature_mode_request_outside_allowed_modes_hands_control_to_atlas(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        with _Feature(node, px4, [0.5, 0.0, -1.0]) as feature:
            def request_position() -> None:
                _wait(lambda: px4.mode == "offboard")
                feature.command(SET_MODE, 1, 3)

            threading.Thread(target=request_position, daemon=True).start()
            with pytest.raises(RuntimeError, match="does not allow"):
                session.feature_phase(timeout_seconds=20)
        # PX4 already switched; Atlas killed the feature and holds in Position on neutral sticks.
        assert node.feature_stopped() and px4.mode == "position" and session.mode is None


def test_a_refused_mode_that_reached_px4_is_undone_with_position(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        with _Feature(node, px4, [0.5, 0.0, -1.0]) as feature:
            def request_altitude() -> None:
                _wait(lambda: px4.mode == "offboard")
                time.sleep(0.5)  # Let Atlas confirm its own Offboard switch first.
                feature.command(SET_MODE, 1, 2)  # Altitude flies on the sticks Atlas holds neutral.

            threading.Thread(target=request_altitude, daemon=True).start()
            with pytest.raises(RuntimeError, match="pilot sticks"):
                session.feature_phase(timeout_seconds=20, allowed_modes=["offboard"])
        assert node.feature_stopped()
        _wait(lambda: px4.mode == "position")


def test_atlas_never_fights_a_px4_failsafe_when_it_takes_over(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        with _Feature(node, px4, [0.5, 0.0, -1.0]):
            def failsafe() -> None:
                _wait(lambda: px4.mode == "offboard")
                time.sleep(0.5)
                with px4.lock:
                    px4.failsafe, px4.mode = True, "altitude"  # PX4's own choice.

            threading.Thread(target=failsafe, daemon=True).start()
            with pytest.raises(RuntimeError, match="failsafe"):
                session.feature_phase(timeout_seconds=20)
        assert node.feature_stopped()
        time.sleep(0.3)
        assert px4.mode == "altitude"  # Atlas sent no competing mode change.


def test_a_feature_setpoint_outside_its_region_stops_the_feature_and_atlas_holds():
    with flight_session() as (session, px4, node):
        _aaa_replay_start(session)
        session.takeoff(1.0, mode="position")
        with _Feature(node, px4, [0.0, 0.0, -1.0]) as feature:
            def leave_the_region() -> None:
                _wait(lambda: px4.mode == "offboard")
                feature.target = [2.0, 0.0, -1.0]

            threading.Thread(target=leave_the_region, daemon=True).start()
            with pytest.raises(RuntimeError, match="outside the approved feature region"):
                session.feature_phase(FeatureRegion.circle(1.0), timeout_seconds=20)
            assert node.feature_stopped()
            # Atlas holds where the drone is with its own Offboard stream.
            assert px4.mode == "offboard" and session.mode == "offboard"
            time.sleep(0.3)
            assert math.hypot(px4.x, px4.y) < 0.3
            # The setpoint went through float32 message fields.
            assert px4.setpoint[:2] == pytest.approx(session._target[:2], abs=1e-6)


def test_a_feature_setpoint_outside_its_region_is_refused_before_offboard_too():
    with flight_session() as (session, px4, node):
        _aaa_replay_start(session)
        session.takeoff(1.0, mode="position")
        in_phase = _Feature(node, px4, [2.0, 0.0, -1.0], setpoints_when=lambda: session._phase is not None)
        with in_phase, pytest.raises(RuntimeError, match="outside the approved feature region"):
            session.feature_phase(FeatureRegion.circle(1.0), timeout_seconds=20)
        # PX4's position controller reads the topic in Position too; Atlas stopped the feature there.
        assert node.feature_stopped() and px4.mode == "position"


def test_a_feature_phase_on_the_ground_lets_an_open_app_arm_fly_and_land(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        with _Feature(node, px4, [0.0, 0.0, -1.0]) as feature:
            def fly() -> None:
                # Only a stream inside the phase counts as primed, as PX4 requires before Offboard.
                _wait(lambda: session._guard.offboard_primed())
                feature.command(SET_MODE, 1, 6)
                feature.command(ARM, 1)
                _wait(lambda: -px4.z > 0.95)
                feature.command(LAND)

            threading.Thread(target=fly, daemon=True).start()
            result = session.feature_phase(timeout_seconds=30, allowed_modes=["offboard", "land"])
        assert result["ended_by"] == "landed" and result["airborne_seen"]
        assert px4.landed and not px4.armed


def _command_as(node, component: int, command: int, *parameters: float, stamp: int = 123) -> None:
    message = VehicleCommand(command=command, source_system=1, source_component=component, timestamp=stamp)
    for number, value in enumerate(parameters, 1):
        setattr(message, f"param{number}", float(value))
    node.feature("vehicle_command", message)


def test_a_feature_cannot_pass_as_atlas_by_its_source_component(isolated):
    with flight_session(FlightPolicy.open()) as (session, _px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        # Simulation-only tests may drive PX4 through Athena's tools (component 190).
        _command_as(node, 190, SET_MODE, 1, 3)
        assert session._guard.fault is None
        # Atlas's own component 191 counts only for commands this session sent.
        _command_as(node, 191, SET_MODE, 1, 6)
        assert node.feature_stopped() and "would fight it" in session._guard.fault


def test_px4_acks_atlas_commands_and_catches_commands_atlas_never_saw(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        _command_as(node, 1, LAND)
        _wait(lambda: px4.mode == "land")
        # Every ack so far answers a command the guard saw, Atlas's own included.
        session._guard.check_acks(time.monotonic() + ACK_MATCH_SECONDS)
        assert session._guard.fault is None and not node.feature_stopped()
        # A feature commands Offboard through PX4's /fmu/vehicle_command service.
        session._accept("ack", VehicleCommandAck(
            command=SET_MODE, result=VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
            target_system=1, target_component=1,
        ))
        session._guard.check_acks(time.monotonic() + ACK_MATCH_SECONDS)
        assert node.feature_stopped() and "never received that command" in session._guard.fault


def test_under_the_aaa_policy_component_190_covers_only_the_runners_commands():
    with flight_session() as (session, _px4, node):
        _aaa_replay_start(session)
        session.takeoff(1.0, mode="position")
        _command_as(node, 190, SET_MODE, 1, 3)  # The runner's Position request.
        assert session._guard.fault is None and not node.feature_stopped()
        _command_as(node, 190, SET_MODE, 1, 6)  # Offboard: the runner never sends it.
        assert node.feature_stopped() and "would fight it" in session._guard.fault


def test_a_feature_cannot_command_while_atlas_flies_but_may_always_land(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        feature = _Feature(node, px4, [0.0, 0.0, -1.0])
        feature.command(LAND)
        _wait(lambda: px4.mode == "land")
        with pytest.raises(RuntimeError, match="requested landing"):
            session.goto(Pose(0.5, 0.0, 1.0))
        session.land(timeout_seconds=20)

    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        _Feature(node, px4, [0.0, 0.0, -1.0]).command(SET_MODE, 1, 6)
        # The command reached PX4; Atlas has the feature killed and fails its own step.
        assert node.feature_stopped()
        with pytest.raises(RuntimeError, match="would fight it"):
            session.goto(Pose(0.5, 0.0, 1.0))
