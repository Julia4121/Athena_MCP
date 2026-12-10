"""The merged FlightSession, flown against a fake PX4.

These replace the white-box tests of the former sim_bringup session: the
same behaviors, checked through the one session Gazebo tests and AAA share.
"""

from __future__ import annotations

import math
import threading
import time

import pytest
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
from px4_msgs.msg import (
    ManualControlSetpoint,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
)
from std_msgs.msg import String

from .fake_px4 import ISOLATED_ENVIRONMENT, flight_session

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
    """Publish like an Offboard app on its remapped topics, at 20 Hz."""

    def __init__(self, node, target_ned):
        self.node, self.target = node, list(target_ned)
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def _run(self) -> None:
        while not self.stop.is_set():
            self.node.feature("offboard_control_mode", OffboardControlMode(position=True))
            self.node.feature("trajectory_setpoint", TrajectorySetpoint(
                position=self.target, velocity=[math.nan] * 3, acceleration=[math.nan] * 3, yaw=0.0,
            ))
            time.sleep(0.05)

    def command(self, command: int, *parameters: float) -> None:
        message = VehicleCommand(command=command, source_system=1, source_component=1)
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
    with pytest.raises(ValueError, match="height"):
        session._absolute(Pose(0.0, 0.0, 1.9, 0.0))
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


def test_manual_messages_come_from_atlas_and_allow_minimum_arming_throttle():
    message = manual_message(ManualControlSetpoint, (0.0, 0.0, 0.0, -1.0), 123)
    assert message.throttle == -1.0 and message.sticks_moving
    assert message.data_source == ManualControlSetpoint.SOURCE_MAVLINK_0
    assert message.timestamp_sample == 123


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


def test_a_stick_takeoff_climbs_under_the_aaa_replay_policy():
    with flight_session() as (session, px4, _node):
        _aaa_replay_start(session)
        result = session.takeoff(1.0, method="stick")
        assert result["method"] == "stick" and result["mode"] == "position"
        assert -px4.z == pytest.approx(1.0, abs=0.25)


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


def test_a_feature_phase_forwards_a_primed_app_and_atlas_takes_back_control(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        with _Feature(node, [0.5, 0.0, -1.0]) as feature:
            def done_near_target() -> None:
                _wait(lambda: px4.x > 0.45)
                feature.request("done")

            threading.Thread(target=done_near_target, daemon=True).start()
            result = session.feature_phase(timeout_seconds=20)
        assert result["ended_by"] == "done"
        assert result["atlas_switched_to_offboard"]
        assert result["refused_messages"] == 0 and result["forwarded_messages"] > 0
        assert px4.mode == "position" and session.mode == "position"


def test_a_feature_setpoint_outside_its_region_is_refused_and_atlas_holds():
    with flight_session() as (session, px4, node):
        _aaa_replay_start(session)
        session.takeoff(1.0, mode="position")
        with _Feature(node, [2.0, 0.0, -1.0]), pytest.raises(RuntimeError, match="outside the approved feature region"):
            session.feature_phase(FeatureRegion.circle(1.0), timeout_seconds=20)
        assert px4.mode == "offboard" and session.mode == "offboard"
        time.sleep(0.3)
        assert math.hypot(px4.x, px4.y) < 0.3


def test_a_feature_phase_on_the_ground_lets_an_open_app_arm_fly_and_land(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        with _Feature(node, [0.0, 0.0, -1.0]) as feature:
            def fly() -> None:
                # Only a stream inside the phase counts as primed, as PX4 requires before Offboard.
                _wait(lambda: session._guard.offboard_primed())
                feature.command(SET_MODE, 1, 6)
                feature.command(ARM, 1)
                _wait(lambda: -px4.z > 0.95)
                feature.command(LAND)

            threading.Thread(target=fly, daemon=True).start()
            result = session.feature_phase(timeout_seconds=30)
        assert result["ended_by"] == "landed" and result["airborne_seen"]
        assert px4.landed and not px4.armed


def test_a_feature_cannot_command_while_atlas_flies_but_may_always_land(isolated):
    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        feature = _Feature(node, [0.0, 0.0, -1.0])
        feature.command(LAND)
        _wait(lambda: px4.mode == "land")
        with pytest.raises(RuntimeError, match="requested landing"):
            session.goto(Pose(0.5, 0.0, 1.0))
        session.land(timeout_seconds=20)

    with flight_session(FlightPolicy.open()) as (session, px4, node):
        session.wait_ready()
        session.takeoff(1.0, mode="position")
        _Feature(node, [0.0, 0.0, -1.0]).command(SET_MODE, 1, 6)
        assert px4.mode == "position"
        with pytest.raises(RuntimeError, match="would fight it"):
            session.goto(Pose(0.5, 0.0, 1.0))
