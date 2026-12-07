"""Flight geometry and control decisions without a running simulator."""

from __future__ import annotations

import math
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(
    0, str(Path(__file__).resolve().parents[1] / "scaffold" / "sim_bringup")
)

from sim_bringup import flight, test_support


def test_wait_ready_accepts_valid_launch_pose_before_current_mode_passes_preflight() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._closed = False
    session._mode = None
    session._subscriptions = []
    session._status_received_ns = session._position_received_ns = session._land_received_ns = 1
    session._types = dict.fromkeys(("status", "position", "land"), object)
    session._support = Mock()
    session.node = Mock()
    session._ensure_command_channel = Mock()
    session._fresh = Mock(return_value=True)
    session._spin = Mock(side_effect=AssertionError("Telemetry is already ready"))
    session._status = SimpleNamespace(nav_state=4, arming_state=1, pre_flight_checks_pass=False)
    session._position = SimpleNamespace(
        x=1.0, y=2.0, z=3.0, vx=0.0, vy=0.0, vz=0.0, heading=0.5,
        xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True,
    )
    session._land = SimpleNamespace(landed=True)

    assert session.wait_ready()["position_ned"] == [1.0, 2.0, 3.0]
    assert session._launch_heading_rad == 0.5
    session._spin.assert_not_called()


def test_pose_uses_launch_relative_neu_and_rejects_nonfinite_values() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (5.0, -2.0, 0.3)
    session._closed = False
    assert session._absolute(flight.Pose(1.0, 2.0, 1.5)) == (6.0, 0.0, -1.2)
    with pytest.raises(ValueError, match="finite"):
        flight.Pose(math.nan, 0, 1)


def test_forward_right_pose_uses_captured_launch_heading() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._closed = False
    session._launch_heading_rad = math.pi / 2
    session._held_yaw = 0.0  # A later turn must not rotate the route frame.

    pose = session.forward_right_pose(4.0, 1.0, 3.0)

    assert (pose.north_m, pose.east_m, pose.up_m) == pytest.approx((-1.0, 4.0, 3.0))
    with pytest.raises(ValueError, match="heading"):
        flight.pose_from_forward_right(1.0, 0.0, 1.0, math.nan)


def test_origin_anchors_at_arming_without_changing_route_heading() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._launch_heading_rad = math.pi / 2
    session._closed = False
    session._position = SimpleNamespace(x=0.2, y=-0.1, z=0.35)
    session._valid_position = Mock(return_value=True)
    session._held_yaw = math.pi / 2
    session._offboard_stream = Mock()
    session._offboard_setpoint = Mock(return_value="stationary setpoint")

    session._anchor_origin_at_arming()

    assert session._absolute(flight.Pose(0.0, 0.0, 2.0)) == pytest.approx(
        (0.2, -0.1, -1.65)
    )
    assert session.forward_right_pose(1.0, 0.0, 2.0).east_m == pytest.approx(1.0)
    session._offboard_setpoint.assert_called_once_with(
        (0.2, -0.1, 0.35), math.pi / 2
    )
    session._offboard_stream.update.assert_called_once_with(1, "stationary setpoint")


def test_path_budget_accounts_for_manual_mode_and_route_length() -> None:
    points = [flight.Pose(0, 0, 2), flight.Pose(3, 4, 2)]
    manual = flight.estimate_path_budget(points, mode="position", speed_mps=0.7)
    offboard = flight.estimate_path_budget(points, mode="offboard", speed_mps=0.7)

    assert manual["length_m"] == pytest.approx(5.0)
    assert manual["minimum_seconds"] == pytest.approx(5 / 0.7 + 2)
    assert manual["recommended_seconds"] > offboard["recommended_seconds"]
    with pytest.raises(ValueError, match="different positions"):
        flight.estimate_path_budget([points[0], points[0]], mode="position", speed_mps=0.7)


def test_path_projection_cannot_jump_to_later_leg_at_crossing() -> None:
    points = [(-1.0, -1.0, 0.0), (1.0, 1.0, 0.0), (-1.0, 1.0, 0.0), (1.0, -1.0, 0.0)]
    lengths = flight._route_lengths(points)
    early, _ = flight._project_progress((0, 0, 0), points, lengths, 0, 1.8)
    late, _ = flight._project_progress((0, 0, 0), points, lengths, 5.5, 6.8)
    assert early == pytest.approx(math.sqrt(2))
    assert late > 6.0


def test_path_yaw_interpolates_across_short_angle() -> None:
    _, yaw = flight._route_pose(
        [(0, 0, 0), (1, 0, 0)],
        [math.radians(170), math.radians(-170)],
        [0, 1],
        0.5,
    )
    assert abs(yaw) == pytest.approx(math.pi)


def test_position_and_stabilized_controls_use_different_axes() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._position = SimpleNamespace(
        x=0.0, y=0.0, z=0.0, vx=0.0, vy=0.0, vz=0.0, heading=0.0
    )
    session._set_manual = Mock()
    session._mode = "position"
    session._control((1.0, 0.0, -1.0), 0.0, 0.7)
    position_axes = session._set_manual.call_args.kwargs
    assert position_axes["pitch"] > 0
    assert position_axes["throttle"] > 0
    session._mode = "stabilized"
    session._control((0.0, 0.0, -1.0), 0.0, 0.0)
    stabilized_axes = session._set_manual.call_args.kwargs
    assert stabilized_axes["throttle"] > 0
    assert stabilized_axes["pitch"] == 0


def _px4_vertical_speed(stick: float) -> float:
    """PX4 Position-mode climb rate for a throttle stick, with default parameters."""

    magnitude = max(0.0, (abs(stick) - 0.1) / 0.9)
    shaped = 0.4 * magnitude + 0.6 * magnitude**3
    return math.copysign(shaped * (3.0 if stick > 0 else 1.5), stick)


@pytest.mark.parametrize("up_velocity", [0.05, 0.3, 0.6, -0.1, -0.7, -1.2])
def test_position_throttle_requests_the_intended_vertical_speed(up_velocity: float) -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    stick = session._vertical_stick(up_velocity)
    assert _px4_vertical_speed(stick) == pytest.approx(up_velocity, abs=1e-4)


def test_position_throttle_is_neutral_without_vertical_demand() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    assert session._vertical_stick(0.0) == 0.0


def test_takeoff_timeout_reports_the_altitude_shortfall() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._status = SimpleNamespace(arming_state=2)
    session._types = {"status": SimpleNamespace(ARMING_STATE_ARMED=2)}
    session._mode = "position"
    session._origin = (0.0, 0.0, -0.1)
    session._position = SimpleNamespace(x=0.0, y=0.0, z=-2.67, vz=-0.02)
    session._deadline = Mock(return_value=100.0)
    session._remaining = Mock(return_value=90.0)
    session.goto = Mock(side_effect=TimeoutError("Flight path did not settle"))

    with pytest.raises(TimeoutError, match=r"reached 2\.57 m of 3\.00 m \(0\.43 m short, climbing 0\.02") as error:
        session.takeoff(3.0)
    assert "Flight path did not settle" in str(error.value)


def test_mode_takeover_neutralizes_input() -> None:
    class Status:
        ARMING_STATE_ARMED = 2
        NAVIGATION_STATE_POSCTL = 2

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._closed = False
    session._mode = "position"
    session._types = {"status": Status}
    session._status = SimpleNamespace(
        nav_state=18, arming_state=2, failsafe=False, failsafe_and_user_took_over=False
    )
    session._position = SimpleNamespace(x=0.0, y=0.0, z=0.0)
    session._status_received_ns = 1
    session._position_received_ns = 1
    session._land = None
    session._fresh = Mock(return_value=True)
    session._valid_position = Mock(return_value=True)
    session._neutral_manual = Mock()
    with pytest.raises(RuntimeError, match="left the commanded armed mode"):
        session._require_active()
    session._neutral_manual.assert_called_once()


@pytest.mark.parametrize(("status_age_seconds", "stale"), [(10.0, False), (16.0, True)])
def test_active_check_uses_bounded_status_age_with_fresh_position(
    status_age_seconds: float, stale: bool
) -> None:
    class Status:
        ARMING_STATE_ARMED = 2
        NAVIGATION_STATE_POSCTL = 2

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._closed = False
    session._mode = "position"
    session._types = {"status": Status}
    session._status = SimpleNamespace(
        arming_state=Status.ARMING_STATE_ARMED,
        nav_state=Status.NAVIGATION_STATE_POSCTL,
        failsafe=False,
        failsafe_and_user_took_over=False,
    )
    session._position = SimpleNamespace(x=0.0, y=0.0, z=0.0)
    session._land = None
    session._status_received_ns = flight.time.monotonic_ns() - int(status_age_seconds * 1e9)
    session._position_received_ns = flight.time.monotonic_ns()
    session._valid_position = Mock(return_value=True)
    session._neutral_manual = Mock()

    if stale:
        with pytest.raises(RuntimeError, match="status or local position is stale"):
            session._require_active()
        session._neutral_manual.assert_called_once()
    else:
        session._require_active()
        session._neutral_manual.assert_not_called()


def test_failed_mode_confirmation_restores_offboard_stream() -> None:
    class Status:
        NAVIGATION_STATE_ALTCTL = 1

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._closed = False
    session._mode = "offboard"
    session._types = {
        "status": Status,
        "command": SimpleNamespace(VEHICLE_CMD_DO_SET_MODE=176),
    }
    session._status = SimpleNamespace(nav_state=14)
    session._status_received_ns = 1
    session._fresh = Mock(return_value=True)
    session._manual_stream = SimpleNamespace(cycles_sent=0)
    session._offboard_stream = object()
    session._ensure_manual_stream = Mock()
    session._neutral_manual = Mock()
    session._prime = Mock()
    calls: list[str] = []

    def accepted(*_args: object) -> None:
        calls.append("command")

    def no_confirmation(*_args: object) -> None:
        calls.append("wait")
        raise TimeoutError("mode not confirmed")

    session._command = Mock(side_effect=accepted)
    session._wait_state = Mock(side_effect=no_confirmation)

    def stop_offboard() -> None:
        session._offboard_stream = None
        calls.append("stop")

    def restore_stream(_deadline: float) -> None:
        session._offboard_stream = object()
        calls.append("restore")

    session._stop_offboard = Mock(side_effect=stop_offboard)
    session._ensure_offboard_stream = Mock(side_effect=restore_stream)
    with pytest.raises(TimeoutError, match="mode not confirmed"):
        session.set_mode("altitude")
    assert session._mode == "offboard"
    assert session._offboard_stream is not None
    assert session._command.call_count == 1
    assert calls == ["command", "stop", "wait", "restore"]


def test_missing_mode_ack_keeps_offboard_stream_active() -> None:
    class Status:
        NAVIGATION_STATE_ALTCTL = 1

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._closed = False
    session._mode = "offboard"
    session._types = {
        "status": Status,
        "command": SimpleNamespace(VEHICLE_CMD_DO_SET_MODE=176),
    }
    session._status = SimpleNamespace(nav_state=14)
    session._status_received_ns = 1
    session._fresh = Mock(return_value=True)
    session._manual_stream = SimpleNamespace(cycles_sent=0)
    session._offboard_stream = object()
    session._ensure_manual_stream = Mock()
    session._neutral_manual = Mock()
    session._prime = Mock()
    session._command = Mock(side_effect=TimeoutError("No mode command acknowledgement"))
    session._state = Mock(return_value="nav_state=14")
    session._stop_offboard = Mock()
    session._ensure_offboard_stream = Mock()

    with pytest.raises(TimeoutError, match="did not acknowledge altitude"):
        session.set_mode("altitude")

    assert session._command.call_count == 2
    session._stop_offboard.assert_not_called()
    assert session._offboard_stream is not None
    assert session._mode == "offboard"


def test_mode_change_accepts_fresh_state_when_ack_is_missing() -> None:
    class Status:
        NAVIGATION_STATE_ALTCTL = 1

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._closed = False
    session._mode = "offboard"
    session._types = {
        "status": Status,
        "command": SimpleNamespace(VEHICLE_CMD_DO_SET_MODE=176),
    }
    session._status = SimpleNamespace(nav_state=14)
    session._status_received_ns = 1
    session._fresh = Mock(return_value=True)
    session._manual_stream = SimpleNamespace(cycles_sent=0)
    session._offboard_stream = object()
    session._ensure_manual_stream = Mock()
    session._neutral_manual = Mock()
    session._prime = Mock()
    session._stop_offboard = Mock()
    session._snapshot = Mock(return_value={"nav_state": 1})

    def missing_ack(*_args):
        session._status.nav_state = Status.NAVIGATION_STATE_ALTCTL
        raise TimeoutError("No mode command acknowledgement")

    session._command = Mock(side_effect=missing_ack)
    result = session.set_mode("altitude")

    assert result["nav_state"] == Status.NAVIGATION_STATE_ALTCTL
    assert session._mode == "altitude"
    session._stop_offboard.assert_called_once()


def test_mode_change_retries_when_command_is_lost() -> None:
    class Status:
        NAVIGATION_STATE_ALTCTL = 1

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._closed = False
    session._mode = "offboard"
    session._types = {
        "status": Status,
        "command": SimpleNamespace(VEHICLE_CMD_DO_SET_MODE=176),
    }
    session._status = SimpleNamespace(nav_state=14)
    session._status_received_ns = 1
    session._fresh = Mock(return_value=True)
    session._manual_stream = SimpleNamespace(cycles_sent=0)
    session._offboard_stream = object()
    session._ensure_manual_stream = Mock()
    session._neutral_manual = Mock()
    session._prime = Mock()
    session._stop_offboard = Mock()
    session._snapshot = Mock(return_value={"nav_state": 1})

    def command(*_args):
        assert session._stop_offboard.call_count == 0
        if session._command.call_count == 1:
            raise TimeoutError("First mode command was lost")
        session._status.nav_state = Status.NAVIGATION_STATE_ALTCTL

    session._command = Mock(side_effect=command)
    session.set_mode("altitude")

    assert session._command.call_count == 2
    assert session._mode == "altitude"


def test_takeoff_without_mode_keeps_legacy_arming_and_navigation() -> None:
    class Status:
        ARMING_STATE_ARMED = 2

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._status = SimpleNamespace(arming_state=Status.ARMING_STATE_ARMED)
    session._mode = "position"
    session._types = {"status": Status}
    session.arm = Mock()
    session.goto = Mock(return_value={"mode": "position"})

    result = session.takeoff(1.5)

    assert result == {"mode": "position"}
    session.arm.assert_not_called()
    session.goto.assert_called_once()
    assert session.goto.call_args.args == (flight.Pose(0.0, 0.0, 1.5),)
    assert "mode" not in session.goto.call_args.kwargs


def test_takeoff_without_mode_arms_with_legacy_offboard_helper() -> None:
    class Status:
        ARMING_STATE_ARMED = 2

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._status = SimpleNamespace(arming_state=1)
    session._mode = None
    session._types = {"status": Status}
    session.arm = Mock()
    session.goto = Mock(return_value={})

    session.takeoff(1.0)

    session.arm.assert_called_once()


def test_takeoff_explicit_mode_is_selected_before_arming_and_liftoff() -> None:
    class Status:
        ARMING_STATE_ARMED = 2
        ARMING_STATE_DISARMED = 1

    calls: list[str] = []
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._status = SimpleNamespace(
        arming_state=Status.ARMING_STATE_DISARMED,
        pre_flight_checks_pass=False,
    )
    session._status_received_ns = 1
    session._types = {
        "status": Status,
        "command": SimpleNamespace(VEHICLE_CMD_COMPONENT_ARM_DISARM=400),
    }
    session._fresh = Mock(return_value=True)

    def set_mode(mode: str, *, timeout_seconds: float) -> None:
        calls.append(f"mode:{mode}")
        session._status.pre_flight_checks_pass = True

    def wait_state(predicate, _deadline, _label) -> None:
        calls.append("armed")
        session._status.arming_state = Status.ARMING_STATE_ARMED
        assert predicate(session._status)

    session.set_mode = Mock(side_effect=set_mode)
    session._wait_preflight_checks = Mock(
        side_effect=lambda _deadline: calls.append("preflight")
    )
    session._command = Mock(side_effect=lambda *_args: calls.append("arm_command"))
    session._wait_state = Mock(side_effect=wait_state)
    session._anchor_origin_at_arming = Mock(side_effect=lambda: calls.append("anchor"))
    session._manual_takeoff_until_liftoff = Mock(side_effect=lambda _deadline: calls.append("liftoff"))
    session.goto = Mock(side_effect=lambda *_args, **_kwargs: calls.append("goto") or {})

    session.takeoff(1.2, mode="position")

    assert calls == [
        "mode:position",
        "preflight",
        "arm_command",
        "armed",
        "anchor",
        "liftoff",
        "goto",
    ]
    session.set_mode.assert_called_once()
    assert session.set_mode.call_args.args == ("position",)


@pytest.mark.parametrize("armed_without_ack", [False, True])
def test_arm_recovers_from_missing_ack(armed_without_ack: bool) -> None:
    class Status:
        ARMING_STATE_ARMED = 2

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._types = {
        "status": Status,
        "command": SimpleNamespace(VEHICLE_CMD_COMPONENT_ARM_DISARM=400),
    }
    session._status = SimpleNamespace(arming_state=1)
    session._status_received_ns = 1
    session._fresh = Mock(return_value=True)

    def command(*_args) -> None:
        if session._command.call_count == 1:
            if armed_without_ack:
                session._status.arming_state = Status.ARMING_STATE_ARMED
            raise TimeoutError("arm acknowledgment missing")
        session._status.arming_state = Status.ARMING_STATE_ARMED

    session._command = Mock(side_effect=command)
    def confirm_state(predicate, _deadline, _label) -> None:
        assert predicate(session._status)

    session._wait_state = Mock(side_effect=confirm_state)

    session._arm_until_confirmed(flight.time.monotonic() + 2)

    assert session._command.call_count == (1 if armed_without_ack else 2)
    session._wait_state.assert_called_once()


def test_stabilized_takeoff_holds_minimum_throttle_until_armed() -> None:
    class Status:
        ARMING_STATE_ARMED = 2
        ARMING_STATE_DISARMED = 1

    calls: list[str] = []
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._status = SimpleNamespace(arming_state=Status.ARMING_STATE_DISARMED)
    session._status_received_ns = 1
    session._types = {
        "status": Status,
        "command": SimpleNamespace(VEHICLE_CMD_COMPONENT_ARM_DISARM=400),
    }
    session._manual_stream = Mock(cycles_sent=0)
    session._fresh = Mock(return_value=True)
    session.set_mode = Mock(side_effect=lambda *_args, **_kwargs: calls.append("mode"))
    session._set_manual = Mock(side_effect=lambda **_kwargs: calls.append("low_throttle"))
    session._prime = Mock(side_effect=lambda *_args: calls.append("primed"))
    session._wait_preflight_checks = Mock(
        side_effect=lambda *_args: calls.append("preflight")
    )
    session._command = Mock(side_effect=lambda *_args: calls.append("arm_command"))

    def confirm_arming(predicate, _deadline, _label) -> None:
        assert session._arming_stabilized
        session._status.arming_state = Status.ARMING_STATE_ARMED
        assert predicate(session._status)
        calls.append("armed")

    session._wait_state = Mock(side_effect=confirm_arming)
    session._anchor_origin_at_arming = Mock()
    session._manual_takeoff_until_liftoff = Mock()
    session.goto = Mock(return_value={})

    session.takeoff(1.0, mode="stabilized")

    assert calls == [
        "mode", "low_throttle", "primed", "preflight", "arm_command", "armed"
    ]
    session._set_manual.assert_called_once_with(throttle=-1.0)
    assert session._prime.call_args.args[:2] == (session._manual_stream, 12)
    assert session._arming_stabilized is False
    assert session.goto.call_args.kwargs["tolerance_m"] == 0.1


def test_stabilized_arming_input_survives_disarmed_status_only() -> None:
    class Status:
        ARMING_STATE_ARMED = 2
        NAVIGATION_STATE_STAB = 15

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._mode = "stabilized"
    session._arming_stabilized = True
    session._types = {"status": Status}
    session._clock = SimpleNamespace(observe=Mock())
    session._neutral_manual = Mock()

    session._on_status(SimpleNamespace(
        nav_state=Status.NAVIGATION_STATE_STAB,
        arming_state=1,
        failsafe=False,
    ))
    session._neutral_manual.assert_not_called()

    session._on_status(SimpleNamespace(
        nav_state=Status.NAVIGATION_STATE_STAB,
        arming_state=1,
        failsafe=True,
    ))
    session._neutral_manual.assert_called_once()


def test_manual_message_allows_minimum_arming_throttle() -> None:
    class Manual:
        SOURCE_MAVLINK_0 = 2

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._types = {"manual": Manual}

    low = session._manual_message(roll=1.0, throttle=-1.0)
    high = session._manual_message(throttle=1.0)

    assert low.roll == 0.5
    assert low.throttle == -1.0
    assert high.throttle == 0.5


def test_manual_takeoff_default_deadline_scales_with_height() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._status = SimpleNamespace(arming_state=2, pre_flight_checks_pass=True)
    session._status_received_ns = 1
    session._types = {"status": SimpleNamespace(ARMING_STATE_ARMED=2)}
    session._fresh = Mock(return_value=True)
    session._mode = "position"
    session._deadline = Mock(return_value=100.0)
    session._remaining = Mock(return_value=90.0)
    session.set_mode = Mock()
    session._manual_takeoff_until_liftoff = Mock()
    session.goto = Mock(return_value={})

    session.takeoff(3.0, mode="position")

    session._deadline.assert_called_once_with(56.0)
    session.goto.assert_called_once()

    session._deadline.reset_mock()
    session.takeoff(3.0)
    session._deadline.assert_called_once_with(56.0)

    session._deadline.reset_mock()
    session.takeoff(3.0, mode="position", timeout_seconds=25.0)
    session._deadline.assert_called_once_with(25.0)


def test_landing_keeps_neutral_manual_input_through_disarm_when_ack_is_missing() -> None:
    class Status:
        ARMING_STATE_ARMED = 2
        ARMING_STATE_DISARMED = 1
        NAVIGATION_STATE_AUTO_LAND = 18

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._closed = False
    session._status = SimpleNamespace(arming_state=2, nav_state=2)
    session._land = SimpleNamespace(landed=False)
    session._status_received_ns = 1
    session._land_received_ns = 1
    session._types = {
        "status": Status,
        "command": SimpleNamespace(VEHICLE_CMD_NAV_LAND=21),
    }
    session._mode = "position"
    session._manual_stream = SimpleNamespace(cycles_sent=0)
    session._fresh = Mock(return_value=True)
    session._neutral_manual = Mock()
    session._prime = Mock()
    session._stop_offboard = Mock()
    def stop_manual() -> None:
        session._manual_stream = None

    session._stop_manual = Mock(side_effect=stop_manual)
    session._snapshot = Mock(return_value={"nav_state": 18})

    def missing_ack(*_args):
        session._neutral_manual.assert_called_once()
        session._prime.assert_called_once()
        assert session._manual_stream is not None
        session._status.nav_state = Status.NAVIGATION_STATE_AUTO_LAND
        raise TimeoutError("No landing command acknowledgement")

    def observe_transition(predicate, _deadline, _label):
        assert predicate(session._status)

    def finish_landing(_deadline):
        assert session._manual_stream is not None
        session._land.landed = True
        session._status.arming_state = Status.ARMING_STATE_DISARMED

    session._command = Mock(side_effect=missing_ack)
    session._wait_state = Mock(side_effect=observe_transition)
    session._spin = Mock(side_effect=finish_landing)

    result = session.land()

    assert result["landed"] and result["disarmed"]
    assert session._command.call_count == 1
    session._stop_manual.assert_called_once()


def test_landing_requests_auto_land_mode_after_missing_ack_and_state() -> None:
    class Status:
        ARMING_STATE_ARMED = 2
        ARMING_STATE_DISARMED = 1
        NAVIGATION_STATE_AUTO_LAND = 18

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._closed = False
    session._status = SimpleNamespace(arming_state=2, nav_state=2)
    session._land = SimpleNamespace(landed=False)
    session._status_received_ns = 1
    session._land_received_ns = 1
    session._types = {
        "status": Status,
        "command": SimpleNamespace(VEHICLE_CMD_NAV_LAND=21, VEHICLE_CMD_DO_SET_MODE=176),
    }
    session._mode = "position"
    session._manual_stream = None
    session._fresh = Mock(return_value=True)
    session._neutral_manual = Mock()
    session._stop_offboard = Mock()
    session._stop_manual = Mock()
    session._snapshot = Mock(return_value={})

    def command(value, _parameters, _deadline):
        if value == 21:
            raise TimeoutError("No NAV_LAND acknowledgement")
        session._status.nav_state = Status.NAVIGATION_STATE_AUTO_LAND

    def wait_state(predicate, _deadline, _label):
        if not predicate(session._status):
            raise TimeoutError("Auto Land not observed")

    def finish_landing(_deadline):
        session._land.landed = True
        session._status.arming_state = Status.ARMING_STATE_DISARMED

    session._command = Mock(side_effect=command)
    session._wait_state = Mock(side_effect=wait_state)
    session._spin = Mock(side_effect=finish_landing)

    result = session.land()

    assert result["landed"] and result["disarmed"]
    assert [call.args[0] for call in session._command.call_args_list] == [21, 176]
    assert session._command.call_args_list[1].args[1] == (1.0, 4.0, 6.0)


def test_landing_rejects_missing_ack_without_observed_transition() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._closed = False
    session._status = SimpleNamespace(arming_state=2, nav_state=2)
    session._status_received_ns = 1
    session._land = None
    session._types = {
        "status": SimpleNamespace(ARMING_STATE_DISARMED=1, NAVIGATION_STATE_AUTO_LAND=18),
        "command": SimpleNamespace(VEHICLE_CMD_NAV_LAND=21, VEHICLE_CMD_DO_SET_MODE=176),
    }
    session._mode = "position"
    session._manual_stream = None
    session._fresh = Mock(return_value=True)
    session._neutral_manual = Mock()
    session._command = Mock(side_effect=TimeoutError("No acknowledgement"))
    session._wait_state = Mock(side_effect=TimeoutError("Auto Land not observed"))

    with pytest.raises(TimeoutError, match="Auto Land not observed"):
        session.land()

    assert session._command.call_count == 2


def test_manual_takeoff_waits_for_fresh_preflight_after_mode_selection() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._status = SimpleNamespace(
        pre_flight_checks_pass=False,
        failsafe=False,
        failsafe_and_user_took_over=False,
    )
    session._status_received_ns = 1
    session._fresh = Mock(return_value=True)
    session._neutral_manual = Mock()
    session._state = Mock(return_value="mode=position")
    session._spin = Mock(
        side_effect=lambda _deadline: setattr(
            session._status, "pre_flight_checks_pass", True
        )
    )

    session._wait_preflight_checks(flight.time.monotonic() + 1)

    session._spin.assert_called_once()
    session._neutral_manual.assert_not_called()


def test_manual_takeoff_preflight_wait_reports_stale_status() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._status = SimpleNamespace(
        pre_flight_checks_pass=False,
        failsafe=False,
        failsafe_and_user_took_over=False,
    )
    session._status_received_ns = 1
    session._fresh = Mock(return_value=False)
    session._neutral_manual = Mock()
    session._state = Mock(return_value="mode=position")

    with pytest.raises(RuntimeError, match="status stopped updating"):
        session._wait_preflight_checks(flight.time.monotonic() + 1)

    session._fresh.assert_called_once_with(
        session._status_received_ns, session._status_max_age_seconds
    )
    session._neutral_manual.assert_called_once()


def test_manual_takeoff_preflight_wait_stops_on_failsafe() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._status = SimpleNamespace(
        pre_flight_checks_pass=False,
        failsafe=True,
        failsafe_and_user_took_over=False,
    )
    session._status_received_ns = 1
    session._fresh = Mock(return_value=True)
    session._neutral_manual = Mock()
    session._state = Mock(return_value="mode=position, failsafe=True")
    session._spin = Mock()

    with pytest.raises(RuntimeError, match="entered failsafe"):
        session._wait_preflight_checks(flight.time.monotonic() + 1)

    session._spin.assert_not_called()
    session._neutral_manual.assert_called_once()


@pytest.mark.parametrize(
    ("mode", "input_limit"),
    [("position", 0.5), ("stabilized", 0.5)],
)
def test_manual_takeoff_ramps_bounded_input_until_liftoff_is_measured(
    mode: str, input_limit: float
) -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._mode = mode
    session._manual_takeoff_ramp_seconds = 1e-6
    session._position = SimpleNamespace(z=0.0)
    session._position_received_ns = 10
    session._require_active = Mock()
    session._set_manual = Mock()
    session._neutral_manual = Mock()
    altitude_updates = iter((0.0, -0.03, -0.1, -0.16, -0.35, -0.51, -0.71))

    def next_position(_previous_ns: int, _deadline: float) -> SimpleNamespace:
        session._position_received_ns += 1
        session._position.z = next(altitude_updates)
        return session._position

    session._next_position = next_position

    climbed_m = session._manual_takeoff_until_liftoff(flight.time.monotonic() + 2)

    assert climbed_m == pytest.approx(0.71)
    throttle = [call.kwargs["throttle"] for call in session._set_manual.call_args_list]
    assert throttle == sorted(throttle)
    assert all(0 <= value <= input_limit for value in throttle)
    assert max(throttle) == pytest.approx(input_limit)
    session._neutral_manual.assert_not_called()


@pytest.mark.parametrize(
    "error",
    [
        TimeoutError("PX4 position wait timed out; mode=position"),
        RuntimeError("PX4 local position stopped updating; mode=position"),
        RuntimeError("PX4 left the commanded armed mode; armed=1, failsafe=False"),
        RuntimeError("PX4 left the commanded armed mode; armed=2, failsafe=True"),
    ],
    ids=("timeout", "stale_position", "disarmed", "failsafe"),
)
def test_manual_takeoff_stops_and_neutralizes_on_px4_failure(error: Exception) -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._mode = "position"
    session._position = SimpleNamespace(z=0.0)
    session._position_received_ns = 10
    session._require_active = Mock()
    session._next_position = Mock(side_effect=error)
    session._neutral_manual = Mock()
    session._set_manual = Mock()

    with pytest.raises(type(error), match=str(error)):
        session._manual_takeoff_until_liftoff(flight.time.monotonic() + 1)

    session._neutral_manual.assert_called_once()
    session._set_manual.assert_not_called()


def test_px4_takeover_keeps_manual_stream_alive_and_neutral() -> None:
    class Status:
        ARMING_STATE_ARMED = 2
        NAVIGATION_STATE_POSCTL = 2

    class Stream:
        def __init__(self) -> None:
            self.updates = []
            self.closed = False

        def update(self, index, message) -> None:
            self.updates.append((index, message))

        def close(self) -> None:
            self.closed = True

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._mode = "position"
    session._arming_stabilized = False
    session._types = {"status": Status}
    session._clock = SimpleNamespace(observe=Mock())
    session._manual_stream = Stream()
    session._manual_message = Mock(return_value="neutral")
    session._status = None

    session._on_status(SimpleNamespace(
        nav_state=9,
        arming_state=Status.ARMING_STATE_ARMED,
        failsafe=False,
        failsafe_and_user_took_over=False,
    ))

    assert session._manual_stream.updates == [(0, "neutral")]
    assert session._manual_stream.closed is False


def test_recovered_manual_mode_accepts_user_takeover_flag() -> None:
    class Status:
        ARMING_STATE_ARMED = 2
        NAVIGATION_STATE_POSCTL = 2

    session = flight.FlightSession.__new__(flight.FlightSession)
    session._mode = "position"
    session._types = {"status": Status}
    session._clock = SimpleNamespace(observe=Mock())
    session._neutral_manual = Mock()
    session._require_ready = Mock()
    session._fresh = Mock(return_value=True)
    session._valid_position = Mock(return_value=True)
    status = SimpleNamespace(
        nav_state=Status.NAVIGATION_STATE_POSCTL,
        arming_state=Status.ARMING_STATE_ARMED,
        failsafe=False,
        failsafe_and_user_took_over=True,
    )

    session._on_status(status)
    session._require_active()

    session._neutral_manual.assert_not_called()


def test_path_requires_endpoint_to_remain_settled(monkeypatch) -> None:
    now = 0.0
    monkeypatch.setattr(flight, "time", SimpleNamespace(monotonic=lambda: now))
    session = flight.FlightSession.__new__(flight.FlightSession)
    sample = SimpleNamespace(vx=0.0, vy=0.0, vz=0.0, heading=0.0)
    session._position_received_ns = 0
    session._mode = "offboard"
    session._require_active = Mock()
    session._position_tuple = Mock(return_value=(1.0, 0.0, 0.0))
    session._control = Mock()
    session._snapshot = Mock(return_value={})
    session._neutral_manual = Mock()

    def next_position(_previous_ns, _deadline):
        nonlocal now
        now += 0.1
        session._position_received_ns += 1
        return sample

    session._next_position = next_position
    result = session._navigate(
        [(0, 0, 0), (1, 0, 0)],
        [0, 0],
        speed_mps=1.0,
        tolerance_m=0.25,
        deadline=3.0,
    )
    assert result["endpoint_error_m"] == 0
    assert result["duration_seconds"] >= 1.5


@pytest.mark.parametrize(
    ("mode", "expected_z"),
    [("stabilized", -1.4), ("altitude", -0.77)],
)
def test_stabilized_climb_leads_incoming_vertical_motion(
    monkeypatch, mode: str, expected_z: float
) -> None:
    now = 0.0
    monkeypatch.setattr(flight, "time", SimpleNamespace(monotonic=lambda: now))
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._position_received_ns = 0
    session._mode = mode
    session._require_active = Mock()
    session._position_tuple = Mock(return_value=(0.0, 0.0, -0.7))
    session._neutral_manual = Mock()
    targets = []

    def next_position(_previous_ns, _deadline):
        nonlocal now
        now += 0.1
        session._position_received_ns += 1
        return SimpleNamespace(vx=0.0, vy=0.0, vz=-1.5, heading=0.0)

    def control(target, _yaw, _speed):
        targets.append(target)
        raise StopIteration

    session._next_position = next_position
    session._control = control
    with pytest.raises(StopIteration):
        session._navigate(
            [(0.0, 0.0, -0.7), (0.0, 0.0, -2.0)],
            [0.0, 0.0], speed_mps=0.7, tolerance_m=0.25, deadline=2.0,
        )
    assert targets[0][2] == pytest.approx(expected_z)


def test_position_path_corrects_endpoint_after_route_progress_finishes(monkeypatch) -> None:
    now = 0.0
    monkeypatch.setattr(flight, "time", SimpleNamespace(monotonic=lambda: now))
    session = flight.FlightSession.__new__(flight.FlightSession)
    current = [1.0, 0.4, 0.0]
    sample = SimpleNamespace(vx=0.0, vy=0.0, vz=0.0, heading=0.0)
    session._position_received_ns = 0
    session._mode = "position"
    session._require_active = Mock()
    session._position_tuple = lambda: tuple(current)
    session._snapshot = Mock(return_value={})
    session._neutral_manual = Mock()

    def next_position(_previous_ns, _deadline):
        nonlocal now
        now += 0.1
        session._position_received_ns += 1
        return sample

    def control(target, _yaw, speed):
        if target != (1.0, 0.0, 0.0) or speed <= 0:
            return
        current[1] -= min(current[1], speed * 0.1)

    session._next_position = next_position
    session._control = control
    result = session._navigate(
        [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)],
        [0.0, 0.0],
        speed_mps=1.0,
        tolerance_m=0.25,
        deadline=5.0,
    )
    assert result["endpoint_error_m"] <= 0.25


def test_path_rejects_duplicate_consecutive_points() -> None:
    with pytest.raises(ValueError, match="different positions"):
        flight._route_lengths([(0, 0, 0), (0, 0, 0)])


def test_path_timeout_reports_target_and_progress() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._position_received_ns = 1
    session._require_active = Mock()
    session._next_position = Mock(side_effect=TimeoutError("position wait ended"))
    session._state = Mock(
        side_effect=lambda target, progress: (
            f"target_ned={target}, progress_m={progress}"
        )
    )
    session._neutral_manual = Mock()
    with pytest.raises(
        TimeoutError, match=r"target_ned=\(1, 0, 0\), progress_m=0.0.*length_m=1.0"
    ):
        session._navigate(
            [(0, 0, 0), (1, 0, 0)],
            [0, 0],
            speed_mps=1,
            tolerance_m=0.25,
            deadline=flight.time.monotonic() + 1,
        )


def test_path_stall_fails_before_full_deadline(monkeypatch) -> None:
    now = 0.0
    monkeypatch.setattr(flight, "time", SimpleNamespace(monotonic=lambda: now))
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._position_received_ns = 0
    session._mode = "position"
    session._require_active = Mock()
    session._position_tuple = Mock(return_value=(0.0, 0.0, 0.0))
    session._control = Mock()
    session._state = Mock(return_value="PX4 state")
    session._neutral_manual = Mock()

    def next_position(_previous_ns, _deadline):
        nonlocal now
        now += 1.0
        session._position_received_ns += 1
        return SimpleNamespace(vx=0.0, vy=0.0, vz=0.0, heading=0.0)

    session._next_position = next_position
    with pytest.raises(TimeoutError, match="Flight path stalled.*endpoint_error_m=1.00"):
        session._navigate(
            [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)],
            [0.0, 0.0], speed_mps=0.7, tolerance_m=0.25, deadline=30.0,
        )
    assert now < 30.0
    session._neutral_manual.assert_called_once()


def _handover_session(nav_state: int = 2) -> flight.FlightSession:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._offboard_stream = None
    session._types = {
        "status": SimpleNamespace(NAVIGATION_STATE_OFFBOARD=14, NAVIGATION_STATE_POSCTL=2),
        "command": SimpleNamespace(VEHICLE_CMD_DO_SET_MODE=176),
    }
    session._status = SimpleNamespace(nav_state=nav_state)
    session._position = SimpleNamespace(x=0.0, y=0.0, z=-3.0)
    session._position_received_ns = 0
    session._mode = "position"
    session._require_active = Mock()
    session._deadline = Mock(return_value=100.0)
    session._remaining = Mock(return_value=50.0)
    session._ensure_manual_stream = Mock()
    session._neutral_manual = Mock()
    session._command = Mock()
    session._wait_state = Mock(side_effect=lambda *_args: setattr(session._status, "nav_state", 14))

    def next_position(*_args):
        session._position_received_ns += 1
        return session._position

    session._next_position = Mock(side_effect=next_position)
    session.set_mode = Mock(return_value={})
    session._snapshot = Mock(return_value={"nav_state": 2})
    session._wait_application_offboard = Mock()
    return session


def test_offboard_handover_leaves_setpoints_to_the_application_and_returns_to_position() -> None:
    session = _handover_session()
    seen = []

    result = session.offboard_handover(
        lambda _position, _status: len(seen) >= 3,
        timeout_seconds=30.0,
        on_sample=lambda position, status: seen.append((position, status.nav_state)),
    )

    session._command.assert_called_once_with(176, (1.0, 6.0), 100.0)
    assert [state for _, state in seen] == [14, 14, 14]
    assert session._offboard_stream is None
    session.set_mode.assert_called_once_with("position", timeout_seconds=50.0)
    assert result["samples"] == 3
    assert result["priming_to_offboard_seconds"] is None
    assert result["return_seconds"] >= 0.0


def test_offboard_handover_refuses_when_the_test_already_streams_offboard() -> None:
    session = _handover_session()
    session._offboard_stream = Mock()
    with pytest.raises(RuntimeError, match="already publishes Offboard setpoints"):
        session.offboard_handover(lambda *_: True, timeout_seconds=10.0)


def test_offboard_handover_explains_a_refused_switch() -> None:
    session = _handover_session()
    session._command = Mock(side_effect=RuntimeError("PX4 rejected command 176 with result 4"))
    with pytest.raises(RuntimeError, match="application must stream OffboardControlMode"):
        session.offboard_handover(lambda *_: True, timeout_seconds=10.0)


def test_test_owned_moves_are_refused_while_the_application_owns_offboard() -> None:
    session = _handover_session()
    session._mode = "offboard"
    session._position = SimpleNamespace(x=0.0, y=0.0, z=0.0, vx=0.0, vy=0.0, vz=0.0, heading=0.0)
    with pytest.raises(RuntimeError, match="application owns Offboard setpoints"):
        session._control((1.0, 0.0, 0.0), 0.0, 0.5)


def _approach_session(mode: str, height_m: float) -> flight.FlightSession:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._mode = mode
    session._offboard_stream = None
    session._origin = (1.0, 2.0, -0.1)
    session._position = SimpleNamespace(x=1.4, y=1.7, z=-0.1 - height_m)
    session._valid_position = Mock(return_value=True)
    session._remaining = Mock(return_value=40.0)
    session.goto = Mock(return_value={})
    return session


def test_landing_descends_under_position_control_before_auto_land() -> None:
    session = _approach_session("position", 3.0)
    session._approach_landing(100.0)
    pose = session.goto.call_args.args[0]
    assert (pose.north_m, pose.east_m, pose.up_m) == pytest.approx((0.4, -0.3, 1.0))
    assert session.goto.call_args.kwargs == {"speed_mps": 0.7, "tolerance_m": 0.35, "timeout_seconds": 40.0}


@pytest.mark.parametrize(("mode", "height_m"), [("position", 1.2), ("offboard", 3.0), (None, 3.0)])
def test_landing_skips_the_approach_when_low_or_not_test_controlled(mode, height_m) -> None:
    session = _approach_session(mode, height_m)
    session._approach_landing(100.0)
    session.goto.assert_not_called()


def _stream_session(publish_at: list[float]) -> tuple[flight.FlightSession, list[float]]:
    clock = [0.0]
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._types = {"offboard": object}
    session._subscriptions = []
    session._rclpy = SimpleNamespace(qos=SimpleNamespace(qos_profile_sensor_data=None))
    session._mode = "position"
    session._neutral_manual = Mock()
    session._state = Mock(return_value="state")
    callbacks = []
    session.node = SimpleNamespace(
        create_subscription=lambda _type, _topic, callback, _qos: callbacks.append(callback) or object(),
        count_publishers=lambda _topic: 0,
    )

    def spin(_deadline):
        clock[0] += 0.05
        if any(abs(clock[0] - at) < 0.026 for at in publish_at):
            callbacks[0](object())

    session._spin = spin
    return session, clock


def test_offboard_handover_waits_for_a_primed_application_stream(monkeypatch) -> None:
    session, clock = _stream_session([round(0.5 + 0.1 * i, 2) for i in range(30)])
    monkeypatch.setattr(flight.time, "monotonic", lambda: clock[0])
    session._wait_application_offboard(10.0)
    assert 1.5 <= clock[0] < 1.7


def test_offboard_handover_reports_an_application_that_never_streams(monkeypatch) -> None:
    session, clock = _stream_session([])
    monkeypatch.setattr(flight.time, "monotonic", lambda: clock[0])
    with pytest.raises(TimeoutError, match="Within 2 s, the application never published OffboardControlMode.*0 publisher"):
        session._wait_application_offboard(2.0)
    session._neutral_manual.assert_called_once()


def _command_session(acks_on_publish: list[SimpleNamespace]) -> tuple[flight.FlightSession, list]:
    session = flight.FlightSession.__new__(flight.FlightSession)
    published: list = []
    session._types = {
        "command": SimpleNamespace,
        "ack": SimpleNamespace(VEHICLE_CMD_RESULT_ACCEPTED=0, VEHICLE_CMD_RESULT_IN_PROGRESS=5),
    }
    session._clock = SimpleNamespace(now_us=lambda: 123)
    session._support = SimpleNamespace(vehicle_command=test_support.vehicle_command)
    session._command_acks = []
    session._state = Mock(return_value="state")
    session._remaining = Mock(return_value=30.0)

    class Publisher:
        def get_subscription_count(self) -> int:
            return 1

        def publish(self, message) -> None:
            published.append(message)
            session._command_acks.extend(acks_on_publish)

    session._command_publisher = Publisher()
    session._spin = Mock()
    return session, published


def test_commands_use_the_discovered_channel_and_match_their_ack() -> None:
    session, published = _command_session([
        SimpleNamespace(command=400, result=0), SimpleNamespace(command=21, result=0),
    ])
    session._command(21, (), 100.0)
    assert [message.command for message in published] == [21]
    assert published[0].timestamp == 123 and published[0].from_external is True
    session._spin.assert_not_called()


def test_command_reports_rejection_and_missing_ack(monkeypatch) -> None:
    session, _ = _command_session([SimpleNamespace(command=21, result=4)])
    with pytest.raises(RuntimeError, match="rejected command 21 with result 4"):
        session._command(21, (), 100.0)

    session, _ = _command_session([])
    clock = [0.0]
    monkeypatch.setattr(flight.time, "monotonic", lambda: clock[0])
    session._spin = Mock(side_effect=lambda _deadline: clock.__setitem__(0, clock[0] + 1.0))
    with pytest.raises(TimeoutError, match="did not acknowledge command 21 within 5.0 seconds"):
        session._command(21, (), 100.0)
    assert session._spin.call_count == 5


def test_command_channel_is_created_once_and_waits_for_px4(monkeypatch) -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._command_publisher = None
    session._subscriptions = []
    session._types = {"command": object, "ack": object}
    session._remaining = Mock(return_value=10.0)
    session._state = Mock(return_value="state")
    matched = iter([0, 0, 1, 1])
    publisher = SimpleNamespace(get_subscription_count=lambda: next(matched))
    session.node = SimpleNamespace(
        create_subscription=Mock(return_value="ack subscription"),
        create_publisher=Mock(return_value=publisher),
    )
    session._support = SimpleNamespace(
        resolve_px4_topic=Mock(return_value="/fmu/out/vehicle_command_ack"),
        px4_subscription_qos=Mock(return_value="qos"),
    )
    session._spin = Mock()
    monkeypatch.setattr(flight.time, "monotonic", lambda: 0.0)

    session._ensure_command_channel(5.0)
    session._ensure_command_channel(5.0)

    session.node.create_publisher.assert_called_once_with(object, "/fmu/in/vehicle_command", 10)
    assert session._subscriptions == ["ack subscription"]
    assert session._spin.call_count == 2


def test_mode_loss_names_an_application_that_requests_offboard() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._mode = "position"
    session._types = {"status": SimpleNamespace(ARMING_STATE_ARMED=2, NAVIGATION_STATE_OFFBOARD=14)}
    cause = session._mode_loss_cause(SimpleNamespace(arming_state=2, nav_state=14, failsafe=False))
    assert "switched to Offboard while the pilot held position mode" in cause
    assert "must never command PX4 modes" in cause
    assert "failsafe" in session._mode_loss_cause(SimpleNamespace(arming_state=2, nav_state=4, failsafe=True))
    assert "disarmed" in session._mode_loss_cause(SimpleNamespace(arming_state=1, nav_state=2, failsafe=False))
    assert "nav_state 18" in session._mode_loss_cause(SimpleNamespace(arming_state=2, nav_state=18, failsafe=False))


def test_offboard_handover_bounds_the_wait_for_the_application_stream(monkeypatch) -> None:
    session = _handover_session()
    monkeypatch.setattr(flight.time, "monotonic", lambda: 10.0)
    session.offboard_handover(lambda *_: True, timeout_seconds=90.0, stream_timeout_seconds=15.0)
    session._wait_application_offboard.assert_called_once_with(25.0)
    with pytest.raises(ValueError, match="stream_timeout_seconds"):
        session.offboard_handover(lambda *_: True, timeout_seconds=90.0, stream_timeout_seconds=0.0)


def _hold_session(timestamps_us):
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._origin = (0.0, 0.0, 0.0)
    session._closed = False
    session._mode = "position"
    session._position = SimpleNamespace(x=0.0, y=0.0, z=-3.0, heading=0.0, timestamp=timestamps_us[0])
    session._position_received_ns = 0
    session._require_active = Mock()
    session._control = Mock()
    session._neutral_manual = Mock()
    session._snapshot = Mock(return_value={})
    session._deadline = Mock(return_value=float("inf"))
    stamps = iter(timestamps_us[1:])

    def next_position(*_args):
        session._position_received_ns += 1
        session._position.timestamp = next(stamps)
        return session._position

    session._next_position = Mock(side_effect=next_position)
    return session


def test_hover_counts_px4_time_not_wall_time() -> None:
    # Telemetry 0.5 s apart in PX4 time: a 3 s hover needs six new samples,
    # however quickly they arrive in wall time.
    session = _hold_session([10_000_000 + 500_000 * n for n in range(20)])

    result = session.hover(3.0)

    assert session._next_position.call_count == 6
    assert result["duration_seconds"] == pytest.approx(3.0)
    assert "wall_seconds" in result


def test_stop_offboard_stream_releases_the_mode_to_px4() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._require_active = Mock()
    session._snapshot = Mock(return_value={"nav_state": 14})
    session._state = Mock(return_value="state")
    session._clock = SimpleNamespace(now_us=lambda: 42)
    session._mode = "position"
    session._offboard_stream = None
    with pytest.raises(RuntimeError, match="set_mode\\('offboard'\\)"):
        session.stop_offboard_stream()

    session._mode = "offboard"
    session._offboard_stream = Mock()
    session._stop_offboard = Mock()
    result = session.stop_offboard_stream()

    session._stop_offboard.assert_called_once_with()
    assert session._mode is None
    assert result["stopped_px4_us"] == 42


def test_landing_approach_leaves_a_px4_failsafe_alone() -> None:
    session = flight.FlightSession.__new__(flight.FlightSession)
    session._mode = "position"
    session._offboard_stream = None
    session._origin = (0.0, 0.0, 0.0)
    session._position = SimpleNamespace(x=0.0, y=0.0, z=-3.0)
    session._valid_position = Mock(return_value=True)
    session._status = SimpleNamespace(failsafe=True)
    session._status_received_ns = 1
    session._fresh = Mock(return_value=True)
    session._landing_approach_m = 1.0
    session.goto = Mock()

    session._approach_landing(100.0)
    session.goto.assert_not_called()

    session._status.failsafe = False
    session._approach_landing(100.0)
    session.goto.assert_called_once()
