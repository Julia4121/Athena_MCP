"""Exercise the PX4 safety gates with the installed ROS message types."""

import itertools
import json
import math
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from atlas_bringup import flight as atlas_flight
from atlas_bringup import scenario_child
from atlas_bringup import scenario_runner as runner
from atlas_bringup.config import FENCE_CONFIG_NAME
from atlas_bringup.dashboard import DashboardProgressReporter, DashboardState
from atlas_bringup.dashboard_bridge import DashboardBridgeNode
from atlas_bringup.fence import FenceArea
from atlas_bringup.flight import (
    FlightSession,
    _launch_altitude_above_home,
)
from atlas_bringup.preflight import PreflightMonitor
from atlas_bringup.scenario_plan import (
    SCENARIO_PASS_NAME,
    scenario_pass,
    verify_scenario_pass,
)
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    BatteryStatus,
    FailsafeFlags,
    ManualControlSetpoint,
    VehicleCommand,
    VehicleControlMode,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)

from .test_fence import fence_config


def test_bag_records_configured_vicon_pose_once():
    custom_pose = "/vicon/Quad_2/Quad_2"
    manifest = {"recording_topics": [
        {"topic": runner.DASHBOARD_POSE_TOPIC_DEFAULT},
        {"topic": custom_pose},
        {"topic": "/vicon/tas/velocity"},
    ]}
    topics = runner._recording_topics(manifest, custom_pose)
    assert topics[:2] == [custom_pose, "/vicon/tas/velocity"]
    assert topics.count(custom_pose) == 1
    assert runner.DASHBOARD_POSE_TOPIC_DEFAULT not in topics


def test_battery_reading_is_shown_but_px4_decides_the_minimum():
    monitor = PreflightMonitor()
    assert monitor.battery_percent(now=1.0) is None
    monitor.accept_battery(BatteryStatus(connected=True, remaining=0.14), now=1.0)
    assert monitor.battery_percent(now=2.0) == pytest.approx(14)
    # PX4's COM_ARM_BAT_MIN refuses the arm; Atlas has no threshold of its own.
    assert not any("battery" in reason for reason in monitor.evaluate(now=2.0).reasons)
    assert monitor.battery_percent(now=6.1) is None
    monitor.accept_battery(BatteryStatus(connected=False, remaining=0.8), now=6.2)
    assert monitor.battery_percent(now=6.2) is None


@pytest.mark.parametrize(("vx", "vz", "axis"), [(2.0, 0.0, "horizontal"), (0.0, -1.0, "up"), (0.0, 1.0, "down")])
def test_speed_guard_uses_measured_px4_velocity(vx, vz, axis):
    local = VehicleLocalPosition(xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True, vx=vx, vz=vz)
    monitor = PreflightMonitor(pose=object(), pose_advanced_at=9.9, local=local, local_at=9.9)
    assert runner._speed_guard_fault(monitor, 10)["axis"] == axis
    assert runner._speed_guard_fault(monitor, 10.5)["axis"] == "tracking"
    monitor.pose_advanced_at = 10.5
    assert runner._speed_guard_fault(monitor, 10.5)["axis"] == "velocity"


def test_nav_land_retries_until_auto_land_then_disarms_only_after_stable_touchdown():
    monitor = PreflightMonitor()
    node = SimpleNamespace(monitor=monitor, command=Mock())
    runner._continue_landing(node, 1.0)
    node.command.assert_called_once_with(VehicleCommand.VEHICLE_CMD_NAV_LAND)
    node.command.reset_mock()
    monitor.accept_status(VehicleStatus(nav_state=VehicleStatus.NAVIGATION_STATE_AUTO_LAND), now=1)
    monitor.accept_control(VehicleControlMode(flag_armed=True, flag_control_auto_enabled=True), now=1)
    for sample in range(1, 5):
        monitor.accept_landed(VehicleLandDetected(timestamp=sample, landed=True, at_rest=True), now=sample)
        runner._continue_landing(node, float(sample))
    node.command.assert_called_once_with(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)
    monitor.accept_landed(VehicleLandDetected(timestamp=4, landed=True, at_rest=True), now=4.1)
    assert not monitor.stable_touchdown(4.1, 3.0)


def _ground_position_node(monkeypatch, nav_state, joystick=True):
    """A landed, disarmed, healthy PX4 in nav_state, seen by the physical runner at t=0."""

    clock = SimpleNamespace(now=0.0)
    monkeypatch.setattr(runner, "time", SimpleNamespace(monotonic=lambda: clock.now))
    probes, notices = [], []
    monkeypatch.setattr(runner, "_px4_probe", lambda kind, *_args: probes.append(kind) or {})
    monkeypatch.setattr(runner, "_notify", lambda _node, message: notices.append(message))
    monitor = PreflightMonitor()

    def refresh(state=nav_state):
        now = clock.now
        monitor.accept_status(VehicleStatus(nav_state=state, arming_state=VehicleStatus.ARMING_STATE_DISARMED), now=now)
        monitor.accept_control(VehicleControlMode(flag_control_position_enabled=state == 2), now=now)
        monitor.accept_landed(VehicleLandDetected(landed=True), now=now)
        monitor.accept_failsafe(FailsafeFlags(), now=now)
        monitor.accept_local(VehicleLocalPosition(xy_valid=True, z_valid=True), now=now)
        monitor.accept_manual(
            ManualControlSetpoint(valid=True, data_source=ManualControlSetpoint.SOURCE_MAVLINK_0), now=now
        )

    refresh()
    child = SimpleNamespace(node_name="atlas_scenario_child")
    node = SimpleNamespace(
        monitor=monitor, command=Mock(), fence_profile="original", position_retry_at=0.0,
        position_request_at=None, position_failure_reported=False,
        get_publishers_info_by_topic=lambda _topic: [child] if joystick else [],
    )
    return node, clock, refresh, probes, notices


@pytest.mark.parametrize("nav_state", [
    VehicleStatus.NAVIGATION_STATE_AUTO_LOITER,
    VehicleStatus.NAVIGATION_STATE_AUTO_LAND,
    VehicleStatus.NAVIGATION_STATE_OFFBOARD,
    VehicleStatus.NAVIGATION_STATE_ALTCTL,
])
def test_runner_selects_position_on_the_ground_from_any_other_mode(monkeypatch, nav_state):
    node, _clock, _refresh, probes, _notices = _ground_position_node(monkeypatch, nav_state)
    runner._maybe_request_position(node)
    assert probes == []  # PX4 decides; the health probe runs just before arming.
    node.command.assert_called_once_with(
        VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
        runner.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        runner.PX4_CUSTOM_MAIN_MODE_POSCTL,
    )


def test_runner_leaves_position_alone_and_waits_for_its_joystick(monkeypatch):
    for nav_state, joystick in (
        (VehicleStatus.NAVIGATION_STATE_POSCTL, True),
        (VehicleStatus.NAVIGATION_STATE_AUTO_LOITER, False),
    ):
        node, _clock, _refresh, probes, _notices = _ground_position_node(monkeypatch, nav_state, joystick)
        runner._maybe_request_position(node)
        assert probes == []
        node.command.assert_not_called()


def test_runner_never_selects_position_while_armed_or_airborne(monkeypatch):
    node, _clock, _refresh, _probes, _notices = _ground_position_node(
        monkeypatch, VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
    )
    node.monitor.accept_landed(VehicleLandDetected(landed=False), now=0.0)
    runner._maybe_request_position(node)
    node.monitor.accept_landed(VehicleLandDetected(landed=True), now=0.0)
    node.monitor.accept_control(VehicleControlMode(flag_armed=True), now=0.0)
    runner._maybe_request_position(node)
    node.command.assert_not_called()


def test_runner_retries_an_unconfirmed_position_request_and_reports_it_once(monkeypatch):
    node, clock, refresh, probes, notices = _ground_position_node(
        monkeypatch, VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
    )
    for clock.now in (0.0, 1.0, 3.5, 9.0, 10.5, 14.0, 21.0):
        refresh()
        runner._maybe_request_position(node)
    assert node.command.call_count == 3  # t=0, 10.5 and 21
    assert probes == []
    assert [notice for notice in notices if "did not confirm" in notice] == [
        "PX4 did not confirm Atlas's Position request. Check PX4 Messages in QGroundControl.",
    ]
    assert sum("Requested Position" in notice for notice in notices) == 1

    clock.now = 25.0
    refresh(VehicleStatus.NAVIGATION_STATE_POSCTL)
    runner._maybe_request_position(node)
    assert not node.position_failure_reported
    assert node.command.call_count == 3


def test_portable_pass_binds_commands_and_completion():
    scenario = {"scenario_id": "takeoff_land", "scenario_deadline_seconds": 70, "steps": [
        {"step_id": "up", "time_budget_seconds": 30, "maneuver": {"kind": "takeoff", "mode": "position", "altitude_up_m": 0.7}},
        {"step_id": "down", "time_budget_seconds": 30, "maneuver": {"kind": "land"}},
    ]}
    evidence = scenario_pass(scenario, None, "original")
    assert evidence["completed_steps"] == ["down", "up"]
    verify_scenario_pass(scenario, None, evidence)
    scenario["steps"][0]["maneuver"]["altitude_up_m"] = 0.8
    with pytest.raises(ValueError, match="No complete simulation pass"):
        verify_scenario_pass(scenario, None, evidence)


def test_python_scenario_pass_binds_module_source():
    scenario = {"scenario_id": "custom", "scenario_deadline_seconds": 70, "steps": [
        {"step_id": "fly", "time_budget_seconds": 30},
    ]}
    source = "def run(context, scenario):\n    context.run_step('fly', lambda: None)\n"
    evidence = scenario_pass(scenario, source, "alternative")
    verify_scenario_pass(scenario, source + "\n", evidence)
    with pytest.raises(ValueError, match="No complete simulation pass"):
        verify_scenario_pass(scenario, source.replace("None", "1"), evidence)
    with pytest.raises(ValueError, match="No complete simulation pass"):
        verify_scenario_pass(scenario, None, evidence)


def test_dashboard_exposes_independent_readouts():
    state = DashboardState({"frame_id": "map"})
    state.update_battery(0.6, True)
    state.update_speed(0.3, 0.4, 0, True)
    state.update_rc_signal(False)
    snapshot = state.snapshot()
    assert snapshot["battery"]["percent"] == 60
    assert snapshot["battery"]["arm_min_percent"] == 35
    assert snapshot["speed"]["mps"] == 0.5
    assert snapshot["rc_signal"]["lost"] is False


@pytest.mark.parametrize(("name", "title"), [
    ("Atlas-supervised Offboard figure eight", "Offboard figure eight"),
    ("Offboard figure eight", "Offboard figure eight"),
    ("", "figure-eight-aaa"),
])
def test_dashboard_uses_behavior_title_with_the_original_scenario_id(name, title):
    dashboard = DashboardState({"frame_id": "map"})
    scenario = {"scenario_id": "figure-eight-aaa", "name": name, "steps": []}
    reporter = DashboardProgressReporter([scenario], "run-1", dashboard.update_scenario_progress)

    assert reporter.request_scenario_confirmation("figure-eight-aaa")
    snapshot = dashboard.snapshot()
    assert snapshot["scenario"]["name"] == title
    assert snapshot["scenario"]["scenario_id"] == scenario["scenario_id"]
    assert snapshot["events"][-1]["message"] == f"Review {title} on the Atlas dashboard before arming."
    assert scenario["name"] == name


def test_monitored_custom_child_initializes_flight_before_its_first_step(tmp_path, monkeypatch):
    scenario = {"scenario_id": "custom", "steps": [], "monitor_flight_health": True}
    manifest = tmp_path / "manifest.json"
    manifest.write_text(json.dumps({"scenarios": [scenario]}))
    (tmp_path / "preflight.json").write_text(json.dumps({
        "px4_local_ground_ned_m": {"x": 1, "y": 2, "z": 3},
        "vicon_ground_m": {"x": 0.1, "y": 0.0, "z": 0.5},
        "px4_health": {"home_alt_amsl_m": 400},
    }))
    fence = fence_config("original", [(-4, -4), (6, -4), (6, 4), (-4, 4)])
    (tmp_path / FENCE_CONFIG_NAME).write_text(json.dumps(fence))
    (tmp_path / "start.flag").touch()
    (tmp_path / "release.flag").touch()
    context = Mock(result_path=tmp_path / "child_result.json")

    def run(active_context, planned_scenario):
        assert active_context is context
        assert planned_scenario == scenario
        context.flight.start.assert_called_once_with(
            (1, 2, 3), 400, vicon_ground_up_m=0.5, stabilized_hover_thrust_mpc=None,
            fence=FenceArea.from_config(fence, (0.1, 0.0)), rtl_altitudes_m=None,
        )

    module = tmp_path / "custom.py"
    module.write_text("def run(context, scenario):\n    pass\n")
    monkeypatch.setattr(scenario_child, "ScenarioContext", lambda *_args, **_kwargs: context)
    monkeypatch.setattr(scenario_child.importlib, "import_module", Mock(
        return_value=SimpleNamespace(run=run, __file__=str(module)),
    ))
    monkeypatch.setattr(sys, "argv", [
        "scenario_child", "--scenario-id", "custom", "--manifest", str(manifest),
        "--artifact-dir", str(tmp_path), "--run-id", "test",
    ])
    # The child flies only a scenario whose simulated replay passed.
    assert scenario_child.main() == 1
    context.flight.start.assert_not_called()
    (tmp_path / SCENARIO_PASS_NAME).write_text(json.dumps(scenario_pass(scenario, module.read_text(), "original")))
    assert scenario_child.main() == 0


def _armed_on_the_pad(monkeypatch, *, altitude: float, local_up: float) -> FlightSession:
    """A session armed on a pad that Vicon puts 0.165 m above the 400 m Home."""

    session = FlightSession.__new__(FlightSession)
    session._verified_home_alt = 400.0
    session._vicon_ground_up_m = 0.165
    session._origin = (0.0, 0.0, -0.165)  # PX4's local ground point before arming.
    session.types = {"command": VehicleCommand}
    samples = {
        "control": SimpleNamespace(flag_armed=True),
        "landed": SimpleNamespace(landed=True),
        "global": SimpleNamespace(alt=altitude, alt_valid=True),
        "local": SimpleNamespace(z=-local_up),
    }
    session._sample = lambda key, *_args: samples.get(key)
    session._wait_manual_neutral = Mock()
    session._command = Mock(return_value=True)
    session._native_takeoff_started = Mock(return_value=True)
    clock = itertools.count(0.0, 0.1)
    session._require_active = Mock(side_effect=lambda **_: VehicleLocalPosition(
        z=-1.165, timestamp_sample=round(next(clock) * 1_000_000),
    ))
    monkeypatch.setattr(atlas_flight, "time", SimpleNamespace(monotonic=lambda: next(clock), sleep=lambda _: None))
    return session


# After arming on 9 Dec, PX4's height sagged 8-9 cm on the pad while Vicon
# stayed still. A 0.20 m sag would exceed the 0.15 m cross-check on its own.
@pytest.mark.parametrize("sag_m", [0.0, 0.089, 0.20])
def test_native_takeoff_cross_checks_vicon_against_the_pre_arm_altitude(monkeypatch, sag_m):
    session = _armed_on_the_pad(monkeypatch, altitude=400.165 - sag_m, local_up=0.165 - sag_m)

    assert session.takeoff(1)["measured_up_m"] == pytest.approx(1.0)
    command, parameters, _ = session._command.call_args.args
    assert command == VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF
    assert parameters[-1] == pytest.approx(401.165)
    assert session._launch_alt_above_home_m == pytest.approx(0.165)
    assert _launch_altitude_above_home(400.254, 400, 0.165) == pytest.approx(0.254)


def test_native_takeoff_refuses_a_pre_arm_altitude_that_disagrees_with_vicon(monkeypatch):
    # No sag: PX4 already put the pad 0.40 m above Home before arming.
    session = _armed_on_the_pad(monkeypatch, altitude=400.40, local_up=0.165)

    with pytest.raises(RuntimeError, match="disagrees with Vicon ground height"):
        session.takeoff(1)
    session._command.assert_not_called()


def test_native_takeoff_waits_until_the_climb_stops(monkeypatch):
    # The 9 Dec AAA climb: PX4 crept the last 10 cm at 0.02-0.04 m/s. The old
    # check returned 0.89 m up, and the Position switch held the drone there.
    session = FlightSession.__new__(FlightSession)
    session._verified_home_alt = 0.0
    session._vicon_ground_up_m = 0.168
    session._origin = (0.0, 0.0, -0.168)
    session.types = {"command": VehicleCommand}
    session._launch_alt_above_home_m = None
    samples = {
        "control": SimpleNamespace(flag_armed=True),
        "landed": SimpleNamespace(landed=True),
        "global": SimpleNamespace(alt=0.168, alt_valid=True),
        "local": SimpleNamespace(z=-0.168),
    }
    session._sample = lambda key, *_args: samples.get(key)
    session._wait_manual_neutral = Mock()
    session._command = Mock(return_value=True)
    session._native_takeoff_started = Mock(return_value=True)
    now = [0.0]

    def tick(_seconds):
        now[0] += 0.05

    def position(**_kwargs):
        # 0.03 m/s up to 0.95 m above the pad, then a hover at 0.96 m.
        up = min(0.80 + 0.03 * now[0], 0.95) if now[0] < 5.0 else 0.96
        return VehicleLocalPosition(
            z=-0.168 - up, vz=-0.03 if now[0] < 5.0 else 0.0,
            timestamp_sample=round(now[0] * 1_000_000),
        )

    session._require_active = position
    monkeypatch.setattr(atlas_flight, "time", SimpleNamespace(monotonic=lambda: now[0], sleep=tick))

    result = session.takeoff(1.0)
    assert result["measured_up_m"] == pytest.approx(0.96)
    assert now[0] >= 5.0 + FlightSession.TAKEOFF_SETTLED_SECONDS


def test_only_a_simulated_session_arms_and_only_on_fresh_landed_state(monkeypatch):
    session = FlightSession.__new__(FlightSession)
    session._simulation = False
    with pytest.raises(RuntimeError, match="safety pilot arms"):
        session.arm_in_position()

    session._simulation = True
    session.types = {"command": VehicleCommand}
    calls = []
    ground = SimpleNamespace(x=0.0, y=0.0, z=-0.06)
    home = SimpleNamespace(valid_alt=True, valid_hpos=True, alt=488.0)
    samples = {"status": SimpleNamespace(pre_flight_checks_pass=True, nav_state=2, arming_state=1), "home": home}
    session._sample = lambda key, *_args: samples.get(key)
    session.wait_manual_ready = lambda: calls.append("joystick")
    session._command = lambda command, parameters, _deadline: calls.append((command, tuple(parameters))) or True
    session._mode_confirmed = lambda mode: mode == "position"
    session._require_position = lambda: ground
    session._wait_armed = lambda _deadline: calls.append("armed")
    clock = iter(range(1000))
    monkeypatch.setattr(atlas_flight, "time", SimpleNamespace(monotonic=lambda: next(clock), sleep=lambda _: None))
    set_position = (VehicleCommand.VEHICLE_CMD_DO_SET_MODE, (1.0, 3.0))

    # Without a landed sample, PX4 is never asked to arm.
    with pytest.raises(TimeoutError, match="PX4 landed state"):
        session.arm_in_position(lambda: calls.append("publishers"))
    assert calls == ["joystick", set_position, "publishers"]

    calls.clear()
    samples["landed"] = SimpleNamespace(landed=True)
    assert session.arm_in_position(lambda: calls.append("publishers")) == (ground, home)
    assert calls == [
        "joystick", set_position, "publishers", (VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, (1.0,)), "armed",
    ]


def test_simulated_arming_gets_its_own_deadline_after_slow_prearm_waits(monkeypatch):
    session = FlightSession.__new__(FlightSession)
    session._simulation = True
    session.types = {"command": VehicleCommand}
    now = [0.0]
    deadlines = {}
    samples = {
        "status": SimpleNamespace(pre_flight_checks_pass=True, nav_state=2, arming_state=1),
        "landed": SimpleNamespace(landed=True),
        "home": SimpleNamespace(valid_alt=True, valid_hpos=True, alt=488.0),
    }

    def sample(key, *_args):
        now[0] += 6.0  # PX4 SITL is slow to report pre-arm health and landed state.
        return samples.get(key)

    session._sample = sample
    session.wait_manual_ready = lambda: None
    session._command = lambda command, _parameters, deadline: deadlines.setdefault(command, (deadline, now[0])) or True
    session._mode_confirmed = lambda _mode: True
    session._require_position = lambda: SimpleNamespace(x=0.0, y=0.0, z=-0.06)
    session._wait_armed = lambda deadline: deadlines.setdefault("armed", (deadline, now[0]))
    monkeypatch.setattr(atlas_flight, "time", SimpleNamespace(monotonic=lambda: now[0], sleep=lambda _: None))

    session.arm_in_position()
    arm = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
    arm_deadline, armed_at = deadlines[arm]
    # 18 s of pre-arm waits would leave nothing of a shared deadline.
    assert armed_at == 18.0
    assert arm_deadline == armed_at + FlightSession.ARM_TIMEOUT_SECONDS
    assert deadlines["armed"][0] == arm_deadline


def test_dashboard_reports_vicon_yaw_from_the_position_sample():
    state = DashboardState({"frame_id": "map"})
    bridge = SimpleNamespace(dashboard_state=state)
    message = PoseStamped()
    message.header.frame_id = "map"
    message.pose.position.x = 11.425
    orientation = message.pose.orientation

    for yaw_deg in (90.0, -135.0):
        half_angle = math.radians(yaw_deg) / 2
        orientation.z = 0.95 * math.sin(half_angle)
        orientation.w = 0.95 * math.cos(half_angle)
        DashboardBridgeNode._pose_callback(bridge, message)
        telemetry = state.snapshot()["telemetry"]
        assert telemetry["position"]["x"] == pytest.approx(11.425)
        assert telemetry["yaw_deg"] == pytest.approx(yaw_deg)

    orientation.z = orientation.w = 0.0
    DashboardBridgeNode._pose_callback(bridge, message)
    telemetry = state.snapshot()["telemetry"]
    assert telemetry["position"]["x"] == pytest.approx(11.425)
    assert telemetry["yaw_deg"] is None


def test_simulation_answers_operator_prompts_without_the_dashboard(tmp_path, monkeypatch):
    from atlas_bringup.scenario_context import ScenarioContext

    context = ScenarioContext.__new__(ScenarioContext)
    context.simulation = True
    context.run_id = "sim"
    context.events_path = tmp_path / "steps.jsonl"
    monkeypatch.setattr("atlas_bringup.scenario_context.urlopen", Mock(side_effect=AssertionError("dashboard")))
    assert context.ask_operator("Place the target", ("PLACED", "CANCEL")) == "PLACED"
    event = json.loads(context.events_path.read_text())
    assert event["kind"] == "operator_prompt" and "simulation answered PLACED" in event["message"]
