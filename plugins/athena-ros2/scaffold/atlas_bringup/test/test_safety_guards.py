"""Exercise the PX4 safety gates with the installed ROS message types."""

import json
import math
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import BatteryStatus, TrajectorySetpoint, VehicleCommand, VehicleControlMode, VehicleLandDetected, VehicleLocalPosition, VehicleStatus

from atlas_bringup import flight as atlas_flight, scenario_child, scenario_runner as runner
from atlas_bringup.dashboard import DashboardProgressReporter, DashboardState
from atlas_bringup.dashboard_bridge import DashboardBridgeNode
from atlas_bringup.flight import FeatureRegion, FlightSession, _FeatureGate, _launch_altitude_above_home, feature_setpoint_violation
from atlas_bringup.preflight import PreflightMonitor
from atlas_bringup.scenario_plan import portable_digest, verify_maneuver_pass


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


def test_battery_check_blocks_low_missing_and_stale_telemetry():
    monitor = PreflightMonitor()
    assert monitor.battery_percent(now=1.0) is None
    monitor.accept_battery(BatteryStatus(connected=True, remaining=0.14), now=1.0)
    assert monitor.battery_percent(now=2.0) == pytest.approx(14)
    assert any("below 15%" in reason for reason in monitor.evaluate(now=2.0).reasons)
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


def test_feature_gate_rejects_overspeed_and_detects_a_missing_trajectory_stream():
    region = FeatureRegion(radius_m=1.0, min_up_m=0.4, max_up_m=1.5)
    point = TrajectorySetpoint(position=[0.0, 0.0, -1.0], velocity=[1.1, 0.0, math.nan])
    assert "horizontally" in feature_setpoint_violation(point, origin=(0, 0, 0), region=region, max_up_m=1.8)
    now = time.monotonic()
    session = FlightSession.__new__(FlightSession)
    session._take_over_feature = Mock()
    gate = _FeatureGate(region, offboard_requested=True, last_mode_at=now, offboard_confirmed_at=now - 1.0)
    with pytest.raises(RuntimeError, match="stopped streaming TrajectorySetpoint"):
        session._check_feature_gate(gate)
    session._take_over_feature.assert_called_once()


def test_portable_pass_binds_commands_and_completion():
    scenario = {"scenario_id": "takeoff_land", "scenario_deadline_seconds": 70, "steps": [
        {"step_id": "up", "time_budget_seconds": 30, "maneuver": {"kind": "takeoff", "mode": "position", "altitude_up_m": 0.7}},
        {"step_id": "down", "time_budget_seconds": 30, "maneuver": {"kind": "land"}},
    ]}
    evidence = {"status": "passed", "scenario_id": "takeoff_land", "maneuver_digest": portable_digest(scenario),
                "completed_steps": ["down", "up"]}
    verify_maneuver_pass(scenario, evidence)
    scenario["steps"][0]["maneuver"]["altitude_up_m"] = 0.8
    with pytest.raises(ValueError, match="No complete simulation pass"):
        verify_maneuver_pass(scenario, evidence)


def test_dashboard_exposes_independent_readouts():
    state = DashboardState({"frame_id": "map"})
    state.update_battery(0.6, True)
    state.update_speed(0.3, 0.4, 0, True)
    state.update_rc_signal(False)
    snapshot = state.snapshot()
    assert snapshot["battery"]["percent"] == 60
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
        "vicon_ground_m": {"z": 0.5},
        "px4_health": {"home_alt_amsl_m": 400},
    }))
    (tmp_path / "start.flag").touch()
    (tmp_path / "release.flag").touch()
    context = Mock(result_path=tmp_path / "child_result.json")

    def run(active_context, planned_scenario):
        assert active_context is context
        assert planned_scenario == scenario
        context.flight.start.assert_called_once_with(
            (1, 2, 3), 400, vicon_ground_up_m=0.5, stabilized_hover_thrust_mpc=None,
        )

    monkeypatch.setattr(scenario_child, "ScenarioContext", lambda *_args, **_kwargs: context)
    monkeypatch.setattr(scenario_child.importlib, "import_module", Mock(return_value=SimpleNamespace(run=run)))
    monkeypatch.setattr(sys, "argv", [
        "scenario_child", "--scenario-id", "custom", "--manifest", str(manifest),
        "--artifact-dir", str(tmp_path), "--run-id", "test",
    ])
    assert scenario_child.main() == 0


def test_native_takeoff_uses_vicon_launch_height_with_recorded_altitude_disagreement(monkeypatch):
    session = FlightSession.__new__(FlightSession)
    session._verified_home_alt = 400.0
    session._vicon_ground_up_m = 0.165
    session._origin = (0.0, 0.0, -0.165)
    session.types = {"command": VehicleCommand}
    samples = {
        "landed": SimpleNamespace(landed=True),
        "global": SimpleNamespace(alt=400.076, alt_valid=True),
    }
    session._sample = lambda key, *_args: samples.get(key)
    session._require_active = Mock(return_value=SimpleNamespace(x=0.0, y=0.0, z=-1.165, vz=0.0, heading=0.0))
    session._wait_manual_neutral = Mock()
    session._command = Mock(return_value=True)
    clock = iter((0.0, 0.1, 0.2, 0.5, 0.8, 1.0, 1.2))
    monkeypatch.setattr(atlas_flight, "time", SimpleNamespace(monotonic=lambda: next(clock), sleep=lambda _: None))

    assert session.takeoff(1)["measured_up_m"] == pytest.approx(1.0)
    command, parameters, _ = session._command.call_args.args
    assert command == VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF
    assert parameters[-1] == pytest.approx(401.165)
    assert _launch_altitude_above_home(400.254, 400, 0.165) == pytest.approx(0.254)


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
