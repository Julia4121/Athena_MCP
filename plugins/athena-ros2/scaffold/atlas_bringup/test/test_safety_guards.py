"""Exercise the PX4 safety gates with the installed ROS message types."""

import math
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from px4_msgs.msg import BatteryStatus, TrajectorySetpoint, VehicleCommand, VehicleControlMode, VehicleLandDetected, VehicleLocalPosition, VehicleStatus

from atlas_bringup import scenario_runner as runner
from atlas_bringup.dashboard import DashboardState
from atlas_bringup.flight import FeatureRegion, FlightSession, _FeatureGate, feature_setpoint_violation
from atlas_bringup.preflight import PreflightMonitor
from atlas_bringup.scenario_plan import portable_digest, verify_maneuver_pass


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
