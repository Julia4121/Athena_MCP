"""Offboard handback timing with PX4 boot time and synchronized ROS time."""

import pytest
from atlas_bringup.flight_px4 import verify_offboard_handoff
from px4_msgs.msg import TrajectorySetpoint, VehicleControlMode, VehicleStatus


@pytest.mark.parametrize("ros_offset_us", [0, 1_798_022_251_095_065], ids=["gazebo", "synchronized"])
def test_setpoint_before_both_handoff_reports_passes(ros_offset_us):
    boot_us = 300_000_000
    position_report = VehicleStatus(
        timestamp=boot_us + ros_offset_us,
        nav_state_timestamp=boot_us,
        nav_state=VehicleStatus.NAVIGATION_STATE_POSCTL,
    )
    control_exit = VehicleControlMode(timestamp=position_report.timestamp - 6, flag_armed=True)
    last_setpoint = TrajectorySetpoint(timestamp=position_report.timestamp - 14_996)

    assert verify_offboard_handoff(
        last_setpoint, position_report=position_report, control_exit=control_exit,
        max_after_control_exit_us=500_000, max_after_position_report_us=50_000,
    ) == {
        "last_setpoint_after_control_exit_us": -14_990,
        "last_setpoint_after_position_report_us": -14_996,
    }


@pytest.mark.parametrize(("control_to_position_us", "after_position_us"), [(6, 50_001), (480_000, 20_001)])
def test_setpoint_after_either_deadline_fails(control_to_position_us, after_position_us):
    position_report = VehicleStatus(
        timestamp=1_798_022_551_095_065,
        nav_state_timestamp=300_000_000,
        nav_state=VehicleStatus.NAVIGATION_STATE_POSCTL,
    )
    control_exit = VehicleControlMode(
        timestamp=position_report.timestamp - control_to_position_us, flag_armed=True,
    )
    last_setpoint = TrajectorySetpoint(timestamp=position_report.timestamp + after_position_us)

    with pytest.raises(RuntimeError, match="Trajectory commands continued"):
        verify_offboard_handoff(
            last_setpoint, position_report=position_report, control_exit=control_exit,
            max_after_control_exit_us=500_000, max_after_position_report_us=50_000,
        )
