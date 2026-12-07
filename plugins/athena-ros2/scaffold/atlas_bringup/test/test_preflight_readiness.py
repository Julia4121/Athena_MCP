"""Disarmed readiness can use MAVLink when PX4 stops ROS status publication."""

from __future__ import annotations

import io
import math
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from px4_msgs.msg import BatteryStatus

from atlas_bringup import scenario_runner
from atlas_bringup.preflight import PreflightMonitor


def _pose() -> SimpleNamespace:
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="map", stamp=SimpleNamespace(sec=1, nanosec=0)),
        pose=SimpleNamespace(
            position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        ),
    )


class PreflightReadinessTests(TestCase):
    def test_alternative_takeoff_uses_offset_home_and_yaw(self) -> None:
        monitor = PreflightMonitor(takeoff_pose=(11.425, -0.053, 90.0))
        for index in range(3):
            pose = _pose()
            pose.header.stamp.sec = index + 1
            monitor.accept_pose(pose, now=float(index))
        reasons = monitor.evaluate(now=2.0).reasons
        self.assertTrue(any("Place the drone at Vicon x=11.43" in reason for reason in reasons))
        self.assertTrue(any("Face the drone at Vicon yaw 90°" in reason for reason in reasons))

        pose.pose.position.x, pose.pose.position.y = 11.425, -0.053
        pose.pose.orientation.z = pose.pose.orientation.w = math.sqrt(0.5)
        pose.header.stamp.sec = 4
        monitor.accept_pose(pose, now=2.1)
        reasons = monitor.evaluate(now=2.1).reasons
        self.assertFalse(any(reason.startswith(("Place the drone", "Face the drone")) for reason in reasons))

    def test_health_probe_uses_selected_fence_profile(self) -> None:
        with patch.object(scenario_runner, "urlopen", return_value=io.BytesIO(b'{"ok": true, "armed": false}')) as get:
            scenario_runner._px4_probe("health", "alternative")
        self.assertTrue(get.call_args.args[0].endswith("/api/atlas/px4-health?profile=alternative"))

    def test_stale_ros_status_allows_mavlink_gated_readiness(self) -> None:
        monitor = PreflightMonitor()
        for index in range(3):
            pose = _pose()
            pose.header.stamp.sec = index + 1
            monitor.accept_pose(pose, now=float(index))
        monitor.accept_landed(SimpleNamespace(landed=True), now=2.0)
        monitor.accept_battery(BatteryStatus(remaining=0.5, connected=True), now=2.0)
        monitor.accept_local(
            SimpleNamespace(
                xy_valid=True, z_valid=True, heading_good_for_control=True,
                dead_reckoning=False, x=0.0, y=0.0, z=0.0, heading=0.0,
            ), now=2.0,
        )
        monitor.accept_estimator(
            SimpleNamespace(
                cs_ev_pos=True, cs_ev_yaw=True, cs_ev_hgt=True,
                reject_hor_pos=False, reject_ver_pos=False, reject_yaw=False,
            ), now=2.0,
        )
        monitor.accept_control(SimpleNamespace(
            flag_armed=False, flag_control_offboard_enabled=False,
            flag_control_auto_enabled=False, flag_control_position_enabled=True,
        ), now=2.0)
        monitor.accept_failsafe(
            SimpleNamespace(
                manual_control_signal_lost=False, geofence_breached=False,
                local_position_invalid=False, fd_critical_failure=False,
                fd_motor_failure=False, battery_unhealthy=False,
                battery_low_remaining_time=False,
            ), now=2.0,
        )
        monitor.accept_status(
            SimpleNamespace(arming_state=1, ARMING_STATE_DISARMED=1, failsafe=False),
            now=-10.0,
        )
        self.assertFalse(monitor.evaluate(now=2.0).ready)
        pose = _pose()
        pose.header.stamp.sec = 4
        monitor.accept_pose(pose, now=4.1)
        monitor.landed_at = monitor.local_at = monitor.estimator_at = 4.1
        monitor.control_at = monitor.failsafe_at = 4.1
        self.assertTrue(monitor.evaluate(now=4.1).ready)

        monitor.control.flag_armed = True
        self.assertFalse(monitor.evaluate(now=4.2).ready)
        monitor.control.flag_armed = False
        monitor.failsafe.manual_control_signal_lost = True
        self.assertFalse(monitor.evaluate(now=4.2).ready)
        monitor.failsafe.manual_control_signal_lost = False

        # A fresh armed status still blocks the confirmation button.
        monitor.accept_status(
            SimpleNamespace(arming_state=2, ARMING_STATE_DISARMED=1, failsafe=False),
            now=4.2,
        )
        self.assertFalse(monitor.evaluate(now=4.2).ready)
