"""Keep flight telemetry strict until touchdown, then accept live MAVLink disarm."""

from __future__ import annotations

import tempfile
import time
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from atlas_bringup import scenario_runner


class _FinishedChild:
    returncode = 0

    def __init__(self) -> None:
        self.polls = 0

    def poll(self) -> int | None:
        self.polls += 1
        return None if self.polls == 1 else 0


class LandingWatchdogTests(TestCase):
    def test_initial_landed_state_does_not_disable_flight_watchdog(self) -> None:
        scenario = {"scenario_id": "test", "scenario_deadline_seconds": 30, "steps": []}
        reporter = SimpleNamespace(run_id="run")
        with tempfile.TemporaryDirectory() as directory:
            artifact = Path(directory)
            (artifact / "child_result.json").write_text('{"passed": true}')

            def watch(landed: bool) -> str | None:
                node = SimpleNamespace(
                    disarmed_and_landed=lambda: landed,
                    get_publishers_info_by_topic=lambda _topic: [],
                    monitor=SimpleNamespace(control=None, landed=SimpleNamespace(landed=True), landed_at=time.monotonic()),
                )
                with (
                    patch.object(
                        scenario_runner.subprocess, "Popen", return_value=_FinishedChild()
                    ),
                    patch.object(scenario_runner, "_landing_confirmed", return_value=landed),
                    patch.object(scenario_runner, "_stop_process"),
                ):
                    return scenario_runner._watch_child(
                        node, reporter, scenario, artifact / "manifest.json", artifact
                    )

            self.assertEqual(
                watch(landed=True), "PX4 control mode became stale during flight"
            )
            self.assertEqual(
                watch(landed=False), "PX4 control mode became stale during flight"
            )

    def test_touchdown_disables_watchdog_after_airborne_state(self) -> None:
        scenario = {"scenario_id": "test", "scenario_deadline_seconds": 30, "steps": []}
        now = time.monotonic()
        monitor = SimpleNamespace(
            landed=SimpleNamespace(landed=True), landed_at=now,
            control=SimpleNamespace(flag_armed=True), control_at=now,
            failsafe=SimpleNamespace(
                manual_control_signal_lost=False, geofence_breached=False,
                local_position_invalid=False, fd_critical_failure=False,
                fd_motor_failure=False, battery_unhealthy=False,
                battery_low_remaining_time=False,
            ), failsafe_at=now,
            status=None, status_at=0.0,
            pose=object(), pose_advanced_at=now,
            local=SimpleNamespace(xy_valid=True, z_valid=True, dead_reckoning=False),
            local_at=now,
            estimator=SimpleNamespace(
                cs_ev_pos=True, cs_ev_yaw=True, cs_ev_hgt=True,
                reject_hor_pos=False, reject_ver_pos=False, reject_yaw=False,
            ), estimator_at=now,
        )
        node = SimpleNamespace(monitor=monitor, get_publishers_info_by_topic=lambda _topic: [])

        class Child:
            returncode = 0
            polls = 0

            def poll(self) -> int | None:
                self.polls += 1
                if self.polls == 2:
                    monitor.landed.landed = False
                    monitor.pose_advanced_at = time.monotonic()
                elif self.polls == 3:
                    monitor.landed.landed = True
                    monitor.control.flag_armed = False
                return None if self.polls <= 3 else 0

        with tempfile.TemporaryDirectory() as directory:
            artifact = Path(directory)
            (artifact / "child_result.json").write_text('{"passed": true}')
            with (
                patch.object(scenario_runner.subprocess, "Popen", return_value=Child()),
                patch.object(scenario_runner, "_landing_confirmed", side_effect=lambda _node: not monitor.control.flag_armed and monitor.landed.landed),
                patch.object(scenario_runner, "_stop_process"),
            ):
                self.assertIsNone(
                    scenario_runner._watch_child(
                        node, SimpleNamespace(run_id="run"), scenario,
                        artifact / "manifest.json", artifact,
                    )
                )

    def test_stale_ros_control_needs_fresh_landing_and_mavlink_disarm(self) -> None:
        monitor = SimpleNamespace(
            control=None, landed=SimpleNamespace(landed=True), landed_at=time.monotonic()
        )
        node = SimpleNamespace(disarmed_and_landed=lambda: False, monitor=monitor)
        with patch.object(
            scenario_runner, "_px4_probe", return_value={"armed": False}
        ):
            self.assertTrue(scenario_runner._landing_confirmed(node))
            monitor.landed_at -= 4
            self.assertFalse(scenario_runner._landing_confirmed(node))
        monitor.landed_at = time.monotonic()
        with patch.object(
            scenario_runner, "_px4_probe", return_value={"armed": True}
        ):
            self.assertFalse(scenario_runner._landing_confirmed(node))

    def test_fresh_armed_control_prevents_disarm_fallback(self) -> None:
        monitor = SimpleNamespace(
            control=SimpleNamespace(flag_armed=True), control_at=time.monotonic(),
            landed=SimpleNamespace(landed=True), landed_at=time.monotonic(),
        )
        node = SimpleNamespace(disarmed_and_landed=lambda: False, monitor=monitor)
        with patch.object(scenario_runner, "_px4_probe") as probe:
            self.assertFalse(scenario_runner._landing_confirmed(node))
            probe.assert_not_called()

    def test_arm_state_uses_live_control_mode(self) -> None:
        now = time.monotonic()
        monitor = scenario_runner.PreflightMonitor()
        node = SimpleNamespace(monitor=monitor)
        monitor.accept_control(SimpleNamespace(flag_armed=True), now=now)
        self.assertTrue(scenario_runner.FlightSupervisor.armed(node))
        self.assertEqual(monitor.armed_seen_at, now)
        monitor.accept_control(SimpleNamespace(flag_armed=False), now=now + 0.1)
        self.assertFalse(scenario_runner.FlightSupervisor.armed(node))
        self.assertEqual(monitor.armed_seen_at, now)
