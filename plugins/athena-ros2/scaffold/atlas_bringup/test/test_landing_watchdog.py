"""Keep flight telemetry strict until touchdown, then accept live MAVLink disarm."""

from __future__ import annotations

import tempfile
import time
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

import yaml

from atlas_bringup import scenario_runner


class _FinishedChild:
    returncode = 0

    def __init__(self) -> None:
        self.polls = 0

    def poll(self) -> int | None:
        self.polls += 1
        return None if self.polls == 1 else 0


class LandingWatchdogTests(TestCase):
    def test_flight_evidence_rejects_arm_only_and_a_dead_recorder(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            artifact = Path(directory)
            recorder = Mock(poll=Mock(return_value=None))
            bag = artifact / "rosbag"
            bag.mkdir()
            (bag / "recording.mcap").write_bytes(b"data")
            topic_types = {
                "vehicle_status": scenario_runner.VehicleStatus,
                "vehicle_land_detected": scenario_runner.VehicleLandDetected,
                "vehicle_local_position": scenario_runner.VehicleLocalPosition,
            }
            metadata = bag / "metadata.yaml"
            contents = {"rosbag2_bagfile_information": {
                "relative_file_paths": ["recording.mcap"],
                "topics_with_message_count": [
                    {"topic_metadata": {"name": scenario_runner.px4_topic_for_message(f"/fmu/out/{name}", kind)},
                     "message_count": 2} for name, kind in topic_types.items()
                ],
            }}
            with patch.object(scenario_runner, "_stop_process"):
                self.assertIn("could not be verified", scenario_runner._flight_evidence_issue(
                    {"airborne_observed": True}, recorder, artifact))
                metadata.write_text(yaml.safe_dump(contents))
                self.assertIn("never reported an airborne", scenario_runner._flight_evidence_issue(
                    {"airborne_observed": False}, recorder, artifact))
                result = {"airborne_observed": True}
                self.assertIsNone(scenario_runner._flight_evidence_issue(result, recorder, artifact))
                self.assertEqual(result["bag"], str(bag))
                recorder.poll.return_value = 1
                self.assertIn("exited before the flight ended", scenario_runner._flight_evidence_issue(
                    {"airborne_observed": True}, recorder, artifact))

    def test_airborne_evidence_survives_touchdown_and_ignores_duplicate_messages(self) -> None:
        monitor = scenario_runner.PreflightMonitor()
        monitor.accept_landed(SimpleNamespace(landed=True, at_rest=True, timestamp=1), now=10.0)
        self.assertEqual(monitor.airborne_seen_at, 0.0)
        monitor.accept_landed(SimpleNamespace(landed=False, at_rest=False, timestamp=1), now=11.0)
        self.assertEqual(monitor.airborne_seen_at, 0.0)
        monitor.accept_landed(SimpleNamespace(landed=False, at_rest=False, timestamp=2), now=11.1)
        monitor.accept_landed(SimpleNamespace(landed=True, at_rest=True, timestamp=3), now=12.0)
        self.assertEqual(monitor.airborne_seen_at, 11.1)

    def test_initial_landed_state_does_not_disable_flight_watchdog(self) -> None:
        scenario = {"scenario_id": "test", "scenario_deadline_seconds": 30, "steps": []}
        reporter = SimpleNamespace(run_id="run")
        with tempfile.TemporaryDirectory() as directory:
            artifact = Path(directory)
            (artifact / "child_result.json").write_text('{"passed": true}')

            def watch(landed: bool) -> str | None:
                node = SimpleNamespace(
                    portable_maneuvers=False,
                    feature_node=None,
                    disarmed_and_landed=lambda: landed,
                    get_publishers_info_by_topic=lambda _topic: [],
                    monitor=SimpleNamespace(control=None, landed=SimpleNamespace(landed=True), landed_at=time.monotonic()),
                )
                with (
                    patch.object(scenario_runner, "_landing_confirmed", return_value=landed),
                ):
                    return scenario_runner._watch_child(
                        node, reporter, scenario, _FinishedChild(), artifact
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
        node = SimpleNamespace(
            portable_maneuvers=False, feature_node=None, monitor=monitor, get_publishers_info_by_topic=lambda _topic: [],
            armed=lambda: monitor.control.flag_armed,
        )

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
                    (artifact / "child_result.json").write_text('{"passed": true}')
                return None if self.polls <= 3 else 0

        with tempfile.TemporaryDirectory() as directory:
            artifact = Path(directory)
            with (
                patch.object(scenario_runner, "_landing_confirmed", side_effect=lambda _node: not monitor.control.flag_armed and monitor.landed.landed),
                patch.object(scenario_runner, "_manual_input_issue", return_value=None),
            ):
                self.assertIsNone(
                    scenario_runner._watch_child(
                        node, SimpleNamespace(run_id="run"), scenario,
                        Child(), artifact,
                    )
                )

    def _rearm_watch(self, confirm: bool) -> str | None:
        """Fly, land and disarm, then let PX4 re-arm, with or without the operator's confirmation."""

        state = {"armed": True, "landed": True}

        class Landed:
            @property
            def landed(self) -> bool:
                return state["landed"]

        node = SimpleNamespace(armed=lambda: state["armed"], monitor=SimpleNamespace(
            landed=Landed(), landed_at=time.monotonic(), control=None, status=None,
        ))

        with tempfile.TemporaryDirectory() as directory:
            artifact = Path(directory)
            events = artifact / "steps.jsonl"

            class Child:
                polls = 0

                def poll(self) -> int | None:
                    self.polls += 1
                    node.monitor.landed_at = time.monotonic()
                    if self.polls == 2:
                        state["landed"] = False  # Airborne.
                    elif self.polls == 3:
                        state.update(landed=True, armed=False)  # Touchdown and disarm.
                    elif self.polls == 4 and confirm:
                        events.write_text('{"kind": "rearm_confirmed"}\n')
                    elif self.polls == 5:
                        state["armed"] = True  # PX4 re-arms.
                    elif self.polls == 7:
                        (artifact / "child_result.json").write_text('{"passed": true}')
                    return None

            with (
                patch.object(scenario_runner, "_landing_confirmed", side_effect=lambda _node: state["landed"] and not state["armed"]),
                patch.object(scenario_runner, "_speed_guard_enabled", return_value=False),
                patch.object(scenario_runner, "_offboard_publisher_issue", return_value=None),
                patch.object(scenario_runner, "_feature_publisher_issue", return_value=None),
                patch.object(scenario_runner, "_in_flight_fault", return_value=None),
                patch.object(scenario_runner, "_manual_input_issue", return_value=None),
            ):
                return scenario_runner._watch_flight(
                    node, SimpleNamespace(), {"scenario_deadline_seconds": 30, "steps": []}, Child(), artifact, [],
                )

    def test_a_rearm_after_touchdown_needs_the_operators_confirmation(self) -> None:
        self.assertEqual(self._rearm_watch(confirm=False), "PX4 re-armed without operator confirmation")
        self.assertIsNone(self._rearm_watch(confirm=True))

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
