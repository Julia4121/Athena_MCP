"""Keep flight status strict while allowing PX4's post-disarm status pause."""

from __future__ import annotations

import importlib.util
import time
from pathlib import Path
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch


SCENARIO = (
    Path(__file__).resolve().parents[1]
    / "atlas_bringup/scenarios/aaa-vicon-origin-hover-land-v1.py"
)
spec = importlib.util.spec_from_file_location("atlas_test_hover_scenario", SCENARIO)
assert spec is not None and spec.loader is not None
scenario = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scenario)


class PostTouchdownProbeTests(TestCase):
    def test_live_control_and_failsafe_replace_sparse_status(self) -> None:
        now = time.monotonic()
        control = SimpleNamespace(flag_armed=True, flag_control_offboard_enabled=True)
        flags = SimpleNamespace(
            manual_control_signal_lost=False, geofence_breached=False,
            local_position_invalid=False, fd_critical_failure=False,
            fd_motor_failure=False, battery_unhealthy=False,
            battery_low_remaining_time=False,
        )
        signals = SimpleNamespace(snapshot=lambda: {
            "control": control, "control_at": now,
            "failsafe": flags, "failsafe_at": now,
            "status": None, "status_at": 0.0,
        })
        self.assertIs(
            scenario._assert_flight_state(signals, require_offboard=True), control
        )
        flags.manual_control_signal_lost = True
        with self.assertRaisesRegex(RuntimeError, "RC signal is lost"):
            scenario._assert_flight_state(signals)

    def test_post_touchdown_probe_uses_readiness_without_ros_status(self) -> None:
        with patch.object(scenario, "_read_json_result", return_value={"ok": True}) as read:
            scenario._ros_monitor(post_touchdown=True)
        command = read.call_args.args[0]
        self.assertEqual(command[2], "readiness")
        self.assertIn("--stable", command)

    def test_landing_switches_ros_probe_mode(self) -> None:
        sampler = scenario.HealthSampler(SimpleNamespace())
        sampler.mark_touchdown()
        modes: list[bool] = []

        def probe(*, timeout: float, post_touchdown: bool) -> dict[str, bool]:
            modes.append(post_touchdown)
            sampler.stop_event.set()
            return {"ok": True}

        with (
            patch.object(scenario, "_ros_monitor", side_effect=probe),
            patch.object(sampler, "_record"),
        ):
            sampler._ros_loop()
        self.assertEqual(modes, [True])
        self.assertEqual(sampler.failures, [])

    def test_ros_probe_failure_is_reported(self) -> None:
        context = SimpleNamespace(event=lambda *args, **kwargs: None)
        sampler = scenario.HealthSampler(context)

        def probe(*, timeout: float, post_touchdown: bool) -> dict[str, bool]:
            raise RuntimeError("PX4 RC signal is lost")

        with patch.object(scenario, "_ros_monitor", side_effect=probe):
            sampler._ros_loop()
        self.assertEqual(len(sampler.failures), 1)
        self.assertIn("PX4 RC signal is lost", sampler.failures[0])
