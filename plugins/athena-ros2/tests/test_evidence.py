"""Check the compact recording contract and PX4 parameter input."""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from athena_ros2.simulation import evidence
from athena_ros2.simulation.evidence import contact_topics, select_topics
from athena_ros2.simulation.runner import _validate_px4_parameters


class EvidenceTests(unittest.TestCase):
    def test_default_topics_resolve_versioned_px4_and_exclude_battery(self) -> None:
        available = {
            "/clock",
            "/fmu/out/vehicle_status_v1",
            "/fmu/out/vehicle_status",
            "/fmu/out/vehicle_local_position",
            "/fmu/out/failsafe_flags_v1",
            "/fmu/out/battery_status",
        }
        selected, missing = select_topics(available, [])
        self.assertIn("/fmu/out/vehicle_status_v1", selected)
        self.assertNotIn("/fmu/out/vehicle_status", selected)
        self.assertIn("/fmu/out/failsafe_flags_v1", selected)
        self.assertNotIn("/fmu/out/battery_status", selected)
        self.assertIn("/fmu/in/vehicle_command", selected)
        self.assertIn("/fmu/in/telemetry_status", missing)
        requested, _ = select_topics(available, ["/fmu/out/battery_status"])
        self.assertIn("/fmu/out/battery_status", requested)

    def test_recorder_waits_for_observed_status_topic(self) -> None:
        with (
            patch.object(evidence, "list_topics", side_effect=[
                {"/clock"}, {"/clock", "/fmu/out/vehicle_status_v1"},
            ]) as discover,
            patch.object(evidence.time, "sleep") as sleep,
        ):
            available = evidence.list_topics_with_status({}, seconds=10)
        self.assertIn("/fmu/out/vehicle_status_v1", available)
        self.assertEqual(discover.call_count, 2)
        sleep.assert_called_once()

    def test_recorder_fails_before_bag_when_status_is_absent(self) -> None:
        with (
            patch.object(evidence, "list_topics", return_value={"/clock"}),
            patch.object(evidence.time, "monotonic", side_effect=[0.0, 11.0]),
            self.assertRaisesRegex(RuntimeError, "status topic was not discovered"),
        ):
            evidence.list_topics_with_status({}, seconds=10)

    def test_contact_topics_come_from_drone_sdf(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "drone.sdf"
            path.write_text(
                '<sdf><model><link><sensor type="contact"><topic>/drone/contact</topic></sensor>'
                '<sensor type="imu"><topic>/drone/imu</topic></sensor></link></model></sdf>',
                encoding="utf-8",
            )
            self.assertEqual(contact_topics(path), ["/drone/contact"])

    def test_px4_settings_accept_finite_numbers_and_protect_clock_source(self) -> None:
        self.assertEqual(_validate_px4_parameters({"NAV_DLL_ACT": 1, "COM_DL_LOSS_T": 5.0}),
                         {"NAV_DLL_ACT": 1, "COM_DL_LOSS_T": 5.0})
        for invalid in ({"UXRCE_DDS_SYNCT": 1}, {"NAV_DLL_ACT": True},
                        {"NAV_DLL_ACT": float("nan")}, {"BAD-NAME": 1}):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                _validate_px4_parameters(invalid)


if __name__ == "__main__":
    unittest.main()
