"""Failure and evidence checks for the host AAA wrapper, without hardware."""

from __future__ import annotations

import fcntl
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import aaa_workflow as aaa


class AAAWorkflowTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.workspace = self.root / "workspace"
        self.workspace.mkdir()
        self.settings = aaa.Settings(self.root / "platform", self.root / "atlas", self.workspace)
        self.simulation_path = self.workspace / "agent/athena/simulation/run-1/result.json"
        self.simulation_path.parent.mkdir(parents=True)
        self.hardware_state = self.root / "hardware"
        self.enterContext(patch.object(aaa, "_aaa_runtime_directory", return_value=self.hardware_state))

    def _passing_simulation(self) -> dict:
        result = {
            "inputs": {"drone_model": "dev_drone", "test_kind": "flight"},
            "flight_completion": {
                "airborne_observed": True,
                "recorded_landing_and_disarm": True,
                "landed": True,
                "disarmed": True,
                "recovery_attempted": False,
            },
            "test_exit_code": 0,
            "timed_out": False,
            "diagnostics": [],
            "recording": {"metadata_written": True},
            "source_revision": {
                "repository_path": "/home/ws/src/new_sensor",
                "sha": "a" * 40,
                "dirty": False,
            },
        }
        result["source_revision_end"] = result["source_revision"].copy()
        return result

    def test_simulation_evidence_must_match_clean_deployed_commit(self) -> None:
        path = self.simulation_path
        result = self._passing_simulation()
        sha = result["source_revision"]["sha"]
        path.write_text(json.dumps(result))
        self.assertEqual(
            aaa._verified_simulation(self.settings, "src/new_sensor", sha, "/home/ws/agent/athena/simulation/run-1/result.json"),
            str(path),
        )
        result["source_revision_end"]["dirty"] = True
        path.write_text(json.dumps(result))
        with self.assertRaisesRegex(ValueError, "clean, published"):
            aaa._verified_simulation(self.settings, "src/new_sensor", sha, str(path))
        result["source_revision_end"]["dirty"] = False
        result["source_revision"]["dirty"] = True
        path.write_text(json.dumps(result))
        with self.assertRaisesRegex(ValueError, "clean, published"):
            aaa._verified_simulation(self.settings, "src/new_sensor", sha, str(path))

    def test_simulation_evidence_must_identify_the_dev_drone(self) -> None:
        path = self.simulation_path
        result = self._passing_simulation()
        sha = result["source_revision"]["sha"]
        for inputs in ({"drone_model": "x500"}, {}):
            with self.subTest(inputs=inputs):
                result["inputs"] = inputs
                path.write_text(json.dumps(result))
                with self.assertRaisesRegex(ValueError, "Dev drone"):
                    aaa._verified_simulation(self.settings, "src/new_sensor", sha, str(path))

    def test_simulation_evidence_must_confirm_the_planned_flight_landed_and_disarmed(self) -> None:
        path = self.simulation_path
        for change in (
            {"flight_completion": None},
            {"inputs": {"drone_model": "dev_drone", "test_kind": "diagnostic"}},
            {"flight_completion": {**self._passing_simulation()["flight_completion"], "recovery_attempted": True}},
        ):
            with self.subTest(change=change):
                result = self._passing_simulation() | change
                path.write_text(json.dumps(result))
                with self.assertRaisesRegex(ValueError, "touchdown and disarm"):
                    aaa._verified_simulation(self.settings, "src/new_sensor", result["source_revision"]["sha"], str(path))

    def test_deployment_uses_hotspot_when_pi_git_is_unreachable_in_aaa(self) -> None:
        job_dir = self.workspace / "deploy-job"
        job_dir.mkdir()
        source_sha = "a" * 40
        platform_sha = "b" * 40
        request = {
            "repository_path": "src/new_sensor",
            "package_name": "new_sensor",
            "source_sha": source_sha,
            "platform_sha": platform_sha,
            "simulation_result_path": "/home/ws/agent/athena/simulation/run-1/result.json",
            "props_removed_confirmed": True,
        }
        commands: list[list[str]] = []

        def run(arguments: list[str], **_kwargs) -> str:
            commands.append(arguments)
            if "ls-remote" in arguments:
                return "one published ref"
            return ""

        def ssh(_address: str, _command: str, **_kwargs) -> str:
            return f"{platform_sha}\n{source_sha}\n/opt/ros/new_sensor"

        with patch.object(aaa, "_verified_simulation", return_value="/tmp/sim-result.json"), patch.object(
            aaa, "_manifest_repository", return_value="git@github.com:Julia4121/new_sensor.git"
        ), patch.object(aaa, "_require_clean_commit"), patch.object(
            aaa, "_git", side_effect=["git@github.com:Julia4121/drone_platform.git", platform_sha + "\trefs/heads/main", source_sha + "\trefs/heads/main"]
        ), patch.object(aaa, "_pi_git_access", side_effect=[False, True]) as access, patch.object(
            aaa, "_pi_disarmed"
        ) as disarmed, patch.object(aaa, "_run", side_effect=run), patch.object(
            aaa, "_run_logged", return_value=0
        ), patch.object(aaa, "_ssh", side_effect=ssh):
            result = aaa.deploy(self.settings, job_dir, request)
        self.assertTrue(result["used_hotspot"])
        self.assertEqual(access.call_args_list[1].args[0], aaa.HOTSPOT_PI)
        disarmed.assert_called_once_with(self.settings, aaa.HOTSPOT_PI)
        self.assertEqual([command[-1] for command in commands], ["pi", "normal"])

    def _flight_inputs(self, status: str = "passed", disarm_after: bool = True) -> tuple[Path, dict]:
        bringup = self.workspace / "src/athena_01/atlas_bringup"
        (bringup / "config").mkdir(parents=True)
        manifest = bringup / "config/scenario_manifest.json"
        manifest.write_text(json.dumps({"scenarios": [{
            "scenario_id": "test-hover", "feature_package": "new_sensor",
            "scenario_deadline_seconds": 90,
        }]}))
        job_dir = self.workspace / "flight-job"
        job_dir.mkdir()
        request = {
            "deploy_job_id": "d" * 32,
            "bench_job_id": "b" * 32,
            "prepare_job_id": "p" * 32,
            "scenario_id": "test-hover",
            "pi_package": "new_sensor",
            "pi_launch_file": "test.launch.py",
            "pi_launch_arguments": ["scenario:=aaa"],
        }
        self.runner_result = {
            "status": status,
            "flight_started": status == "passed",
            "landing_confirmed": status == "passed",
        }
        self.disarm_after = disarm_after
        self.manifest = manifest
        self.simulation_path.write_text(json.dumps(self._passing_simulation()))
        return job_dir, request

    def _mock_jobs(self, job_id: str) -> dict:
        if job_id == "d" * 32:
            return {"kind": "deploy", "state": "succeeded", "result": {
                "package_name": "new_sensor", "source_sha": "a" * 40,
                "simulation_result": str(self.simulation_path),
                "repository_path": "src/new_sensor",
            }}
        if job_id == "b" * 32:
            return {"kind": "bench", "state": "succeeded", "result": {
                "deploy_job_id": "d" * 32, "package_name": "new_sensor",
                "pi_launch_file": "test.launch.py", "pi_launch_arguments": ["scenario:=aaa"],
                "source_sha": "a" * 40,
            }}
        return {"kind": "prepare", "state": "succeeded", "result": {
            "run_id": "run-1", "manifest": str(self.manifest),
            "bringup_sha": "b" * 40,
        }}

    def _mock_runner(self, _command: list[str], _log: Path, *, timeout: int | None) -> int:
        self.assertIsNone(timeout)
        result_path = _log.parent / "flight/result.json"
        result_path.write_text(json.dumps(self.runner_result))
        return 0

    def test_bench_check_stops_launch_after_disarm(self) -> None:
        job_dir = self.workspace / "bench-job"
        job_dir.mkdir()
        request = {
            "deploy_job_id": "d" * 32,
            "pi_launch_file": "test.launch.py",
            "pi_launch_arguments": [],
            "expected_topics": ["/new_sensor/status"],
            "duration_seconds": 5,
            "props_removed_confirmed": True,
        }
        replies = iter(["a" * 40, "", "/new_sensor/status\n/rosout"])
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_ssh", side_effect=lambda *_args, **_kwargs: next(replies)
        ), patch.object(aaa, "_pi_disarmed"), patch.object(
            aaa, "_start_pi_launch", return_value=(123, "/tmp/test.log")
        ), patch.object(aaa, "_stop_pi_launch") as stop, patch.object(
            aaa.time, "sleep"
        ), patch.object(aaa, "_run", return_value=""):
            result = aaa.check_onboard(self.settings, job_dir, request)
        self.assertEqual(result["observed_topics"], ["/new_sensor/status", "/rosout"])
        self.assertTrue(result["disarmed_confirmed"])
        stop.assert_called_once_with(123)

    def test_bench_check_keeps_launch_if_disarm_is_uncertain(self) -> None:
        job_dir = self.workspace / "bench-job"
        job_dir.mkdir()
        request = {
            "deploy_job_id": "d" * 32, "pi_launch_file": "test.launch.py",
            "pi_launch_arguments": [], "expected_topics": [],
            "duration_seconds": 5, "props_removed_confirmed": True,
        }
        replies = iter(["a" * 40, "", "/rosout"])
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_ssh", side_effect=lambda *_args, **_kwargs: next(replies)
        ), patch.object(
            aaa, "_pi_disarmed", side_effect=[None, RuntimeError("status unavailable")]
        ), patch.object(aaa, "_start_pi_launch", return_value=(123, "/tmp/test.log")), patch.object(
            aaa, "_stop_pi_launch"
        ) as stop, patch.object(aaa.time, "sleep"):
            with self.assertRaisesRegex(RuntimeError, "Pi check failed"):
                aaa.check_onboard(self.settings, job_dir, request)
        stop.assert_not_called()
        self.assertFalse(json.loads((job_dir / "outcome.json").read_text())["disarmed_confirmed"])

    def test_flight_reuses_bench_launch_and_stops_after_disarm(self) -> None:
        job_dir, request = self._flight_inputs()
        for field in ("pi_package", "pi_launch_file", "pi_launch_arguments"):
            del request[field]
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_run", return_value=""
        ), patch.object(aaa, "_require_clean_commit"), patch.object(aaa, "_ssh", return_value="a" * 40), patch.object(
            aaa, "_pi_disarmed"
        ), patch.object(aaa, "_start_pi_launch", return_value=(123, "/tmp/test.log")) as start, patch.object(
            aaa, "_stop_pi_launch"
        ) as stop, patch.object(aaa, "_docker_ros", return_value=["runner"]), patch.object(
            aaa, "_run_logged", side_effect=self._mock_runner
        ):
            result = aaa.flight(self.settings, job_dir, request)
        self.assertTrue(result["disarmed_confirmed"])
        self.assertTrue(result["pi_launch_stopped"])
        start.assert_called_once_with("run-1", "new_sensor", "test.launch.py", ["scenario:=aaa"])
        stop.assert_called_once_with(123)

    def test_flight_rejects_existing_deployment_with_x500_evidence(self) -> None:
        job_dir, request = self._flight_inputs()
        simulation = json.loads(self.simulation_path.read_text())
        simulation["inputs"]["drone_model"] = "x500"
        self.simulation_path.write_text(json.dumps(simulation))
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_require_clean_commit"
        ), patch.object(aaa, "_run") as run, patch.object(aaa, "_ssh") as ssh:
            with self.assertRaisesRegex(ValueError, "Dev drone"):
                aaa.flight(self.settings, job_dir, request)
        run.assert_not_called()
        ssh.assert_not_called()

    def test_flight_rejects_launch_inputs_that_differ_from_bench(self) -> None:
        job_dir, request = self._flight_inputs()
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_require_clean_commit"
        ), patch.object(aaa, "_ssh") as ssh:
            for field, value in (
                ("pi_package", "another_package"),
                ("pi_launch_file", "another.launch.py"),
                ("pi_launch_arguments", []),
            ):
                with self.subTest(field=field):
                    with self.assertRaisesRegex(ValueError, field):
                        aaa.flight(self.settings, job_dir, {**request, field: value})
        ssh.assert_not_called()

    def test_flight_rejects_scenario_for_another_feature(self) -> None:
        job_dir, request = self._flight_inputs()
        manifest_data = json.loads(self.manifest.read_text())
        manifest_data["scenarios"][0]["feature_package"] = "unrelated_package"
        self.manifest.write_text(json.dumps(manifest_data))
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_require_clean_commit"
        ):
            with self.assertRaisesRegex(ValueError, "feature_package"):
                aaa.flight(self.settings, job_dir, request)

    def test_failed_flight_keeps_pi_launch_when_disarm_is_uncertain(self) -> None:
        job_dir, request = self._flight_inputs(status="failed", disarm_after=False)
        calls = 0

        def disarm(_settings: aaa.Settings, _address: str) -> None:
            nonlocal calls
            calls += 1
            if calls == 3:
                raise RuntimeError("PX4 status unavailable")

        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_run", return_value=""
        ), patch.object(aaa, "_require_clean_commit"), patch.object(aaa, "_ssh", return_value="a" * 40), patch.object(
            aaa, "_pi_disarmed", side_effect=disarm
        ), patch.object(aaa, "_start_pi_launch", return_value=(123, "/tmp/test.log")), patch.object(
            aaa, "_stop_pi_launch"
        ) as stop, patch.object(aaa, "_docker_ros", return_value=["runner"]), patch.object(
            aaa, "_run_logged", side_effect=self._mock_runner
        ):
            with self.assertRaisesRegex(RuntimeError, "did not pass"):
                aaa.flight(self.settings, job_dir, request)
        stop.assert_not_called()
        outcome = json.loads((job_dir / "outcome.json").read_text())
        self.assertFalse(outcome["disarmed_confirmed"])

    def test_flight_keeps_pi_launch_when_touchdown_is_uncertain(self) -> None:
        job_dir, request = self._flight_inputs()
        self.runner_result["landing_confirmed"] = False
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_run", return_value=""
        ), patch.object(aaa, "_require_clean_commit"), patch.object(aaa, "_ssh", return_value="a" * 40), patch.object(
            aaa, "_pi_disarmed"
        ), patch.object(aaa, "_start_pi_launch", return_value=(123, "/tmp/test.log")), patch.object(
            aaa, "_stop_pi_launch"
        ) as stop, patch.object(aaa, "_docker_ros", return_value=["runner"]), patch.object(
            aaa, "_run_logged", side_effect=self._mock_runner
        ):
            with self.assertRaisesRegex(RuntimeError, "did not pass"):
                aaa.flight(self.settings, job_dir, request)
        stop.assert_not_called()
        outcome = json.loads((job_dir / "outcome.json").read_text())
        self.assertTrue(outcome["disarmed_confirmed"])
        self.assertFalse(outcome["landing_confirmed"])

    def test_operator_cancel_cannot_be_reported_as_success(self) -> None:
        job_dir, request = self._flight_inputs(status="cancelled")
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_run", return_value=""
        ), patch.object(aaa, "_require_clean_commit"), patch.object(aaa, "_ssh", return_value="a" * 40), patch.object(
            aaa, "_pi_disarmed"
        ), patch.object(aaa, "_start_pi_launch", return_value=(123, "/tmp/test.log")), patch.object(
            aaa, "_stop_pi_launch"
        ) as stop, patch.object(aaa, "_docker_ros", return_value=["runner"]), patch.object(
            aaa, "_run_logged", side_effect=self._mock_runner
        ):
            with self.assertRaisesRegex(RuntimeError, "did not pass"):
                aaa.flight(self.settings, job_dir, request)
        stop.assert_called_once_with(123)
        self.assertEqual(json.loads((job_dir / "outcome.json").read_text())["runner_result"]["status"], "cancelled")

    def test_failed_job_status_keeps_recovery_outcome(self) -> None:
        job_dir = self.workspace / "agent/athena/aaa/jobs" / ("a" * 32)
        job_dir.mkdir(parents=True)
        request_path = job_dir / "request.json"
        request_path.write_text(json.dumps({"kind": "bench", "payload": {}}))

        def failed_check(_settings: aaa.Settings, path: Path, _payload: dict) -> None:
            aaa._write_json(path / "outcome.json", {"disarmed_confirmed": False})
            raise RuntimeError("probe unavailable")

        with patch.object(aaa.Settings, "from_env", return_value=self.settings), patch.object(
            aaa, "check_onboard", side_effect=failed_check
        ):
            with self.assertRaisesRegex(RuntimeError, "probe unavailable"):
                aaa.run_job(request_path)
        status = json.loads((job_dir / "status.json").read_text())
        self.assertEqual(status["state"], "failed")
        self.assertEqual(status["outcome"], {"disarmed_confirmed": False})

    def test_active_aaa_job_has_exclusive_hardware_access(self) -> None:
        job_dir = self.settings.jobs / ("a" * 32)
        job_dir.mkdir(parents=True)
        request = job_dir / "request.json"
        request.write_text(json.dumps({"kind": "prepare", "payload": {}}))
        self.hardware_state.mkdir()
        with (self.hardware_state / "hardware.lock").open("a") as active:
            fcntl.flock(active, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with patch.object(aaa.Settings, "from_env", return_value=self.settings), patch.object(aaa, "prepare") as prepare:
                with self.assertRaisesRegex(RuntimeError, "physical AAA setup"):
                    aaa.run_job(request)
        prepare.assert_not_called()

    def test_flight_rejects_preparation_superseded_by_another_workspace(self) -> None:
        job_dir = self.settings.jobs / ("a" * 32)
        job_dir.mkdir(parents=True)
        request = job_dir / "request.json"
        prepared_id = "b" * 32
        request.write_text(json.dumps({"kind": "flight", "payload": {"prepare_job_id": prepared_id}}))
        self.hardware_state.mkdir()
        (self.hardware_state / "prepared.json").write_text(json.dumps({
            "job_id": prepared_id, "workspace": str(self.root / "other-workspace"),
        }))
        with patch.object(aaa.Settings, "from_env", return_value=self.settings), patch.object(aaa, "flight") as flight:
            with self.assertRaisesRegex(ValueError, "current AAA preparation job"):
                aaa.run_job(request)
        flight.assert_not_called()


if __name__ == "__main__":
    unittest.main()
