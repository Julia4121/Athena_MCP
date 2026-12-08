"""Failure and evidence checks for the host AAA wrapper, without hardware."""

from __future__ import annotations

import fcntl
import io
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, call, patch

import aaa_server
import aaa_workflow as aaa
from workspace import git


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
        self.enterContext(patch.object(aaa, "_fence_configuration", side_effect=self._fence))

    @staticmethod
    def _fence(_settings: aaa.Settings, profile: str) -> dict:
        return {"profile": profile, "takeoff_pose": [11.425, -0.053, 90] if profile == "alternative" else [0, 0, 0]}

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
            aaa._verified_simulation(self.settings, self.workspace / "src/new_sensor", sha, "/home/ws/agent/athena/simulation/run-1/result.json"),
            str(path),
        )
        result["source_revision_end"]["dirty"] = True
        path.write_text(json.dumps(result))
        with self.assertRaisesRegex(ValueError, "clean, published"):
            aaa._verified_simulation(self.settings, self.workspace / "src/new_sensor", sha, str(path))
        result["source_revision_end"]["dirty"] = False
        result["source_revision"]["dirty"] = True
        path.write_text(json.dumps(result))
        with self.assertRaisesRegex(ValueError, "clean, published"):
            aaa._verified_simulation(self.settings, self.workspace / "src/new_sensor", sha, str(path))

    def test_simulation_evidence_must_identify_the_dev_drone(self) -> None:
        path = self.simulation_path
        result = self._passing_simulation()
        sha = result["source_revision"]["sha"]
        for inputs in ({"drone_model": "x500"}, {}):
            with self.subTest(inputs=inputs):
                result["inputs"] = inputs
                path.write_text(json.dumps(result))
                with self.assertRaisesRegex(ValueError, "Dev drone"):
                    aaa._verified_simulation(self.settings, self.workspace / "src/new_sensor", sha, str(path))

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
                    aaa._verified_simulation(self.settings, self.workspace / "src/new_sensor", result["source_revision"]["sha"], str(path))

    def test_network_preflight_keeps_vicon_when_git_works(self) -> None:
        with patch.object(aaa, "_probe_pi", return_value=(aaa.VICON_PROFILES[0], None)) as probe, patch.object(
            aaa, "_pi_git_error", return_value=None,
        ):
            plan = aaa._onboard_network("platform-url", "feature-url")
        self.assertEqual(plan.address, aaa.AAA_PI)
        self.assertFalse(plan.needs_hotspot)
        probe.assert_called_once_with(aaa.AAA_PI, aaa.VICON_PROFILES)

    def test_network_preflight_distinguishes_ssh_and_git_failures(self) -> None:
        with patch.object(aaa, "_probe_pi", side_effect=[
            (aaa.VICON_PROFILES[0], None), (None, "SSH to hotspot timed out"),
        ]), patch.object(aaa, "_ssh", side_effect=RuntimeError("Network is unreachable")), patch.object(
            aaa, "_check_laptop_hotspot", side_effect=RuntimeError("USB adapter is missing"),
        ):
            with self.assertRaisesRegex(RuntimeError, r"(?s)platform Git access.*Network is unreachable.*USB adapter is missing"):
                aaa._onboard_network("platform-url", "feature-url")

    def test_deploy_onboard_does_not_queue_when_connectivity_preflight_fails(self) -> None:
        with patch.object(aaa_server.Settings, "from_env", return_value=self.settings), patch.object(
            aaa_server, "onboard_preflight", side_effect=RuntimeError("Pi SSH failed"),
        ), patch.object(aaa_server, "start_job") as start:
            with self.assertRaisesRegex(aaa_server.ToolError, "Pi SSH failed"):
                aaa_server.deploy_onboard("src/new_sensor", "new_sensor", "a" * 40, "b" * 40, "result.json", True)
        start.assert_not_called()

    def test_ground_setup_confirmation_is_required_before_queueing(self) -> None:
        with patch.object(aaa_server, "preflight_onboard") as preflight, patch.object(aaa_server, "start_job") as start:
            with self.assertRaisesRegex(aaa_server.ToolError, "fresh operator confirmation"):
                aaa_server.deploy_onboard("src/new_sensor", "new_sensor", "a" * 40, "b" * 40, "result.json")
            with self.assertRaisesRegex(aaa_server.ToolError, "fresh operator confirmation"):
                aaa_server.check_onboard("d" * 32, "test.launch.py")
        preflight.assert_not_called()
        start.assert_not_called()

    def test_either_ground_setup_can_queue_deployment_and_bench_check(self) -> None:
        for field in ("props_removed_confirmed", "protected_ground_setup_confirmed"):
            with self.subTest(field=field), patch.object(aaa_server, "preflight_onboard"), patch.object(
                aaa_server, "start_job",
            ) as start:
                aaa_server.deploy_onboard("src/new_sensor", "new_sensor", "a" * 40, "b" * 40, "result.json", **{field: True})
                aaa_server.check_onboard("d" * 32, "test.launch.py", **{field: True})
                self.assertEqual([args.args[0] for args in start.call_args_list], ["deploy", "check"])
                for job in start.call_args_list:
                    evidence = job.args[1]
                    self.assertIs(evidence["props_removed_confirmed"], field == "props_removed_confirmed")
                    self.assertIs(evidence["protected_ground_setup_confirmed"], field == "protected_ground_setup_confirmed")

    def test_worker_rejects_missing_or_non_boolean_ground_setup_confirmation(self) -> None:
        for worker in (aaa.deploy, aaa.check_onboard):
            for request in ({}, {"protected_ground_setup_confirmed": "true"}, {"props_removed_confirmed": 1}):
                with self.subTest(worker=worker.__name__, request=request):
                    with self.assertRaisesRegex(ValueError, "fresh operator confirmation"):
                        worker(self.settings, self.workspace, request)

    def test_handoff_times_out_with_rollback_pending(self) -> None:
        checkpoint = "/org/freedesktop/NetworkManager/Checkpoint/1"
        with patch.object(aaa, "_pi_network_command", return_value=checkpoint) as network, patch.object(
            aaa, "_probe_pi", return_value=(None, "SSH timed out"),
        ), patch.object(aaa.time, "monotonic", side_effect=[0, 1, 36]), patch.object(aaa.time, "sleep"):
            with self.assertRaisesRegex(RuntimeError, "NetworkManager will restore"):
                aaa._switch_pi_wifi(aaa.AAA_PI, aaa.HOTSPOT_PROFILE, aaa.HOTSPOT_PI, (aaa.HOTSPOT_PROFILE,))
        network.assert_called_once_with(aaa.AAA_PI, "switch", aaa.HOTSPOT_PROFILE, timeout=30)

    def _deploy_with_hotspot(
        self, hotspot_error: str | None, *, disarm_error: RuntimeError | None = None,
    ) -> tuple[dict | None, Mock]:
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
            "protected_ground_setup_confirmed": True,
        }
        steps = Mock()
        steps.run_logged.return_value = 0
        steps.switch.side_effect = ["hotspot-checkpoint", "vicon-checkpoint"]
        steps.git_error.return_value = hotspot_error
        if disarm_error:
            steps.disarmed.side_effect = [None, disarm_error]
        with patch.object(aaa, "_verified_simulation", return_value="/tmp/sim-result.json"), patch.object(
            aaa, "_manifest_url", return_value="git@github.com:Julia4121/new_sensor.git"
        ), patch.object(aaa, "feature_checkout", return_value=self.workspace / "src/new_sensor"), patch.object(
            aaa, "_require_clean_commit"
        ), patch.object(aaa, "git", side_effect=[
            "git@github.com:Julia4121/drone_platform.git", platform_sha + "\trefs/heads/main",
            "git@github.com:Julia4121/new_sensor.git", source_sha + "\trefs/heads/main",
        ]
        ), patch.object(aaa, "_onboard_network", return_value=aaa.OnboardNetwork(
            aaa.AAA_PI, aaa.VICON_PROFILES[0], True, "Vicon Git failed",
        )), patch.object(aaa, "_pi_git_error", steps.git_error), patch.object(
            aaa, "_switch_pi_wifi", steps.switch,
        ), patch.object(aaa, "_pi_network_command", steps.network), patch.object(
            aaa, "_pi_disarmed", steps.disarmed,
        ), patch.object(aaa, "_run", steps.run), patch.object(
            aaa, "_run_logged", steps.run_logged,
        ), patch.object(aaa, "_ssh", return_value=f"{platform_sha}\n{source_sha}\n/opt/ros/new_sensor"):
            if hotspot_error:
                with self.assertRaisesRegex(RuntimeError, r"(?s)Vicon Git failed.*Hotspot Git failed.*restore"):
                    aaa.deploy(self.settings, job_dir, request)
                return None, steps
            if disarm_error:
                with self.assertRaisesRegex(RuntimeError, "PX4 disarm is not confirmed"):
                    aaa.deploy(self.settings, job_dir, request)
                return None, steps
            return aaa.deploy(self.settings, job_dir, request), steps

    def test_deployment_switches_to_hotspot_then_restores_vicon_before_stopping_it(self) -> None:
        result, steps = self._deploy_with_hotspot(None)
        self.assertTrue(result["used_hotspot"])
        self.assertEqual(result["ground_setup"], {
            "props_removed_confirmed": False, "protected_ground_setup_confirmed": True,
        })
        vicon = aaa.VICON_PROFILES[0]
        hotspot_script = str(self.settings.platform / "scripts/networking/operator_network.sh")
        self.assertEqual(steps.mock_calls[:6], [
            call.disarmed(self.settings, aaa.AAA_PI),
            call.run([hotspot_script, "hotspot"], timeout=30),
            call.switch(aaa.AAA_PI, aaa.HOTSPOT_PROFILE, aaa.HOTSPOT_PI, (aaa.HOTSPOT_PROFILE,)),
            call.git_error(aaa.HOTSPOT_PI, "git@github.com:Julia4121/drone_platform.git", "git@github.com:Julia4121/new_sensor.git"),
            call.disarmed(self.settings, aaa.HOTSPOT_PI),
            call.network(aaa.HOTSPOT_PI, "finish", "hotspot-checkpoint"),
        ])
        self.assertIn("scripts/onboard/deploy.py ros", steps.run_logged.call_args.args[0][-1])
        self.assertEqual(steps.mock_calls[-3:], [
            call.switch(aaa.HOTSPOT_PI, vicon, aaa.AAA_PI, (vicon,)),
            call.network(aaa.AAA_PI, "finish", "vicon-checkpoint"),
            call.run([hotspot_script, "normal"], timeout=60),
        ])

    def test_failed_hotspot_git_check_leaves_rollback_pending_without_installing(self) -> None:
        _, steps = self._deploy_with_hotspot("Hotspot Git failed")
        steps.network.assert_not_called()
        steps.run_logged.assert_not_called()

    def test_protected_deploy_does_not_install_if_disarm_fails_after_switch(self) -> None:
        _, steps = self._deploy_with_hotspot(None, disarm_error=RuntimeError("PX4 disarm is not confirmed"))
        steps.network.assert_not_called()
        steps.run_logged.assert_not_called()

    def _flight_inputs(self, status: str = "passed", disarm_after: bool = True) -> tuple[Path, dict]:
        bringup = self.settings.jobs / ("p" * 32) / "atlas_bringup"
        (bringup / "config").mkdir(parents=True)
        manifest = bringup / "config/scenario_manifest.json"
        manifest.write_text(json.dumps({"recording_topics": [], "scenarios": [{
            "scenario_id": "test-hover", "feature_package": "new_sensor",
            "scenario_deadline_seconds": 90, "steps": [],
        }]}))
        manifest.with_name(aaa.FENCE_CONFIG_NAME).write_text(json.dumps(self._fence(self.settings, "alternative")))
        job_dir = self.workspace / "flight-job"
        job_dir.mkdir()
        request = {
            "deploy_job_id": "d" * 32,
            "check_job_id": "c" * 32,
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
        self.atlas_setup = bringup.parent / "atlas_install/setup.bash"
        self.atlas_setup.parent.mkdir()
        self.atlas_setup.write_text("")
        self.bringup_digest = aaa._bringup_digest(bringup)
        self.simulation_path.write_text(json.dumps(self._passing_simulation()))
        return job_dir, request

    def _mock_jobs(self, job_id: str, _settings: aaa.Settings) -> dict:
        if job_id == "d" * 32:
            return {"kind": "deploy", "state": "succeeded", "result": {
                "package_name": "new_sensor", "source_sha": "a" * 40,
                "simulation_result": str(self.simulation_path),
                "repository_path": "src/new_sensor", "checkout": str(self.workspace / "src/new_sensor"),
            }}
        if job_id == "c" * 32:
            return {"kind": "check", "state": "succeeded", "result": {
                "deploy_job_id": "d" * 32, "package_name": "new_sensor",
                "pi_launch_file": "test.launch.py", "pi_launch_arguments": ["scenario:=aaa"],
                "source_sha": "a" * 40,
            }}
        return {"kind": "prepare", "state": "succeeded", "result": {
            "run_id": "run-1", "manifest": str(self.manifest), "fence_profile": "alternative",
            "source_sha": "a" * 40, "scenario_id": "test-hover", "deploy_job_id": "d" * 32,
            "atlas_setup": str(self.atlas_setup), "bringup_digest": self.bringup_digest,
            "install_digest": aaa._bringup_digest(self.atlas_setup.parent),
        }}

    def _mock_runner(self, _command: list[str], _log: Path, *, timeout: int | None) -> int:
        self.assertIsNone(timeout)
        result_path = _log.parent / "flight/result.json"
        result_path.write_text(json.dumps(self.runner_result))
        return 0

    def test_pi_check_stops_launch_after_disarm(self) -> None:
        job_dir = self.workspace / "check-job"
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
        steps = Mock()
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_ssh", side_effect=lambda *_args, **_kwargs: next(replies)
        ), patch.object(aaa, "_pi_disarmed", steps.disarmed), patch.object(
            aaa, "_start_pi_launch", return_value=(123, "/tmp/test.log")
        ), patch.object(aaa, "_stop_pi_launch", steps.stop), patch.object(
            aaa.time, "sleep"
        ), patch.object(aaa, "_run", return_value=""):
            result = aaa.check_onboard(self.settings, job_dir, request)
        self.assertEqual(result["observed_topics"], ["/new_sensor/status", "/rosout"])
        self.assertTrue(result["disarmed_confirmed"])
        self.assertEqual(result["ground_setup"], {
            "props_removed_confirmed": True, "protected_ground_setup_confirmed": False,
        })
        self.assertEqual(steps.mock_calls, [
            call.disarmed(self.settings, aaa.AAA_PI),
            call.disarmed(self.settings, aaa.AAA_PI),
            call.stop(123),
            call.disarmed(self.settings, aaa.AAA_PI),
        ])

    def test_pi_check_keeps_launch_if_disarm_is_uncertain(self) -> None:
        job_dir = self.workspace / "check-job"
        job_dir.mkdir()
        request = {
            "deploy_job_id": "d" * 32, "pi_launch_file": "test.launch.py",
            "pi_launch_arguments": [], "expected_topics": [],
            "duration_seconds": 5, "protected_ground_setup_confirmed": True,
        }
        replies = iter(["a" * 40, "", "/rosout"])
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_ssh", side_effect=lambda *_args, **_kwargs: next(replies)
        ), patch.object(
            aaa, "_pi_disarmed", side_effect=[None, RuntimeError("status unavailable")]
        ), patch.object(aaa, "_start_pi_launch", return_value=(123, "/tmp/test.log")), patch.object(
            aaa, "_stop_pi_launch"
        ) as stop, patch.object(aaa.time, "sleep"):
            with self.assertRaisesRegex(RuntimeError, "Stay behind the protective boundary"):
                aaa.check_onboard(self.settings, job_dir, request)
        stop.assert_not_called()
        outcome = json.loads((job_dir / "outcome.json").read_text())
        self.assertFalse(outcome["disarmed_confirmed"])
        self.assertTrue(outcome["ground_setup"]["protected_ground_setup_confirmed"])

    def test_protected_bench_check_requires_disarm_after_shutdown(self) -> None:
        request = {
            "deploy_job_id": "d" * 32, "pi_launch_file": "test.launch.py", "protected_ground_setup_confirmed": True,
        }
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_ssh", side_effect=["a" * 40, "", "/rosout"],
        ), patch.object(
            aaa, "_pi_disarmed", side_effect=[None, None, RuntimeError("status unavailable")],
        ), patch.object(aaa, "_start_pi_launch", return_value=(123, "/tmp/test.log")), patch.object(
            aaa, "_stop_pi_launch",
        ) as stop, patch.object(aaa.time, "sleep"), patch.object(aaa, "_copy_pi_log"):
            with self.assertRaisesRegex(RuntimeError, "Stay behind the protective boundary"):
                aaa.check_onboard(self.settings, self.workspace, request)
        stop.assert_called_once_with(123)
        outcome = json.loads((self.workspace / "outcome.json").read_text())
        self.assertTrue(outcome["pi_launch_stopped"])
        self.assertFalse(outcome["disarmed_confirmed"])

    def test_protected_bench_check_does_not_launch_without_live_disarm(self) -> None:
        request = {
            "deploy_job_id": "d" * 32, "pi_launch_file": "test.launch.py", "protected_ground_setup_confirmed": True,
        }
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_ssh", return_value="a" * 40,
        ), patch.object(aaa, "_pi_disarmed", side_effect=RuntimeError("PX4 disarm is not confirmed")), patch.object(
            aaa, "_start_pi_launch",
        ) as launch:
            with self.assertRaisesRegex(RuntimeError, "PX4 disarm is not confirmed"):
                aaa.check_onboard(self.settings, self.workspace, request)
        launch.assert_not_called()

    def test_flight_reuses_checked_launch_and_stops_after_disarm(self) -> None:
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
        self.assertEqual(result["fence_profile"], "alternative")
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

    def test_flight_rejects_launch_inputs_that_differ_from_check(self) -> None:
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
            with self.assertRaisesRegex(ValueError, "bringup or scenario changed"):
                aaa.flight(self.settings, job_dir, request)

    def test_prepare_stages_only_the_committed_feature_scenario(self) -> None:
        feature = self.workspace / "src/new_sensor"
        scenario = feature / "athena/aaa/test-hover"
        scenario.mkdir(parents=True)
        (scenario / "manifest.json").write_text(json.dumps({"recording_topics": [], "scenarios": [{
            "scenario_id": "test-hover", "feature_package": "new_sensor", "scenario_deadline_seconds": 90, "steps": [],
        }]}))
        (scenario / "scenario.py").write_text("def run(context, scenario):\n    return None\n")
        git(feature, "init", "--quiet")
        git(feature, "add", ".")
        git(feature, "-c", "user.name=Athena Test", "-c", "user.email=athena@example.invalid", "commit", "-qm", "Scenario")
        sha = git(feature, "rev-parse", "HEAD")
        request = {"deploy_job_id": "d" * 32, "scenario_id": "test-hover", "fence_profile": "alternative"}
        deploy = {"kind": "deploy", "state": "succeeded", "result": {
            "checkout": str(feature), "source_sha": sha, "package_name": "new_sensor",
        }}
        job = self.settings.jobs / ("p" * 32)
        job.mkdir(parents=True)

        def build(_tool, arguments, *, dependencies):
            self.assertEqual(dependencies, "aaa")
            self.assertEqual(arguments["scaffold"], f"/home/ws/{job.relative_to(self.workspace)}/atlas_bringup")
            install = job / "atlas_install"
            install.mkdir()
            (install / "setup.bash").touch()
            return {"exit_code": 0, "timed_out": False, "log_path": "/home/ws/agent/athena/build.log"}

        with patch.object(aaa, "read_job", return_value=deploy), patch.object(aaa, "DevelopmentContainer") as runtime, patch.object(
            aaa, "_start_dashboard"
        ), patch.object(aaa, "_run_logged", return_value=0) as launcher, patch.object(
            aaa, "_start_staged_bridge", return_value=job / "bridge.log"
        ), patch.object(aaa, "urlopen", side_effect=lambda *_args, **_kwargs: io.BytesIO(b'{"connected": true}')) as connect:
            runtime.return_value.call.side_effect = build
            result = aaa.prepare(self.settings, job, "p" * 32, request)
        package = job / "atlas_bringup"
        self.assertEqual(launcher.call_args.args[0][-2:], ["--fence-profile", "alternative"])
        self.assertEqual([json.loads(call.args[0].data)["host"] for call in connect.call_args_list], ["localhost", "127.0.0.1"])
        self.assertEqual(result["fence_profile"], "alternative")
        self.assertEqual(result["takeoff_pose_vicon"], {"x_m": 11.425, "y_m": -0.053, "yaw_deg": 90})
        self.assertEqual(json.loads((package / "config" / aaa.FENCE_CONFIG_NAME).read_text()), self._fence(self.settings, "alternative"))
        self.assertEqual(result["source_sha"], sha)
        self.assertEqual(result["bringup_digest"], aaa._bringup_digest(package))
        self.assertEqual((package / "atlas_bringup/scenarios/test-hover.py").read_text(), (scenario / "scenario.py").read_text())
        self.assertFalse((self.workspace / "src/athena_01").exists())

    def test_flight_rejects_changed_platform_fence_before_starting_pi(self) -> None:
        job_dir, request = self._flight_inputs()
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_fence_configuration", return_value={"profile": "original"}
        ), patch.object(aaa, "_start_pi_launch") as start:
            with self.assertRaisesRegex(ValueError, "Platform fence differs"):
                aaa.flight(self.settings, job_dir, request)
        start.assert_not_called()

    def test_battery_recovery_reprepares_and_preserves_prior_attempt(self) -> None:
        job, request = self._flight_inputs()
        before = {"run_id": "run-1", "artifact_dir": str(job / "flight"),
                  "runner_result": {"status": "battery_change_required", "battery_percent": 12.0}}
        after = {"run_id": "run-1", "runner_result": {"status": "passed"}}
        with (
            patch.object(aaa, "flight", side_effect=[before, after]) as flight,
            patch.object(aaa, "read_job", side_effect=self._mock_jobs),
            patch.object(aaa, "_await_battery_change") as prompt,
            patch.object(aaa, "_wait_for_pi_disarm") as disarm,
            patch.object(aaa, "_prepare_platform") as prepare,
        ):
            result = aaa._flight_with_battery_recovery(self.settings, job, request)
        prompt.assert_called_once_with("run-1", 12.0)
        disarm.assert_called_once_with(self.settings)
        prepare.assert_called_once_with(self.settings, job / "resume-1", "run-1",
                                        self._fence(self.settings, "alternative"), self.atlas_setup)
        self.assertEqual(flight.call_args.args[1], job / "resume-1")
        self.assertEqual(result["battery_changes"], [{"battery_percent": 12.0, "artifact_dir": str(job / "flight")}])

    def test_portable_pass_requires_selected_profile_and_start_pose(self) -> None:
        scenario = {"scenario_id": "takeoff_land", "scenario_deadline_seconds": 90, "steps": [
            {"step_id": "up", "time_budget_seconds": 30, "maneuver": {"kind": "takeoff", "mode": "position", "altitude_up_m": 0.7}},
            {"step_id": "down", "time_budget_seconds": 30, "maneuver": {"kind": "land"}},
        ]}
        proof = {"status": "passed", "scenario_id": "takeoff_land", "maneuver_digest": aaa.portable_digest(scenario),
                 "completed_steps": ["down", "up"], "fence_profile": "alternative"}
        self.simulation_path.with_name(aaa.MANEUVER_PASS_NAME).write_text(json.dumps(proof))
        simulation = self._passing_simulation()
        simulation["inputs"].update(test_argv=["python3", "-m", "atlas_bringup.simulate_maneuvers", "manifest.json"],
                                    spawn_pose={"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0})
        self.simulation_path.write_text(json.dumps(simulation))
        with self.assertRaisesRegex(ValueError, "different AAA fence profile"):
            aaa._maneuver_pass(scenario, str(self.simulation_path), self._fence(self.settings, "original"))
        with self.assertRaisesRegex(ValueError, "start pose"):
            aaa._maneuver_pass(scenario, str(self.simulation_path), self._fence(self.settings, "alternative"))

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

    def test_dashboard_start_polls_until_configured(self) -> None:
        job_dir = self.workspace / "dashboard-job"
        job_dir.mkdir()
        replies: list = [OSError("refused"), {"configured": False}, ValueError("partial"), {"configured": True}]

        def get_json(_url: str, _timeout: int = 3) -> dict:
            reply = replies.pop(0)
            if isinstance(reply, Exception):
                raise reply
            return reply

        with patch.object(aaa, "_get_json", side_effect=get_json), patch.object(
            aaa.subprocess, "Popen"
        ) as start, patch.object(aaa.time, "sleep") as sleep:
            aaa._start_dashboard(self.settings, job_dir)
        start.assert_called_once()
        self.assertEqual(sleep.call_count, 2)
        self.assertEqual(replies, [])

    def test_failed_job_status_keeps_recovery_outcome(self) -> None:
        job_dir = self.workspace / "agent/athena/aaa/jobs" / ("a" * 32)
        job_dir.mkdir(parents=True)
        request_path = job_dir / "request.json"
        request_path.write_text(json.dumps({"kind": "check", "payload": {}, "workspace": str(self.workspace)}))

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
        request.write_text(json.dumps({"kind": "prepare", "payload": {}, "workspace": str(self.workspace)}))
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
        request.write_text(json.dumps({"kind": "flight", "payload": {"prepare_job_id": prepared_id}, "workspace": str(self.workspace)}))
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
