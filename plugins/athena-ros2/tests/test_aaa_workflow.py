"""Failure and evidence checks for the host AAA wrapper, without hardware."""

from __future__ import annotations

import ast
import base64
import fcntl
import hashlib
import io
import json
import shlex
import subprocess
import sys
import tarfile
import tempfile
import time
import unittest
from datetime import UTC, datetime
from pathlib import Path
from typing import ClassVar
from unittest.mock import Mock, call, patch

from mcp import Client, StdioServerParameters
from mcp_types import ElicitResult

from athena_ros2.aaa import server as aaa_server
from athena_ros2.aaa import workflow as aaa
from athena_ros2.paths import FEATURE_SUPERVISOR
from athena_ros2.runs import finalize, write_index
from athena_ros2.workspace import CONTAINER_PLATFORM, Pin, git
from ros_packages.atlas_bringup.atlas_bringup.scenario_plan import (
    scenario_pass,
    verify_scenario_pass,
)

PI_TEST_LOG = f"{aaa.PI_TEST_RUNS}/run-1-123456abcdef/new_sensor.log"


class GroundSetupCardTests(unittest.IsolatedAsyncioTestCase):
    async def test_stdio_card_requires_an_explicit_confirmation(self) -> None:
        server = StdioServerParameters(command=sys.executable, args=["-m", "athena_ros2.aaa.server"])
        checked = ElicitResult(action="accept", content={"confirmed": True})
        cases = (
            ("deployment", checked, True),
            ("bench check", checked, True),
            ("bench check", ElicitResult(action="accept", content={"confirmed": False}), False),
            ("bench check", ElicitResult(action="decline"), False),
            ("bench check", ElicitResult(action="cancel"), False),
        )
        prompts = []

        async def answer_card(_context, prompt):
            prompts.append(prompt)
            return answer

        for mode in ("2026-07-28", "legacy"):
            async with Client(server, mode=mode, elicitation_callback=answer_card, read_timeout_seconds=5) as client:
                for operation, answer, confirmed in cases:
                    with self.subTest(mode=mode, operation=operation, answer=answer):
                        prompts.clear()
                        result = await client.call_tool("confirm_ground_setup", {"operation": operation})
                        self.assertFalse(result.is_error, result.content)
                        self.assertEqual(result.structured_content, {"ground_setup_confirmed": confirmed})
                        self.assertEqual(len(prompts), 1)
                        prompt = prompts[0]
                        self.assertIn(operation, prompt.message)
                        self.assertIn("PX4 is disarmed", prompt.message)
                        self.assertIn("aircraft is grounded", prompt.message)
                        self.assertIn("all propellers removed", prompt.message)
                        self.assertIn("access to the aircraft side controlled", prompt.message)
                        self.assertEqual(prompt.requested_schema["required"], ["confirmed"])


class AAAWorkflowTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.workspace = self.root / "workspace"
        self.workspace.mkdir()
        self.settings = aaa.Settings(self.root / "platform", self.root / "atlas", self.workspace)
        self.vicon = {"object_name": "tas", "pose_topic": "/vicon/tas/tas", "source_topic": "/vicon/tas/tas"}
        self.enterContext(patch.object(aaa, "_configured_vicon", side_effect=lambda _settings: (
            self.vicon["object_name"], self.vicon["pose_topic"], f'/vicon/{self.vicon["object_name"]}/root',
        )))
        self.simulation_path = self.workspace / "agent/athena/simulation/run-1/result.json"
        self.simulation_path.parent.mkdir(parents=True)
        self.simulation_path.write_text(json.dumps(self._passing_simulation()))
        self._write_replay_pass({"status": "passed", "scenario_id": "test-hover"})
        self.hardware_state = self.root / "hardware"
        self.enterContext(patch.object(aaa, "_aaa_runtime_directory", return_value=self.hardware_state))
        self.enterContext(patch.object(aaa, "_fence_configuration", side_effect=self._fence))
        self.enterContext(patch.object(aaa, "aaa_vision_parameters", return_value=self.PX4_PROFILE))
        self.enterContext(patch.object(aaa, "groundstation_pins", return_value={
            aaa.VICON_BRIDGE_SOURCE: Pin("git@github.com:FireDrone-AG/px4_ros_bridge.git", self.BRIDGE),
        }))

    PX4_PROFILE: ClassVar[dict[str, int | float]] = {
        "EKF2_EV_CTRL": 11, "EKF2_HGT_REF": 3, "EKF2_GPS_CTRL": 0, "MPC_THR_HOVER": 0.31,
    }
    BRIDGE = "b" * 40
    WORLD = "a" * 64

    @staticmethod
    def _fence(_settings: aaa.Settings, profile: str, _regions=()) -> dict:
        return {"profile": profile, "takeoff_pose": [11.425, -0.053, 90] if profile == "alternative" else [0, 0, 0],
                "plan": {"geoFence": {"polygons": [{"inclusion": True, "polygon": [[1, 1], [2, 2], [0, 2]]}]}}}

    def _passing_simulation(self) -> dict:
        result = {
            "inputs": {
                "drone_model": "dev_drone", "test_kind": "flight", "aaa_scenario_id": "test-hover",
                "world_sdf": "/home/ws/worlds/aaa.sdf", "world_sha256": self.WORLD,
                "test_argv": ["python3", "-m", "atlas_bringup.simulate_scenario", "manifest.json",
                              "--fence-profile", "alternative"],
                "spawn_pose": {"x_m": 11.425, "y_m": -0.053, "z_m": 0.058, "yaw_rad": 1.5707963},
                "px4_parameters": {"COM_RC_IN_MODE": 1, **self.PX4_PROFILE},
                "application_launch": {
                    "package": "new_sensor", "file": "test.launch.py", "arguments": {"scenario": "aaa"},
                },
            },
            "atlas_startup": {"scenario_id": "test-hover", "passed": True},
            "simulated_vicon": {
                "topic": "/vicon/tas/tas", "px4_external_vision": True,
                "px4_bridge": {"package": "px4_ros_bridge", "revision": AAAWorkflowTests.BRIDGE},
            },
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
            "artifacts": {"workspace_install": "/home/ws/agent/athena/simulation/run-1/workspace_install"},
            "source_revision": {
                "repository_path": "/home/ws/src/new_sensor",
                "sha": "a" * 40,
                "dirty": False,
            },
        }
        result["source_revision_end"] = result["source_revision"].copy()
        return result

    def _write_replay_pass(self, proof: dict) -> None:
        if "fence_profile" in proof:
            proof = {"fence": self._fence(self.settings, proof["fence_profile"]), "world_sha256": self.WORLD, **proof}
        self.simulation_path.with_name(aaa.SCENARIO_PASS_NAME).write_text(json.dumps(proof))

    def _deployed_evidence(self) -> dict:
        """The simulation fields a deploy job records for the current result file."""

        data = self.simulation_path.read_bytes()
        launch = json.loads(data)["inputs"]["application_launch"]
        return {
            "simulation_evidence": {
                "path": str(self.simulation_path), "sha256": hashlib.sha256(data).hexdigest(),
                "scenario_id": "test-hover", "launch_file": launch["file"], "launch_arguments": launch["arguments"],
            },
            "pi_launch_arguments": [f"{name}:={value}" for name, value in launch["arguments"].items()],
        }

    def test_simulation_evidence_must_match_clean_deployed_commit(self) -> None:
        path = self.simulation_path
        result = self._passing_simulation()
        sha = result["source_revision"]["sha"]
        path.write_text(json.dumps(result))
        self.assertEqual(
            aaa._verified_simulation(
                self.settings, self.workspace / "src/new_sensor", sha,
                "/home/ws/agent/athena/simulation/run-1/result.json", package="new_sensor",
            ).path,
            str(path),
        )
        result["source_revision_end"]["dirty"] = True
        path.write_text(json.dumps(result))
        with self.assertRaisesRegex(ValueError, "clean, published"):
            aaa._verified_simulation(self.settings, self.workspace / "src/new_sensor", sha, str(path), package="new_sensor")
        result["source_revision_end"]["dirty"] = False
        result["source_revision"]["dirty"] = True
        path.write_text(json.dumps(result))
        with self.assertRaisesRegex(ValueError, "clean, published"):
            aaa._verified_simulation(self.settings, self.workspace / "src/new_sensor", sha, str(path), package="new_sensor")

    def test_simulation_evidence_requires_a_clean_workspace_install(self) -> None:
        result = self._passing_simulation()
        result["artifacts"] = {"application_install": "/home/ws/agent/athena/simulation/run-1/application_install"}
        self.simulation_path.write_text(json.dumps(result))
        with self.assertRaisesRegex(ValueError, "clean workspace install"):
            aaa._verified_simulation(self.settings, self.workspace / "src/new_sensor", "a" * 40,
                                     str(self.simulation_path), package="new_sensor")

    def test_simulation_evidence_must_identify_the_dev_drone(self) -> None:
        path = self.simulation_path
        result = self._passing_simulation()
        sha = result["source_revision"]["sha"]
        for inputs in ({"drone_model": "x500"}, {}):
            with self.subTest(inputs=inputs):
                result["inputs"] = inputs
                path.write_text(json.dumps(result))
                with self.assertRaisesRegex(ValueError, "Dev drone"):
                    aaa._verified_simulation(self.settings, self.workspace / "src/new_sensor", sha, str(path), package="new_sensor")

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
                    aaa._verified_simulation(
                        self.settings, self.workspace / "src/new_sensor", result["source_revision"]["sha"],
                        str(path), package="new_sensor",
                    )

    def test_simulation_evidence_requires_the_scenario_startup_and_launch(self) -> None:
        for field, message in (
            ("aaa_scenario_id", "simulation aaa_scenario_id"), ("atlas_startup", "passing Atlas startup"),
            ("application_launch", "installed launch"),
        ):
            with self.subTest(field=field):
                result = self._passing_simulation()
                (result if field == "atlas_startup" else result["inputs"]).pop(field)
                self.simulation_path.write_text(json.dumps(result))
                with self.assertRaisesRegex(ValueError, message):
                    aaa._verified_simulation(
                        self.settings, self.workspace / "src/new_sensor", "a" * 40, str(self.simulation_path),
                        package="new_sensor",
                    )

    def test_pi_launch_only_allows_agreed_environment_differences(self) -> None:
        evidence = aaa.SimulationEvidence("/tmp/result.json", "hash", "test-hover", "test.launch.py", {
            "scenario": "hover", "use_sim_time": "true",
        })
        request = {
            "scenario_id": "test-hover", "pi_launch_file": "test.launch.py",
            "pi_launch_arguments": ["use_sim_time:=false", "scenario:=hover"],
        }
        with self.assertRaisesRegex(ValueError, "differ from simulation: use_sim_time"):
            aaa._planned_pi_launch(evidence, request)
        request["environment_launch_arguments"] = ["use_sim_time"]
        self.assertEqual(aaa._planned_pi_launch(evidence, request), request["pi_launch_arguments"])
        with self.assertRaisesRegex(ValueError, "scenario differs"):
            aaa._planned_pi_launch(evidence, request | {"scenario_id": "other"})

    def test_pi_launch_refuses_simulation_time(self) -> None:
        evidence = aaa.SimulationEvidence("/tmp/result.json", "hash", "test-hover", "test.launch.py", {
            "scenario": "hover", "use_sim_time": "True",
        })
        # By default the Pi gets the replay's arguments, including Gazebo's simulation time.
        for request in (
            {"scenario_id": "test-hover"},
            {"pi_launch_arguments": ["use_sim_time:=True", "scenario:=hover"],
             "environment_launch_arguments": ["use_sim_time"]},
        ):
            with self.subTest(request=request), self.assertRaisesRegex(ValueError, "nothing publishes /clock on the Pi"):
                aaa._planned_pi_launch(evidence, request)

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

    def test_deploy_onboard_does_not_queue_without_a_matching_preflight(self) -> None:
        with patch.object(aaa_server.Settings, "for_workspace", return_value=self.settings), patch.object(
            aaa_server, "start_job",
        ) as start:
            with self.assertRaisesRegex(aaa_server.ToolError, "Unknown deployment preflight"):
                aaa_server.deploy_onboard(
                    "src/new_sensor", "new_sensor", "a" * 40, "b" * 40, "result.json", "f" * 32,
                    world_sha256=self.WORLD, project_dir=str(self.workspace), ground_setup_confirmed=True,
                )
        start.assert_not_called()

    def test_full_preflight_uses_published_worktree_and_validates_before_queueing(self) -> None:
        def publish(checkout: Path) -> tuple[Path, str]:
            origin = self.root / f"{checkout.name}.git"
            origin.mkdir()
            git(origin, "init", "--bare", "--quiet")
            git(checkout, "init", "--quiet", "--initial-branch=main")
            git(checkout, "add", ".")
            git(checkout, "-c", "user.name=Athena Test", "-c", "user.email=test@example.invalid",
                "commit", "--quiet", "-m", "Publish fixture")
            git(checkout, "remote", "add", "origin", str(origin))
            git(checkout, "push", "--quiet", "origin", "main")
            return origin, git(checkout, "rev-parse", "HEAD")

        checkout = self.workspace / "src/new_sensor"
        checkout.mkdir(parents=True)
        (checkout / "package.xml").write_text("<package><name>new_sensor</name></package>")
        scenario = {"scenario_id": "test-hover", "feature_package": "new_sensor", "scenario_deadline_seconds": 90,
                    "steps": []}
        scenario_source = "def run(context, scenario):\n    return None\n"
        manifest = checkout / "athena/aaa/test-hover/manifest.json"
        manifest.parent.mkdir(parents=True)
        manifest.write_text(json.dumps({"recording_topics": [], "scenarios": [scenario]}))
        manifest.with_name("scenario.py").write_text(scenario_source)
        self._write_replay_pass(scenario_pass(scenario, scenario_source, "alternative"))
        feature_origin, source_sha = publish(checkout)
        manifests = self.settings.platform / "manifests"
        manifests.mkdir(parents=True)
        pins = {"repositories": {"src/new_sensor": {"type": "git", "url": str(feature_origin), "version": source_sha}}}
        for manifest in ("onboard.repos", "development.repos"):
            (manifests / manifest).write_text(json.dumps(pins))
        _, platform_sha = publish(self.settings.platform)
        (manifests / "onboard.repos").write_text("local changes")
        (self.settings.platform / "local.txt").write_text("keep this too")
        evidence = self._passing_simulation()
        evidence["source_revision"]["sha"] = evidence["source_revision_end"]["sha"] = source_sha
        self.simulation_path.write_text(json.dumps(evidence))
        request = {
            "repository_path": "src/new_sensor", "package_name": "new_sensor", "source_sha": source_sha,
            "platform_sha": platform_sha, "simulation_result_path": str(self.simulation_path), "world_sha256": self.WORLD,
            "project_dir": str(self.workspace),
        }
        with (
            patch.object(aaa_server.Settings, "for_workspace", return_value=self.settings),
            patch.object(aaa, "_onboard_network", return_value=aaa.OnboardNetwork(aaa.AAA_PI, aaa.VICON_PROFILES[0])) as network,
            patch.object(aaa, "_ssh", return_value="") as ssh,
            patch.object(aaa_server, "start_job") as start,
        ):
            with self.assertRaisesRegex(aaa_server.ToolError, "different Gazebo world"):
                aaa_server.preflight_onboard(**(request | {"world_sha256": "b" * 64}))
            changed_scenario = {**scenario, "scenario_deadline_seconds": 120}
            self._write_replay_pass(scenario_pass(changed_scenario, scenario_source, "alternative"))
            with self.assertRaisesRegex(aaa_server.ToolError, "No complete simulation pass"):
                aaa_server.preflight_onboard(**request)
            network.assert_not_called()
            self._write_replay_pass(scenario_pass(scenario, scenario_source, "alternative"))
            result = aaa_server.preflight_onboard(**request)
            worktree = Path(result["platform_worktree"])
            self.assertEqual(git(worktree, "rev-parse", "HEAD"), platform_sha)
            self.assertEqual(json.loads((worktree / "manifests/onboard.repos").read_text()), pins)
            self.assertEqual((manifests / "onboard.repos").read_text(), "local changes")
            self.assertTrue((self.settings.platform / "local.txt").is_file())
            self.assertFalse((worktree / "local.txt").exists())
            self.assertEqual(aaa._deployment_worktree(self.settings, platform_sha), worktree)
            ssh.assert_called_once()
            start.assert_not_called()
            with self.assertRaisesRegex(aaa_server.ToolError, "fresh operator confirmation"):
                aaa_server.deploy_onboard(**request, preflight_id=result["preflight_id"])
            with self.assertRaisesRegex(aaa_server.ToolError, "Deployment inputs changed"):
                aaa_server.deploy_onboard(
                    **(request | {"package_name": "another_package"}),
                    preflight_id=result["preflight_id"], ground_setup_confirmed=True,
                )
            start.assert_not_called()
            aaa_server.deploy_onboard(**request, preflight_id=result["preflight_id"], ground_setup_confirmed=True)
            start.assert_called_once()
            network.assert_called_once()
            worker_request = start.call_args.args[1]
            preflight = aaa.require_deployment_preflight(self.settings, result["preflight_id"], worker_request)
            with patch.object(aaa, "_manifest_url") as pins, patch.object(aaa, "_verified_simulation") as verify:
                validated = aaa._validate_deployment(self.settings, worker_request, preflight)
            pins.assert_not_called()
            verify.assert_not_called()
            self.assertEqual(validated.simulation.scenario_id, "test-hover")
            proof_path = self.simulation_path.with_name(aaa.SCENARIO_PASS_NAME)
            proof_bytes = proof_path.read_bytes()
            proof_path.write_bytes(proof_bytes + b"\n")
            with self.assertRaisesRegex(ValueError, "replay proof changed"):
                aaa._validate_deployment(self.settings, worker_request, preflight)
            proof_path.write_bytes(proof_bytes)
            # A preflight never expires, so deployment re-checks that the commits are still on main.
            moved = git(
                feature_origin, "-c", "user.name=Athena Test", "-c", "user.email=test@example.invalid",
                "commit-tree", f"{source_sha}^{{tree}}", "-p", source_sha, "-m", "Move main",
            )
            git(feature_origin, "update-ref", "refs/heads/main", moved)
            with self.assertRaisesRegex(ValueError, "Publish the feature main commit"):
                aaa._validate_deployment(self.settings, worker_request, preflight)
            git(feature_origin, "update-ref", "refs/heads/main", source_sha)
            evidence["test_exit_code"] = 1
            self.simulation_path.write_text(json.dumps(evidence))
            with self.assertRaisesRegex(ValueError, "simulation result changed"):
                aaa._validate_deployment(self.settings, worker_request, preflight)
            with self.assertRaisesRegex(aaa_server.ToolError, "Simulation did not pass"):
                aaa_server.preflight_onboard(**request)
            network.assert_called_once()

    def test_full_preflight_reports_dirty_pi_before_storing_a_plan(self) -> None:
        validated = aaa.ValidatedDeployment(
            self.settings.platform, self.workspace, "platform", "feature",
            aaa.SimulationEvidence("result.json", "hash", "test-hover", "test.launch.py", {}), [],
        )
        with (
            patch.object(aaa, "_validate_deployment", return_value=validated),
            patch.object(aaa, "_network_preflight", return_value={"pi_address": aaa.AAA_PI}),
            patch.object(aaa, "_ssh", return_value=" M scripts/onboard/deploy.py"),
        ):
            with self.assertRaisesRegex(ValueError, "Pi platform checkout has local changes"):
                aaa.preflight_deployment(self.settings, {})
        self.assertFalse((self.settings.jobs.parent / "preflights").exists())

    def test_ground_setup_confirmation_is_required_before_queueing(self) -> None:
        with patch.object(aaa_server, "require_deployment_preflight") as preflight, patch.object(
            aaa_server, "start_job",
        ) as start:
            with self.assertRaisesRegex(aaa_server.ToolError, "fresh operator confirmation"):
                aaa_server.deploy_onboard("src/new_sensor", "new_sensor", "a" * 40, "b" * 40, "result.json", "f" * 32,
                                          world_sha256=self.WORLD, project_dir=str(self.workspace))
            with self.assertRaisesRegex(aaa_server.ToolError, "fresh operator confirmation"):
                aaa_server.check_onboard("d" * 32, project_dir=str(self.workspace))
        preflight.assert_not_called()
        start.assert_not_called()

    def test_dashboard_bridge_uses_the_parent_checkout_paths(self) -> None:
        for marker in (self.settings.platform / "scripts/aaa_launching/drone_in_AAA_launch",
                       self.settings.atlas / "scripts/startup_atlas_dashboard.py"):
            marker.parent.mkdir(parents=True)
            marker.touch()
        (self.workspace / "athena.toml").write_text('[paths]\nplatform_root = "different-checkout"\n')
        job_dir = self.root / "job with spaces"
        job_dir.mkdir()
        atlas_setup = job_dir / "install/setup.bash"

        def launcher(command, _log, *, timeout, env):
            callback = command[command.index("--connect-dashboard-bridge"):]
            with patch.object(sys, "argv", ["athena_ros2.aaa.workflow", *callback]):
                aaa.main()
            Path(env["ATHENA_VICON_SELECTION_FILE"]).write_text(json.dumps(self.vicon))
            return 0

        with patch.object(aaa, "_run_logged", side_effect=launcher), patch.object(
            aaa, "_start_dashboard",
        ), patch.object(aaa, "_get_json"), patch.object(aaa, "_connect_dashboard_bridge") as connect:
            aaa._prepare_platform(self.settings, job_dir, "run-1", {"profile": "original"}, atlas_setup)

        connect.assert_called_once_with(self.settings, job_dir, atlas_setup, self.vicon["pose_topic"])

    def test_deploy_and_bench_check_queue_after_ground_setup_confirmation(self) -> None:
        with patch.object(aaa_server.Settings, "for_workspace", return_value=self.settings), patch.object(
            aaa_server, "require_deployment_preflight",
        ), patch.object(aaa_server, "start_job") as start:
            aaa_server.deploy_onboard(
                "src/new_sensor", "new_sensor", "a" * 40, "b" * 40, "result.json", "f" * 32,
                world_sha256=self.WORLD, project_dir=str(self.workspace), ground_setup_confirmed=True,
            )
            aaa_server.check_onboard("d" * 32, project_dir=str(self.workspace), ground_setup_confirmed=True)
        self.assertEqual([job.args[0] for job in start.call_args_list], ["deploy", "check"])
        for job in start.call_args_list:
            self.assertIs(job.args[1]["ground_setup_confirmed"], True)

    def test_worker_rejects_missing_or_non_boolean_ground_setup_confirmation(self) -> None:
        for worker in (aaa.deploy, aaa.check_onboard):
            for request in (
                {}, {"protected_ground_setup_confirmed": True}, {"props_removed_confirmed": True},
                {"ground_setup_confirmed": "true"},
            ):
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
        network.assert_called_once_with(aaa.AAA_PI, "switch", aaa.HOTSPOT_PROFILE, timeout=45)

    def test_wifi_profile_requires_completed_activation(self) -> None:
        profile = aaa.VICON_PROFILES[0]
        with patch.object(aaa, "_ssh", side_effect=[f"70 (connecting)\n{profile}", f"100 (connected)\n{profile}"]):
            with self.assertRaisesRegex(RuntimeError, "Wi-Fi is not active yet"):
                aaa._pi_wifi_profile(aaa.AAA_PI)
            self.assertEqual(aaa._pi_wifi_profile(aaa.AAA_PI), profile)

    def test_vicon_readiness_retries_stale_settings_and_resets_after_ssh_loss(self) -> None:
        profile = aaa.VICON_PROFILES[0]
        with patch.object(aaa, "_probe_pi", side_effect=[
            (profile, None), (profile, None), (None, "SSH timed out"), (profile, None), (profile, None),
        ]) as probe, patch.object(aaa, "_ssh", side_effect=[
            RuntimeError("Vicon settings are stale"), "", "", "", "",
        ]) as ssh, patch.object(aaa.time, "monotonic", return_value=0), patch.object(aaa.time, "sleep"):
            aaa._wait_for_vicon((profile,))
        self.assertEqual(probe.call_count, 5)
        self.assertEqual(ssh.call_count, 5)
        self.assertIn("fastdds_vicon.xml", ssh.call_args_list[-2].args[1])
        self.assertIn("QGC_HOST=192.168.200.178", ssh.call_args_list[-2].args[1])
        self.assertIn("/fmu/out/sensor_combined --once", ssh.call_args.args[1])

    def test_vicon_settings_alone_do_not_pass_without_a_live_px4_sample(self) -> None:
        profile = aaa.VICON_PROFILES[0]
        with (
            patch.object(aaa, "_probe_pi", return_value=(profile, None)),
            patch.object(aaa, "_ssh", side_effect=["", "", RuntimeError("No ROS messages")]),
            patch.object(aaa.time, "monotonic", side_effect=[0, 1, 4, 120]),
            patch.object(aaa.time, "sleep"),
        ):
            with self.assertRaisesRegex(RuntimeError, "no live PX4 ROS sample"):
                aaa._wait_for_vicon((profile,))

    def test_vicon_readiness_times_out_if_ros_settings_stay_stale(self) -> None:
        profile = aaa.VICON_PROFILES[0]
        with patch.object(aaa, "_probe_pi", return_value=(profile, None)), patch.object(
            aaa, "_ssh", side_effect=RuntimeError("Vicon settings are stale"),
        ), patch.object(aaa.time, "monotonic", side_effect=[0, 1, 120]), patch.object(aaa.time, "sleep"):
            with self.assertRaisesRegex(RuntimeError, "Vicon settings are stale"):
                aaa._wait_for_vicon((profile,))

    def _deploy_with_hotspot(
        self, hotspot_error: str | None, *, disarm_error: RuntimeError | None = None,
        restoration_error: RuntimeError | None = None,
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
            "ground_setup_confirmed": True,
        }
        steps = Mock()
        steps.run_logged.return_value = 0
        steps.switch.side_effect = ["hotspot-checkpoint", "vicon-checkpoint"]
        steps.git_error.return_value = hotspot_error
        steps.wait_for_vicon.side_effect = restoration_error
        if disarm_error:
            steps.disarmed.side_effect = [None, disarm_error]
        validated = aaa.ValidatedDeployment(
            self.settings.platform, self.workspace / "src/new_sensor",
            "git@github.com:Julia4121/drone_platform.git", "git@github.com:Julia4121/new_sensor.git",
            aaa.SimulationEvidence("/tmp/sim-result.json", "hash", "test-hover", "test.launch.py", {}), [],
        )
        with patch.object(aaa, "require_deployment_preflight"), patch.object(
            aaa, "_validate_deployment", return_value=validated,
        ), patch.object(aaa, "_onboard_network", return_value=aaa.OnboardNetwork(
            aaa.AAA_PI, aaa.VICON_PROFILES[0], True, "Vicon Git failed",
        )), patch.object(aaa, "_pi_git_error", steps.git_error), patch.object(
            aaa, "_switch_pi_wifi", steps.switch,
        ), patch.object(aaa, "_pi_network_command", steps.network), patch.object(
            aaa, "_pi_disarmed", steps.disarmed,
        ), patch.object(aaa, "_run", steps.run), patch.object(
            aaa, "_run_logged", steps.run_logged,
        ), patch.object(aaa, "_ssh", return_value=f"{platform_sha}\n{source_sha}\n/opt/ros/new_sensor"), patch.object(
            aaa, "_wait_for_vicon", steps.wait_for_vicon,
        ):
            if hotspot_error:
                with self.assertRaisesRegex(RuntimeError, r"(?s)Vicon Git failed.*Hotspot Git failed.*restore"):
                    aaa.deploy(self.settings, job_dir, request)
                return None, steps
            if disarm_error:
                with self.assertRaisesRegex(RuntimeError, "PX4 disarm is not confirmed"):
                    aaa.deploy(self.settings, job_dir, request)
                return None, steps
            if restoration_error:
                with self.assertRaisesRegex(RuntimeError, "Network restoration failed.*Vicon settings are stale"):
                    aaa.deploy(self.settings, job_dir, request)
                return None, steps
            return aaa.deploy(self.settings, job_dir, request), steps

    def test_deployment_switches_to_hotspot_then_restores_vicon_before_stopping_it(self) -> None:
        result, steps = self._deploy_with_hotspot(None)
        self.assertTrue(result["used_hotspot"])
        self.assertEqual(result["ground_setup"], {"ground_setup_confirmed": True})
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
        self.assertEqual(steps.mock_calls[-4:], [
            call.switch(aaa.HOTSPOT_PI, vicon, aaa.AAA_PI, (vicon,)),
            call.network(aaa.AAA_PI, "finish", "vicon-checkpoint"),
            call.run([hotspot_script, "normal"], timeout=60),
            call.wait_for_vicon((vicon,)),
        ])

    def test_deployment_fails_if_vicon_settings_do_not_recover(self) -> None:
        _, steps = self._deploy_with_hotspot(None, restoration_error=RuntimeError("Vicon settings are stale"))
        steps.wait_for_vicon.assert_called_once_with((aaa.VICON_PROFILES[0],))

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
            "scenario_deadline_seconds": 90, "steps": [
                {"step_id": "up", "time_budget_seconds": 20,
                 "maneuver": {"kind": "takeoff", "mode": "position", "altitude_up_m": 1}},
                {"step_id": "across", "time_budget_seconds": 20, "maneuver": {
                    "kind": "goto", "mode": "position", "forward_m": 3, "right_m": 1,
                    "altitude_up_m": 1, "speed_mps": 0.5, "tolerance_m": 0.2, "settling_seconds": 1,
                }},
                {"step_id": "down", "time_budget_seconds": 30, "maneuver": {"kind": "land"}},
            ],
        }]}))
        manifest.with_name(aaa.FENCE_CONFIG_NAME).write_text(json.dumps(self._fence(self.settings, "alternative")))
        job_dir = self.workspace / "flight-job"
        job_dir.mkdir()
        request = {"check_job_id": "c" * 32, "prepare_job_id": "p" * 32}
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
        simulation = self._passing_simulation()
        simulation["world_layout"] = {"objects": [
            {"name": "box", "position_m": [2.0, -0.5, 0.25], "size_m": [0.7, 0.6, 0.5], "rotation_deg": [0, 0, 90]},
            {"name": "marker", "position_m": [4.0, 0.0, 1.0], "size_m": None, "rotation_deg": [0, 90, 0]},
        ]}
        self.simulation_path.write_text(json.dumps(simulation))
        self.layout_post = self.enterContext(patch.object(
            aaa, "urlopen", side_effect=lambda *_args, **_kwargs: io.BytesIO(b'{"accepted": true}'),
        ))
        self.layout_status = self.enterContext(patch.object(
            aaa, "_get_json", side_effect=lambda *_: {**self._layout_prompt(), "answer": "Layout matches"},
        ))
        return job_dir, request

    def _layout_prompt(self) -> dict:
        return json.loads(self.layout_post.call_args.args[0].data)

    def _mock_jobs(self, job_id: str, _settings: aaa.Settings) -> dict:
        if job_id == "d" * 32:
            return {"kind": "deploy", "state": "succeeded", "result": {
                "package_name": "new_sensor", "source_sha": "a" * 40,
                "simulation_result": str(self.simulation_path),
                "repository_path": "src/new_sensor", "checkout": str(self.workspace / "src/new_sensor"),
                **self._deployed_evidence(),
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
            "atlas_flight_code_digest": aaa.atlas_flight_code_digest(),
            "install_digest": aaa._bringup_digest(self.atlas_setup.parent),
            "vicon": self.vicon.copy(),
        }}

    def _mock_runner(self, _command: list[str], _log: Path, *, timeout: int | None) -> int:
        self.assertIsNone(timeout)
        result_path = _log.parent / "flight/result.json"
        result_path.write_text(json.dumps(self.runner_result))
        return 0

    def test_pi_launch_runs_the_feature_under_athena_supervisor_in_the_run_folder(self) -> None:
        run_folders = set()
        for launch_file in ("demo.launch.py", "demo.launch.xml", "demo.launch.yaml"):
            with self.subTest(launch_file=launch_file), patch.object(aaa, "_ssh", return_value="123") as ssh:
                pid, log = aaa._start_pi_launch(
                    "run-1", "new_sensor", launch_file, ["label:=flight demo"], arm_watch=aaa.ARM_WATCH_WITHOUT_ATLAS,
                )
                self.assertEqual(pid, 123)
                self.assertRegex(log, r"^/home/pi/drone-platform/test-runs/run-1-[0-9a-f]{12}/new_sensor\.log$")
                run_folders.add(Path(log).parent)
                supervisor = str(Path(log).with_name("feature_supervisor.py"))
                remote_command = shlex.split(ssh.call_args.args[1])
                ros_command = shlex.split(remote_command[remote_command.index("-lc") + 1])
                # The feature's own launch, without remaps, under the supervisor, which kills it on
                # an arm while no Atlas session is attached.
                self.assertEqual(ros_command[ros_command.index("exec") + 1:], [
                    "python3", supervisor, "--kill-on-arm-without-atlas", "--",
                    "ros2", "launch", "new_sensor", launch_file, "label:=flight demo",
                ])
                # The supervisor travels inside the command, byte for byte.
                encoded = remote_command[remote_command.index("echo") + 1]
                self.assertEqual(base64.b64decode(encoded), FEATURE_SUPERVISOR.read_bytes())
                self.assertEqual(remote_command[remote_command.index("base64") + 2], f">{supervisor}")
        self.assertEqual(len(run_folders), 3)

    def test_the_grounded_check_launch_kills_the_feature_if_px4_arms(self) -> None:
        with patch.object(aaa, "_ssh", return_value="123") as ssh:
            _, log = aaa._start_pi_launch("run-1", "new_sensor", "demo.launch.py", [], arm_watch=aaa.ARM_WATCH_ALWAYS)
        remote_command = shlex.split(ssh.call_args.args[1])
        ros_command = shlex.split(remote_command[remote_command.index("-lc") + 1])
        self.assertEqual(ros_command[ros_command.index("exec") + 1:], [
            "python3", str(Path(log).with_name("feature_supervisor.py")), "--kill-on-arm",
            "--ready-file", str(Path(log).with_name(aaa.BENCH_READY_FILE)), "--",
            "ros2", "launch", "new_sensor", "demo.launch.py",
        ])

    def test_pi_stop_requires_a_successful_process_check_over_ssh(self) -> None:
        with patch.object(aaa, "_ssh", side_effect=["123\n456", "", RuntimeError("SSH unavailable")]):
            with self.assertRaisesRegex(RuntimeError, "SSH unavailable"):
                aaa._stop_pi_launch(123)
        with patch.object(aaa, "_ssh", side_effect=["123\n456", "", "456"]) as ssh:
            aaa._stop_pi_launch(123)
        self.assertEqual(ssh.call_args_list, [
            call(aaa.AAA_PI, "ps -eo pgid=", timeout=5),
            call(aaa.AAA_PI, "kill -INT -- -123"),
            call(aaa.AAA_PI, "ps -eo pgid=", timeout=5),
        ])

    def test_pi_run_cleanup_rejects_paths_outside_the_run_directory(self) -> None:
        for remote_log in ("/tmp/test.log", f"{aaa.PI_TEST_RUNS}/../repo/feature.log", f"{aaa.PI_TEST_RUNS}/feature.log"):
            with self.subTest(remote_log=remote_log), patch.object(aaa, "_ssh") as ssh:
                removed, error = aaa._cleanup_pi_run(remote_log, stopped=True, disarmed=True, log_copied=True)
                self.assertFalse(removed)
                self.assertIn("Unexpected Pi test run directory", error)
                ssh.assert_not_called()

    def test_pi_run_cleanup_reports_a_pi_error(self) -> None:
        with patch.object(aaa, "_ssh", side_effect=RuntimeError("permission denied")):
            removed, error = aaa._cleanup_pi_run(PI_TEST_LOG, stopped=True, disarmed=True, log_copied=True)
        self.assertFalse(removed)
        self.assertIn("permission denied", error)

    def test_feature_supervisor_needs_only_python_rclpy_and_std_msgs(self) -> None:
        tree = ast.parse(FEATURE_SUPERVISOR.read_text(encoding="utf-8"))
        modules = {
            (node.module if isinstance(node, ast.ImportFrom) else alias.name).split(".")[0]
            for node in ast.walk(tree) if isinstance(node, ast.Import | ast.ImportFrom)
            for alias in node.names
        }
        self.assertLessEqual(modules, {
            "__future__", "argparse", "collections", "ctypes", "os", "pathlib", "signal", "subprocess", "sys",
            "threading", "time", "rclpy", "std_msgs", "px4_msgs",  # px4_msgs only with an arming watch.
        })

    def _feature_repository(self, files: dict[str, str], name: str = "standalone") -> Path:
        checkout = self.root / name
        for name, text in files.items():
            (checkout / name).parent.mkdir(parents=True, exist_ok=True)
            (checkout / name).write_text(text)
        git(checkout, "init", "--quiet")
        git(checkout, "add", ".")
        return checkout

    def test_standalone_feature_check_allows_test_code_and_the_request_topic(self) -> None:
        checkout = self._feature_repository({
            "README.md": "Tested with sim_bringup.",
            "pkg/package.xml": (
                "<package><name>new_sensor</name><exec_depend>px4_msgs</exec_depend>"
                "<test_depend>sim_bringup</test_depend></package>"
            ),
            "pkg/new_sensor/node.py": 'import rclpy\nREQUEST = "/atlas/feature/request"\nPX4 = "/fmu/in/trajectory_setpoint"\n',
            "pkg/launch/demo.launch.py": "from launch_ros.actions import Node\n",
            "pkg/test/simulation_test.py": "from sim_bringup.test_support import write_step_event\n",
            "pkg/tests/aaa.py": "from atlas_bringup.flight import FlightSession\n",
            "athena/aaa/hover/scenario.py": "from atlas_bringup.portable_maneuvers import hover\n",
            "pkg/docs/notes.md": "Remap /fmu/in/* to /atlas/feature/* during tests.\n",
            "other/package.xml": "<package><name>other</name><depend>sim_bringup</depend></package>",
        })
        aaa._require_standalone_feature(checkout, "new_sensor")
        # A package at the repository root sees the scenario folder too.
        root_package = self._feature_repository({
            "package.xml": "<package><name>new_sensor</name></package>",
            "athena/aaa/hover/scenario.py": "from atlas_bringup.portable_maneuvers import hover\n",
        }, "root-package")
        aaa._require_standalone_feature(root_package, "new_sensor")

    def test_standalone_feature_check_rejects_test_only_runtime_dependencies(self) -> None:
        cases = {
            "python import": {"pkg/new_sensor/node.py": "from sim_bringup.test_support import ControlStream\n"},
            "atlas import": {"pkg/new_sensor/node.py": "import atlas_bringup.feature_guard\n"},
            "launch remap": {"pkg/launch/demo.launch.py": 'remappings=[("/fmu/in/x", "/atlas/feature/x")]\n'},
            "feature prefix": {"pkg/new_sensor/node.py": 'PREFIX = "/atlas/feature"\n'},
            "launch package": {"pkg/launch/demo.launch.xml": '<include file="$(find-pkg-share sim_bringup)/a.py"/>\n'},
            "exec_depend": {"pkg/package.xml": (
                "<package><name>new_sensor</name><exec_depend>atlas_bringup</exec_depend></package>"
            )},
            "depend": {"pkg/package.xml": "<package><name>new_sensor</name><depend>sim_bringup</depend></package>"},
        }
        for label, files in cases.items():
            with self.subTest(label):
                checkout = self._feature_repository(
                    {"pkg/package.xml": "<package><name>new_sensor</name></package>"} | files, label.replace(" ", "-"),
                )
                with self.assertRaisesRegex(ValueError, "without Athena's test packages"):
                    aaa._require_standalone_feature(checkout, "new_sensor")

    def test_standalone_feature_check_rejects_mavlink_outside_tests(self) -> None:
        cases = {
            "pymavlink": {"pkg/new_sensor/node.py": "from pymavlink import mavutil\n"},
            "mavsdk": {"pkg/new_sensor/node.py": "import mavsdk\n"},
            "mavsdk c++": {"pkg/src/node.cpp": "#include <mavsdk/mavsdk.h>\n"},
            "requirements": {"pkg/requirements.txt": "MAVSDK==2.0\n"},
            "exec_depend": {"pkg/package.xml": (
                "<package><name>new_sensor</name><exec_depend>python3-pymavlink</exec_depend></package>"
            )},
            "mavros": {"pkg/package.xml": "<package><name>new_sensor</name><depend>mavros</depend></package>"},
        }
        for label, files in cases.items():
            with self.subTest(label):
                checkout = self._feature_repository(
                    {"pkg/package.xml": "<package><name>new_sensor</name></package>"} | files,
                    "mavlink-" + label.replace(" ", "-").replace("+", "p"),
                )
                with self.assertRaisesRegex(ValueError, "may not talk MAVLink to PX4"):
                    aaa._require_standalone_feature(checkout, "new_sensor")
        # Test code and documentation may name MAVLink tools.
        checkout = self._feature_repository({
            "pkg/package.xml": "<package><name>new_sensor</name><test_depend>python3-pymavlink</test_depend></package>",
            "pkg/test/test_link.py": "from pymavlink import mavutil\n",
            "pkg/README.md": "Unlike MAVSDK apps, this node publishes to /fmu/in.\n",
            "pkg/new_sensor/node.py": "import rclpy\n",
        }, "mavlink-allowed")
        aaa._require_standalone_feature(checkout, "new_sensor")

    def test_standalone_feature_check_needs_the_committed_package(self) -> None:
        checkout = self._feature_repository({"package.xml": "<package><name>other</name></package>"})
        with self.assertRaisesRegex(ValueError, "one committed package.xml named new_sensor"):
            aaa._require_standalone_feature(checkout, "new_sensor")

    def test_pi_launch_rejects_paths_and_options_before_ssh(self) -> None:
        with patch.object(aaa, "_ssh") as ssh:
            for launch_file in ("", ".", "..", "launch/demo.launch.xml", "../demo.launch.yaml", "--debug"):
                with self.subTest(launch_file=launch_file), self.assertRaisesRegex(ValueError, "launch file"):
                    aaa._start_pi_launch("run-1", "new_sensor", launch_file, [], arm_watch=aaa.ARM_WATCH_ALWAYS)
        ssh.assert_not_called()

    def test_pi_check_starts_xml_launch_and_stops_after_disarm(self) -> None:
        job_dir = self.workspace / "check-job"
        job_dir.mkdir()
        request = {
            "deploy_job_id": "d" * 32,
            "expected_publishers": {"/new_sensor/status": "/new_sensor"},
            "duration_seconds": 5,
            "ground_setup_confirmed": True,
        }
        simulation = self._passing_simulation()
        simulation["inputs"]["application_launch"].update(file="test.launch.xml", arguments={})
        self.simulation_path.write_text(json.dumps(simulation))
        baseline = {"/new_sensor/status": {"old": "/new_sensor"}}
        readiness = {"ready": True, "publishers": {"/new_sensor/status": ["/new_sensor"]},
                     "missing": [], "supervisor_ready": True}
        steps = Mock()

        def copy_log(remote: str, local: Path) -> None:
            steps.copy(remote, local)
            local.write_text("feature output\n")

        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_ssh", side_effect=["a" * 40, "123", ""],
        ) as ssh, patch.object(aaa, "_pi_disarmed", steps.disarmed), patch.object(
            aaa, "_stop_pi_launch", steps.stop,
        ), patch.object(
            aaa, "_pi_publisher_probe", side_effect=[baseline, readiness],
        ) as probe, patch.object(
            aaa, "_copy_pi_log", side_effect=copy_log,
        ):
            result = aaa.check_onboard(self.settings, job_dir, request)
        self.assertEqual(probe.call_args_list, [
            call({"/new_sensor/status": "/new_sensor"}),
            call({"/new_sensor/status": "/new_sensor"}, pid=123, baseline=baseline, timeout=5, observe_seconds=1,
                 supervisor_ready_file=str(Path(result["pi_launch_log"]).with_name(aaa.BENCH_READY_FILE))),
        ])
        self.assertEqual(result["observed_topics"], ["/new_sensor/status"])
        self.assertEqual(result["observed_publishers"], {"/new_sensor/status": ["/new_sensor"]})
        self.assertEqual(result["pi_launch_file"], "test.launch.xml")
        self.assertTrue(result["disarmed_confirmed"])
        self.assertEqual(result["ground_setup"], {"ground_setup_confirmed": True})
        # Without Atlas, the supervisor kills the feature if PX4 arms.
        self.assertIn("--kill-on-arm", ssh.call_args_list[1].args[1])
        self.assertIn(probe.call_args.kwargs["supervisor_ready_file"], ssh.call_args_list[1].args[1])
        self.assertTrue(result["supervisor_ready"])
        self.assertFalse(result["armed_during_check"])
        self.assertTrue(result["pi_run_removed"])
        self.assertIsNone(result["pi_run_cleanup_error"])
        remote_log = result["pi_launch_log"]
        self.assertEqual(ssh.call_args, call(aaa.AAA_PI, f"rm -rf -- {Path(remote_log).parent}"))
        # The feature stops first, then PX4's disarm is confirmed and the log is copied.
        self.assertEqual(steps.mock_calls, [
            call.disarmed(self.settings, aaa.AAA_PI),
            call.stop(123),
            call.disarmed(self.settings, aaa.AAA_PI),
            call.copy(remote_log, job_dir / "pi_check.log"),
        ])

    def _failing_check(self, *, disarmed, stop=None, log_text=None, copy_error=None,
                       supervisor_ready=True, request=None, readiness=None) -> tuple[Mock, dict]:
        """Run check_onboard with the given cleanup results; return the stop mock and the outcome."""

        request = {
            "deploy_job_id": "d" * 32, "expected_topics": [], "duration_seconds": 5, "ground_setup_confirmed": True,
            **(request or {}),
        }
        readiness = readiness or {"ready": True, "publishers": {}, "supervisor_ready": supervisor_ready}

        def copy_log(_remote, local) -> None:
            if log_text is not None:
                local.write_text(log_text)
            if copy_error is not None:
                raise copy_error

        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_ssh", return_value="a" * 40,
        ), patch.object(aaa, "_pi_disarmed", side_effect=disarmed), patch.object(
            aaa, "_start_pi_launch", return_value=(123, PI_TEST_LOG),
        ), patch.object(aaa, "_stop_pi_launch", side_effect=stop) as stop_launch, patch.object(
            aaa, "_pi_publisher_probe", return_value=readiness,
        ), patch.object(aaa, "_copy_pi_log", side_effect=copy_log):
            with self.assertRaisesRegex(RuntimeError, "Pi check failed"):
                aaa.check_onboard(self.settings, self.workspace, request)
        return stop_launch, json.loads((self.workspace / "outcome.json").read_text())

    def test_pi_check_cannot_pass_until_the_supervisor_sees_disarmed_px4(self) -> None:
        stop, outcome = self._failing_check(disarmed=[None, None], log_text="feature output\n", supervisor_ready=False)
        stop.assert_called_once_with(123)
        self.assertTrue(outcome["disarmed_confirmed"])
        self.assertFalse(outcome["supervisor_ready"])
        self.assertIn("supervisor did not confirm a disarmed PX4 status", outcome["error"])

    def test_pi_check_fails_a_publisher_that_sends_too_slowly(self) -> None:
        # A node whose timers never fire, for example under use_sim_time without /clock, still has publishers.
        traffic = {
            "/feature/pose": {"type": "geometry_msgs/msg/PoseStamped", "messages": 1, "rate_hz": 0.0, "largest_gap_s": 2.9},
            "/feature/status": {"type": "std_msgs/msg/String", "messages": 0, "rate_hz": 0.0, "largest_gap_s": 3.0},
        }
        cpu = {"cores": 4, "window_seconds": 3.0, "system_percent": 21.0, "launch_percent_of_one_core": 4.0}
        _stop, outcome = self._failing_check(
            disarmed=[None, None], log_text="feature output\n",
            request={"expected_topics": ["/feature/pose", "/feature/status"], "observe_seconds": 3,
                     "minimum_rates_hz": {"/feature/pose": 8}},
            readiness={"ready": True, "supervisor_ready": True, "missing": [], "window_seconds": 3.0,
                       "publishers": {"/feature/pose": ["/feature"], "/feature/status": ["/feature"]},
                       "traffic": traffic, "cpu": cpu},
        )
        self.assertIn("/feature/pose published 1 messages (0.0 Hz) over 3.0 s; expected at least 8 Hz", outcome["error"])
        # Event topics without an agreed rate are reported, not judged.
        self.assertNotIn("/feature/status", outcome["error"])
        self.assertEqual(outcome["minimum_rates_hz"], {"/feature/pose": 8.0})
        self.assertEqual(outcome["message_traffic"], traffic)
        self.assertEqual(outcome["pi_cpu"], cpu)

    def test_pi_check_passes_a_publisher_at_its_agreed_rate(self) -> None:
        self.assertEqual(aaa._slow_topics({"/feature/pose": 8.0}, {"/feature/pose": {"rate_hz": 9.6}}, 3.0), [])
        self.assertEqual(
            aaa._slow_topics({"/feature/pose": 8.0}, {"/feature/pose": {"error": "Cannot import x"}}, 3.0),
            ["/feature/pose rate could not be measured: Cannot import x"],
        )

    def test_pi_check_validates_minimum_rates_before_launch(self) -> None:
        expected = {"/feature/pose": None}
        self.assertEqual(aaa._minimum_rates(None, expected, 1), {})
        self.assertEqual(aaa._minimum_rates({"/feature/pose": 10}, expected, 2), {"/feature/pose": 10.0})
        with self.assertRaisesRegex(ValueError, "Add /other to expected_topics"):
            aaa._minimum_rates({"/other": 10}, expected, 3)
        with self.assertRaisesRegex(ValueError, "observe_seconds of at least 2"):
            aaa._minimum_rates({"/feature/pose": 10}, expected, 1)
        for rate in (0, -1, True, float("nan"), "10"):
            with self.subTest(rate=rate), self.assertRaisesRegex(ValueError, "positive rates"):
                aaa._minimum_rates({"/feature/pose": rate}, expected, 3)

    def test_pi_check_stops_the_feature_even_if_disarm_is_uncertain(self) -> None:
        stop, outcome = self._failing_check(disarmed=[None, RuntimeError("status unavailable")], log_text="feature output\n")
        # No Atlas runs during the check, so a running feature could command PX4 unsupervised.
        stop.assert_called_once_with(123)
        self.assertTrue(outcome["pi_launch_stopped"])
        self.assertFalse(outcome["disarmed_confirmed"])
        self.assertFalse(outcome["pi_run_removed"])
        self.assertIn("PX4 disarm is not confirmed after shutdown", outcome["error"])
        self.assertEqual(outcome["ground_setup"], {"ground_setup_confirmed": True})

    def test_pi_check_still_confirms_disarm_and_copies_the_log_if_the_stop_fails(self) -> None:
        stop, outcome = self._failing_check(
            disarmed=[None, None], stop=RuntimeError("did not stop after SIGINT"), log_text="feature output\n",
        )
        stop.assert_called_once_with(123)
        self.assertFalse(outcome["pi_launch_stopped"])
        self.assertTrue(outcome["disarmed_confirmed"])
        self.assertFalse(outcome["pi_run_removed"])
        self.assertIn("Pi launch stop failed", outcome["error"])
        self.assertTrue((self.workspace / "pi_check.log").is_file())

    def test_pi_check_keeps_the_run_directory_if_log_copy_fails(self) -> None:
        _stop, outcome = self._failing_check(
            disarmed=[None, None], log_text="partial log", copy_error=RuntimeError("copy interrupted"),
        )
        self.assertTrue(outcome["pi_launch_stopped"])
        self.assertTrue(outcome["disarmed_confirmed"])
        self.assertFalse(outcome["pi_run_removed"])
        self.assertIsNone(outcome["pi_launch_log_copy"])
        self.assertIn("Pi log copy failed", outcome["error"])

    def test_pi_check_reports_a_feature_that_armed_the_drone(self) -> None:
        log = f"feature output\n{aaa.KILL_LOG_PREFIX}{aaa.ARMED_REASON}\n"
        _stop, outcome = self._failing_check(disarmed=[None, None], log_text=log)
        self.assertTrue(outcome["armed_during_check"])
        self.assertTrue(outcome["pi_run_removed"])
        self.assertTrue(outcome["error"].startswith(f"The feature supervisor killed the feature: {aaa.ARMED_REASON}"))

    def test_protected_bench_check_does_not_launch_without_live_disarm(self) -> None:
        request = {
            "deploy_job_id": "d" * 32, "ground_setup_confirmed": True,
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
        steps = Mock()
        steps.attach_mock(self.layout_status, "layout_status")
        self.layout_status.side_effect = lambda *_: {
            **self._layout_prompt(), "answer": None if self.layout_status.call_count == 1 else "Layout matches",
        }

        def launch(*_args, **_kwargs):
            steps.launch()
            return 123, PI_TEST_LOG

        def copy_log(remote: str, local: Path) -> None:
            steps.copy(remote, local)
            local.write_text("feature output\n")

        def ssh(address: str, command: str) -> str:
            if command.startswith("rm "):
                steps.remove(address, command)
            return "a" * 40

        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_run", return_value=""
        ), patch.object(aaa, "_require_clean_commit"), patch.object(aaa, "_ssh", side_effect=ssh), patch.object(
            aaa, "_pi_disarmed", steps.disarmed,
        ), patch.object(aaa, "_start_pi_launch", side_effect=launch) as start, patch.object(
            aaa, "_stop_pi_launch", steps.stop,
        ), patch.object(aaa, "_copy_pi_log", side_effect=copy_log), patch.object(
            aaa, "_docker_ros", return_value=["runner"],
        ), patch.object(
            aaa, "_run_logged", side_effect=self._mock_runner
        ), patch.object(aaa.time, "sleep"):
            result = aaa.flight(self.settings, job_dir, request)
        self.assertTrue(result["disarmed_confirmed"])
        self.assertTrue(result["pi_launch_stopped"])
        self.assertTrue(result["pi_run_removed"])
        self.assertEqual(result["fence_profile"], "alternative")
        self.assertEqual(result["deploy_job_id"], "d" * 32)
        prompt = self._layout_prompt()
        self.assertEqual(prompt["run_id"], "run-1")
        self.assertEqual(prompt["kind"], "aaa")
        self.assertEqual(prompt["choices"], ["Layout matches", "Cancel run"])
        self.assertIn("aaa.sdf from replay run-1", prompt["message"])
        self.assertIn("box: F +2.00, R -0.50, Z +0.25 m; yaw +90°", prompt["message"])
        self.assertIn("size 0.70 × 0.60 × 0.50 m", prompt["message"])
        self.assertIn("marker: model origin F +4.00, R +0.00, Z +1.00 m", prompt["message"])
        self.assertIn("size unavailable", prompt["message"])
        self.assertEqual(prompt["layout"]["rows"], [
            {"name": "box", "position": "F +2.00, R -0.50, Z +0.25 m", "size": "0.70 × 0.60 × 0.50 m",
             "yaw": "+90°", "position_m": [2.0, -0.5, 0.25], "size_m": [0.7, 0.6, 0.5],
             "rotation_deg": [0, 0, 90]},
            {"name": "marker", "position": "model origin F +4.00, R +0.00, Z +1.00 m", "size": "Unavailable",
             "yaw": "+0°, roll +0°, pitch +90°", "position_m": [4.0, 0.0, 1.0], "size_m": None,
             "rotation_deg": [0, 90, 0]},
        ])
        self.assertEqual(prompt["layout"]["takeoff_pose"], [11.425, -0.053, 90])
        self.assertEqual(prompt["layout"]["frame_id"], "map")
        self.assertEqual(prompt["layout"]["planned_path"], {
            "status": "complete", "segments": [[[0, 0, 0], [0, 0, 1], [1, 3, 1], [1, 3, 0]]],
        })
        self.assertEqual(prompt["layout"]["omitted"], 0)
        self.assertEqual(result["layout_confirmation"], {
            "prompt_id": prompt["id"], "world_sdf": "/home/ws/worlds/aaa.sdf", "world_sha256": self.WORLD,
        })
        for field in ("check_job_id", "prepare_job_id"):
            self.assertEqual(result[field], request[field])
        start.assert_called_once_with(
            "run-1", "new_sensor", "test.launch.py", ["scenario:=aaa"], arm_watch=aaa.ARM_WATCH_WITHOUT_ATLAS,
        )
        self.assertEqual(steps.mock_calls[:5], [
            call.disarmed(self.settings, aaa.AAA_PI),
            call.layout_status(f"{aaa.DASHBOARD_URL}/api/atlas/operator-prompt"),
            call.layout_status(f"{aaa.DASHBOARD_URL}/api/atlas/operator-prompt"),
            call.disarmed(self.settings, aaa.AAA_PI),
            call.launch(),
        ])
        self.assertEqual(steps.mock_calls[-4:], [
            call.stop(123),
            call.disarmed(self.settings, aaa.AAA_PI),
            call.copy(PI_TEST_LOG, job_dir / "pi_launch.log"),
            call.remove(aaa.AAA_PI, f"rm -rf -- {Path(PI_TEST_LOG).parent}"),
        ])
        self.assertIsNone(result["supervisor_kill"])

    def test_flight_requires_a_current_affirmative_layout_confirmation(self) -> None:
        job_dir, request = self._flight_inputs()
        cases = (
            ({"answer": "Cancel run"}, "cancelled the AAA layout confirmation"),
            ({"id": "prior-prompt", "answer": "Layout matches"}, "layout confirmation prompt was superseded"),
        )
        with (
            patch.object(aaa, "read_job", side_effect=self._mock_jobs),
            patch.object(aaa, "_require_pi_source", return_value="a" * 40),
            patch.object(aaa, "_pi_disarmed"),
            patch.object(aaa, "_start_pi_launch") as start,
            patch.object(aaa, "_run_logged") as runner,
        ):
            prompt_ids = []
            for response, error in cases:
                with self.subTest(response=response):
                    self.layout_status.side_effect = lambda *_: {**self._layout_prompt(), **response}
                    with self.assertRaisesRegex(RuntimeError, error):
                        aaa.flight(self.settings, job_dir, request)
                    prompt_ids.append(self._layout_prompt()["id"])
            self.assertEqual(len(set(prompt_ids)), len(cases))
        start.assert_not_called()
        runner.assert_not_called()

    def test_planned_path_leaves_gaps_where_the_application_selects_motion(self) -> None:
        actions = [
            {"kind": "takeoff", "altitude_up_m": 1},
            {"kind": "goto", "north_m": 1, "east_m": 3, "altitude_up_m": 1},
            {"kind": "feature_phase"},
            {"kind": "goto", "north_m": -1, "east_m": 4, "altitude_up_m": 1.2},
            {"kind": "land"},
        ]
        fence = self._fence(self.settings, "original")
        self.assertEqual(aaa._planned_flight_path({"steps": [{"maneuver": action} for action in actions]}, fence), {
            "status": "partial",
            "segments": [[(0, 0, 0), (0, 0, 1), (3, 1, 1)], [(4, -1, 1.2), (4, -1, 0)]],
        })
        self.assertEqual(aaa._planned_flight_path({"steps": [{"step_id": "custom"}]}, fence), {
            "status": "unavailable", "segments": [],
        })

    def test_expected_path_uses_the_verified_replay_for_matching_launch_arguments(self) -> None:
        job_dir, _ = self._flight_inputs()
        evidence = aaa.SimulationEvidence(
            str(self.simulation_path), "revision", "offboard-helix-v1", "helix.launch.py", {"revolutions": "2"},
        )
        fence = self.manifest.with_name(aaa.FENCE_CONFIG_NAME)
        segments = [[[0, 0, 1], [0.3, 0.1, 1.2]], [[0.4, 0.1, 1.2], [0.7, 0.2, 1.4]]]
        with patch.object(aaa, "_run", return_value=json.dumps(segments)) as run:
            path = aaa._expected_replay_path(
                self.settings, job_dir, evidence, "offboard_helix_demo", ["revolutions:=2"], self.atlas_setup, fence,
            )
            self.assertIsNone(aaa._expected_replay_path(
                self.settings, job_dir, evidence, "offboard_helix_demo", ["revolutions:=3"], self.atlas_setup, fence,
            ))
            run.assert_called_once()
            command = run.call_args.args[0][-1]
            self.assertIn("atlas_bringup.replay_path", command)
            self.assertIn(aaa._container_path(self.settings, self.simulation_path), command)
        _, layout = aaa._layout_prompt_content(self._passing_simulation(), "Review the arena", [0, 0, 90],
                                               planned_path=path)
        self.assertEqual(layout["planned_path"], {"segments": segments, "status": "expected"})

    def test_layout_prompt_preserves_old_replays_and_reports_omitted_objects(self) -> None:
        message = "Compare the physical layout with the replay."
        summary, layout = aaa._layout_prompt_content(self._passing_simulation(), message)
        self.assertIn("Object summary unavailable", summary)
        self.assertIsNone(layout)
        summary, layout = aaa._layout_prompt_content(self._passing_simulation(), message, [0.0, 0.0, 0.0])
        self.assertEqual(layout["message"], summary)
        self.assertEqual(layout["takeoff_pose"], [0.0, 0.0, 0.0])
        self.assertEqual(layout["rows"], [])
        objects = [
            {"name": f"fixture_{index}", "position_m": [1, 2, 3], "size_m": [0.5, 0.5, 0.5], "rotation_deg": [0, 0, 0]}
            for index in range(64)
        ]
        summary, layout = aaa._layout_prompt_content({"world_layout": {"objects": objects}}, message)
        self.assertIn("fixture_0", summary)
        self.assertNotIn("fixture_63", summary)
        self.assertIn("more. Check the remaining objects", summary)
        self.assertEqual(layout["omitted"], len(objects) - len(layout["rows"]))
        request = {"id": "a" * 32, "run_id": "b" * 32, "kind": "aaa", "action": "request",
                   "choices": ["Layout matches", "Cancel run"], "message": summary, "layout": layout}
        self.assertLessEqual(len(json.dumps(request, ensure_ascii=False).encode()), 4096)
        replay = {"world_layout": {"objects": objects}}
        summary, without_path = aaa._layout_prompt_content(replay, message, [0.0, 0.0, 0.0])
        large_path = {"status": "complete", "segments": [[[index, 0, 1] for index in range(600)]]}
        summary, with_path = aaa._layout_prompt_content(replay, message, [0.0, 0.0, 0.0], planned_path=large_path)
        self.assertEqual(with_path["rows"], without_path["rows"])
        self.assertEqual(with_path["planned_path"], {"status": "too_large"})
        self.assertLessEqual(len(json.dumps({**request, "message": summary, "layout": with_path}, ensure_ascii=False).encode()), 4096)

    def test_flight_fails_when_the_feature_armed_without_atlas(self) -> None:
        job_dir, request = self._flight_inputs()

        def copy_log(_remote: str, local: Path) -> None:
            local.write_text(f"{aaa.KILL_LOG_PREFIX}{aaa.ARMED_REASON}\n")

        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_run", return_value=""
        ), patch.object(aaa, "_require_clean_commit"), patch.object(aaa, "_ssh", return_value="a" * 40), patch.object(
            aaa, "_pi_disarmed"
        ), patch.object(aaa, "_start_pi_launch", return_value=(123, "/tmp/test.log")), patch.object(
            aaa, "_stop_pi_launch"
        ), patch.object(aaa, "_copy_pi_log", side_effect=copy_log), patch.object(
            aaa, "_docker_ros", return_value=["runner"]
        ), patch.object(aaa, "_run_logged", side_effect=self._mock_runner):
            with self.assertRaisesRegex(RuntimeError, "supervisor killed the feature: PX4 armed"):
                aaa.flight(self.settings, job_dir, request)
        outcome = json.loads((job_dir / "outcome.json").read_text())
        self.assertEqual(outcome["supervisor_kill"], aaa.ARMED_REASON)

    def test_flight_keeps_run_directory_if_disarm_after_shutdown_is_uncertain(self) -> None:
        job_dir, request = self._flight_inputs()

        def copy_log(_remote: str, local: Path) -> None:
            local.write_text("feature output\n")

        with (
            patch.object(aaa, "read_job", side_effect=self._mock_jobs),
            patch.object(aaa, "_require_pi_source", return_value="a" * 40),
            patch.object(aaa, "_ssh", return_value="") as ssh,
            patch.object(aaa, "_pi_disarmed", side_effect=[None] * 4 + [RuntimeError("status unavailable")]),
            patch.object(aaa, "_start_pi_launch", return_value=(123, PI_TEST_LOG)),
            patch.object(aaa, "_stop_pi_launch"),
            patch.object(aaa, "_copy_pi_log", side_effect=copy_log),
            patch.object(aaa, "_docker_ros", return_value=["runner"]),
            patch.object(aaa, "_run_logged", side_effect=self._mock_runner),
            self.assertRaisesRegex(RuntimeError, "PX4 disarm is not confirmed after shutdown"),
        ):
            aaa.flight(self.settings, job_dir, request)
        outcome = json.loads((job_dir / "outcome.json").read_text())
        self.assertTrue(outcome["pi_launch_stopped"])
        self.assertFalse(outcome["disarmed_confirmed"])
        self.assertTrue((job_dir / "pi_launch.log").is_file())
        self.assertFalse(outcome["pi_run_removed"])
        ssh.assert_called_once_with(aaa.AAA_PI, "kill -0 -- -123")

    def test_flight_rejects_a_changed_pi_platform_commit_before_starting_the_launch(self) -> None:
        job_dir, request = self._flight_inputs()

        def jobs(job_id, settings):
            job = self._mock_jobs(job_id, settings)
            if job["kind"] == "deploy":
                job["result"]["platform_sha"] = "b" * 40
            return job

        with (
            patch.object(aaa, "read_job", side_effect=jobs),
            patch.object(aaa, "_require_clean_commit"),
            patch.object(aaa, "_run"),
            patch.object(aaa, "_ssh", return_value="a" * 40 + "\n" + "c" * 40) as ssh,
            patch.object(aaa, "_start_pi_launch") as launch,
        ):
            with self.assertRaisesRegex(ValueError, "Pi platform commit differs"):
                aaa.flight(self.settings, job_dir, request)
        self.assertIn("git -C ~/drone-platform/repo rev-parse HEAD", ssh.call_args.args[1])
        launch.assert_not_called()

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
        self.vicon = {
            "object_name": "Quad_2", "pose_topic": "/vicon/Quad_2/Quad_2", "source_topic": "/vicon/Quad_2/root",
        }
        feature = self.workspace / "src/new_sensor"
        scenario = feature / "athena/aaa/test-hover"
        scenario.mkdir(parents=True)
        entry = {"scenario_id": "test-hover", "feature_package": "new_sensor", "scenario_deadline_seconds": 90, "steps": []}
        module_source = "def run(context, scenario):\n    return None\n"
        (scenario / "manifest.json").write_text(json.dumps({"recording_topics": [], "scenarios": [entry]}))
        (scenario / "scenario.py").write_text(module_source)
        self._write_replay_pass(scenario_pass(entry, module_source, "alternative"))
        git(feature, "init", "--quiet")
        git(feature, "add", ".")
        git(feature, "-c", "user.name=Athena Test", "-c", "user.email=athena@example.invalid", "commit", "-qm", "Scenario")
        sha = git(feature, "rev-parse", "HEAD")
        evidence = self._passing_simulation()
        evidence["source_revision"]["sha"] = evidence["source_revision_end"]["sha"] = sha
        self.simulation_path.write_text(json.dumps(evidence))
        request = {"deploy_job_id": "d" * 32, "scenario_id": "test-hover", "fence_profile": "alternative"}
        deploy = {"kind": "deploy", "state": "succeeded", "result": {
            "checkout": str(feature), "source_sha": sha, "package_name": "new_sensor",
            "simulation_result": str(self.simulation_path), **self._deployed_evidence(),
        }}
        job = self.settings.jobs / ("p" * 32)
        job.mkdir(parents=True)

        def build(_tool, arguments, *, dependencies, workspace_locked):
            self.assertEqual(dependencies, "aaa")
            self.assertTrue(workspace_locked)
            cache = Path("/home/ws/agent/athena/cache/atlas_aaa")
            self.assertEqual(Path(arguments["scaffold"]).parent.parent, cache)
            self.assertEqual(Path(arguments["install"]), Path(arguments["scaffold"]).with_name("atlas_install"))
            install = self.workspace / Path(arguments["install"]).relative_to("/home/ws")
            install.mkdir()
            (install / "setup.bash").touch()
            return {"exit_code": 0, "timed_out": False, "log_path": "/home/ws/agent/athena/build.log"}

        def launch(command, _log, *, timeout, env):
            bridge_command = command[command.index("--dashboard-bridge-command") + 1:]
            self.assertEqual(bridge_command[:3], [sys.executable, "-m", "athena_ros2.aaa.workflow"])
            with patch.object(aaa.sys, "argv", bridge_command[2:]), patch.dict(aaa.os.environ, env), patch.object(
                aaa.Settings, "for_workspace", return_value=self.settings,
            ):
                aaa.main()
            self.assertEqual(connect.call_count, 2)
            Path(env["ATHENA_VICON_SELECTION_FILE"]).write_text(json.dumps(self.vicon))
            return 0

        with patch.object(aaa, "read_job", return_value=deploy), patch.object(aaa, "_run", return_value="test-image"), patch.object(
            aaa, "DevelopmentContainer"
        ) as runtime, patch.object(
            aaa, "_start_dashboard"
        ), patch.object(aaa, "_run_logged", side_effect=launch) as launcher, patch.object(
            aaa, "_start_staged_bridge"
        ) as bridge, patch.object(aaa, "urlopen", side_effect=lambda *_args, **_kwargs: io.BytesIO(b'{"connected": true}')) as connect, patch.object(
            aaa, "_get_json", return_value={"schema_version": 1},
        ) as snapshot:
            runtime.return_value.call.side_effect = build
            result = aaa.prepare(self.settings, job, "p" * 32, request)
        package = Path(result["manifest"]).parent.parent
        self.assertEqual(package.parent.parent, self.workspace / "agent/athena/cache/atlas_aaa")
        self.assertEqual(list(job.glob("atlas*")), [], "Atlas is staged and built outside the job folder")
        self.assertEqual(list(package.parent.parent.glob(".stage-*")), [])
        arguments = launcher.call_args.args[0]
        self.assertEqual(arguments[arguments.index("--fence-profile") + 1], "alternative")
        self.assertEqual(result["vicon"], self.vicon)
        bridge.assert_called_once_with(self.settings, job, package.with_name("atlas_install") / "setup.bash", self.vicon["pose_topic"])
        self.assertEqual([json.loads(call.args[0].data)["host"] for call in connect.call_args_list], ["localhost", "127.0.0.1"])
        snapshot.assert_called_once_with(aaa.DASHBOARD_URL + "/api/atlas/snapshot")
        self.assertEqual(result["fence_profile"], "alternative")
        self.assertEqual(result["takeoff_pose_vicon"], {"x_m": 11.425, "y_m": -0.053, "yaw_deg": 90})
        self.assertEqual(json.loads((package / "config" / aaa.FENCE_CONFIG_NAME).read_text()), self._fence(self.settings, "alternative"))
        self.assertEqual(result["source_sha"], sha)
        self.assertFalse(result["bringup_build_reused"])
        self.assertEqual(result["bringup_digest"], aaa._bringup_digest(package))
        self.assertEqual((package / "atlas_bringup/scenarios/test-hover.py").read_text(), (scenario / "scenario.py").read_text())
        self.assertFalse((self.workspace / "src/athena_01").exists())

    def test_prepare_rejects_a_different_scenario_before_staging(self) -> None:
        request = {"deploy_job_id": "d" * 32, "scenario_id": "different-scenario"}
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(aaa, "stage_atlas") as stage:
            with self.assertRaisesRegex(ValueError, "scenario differs from the verified simulation"):
                aaa.prepare(self.settings, self.workspace, "p" * 32, request)
        stage.assert_not_called()

    def test_jobs_share_one_atlas_build_and_rebuild_only_changed_dependencies(self) -> None:
        underlay = self.workspace / "install"
        underlay.mkdir()
        underlay_setup = underlay / "setup.bash"
        underlay_setup.write_text("original underlay")

        def stage(name: str, scenario: str = "hover") -> Path:
            package = self.workspace / "staging" / name / "atlas_bringup"
            package.mkdir(parents=True)
            (package / "scenario.txt").write_text(scenario)
            return package

        def build(_tool, arguments, **_kwargs):
            if arguments["install"] is not None:
                install = self.workspace / Path(arguments["install"]).relative_to("/home/ws")
                install.mkdir()
                (install / "setup.bash").write_text("overlay")
            return {"exit_code": 0, "timed_out": False, "log_path": "/home/ws/agent/athena/build.log"}

        with (
            patch.object(aaa, "_run", return_value="test-image"),
            patch.object(aaa, "DevelopmentContainer") as runtime,
            patch.object(aaa, "stage_dependencies") as validate_pins,
            aaa.workspace_lock(self.workspace),
        ):
            runtime.return_value.call.side_effect = build
            first = stage("first")
            digest = aaa._bringup_digest(first)
            original = aaa._prepare_atlas_install(self.settings, first, digest)
            package, setup, *_, reused = original
            self.assertFalse(reused)
            self.assertFalse(first.exists(), "a new build moves the staged package into the cache")
            self.assertEqual(package.parent.parent, self.workspace / "agent/athena/cache/atlas_aaa")
            self.assertTrue((self.workspace / "agent/athena/cache/COLCON_IGNORE").is_file())
            self.assertEqual(setup, package.with_name("atlas_install") / "setup.bash")

            # Another job staging the same files reuses the build without starting the container.
            retry = stage("retry")
            self.assertEqual(aaa._prepare_atlas_install(self.settings, retry, digest), (*original[:4], True))
            runtime.return_value.call.assert_called_once()
            validate_pins.assert_called_once_with(self.settings.platform, self.workspace, "aaa")

            # A changed underlay rebuilds only the platform dependencies; the Atlas build stays.
            underlay_setup.write_text("changed underlay")
            self.assertEqual(aaa._prepare_atlas_install(self.settings, retry, digest), (*original[:4], True))
            self.assertEqual(runtime.return_value.call.call_count, 2)
            dependencies_only = runtime.return_value.call.call_args.args[1]
            self.assertIsNone(dependencies_only["scaffold"])
            self.assertIsNone(dependencies_only["install"])

            # A different scenario gets its own build next to the first.
            other = stage("other", scenario="figure-eight")
            changed = aaa._prepare_atlas_install(self.settings, other, aaa._bringup_digest(other))
            self.assertFalse(changed[4])
            self.assertNotEqual(changed[0], package)
            self.assertTrue(setup.is_file())

    def test_bridge_retry_stops_previous_owner_and_waits_for_new_identity(self) -> None:
        self.hardware_state.mkdir()
        job = self.workspace / "job"
        job.mkdir()
        old_id = "a" * 32
        new_id = "b" * 32
        owner = self.hardware_state / "bridge.json"
        owner.write_text(json.dumps({"container": "aaa-container", "bridge_id": old_id}))

        def run(command):
            if command[:2] == ["docker", "inspect"]:
                return "aaa-container"
            self.assertIn(f"ATHENA_ATLAS_BRIDGE_ID={new_id}", command)
            self.assertEqual(json.loads(owner.read_text())["bridge_id"], new_id)
            return ""

        with (
            patch.object(aaa, "_run", side_effect=run),
            patch.object(aaa, "_stop_staged_bridge") as stop,
            patch.object(aaa, "_bridge_port_in_use", return_value=False),
            patch.object(aaa, "_get_json", side_effect=[{"bridge_id": old_id}, {"bridge_id": new_id}]) as snapshot,
            patch.object(aaa.uuid, "uuid4", return_value=Mock(hex=new_id)),
            patch.object(aaa.time, "sleep"),
        ):
            self.assertEqual(
                aaa._start_staged_bridge(self.settings, job, job / "setup.bash", self.vicon["pose_topic"]),
                ("aaa-container", new_id),
            )
        stop.assert_called_once_with("aaa-container", old_id)
        self.assertEqual(snapshot.call_count, 2)

    def test_bridge_failed_launch_is_cleaned_up(self) -> None:
        self.hardware_state.mkdir()
        job = self.workspace / "job"
        job.mkdir()
        with (
            patch.object(aaa, "_run", side_effect=["aaa-container", RuntimeError("launch failed")]),
            patch.object(aaa, "_stop_staged_bridge") as stop,
            patch.object(aaa, "_bridge_port_in_use", return_value=False),
        ):
            with self.assertRaisesRegex(RuntimeError, "launch failed"):
                aaa._start_staged_bridge(self.settings, job, job / "setup.bash", self.vicon["pose_topic"])
        stop.assert_called_once_with("aaa-container", json.loads((self.hardware_state / "bridge.json").read_text())["bridge_id"])

    def test_bridge_does_not_replace_unowned_listener(self) -> None:
        job = self.workspace / "job"
        job.mkdir()
        with (
            patch.object(aaa, "_run", return_value="aaa-container") as run,
            patch.object(aaa, "_stop_staged_bridge") as stop,
            patch.object(aaa, "_bridge_port_in_use", return_value=True),
        ):
            with self.assertRaisesRegex(RuntimeError, "Port 8765 is still in use"):
                aaa._start_staged_bridge(self.settings, job, job / "setup.bash", self.vicon["pose_topic"])
        run.assert_called_once_with(["docker", "inspect", "--format", "{{.Id}}", "drone-aaa"])
        stop.assert_not_called()

    def test_flight_rejects_changed_platform_fence_before_starting_pi(self) -> None:
        job_dir, request = self._flight_inputs()
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs), patch.object(
            aaa, "_fence_configuration", return_value={"profile": "original"}
        ), patch.object(aaa, "_start_pi_launch") as start:
            with self.assertRaisesRegex(ValueError, "Platform fence differs"):
                aaa.flight(self.settings, job_dir, request)
        start.assert_not_called()

    def test_flight_rejects_changed_vicon_object_before_starting_pi(self) -> None:
        job_dir, request = self._flight_inputs()
        prepared = self._mock_jobs("p" * 32, self.settings)
        self.vicon = {"object_name": "Quad_2", "pose_topic": "/vicon/Quad_2/Quad_2", "source_topic": "/vicon/Quad_2/root"}
        with patch.object(aaa, "read_job", side_effect=lambda job, settings: (
            prepared if job == request["prepare_job_id"] else self._mock_jobs(job, settings)
        )), patch.object(aaa, "_start_pi_launch") as start:
            with self.assertRaisesRegex(ValueError, "Vicon object or pose topic differs"):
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
                                        self._fence(self.settings, "alternative"), self.atlas_setup,
                                        expected_vicon=self.vicon)
        self.assertEqual(flight.call_args.args[1], job / "resume-1")
        self.assertEqual(flight.call_args.kwargs["status_dir"], job)
        self.assertEqual(result["battery_changes"], [{"battery_percent": 12.0, "artifact_dir": str(job / "flight")}])

    def test_portable_pass_requires_selected_profile_and_start_pose(self) -> None:
        scenario = {"scenario_id": "takeoff_land", "scenario_deadline_seconds": 90, "steps": [
            {"step_id": "up", "time_budget_seconds": 30, "maneuver": {"kind": "takeoff", "mode": "position", "altitude_up_m": 0.7}},
            {"step_id": "down", "time_budget_seconds": 30, "maneuver": {"kind": "land"}},
        ]}
        self._write_replay_pass(scenario_pass(scenario, None, "alternative"))
        simulation = self._passing_simulation()
        simulation["inputs"]["spawn_pose"] = {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0}
        self.simulation_path.write_text(json.dumps(simulation))
        check = lambda candidate, profile: aaa._scenario_pass(
            self.settings, candidate, None, str(self.simulation_path), self._fence(self.settings, profile),
        )
        with self.assertRaisesRegex(ValueError, "different AAA fence profile"):
            check(scenario, "original")
        with self.assertRaisesRegex(ValueError, "start pose"):
            check(scenario, "alternative")
        changed = {**scenario, "scenario_deadline_seconds": 60}
        with self.assertRaisesRegex(ValueError, "No complete simulation pass"):
            check(changed, "alternative")
        for name, value in (("EKF2_GPS_CTRL", 7), ("MPC_THR_HOVER", 0.32)):
            with self.subTest(parameter=name):
                simulation = self._passing_simulation()
                simulation["inputs"]["px4_parameters"][name] = value
                self.simulation_path.write_text(json.dumps(simulation))
                with self.assertRaisesRegex(ValueError, "matching AAA PX4 settings"):
                    check(scenario, "alternative")
        # So does one that converted Vicon for PX4 with anything but the ground station's pinned bridge.
        simulation = self._passing_simulation()
        simulation["simulated_vicon"]["px4_bridge"]["revision"] = "c" * 40
        self.simulation_path.write_text(json.dumps(simulation))
        with self.assertRaisesRegex(ValueError, "pinned px4_ros_bridge"):
            check(scenario, "alternative")

    def test_a_pass_counts_only_for_the_atlas_flight_code_that_replayed_it(self) -> None:
        scenario = {"scenario_id": "custom", "scenario_deadline_seconds": 90, "steps": []}
        recorded = scenario_pass(scenario, "def run(context, scenario): pass", "original")
        with patch("ros_packages.atlas_bringup.atlas_bringup.scenario_plan.atlas_flight_code_digest", return_value="newer"):
            with self.assertRaisesRegex(ValueError, "No complete simulation pass"):
                verify_scenario_pass(scenario, "def run(context, scenario): pass", recorded)
        verify_scenario_pass(scenario, "def run(context, scenario): pass", recorded)

    def test_replay_proof_binds_fence_contents_world_and_rc_mode(self) -> None:
        scenario = {"scenario_id": "test-hover", "steps": [], "scenario_deadline_seconds": 90}
        source = "def run(context, scenario): pass"
        self._write_replay_pass(scenario_pass(scenario, source, "alternative"))
        result = self._passing_simulation()
        fence = self._fence(self.settings, "alternative")
        args = (self.settings, scenario, source, str(self.simulation_path), fence)
        self.assertEqual(aaa._scenario_pass(*args)["status"], "passed")
        changed_fence = self._fence(self.settings, "alternative")
        changed_fence["plan"]["geoFence"]["polygons"][0]["polygon"][0] = [3, 3]
        with self.assertRaisesRegex(ValueError, "different saved AAA fence"):
            aaa._scenario_pass(*args[:-1], changed_fence)
        result["inputs"]["world_sha256"] = "b" * 64
        self.simulation_path.write_text(json.dumps(result))
        with self.assertRaisesRegex(ValueError, "does not match the Gazebo world"):
            aaa._scenario_pass(*args)
        result["inputs"]["world_sha256"] = self.WORLD
        result["inputs"]["px4_parameters"]["COM_RC_IN_MODE"] = 4
        self.simulation_path.write_text(json.dumps(result))
        with self.assertRaisesRegex(ValueError, "COM_RC_IN_MODE=1"):
            aaa._scenario_pass(*args)

    def test_simulation_evidence_requires_a_scenario_replay(self) -> None:
        simulation = self._passing_simulation()
        simulation["inputs"]["test_argv"] = ["python3", "/home/ws/agent/athena/tests/hover.py"]
        self.simulation_path.write_text(json.dumps(simulation))
        with self.assertRaisesRegex(ValueError, "replay the committed Atlas scenario"):
            aaa._verified_simulation(
                self.settings, self.workspace / "src/new_sensor", "a" * 40, str(self.simulation_path),
                package="new_sensor",
            )
        with self.assertRaisesRegex(ValueError, "replay the committed Atlas scenario"):
            aaa._replay_proof(self.simulation_path, {"test_argv": None})
        self.simulation_path.write_text(json.dumps(self._passing_simulation()))
        self.simulation_path.with_name(aaa.SCENARIO_PASS_NAME).unlink()
        with self.assertRaisesRegex(ValueError, "did not produce an Atlas scenario pass"):
            aaa._verified_simulation(
                self.settings, self.workspace / "src/new_sensor", "a" * 40, str(self.simulation_path),
                package="new_sensor",
            )

    def test_deploy_job_without_simulation_evidence_asks_for_a_new_deployment(self) -> None:
        old = self._mock_jobs("d" * 32, self.settings)
        del old["result"]["simulation_evidence"]
        with (
            patch.object(aaa, "read_job", return_value=old),
            self.assertRaisesRegex(ValueError, "without simulation_evidence. Run preflight_onboard"),
        ):
            aaa._deploy_result(self.settings, {"deploy_job_id": "d" * 32})
        with patch.object(aaa, "read_job", side_effect=self._mock_jobs):
            self.assertEqual(aaa._deploy_result(self.settings, {"deploy_job_id": "d" * 32})["package_name"], "new_sensor")

    def test_failed_flight_keeps_pi_launch_when_disarm_is_uncertain(self) -> None:
        job_dir, request = self._flight_inputs(status="failed", disarm_after=False)
        calls = 0

        def disarm(_settings: aaa.Settings, _address: str) -> None:
            nonlocal calls
            calls += 1
            if calls == 4:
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

        with patch.object(aaa.Settings, "for_workspace", return_value=self.settings), patch.object(
            aaa, "check_onboard", side_effect=failed_check
        ):
            with self.assertRaisesRegex(RuntimeError, "probe unavailable"):
                aaa.run_job(request_path)
        status = json.loads((job_dir / "status.json").read_text())
        self.assertEqual(status["state"], "failed")
        self.assertEqual(status["outcome"], {"disarmed_confirmed": False})

    def test_finalization_cannot_archive_a_job_before_its_failure_is_published(self) -> None:
        job_dir = self.settings.jobs / ("b" * 32)
        job_dir.mkdir(parents=True)
        request = job_dir / "request.json"
        request.write_text(json.dumps({"kind": "check", "payload": {}, "workspace": str(self.workspace)}))
        write_json = aaa._write_json
        archive_attempts = []

        def write_status(path, value):
            if value.get("state") == "failed":
                with self.assertRaisesRegex(RuntimeError, "An AAA job is running"):
                    finalize(self.workspace, hardware_lease=aaa.hardware_lease())
                archive_attempts.append(path)
            write_json(path, value)

        with (
            patch.object(aaa.Settings, "for_workspace", return_value=self.settings),
            patch.object(aaa, "check_onboard", side_effect=RuntimeError("probe unavailable")),
            patch.object(aaa, "_write_json", side_effect=write_status),
            self.assertRaisesRegex(RuntimeError, "probe unavailable"),
        ):
            aaa.run_job(request)
        self.assertEqual(archive_attempts, [job_dir / "status.json"])
        result = finalize(self.workspace, hardware_lease=aaa.hardware_lease())
        with tarfile.open(result["archive"]) as archive:
            status = json.load(archive.extractfile(f"aaa/jobs/{job_dir.name}/status.json"))
        self.assertEqual(status["state"], "failed")
        self.assertIn("probe unavailable", status["error"])

    def test_status_reports_a_killed_worker_even_when_the_hardware_lease_is_held(self) -> None:
        job_id = "c" * 32
        job_dir = self.settings.jobs / job_id
        job_dir.mkdir(parents=True)
        request = job_dir / "request.json"
        request.write_text(json.dumps({"kind": "check", "payload": {}, "workspace": str(self.workspace)}))
        program = """
import sys
import time
from pathlib import Path
from unittest.mock import patch
from athena_ros2.aaa import workflow as aaa

root, request = map(Path, sys.argv[1:])
settings = aaa.Settings(root, root, root / 'workspace')
with (
    patch.object(aaa.Settings, 'for_workspace', return_value=settings),
    patch.object(aaa, '_aaa_runtime_directory', return_value=root / 'hardware'),
    patch.object(aaa, 'check_onboard', side_effect=lambda *_: time.sleep(30)),
):
    aaa.run_job(request)
"""
        status_path = job_dir / "status.json"
        with subprocess.Popen([sys.executable, "-c", program, str(self.root), str(request)]) as worker:
            try:
                deadline = time.monotonic() + 5
                while not status_path.is_file() and worker.poll() is None and time.monotonic() < deadline:
                    time.sleep(0.01)
                initial = aaa.read_job(job_id, self.settings)
                self.assertEqual(initial["state"], "running")
            finally:
                if worker.poll() is None:
                    worker.kill()
                worker.wait(timeout=5)

        with aaa.hardware_lease().open("a") as lease:
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            status = aaa.read_job(job_id, self.settings, wait_seconds=1, after_revision=initial["revision"])
        self.assertEqual(status["state"], "failed")
        self.assertEqual(status["phase"], "worker_interrupted")
        self.assertFalse(status["wait_timed_out"])
        self.assertIn("Hardware state is unconfirmed", status["error"])
        self.assertIn("AAA worker exited", write_index(self.workspace).read_text())

    def test_status_wait_returns_next_phase_and_reads_terminal_result(self) -> None:
        job_dir = self.settings.jobs / ("a" * 32)
        job_dir.mkdir(parents=True)
        path = job_dir / "status.json"
        status = {"job_id": job_dir.name, "kind": "deploy", "state": "running", "phase": "checking_pi_network"}
        aaa._write_json(path, status)
        initial = aaa.read_job(job_dir.name, self.settings)

        def finish_phase(_duration: float) -> None:
            aaa._set_job_phase(job_dir, "installing_on_pi")

        with patch.object(aaa.time, "sleep", side_effect=finish_phase) as sleep:
            changed = aaa.read_job(job_dir.name, self.settings, wait_seconds=20, after_revision=initial["revision"])
        sleep.assert_called_once()
        self.assertEqual(changed["phase"], "installing_on_pi")
        self.assertNotEqual(changed["revision"], initial["revision"])
        self.assertFalse(changed["wait_timed_out"])
        aaa._write_json(path, {**status, "state": "succeeded", "result": {"source_sha": "a" * 40}})
        terminal = aaa.read_job(job_dir.name, self.settings, wait_seconds=20, after_revision=changed["revision"])
        self.assertEqual(terminal["state"], "succeeded")
        self.assertEqual(terminal["result"]["source_sha"], "a" * 40)

    def test_status_wait_ignores_telemetry_and_surfaces_current_prompt(self) -> None:
        job_dir = self.settings.jobs / ("a" * 32)
        job_dir.mkdir(parents=True)
        aaa._write_json(job_dir / "status.json", {
            "job_id": job_dir.name, "kind": "prepare", "state": "running", "phase": "live_preflight",
            "run_id": job_dir.name, "started_at": 100.0,
        })
        prompt = {"run_id": job_dir.name, "id": "prompt", "kind": "aaa", "message": "Check pad placement",
                  "choices": ["READY", "CANCEL"], "answer": None, "created_at": 99.0}
        clock = 0.0

        def get_json(url: str, _timeout: float) -> dict:
            return dict(prompt) if url.endswith("/operator-prompt") else {"revision": clock}

        def advance(duration: float) -> None:
            nonlocal clock
            clock += duration

        with (
            patch.object(aaa, "_get_json", side_effect=get_json),
            patch.object(aaa.time, "monotonic", side_effect=lambda: clock),
            patch.object(aaa.time, "sleep", side_effect=advance),
        ):
            initial = aaa.read_job(job_dir.name, self.settings)
            self.assertNotIn("operator_action", initial)
            unchanged = aaa.read_job(job_dir.name, self.settings, wait_seconds=2, after_revision=initial["revision"])
            self.assertTrue(unchanged["wait_timed_out"])
            self.assertEqual(unchanged["revision"], initial["revision"])
            self.assertNotEqual(unchanged["dashboard"], initial["dashboard"])
            prompt["created_at"] = 101.0
            action = aaa.read_job(job_dir.name, self.settings, wait_seconds=2)
            self.assertEqual(action["operator_action"]["message"], "Check pad placement")
            self.assertFalse(action["wait_timed_out"])
            prompt["answer"] = "READY"
            answered = aaa.read_job(job_dir.name, self.settings, wait_seconds=2, after_revision=action["revision"])
            self.assertNotIn("operator_action", answered)
            self.assertFalse(answered["wait_timed_out"])

    def test_status_reports_flight_confirm_and_sh_only_for_current_run(self) -> None:
        job_dir = self.settings.jobs / ("a" * 32)
        job_dir.mkdir(parents=True)
        run_id = "b" * 32
        aaa._write_json(job_dir / "status.json", {
            "job_id": job_dir.name, "kind": "flight", "state": "running", "phase": "starting_flight",
            "run_id": run_id, "started_at": 100.0,
        })
        scenario = {"run_id": run_id, "scenario_id": "test-hover", "state": "awaiting_confirmation",
                    "confirmation_status": "pending", "confirmation_id": "card",
                    "timestamp": datetime.fromtimestamp(101, UTC).isoformat()}
        snapshot = {"scenario": scenario, "readiness": {"run_id": run_id, "scenario_id": "test-hover", "ready": True}}
        with (
            patch.object(aaa, "_get_json", side_effect=lambda url, _timeout: snapshot if url.endswith("/snapshot") else {}),
            patch.object(aaa.time, "time", return_value=102),
        ):
            self.assertEqual(aaa.read_job(job_dir.name, self.settings)["operator_action"]["kind"], "confirm_flight")
            scenario["state"] = "arming"
            self.assertEqual(aaa.read_job(job_dir.name, self.settings)["operator_action"]["kind"], "pull_sh")
            scenario["run_id"] = "other-run"
            self.assertNotIn("operator_action", aaa.read_job(job_dir.name, self.settings))

    def test_active_aaa_job_has_exclusive_hardware_access(self) -> None:
        job_dir = self.settings.jobs / ("a" * 32)
        job_dir.mkdir(parents=True)
        request = job_dir / "request.json"
        request.write_text(json.dumps({"kind": "prepare", "payload": {}, "workspace": str(self.workspace)}))
        self.hardware_state.mkdir()
        with (self.hardware_state / "hardware.lock").open("a") as active:
            fcntl.flock(active, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with patch.object(aaa.Settings, "for_workspace", return_value=self.settings), patch.object(aaa, "prepare") as prepare:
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
        with patch.object(aaa.Settings, "for_workspace", return_value=self.settings), patch.object(aaa, "flight") as flight:
            with self.assertRaisesRegex(ValueError, "current AAA preparation job"):
                aaa.run_job(request)
        flight.assert_not_called()


if __name__ == "__main__":
    unittest.main()


SAVED_FENCES = CONTAINER_PLATFORM / "scripts/aaa_launching/aaa_common.py"


@unittest.skipUnless(SAVED_FENCES.is_file(), "needs the drone_platform checkout with the saved AAA fences")
class SavedFenceTests(unittest.TestCase):
    """Preparation checks planned targets against the actual saved fence."""

    def setUp(self) -> None:
        self.settings = aaa.Settings(CONTAINER_PLATFORM, Path("/unused"), Path("/unused"))

    def test_alternative_fence_rejects_a_waypoint_past_its_east_edge(self) -> None:
        clearance = aaa.FENCE_TOLERANCE_M + aaa.ORIGIN_HORIZONTAL_TOLERANCE_M
        fence = aaa._fence_configuration(self.settings, "alternative")
        self.assertEqual(fence["profile"], "alternative")
        self.assertAlmostEqual(aaa.takeoff_heading_rad(fence), 0.0)
        aaa.check_targets(fence, [(2.0, 0.0, clearance)])
        with self.assertRaisesRegex(ValueError, "0.50 m outside the saved alternative AAA fence"):
            aaa.check_targets(fence, [(0.0, 2.0, clearance)])

    def test_saved_fences_match_the_original_launcher_projection(self) -> None:
        original = aaa._fence_configuration(self.settings, "original")
        self.assertEqual(original["takeoff_pose"], [0.0, 0.0, 0.0])
        self.assertAlmostEqual(aaa.takeoff_heading_rad(original), aaa.math.pi / 2)
        aaa.check_targets(original, [(0.0, 5.4, 0.5)])
        with self.assertRaisesRegex(ValueError, "only 0.40 m inside"):
            aaa.check_targets(original, [(0.0, 5.6, 0.5)])

    def test_forward_waypoints_reserve_room_for_launch_yaw_error(self) -> None:
        # 10 degrees of launch yaw error moves a 3 m forward waypoint about 0.52 m sideways.
        self.assertAlmostEqual(aaa._heading_drift_m({"forward_m": 3.0, "right_m": 0.0}), 0.523, places=3)
        self.assertEqual(aaa._heading_drift_m({"north_m": 3.0, "east_m": 0.0}), 0.0)
        fence = aaa._fence_configuration(self.settings, "alternative")
        base = aaa.FENCE_TOLERANCE_M + aaa.ORIGIN_HORIZONTAL_TOLERANCE_M
        # 2.2 m forward is 0.8 m inside the north edge: enough for 0.45 m, not for 0.45 m plus 0.38 m of yaw drift.
        waypoint = {"forward_m": 2.2, "right_m": 0.0}
        aaa.check_targets(fence, [(*aaa.waypoint_north_east(waypoint, 0.0), base)])
        with self.assertRaisesRegex(ValueError, "alternative AAA fence"):
            aaa.check_targets(fence, [(*aaa.waypoint_north_east(waypoint, 0.0), base + aaa._heading_drift_m(waypoint))])

    def test_portable_waypoints_use_the_takeoff_heading(self) -> None:
        # Facing Vicon +Y (alternative), forward is north.
        north, east = aaa.waypoint_north_east({"forward_m": 2.0, "right_m": 0.0}, 0.0)
        self.assertAlmostEqual(north, 2.0)
        self.assertAlmostEqual(east, 0.0)
