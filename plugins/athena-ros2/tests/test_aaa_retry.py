"""Exercise the physical replay requirement without contacting aircraft hardware."""

import json
from dataclasses import dataclass
from pathlib import Path
from unittest.mock import patch

import pytest

from athena_ros2.aaa import server, workflow
from athena_ros2.aaa.retry import validate_retry_evidence
from athena_ros2.runs import finalize

BASELINE = "a" * 40
CANDIDATE = "b" * 40
PLATFORM = "c" * 40
DEPLOYMENT = "d" * 32
FAILED_FLIGHT = "e" * 32
SCENARIO = "vio-square"


def _write(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload), encoding="utf-8")


@dataclass
class Retry:
    settings: workflow.Settings
    request: dict
    report: dict
    report_path: Path

    def evidence(self, **changes: object) -> dict:
        _write(self.report_path, self.report | changes)
        return self.request | {"retry_evidence_path": str(self.report_path)}

    def validate(self, request: dict) -> dict | None:
        return validate_retry_evidence(self.settings.workspace, self.settings.jobs, SCENARIO, request)

    def flight(self, job_id: str, start: int, result: str, *, armed: bool = True) -> Path:
        folder = self.settings.jobs / job_id
        _write(folder / "request.json", {"job_id": job_id, "kind": "flight", "started_at": start})
        state = "succeeded" if result == "passed" else "failed"
        outcome_field = "result" if state == "succeeded" else "outcome"
        _write(folder / "status.json", {"job_id": job_id, "kind": "flight", "state": state, outcome_field: {
            "deploy_job_id": DEPLOYMENT, "scenario_id": SCENARIO, "deployed_source_sha": BASELINE,
            "artifact_dir": str(folder / "flight"), "runner_result": {"status": result, "flight_started": armed},
        }})
        return folder


@pytest.fixture
def retry(tmp_path: Path) -> Retry:
    settings = workflow.Settings(tmp_path / "platform", tmp_path / "atlas", tmp_path)
    request = {
        "repository_path": "src/drone_vio", "package_name": "drone_vio", "source_sha": CANDIDATE,
        "platform_sha": PLATFORM, "simulation_result_path": "result.json", "world_sha256": "0" * 64,
    }
    _write(settings.jobs / DEPLOYMENT / "status.json", {
        "job_id": DEPLOYMENT, "kind": "deploy", "state": "succeeded",
        "result": {"repository_path": request["repository_path"], "package_name": request["package_name"]},
    })
    case = Retry(settings, request, {}, tmp_path / "retry.json")
    bag = case.flight(FAILED_FLIGHT, 1, "failed") / "flight/rosbag"
    _write(bag / "metadata.yaml", {"rosbag2_bagfile_information": {
        "relative_file_paths": ["flight.mcap"],
        "topics_with_message_count": [{"topic_metadata": {"name": "/imu"}, "message_count": 15}],
    }})
    (bag / "flight.mcap").write_bytes(b"recorded data")
    case.report = {
        "verdict": "passed", "flight_job_id": FAILED_FLIGHT, "baseline_sha": BASELINE,
        "candidate_sha": CANDIDATE, "candidate_platform_sha": PLATFORM, "criterion": "Fresh odometry during warm-up",
        "bag": str(bag), "replay_command": "python3 replay.py", "window_s": [0, 5],
        "baseline_verdict": "failed", "baseline_result": "Longest gap 2.5 s", "candidate_result": "Longest gap 0.1 s",
    }
    return case


def test_retry_blocks_missing_failed_stale_and_wrong_bag_evidence(retry: Retry) -> None:
    with pytest.raises(ValueError, match="requires retry_evidence_path"):
        retry.validate(retry.request)
    cases = [({"verdict": "failed"}, "replay verdict"), ({"verdict": "inconclusive"}, "replay verdict"),
             ({"candidate_sha": BASELINE}, "exact candidate pins"), ({"bag": "another-bag"}, "recorded bag"),
             ({"baseline_verdict": "passed"}, "reproduce on the baseline")]
    for overrides, error in cases:
        with pytest.raises(ValueError, match=error):
            retry.validate(retry.evidence(**overrides))
    assert retry.validate(retry.evidence())["verdict"] == "passed"


def test_retry_accepts_documented_inapplicability(retry: Retry) -> None:
    report = {"verdict": "not_applicable", "reason": "closed_loop",
              "explanation": "Recorded motion was driven by the old controller.",
              "follow_up_check": "Check settling time with the candidate in Gazebo."}
    assert retry.validate(retry.evidence(**report))["verdict"] == "not_applicable"
    with pytest.raises(ValueError, match="follow_up_check"):
        retry.validate(retry.evidence(**(report | {"follow_up_check": ""})))
    report["reason"] = "missing_inputs"
    assert retry.validate(retry.evidence(**report, missing_topics=["/camera"]))["verdict"] == "not_applicable"
    with pytest.raises(ValueError, match="without recorded samples"):
        retry.validate(retry.evidence(**report, missing_topics=["/imu"]))
    report["reason"] = "no_usable_bag"
    with pytest.raises(ValueError, match="has a usable bag"):
        retry.validate(retry.evidence(**report))
    (Path(retry.report["bag"]) / "flight.mcap").unlink()
    assert retry.validate(retry.evidence(**report))["verdict"] == "not_applicable"


def test_only_a_subsequent_completed_physical_pass_clears_the_retry(retry: Retry) -> None:
    retry.flight("1" * 32, 2, "startup_failed", armed=False)
    retry.flight("2" * 32, 3, "cancelled")
    assert retry.validate(retry.evidence())["flight_job_id"] == FAILED_FLIGHT
    retry.flight("3" * 32, 4, "passed")
    assert retry.validate(retry.request) is None
    assert retry.validate(retry.request | {"repository_path": "src/other"}) is None


def test_finalization_retains_the_failure_needed_for_retry(retry: Retry) -> None:
    summary = finalize(retry.settings.workspace)
    assert {Path(item["folder"]).name for item in summary["kept"]} >= {FAILED_FLIGHT}
    assert retry.validate(retry.evidence())["flight_job_id"] == FAILED_FLIGHT


def test_preflight_and_worker_recheck_the_retry_report(retry: Retry) -> None:
    settings = retry.settings
    project_dir = str(settings.workspace)
    simulation = workflow.SimulationEvidence("result.json", "hash", SCENARIO, "vio.launch.py", {})
    deployment = workflow.ValidatedDeployment(settings.platform, settings.workspace, "platform", "feature", simulation, [])
    with (
        patch.object(server.Settings, "for_workspace", return_value=settings),
        patch.object(workflow, "_validate_deployment", return_value=deployment),
        patch.object(workflow, "_network_preflight", return_value={"pi_address": workflow.AAA_PI}) as network,
        patch.object(workflow, "_ssh", return_value=""),
        patch.object(server, "start_job") as queue,
    ):
        with pytest.raises(server.ToolError, match="requires retry_evidence_path"):
            server.preflight_onboard(project_dir=project_dir, **retry.request)
        network.assert_not_called()
        request = retry.evidence()
        preflight = server.preflight_onboard(project_dir=project_dir, **request)
        deploy = request | {"preflight_id": preflight["preflight_id"], "ground_setup_confirmed": True}
        server.deploy_onboard(project_dir=project_dir, **deploy)
        queue.assert_called_once()
        job = settings.jobs / "deploy-test"
        job.mkdir()
        retry.evidence(candidate_result="Edited after preflight")
        with patch.object(workflow, "_onboard_network") as onboard:
            with pytest.raises(ValueError, match="evidence changed"):
                workflow.deploy(settings, job, deploy)
            onboard.assert_not_called()
        with pytest.raises(server.ToolError, match="evidence changed"):
            server.deploy_onboard(project_dir=project_dir, **deploy)
        retry.evidence()
        retry.flight("4" * 32, 2, "failed")
        with pytest.raises(server.ToolError, match="match failed flight"):
            server.deploy_onboard(project_dir=project_dir, **deploy)
        queue.assert_called_once()
