"""Trace Athena timing and evidence with simulation and hardware mocked."""

import json
import subprocess
import tarfile
from pathlib import Path

import pytest

from athena_ros2.aaa import workflow as aaa_workflow
from athena_ros2.evaluation_log import EvaluationLog
from athena_ros2.runs import finalize
from athena_ros2.simulation import runner


def _rows(log: EvaluationLog) -> list[dict]:
    return [json.loads(line) for line in log.path.read_text().splitlines()]


def test_simulation_failure_and_archive_keep_the_evaluation_link(tmp_path: Path) -> None:
    result = runner.run_test(
        tmp_path, None, str(tmp_path / "world.sdf"),
        runner.SpawnPose(x_m=0, y_m=0, z_m=0), None, ["true"],
    )
    log = EvaluationLog(tmp_path, result["evaluation_id"])
    rows = _rows(log)
    linked = next(row["path"] for row in rows if row.get("role") == "simulation_result")
    assert (tmp_path / linked).is_file()
    assert rows[-1]["outcome"] == "failed"
    assert "simulation" in rows[-1]["phase_seconds"]

    archived = finalize(tmp_path)
    archive = _rows(log)[-1]
    assert archive["event"] == "artifacts_archived"
    assert tmp_path / archive["archive"] == Path(archived["archive"])
    assert not (tmp_path / linked).exists()
    with tarfile.open(archived["archive"]) as bundle:
        assert archive["members"][linked] in bundle.getnames()


def test_job_chain_links_rehearsal_and_each_flight_attempt(tmp_path: Path, monkeypatch) -> None:
    platform = tmp_path / "platform"
    atlas = tmp_path / "atlas"
    for marker in (platform / "scripts/aaa_launching/drone_in_AAA_launch", atlas / "scripts/startup_atlas_dashboard.py"):
        marker.parent.mkdir(parents=True)
        marker.touch()
    config = tmp_path / "athena.toml"
    config.write_text('[paths]\nplatform_root = "platform"\natlas_root = "atlas"\n')
    popen = aaa_workflow.subprocess.Popen

    def fake_worker(command, **kwargs):
        return None if "--run-job" in command else popen(command, **kwargs)

    monkeypatch.setattr(aaa_workflow.subprocess, "Popen", fake_worker)
    monkeypatch.setattr(aaa_workflow, "_aaa_runtime_directory", lambda: tmp_path / "aaa-runtime")
    log = EvaluationLog.start(tmp_path, "athena")
    rehearsal = tmp_path / "agent/athena/simulation/rehearsal/result.json"
    rehearsal.parent.mkdir(parents=True)
    rehearsal.write_text(json.dumps({"evaluation_id": log.id}))
    monkeypatch.setattr(aaa_workflow, "deploy", lambda *_: {"simulation_result": str(rehearsal)})
    monkeypatch.setattr(aaa_workflow, "prepare", lambda *_: {"scenario_id": "hover"})
    monkeypatch.setattr(aaa_workflow, "check_onboard", lambda *_: {"status": "passed"})

    def flight(settings, directory, _payload, *, evaluation):
        assert settings == aaa_workflow.Settings(platform, atlas, tmp_path)
        assert evaluation.id == log.id
        for folder, status in ((directory, "battery_change_required"), (directory / "resume-1", "passed")):
            result_path = folder / "flight/result.json"
            result_path.parent.mkdir(parents=True, exist_ok=True)
            result_path.write_text(json.dumps({
                "scenario_id": "hover", "status": status, "operator_waits": [{
                    "wait": "dashboard_approval", "started_ns": 10**9,
                    "finished_ns": 2 * 10**9, "outcome": "complete",
                }],
            }))
        return {"simulation_result": str(rehearsal), "deployed_source_sha": "source-revision"}

    monkeypatch.setattr(aaa_workflow, "_flight_with_battery_recovery", flight)

    def job(kind, payload):
        handle = aaa_workflow.start_job(kind, payload, str(tmp_path))
        request_path = Path(handle["status_path"]).with_name("request.json")
        if kind == "deploy":
            request = json.loads(request_path.read_text())
            del request["platform"], request["atlas"]
            request_path.write_text(json.dumps(request))
        if kind == "flight":
            config.write_text('[paths]\nplatform_root = "changed-platform"\n')
        aaa_workflow.run_job(request_path)
        state = json.loads(Path(handle["status_path"]).read_text())["state"]
        assert state == "succeeded"
        assert handle["evaluation_id"] == log.id
        return handle["job_id"]

    deploy = job("deploy", {"simulation_result_path": str(rehearsal)})
    prepare = job("prepare", {"deploy_job_id": deploy, "scenario_id": "hover"})
    checked = job("check", {"deploy_job_id": deploy})
    job("flight", {"prepare_job_id": prepare, "check_job_id": checked})
    rows = _rows(log)
    physical = [row for row in rows if row.get("role") == "aaa_result"]
    assert [row["outcome"] for row in physical] == ["battery_change_required", "passed"]
    assert {row["simulation_result"] for row in physical} == {str(rehearsal.relative_to(tmp_path))}
    assert {row["source_revision"] for row in physical} == {"source-revision"}
    assert [row["elapsed_seconds"] for row in rows if row["event"] == "wait_finished"] == [1, 1]
    assert len(list((tmp_path / "agent/evaluation").glob("*/events.jsonl"))) == 1


def test_battery_prompt_records_operator_cancellation(tmp_path: Path, monkeypatch) -> None:
    log = EvaluationLog.start(tmp_path, "athena")

    class Response:
        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

        def read(self):
            return b'{"accepted": true}'

    def post(request, **_):
        prompt.update(json.loads(request.data))
        return Response()

    prompt = {}
    monkeypatch.setattr(aaa_workflow, "urlopen", post)
    monkeypatch.setattr(aaa_workflow, "_get_json", lambda *_: {**prompt, "answer": "Cancel run"})
    with pytest.raises(RuntimeError, match="cancelled"):
        aaa_workflow._await_battery_change("flight", 5.0, log)
    assert _rows(log)[-1]["wait"] == "battery_change"
    assert _rows(log)[-1]["outcome"] == "cancelled"


def test_evaluation_files_do_not_dirty_a_git_workspace(tmp_path: Path) -> None:
    subprocess.run(["git", "init", "-q", str(tmp_path)], check=True)
    log = EvaluationLog.start(tmp_path, "athena")
    assert log.path.is_file()
    status = subprocess.check_output(
        ["git", "-C", str(tmp_path), "status", "--porcelain", "--untracked-files=all"], text=True,
    )
    assert status == ""
