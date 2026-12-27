"""Readable run folders and the workspace index of runs and jobs."""

import fcntl
import json
import os
import subprocess
import tarfile
import time
from datetime import datetime
from pathlib import Path
from unittest.mock import patch

import pytest

from athena_ros2 import runs as run_history
from athena_ros2.aaa import workflow as aaa
from athena_ros2.runs import finalize, folder_name, write_index
from athena_ros2.simulation import runner


def _write(path: Path, value: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value))


def test_folder_names_sort_by_time_and_show_what_ran() -> None:
    started = datetime(2026, 12, 9, 14, 16).astimezone()
    name = folder_name("flight", "Figure_Eight AAA", "09ba032636034b38a4bbf313601c1105", started)
    assert name == "2026-12-09_1416_flight_figure-eight-aaa_09ba0326"
    assert folder_name("check", None, "a" * 32, started) == "2026-12-09_1416_check_unnamed_aaaaaaaa"
    assert len(folder_name("sim", "x" * 200, "b" * 32, started).split("_")[3]) == 40


def test_index_lists_new_and_old_folders_and_links_the_aaa_chain(tmp_path: Path) -> None:
    athena = tmp_path / "agent/athena"
    runs = athena / "simulation"
    replay = runs / "2026-12-09_1300_sim_figure-eight-aaa_1111aaaa"
    _write(replay / "result.json", {
        "test_exit_code": 0, "timed_out": False, "inputs": {"aaa_scenario_id": "figure-eight-aaa"},
    })
    (replay / "scenario_pass.json").write_text("{}")
    _write(runs / "20261208T113656Z-5a3a542f/result.json", {
        "test_exit_code": 1, "timed_out": False,
        "inputs": {"test_kind": "flight", "application_launch": {"package": "athena_figure_eight_demo"}},
    })
    (runs / "2026-12-09_1310_sim_hover_2222bbbb").mkdir()
    deploy_id, prepare_id, flight_id = "d" * 32, "e" * 32, "f" * 32
    jobs = athena / "aaa/jobs"
    deploy = jobs / deploy_id  # a job from before readable names
    _write(deploy / "request.json", {"kind": "deploy", "payload": {
        "package_name": "athena_figure_eight_demo",
        "simulation_result_path": f"/home/ws/agent/athena/simulation/{replay.name}/result.json",
    }})
    _write(deploy / "status.json", {"job_id": deploy_id, "kind": "deploy", "state": "succeeded"})
    # Old job folders take their start time from request.json.
    started = datetime(2026, 12, 9, 13, 30).timestamp()
    os.utime(deploy / "request.json", (started, started))
    prepare = jobs / "2026-12-09_1400_prepare_figure-eight-aaa_eeeeeeee"
    _write(prepare / "request.json", {
        "job_id": prepare_id, "kind": "prepare", "label": "figure-eight-aaa",
        "payload": {"deploy_job_id": deploy_id, "scenario_id": "figure-eight-aaa"},
    })
    _write(prepare / "status.json", {"job_id": prepare_id, "kind": "prepare", "state": "succeeded"})
    flight = jobs / "2026-12-09_1416_flight_figure-eight-aaa_ffffffff"
    _write(flight / "request.json", {
        "job_id": flight_id, "kind": "flight", "label": "figure-eight-aaa",
        "payload": {"prepare_job_id": prepare_id, "check_job_id": "c" * 32},
    })
    _write(flight / "status.json", {
        "job_id": flight_id, "kind": "flight", "state": "failed", "error": "RuntimeError: Atlas | aborted; inspect /home/ws/agent/athena/x.log",
    })

    index = write_index(tmp_path).read_text()

    rows = [line for line in index.splitlines() if line.startswith("| 2026")]
    assert [row.split(" | ")[1] for row in rows] == [
        "AAA flight", "AAA prepare", "AAA deploy", "simulation", "simulation", "simulation",
    ]
    flight_row, prepare_row, deploy_row, hover_row, replay_row, legacy_row = rows
    assert "| failed: Atlas \\| aborted |" in flight_row
    assert f"[prepare 12-09 14:00](aaa/jobs/{prepare.name}/)" in flight_row
    assert f"[deploy 12-09 13:30](aaa/jobs/{deploy_id}/)" in prepare_row
    assert "test passed, AAA replay proof" in replay_row
    assert "no result yet" in hover_row
    assert f"[simulation 12-09 13:00](simulation/{replay.name}/)" in deploy_row
    assert "test failed (exit 1)" in legacy_row
    assert "athena_figure_eight_demo" in legacy_row


def test_jobs_start_in_readable_folders_that_their_id_still_finds(tmp_path: Path) -> None:
    settings = aaa.Settings(tmp_path / "platform", tmp_path / "atlas", tmp_path / "workspace")
    settings.workspace.mkdir()
    with patch.object(aaa.Settings, "for_workspace", return_value=settings), patch.object(aaa, "subprocess"):
        deploy = aaa.start_job("deploy", {"package_name": "new_sensor"}, str(settings.workspace))
        check = aaa.start_job("check", {"deploy_job_id": deploy["job_id"]}, str(settings.workspace))
    folder = Path(check["status_path"]).parent
    assert folder.name.endswith(f"_check_new-sensor_{check['job_id'][:8]}")
    assert aaa._job_dir(settings, check["job_id"]) == folder
    assert aaa.read_job(check["job_id"], settings)["state"] == "queued"
    index = (settings.workspace / "agent/athena/INDEX.md").read_text()
    assert f"aaa/jobs/{folder.name}/" in index


def test_simulation_run_folder_is_named_after_the_application(tmp_path: Path) -> None:
    application = runner.ApplicationLaunch(package="athena_figure_eight_demo", file="demo.launch.py")
    with patch.object(subprocess, "run", side_effect=OSError("no ROS here")):
        result = runner.run_test(
            str(tmp_path), None, str(tmp_path / "world.sdf"),
            runner.SpawnPose(x_m=0, y_m=0, z_m=0), application, ["true"], drone_model="x500",
        )
    assert "_sim_athena-figure-eight-demo_" in result["run_id"]
    assert result["run_id"] in (tmp_path / "agent/athena/INDEX.md").read_text()


def _job(jobs: Path, name: str, job_id: str, kind: str, state: str, payload: dict) -> Path:
    folder = jobs / name
    _write(folder / "request.json", {"job_id": job_id, "kind": kind, "label": "hover", "payload": payload})
    _write(folder / "status.json", {"job_id": job_id, "kind": kind, "state": state})
    return folder


def _sim(runs: Path, name: str, exit_code: int | None) -> Path:
    folder = runs / name
    result = {} if exit_code is None else {"test_exit_code": exit_code, "timed_out": False, "inputs": {"aaa_scenario_id": "hover"}}
    if result:
        _write(folder / "result.json", result)
    else:
        folder.mkdir(parents=True)
    (folder / "bag.mcap").write_bytes(b"recording")
    return folder


def _finished_workspace(tmp_path: Path) -> dict[str, Path]:
    athena = tmp_path / "agent/athena"
    runs, jobs = athena / "simulation", athena / "aaa/jobs"
    old_replay = _sim(runs, "2026-12-09_1000_sim_hover_10000000", 0)
    replay = _sim(runs, "2026-12-09_1100_sim_hover_11000000", 0)
    failed_sim = _sim(runs, "2026-12-09_1200_sim_hover_12000000", 1)
    newest_sim = _sim(runs, "2026-12-09_1800_sim_hover_18000000", 0)
    abandoned = _sim(runs, "2026-12-09_0900_sim_hover_09000000", None)
    old_deploy = _job(jobs, "2026-12-09_1010_deploy_hover_1a000000", "1a" + "0" * 30, "deploy", "succeeded",
                      {"simulation_result_path": f"/home/ws/agent/athena/simulation/{old_replay.name}/result.json"})
    old_flight = _job(jobs, "2026-12-09_1020_flight_hover_1b000000", "1b" + "0" * 30, "flight", "succeeded",
                      {"prepare_job_id": "1a" + "0" * 30})
    deploy = _job(jobs, "2026-12-09_1300_deploy_hover_d0000000", "d" + "0" * 31, "deploy", "succeeded",
                  {"simulation_result_path": f"/home/ws/agent/athena/simulation/{replay.name}/result.json"})
    check = _job(jobs, "2026-12-09_1310_check_hover_c0000000", "c" + "0" * 31, "check", "succeeded",
                 {"deploy_job_id": "d" + "0" * 31})
    prepare = _job(jobs, "2026-12-09_1320_prepare_hover_e0000000", "e" + "0" * 31, "prepare", "succeeded",
                   {"deploy_job_id": "d" + "0" * 31})
    failed_prepare = _job(jobs, "2026-12-09_1315_prepare_hover_e1000000", "e1" + "0" * 30, "prepare", "failed",
                          {"deploy_job_id": "d" + "0" * 31})
    flight = _job(jobs, "2026-12-09_1330_flight_hover_f0000000", "f" + "0" * 31, "flight", "succeeded",
                  {"prepare_job_id": "e" + "0" * 31, "check_job_id": "c" + "0" * 31})
    failed_flight = _job(jobs, "2026-12-09_1400_flight_hover_f1000000", "f1" + "0" * 30, "flight", "failed",
                         {"prepare_job_id": "e" + "0" * 31, "check_job_id": "c" + "0" * 31})
    commands = athena / "commands"
    commands.mkdir()
    old_log, new_log = commands / "old.log", commands / "new.log"
    old_log.write_text("done")
    new_log.write_text("maybe still running")
    two_hours_ago = time.time() - 7200
    os.utime(old_log, (two_hours_ago, two_hours_ago))
    return {
        "kept": [replay, newest_sim, deploy, check, prepare, flight],
        "archived": [old_replay, failed_sim, abandoned, old_deploy, old_flight, failed_prepare, failed_flight],
        "old_log": old_log, "new_log": new_log,
    }


def test_finalize_archives_all_but_the_proof_chain_and_newest_passing_run(tmp_path: Path) -> None:
    folders = _finished_workspace(tmp_path)
    athena = tmp_path / "agent/athena"
    lease = tmp_path / "runtime/hardware.lock"

    result = finalize(tmp_path, hardware_lease=lease)
    kept = {item["folder"]: item["reason"] for item in result["kept"]}
    assert set(kept) == {str(folder.relative_to(athena)) for folder in folders["kept"]}
    assert "newest passing AAA flight of hover" in kept[f"aaa/jobs/{folders['kept'][2].name}"]
    assert kept[f"simulation/{folders['kept'][1].name}"] == "newest passing simulation of hover"
    assert set(result["archived"]) == {str(folder.relative_to(athena)) for folder in folders["archived"]}
    assert result["archived_command_logs"] == 1
    archive = Path(result["archive"])
    assert archive.parent == athena / "archive"
    assert all(folder.is_dir() for folder in folders["kept"])
    assert not any(folder.exists() for folder in folders["archived"])
    assert not folders["old_log"].exists()
    assert folders["new_log"].exists()
    with tarfile.open(archive) as tar:
        names = set(tar.getnames())
        before = tar.extractfile("INDEX.md").read().decode()
    assert {"INDEX.md", "commands/old.log", f"simulation/{folders['archived'][1].name}/bag.mcap"} <= names
    assert folders["archived"][4].name in before
    index = (athena / "INDEX.md").read_text()
    assert folders["archived"][4].name not in index
    assert f"[{archive.name}](archive/{archive.name})" in index
    assert finalize(tmp_path, hardware_lease=lease)["archive"] is None, "nothing left to archive"


def test_finalize_refuses_while_a_run_or_job_is_in_progress(tmp_path: Path) -> None:
    _finished_workspace(tmp_path)
    lease = tmp_path / "runtime/hardware.lock"
    lease.parent.mkdir()
    with lease.open("a") as held:
        fcntl.flock(held, fcntl.LOCK_EX)
        with pytest.raises(RuntimeError, match="An AAA job is running"):
            finalize(tmp_path, hardware_lease=lease)
    running = folder_name("sim", "hover", "9" * 32)
    (tmp_path / "agent/athena/simulation" / running).mkdir()
    with pytest.raises(RuntimeError, match=f"{running} has no result yet"):
        finalize(tmp_path, hardware_lease=lease)
    assert (tmp_path / "agent/athena/aaa/jobs/2026-12-09_1400_flight_hover_f1000000").is_dir()


def test_finalize_keeps_the_current_preparation_so_it_can_still_fly(tmp_path: Path) -> None:
    _finished_workspace(tmp_path)
    athena = tmp_path / "agent/athena"
    jobs = athena / "aaa/jobs"
    # After the passing flight: a new deploy, a failed and a passing check, and a prepare not flown yet.
    replay = _sim(athena / "simulation", "2026-12-09_1700_sim_hover_17000000", 0)
    deploy = _job(jobs, "2026-12-09_1730_deploy_hover_d2000000", "d2" + "0" * 30, "deploy", "succeeded",
                  {"simulation_result_path": f"/home/ws/agent/athena/simulation/{replay.name}/result.json"})
    failed_check = _job(jobs, "2026-12-09_1735_check_hover_c2000000", "c2" + "0" * 30, "check", "failed",
                        {"deploy_job_id": "d2" + "0" * 30})
    check = _job(jobs, "2026-12-09_1740_check_hover_c3000000", "c3" + "0" * 30, "check", "succeeded",
                 {"deploy_job_id": "d2" + "0" * 30})
    prepare = _job(jobs, "2026-12-09_1745_prepare_hover_e2000000", "e2" + "0" * 30, "prepare", "succeeded",
                   {"deploy_job_id": "d2" + "0" * 30, "scenario_id": "hover"})
    lease = tmp_path / "runtime/hardware.lock"
    preparation = tmp_path / "runtime/prepared.json"
    _write(preparation, {"job_id": "e2" + "0" * 30, "workspace": str(tmp_path / "elsewhere")})

    elsewhere = finalize(tmp_path, hardware_lease=lease, preparation=preparation)
    assert f"aaa/jobs/{prepare.name}" not in {item["folder"] for item in elsewhere["kept"]}
    assert not prepare.exists(), "another workspace's preparation protects nothing here"

    # Rebuild the same chain and name it as this workspace's preparation.
    replay = _sim(athena / "simulation", replay.name, 0)
    for folder, job_id, kind, state, payload in (
        (deploy, "d2", "deploy", "succeeded",
         {"simulation_result_path": f"/home/ws/agent/athena/simulation/{replay.name}/result.json"}),
        (failed_check, "c2", "check", "failed", {"deploy_job_id": "d2" + "0" * 30}),
        (check, "c3", "check", "succeeded", {"deploy_job_id": "d2" + "0" * 30}),
        (prepare, "e2", "prepare", "succeeded", {"deploy_job_id": "d2" + "0" * 30, "scenario_id": "hover"}),
    ):
        _job(jobs, folder.name, job_id + "0" * 30, kind, state, payload)
    _write(preparation, {"job_id": "e2" + "0" * 30, "workspace": str(tmp_path)})

    result = finalize(tmp_path, hardware_lease=lease, preparation=preparation)
    kept = {item["folder"]: item["reason"] for item in result["kept"]}
    for folder in (prepare, check, deploy, replay):
        assert "current AAA preparation of hover" in kept[str(folder.relative_to(athena))]
        assert folder.is_dir()
    assert not failed_check.exists()
    with patch.object(aaa, "_aaa_runtime_directory", return_value=preparation.parent):
        assert aaa.current_preparation() == preparation


def test_finalize_uses_the_flight_verdict_and_exact_start_time(tmp_path: Path) -> None:
    root = tmp_path / "agent/athena/simulation"
    started = datetime(2026, 12, 9, 12, 0).timestamp()
    older = root / "2026-12-09_1200_sim_hover_ffffffff"
    passing = root / "2026-12-09_1200_sim_hover_00000001"
    failed = root / "2026-12-09_1200_sim_hover_00000002"
    for seconds, run in enumerate((older, passing, failed)):
        result = {"test_exit_code": 0, "started_at": started + seconds, "inputs": {"test_kind": "flight"}}
        if run == failed:
            result["diagnostics"] = ["Flight ended without verified touchdown and disarm."]
        _write(run / "result.json", result)

    assert "test failed: Flight ended without verified touchdown and disarm." in write_index(tmp_path).read_text()
    finalize(tmp_path)
    assert passing.is_dir()
    assert not older.exists() and not failed.exists()


def test_finalize_holds_both_locks_during_archive_creation(tmp_path: Path, monkeypatch) -> None:
    folder = tmp_path / "agent/athena/simulation/2026-12-09_1200_sim_hover_11111111"
    _write(folder / "result.json", {"test_exit_code": 1})
    lease_path = tmp_path / "hardware.lock"
    workspace_lock_path = tmp_path / "agent/athena/workspace.lock"
    open_archive = tarfile.open

    def check_locks(*args, **kwargs):
        for path in (lease_path, workspace_lock_path):
            with path.open("a") as contender, pytest.raises(BlockingIOError):
                fcntl.flock(contender, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return open_archive(*args, **kwargs)

    monkeypatch.setattr(run_history.tarfile, "open", check_locks)
    assert finalize(tmp_path, hardware_lease=lease_path)["archive"]


def test_finalize_never_overwrites_an_archive_created_in_the_same_second(tmp_path: Path, monkeypatch) -> None:
    class FixedDateTime(datetime):
        @classmethod
        def now(cls, tz=None):
            return datetime(2026, 12, 9, 16, 0, tzinfo=tz)

    monkeypatch.setattr(run_history, "datetime", FixedDateTime)
    root = tmp_path / "agent/athena/simulation"
    archives = []
    for suffix in ("11111111", "22222222"):
        folder = root / f"2026-12-09_1200_sim_hover_{suffix}"
        _write(folder / "result.json", {"test_exit_code": 1})
        archives.append(Path(finalize(tmp_path)["archive"]))
    assert archives[0] != archives[1]
    for archive, suffix in zip(archives, ("11111111", "22222222"), strict=True):
        with tarfile.open(archive) as bundle:
            assert any(f"{suffix}/result.json" in path for path in bundle.getnames())


def test_job_status_preserves_a_result_written_as_the_worker_exits(tmp_path: Path) -> None:
    path = tmp_path / "status.json"
    (tmp_path / run_history.JOB_WORKER_LOCK).touch()
    completed = {"state": "succeeded", "result": {"ok": True}}
    _write(path, completed)
    assert run_history.observed_job_status(path, {"state": "running"}) == completed


def test_simulation_status_tracks_the_worker_and_recovers_a_result(tmp_path: Path) -> None:
    progress = {"state": "running", "phase": "test", "revision": "1"}
    _write(tmp_path / "status.json", progress)
    with (tmp_path / run_history.JOB_WORKER_LOCK).open("a+") as worker:
        fcntl.flock(worker, fcntl.LOCK_EX)
        assert run_history.simulation_job_status(tmp_path) == progress
    assert run_history.simulation_job_status(tmp_path)["phase"] == "worker_interrupted"

    result = tmp_path / "result.json"
    _write(result, {"test_exit_code": 0})
    observed = run_history.simulation_job_status(tmp_path)
    assert observed["state"] == "succeeded"
    assert observed["result_path"] == str(result)


def test_a_job_whose_worker_never_started_is_reported_failed(tmp_path: Path) -> None:
    path = tmp_path / "status.json"
    queued = {"state": "queued"}
    _write(path, queued)
    _write(tmp_path / "request.json", {"started_at": time.time()})
    assert run_history.observed_job_status(path, queued) == queued
    _write(tmp_path / "request.json", {"started_at": time.time() - run_history.ABANDONED_QUEUE.total_seconds() - 1})
    observed = run_history.observed_job_status(path, queued)
    assert observed["state"] == "failed" and observed["phase"] == "worker_not_started"
