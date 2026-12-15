"""The runner surfaces report evidence and generation errors."""

from __future__ import annotations

import fcntl
import json
import subprocess
from pathlib import Path
from unittest.mock import Mock

import pytest

from athena_ros2.simulation import runner


def test_runner_sources_ros_then_the_built_workspace(tmp_path: Path) -> None:
    assert runner._ros_setup_files(tmp_path) == [Path("/opt/ros/jazzy/setup.bash")]
    (tmp_path / "install").mkdir()
    (tmp_path / "install/setup.bash").touch()
    assert runner._ros_setup_files(tmp_path) == [
        Path("/opt/ros/jazzy/setup.bash"),
        tmp_path / "install/setup.bash",
    ]


@pytest.mark.parametrize(("kind", "timed_out", "attempted", "confirmed", "expected"), [
    ("flight", False, False, True, []),
    ("flight", False, True, True, ["required simulator recovery"]),
    ("flight", True, True, True, ["original timeout", "required simulator recovery"]),
    ("flight", True, True, False, ["original timeout", "required simulator recovery", "without verified touchdown"]),
    ("flight", False, False, False, ["without verified touchdown"]),
    ("failsafe", False, False, False, []),  # An asserted Hold can finish airborne in SITL.
    ("diagnostic", False, False, False, ["ground-only diagnostic"]),
])
def test_flight_completion_keeps_recovery_and_test_outcomes_separate(
    kind, timed_out, attempted, confirmed, expected,
) -> None:
    result = {
        "inputs": {"test_kind": kind},
        "flight_completion": {"landed": confirmed, "disarmed": confirmed, "recovery_attempted": attempted},
        "flight_report": {"summary": {"airborne_observed": True, "ended_landed_and_disarmed": confirmed}},
        "diagnostics": ["original timeout"] if timed_out else [],
    }
    runner._verify_flight_completion(result)
    assert len(result["diagnostics"]) == len(expected)
    assert all(fragment in diagnostic for fragment, diagnostic in zip(expected, result["diagnostics"]))


@pytest.mark.parametrize(("drone_model", "gear", "body"), [
    ("x500", ("base_link_collision_3", "base_link_collision_4"), "base_link_collision_0"),
    ("dev_drone", ("foot_0", "foot_3"), "frame"),
])
def test_auto_report_returns_compact_summary(
    monkeypatch, tmp_path: Path, drone_model: str, gear: tuple[str, str], body: str,
) -> None:
    (tmp_path / "scenario_events.jsonl").write_text("", encoding="utf-8")

    def generate(command, **_kwargs):
        assert command[-2:] == ["--events", str(tmp_path / "scenario_events.jsonl")]
        (tmp_path / "flight_report.json").write_text(json.dumps({
            "position_samples": 40, "status_samples": 5, "failsafe_observed": True,
            "final_nav_state": 18, "final_arming_state": 1, "final_landed": True,
            "contacts": [
                {"collision_a": f"drone::base_link::{gear[0]}",
                 "collision_b": "room::room_link::floor_collision",
                 "time_context": {"position_at_start": {"speed_m_s": 0.72}}},
                {"collision_a": f"drone::base_link::{gear[1]}",
                 "collision_b": "room::room_link::floor_collision",
                 "time_context": {"position_at_start": {"speed_m_s": 0.83}}},
                {"collision_a": f"drone::base_link::{body}",
                 "collision_b": "room::room_link::floor_collision",
                 "time_context": {"position_at_start": {"speed_m_s": 2.5}}},
                {"collision_a": f"drone::base_link::{gear[0]}",
                 "collision_b": "room::room_link::floor_collision",
                 "time_context": {"position_at_start": None}},
            ], "battery": {
                "/fmu/out/battery_status": {"readings": [{"values": {"remaining": 0.35}}]},
            },
        }), encoding="utf-8")
        return subprocess.CompletedProcess(command, 0, "", "")

    monkeypatch.setattr(runner.subprocess, "run", generate)
    result = {"artifacts": {}, "diagnostics": [], "inputs": {"drone_model": drone_model}}
    runner._generate_flight_report(tmp_path, {}, result)
    assert result["artifacts"]["flight_report"] == str(tmp_path / "flight_report.json")
    assert result["flight_report"]["summary"]["battery_first_remaining"] == {
        "/fmu/out/battery_status": 0.35,
    }
    assert result["flight_report"]["summary"]["max_gear_floor_contact_speed_m_s"] == 0.83
    assert result["diagnostics"] == []


def test_auto_report_failure_is_diagnostic(monkeypatch, tmp_path: Path) -> None:
    monkeypatch.setattr(runner.subprocess, "run", lambda command, **_kwargs:
                        subprocess.CompletedProcess(command, 1, "", "bag unreadable"))
    result = {"artifacts": {}, "diagnostics": []}
    runner._generate_flight_report(tmp_path, {}, result)
    assert "bag unreadable" in result["flight_report"]["error"]
    assert "flight_report" not in result["artifacts"]
    assert "Flight report generation failed" in result["diagnostics"][0]


def test_runner_releases_simulation_lock_when_finalization_fails(monkeypatch, tmp_path: Path) -> None:
    workspace = tmp_path / "workspace"
    workspace.mkdir()
    drone = tmp_path / "drone.sdf"
    world = tmp_path / "world.sdf"
    drone.write_text("drone", encoding="utf-8")
    world.write_text("world", encoding="utf-8")
    lock_path = tmp_path / "simulation.lock"
    monkeypatch.setattr(runner, "SIMULATION_LOCK_PATH", lock_path)
    monkeypatch.setattr(runner, "_preflight", lambda *_args, **_kwargs: set())
    monkeypatch.setattr(runner, "_source_revision", lambda *_args: None)
    monkeypatch.setattr(runner, "_effective_drone_sdf", lambda *_args: (drone, False))

    def fail_startup(*_args):
        raise RuntimeError("startup failed")

    def fail_cleanup(*_args):
        raise OSError("cleanup failed")

    monkeypatch.setattr(runner, "_source_env", fail_startup)
    monkeypatch.setattr(runner, "_cleanup_bringup_children", fail_cleanup)
    with pytest.raises(OSError, match="cleanup failed") as error:
        runner.run_test(
            str(workspace), str(drone), str(world),
            runner.SpawnPose(x_m=0, y_m=0, z_m=0),
            runner.ApplicationLaunch(package="example", file="example.launch.py"),
            ["true"],
        )
    assert error.value is not None
    with lock_path.open("w") as lock:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)


@pytest.mark.parametrize("test_kind", ["flight", "failsafe"])
def test_flight_fails_on_contacts_other_than_gear_on_floor(
    monkeypatch, tmp_path: Path, test_kind: str,
) -> None:
    def generate(command, **_kwargs):
        (tmp_path / "flight_report.json").write_text(json.dumps({"contacts": [
            {"collision_a": "drone::base_link::foot_0",
             "collision_b": "room::room_link::floor_collision", "time_context": {}},
            {"collision_a": "drone::base_link::base_link_collision",
             "collision_b": "pillar_1::link::collision",
             "time_context": {"start_seconds_from_bag_start": 21.4}},
        ]}), encoding="utf-8")
        return subprocess.CompletedProcess(command, 0, "", "")

    monkeypatch.setattr(runner.subprocess, "run", generate)
    result = {"artifacts": {}, "diagnostics": [],
              "inputs": {"drone_model": "dev_drone", "test_kind": test_kind}}
    runner._generate_flight_report(tmp_path, {}, result)
    assert result["flight_report"]["summary"]["unexpected_contacts"] == [
        "drone::base_link::base_link_collision with pillar_1::link::collision from 21.4 s",
    ]
    if test_kind == "flight":
        assert result["diagnostics"] == [
            (
                "Collision: contacts other than landing gear on the floor were recorded: "
                "drone::base_link::base_link_collision with pillar_1::link::collision from 21.4 s"
            ),
        ]
    else:
        assert result["diagnostics"] == []


@pytest.mark.parametrize(("started", "exit_code", "flushed", "complete"), [
    (False, None, False, False),
    (True, 1, False, False),
    (True, 0, True, False),
    (True, None, False, False),
    (True, None, True, True),
])
def test_flight_requires_contact_coverage_through_cleanup(monkeypatch, tmp_path, started, exit_code, flushed, complete):
    result = {"recording": {"ready": False, "contacts": {"topics": ["/drone/contact"] if started else [], "complete": False}},
              "diagnostics": []}
    run = runner._Run(tmp_path, tmp_path, {**result, "last_phase": "test_finished"})
    if started:
        run.processes["contact_monitor"] = Mock(poll=Mock(return_value=exit_code))

    def stop_monitor(*_args, **_kwargs):
        if flushed:
            (tmp_path / "contacts.jsonl").touch()
            (tmp_path / "contact_monitor_complete.flag").touch()
        return exit_code or -15

    monkeypatch.setattr(runner, "stop_group", stop_monitor)
    monkeypatch.setattr(runner, "_cleanup_bringup_children", lambda _: {})
    runner._stop_processes(run, "flight")
    assert result["recording"]["contacts"]["complete"] is complete
    assert bool(result["diagnostics"]) is not complete


def _failsafe_report(arming_state_name: str = "armed") -> dict:
    second = 1_000_000_000
    return {
        "state_transitions": [
            {"arming_state_name": "disarmed", "nav_state_name": "posctl", "failsafe": False, "wall_time_ns": 0},
            {"arming_state_name": "armed", "nav_state_name": "posctl", "failsafe": False, "wall_time_ns": 2 * second},
            {"arming_state_name": arming_state_name, "nav_state_name": "auto_loiter", "failsafe": True, "wall_time_ns": 40 * second},
            {"arming_state_name": arming_state_name, "nav_state_name": "auto_rtl", "failsafe": True, "wall_time_ns": 46 * second},
            {"arming_state_name": arming_state_name, "nav_state_name": "auto_land", "failsafe": False, "wall_time_ns": 49 * second},
            {"arming_state_name": "disarmed", "nav_state_name": "posctl", "failsafe": False, "wall_time_ns": 60 * second},
        ],
        "failsafe_flag_transitions": [
            {"changed_flags": {"gcs_connection_lost": True, "manual_control_signal_lost": True}, "wall_time_ns": 0},
            {"changed_flags": {"manual_control_signal_lost": False}, "wall_time_ns": 1 * second},
            {"changed_flags": {"offboard_control_signal_lost": True}, "wall_time_ns": 20 * second},
            {"changed_flags": {"manual_control_signal_lost": True}, "wall_time_ns": 39_900_000_000},
        ],
    }


def test_armed_failsafe_names_the_states_and_the_flags_that_tripped() -> None:
    assert runner._armed_failsafe(_failsafe_report()) == {
        "seconds_after_arming": 38.0,
        "nav_states": ["auto_loiter", "auto_rtl", "auto_land"],
        "flags": ["manual_control_signal_lost"],
    }
    assert runner._armed_failsafe(_failsafe_report("disarmed")) is None
    assert runner._armed_failsafe({"state_transitions": []}) is None


@pytest.mark.parametrize(("test_kind", "fails"), [("flight", True), ("failsafe", False)])
def test_flight_fails_on_an_unplanned_failsafe(monkeypatch, tmp_path: Path, test_kind: str, fails: bool) -> None:
    def generate(command, **_kwargs):
        (tmp_path / "flight_report.json").write_text(json.dumps(_failsafe_report()), encoding="utf-8")
        return subprocess.CompletedProcess(command, 0, "", "")

    monkeypatch.setattr(runner.subprocess, "run", generate)
    result = {"artifacts": {}, "diagnostics": [], "inputs": {"drone_model": "dev_drone", "test_kind": test_kind}}
    runner._generate_flight_report(tmp_path, {}, result)
    assert result["flight_report"]["summary"]["armed_failsafe"]["flags"] == ["manual_control_signal_lost"]
    if fails:
        assert len(result["diagnostics"]) == 1
        assert "Failsafe: PX4 entered a failsafe while armed 38.0 s after arming" in result["diagnostics"][0]
        assert "auto_loiter -> auto_rtl -> auto_land" in result["diagnostics"][0]
        assert "manual_control_signal_lost" in result["diagnostics"][0]
    else:
        assert result["diagnostics"] == []


def test_auto_report_returns_recorded_step_results(monkeypatch, tmp_path: Path) -> None:
    events = [
        {"event": "step_completed", "step": "hold", "wall_time_ns": 1,
         "result": {"duration_s": 5.01, "max_position_error_m": 0.118, "nav_state": 14}},
        {"event": "other", "step": "ignored"},
    ]
    (tmp_path / "scenario_events.jsonl").write_text(
        "\n".join(json.dumps(event) for event in events) + "\nnot json\n", encoding="utf-8",
    )
    monkeypatch.setattr(runner.subprocess, "run", lambda command, **_kwargs:
                        subprocess.CompletedProcess(command, 1, "", "bag unreadable"))
    result = {"artifacts": {}, "diagnostics": []}
    runner._generate_flight_report(tmp_path, {}, result)
    assert result["scenario_steps"] == [{"step": "hold", "result": events[0]["result"]}]
