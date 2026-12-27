"""Check the custom Atlas scenario staging used by Gazebo and AAA."""

import json

import pytest

from athena_ros2 import atlas_stage


@pytest.fixture
def stage_python_scenario(tmp_path, monkeypatch):
    manifest = json.dumps({
        "recording_topics": [],
        "scenarios": [{
            "scenario_id": "handoff",
            "feature_package": "offboard_demo",
            "scenario_deadline_seconds": 20,
            "steps": [{"step_id": "interrupt", "time_budget_seconds": 10}],
        }],
    })

    def stage(source):
        def git_show(_checkout, command, spec):
            assert command == "show"
            return manifest if spec.endswith("/manifest.json") else source

        monkeypatch.setattr(atlas_stage, "git", git_show)
        job_dir = tmp_path / "replay"
        return atlas_stage.stage_atlas(job_dir, tmp_path, "revision", "handoff", "offboard_demo")

    return stage


@pytest.mark.parametrize("expression", [
    "points[-1].timestamp - mode_exit.nav_state_timestamp",
    "status.nav_state_timestamp <= first.timestamp <= status.timestamp + 500_000",
    "position.timestamp >= status.nav_state_timestamp + 600_000",
])
def test_stage_rejects_direct_mixed_clock_assertions(stage_python_scenario, expression):
    source = f"def run(context, scenario):\n    return {expression}\n"
    with pytest.raises(ValueError, match=r"athena/aaa/handoff/scenario\.py:2:.*nav_state_timestamp"):
        stage_python_scenario(source)


def test_stage_allows_same_clock_timing(stage_python_scenario):
    source = (
        "def run(context, scenario):\n"
        "    boot_duration = exit_status.nav_state_timestamp - entry_status.nav_state_timestamp\n"
        "    ros_duration = last.timestamp - first.timestamp\n"
        "    return last.timestamp <= exit_status.timestamp + 50_000 and ros_duration <= boot_duration\n"
    )
    package, _ = stage_python_scenario(source)
    assert (package / "atlas_bringup/scenarios/handoff.py").read_text(encoding="utf-8").strip() == source.strip()
