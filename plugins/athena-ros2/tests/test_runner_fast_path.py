"""Runner options preserve capture while simplifying test-owned flights."""

from __future__ import annotations

import io
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import Mock

import pytest
from simulation import runner

DRONE_SDF = """<sdf version="1.6"><model name="drone"><link name="base">
<collision name="body"><geometry><box><size>1 1 1</size></box></geometry></collision>
<sensor name="camera" type="camera"/><sensor name="depth" type="depth_camera"/>
<sensor name="lidar" type="gpu_lidar"/><sensor name="imu" type="imu"/>
<sensor name="mag" type="magnetometer"/><sensor name="pressure" type="air_pressure"/>
<sensor name="gps" type="navsat"/><sensor name="contact" type="contact"/>
</link><plugin filename="gz-sim-sensors-system"/></model></sdf>"""
WORLD_SDF = """<sdf version="1.6"><world name="environment">
<plugin filename="gz-sim-sensors-system"/><plugin filename="gz-sim-physics-system"/>
<model name="room"><link name="floor"><collision name="floor">
<geometry><box><size>10 10 1</size></box></geometry>
</collision><sensor name="room_camera" type="camera"/></link></model></world></sdf>"""


def _assets(tmp_path: Path) -> tuple[Path, Path]:
    drone = tmp_path / "drone.sdf"
    world = tmp_path / "world.sdf"
    drone.write_text(DRONE_SDF, encoding="utf-8")
    world.write_text(WORLD_SDF, encoding="utf-8")
    return drone, world


def test_nonvisual_sdfs_preserve_collisions_and_flight_sensors(tmp_path: Path) -> None:
    drone, world = _assets(tmp_path)
    run_dir = tmp_path / "run"
    run_dir.mkdir()

    prepared_drone, prepared_world = runner._nonvisual_sdfs(drone, world, run_dir)

    original_drone = ET.parse(drone).getroot()
    original_world = ET.parse(world).getroot()
    reduced_drone = ET.parse(prepared_drone).getroot()
    reduced_world = ET.parse(prepared_world).getroot()
    assert not reduced_drone.findall(".//sensor[@type='camera']")
    assert not reduced_drone.findall(".//sensor[@type='depth_camera']")
    assert not reduced_drone.findall(".//sensor[@type='gpu_lidar']")
    assert not reduced_world.findall(".//sensor[@type='camera']")
    assert {sensor.get("type") for sensor in reduced_drone.findall(".//sensor")} == {
        "imu", "magnetometer", "air_pressure", "navsat", "contact",
    }
    assert not reduced_world.findall(".//plugin[@filename='gz-sim-sensors-system']")
    assert not reduced_drone.findall(".//plugin[@filename='gz-sim-sensors-system']")
    assert runner._collision_geometry(original_drone) == runner._collision_geometry(reduced_drone)
    assert runner._collision_geometry(original_world) == runner._collision_geometry(reduced_world)
    assert drone.read_text() == DRONE_SDF
    assert world.read_text() == WORLD_SDF


def test_nonvisual_removes_world_sensor_system_when_drone_does_not_own_it(tmp_path: Path) -> None:
    drone, world = _assets(tmp_path)
    drone.write_text(
        DRONE_SDF.replace('<plugin filename="gz-sim-sensors-system"/>', ''),
        encoding="utf-8",
    )
    run_dir = tmp_path / "run"
    run_dir.mkdir()

    _prepared_drone, prepared_world = runner._nonvisual_sdfs(drone, world, run_dir)

    assert not ET.parse(prepared_world).getroot().findall(
        './/plugin[@filename="gz-sim-sensors-system"]'
    )


@pytest.mark.parametrize("separate_application", [False, True])
def test_runner_can_use_test_owned_or_separate_application(
    monkeypatch, tmp_path: Path, separate_application: bool,
) -> None:
    drone, world = _assets(tmp_path)
    workspace = tmp_path / "workspace"
    workspace.mkdir()
    lock = tmp_path / "simulation.lock"
    monkeypatch.setattr(runner, "SIMULATION_LOCK_PATH", lock)
    monkeypatch.setattr(runner, "_preflight", lambda *_args: None)
    monkeypatch.setattr(runner, "_source_revision", lambda *_args: None)
    monkeypatch.setattr(runner, "_source_env", lambda *_args: {})
    monkeypatch.setattr(runner, "_sim_bringup_source", lambda *_args: workspace / "src/sim_bringup")
    monkeypatch.setattr(runner, "_read_status", lambda *_args: {"phase": "ready"})
    monkeypatch.setattr(runner, "_cleanup_bringup_children", lambda *_args: {})
    monkeypatch.setattr(runner, "list_topics_with_status", lambda *_args: ["/fmu/out/vehicle_status"])
    monkeypatch.setattr(runner, "contact_topics", lambda *_args: [])
    monkeypatch.setattr(runner, "select_topics", lambda *_args: (["/fmu/out/vehicle_status"], []))
    monkeypatch.setattr(runner, "wait_for_recording", lambda *_args: True)
    monkeypatch.setattr(runner, "_stop", lambda *_args: 0)
    monkeypatch.setattr(runner, "_generate_flight_report", lambda *_args: None)
    monkeypatch.setattr(runner.time, "sleep", lambda *_args: None)
    validate_application = Mock()
    monkeypatch.setattr(runner, "_validate_application_launch", validate_application)

    commands: list[list[str]] = []

    def run_command(command, **_kwargs):
        commands.append(command)
        return subprocess.CompletedProcess(command, 0, stdout="/tmp/px4_msgs", stderr="")

    class Process:
        returncode = None

        def __init__(self, code):
            self.code = code

        def poll(self):
            return self.code

    started: list[list[str]] = []

    def start(command, **_kwargs):
        started.append(command)
        if command[:3] == ["ros2", "bag", "record"]:
            bag = Path(command[command.index("-o") + 1])
            bag.mkdir()
            (bag / "metadata.yaml").write_text("ok", encoding="utf-8")
        return Process((1 if not separate_application else 0) if command[0] == "python3" else None), io.BytesIO()

    monkeypatch.setattr(runner.subprocess, "run", run_command)
    monkeypatch.setattr(runner, "_start", start)
    launch = (
        runner.ApplicationLaunch(package="demo", file="demo.launch.py")
        if separate_application else None
    )

    result = runner.run_test(
        str(workspace), str(drone), str(world),
        runner.SpawnPose(x_m=0, y_m=0, z_m=0), launch,
        ["python3", "mission.py"], disable_rendering_sensors=True,
    )

    assert result["test_exit_code"] == (0 if separate_application else 1)
    if not separate_application:
        assert result["failure_summary"]["reason"] == "Test exited 1"
    assert result["preparation"]["disable_rendering_sensors"] is True
    assert Path(result["artifacts"]["effective_world_sdf"]).is_file()
    assert result["phase_seconds"]["test"] >= 0
    assert result["phase_seconds"]["finalization"] >= 0
    assert any(command[:3] == ["ros2", "launch", "sim_bringup"] for command in started)
    assert any(command[0] == "python3" for command in started)
    assert any(command[:3] == ["ros2", "launch", "demo"] for command in started) == separate_application
    assert any("--packages-up-to" in command for command in commands) == separate_application
    assert validate_application.called == separate_application
    assert ("application_launch" in result["phase_seconds"]) == separate_application
