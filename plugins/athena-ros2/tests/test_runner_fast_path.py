"""Runner options preserve capture while simplifying test-owned flights."""

from __future__ import annotations

import io
import json
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import Mock

import pytest

from athena_ros2.simulation import runner
from athena_ros2.simulation.config import DEV_DRONE_SDF, MODEL_ROOT
from ros_packages.sim_bringup.sim_bringup.startup import _sensor_bridges

DRONE_SDF = """<sdf version="1.6"><model name="drone"><link name="base">
<collision name="body"><geometry><box><size>1 1 1</size></box></geometry></collision>
<sensor name="camera" type="camera"/><sensor name="depth" type="depth_camera"/>
<sensor name="lidar" type="gpu_lidar"/><sensor name="imu" type="imu"/>
<sensor name="mag" type="magnetometer"/><sensor name="pressure" type="air_pressure"/>
<sensor name="gps" type="navsat"/><sensor name="contact" type="contact"/>
</link><plugin filename="gz-sim-sensors-system"/></model></sdf>"""
WORLD_SDF = """<sdf version="1.6"><world name="environment">
<plugin filename="gz-sim-sensors-system"/><plugin filename="gz-sim-physics-system"/>
<plugin filename="gz-sim-imu-system"/><plugin filename="gz-sim-magnetometer-system"/>
<plugin filename="gz-sim-air-pressure-system"/><plugin filename="gz-sim-navsat-system"/>
<spherical_coordinates><latitude_deg>47.4</latitude_deg><longitude_deg>8.5</longitude_deg></spherical_coordinates>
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


def test_bundled_dev_assets_resolve_after_nonvisual_preparation(tmp_path: Path) -> None:
    _, world = _assets(tmp_path)
    install = tmp_path / "install"
    install.mkdir()
    (install / "setup.bash").touch()
    runner._preflight(DEV_DRONE_SDF, world, 10)

    prepared, _ = runner._nonvisual_sdfs(DEV_DRONE_SDF, world, tmp_path)
    original = ET.parse(DEV_DRONE_SDF).getroot()
    nonvisual = ET.parse(prepared).getroot()
    asset_urls = [
        url for root in (original, nonvisual) for element in root.iter()
        if element.tag in {"uri", "albedo_map"}
        if (url := (element.text or "").strip()).startswith("model://")
    ]
    assert asset_urls
    assert all((MODEL_ROOT / url.removeprefix("model://")).is_file() for url in asset_urls)
    assert runner.contact_topics(prepared) == ["/drone/contact"]
    assert runner._collision_geometry(original) == runner._collision_geometry(nonvisual)

    camera_bridges = {
        "/rgb_camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
        "/rgb_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
    }
    assert camera_bridges <= set(_sensor_bridges(DEV_DRONE_SDF))
    assert camera_bridges.isdisjoint(_sensor_bridges(prepared))


def test_model_selection_errors_are_preflight_diagnostics(tmp_path: Path) -> None:
    result = runner.run_test(
        str(tmp_path), None, str(tmp_path / "world.sdf"),
        runner.SpawnPose(x_m=0, y_m=0, z_m=0), None, ["true"],
        drone_model="x500", headed=False,
    )
    assert result["last_phase"] == "preflight"
    assert "drone_sdf is required" in result["failure_summary"]["reason"]
    assert not result["process_exit_codes"]
    assert (tmp_path / "agent/athena/simulation" / result["run_id"] / "result.json").is_file()


@pytest.mark.parametrize(("separate_application", "use_dev_drone", "custom_drone"), [
    (False, False, True), (True, False, True), (False, True, False), (False, True, True),
])
def test_runner_can_use_test_owned_or_separate_application(
    monkeypatch, tmp_path: Path, separate_application: bool, use_dev_drone: bool, custom_drone: bool,
) -> None:
    drone, world = _assets(tmp_path)
    workspace = tmp_path / "workspace"
    workspace.mkdir()
    lock = tmp_path / "simulation.lock"
    monkeypatch.setattr(runner, "SIMULATION_LOCK_PATH", lock)
    monkeypatch.setattr(runner, "_preflight", lambda *_args, **_kwargs: set())
    monkeypatch.setattr(runner, "_source_revision", lambda *_args: None)
    source_env = Mock(side_effect=lambda *_args: {})
    monkeypatch.setattr(runner, "_source_env", source_env)
    monkeypatch.setattr(runner, "_read_status", lambda *_args: {"phase": "ready"})
    monkeypatch.setattr(runner, "_cleanup_bringup_children", lambda *_args: {})
    monkeypatch.setattr(runner, "list_topics_with_status", lambda *_args: ["/fmu/out/vehicle_status"])
    monkeypatch.setattr(runner, "contact_topics", lambda *_args: ["/drone/contact"])
    monkeypatch.setattr(runner, "select_topics", lambda *_args: (["/fmu/out/vehicle_status"], []))
    monkeypatch.setattr(runner, "wait_for_recording", lambda *_args: True)
    monkeypatch.setattr(runner, "stop_group", lambda *_args, **_kwargs: 0)
    monkeypatch.setattr(runner, "_observe_flight_end", lambda *_args, **_kwargs: {
        "landed": True, "disarmed": True, "recovery_attempted": False,
    })

    def report(_run_dir, _run_env, result):
        result["flight_report"] = {"summary": {
            "airborne_observed": True, "ended_landed_and_disarmed": True,
        }}

    monkeypatch.setattr(runner, "_generate_flight_report", report)
    monkeypatch.setattr(runner.time, "sleep", lambda *_args: None)
    validate_application = Mock()
    monkeypatch.setattr(runner, "_validate_application_launch", validate_application)

    commands: list[list[str]] = []
    real_run = subprocess.run

    def run_command(command, **kwargs):
        if command[0] == "git":
            return real_run(command, **kwargs)
        application_build = "--packages-up-to" in command
        assert source_env.call_count == (2 if separate_application and not application_build else 1)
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
        if command[:4] == ["ros2", "run", "sim_bringup", "contact_monitor"]:
            Path(command[command.index("--ready-file") + 1]).touch()
            Path(command[command.index("--output") + 1]).touch()
            Path(command[command.index("--complete-file") + 1]).touch()
        return Process((1 if not separate_application else 0) if command[:2] == ["python3", "mission.py"] else None), io.BytesIO()

    monkeypatch.setattr(runner.subprocess, "run", run_command)
    monkeypatch.setattr(runner, "_start", start)
    launch = (
        runner.ApplicationLaunch(package="demo", file="demo.launch.py")
        if separate_application else None
    )
    model_inputs = (
        {"drone_model": "dev_drone", "px4_parameters": {"MPC_THR_HOVER": 0.35}}
        if use_dev_drone else {}
    )

    result = runner.run_test(
        str(workspace), str(drone) if custom_drone else None, str(world),
        runner.SpawnPose(x_m=0, y_m=0, z_m=0), launch,
        ["python3", "mission.py"], disable_rendering_sensors=True, headed=False, **model_inputs,
    )

    assert result["test_exit_code"] == (0 if separate_application else 1)
    assert result["px4_msgs_ready"] is True
    if not separate_application:
        assert result["failure_summary"]["reason"] == "Test exited 1"
    else:
        assert result["diagnostics"] == []
    assert result["flight_completion"]["recorded_landing_and_disarm"] is True
    assert result["preparation"]["disable_rendering_sensors"] is True
    assert Path(result["artifacts"]["effective_world_sdf"]).is_file()
    assert result["phase_seconds"]["test"] >= 0
    assert result["phase_seconds"]["finalization"] >= 0
    bringup = next(command for command in started if command[:3] == ["ros2", "launch", "sim_bringup"])
    parameter_arg = next(arg for arg in bringup if arg.startswith("px4_parameters:="))
    launch_parameters = json.loads(parameter_arg.removeprefix("px4_parameters:="))
    assert result["inputs"]["px4_parameters"] == launch_parameters
    if use_dev_drone:
        assert result["inputs"]["drone_model"] == "dev_drone"
        selected_sdf = drone if custom_drone else DEV_DRONE_SDF
        assert result["inputs"]["drone_sdf"] == str(selected_sdf)
        assert result["inputs"]["drone_sha256"] == runner._sha256(selected_sdf)
        assert launch_parameters["CA_ROTOR0_PY"] == 0.126569
        assert launch_parameters["SIM_GZ_EC_MAX4"] == 2105
        assert launch_parameters["MPC_THR_HOVER"] == 0.35
    else:
        assert result["inputs"]["drone_model"] == "x500"
        assert result["inputs"]["drone_sdf"] == str(drone)
        assert launch_parameters == {}
    assert any(command[0] == "python3" for command in started)
    # The app runs under the feature supervisor, which kills it when Atlas takes over.
    supervised = [command for command in started if command[:4] == ["ros2", "run", "sim_bringup", "feature_supervisor"]]
    assert bool(supervised) == separate_application
    if separate_application:
        assert supervised[0][4:8] == ["--", "ros2", "launch", "demo"]
    assert any("--packages-up-to" in command for command in commands) == separate_application
    assert source_env.call_count == (3 if separate_application else 2)
    assert validate_application.called == separate_application
    assert ("application_launch" in result["phase_seconds"]) == separate_application


def test_the_application_runs_its_own_launch_under_the_feature_supervisor(monkeypatch) -> None:
    run = Mock()
    run.start.return_value.poll.return_value = None
    monkeypatch.setattr(runner.time, "sleep", lambda _seconds: None)
    launch = runner.ApplicationLaunch(package="demo", file="demo.launch.py", arguments={"speed": "1"})
    runner._start_application(run, launch)
    # No remaps: the app publishes to PX4 as it does on the Pi.
    assert run.start.call_args.args[1] == [
        "ros2", "run", "sim_bringup", "feature_supervisor", "--",
        "ros2", "launch", "demo", "demo.launch.py", "speed:=1",
    ]
    # An AAA replay also kills the app on an arm while no Atlas session is attached, as on the Pi.
    runner._start_application(run, launch, aaa_replay=True)
    assert run.start.call_args.args[1][:6] == [
        "ros2", "run", "sim_bringup", "feature_supervisor", "--kill-on-arm-without-atlas", "--",
    ]


def test_test_command_must_be_executable(tmp_path: Path) -> None:
    script = tmp_path / "scenario.py"
    script.write_text("print('ok')\n")
    with pytest.raises(ValueError, match="not executable"):
        runner._require_executable("./scenario.py", tmp_path)
    runner._require_executable("python3", tmp_path)
    script.chmod(0o755)
    runner._require_executable(str(script), tmp_path)


def test_preflight_names_missing_flight_sensor_systems(tmp_path: Path) -> None:
    _, world = _assets(tmp_path)
    world.write_text(
        WORLD_SDF.replace('<plugin filename="gz-sim-imu-system"/>', '').replace(
            '<plugin filename="gz-sim-navsat-system"/>', ''
        ),
        encoding="utf-8",
    )
    with pytest.raises(ValueError) as error:
        runner._preflight(DEV_DRONE_SDF, world, 10)
    message = str(error.value)
    assert '<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>' in message
    assert '<plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>' in message
    assert "magnetometer" not in message


@pytest.mark.parametrize("navsat", [True, False])
def test_preflight_requires_spherical_coordinates_for_simulated_sensors(tmp_path: Path, navsat: bool) -> None:
    _, world = _assets(tmp_path)
    drone = DEV_DRONE_SDF
    text = WORLD_SDF
    if not navsat:
        model = ET.parse(DEV_DRONE_SDF)
        link = model.find("./model/link[@name='base_link']")
        link.remove(link.find("sensor[@type='navsat']"))
        drone = tmp_path / "no_gps.sdf"
        model.write(drone, encoding="utf-8")
        text = text.replace('<plugin filename="gz-sim-navsat-system"/>', '')

    world.write_text(text, encoding="utf-8")
    runner._preflight(drone, world, 10)

    start = text.index("<spherical_coordinates>")
    end = text.index("</spherical_coordinates>") + len("</spherical_coordinates>")
    world.write_text(text[:start] + text[end:], encoding="utf-8")
    with pytest.raises(ValueError, match="spherical_coordinates") as error:
        runner._preflight(drone, world, 10)
    assert "magnetometer" in str(error.value)
    assert ("navsat" in str(error.value)) == navsat


def test_aaa_replay_requires_matching_px4_profile_parameters(monkeypatch, tmp_path):
    monkeypatch.setattr(runner, "_require_executable", lambda *_args: None)
    monkeypatch.setattr(runner, "_resolve_drone_sdf", lambda *_args: tmp_path / "drone.sdf")
    monkeypatch.setattr(runner, "_preflight", lambda *_args, **_kwargs: set())
    monkeypatch.setattr(runner, "aaa_vision_parameters", lambda: {
        "EKF2_EV_CTRL": 15, "EKF2_GPS_CTRL": 0, "MPC_THR_HOVER": 0.30,
    })

    def check(parameters, aaa=True):
        return runner._check_inputs(
            tmp_path, "dev_drone", None, tmp_path / "world.sdf", ["python3"], 60, None, parameters, False, aaa,
        )[1]

    with pytest.raises(ValueError, match="must not change EKF2_GPS_CTRL"):
        check({"EKF2_GPS_CTRL": 7, "MPC_XY_VEL_MAX": 1.0})
    with pytest.raises(ValueError, match="must not change COM_RC_IN_MODE"):
        check({"COM_RC_IN_MODE": 4})
    with pytest.raises(ValueError, match="must not change MPC_THR_HOVER"):
        check({"MPC_THR_HOVER": 0.31})
    # Restating the AAA value, tuning other parameters, or a non-AAA run are all allowed.
    assert check({"EKF2_EV_CTRL": 15, "MPC_XY_VEL_MAX": 1.0})["EKF2_GPS_CTRL"] == 0
    assert check({})["COM_RC_IN_MODE"] == 1
    assert check({})["MPC_THR_HOVER"] == 0.30
    assert check({"MPC_THR_HOVER": 0.30})["MPC_THR_HOVER"] == 0.30
    assert check({}, aaa=False)["MPC_THR_HOVER"] == 0.31
    assert check({"EKF2_GPS_CTRL": 7}, aaa=False)["EKF2_GPS_CTRL"] == 7


def test_aaa_replay_checks_for_a_barometer_only_when_the_model_has_one(monkeypatch, tmp_path: Path) -> None:
    _, world = _assets(tmp_path)
    monkeypatch.setattr(runner, "aaa_vision_parameters", lambda: {"EKF2_BARO_CTRL": 0})

    def check(drone: Path, *, aaa: bool = True, parameters: dict[str, int] | None = None):
        return runner._check_inputs(
            tmp_path, "dev_drone", str(drone), world, ["python3"], 10, None, parameters, False, aaa,
        )[1]

    assert "SYS_HAS_BARO" not in check(DEV_DRONE_SDF)

    model = ET.parse(DEV_DRONE_SDF)
    link = model.find("./model/link[@name='base_link']")
    link.remove(link.find("sensor[@type='air_pressure']"))
    drone = tmp_path / "no_barometer.sdf"
    model.write(drone, encoding="utf-8")
    world.write_text(WORLD_SDF.replace('<plugin filename="gz-sim-air-pressure-system"/>', ''), encoding="utf-8")

    assert check(drone)["SYS_HAS_BARO"] == 0
    with pytest.raises(ValueError, match="requires SYS_HAS_BARO=0"):
        check(drone, parameters={"SYS_HAS_BARO": 1})
    with pytest.raises(ValueError, match="missing PX4 sensors: air_pressure"):
        check(drone, aaa=False)

    monkeypatch.setattr(runner, "aaa_vision_parameters", lambda: {"EKF2_BARO_CTRL": 1})
    with pytest.raises(ValueError, match="missing PX4 sensors: air_pressure"):
        check(drone)
