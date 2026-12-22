"""Run Codex-authored tests beside a bounded Gazebo/PX4 bringup."""

from __future__ import annotations

import fcntl
import hashlib
import json
import math
import os
import re
import shlex
import shutil
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path

from pydantic import BaseModel, Field, field_validator

from athena_ros2 import defaults
from athena_ros2.atlas_stage import atlas_build_args, stage_atlas
from athena_ros2.evaluation_log import EvaluationLog
from athena_ros2.paths import ATLAS_BRINGUP, FEATURE_SUPERVISOR, SIM_BRINGUP
from athena_ros2.processes import stop_group, stop_groups, tail
from athena_ros2.runs import folder_name, simulation_passed, update_index
from athena_ros2.simulation import config
from athena_ros2.simulation.aaa_vision import aaa_vicon_origin, aaa_vision_parameters
from athena_ros2.simulation.dependencies import build_underlay
from athena_ros2.simulation.evidence import (
    contact_topics,
    list_topics_with_status,
    select_topics,
    wait_for_recording,
)
from athena_ros2.simulation.jobs import job_folder, publish_status
from athena_ros2.simulation.sdf import gazebo_model_paths, write_sdf
from athena_ros2.workspace import (
    cache_dir,
    colcon_sources,
    git,
    is_launch_filename,
    ros_packages,
)
from ros_packages.sim_bringup.sim_bringup.feature_supervisor import (
    ARM_WATCH_FLAGS,
    ARM_WATCH_WITHOUT_ATLAS,
)

SIMULATION_LOCK_PATH = Path("/tmp/athena-ros2-simulation.lock")
RENDERING_SENSOR_TYPES = {
    "camera", "depth_camera", "rgbd_camera", "segmentation_camera",
    "thermal_camera", "wide_angle_camera", "lidar", "gpu_lidar",
}
# World systems that drive the drone's PX4 flight sensors, keyed by SDF sensor type.
FLIGHT_SENSOR_SYSTEMS = {
    "imu": ("gz-sim-imu-system", "gz::sim::systems::Imu"),
    "magnetometer": ("gz-sim-magnetometer-system", "gz::sim::systems::Magnetometer"),
    "air_pressure": ("gz-sim-air-pressure-system", "gz::sim::systems::AirPressure"),
    "navsat": ("gz-sim-navsat-system", "gz::sim::systems::NavSat"),
}


class SpawnPose(BaseModel):
    """Gazebo world pose in metres and radians."""

    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float = 0.0

    @field_validator("x_m", "y_m", "z_m", "yaw_rad")
    @classmethod
    def finite(cls, value: float) -> float:
        if not math.isfinite(value):
            raise ValueError("spawn pose values must be finite")
        return value


class ApplicationLaunch(BaseModel):
    """ROS launch entry point for the implementation under test."""

    package: str = Field(min_length=1)
    file: str = Field(min_length=1)
    arguments: dict[str, str] = Field(default_factory=dict)


def _validate_application_launch(
    application: ApplicationLaunch, workspace: Path, environment: dict[str, str], *, workspace_install: Path | None = None,
) -> None:
    """Catch package installation mistakes before Gazebo and PX4 start."""

    if not is_launch_filename(application.file):
        raise ValueError("application_launch.file must be an installed launch filename without a path.")
    prefix = subprocess.run(
        ["ros2", "pkg", "prefix", application.package],
        env=environment, capture_output=True, text=True, timeout=10, check=False,
    )
    if prefix.returncode:
        raise ValueError(f"Application package {application.package!r} is not installed in the ROS workspace.")
    installed_prefix = Path(prefix.stdout.strip()).resolve()
    if workspace_install is not None:
        if not installed_prefix.is_relative_to(workspace_install.resolve()):
            raise ValueError(f"Application package {application.package!r} did not resolve to this run's fresh install.")
    elif not installed_prefix.is_relative_to((workspace / "install").resolve()):
        raise ValueError(f"Application package {application.package!r} is not installed in this workspace.")
    launch_file = installed_prefix / "share" / application.package / "launch" / application.file
    if not launch_file.is_file():
        raise ValueError(f"Application launch file is not installed: {launch_file}")


def _join_paths(*values: str | Path | None) -> str:
    """Join search paths in order, dropping empty and repeated entries."""

    parts: list[str] = []
    for value in values:
        for part in str(value or "").split(os.pathsep):
            if part and part not in parts:
                parts.append(part)
    return os.pathsep.join(parts)


def ros_runtime_environment(workspace: Path | None = None, *, clean_ros: bool = False) -> dict[str, str]:
    """Keep the MCP's Python venv out of ROS subprocesses and expose bundled models.

    `gz sim` resolves model:// URIs through GZ_SIM_RESOURCE_PATH, while
    `gz sdf` (SDFormat) only reads SDF_PATH, so both carry the bundled roots.
    """

    environment = os.environ.copy()
    gazebo_model_paths(environment, workspace)
    if clean_ros:
        prefixes = [
            Path(prefix) for name in ("AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH")
            for prefix in environment.get(name, "").split(os.pathsep) if prefix
        ]
        if workspace is not None:
            prefixes.append(workspace / "install")
        environment["PATH"] = os.pathsep.join(
            part for part in environment.get("PATH", "").split(os.pathsep)
            if part and not any(Path(part).is_relative_to(prefix) for prefix in prefixes)
        )
        # The ROS base setup repopulates these without any inherited workspace hooks.
        for name in (
            "AMENT_PREFIX_PATH", "AMENT_CURRENT_PREFIX", "COLCON_PREFIX_PATH", "COLCON_CURRENT_PREFIX",
            "CMAKE_PREFIX_PATH", "ROS_PACKAGE_PATH", "PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH",
            "PKG_CONFIG_PATH", "CPATH", "CPLUS_INCLUDE_PATH", "LIBRARY_PATH",
        ):
            environment.pop(name, None)
    virtual_env = environment.pop("VIRTUAL_ENV", None)
    environment.pop("UV_PROJECT_ENVIRONMENT", None)
    if virtual_env:
        venv_bin = str(Path(virtual_env) / "bin")
        environment["PATH"] = os.pathsep.join(
            part for part in environment.get("PATH", "").split(os.pathsep)
            if part != venv_bin
        )
    return environment


def _ros_setup_files(workspace: Path) -> list[Path]:
    files = [Path("/opt/ros/jazzy/setup.bash")]
    if (workspace / "install/setup.bash").is_file():
        files.append(workspace / "install/setup.bash")
    return files


def _sha256(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def _write_json(path: Path, value: object) -> None:
    """Replace a JSON file in one step, so readers never see a partial document."""

    temporary = path.with_name(f".{path.name}.{uuid.uuid4().hex[:8]}")
    temporary.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temporary.replace(path)


def _read_status(path: Path) -> dict[str, object]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    return value if isinstance(value, dict) else {}


def _cleanup_bringup_children(status_path: Path) -> dict[str, bool]:
    """Stop child process groups even when ros2 launch exits before its node."""

    status = _read_status(status_path)
    pids: dict[str, int] = {}
    if isinstance(status.get("supervisor_pid"), int):
        pids["supervisor"] = status["supervisor_pid"]
    children = status.get("processes", {})
    if isinstance(children, dict):
        pids.update({
            str(name): value["pid"] for name, value in children.items()
            if isinstance(value, dict) and isinstance(value.get("pid"), int)
        })
    return stop_groups(pids)


def _source_env(setup_files: list[Path], inherited: dict[str, str]) -> dict[str, str]:
    source_commands = " && ".join(f"source {shlex.quote(str(path))} >/dev/null" for path in setup_files)
    result = subprocess.run(
        ["bash", "-c", f"{source_commands} && env -0"],
        env=inherited,
        capture_output=True,
        timeout=20,
        check=False,
    )
    if result.returncode:
        raise RuntimeError("Unable to source ROS workspace: " + result.stderr.decode(errors="replace")[-1000:])
    environment = {}
    for entry in result.stdout.split(b"\0"):
        if not entry or b"=" not in entry:
            continue
        key, value = entry.split(b"=", 1)
        environment[key.decode(errors="surrogateescape")] = value.decode(errors="surrogateescape")
    return environment


def _start(command: list[str], *, env: dict[str, str], cwd: Path, log_path: Path) -> tuple[subprocess.Popen[bytes], object]:
    log = log_path.open("ab", buffering=0)
    try:
        process = subprocess.Popen(
            command,
            env=env,
            cwd=cwd,
            stdout=log,
            stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL,
            start_new_session=True,
        )
    except BaseException:
        log.close()
        raise
    return process, log


def _effective_drone_sdf(drone: Path, world: Path, run_dir: Path) -> tuple[Path, bool]:
    """Avoid loading the Gazebo Sensors system twice for configurator SDFs."""

    world_element = ET.parse(world).getroot().find("world")
    if world_element is None or not any(
        plugin.get("filename") == "gz-sim-sensors-system"
        for plugin in world_element.findall("plugin")
    ):
        return drone, False
    tree = ET.parse(drone)
    model = tree.getroot().find("model")
    assert model is not None  # Checked by _preflight.
    duplicate_plugins = [
        plugin for plugin in model.findall("plugin")
        if plugin.get("filename") == "gz-sim-sensors-system"
    ]
    if not duplicate_plugins:
        return drone, False
    for plugin in duplicate_plugins:
        model.remove(plugin)
    effective = run_dir / "effective_drone.sdf"
    write_sdf(tree, effective)
    return effective, True


def _collision_geometry(root: ET.Element) -> list[tuple[str | None, str, str]]:
    return [
        (collision.get("name"), ET.canonicalize(ET.tostring(geometry), strip_text=True),
         (collision.findtext("pose") or "").strip())
        for collision in root.findall(".//collision")
        if (geometry := collision.find("geometry")) is not None
    ]


def _nonvisual_sdfs(drone: Path, world: Path, run_dir: Path) -> tuple[Path, Path]:
    """Remove only rendering sensors, leaving flight sensors and collisions intact."""

    drone_tree = ET.parse(drone)
    world_tree = ET.parse(world)
    drone_root, world_root = drone_tree.getroot(), world_tree.getroot()
    drone_collisions = _collision_geometry(drone_root)
    world_collisions = _collision_geometry(world_root)
    flight_sensors = [
        ET.canonicalize(ET.tostring(sensor), strip_text=True)
        for sensor in drone_root.findall(".//sensor")
        if (sensor.get("type") or "").lower() not in RENDERING_SENSOR_TYPES
    ]
    world_element = world_root.find("world")
    if world_element is None:
        raise ValueError("The room SDF needs a world named 'environment'.")
    for root in (drone_root, world_root):
        for parent in root.iter():
            for sensor in list(parent.findall("sensor")):
                if (sensor.get("type") or "").lower() in RENDERING_SENSOR_TYPES:
                    parent.remove(sensor)
    # The Gazebo Sensors system exists for rendering sensors. PX4's IMU,
    # magnetometer, pressure, and GPS use their separate world systems.
    for parent in (drone_root.find("model"), world_element):
        if parent is not None:
            for plugin in list(parent.findall("plugin")):
                if plugin.get("filename") == "gz-sim-sensors-system":
                    parent.remove(plugin)
    observed_flight_sensors = [
        ET.canonicalize(ET.tostring(sensor), strip_text=True)
        for sensor in drone_root.findall(".//sensor")
    ]
    if (
        drone_collisions != _collision_geometry(drone_root)
        or world_collisions != _collision_geometry(world_root)
        or flight_sensors != observed_flight_sensors
    ):
        raise RuntimeError("Nonvisual SDF preparation changed flight sensors or collision geometry.")
    effective_drone = run_dir / "nonvisual_drone.sdf"
    effective_world = run_dir / "nonvisual_world.sdf"
    write_sdf(drone_tree, effective_drone)
    write_sdf(world_tree, effective_world)
    written_drone = ET.parse(effective_drone).getroot()
    written_world = ET.parse(effective_world).getroot()
    if (
        _collision_geometry(written_drone) != drone_collisions
        or _collision_geometry(written_world) != world_collisions
        or [
            ET.canonicalize(ET.tostring(sensor), strip_text=True)
            for sensor in written_drone.findall(".//sensor")
        ] != flight_sensors
    ):
        raise RuntimeError("Nonvisual SDF output changed flight sensors or collision geometry.")
    return effective_drone, effective_world


def _resolve_drone_sdf(drone_model: defaults.DroneModel, drone_sdf: str | None) -> Path:
    if drone_sdf:
        return Path(drone_sdf).expanduser().resolve()
    if drone_model == "dev_drone":
        return config.DEV_DRONE_SDF
    raise ValueError("drone_sdf is required for the X500-compatible model.")


def _preflight(drone: Path, world: Path, timeout_seconds: int, *, allow_missing_barometer: bool = False) -> set[str]:
    if not drone.is_file() or not world.is_file():
        raise ValueError("The selected drone SDF and world_sdf must be existing files in this container.")
    if not 1 <= timeout_seconds <= defaults.SIMULATION_MAX_TEST_TIMEOUT_SECONDS:
        raise ValueError(f"timeout_seconds must be between 1 and {defaults.SIMULATION_MAX_TEST_TIMEOUT_SECONDS}.")
    try:
        drone_model = ET.parse(drone).getroot().find("model")
        world_element = ET.parse(world).getroot().find("world")
    except ET.ParseError as exc:
        raise ValueError(f"Unable to parse simulation SDF: {exc}") from exc
    if drone_model is None or drone_model.get("name") != "drone":
        raise ValueError("The PX4 drone SDF needs a model named 'drone'.")
    if world_element is None or world_element.get("name") != "environment":
        raise ValueError("The room SDF needs a world named 'environment'.")
    motor_plugins = [
        item
        for item in drone_model.findall(".//plugin")
        if item.get("filename") == "gz-sim-multicopter-motor-model-system"
    ]
    if len(motor_plugins) != 4:
        raise ValueError("The PX4 quadrotor requires four Gazebo motor model plugins in the drone SDF.")
    sensor_types = {(sensor.get("type") or "").lower() for sensor in drone_model.findall(".//sensor")}
    required = {"imu", "magnetometer"}
    if not allow_missing_barometer:
        required.add("air_pressure")
    missing = required - sensor_types
    if missing:
        raise ValueError("The drone SDF is missing PX4 sensors: " + ", ".join(sorted(missing)))
    world_systems = {item.get("filename") for item in world_element.findall("plugin")}
    absent = [
        (filename, name)
        for sensor_type, (filename, name) in FLIGHT_SENSOR_SYSTEMS.items()
        if sensor_type in sensor_types and filename not in world_systems
    ]
    geodetic_sensors = sensor_types & {"navsat", "magnetometer"}
    if geodetic_sensors and world_element.find("spherical_coordinates") is None:
        sensor_names = ", ".join(sorted(geodetic_sensors))
        raise ValueError(
            f"The world SDF needs <spherical_coordinates> for simulated sensors ({sensor_names}). "
            "Generate the world as described in sdf-inputs.md."
        )
    if absent:
        lines = "\n".join(f'  <plugin filename="{filename}" name="{name}"/>' for filename, name in absent)
        raise ValueError(
            "The world SDF lacks Gazebo systems for sensors declared in the drone SDF. "
            "Generate the world as described in sdf-inputs.md, or add these inside <world>:\n" + lines
        )
    return sensor_types


SIMULATION_HANDOFF = (
    "Use this simulation pass as evidence and continue any remaining validation in the agreed "
    "plan, including supervised AAA when in scope."
)


def _flight_passed(result: dict) -> bool:
    return result.get("inputs", {}).get("test_kind") == "flight" and simulation_passed(result)


def _validate_px4_parameters(values: dict[str, int | float] | None) -> dict[str, int | float]:
    parameters = values or {}
    for name, value in parameters.items():
        if re.fullmatch(r"[A-Z][A-Z0-9_]{0,31}", name) is None:
            raise ValueError(f"Invalid PX4 parameter name: {name!r}.")
        if name == "UXRCE_DDS_SYNCT":
            raise ValueError("UXRCE_DDS_SYNCT is managed by the Gazebo clock scaffold.")
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f"PX4 parameter {name} needs a finite numeric value.")
    return parameters


_FAILSAFE_FLAG_LOOKBACK_NS = 5_000_000_000
_FAILSAFE_FLAG_SLACK_NS = 500_000_000


def _armed_failsafe(report: dict) -> dict | None:
    """Describe the first PX4 failsafe while armed, with the flags that tripped just before it."""

    transitions = report.get("state_transitions") or []
    armed = [item for item in transitions if item.get("arming_state_name") == "armed"]
    first = next((item for item in armed if item.get("failsafe")), None)
    if first is None:
        return None
    activated = int(first.get("wall_time_ns") or 0)
    nav_states, active = [], False
    for item in transitions:
        if item is first:
            active = True
        if active:
            name = str(item.get("nav_state_name") or item.get("nav_state"))
            if not nav_states or nav_states[-1] != name:
                nav_states.append(name)
            if not item.get("failsafe") and item is not first:
                break
    flags: list[str] = []
    for item in (report.get("failsafe_flag_transitions") or [])[1:]:
        at = int(item.get("wall_time_ns") or 0)
        if activated - _FAILSAFE_FLAG_LOOKBACK_NS <= at <= activated + _FAILSAFE_FLAG_SLACK_NS:
            flags.extend(name for name, value in (item.get("changed_flags") or {}).items()
                         if value is True and name not in flags)
    arming_ns = int(armed[0].get("wall_time_ns") or activated)
    return {
        "seconds_after_arming": (activated - arming_ns) / 1e9,
        "nav_states": nav_states,
        "flags": flags,
    }


MAX_SCENARIO_STEPS = 50


def _scenario_steps(events_path: Path) -> list[dict[str, object]]:
    """Return the test's recorded step results, so reports quote what the test measured."""

    steps = []
    for line in events_path.read_text(encoding="utf-8", errors="replace").splitlines():
        try:
            event = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(event, dict) and event.get("event") == "step_completed":
            steps.append({"step": event.get("step"), "result": event.get("result") or {}})
    return steps[-MAX_SCENARIO_STEPS:]


def _gear_collisions(drone_model: str | None) -> set[str]:
    if drone_model == "dev_drone":
        return {"foot_0", "foot_1", "foot_2", "foot_3"}
    return {"base_link_collision_3", "base_link_collision_4"}


def _generate_flight_report(run_dir: Path, run_env: dict[str, str], result: dict[str, object]) -> None:
    """Summarize a finalized bag without hiding a report failure from the caller."""

    report_path = run_dir / "flight_report.json"
    inputs = result.get("inputs") or {}
    command = ["python3", str(SIM_BRINGUP / "sim_bringup" / "flight_report.py"), str(run_dir),
               "--output", str(report_path)]
    spawn_yaw = (inputs.get("spawn_pose") or {}).get("yaw_rad")
    if spawn_yaw is not None:
        command.append(f"--spawn-yaw={float(spawn_yaw)!r}")
    for option, key in (("--run-id", "run_id"), ("--last-phase", "last_phase")):
        if result.get(key):
            command.append(f"{option}={result[key]}")
    events_path = run_dir / "scenario_events.jsonl"
    if events_path.is_file():
        command.extend(["--events", str(events_path)])
        result["scenario_steps"] = _scenario_steps(events_path)
    try:
        completed = subprocess.run(command, env=run_env, cwd=run_dir,
                                   capture_output=True, text=True, timeout=120, check=False)
        if completed.returncode:
            raise RuntimeError((completed.stderr or completed.stdout).strip()[-600:]
                               or f"flight_report exited {completed.returncode}")
        report = json.loads(report_path.read_text(encoding="utf-8"))
        summary = {key: report.get(key) for key in (
            "position_samples", "status_samples", "failsafe_observed",
            "final_nav_state", "final_arming_state", "final_landed",
            "airborne_observed", "ended_landed_and_disarmed",
        )}
        contacts = report.get("contacts", [])
        summary["contact_count"] = len(contacts)
        gear_collisions = _gear_collisions(inputs.get("drone_model"))
        gear_floor_speeds: list[float] = []
        unexpected: list[str] = []
        for contact in contacts:
            pair = (contact.get("collision_a", ""), contact.get("collision_b", ""))
            context = contact.get("time_context") or {}
            if (any("floor_collision" in name for name in pair)
                    and any(name.rsplit("::", 1)[-1] in gear_collisions for name in pair)):
                speed = (context.get("position_at_start") or {}).get("speed_m_s")
                if isinstance(speed, (int, float)) and math.isfinite(speed):
                    gear_floor_speeds.append(float(speed))
            else:
                start = context.get("start_seconds_from_bag_start")
                unexpected.append(f"{pair[0]} with {pair[1]}" + (
                    f" from {start:.1f} s" if isinstance(start, (int, float)) else ""
                ))
        summary["unexpected_contacts"] = unexpected
        flight = inputs.get("test_kind") == "flight"
        if unexpected and flight:
            result["diagnostics"].append(
                "Collision: contacts other than landing gear on the floor were recorded: "
                + "; ".join(unexpected[:5])
            )
        failsafe = _armed_failsafe(report)
        summary["armed_failsafe"] = failsafe
        if failsafe and flight:
            result["diagnostics"].append(
                f"Failsafe: PX4 entered a failsafe while armed {failsafe['seconds_after_arming']:.1f} s "
                f"after arming ({' -> '.join(failsafe['nav_states'])}); flags that tripped: "
                f"{', '.join(failsafe['flags']) or 'none recorded'}. A flight scenario must finish "
                "without an unplanned failsafe; use test_kind='failsafe' when the plan tests one."
            )
        summary["max_gear_floor_contact_speed_m_s"] = (
            round(max(gear_floor_speeds), 3) if gear_floor_speeds else None
        )
        summary["battery_first_remaining"] = {
            topic: values["readings"][0]["values"].get("remaining")
            for topic, values in report.get("battery", {}).items()
            if values.get("readings")
        }
        result["artifacts"]["flight_report"] = str(report_path)
        result["flight_report"] = {"path": str(report_path), "summary": summary}
    except (OSError, ValueError, KeyError, TypeError, AttributeError, RuntimeError,
            subprocess.TimeoutExpired) as exc:
        result["flight_report"] = {"path": str(report_path), "error": f"{type(exc).__name__}: {exc}"}
        result["diagnostics"].append("Flight report generation failed: " + result["flight_report"]["error"])


def _observe_flight_end(run_dir: Path, run_env: dict[str, str], recover: bool) -> dict:
    evidence_path = run_dir / "flight_end.json"
    log_path = run_dir / "flight_end.log"
    command = ["python3", str(Path(__file__).with_name("finish_flight.py")), str(evidence_path)]
    if recover:
        command.append("--recover")
    # Use the bundled PX4 helper with the active workspace's ROS message types.
    helper_path = str(SIM_BRINGUP)
    if python_path := run_env.get("PYTHONPATH"):
        helper_path += os.pathsep + python_path
    try:
        with log_path.open("wb") as log:
            subprocess.run(
                command, env={**run_env, "PYTHONPATH": helper_path}, cwd=run_dir,
                stdout=log, stderr=subprocess.STDOUT, timeout=65, check=True,
            )
        return json.loads(evidence_path.read_text(encoding="utf-8"))
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        return {"error": f"Flight end check failed ({exc}); inspect {log_path}."}


def _verify_flight_completion(result: dict) -> None:
    kind = result["inputs"]["test_kind"]
    completion = result["flight_completion"]
    summary = result.get("flight_report", {}).get("summary", {})
    completion["airborne_observed"] = summary.get("airborne_observed") is True
    completion["recorded_landing_and_disarm"] = summary.get("ended_landed_and_disarmed") is True
    if kind == "diagnostic" and completion["airborne_observed"]:
        result["diagnostics"].append("A ground-only diagnostic recorded an airborne vehicle.")
    if kind != "flight":
        return
    if completion.get("recovery_attempted"):
        result["diagnostics"].append("The flight test ended armed and required simulator recovery.")
    if not all(completion.get(field) is True for field in (
        "airborne_observed", "recorded_landing_and_disarm", "landed", "disarmed",
    )):
        error = completion.get("error", "Check the flight report and recorded PX4 state.")
        result["diagnostics"].append(f"Flight ended without verified touchdown and disarm after takeoff. {error}")


def _require_executable(program: str, workspace: Path) -> None:
    # A bare command name is resolved through PATH by the OS; only check explicit paths.
    if "/" not in program:
        return
    path = Path(program) if Path(program).is_absolute() else workspace / program
    if path.is_file() and not os.access(path, os.X_OK):
        raise ValueError(
            f"Test command {program} is not executable. Run chmod +x on it or pass "
            f'["python3", "{program}"] as test_argv.'
        )


def _source_revision(workspace: Path, source_repository_path: str | None) -> dict[str, object] | None:
    if source_repository_path is None:
        return None
    source = Path(source_repository_path).expanduser().resolve()
    if not source.is_dir() or not (source == workspace or source.is_relative_to(workspace / "src")):
        raise ValueError("source_repository_path must be the workspace or a checkout under workspace/src")
    root = git(source, "rev-parse", "--show-toplevel", required=False)
    if root is None or Path(root).resolve() != source:
        raise ValueError("source_repository_path must name the root of its Git checkout")
    status = git(source, "--no-optional-locks", "status", "--porcelain=v1", "--untracked-files=all")
    return {"repository_path": str(source), "sha": git(source, "rev-parse", "HEAD"), "dirty": bool(status)}


def _require_application_in_source(source_repository_path: str, package: str) -> Path:
    source = Path(source_repository_path).expanduser().resolve()
    # Check the feature's files. A dependency checkout or staged harness can sit inside the workspace Git root.
    files = git(source, "ls-files", "--cached", "--others", "--exclude-standard", "-z",
                "--", "package.xml", ":(glob)**/package.xml")
    for name in filter(None, files.split("\0")):
        manifest = source / name
        if not manifest.is_file() or not manifest.resolve().is_relative_to(source):
            continue
        if ET.parse(manifest).getroot().findtext("name") == package:
            return manifest.parent
    raise ValueError(f"The application package {package} is not in {source}")


def _tree_digest(root: Path, ros_distro: str) -> str:
    digest = hashlib.sha256(ros_distro.encode() + b"\0")
    for path in sorted(root.rglob("*")):
        if path.is_file() and "__pycache__" not in path.parts and path.suffix != ".pyc":
            digest.update(str(path.relative_to(root)).encode() + b"\0" + _sha256(path).encode())
    return digest.hexdigest()[:16]


class _Run:
    """One simulation run: its result document, started processes, open logs, and phase timing."""

    def __init__(self, workspace: Path, run_dir: Path, result: dict) -> None:
        self.workspace = workspace
        self.run_dir = run_dir
        self.result = result
        self.status_path = run_dir / "startup_status.json"
        self.processes: dict[str, subprocess.Popen[bytes]] = {}
        self.logs: list = []
        self.env: dict[str, str] | None = None
        self.workspace_install: Path | None = None
        self._phase_started = time.monotonic()

    def close_phase(self) -> None:
        now = time.monotonic()
        self.result["phase_seconds"][self.result["last_phase"]] = round(now - self._phase_started, 3)
        self._phase_started = now

    def enter_phase(self, name: str) -> None:
        self.close_phase()
        self.result["last_phase"] = name
        self.publish_phase(name)

    def publish_phase(self, name: str) -> None:
        if (self.run_dir / "status.json").is_file():
            publish_status(self.run_dir, name)

    def start(self, name: str, command: list[str]) -> subprocess.Popen[bytes]:
        """Start a process in its own group, logging to <name>.log in the run directory."""

        log_path = self.run_dir / f"{name}.log"
        process, log = _start(command, env=self.env, cwd=self.workspace, log_path=log_path)
        self.processes[name] = process
        self.logs.append(log)
        self.result["artifacts"][f"{name}_log"] = str(log_path)
        return process


def _check_inputs(
    workspace: Path, drone_model: defaults.DroneModel, drone_sdf: str | None, world: Path,
    test_argv: list[str] | None, timeout_seconds: int, record_topics: list[str] | None,
    px4_parameters: dict[str, int | float] | None, headed: bool, aaa: bool = False,
) -> tuple[Path, dict[str, int | float]]:
    """Reject unusable inputs before anything starts; return the drone SDF and PX4 parameters."""

    if not test_argv or any(not isinstance(part, str) or not part for part in test_argv):
        raise ValueError("test_argv must be a non-empty list of command arguments.")
    _require_executable(test_argv[0], workspace)
    if headed and not os.environ.get("DISPLAY"):
        raise ValueError("No local X11 or XWayland display is available to Athena for headed Gazebo.")
    if record_topics and any(not topic.startswith("/") for topic in record_topics):
        raise ValueError("record_topics must contain absolute ROS topic names.")
    drone = _resolve_drone_sdf(drone_model, drone_sdf)
    parameters = _validate_px4_parameters(px4_parameters)
    if drone_model == "dev_drone":
        aaa_parameters = {**aaa_vision_parameters(), "COM_RC_IN_MODE": 1} if aaa else {}
        if conflicts := sorted(
            name for name, value in parameters.items() if name in aaa_parameters and value != aaa_parameters[name]
        ):
            raise ValueError("An AAA replay must not change " + ", ".join(conflicts) + ".")
        parameters = {**config.DEV_DRONE_PX4_PARAMETERS, **aaa_parameters, **parameters}
    allow_missing_barometer = aaa and drone_model == "dev_drone" and parameters.get("EKF2_BARO_CTRL") == 0
    sensor_types = _preflight(drone, world, timeout_seconds, allow_missing_barometer=allow_missing_barometer)
    if allow_missing_barometer and "air_pressure" not in sensor_types:
        # PX4 checks for barometer data at arming independently of EKF fusion.
        if parameters.get("SYS_HAS_BARO", 0) != 0:
            raise ValueError("An AAA replay without an air-pressure sensor requires SYS_HAS_BARO=0.")
        parameters["SYS_HAS_BARO"] = 0
    return drone, parameters


def _acquire_simulation_lock():
    # PX4, XRCE, and the Gazebo service names are shared across workspaces.
    lock = SIMULATION_LOCK_PATH.open("w")
    try:
        fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        lock.close()
        raise RuntimeError("Another Athena simulation run is active in this container.") from exc
    return lock


def _prepare_sdfs(run: _Run, drone: Path, world: Path, disable_rendering_sensors: bool) -> tuple[Path, Path]:
    prepared_drone, effective_world = (
        _nonvisual_sdfs(drone, world, run.run_dir) if disable_rendering_sensors else (drone, world)
    )
    effective_drone, normalized = _effective_drone_sdf(prepared_drone, effective_world, run.run_dir)
    run.result["preparation"] = {
        "effective_drone_sdf": str(effective_drone),
        "effective_world_sdf": str(effective_world),
        "disable_rendering_sensors": disable_rendering_sensors,
        "removed_duplicate_sensors_plugin": normalized,
    }
    if normalized or disable_rendering_sensors:
        run.result["artifacts"]["effective_drone_sdf"] = str(effective_drone)
    if disable_rendering_sensors:
        run.result["artifacts"]["effective_world_sdf"] = str(effective_world)
    return effective_drone, effective_world


def _build_application(
    run: _Run, application_launch: ApplicationLaunch | None, aaa: bool = False, *,
    clean: bool = False, application_source: Path | None = None,
) -> dict[str, str]:
    """Build the application, px4_msgs when present, and for AAA the Vicon bridge; return the ROS environment."""

    workspace = run.workspace
    setup = _ros_setup_files(workspace)
    initial = ros_runtime_environment(workspace if clean else None, clean_ros=clean)
    base_env = _source_env(setup[:1] if clean else setup, initial)
    build_env = base_env
    discovered = list(ros_packages(workspace))
    if application_source is not None and not any(path.parent == application_source for path, _ in discovered):
        raise ValueError(f"The application's source package is not discoverable by colcon: {application_source}")
    packages = [application_launch.package] if application_launch else []
    if aaa:
        packages.append(VICON_BRIDGE_PACKAGE)
    if (application_launch or not clean) and "px4_msgs" not in packages and any(
        package.findtext("name") == "px4_msgs" for _, package in discovered
    ):
        packages.append("px4_msgs")
    cached_packages = []
    if clean and application_launch is not None and (image := initial.get("ATHENA_SIMULATION_IMAGE_ID")):
        run.enter_phase("dependency_build")
        try:
            cached = build_underlay(workspace, run.run_dir, discovered, base_env, image,
                                    aaa=aaa, application=application_launch.package)
            if cached:
                base_env = build_env = _source_env([Path(cached["install"]) / "local_setup.bash"], base_env)
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as exc:
            cached = None
            with (run.run_dir / "dependency_build.log").open("a", encoding="utf-8") as log:
                log.write(f"Dependency cache unavailable: {exc}\n")
        if (run.run_dir / "dependency_build.log").is_file():
            run.result["artifacts"]["dependency_build_log"] = str(run.run_dir / "dependency_build.log")
        if cached:
            cached_packages = cached["packages"]
            packages = [package for package in packages if package not in cached_packages]
            run.result["dependency_cache"] = cached
    # Without a named application, a revision-backed test can launch any workspace package itself.
    if packages or clean:
        run.enter_phase("application_build")
        build_args = colcon_sources(workspace)
        if packages:
            build_args.extend(["--packages-up-to", *packages])
        if cached_packages:
            # Resolve these packages through the verified underlay during the application build.
            build_args.extend(["--packages-ignore", *cached_packages])
        if clean:
            install = run.run_dir / "workspace_install"
            build_args.extend(["--build-base", str(run.run_dir / "workspace_build"), "--install-base", str(install)])
        log = run.run_dir / "application_build.log"
        run.result["artifacts"]["application_build_log"] = str(log)
        with log.open("wb") as output:
            built = subprocess.run(
                ["colcon", "--log-base", str(run.run_dir / "application_colcon_logs"), "build", *build_args],
                cwd=workspace, env=base_env, stdout=output, stderr=subprocess.STDOUT, timeout=600, check=False,
            )
        if built.returncode:
            raise RuntimeError(f"Application colcon build exited {built.returncode}. See {log.name}.")
        if clean:
            build_env = _source_env([install / "local_setup.bash"], base_env)
            run.workspace_install = install
            run.result["artifacts"]["workspace_install"] = str(install)
        else:
            base_env = build_env = _source_env(_ros_setup_files(workspace), initial)
    px4_msgs = subprocess.run(
        ["ros2", "pkg", "prefix", "px4_msgs"], env=build_env,
        capture_output=True, text=True, timeout=10, check=False,
    )
    if px4_msgs.returncode:
        raise RuntimeError("px4_msgs is unavailable in the ROS workspace; build it with colcon before running a PX4 test.")
    run.result["px4_msgs_ready"] = True
    if application_launch is not None:
        run.enter_phase("application_preflight")
        _validate_application_launch(application_launch, workspace, build_env, workspace_install=run.workspace_install)
    # Keep run-specific prefixes out of the shared scaffold builds.
    return base_env


def _scaffold_install(run: _Run, base_env: dict[str, str]) -> Path:
    """Build the bundled sim_bringup once per scaffold revision and reuse that install."""

    run.enter_phase("scaffold_build")
    root = cache_dir(run.workspace, "sim_bringup") / _tree_digest(SIM_BRINGUP, base_env.get("ROS_DISTRO", ""))
    install = root / "install"
    run.result["artifacts"]["scaffold_install"] = str(install)
    complete = root / "complete"
    if complete.is_file():
        return install
    shutil.rmtree(root, ignore_errors=True)
    shutil.copytree(SIM_BRINGUP, root / "src", ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    built = subprocess.run(
        [
            "colcon", "--log-base", str(root / "log"),
            "build", "--base-paths", str(root / "src"),
            "--build-base", str(root / "build"), "--install-base", str(install),
            "--packages-select", "sim_bringup",
        ],
        cwd=root, env=base_env, capture_output=True, text=True, timeout=180, check=False,
    )
    log = run.run_dir / "scaffold_build.log"
    log.write_text(built.stdout + built.stderr, encoding="utf-8")
    run.result["artifacts"]["scaffold_build_log"] = str(log)
    if built.returncode:
        raise RuntimeError(f"sim_bringup colcon build exited {built.returncode}; see scaffold_build.log.")
    complete.touch()
    return install


def _run_environment(run: _Run, base_env: dict[str, str], scaffold: Path, drone: Path, world: Path) -> dict[str, str]:
    if run.workspace_install is not None:
        setup = [run.workspace_install / "local_setup.bash", scaffold / "local_setup.bash"]
    else:
        setup = [*_ros_setup_files(run.workspace), scaffold / "setup.bash"]
    environment = _source_env(setup, base_env)
    gazebo_model_paths(environment, run.workspace, drone.parent.parent, drone.parent, world.parent)
    environment["GZ_PARTITION"] = "athena_" + run.result["run_id"].replace("-", "_")
    environment["ATHENA_SIMULATION_RUN_DIR"] = str(run.run_dir)
    environment["PYTHONPATH"] = _join_paths(
        ATLAS_BRINGUP, environment.get("PYTHONPATH"),
    )
    if not Path("/dev/dri").exists():
        environment.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
    return environment


def _replay_world_layout(world: Path, spawn: SpawnPose, environment: dict[str, str]) -> dict:
    # The system Python has Gazebo's bindings. Give the helper the replay's model search paths.
    try:
        described = subprocess.run(
            ["/usr/bin/python3", str(Path(__file__).with_name("layout.py")), str(world)],
            input=spawn.model_dump_json(),
            env={**environment, "SDF_PATH": environment.get("GZ_SIM_RESOURCE_PATH") or environment.get("SDF_PATH", "")},
            capture_output=True, text=True, check=True, timeout=10,
        )
        return json.loads(described.stdout)
    except (OSError, subprocess.SubprocessError, ValueError) as exc:
        detail = exc.stderr if isinstance(exc, subprocess.CalledProcessError) else str(exc)
        return {"error": (detail or str(exc)).strip()[-1600:]}


def _start_bringup(
    run: _Run, drone: Path, world: Path, spawn_pose: SpawnPose,
    parameters: dict[str, int | float], headed: bool,
) -> None:
    run.enter_phase("bringup")
    result = run.result
    prototype_imu = result["inputs"].get("drone_model") == "dev_drone"
    bringup = run.start("bringup", [
        "ros2", "launch", "sim_bringup", "simulation.launch.py",
        f"world_sdf:={world}", f"drone_sdf:={drone}",
        f"spawn_x:={spawn_pose.x_m}", f"spawn_y:={spawn_pose.y_m}",
        f"spawn_z:={spawn_pose.z_m}", f"spawn_yaw:={spawn_pose.yaw_rad}",
        f"log_dir:={run.run_dir / 'process_logs'}", f"status_file:={run.status_path}",
        f"px4_parameters:={json.dumps(parameters, separators=(',', ':'))}",
        f"prototype_imu:={str(prototype_imu).lower()}",
    ])
    result["artifacts"]["process_logs"] = str(run.run_dir / "process_logs")
    result["artifacts"]["startup_status"] = str(run.status_path)
    deadline = time.monotonic() + defaults.SIMULATION_STARTUP_TIMEOUT_SECONDS
    while time.monotonic() < deadline:
        status = _read_status(run.status_path)
        result["readiness"] = status.get("readiness", {})
        result["readiness_details"] = status.get("readiness_details", {})
        if status.get("phase") == "ready":
            break
        if status.get("error") or bringup.poll() is not None:
            if str(status.get("error", "")).startswith("TimeoutError:"):
                result["timed_out"] = True
                result["timeout_phase"] = "bringup"
            raise RuntimeError("sim_bringup stopped before readiness: " + str(status.get("error") or bringup.returncode))
        time.sleep(0.5)
    else:
        result["timed_out"] = True
        result["timeout_phase"] = "bringup"
        raise TimeoutError("sim_bringup did not become ready before the startup deadline.")
    if headed:
        run.publish_phase("viewer")
        # The bringup runs a headless server; attach a GUI client in the same
        # Gazebo partition. Finalization stops it with the other processes.
        run.start("gazebo_gui", ["env", "QT_QPA_PLATFORM=xcb", "QT_X11_NO_MITSHM=1", "gz", "sim", "-g"])


def _start_recording(run: _Run, drone: Path, record_topics: list[str] | None) -> None:
    run.enter_phase("evidence_recording")
    result = run.result
    available = list_topics_with_status(run.env)
    contacts = contact_topics(drone)
    topics, missing = select_topics(available, record_topics or [])
    result["recording"] = {"ready": False, "topics": topics, "not_discovered_at_start": missing}
    result["recording"]["contacts"] = {"topics": contacts, "complete": False}
    status_topic = next((topic for topic in topics if topic.startswith("/fmu/out/vehicle_status")), None)
    if status_topic is None:
        raise RuntimeError("PX4 vehicle status topic is unavailable for recorder readiness.")
    bag = run.start("bag", ["ros2", "bag", "record", "--storage", "mcap", "-o", str(run.run_dir / "bag"), "--topics", *topics])
    result["artifacts"]["bag"] = str(run.run_dir / "bag")
    if not wait_for_recording(bag, status_topic, run.env):
        raise RuntimeError("Rosbag did not subscribe to PX4 vehicle status; see bag.log.")
    result["recording"]["ready"] = True
    if not contacts:
        return
    ready = run.run_dir / "contact_monitor_ready.json"
    monitor = run.start("contact_monitor", [
        "ros2", "run", "sim_bringup", "contact_monitor", "--output", str(run.run_dir / "contacts.jsonl"),
        "--ready-file", str(ready), "--complete-file", str(run.run_dir / "contact_monitor_complete.flag"),
        *[part for topic in contacts for part in ("--topic", topic)],
    ])
    result["artifacts"]["contacts"] = str(run.run_dir / "contacts.jsonl")
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline and not ready.is_file() and monitor.poll() is None:
        time.sleep(0.25)
    if not ready.is_file():
        raise RuntimeError("Contact monitor did not become ready; see contact_monitor.log.")


SIMULATED_VICON_TOPIC = "/vicon/tas/tas"
VICON_BRIDGE_PACKAGE = "px4_ros_bridge"


def _vicon_bridge_revision(workspace: Path) -> str:
    """The clean Git revision of the workspace's px4_ros_bridge source."""

    sources = [manifest.parent for manifest, package in ros_packages(workspace)
               if package.findtext("name") == VICON_BRIDGE_PACKAGE]
    if len(sources) != 1:
        raise RuntimeError(f"Expected one {VICON_BRIDGE_PACKAGE} source in the workspace, found {len(sources)}.")
    revision = git(sources[0], "rev-parse", "HEAD")
    if git(sources[0], "status", "--porcelain", "--untracked-files=all"):
        raise RuntimeError(f"{sources[0]} must be a clean Git checkout of the pinned {VICON_BRIDGE_PACKAGE}.")
    return revision


def _start_vicon_relay(run: _Run) -> None:
    """Feed the drone's Gazebo pose to Atlas and PX4 as Vicon is fed at AAA.

    Atlas scenarios read it on the Vicon topic. AAA's px4_ros_bridge turns it
    into PX4 external vision, which PX4 fuses from the AAA Vicon origin with the
    AAA estimator settings and no GNSS.
    """

    run.enter_phase("vicon_relay")
    revision = _vicon_bridge_revision(run.workspace)
    share = subprocess.run(
        ["ros2", "pkg", "prefix", "--share", VICON_BRIDGE_PACKAGE], env=run.env,
        capture_output=True, text=True, timeout=10, check=False,
    )
    if share.returncode:
        raise RuntimeError(f"{VICON_BRIDGE_PACKAGE} is not built in the workspace: {share.stderr.strip()}")
    # As AAA's drone_in_AAA_launch starts it, on PX4's simulation clock.
    bridge = run.start("vicon_bridge", [
        "ros2", "run", VICON_BRIDGE_PACKAGE, "vicon-px4-bridge", "--ros-args",
        "--params-file", str(Path(share.stdout.strip()) / "config" / "vicon.yaml"),
        "-p", f"pose_topic:={SIMULATED_VICON_TOPIC}", "-p", "use_sim_time:=true",
    ])
    ready = run.run_dir / "vicon_relay_ready.flag"
    origin = aaa_vicon_origin()
    relay = run.start("vicon_relay", [
        "ros2", "run", "sim_bringup", "vicon_relay", "--topic", SIMULATED_VICON_TOPIC, "--ready-file", str(ready),
        "--ekf-origin", *(repr(value) for value in origin),
    ])
    deadline = time.monotonic() + 45
    while time.monotonic() < deadline and not ready.is_file() and relay.poll() is None and bridge.poll() is None:
        time.sleep(0.25)
    if not ready.is_file():
        raise RuntimeError(
            "PX4 did not estimate position, height, and yaw from the simulated Vicon; see vicon_relay.log: "
            + tail(run.run_dir / "vicon_relay.log", 600)
            + "\nvicon_bridge.log: " + tail(run.run_dir / "vicon_bridge.log", 600)
        )
    run.result["simulated_vicon"] = {
        "topic": SIMULATED_VICON_TOPIC, "source": "gazebo_world_pose", "px4_external_vision": True,
        "ekf_origin": list(origin),
        "px4_bridge": {"package": VICON_BRIDGE_PACKAGE, "executable": "vicon-px4-bridge", "revision": revision},
    }


def _start_application(run: _Run, application_launch: ApplicationLaunch, *, aaa_replay: bool = False) -> None:
    run.enter_phase("application_launch")
    arguments = [f"{key}:={value}" for key, value in application_launch.arguments.items()]
    # The app publishes to PX4 directly, as on the Pi. Its supervisor kills it
    # when the test's FlightSession takes over, as Atlas's does at AAA. An AAA
    # replay also kills it on an arm while no Atlas session is attached, as on
    # the Pi; simulation-only tests may let the app arm by itself.
    watch = [ARM_WATCH_FLAGS[ARM_WATCH_WITHOUT_ATLAS]] if aaa_replay else []
    command = [
        "ros2", "run", "sim_bringup", FEATURE_SUPERVISOR.stem, *watch, "--",
        "ros2", "launch", application_launch.package, application_launch.file, *arguments,
    ]
    application = run.start("application", command)
    time.sleep(1)
    if application.poll() is not None:
        raise RuntimeError(f"Application launch exited before the test started ({application.returncode}).")


def _build_simulation_atlas(
    run: _Run, base_env: dict[str, str], revision: dict, scenario_id: str, application: ApplicationLaunch,
) -> tuple[Path, Path]:
    """Stage the committed scenario and reuse the Atlas build for an identical staged package."""

    run.enter_phase("atlas_build")
    package, manifest = stage_atlas(
        run.run_dir, Path(revision["repository_path"]), revision["sha"], scenario_id, application.package,
    )
    # atlas_bringup is ament_python with only runtime dependencies, so its staged files fix the build.
    root = cache_dir(run.workspace, "atlas_sim") / _tree_digest(package, base_env.get("ROS_DISTRO", ""))
    install = root / "install"
    log = run.run_dir / "atlas_build.log"
    run.result["artifacts"]["atlas_build_log"] = str(log)
    run.result["artifacts"]["atlas_install"] = str(install)
    complete = root / "complete"
    if complete.is_file():
        log.write_text(f"Reused the Atlas build in {root}.\n", encoding="utf-8")
        return manifest, install
    shutil.rmtree(root, ignore_errors=True)
    cached = shutil.copytree(package, root / "atlas_bringup")
    with log.open("wb") as output:
        build = subprocess.run(
            atlas_build_args(str(cached), str(install)), cwd=root, env=base_env,
            stdout=output, stderr=subprocess.STDOUT, timeout=180, check=False,
        )
    if build.returncode or not (install / "local_setup.bash").is_file():
        raise RuntimeError("Could not build the Atlas startup check; see atlas_build.log.")
    complete.touch()
    return manifest, install


def _check_atlas_startup(run: _Run, manifest: Path, install: Path, scenario_id: str) -> None:
    run.enter_phase("atlas_startup")
    artifacts = run.run_dir / "atlas_startup"
    log = run.run_dir / "atlas_startup.log"
    run.result["artifacts"]["atlas_startup_log"] = str(log)
    run.result["artifacts"]["atlas_startup_directory"] = str(artifacts)
    run.result["atlas_startup"] = {"scenario_id": scenario_id, "passed": False}
    # Leave the normal simulation test's environment alone.
    environment = _source_env([install / "local_setup.bash"], run.env)
    runner = install / "atlas_bringup/lib/atlas_bringup/atlas-scenario-runner"
    with log.open("wb") as output:
        process = subprocess.Popen(
            [str(runner), "--check-startup", "--manifest", str(manifest), "--scenario-id", scenario_id,
             "--run-id", run.result["run_id"], "--artifact-dir", str(artifacts)],
            cwd=run.workspace, env=environment, stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
        )
        try:
            code = process.wait(timeout=30)
        finally:
            if process.poll() is None:
                stop_group(process)
    if code:
        lines = tail(log, 1500).strip().splitlines()
        reason = lines[-1] if lines else f"Atlas startup check exited {code}"
        raise RuntimeError(f"{reason} See atlas_startup.log and atlas_startup/scenario-child.log.")
    run.result["atlas_startup"] = {"scenario_id": scenario_id, "passed": True}


def _run_test_command(run: _Run, test_argv: list[str], timeout_seconds: int) -> None:
    run.enter_phase("test")
    result = run.result
    test = run.start("test", test_argv)
    deadline = time.monotonic() + timeout_seconds
    while True:
        gui = run.processes.get("gazebo_gui")
        if gui is not None and (code := gui.poll()) is not None:
            raise RuntimeError(f"The Gazebo window closed during the simulation ({code}); see gazebo_gui.log.")
        test_code = test.poll()
        if test_code is not None:
            result["test_exit_code"] = test_code
            run.enter_phase("test_finished")
            return
        for name in ("bringup", "vicon_bridge", "vicon_relay", "application", "bag", "contact_monitor"):
            if name in run.processes and (code := run.processes[name].poll()) is not None:
                raise RuntimeError(f"{name} exited while the test was running ({code}).")
        if time.monotonic() >= deadline:
            result["timed_out"] = True
            result["timeout_phase"] = "test"
            result["diagnostics"].append(f"Test command exceeded {timeout_seconds} seconds.")
            return
        time.sleep(0.25)


def _stop_processes(run: _Run, test_kind: defaults.TestKind) -> None:
    result = run.result
    result["process_exit_codes"] = {name: process.poll() for name, process in run.processes.items()}
    cleanup_codes = {}
    if result["recording"]["ready"]:
        # Quiesce the controllers before checking PX4, with SITL and the bag still active.
        for name in ("test", "application"):
            if name in run.processes:
                cleanup_codes[name] = stop_group(run.processes[name], grace=defaults.SIMULATION_SHUTDOWN_GRACE_SECONDS)
        result["flight_completion"] = (
            _observe_flight_end(run.run_dir, run.env, recover=test_kind == "flight")
            if test_kind != "diagnostic" else {}
        )
    for name, process in reversed(list(run.processes.items())):
        if name not in cleanup_codes:
            cleanup_codes[name] = stop_group(process, grace=defaults.SIMULATION_SHUTDOWN_GRACE_SECONDS)
    result["cleanup_exit_codes"] = dict(reversed(list(cleanup_codes.items())))
    if coverage := result["recording"].get("contacts"):
        coverage["complete"] = (
            "contact_monitor" in run.processes
            and result["process_exit_codes"]["contact_monitor"] is None
            # ros2 run can exit on SIGTERM before the monitor flushes its output.
            and (run.run_dir / "contact_monitor_complete.flag").is_file()
            and (run.run_dir / "contacts.jsonl").is_file()
        )
        if test_kind == "flight" and not coverage["complete"]:
            result["diagnostics"].append("Collision coverage is incomplete. Check the drone's contact sensors and contact_monitor.log.")
    remaining = _cleanup_bringup_children(run.status_path)
    result["cleanup_remaining_processes"] = remaining
    if any(remaining.values()):
        result["diagnostics"].append("Some bringup processes remained after cleanup; inspect cleanup_remaining_processes.")
    for log in run.logs:
        log.close()


def _finalize(run: _Run, test_kind: defaults.TestKind, source_repository_path: str | None) -> None:
    """Stop everything, check the evidence, and write result.json once."""

    run.close_phase()
    run.publish_phase("finalization")
    started = time.monotonic()
    result = run.result
    _stop_processes(run, test_kind)
    result["recording"]["metadata_written"] = (run.run_dir / "bag" / "metadata.yaml").is_file()
    if result["recording"]["ready"] and not result["recording"]["metadata_written"]:
        result["diagnostics"].append("Rosbag did not write metadata.yaml; inspect bag.log.")
    final_status = _read_status(run.status_path)
    if final_status:
        result["readiness"] = final_status.get("readiness", result["readiness"])
        result["readiness_details"] = final_status.get("readiness_details", result.get("readiness_details", {}))
        result["bringup_status"] = final_status
    if source_repository_path is not None:
        try:
            result["source_revision_end"] = _source_revision(run.workspace, source_repository_path)
            initial_revision = result.get("source_revision")
            if initial_revision is not None and result["source_revision_end"] != initial_revision:
                result["diagnostics"].append("The source checkout changed during simulation.")
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            result["diagnostics"].append(f"Could not verify source checkout after simulation: {exc}")
    if result["recording"]["metadata_written"] and run.env is not None:
        _generate_flight_report(run.run_dir, run.env, result)
    if "flight_completion" in result:
        _verify_flight_completion(result)
    if _flight_passed(result):
        result["next_step"] = (
            f"This simulated flight passed every test assertion. {SIMULATION_HANDOFF} "
            "Keep the verified source revision for the handoff."
        )
    if result["diagnostics"] or result["test_exit_code"] not in (None, 0):
        result["failure_summary"] = {
            "phase": result["last_phase"],
            "reason": (
                f"Test exited {result['test_exit_code']}"
                if result["test_exit_code"] not in (None, 0) else result["diagnostics"][0]
            ),
            "test_log_tail": tail(run.run_dir / "test.log", 1500).strip(),
        }
    result["phase_seconds"]["finalization"] = round(time.monotonic() - started, 3)
    _write_json(run.run_dir / "result.json", result)
    update_index(run.workspace)


def run_test(
    workspace_path: str | Path,
    drone_sdf: str | None,
    world_sdf: str,
    spawn_pose: SpawnPose,
    application_launch: ApplicationLaunch | None,
    test_argv: list[str] | None,
    timeout_seconds: int = defaults.SIMULATION_TEST_TIMEOUT_SECONDS,
    record_topics: list[str] | None = None,
    px4_parameters: dict[str, int | float] | None = None,
    source_repository_path: str | None = None,
    disable_rendering_sensors: bool = defaults.SIMULATION_DISABLE_RENDERING_SENSORS,
    *,
    drone_model: defaults.DroneModel = defaults.SIMULATION_DRONE_MODEL,
    test_kind: defaults.TestKind = defaults.SIMULATION_TEST_KIND,
    headed: bool = defaults.SIMULATION_HEADED,
    aaa_scenario_id: str | None = None,
    evaluation_id: str | None = None,
    run_id: str | None = None,
) -> dict[str, object]:
    """Return observed execution facts and artifacts, without a causal verdict."""

    workspace = Path(workspace_path).expanduser().resolve()
    world = Path(world_sdf).expanduser().resolve()
    if not workspace.is_dir():
        raise ValueError("The ROS workspace must be an existing directory in this container.")
    run_root = workspace / "agent" / "athena" / "simulation"
    run_root.mkdir(parents=True, exist_ok=True)
    subject = aaa_scenario_id or (application_launch.package if application_launch else None)
    started = datetime.now().astimezone()
    if run_id is None:
        run_id = folder_name("sim", subject, uuid.uuid4().hex, started)
        run_dir = run_root / run_id
        run_dir.mkdir()
    else:
        run_dir = job_folder(workspace, run_id)
        if not (run_dir / "status.json").is_file():
            raise ValueError("The background simulation job must be created before running it.")
    update_index(workspace)
    result: dict[str, object] = {
        "run_id": run_id,
        "started_at": started.timestamp(),
        "artifact_dir": str(run_dir),
        "last_phase": "preflight",
        "phase_seconds": {},
        "readiness": {},
        "process_exit_codes": {},
        "test_exit_code": None,
        "timed_out": False,
        "timeout_phase": None,
        "diagnostics": [],
        "recording": {"ready": False, "topics": [], "not_discovered_at_start": []},
        "artifacts": {"result": str(run_dir / "result.json")},
    }
    evaluation = EvaluationLog.existing(workspace, evaluation_id)
    standalone = evaluation is None
    if standalone:
        evaluation = EvaluationLog.start(workspace, "athena_simulation")
        for phase in ("planning", "ros_coding", "aaa"):
            evaluation.mark("phase_skipped", phase=phase, outcome="skipped")
    result["evaluation_id"] = evaluation.id
    result["evaluation_log"] = evaluation.relative_path
    evaluation.mark("phase_started", interval_id=run_id, phase="simulation", operation="gazebo_runner", scenario_id=aaa_scenario_id)
    run = _Run(workspace, run_dir, result)
    lock = None
    interrupted = False
    try:
        run.publish_phase("preflight")
        drone, parameters = _check_inputs(
            workspace, drone_model, drone_sdf, world, test_argv, timeout_seconds,
            record_topics, px4_parameters, headed, aaa_scenario_id is not None,
        )
        revision = result["source_revision"] = _source_revision(workspace, source_repository_path)
        if aaa_scenario_id is not None and (
            not revision or revision["dirty"] or application_launch is None or drone_model != "dev_drone"
        ):
            raise ValueError("aaa_scenario_id requires a clean source repository, application launch, and Dev drone.")
        application_source = (
            _require_application_in_source(source_repository_path, application_launch.package)
            if source_repository_path is not None and application_launch is not None else None
        )
        lock = _acquire_simulation_lock()
        result["inputs"] = {
            "drone_model": drone_model,
            "test_kind": test_kind,
            "drone_sdf": str(drone),
            "drone_sha256": _sha256(drone),
            "world_sdf": str(world),
            "world_sha256": _sha256(world),
            "spawn_pose": spawn_pose.model_dump(),
            "application_launch": None if application_launch is None else application_launch.model_dump(),
            "test_argv": test_argv,
            "timeout_seconds": timeout_seconds,
            "record_topics": record_topics or [],
            "px4_parameters": parameters,
            "disable_rendering_sensors": disable_rendering_sensors,
            "headed": headed,
        }
        if aaa_scenario_id is not None:
            result["inputs"]["aaa_scenario_id"] = aaa_scenario_id
        effective_drone, effective_world = _prepare_sdfs(run, drone, world, disable_rendering_sensors)
        base_env = _build_application(run, application_launch, aaa_scenario_id is not None,
                                      clean=revision is not None, application_source=application_source)
        atlas = (
            _build_simulation_atlas(run, base_env, revision, aaa_scenario_id, application_launch)
            if aaa_scenario_id is not None else None
        )
        scaffold = _scaffold_install(run, base_env)
        run.env = _run_environment(run, base_env, scaffold, drone, world)
        if atlas is not None:
            run.env["ATHENA_REPLAY_WORLD_SHA256"] = result["inputs"]["world_sha256"]
            result["world_layout"] = _replay_world_layout(effective_world, spawn_pose, run.env)
        _start_bringup(run, effective_drone, effective_world, spawn_pose, parameters, headed)
        if atlas is not None:
            _start_vicon_relay(run)
            record_topics = [*(record_topics or []), SIMULATED_VICON_TOPIC]
        _start_recording(run, effective_drone, record_topics)
        if application_launch is not None:
            _start_application(run, application_launch, aaa_replay=aaa_scenario_id is not None)
        if atlas is not None:
            _check_atlas_startup(run, *atlas, aaa_scenario_id)
        _run_test_command(run, test_argv, timeout_seconds)
        if atlas is not None and _sha256(world) != result["inputs"]["world_sha256"]:
            result["diagnostics"].append("The Gazebo world changed during the AAA replay.")
    except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired, TimeoutError) as exc:
        result["diagnostics"].append(f"{type(exc).__name__}: {exc}")
        if isinstance(exc, (TimeoutError, subprocess.TimeoutExpired)):
            result["timed_out"] = True
            result["timeout_phase"] = result["last_phase"]
    except BaseException:
        interrupted = True
        raise
    finally:
        try:
            _finalize(run, test_kind, source_repository_path)
        except BaseException:
            interrupted = True
            raise
        finally:
            if lock is not None:
                fcntl.flock(lock.fileno(), fcntl.LOCK_UN)
                lock.close()
            outcome = (
                "inconclusive" if interrupted else "timeout" if result["timed_out"]
                else "passed" if simulation_passed(result) else "failed"
            )
            evaluation.mark("phase_finished", interval_id=run_id, phase="simulation", operation="gazebo_runner", outcome=outcome)
            if (run_dir / "result.json").is_file():
                revision = result.get("source_revision") or {}
                evaluation.artifact(
                    "simulation", run_dir / "result.json", role="simulation_result", run_id=run_id,
                    scenario_id=aaa_scenario_id, outcome=outcome, source_revision=revision.get("sha"),
                )
            if standalone:
                evaluation.finish(outcome)
    return result
