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
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET
from datetime import UTC, datetime
from pathlib import Path

from pydantic import BaseModel, Field, field_validator

from simulation import config
from workspace import colcon_sources, ros_packages
from simulation.evidence import (
    contact_topics,
    list_topics_with_status,
    select_topics,
    wait_for_recording,
)

SIMULATION_LOCK_PATH = Path("/tmp/athena-ros2-simulation.lock")
BUNDLED_SCAFFOLD = config.PLUGIN_ROOT / "scaffold" / "sim_bringup"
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
    application: ApplicationLaunch, workspace: Path, environment: dict[str, str]
) -> None:
    """Catch package installation mistakes before Gazebo and PX4 start."""

    if Path(application.file).name != application.file:
        raise ValueError("application_launch.file must be an installed launch filename, such as 'demo.launch.py'.")
    prefix = subprocess.run(
        ["ros2", "pkg", "prefix", application.package],
        env=environment, capture_output=True, text=True, timeout=10, check=False,
    )
    if prefix.returncode:
        raise ValueError(f"Application package {application.package!r} is not installed in the ROS workspace.")
    installed_prefix = Path(prefix.stdout.strip()).resolve()
    if not installed_prefix.is_relative_to((workspace / "install").resolve()):
        raise ValueError(f"Application package {application.package!r} is not installed in this workspace.")
    launch_file = installed_prefix / "share" / application.package / "launch" / application.file
    if not launch_file.is_file():
        raise ValueError(f"Application launch file is not installed: {launch_file}")


def _with_bundled_models(value: str | None) -> str:
    """Append the bundled model roots to a resource path, keeping existing entries first."""

    parts = [part for part in (value or "").split(os.pathsep) if part]
    for root in (str(config.MODEL_ROOT), str(config.ENVIRONMENT_MODELS)):
        if root not in parts:
            parts.append(root)
    return os.pathsep.join(parts)


def ros_runtime_environment() -> dict[str, str]:
    """Keep the MCP's Python venv out of ROS subprocesses and expose bundled models.

    `gz sim` resolves model:// URIs through GZ_SIM_RESOURCE_PATH, while
    `gz sdf` (SDFormat) only reads SDF_PATH, so both carry the bundled roots.
    """

    environment = os.environ.copy()
    for variable in ("SDF_PATH", "GZ_SIM_RESOURCE_PATH"):
        environment[variable] = _with_bundled_models(environment.get(variable))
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
    if underlay := os.environ.get("SIM_EVAL_PX4_MSGS_SETUP"):
        files.append(Path(underlay))
    if (workspace / "install/setup.bash").is_file():
        files.append(workspace / "install/setup.bash")
    return files


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def _read_status(path: Path) -> dict[str, object]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}
    return value if isinstance(value, dict) else {}


def _pid_active(pid: int) -> bool:
    try:
        raw = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8")
    except (FileNotFoundError, ProcessLookupError):
        return False
    state = raw.rsplit(")", 1)[1].strip().split()[0]
    return state != "Z"


def _cleanup_bringup_children(status_path: Path) -> dict[str, bool]:
    """Stop child process groups even when ros2 launch exits before its node."""

    status = _read_status(status_path)
    pids: dict[str, int] = {}
    supervisor_pid = status.get("supervisor_pid")
    if isinstance(supervisor_pid, int):
        pids["supervisor"] = supervisor_pid
    children = status.get("processes", {})
    if isinstance(children, dict):
        for name, value in children.items():
            if isinstance(value, dict) and isinstance(value.get("pid"), int):
                pids[str(name)] = value["pid"]
    for pid in pids.values():
        try:
            os.killpg(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline and any(_pid_active(pid) for pid in pids.values()):
        time.sleep(0.1)
    for pid in pids.values():
        if _pid_active(pid):
            try:
                os.killpg(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    return {name: _pid_active(pid) for name, pid in pids.items()}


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


def _stop(process: subprocess.Popen[bytes] | None, *, grace: float = config.SHUTDOWN_GRACE_SECONDS) -> int | None:
    if process is None:
        return None
    # The group can outlive its leader (for example, a crashed launch process).
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=grace)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait(timeout=3)
    return process.returncode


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
    ET.indent(tree, space="  ")
    tree.write(effective, encoding="utf-8", xml_declaration=True)
    with effective.open("ab") as stream:
        stream.write(b"\n")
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
    for tree, destination in ((drone_tree, effective_drone), (world_tree, effective_world)):
        ET.indent(tree, space="  ")
        tree.write(destination, encoding="utf-8", xml_declaration=True)
        with destination.open("ab") as stream:
            stream.write(b"\n")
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


def _resolve_drone_sdf(drone_model: config.DroneModel, drone_sdf: str | None) -> Path:
    if drone_model not in ("x500", "dev_drone"):
        raise ValueError(f"Unsupported drone_model {drone_model!r}. Choose 'x500' or 'dev_drone'.")
    if drone_sdf:
        return Path(drone_sdf).expanduser().resolve()
    if drone_model == "dev_drone":
        return config.DEV_DRONE_SDF
    raise ValueError("drone_sdf is required for the X500-compatible model.")


def _preflight(workspace: Path, drone: Path, world: Path, timeout_seconds: int) -> None:
    if not workspace.is_dir():
        raise ValueError("The ROS workspace must exist.")
    if not drone.is_file() or not world.is_file():
        raise ValueError("The selected drone SDF and world_sdf must be existing files in this container.")
    if not 1 <= timeout_seconds <= config.MAX_TEST_TIMEOUT_SECONDS:
        raise ValueError(f"timeout_seconds must be between 1 and {config.MAX_TEST_TIMEOUT_SECONDS}.")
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
    missing = {"imu", "magnetometer", "air_pressure"} - sensor_types
    if missing:
        raise ValueError("The drone SDF is missing PX4 sensors: " + ", ".join(sorted(missing)))
    world_systems = {item.get("filename") for item in world_element.findall("plugin")}
    absent = [
        (filename, name)
        for sensor_type, (filename, name) in FLIGHT_SENSOR_SYSTEMS.items()
        if sensor_type in sensor_types and filename not in world_systems
    ]
    if sensor_types & {"navsat", "magnetometer"} and world_element.find("spherical_coordinates") is None:
        raise ValueError(
            "The world SDF has no <spherical_coordinates>, so Gazebo's GPS has no fix and its magnetometer "
            "reads almost no field, and PX4 fails its preflight checks. Generate the world as described in "
            "sdf-inputs.md instead of writing it by hand; do not change the drone SDF to work around this."
        )
    if absent:
        lines = "\n".join(f'  <plugin filename="{filename}" name="{name}"/>' for filename, name in absent)
        raise ValueError(
            "The world SDF lacks the Gazebo systems that run the drone's PX4 flight sensors, so PX4 would "
            "never get a local position. Generate the world as described in sdf-inputs.md, or add these "
            "inside <world>:\n" + lines
        )


CODE_FINGERPRINT_FILE = "code_fingerprint.json"
_FINGERPRINT_SKIP_PARTS = {"vendor", "__pycache__", "build", "install", "log"}


def _code_fingerprint(workspace: Path, test_argv: list[str] | None) -> dict[str, str]:
    """Hash the workspace sources and the test files named in test_argv."""

    paths: set[Path] = set()
    source = workspace / "src"
    if source.is_dir():
        for path in source.rglob("*"):
            parts = path.relative_to(source).parts
            if path.is_file() and not any(
                part.startswith(".") or part in _FINGERPRINT_SKIP_PARTS for part in parts
            ):
                paths.add(path)
    for argument in test_argv or []:
        candidate = Path(argument)
        if candidate.is_absolute() and candidate.is_file() and candidate.is_relative_to(workspace):
            paths.add(candidate)
    return {
        str(path.relative_to(workspace)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in sorted(paths)
    }


def _flight_passed(result: dict) -> bool:
    return (
        result.get("inputs", {}).get("test_kind") == "flight"
        and result.get("test_exit_code") == 0
        and not result.get("diagnostics")
        and not (result.get("flight_completion") or {}).get("recovery_attempted")
    )


def _latest_passing_flight(run_root: Path) -> tuple[Path, dict] | None:
    for path in sorted(run_root.glob("*/result.json"), reverse=True):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if isinstance(data, dict) and _flight_passed(data):
            return path.parent, data
    return None


def _guard_rerun_after_pass(
    run_root: Path, fingerprint: dict[str, str], reason: str | None
) -> dict[str, object] | None:
    """Refuse another full flight after a pass unless the caller names why."""

    previous = _latest_passing_flight(run_root)
    if previous is None:
        return None
    previous_dir, _ = previous
    try:
        previous_fingerprint = json.loads(
            (previous_dir / CODE_FINGERPRINT_FILE).read_text(encoding="utf-8")
        )
    except (OSError, ValueError):
        previous_fingerprint = {}
    changed = sorted(
        name for name in set(fingerprint) | set(previous_fingerprint)
        if fingerprint.get(name) != previous_fingerprint.get(name)
    )
    if reason is None or not reason.strip():
        if not changed:
            detail = "The code is unchanged since that run"
        else:
            detail = "Files changed since that pass: " + ", ".join(changed[:12])
        raise ValueError(
            f"Flight run {previous_dir.name} already passed every test assertion. {detail}. "
            "The scenario is complete: report that run's evidence and keep the code that passed, "
            "and list further changes as follow-ups. Rerun only if that passing run misses a plan "
            "requirement; then pass rerun_after_pass_reason naming the requirement."
        )
    return {"previous_pass": previous_dir.name, "reason": reason.strip(), "changed_files": changed}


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


def _result_path(run_dir: Path) -> Path:
    return run_dir / "result.json"


def _log_tail(path: Path, limit: int = 1500) -> str:
    if not path.is_file():
        return ""
    with path.open("rb") as stream:
        stream.seek(max(0, path.stat().st_size - limit))
        return stream.read().decode("utf-8", errors="replace").strip()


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


def _generate_flight_report(run_dir: Path, run_env: dict[str, str], result: dict[str, object]) -> None:
    """Summarize a finalized bag without hiding a report failure from the caller."""

    report_path = run_dir / "flight_report.json"
    command = ["python3", str(BUNDLED_SCAFFOLD / "sim_bringup" / "flight_report.py"), str(run_dir),
               "--output", str(report_path)]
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
        summary["contact_count"] = len(report.get("contacts", []))
        gear_collisions = (
            {"foot_0", "foot_1", "foot_2", "foot_3"}
            if result.get("inputs", {}).get("drone_model") == "dev_drone"
            else {"base_link_collision_3", "base_link_collision_4"}
        )
        gear_floor_speeds = []
        for contact in report.get("contacts", []):
            pair = (contact.get("collision_a", ""), contact.get("collision_b", ""))
            if not (any("floor_collision" in name for name in pair)
                    and any(name.rsplit("::", 1)[-1] in gear_collisions for name in pair)):
                continue
            position = (contact.get("time_context") or {}).get("position_at_start") or {}
            speed = position.get("speed_m_s")
            if isinstance(speed, (int, float)) and math.isfinite(speed):
                gear_floor_speeds.append(float(speed))
        unexpected = []
        for contact in report.get("contacts", []):
            pair = (contact.get("collision_a", ""), contact.get("collision_b", ""))
            if not (any("floor_collision" in name for name in pair)
                    and any(name.rsplit("::", 1)[-1] in gear_collisions for name in pair)):
                start = (contact.get("time_context") or {}).get("start_seconds_from_bag_start")
                unexpected.append(f"{pair[0]} with {pair[1]}" + (
                    f" from {start:.1f} s" if isinstance(start, (int, float)) else ""
                ))
        summary["unexpected_contacts"] = unexpected
        if unexpected and result.get("inputs", {}).get("test_kind") == "flight":
            result["diagnostics"].append(
                "Collision: contacts other than landing gear on the floor were recorded: "
                + "; ".join(unexpected[:5])
            )
        failsafe = _armed_failsafe(report)
        summary["armed_failsafe"] = failsafe
        if failsafe and result.get("inputs", {}).get("test_kind") == "flight":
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
    command = ["python3", str(config.PLUGIN_ROOT / "simulation" / "finish_flight.py"), str(evidence_path)]
    if recover:
        command.append("--recover")
    # Use the bundled PX4 helper with the active workspace's ROS message types.
    helper_path = str(BUNDLED_SCAFFOLD)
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
    root = subprocess.run(
        ["git", "-C", str(source), "rev-parse", "--show-toplevel"],
        capture_output=True, text=True, check=False,
    )
    if root.returncode or Path(root.stdout.strip()).resolve() != source:
        raise ValueError("source_repository_path must name the root of its Git checkout")
    sha = subprocess.run(
        ["git", "-C", str(source), "rev-parse", "HEAD"],
        capture_output=True, text=True, check=True,
    ).stdout.strip()
    status = subprocess.run(
        ["git", "--no-optional-locks", "-C", str(source), "status", "--porcelain=v1", "--untracked-files=all"],
        capture_output=True, text=True, check=True,
    ).stdout.strip()
    return {"repository_path": str(source), "sha": sha, "dirty": bool(status)}


def _require_application_in_source(source_repository_path: str, package: str) -> None:
    source = Path(source_repository_path).expanduser().resolve()
    # Check the feature's files. A dependency checkout or staged harness can sit inside the workspace Git root.
    files = subprocess.run(
        ["git", "-C", str(source), "ls-files", "--cached", "--others", "--exclude-standard", "-z",
         "--", "package.xml", ":(glob)**/package.xml"],
        capture_output=True, text=True, check=True,
    ).stdout
    for name in filter(None, files.split("\0")):
        manifest = source / name
        if not manifest.is_file() or not manifest.resolve().is_relative_to(source):
            continue
        if ET.parse(manifest).getroot().findtext("name") == package:
            return
    raise ValueError(f"The application package {package} is not in {source}")


def run_test(
    workspace_path: str,
    drone_sdf: str | None,
    world_sdf: str,
    spawn_pose: SpawnPose,
    application_launch: ApplicationLaunch | None,
    test_argv: list[str] | None,
    timeout_seconds: int = config.TEST_TIMEOUT_SECONDS,
    record_topics: list[str] | None = None,
    px4_parameters: dict[str, int | float] | None = None,
    source_repository_path: str | None = None,
    disable_rendering_sensors: bool = False,
    *,
    drone_model: config.DroneModel = "x500",
    test_kind: config.TestKind = "flight",
    headed: bool = False,
    rerun_after_pass_reason: str | None = None,
) -> dict[str, object]:
    """Return observed execution facts and artifacts, without a causal verdict."""

    workspace = Path(workspace_path).expanduser().resolve()
    world = Path(world_sdf).expanduser().resolve()
    if not workspace.is_dir():
        raise ValueError("workspace_path must be an existing directory in this container.")
    run_root = workspace / "agent" / "athena" / "simulation"
    run_root.mkdir(parents=True, exist_ok=True)
    fingerprint = _code_fingerprint(workspace, test_argv)
    rerun = (
        _guard_rerun_after_pass(run_root, fingerprint, rerun_after_pass_reason)
        if test_kind == "flight" else None
    )
    run_id = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid.uuid4().hex[:8]
    run_dir = run_root / run_id
    run_dir.mkdir()
    (run_dir / CODE_FINGERPRINT_FILE).write_text(
        json.dumps(fingerprint, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    result: dict[str, object] = {
        "run_id": run_id,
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
        "artifacts": {"result": str(_result_path(run_dir))},
    }
    if rerun is not None:
        result["rerun_after_pass"] = rerun
    processes: dict[str, subprocess.Popen[bytes]] = {}
    logs: list[object] = []
    lock = None
    phase_started = time.monotonic()

    def enter_phase(name: str) -> None:
        nonlocal phase_started
        now = time.monotonic()
        result["phase_seconds"][result["last_phase"]] = round(now - phase_started, 3)
        result["last_phase"] = name
        phase_started = now

    startup_status_path = run_dir / "startup_status.json"
    try:
        if test_kind not in ("flight", "failsafe", "diagnostic"):
            raise ValueError(f"Unsupported test_kind {test_kind!r}.")
        if not test_argv or any(not isinstance(part, str) or not part for part in test_argv):
            raise ValueError("test_argv must be a non-empty list of command arguments.")
        _require_executable(test_argv[0], workspace)
        if headed and not os.environ.get("DISPLAY"):
            raise ValueError("headed=True needs a desktop display; the Athena container has no DISPLAY.")
        if record_topics and any(not topic.startswith("/") for topic in record_topics):
            raise ValueError("record_topics must contain absolute ROS topic names.")
        drone = _resolve_drone_sdf(drone_model, drone_sdf)
        parameters = _validate_px4_parameters(px4_parameters)
        if drone_model == "dev_drone":
            parameters = {**config.DEV_DRONE_PX4_PARAMETERS, **parameters}
        _preflight(workspace, drone, world, timeout_seconds)
        result["source_revision"] = _source_revision(workspace, source_repository_path)
        if source_repository_path is not None and application_launch is not None:
            _require_application_in_source(source_repository_path, application_launch.package)
        # PX4, XRCE, and the Gazebo service names are shared across workspaces.
        lock = SIMULATION_LOCK_PATH.open("w")
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("Another Athena simulation run is active in this container.") from exc
        prepared_drone, effective_world = (
            _nonvisual_sdfs(drone, world, run_dir)
            if disable_rendering_sensors else (drone, world)
        )
        effective_drone, normalized = _effective_drone_sdf(
            prepared_drone, effective_world, run_dir
        )
        result["preparation"] = {
            "effective_drone_sdf": str(effective_drone),
            "effective_world_sdf": str(effective_world),
            "disable_rendering_sensors": disable_rendering_sensors,
            "removed_duplicate_sensors_plugin": normalized,
        }
        if normalized or disable_rendering_sensors:
            result["artifacts"]["effective_drone_sdf"] = str(effective_drone)
        if disable_rendering_sensors:
            result["artifacts"]["effective_world_sdf"] = str(effective_world)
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
        base_env = _source_env(_ros_setup_files(workspace), ros_runtime_environment())
        packages = [application_launch.package] if application_launch else []
        if "px4_msgs" not in packages and any(package.findtext("name") == "px4_msgs" for _, package in ros_packages(workspace)):
            packages.append("px4_msgs")
        if packages:
            enter_phase("application_build")
            application_build = subprocess.run(
                [
                    "colcon", "--log-base", str(run_dir / "application_colcon_logs"),
                    "build", *colcon_sources(workspace), "--packages-up-to", *packages,
                ],
                cwd=workspace, env=base_env, capture_output=True, text=True,
                timeout=600, check=False,
            )
            application_build_log = run_dir / "application_build.log"
            application_build_log.write_text(application_build.stdout + application_build.stderr, encoding="utf-8")
            result["artifacts"]["application_build_log"] = str(application_build_log)
            if application_build.returncode:
                raise RuntimeError(f"Application colcon build exited {application_build.returncode}; see application_build.log.")
            base_env = _source_env(_ros_setup_files(workspace), ros_runtime_environment())
        px4_msgs = subprocess.run(
            ["ros2", "pkg", "prefix", "px4_msgs"], env=base_env,
            capture_output=True, text=True, timeout=10, check=False,
        )
        if px4_msgs.returncode:
            raise RuntimeError("px4_msgs is unavailable in the ROS workspace; build it with colcon before running a PX4 test.")
        if application_launch is not None:
            enter_phase("application_preflight")
            _validate_application_launch(application_launch, workspace, base_env)
        enter_phase("scaffold_build")
        scaffold = run_dir / "sim_bringup"
        shutil.copytree(BUNDLED_SCAFFOLD, scaffold, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        build_command = [
            "colcon", "--log-base", str(run_dir / "scaffold_colcon_logs"),
            "build", "--base-paths", str(scaffold),
            "--build-base", str(run_dir / "scaffold_build"),
            "--install-base", str(run_dir / "scaffold_install"),
            "--packages-select", "sim_bringup",
        ]
        built = subprocess.run(build_command, cwd=run_dir, env=base_env, capture_output=True, text=True, timeout=180, check=False)
        (run_dir / "scaffold_build.log").write_text(built.stdout + built.stderr, encoding="utf-8")
        result["artifacts"]["scaffold_build_log"] = str(run_dir / "scaffold_build.log")
        if built.returncode:
            raise RuntimeError(f"sim_bringup colcon build exited {built.returncode}; see scaffold_build.log.")
        run_env = _source_env(
            [*_ros_setup_files(workspace), run_dir / "scaffold_install/setup.bash"],
            base_env,
        )
        resource_roots = [str(config.MODEL_ROOT), str(config.ENVIRONMENT_MODELS), str(drone.parent.parent), str(drone.parent), str(world.parent)]
        run_env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(resource_roots + [run_env.get("GZ_SIM_RESOURCE_PATH", "")])
        run_env["SDF_PATH"] = os.pathsep.join(resource_roots + [run_env.get("SDF_PATH", "")])
        run_env["GZ_PARTITION"] = "athena_" + run_id.replace("-", "_")
        run_env["ATHENA_SIMULATION_RUN_DIR"] = str(run_dir)
        if not Path("/dev/dri").exists():
            run_env.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
        enter_phase("bringup")
        bringup_command = [
            "ros2", "launch", "sim_bringup", "simulation.launch.py",
            f"world_sdf:={effective_world}", f"drone_sdf:={effective_drone}",
            f"spawn_x:={spawn_pose.x_m}", f"spawn_y:={spawn_pose.y_m}",
            f"spawn_z:={spawn_pose.z_m}", f"spawn_yaw:={spawn_pose.yaw_rad}",
            f"log_dir:={run_dir / 'process_logs'}", f"status_file:={startup_status_path}",
            f"resource_root:={config.MODEL_ROOT}",
            f"px4_parameters:={json.dumps(parameters, separators=(',', ':'))}",
        ]
        bringup, log = _start(bringup_command, env=run_env, cwd=workspace, log_path=run_dir / "bringup.log")
        processes["bringup"] = bringup
        logs.append(log)
        result["artifacts"]["bringup_log"] = str(run_dir / "bringup.log")
        result["artifacts"]["process_logs"] = str(run_dir / "process_logs")
        result["artifacts"]["startup_status"] = str(startup_status_path)
        deadline = time.monotonic() + config.STARTUP_TIMEOUT_SECONDS
        while time.monotonic() < deadline:
            status = _read_status(startup_status_path)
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
            # The bringup runs a headless server; attach a GUI client in the same
            # Gazebo partition. Finalization stops it with the other processes.
            gui, log = _start(["gz", "sim", "-g"], env=run_env, cwd=workspace, log_path=run_dir / "gazebo_gui.log")
            processes["gazebo_gui"] = gui
            logs.append(log)
            result["artifacts"]["gazebo_gui_log"] = str(run_dir / "gazebo_gui.log")
        enter_phase("evidence_recording")
        available = list_topics_with_status(run_env)
        contacts = contact_topics(effective_drone)
        topics, missing = select_topics(available, record_topics or [])
        result["recording"] = {"ready": False, "topics": topics, "not_discovered_at_start": missing}
        status_topic = next((topic for topic in topics if topic.startswith("/fmu/out/vehicle_status")), None)
        if status_topic is None:
            raise RuntimeError("PX4 vehicle status topic is unavailable for recorder readiness.")
        bag, log = _start(
            ["ros2", "bag", "record", "--storage", "mcap", "-o", str(run_dir / "bag"), "--topics", *topics],
            env=run_env, cwd=workspace, log_path=run_dir / "bag.log",
        )
        processes["bag"] = bag
        logs.append(log)
        result["artifacts"]["bag"] = str(run_dir / "bag")
        result["artifacts"]["bag_log"] = str(run_dir / "bag.log")
        if not wait_for_recording(bag, status_topic, run_env):
            raise RuntimeError("Rosbag did not subscribe to PX4 vehicle status; see bag.log.")
        result["recording"]["ready"] = True
        if contacts:
            contact_ready = run_dir / "contact_monitor_ready.json"
            monitor, log = _start(
                ["ros2", "run", "sim_bringup", "contact_monitor", "--output", str(run_dir / "contacts.jsonl"),
                 "--ready-file", str(contact_ready), *[part for topic in contacts for part in ("--topic", topic)]],
                env=run_env, cwd=workspace, log_path=run_dir / "contact_monitor.log",
            )
            processes["contact_monitor"] = monitor
            logs.append(log)
            result["artifacts"]["contacts"] = str(run_dir / "contacts.jsonl")
            result["artifacts"]["contact_monitor_log"] = str(run_dir / "contact_monitor.log")
            monitor_deadline = time.monotonic() + 15
            while time.monotonic() < monitor_deadline and not contact_ready.is_file() and monitor.poll() is None:
                time.sleep(0.25)
            if not contact_ready.is_file():
                raise RuntimeError("Contact monitor did not become ready; see contact_monitor.log.")
        if application_launch is not None:
            enter_phase("application_launch")
            app_command = [
                "ros2", "launch", application_launch.package, application_launch.file,
                *[f"{key}:={value}" for key, value in application_launch.arguments.items()],
            ]
            app, log = _start(app_command, env=run_env, cwd=workspace, log_path=run_dir / "application.log")
            processes["application"] = app
            logs.append(log)
            result["artifacts"]["application_log"] = str(run_dir / "application.log")
            time.sleep(1)
            if app.poll() is not None:
                raise RuntimeError(f"Application launch exited before the test started ({app.returncode}).")
        enter_phase("test")
        test, log = _start(test_argv, env=run_env, cwd=workspace, log_path=run_dir / "test.log")
        processes["test"] = test
        logs.append(log)
        result["artifacts"]["test_log"] = str(run_dir / "test.log")
        deadline = time.monotonic() + timeout_seconds
        while True:
            test_code = test.poll()
            if test_code is not None:
                result["test_exit_code"] = test_code
                enter_phase("test_finished")
                break
            for name in ("bringup", "application"):
                if name not in processes:
                    continue
                code = processes[name].poll()
                if code is not None:
                    raise RuntimeError(f"{name} exited while the test was running ({code}).")
            if time.monotonic() >= deadline:
                result["timed_out"] = True
                result["timeout_phase"] = "test"
                result["diagnostics"].append(f"Test command exceeded {timeout_seconds} seconds.")
                break
            time.sleep(0.25)
    except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired, TimeoutError) as exc:
        result["diagnostics"].append(f"{type(exc).__name__}: {exc}")
        if isinstance(exc, (TimeoutError, subprocess.TimeoutExpired)):
            result["timed_out"] = True
            result["timeout_phase"] = result["last_phase"]
    finally:
        try:
            result["phase_seconds"][result["last_phase"]] = round(
                time.monotonic() - phase_started, 3
            )
            finalization_started = time.monotonic()
            result["process_exit_codes"] = {name: process.poll() for name, process in processes.items()}
            cleanup_codes = {}
            if result["recording"]["ready"]:
                # Quiesce the controllers before checking PX4, with SITL and the bag still active.
                for name in ("test", "application"):
                    if name in processes:
                        cleanup_codes[name] = _stop(processes[name])
                result["flight_completion"] = (
                    _observe_flight_end(run_dir, run_env, recover=test_kind == "flight")
                    if test_kind != "diagnostic" else {}
                )
            for name, process in reversed(list(processes.items())):
                if name not in cleanup_codes:
                    cleanup_codes[name] = _stop(process)
            result["cleanup_exit_codes"] = dict(reversed(list(cleanup_codes.items())))
            remaining = _cleanup_bringup_children(startup_status_path)
            result["cleanup_remaining_processes"] = remaining
            if any(remaining.values()):
                result["diagnostics"].append("Some bringup processes remained after cleanup; inspect cleanup_remaining_processes.")
            for log in logs:
                log.close()
            bag_path = run_dir / "bag"
            result["recording"]["metadata_written"] = (bag_path / "metadata.yaml").is_file()
            if result["recording"]["ready"] and not result["recording"]["metadata_written"]:
                result["diagnostics"].append("Rosbag did not write metadata.yaml; inspect bag.log.")
            final_status = _read_status(startup_status_path)
            if final_status:
                result["readiness"] = final_status.get("readiness", result["readiness"])
                result["readiness_details"] = final_status.get("readiness_details", result.get("readiness_details", {}))
                result["bringup_status"] = final_status
            if source_repository_path is not None:
                try:
                    result["source_revision_end"] = _source_revision(workspace, source_repository_path)
                    if result["source_revision_end"] != result.get("source_revision"):
                        result["diagnostics"].append("The source checkout changed during simulation.")
                except (OSError, ValueError, subprocess.CalledProcessError) as exc:
                    result["diagnostics"].append(f"Could not verify source checkout after simulation: {exc}")
            _result_path(run_dir).write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
            if result["recording"]["metadata_written"] and "run_env" in locals():
                _generate_flight_report(run_dir, run_env, result)
            if "flight_completion" in result:
                _verify_flight_completion(result)
            if _flight_passed(result):
                result["next_step"] = (
                    "This flight passed every test assertion. The scenario is complete: report this "
                    "run's evidence and keep the code that passed. Do not edit the application, test, "
                    "package files, or docs; list further changes as follow-ups. Another full flight "
                    "needs rerun_after_pass_reason naming a plan requirement this run misses."
                )
            if result["diagnostics"] or result["test_exit_code"] not in (None, 0):
                reason = (
                    f"Test exited {result['test_exit_code']}"
                    if result["test_exit_code"] not in (None, 0)
                    else result["diagnostics"][0]
                )
                result["failure_summary"] = {
                    "phase": result["last_phase"],
                    "reason": reason,
                    "test_log_tail": _log_tail(run_dir / "test.log"),
                }
            result["phase_seconds"]["finalization"] = round(
                time.monotonic() - finalization_started, 3
            )
            _result_path(run_dir).write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        finally:
            if lock is not None:
                fcntl.flock(lock.fileno(), fcntl.LOCK_UN)
                lock.close()
    return result
