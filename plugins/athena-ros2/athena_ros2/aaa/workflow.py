"""Host operations around drone_platform and the maintained Atlas runner."""

from __future__ import annotations

import argparse
import base64
import fcntl
import hashlib
import json
import math
import os
import re
import runpy
import shlex
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import uuid
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from contextlib import ExitStack, closing, suppress
from dataclasses import asdict, dataclass, replace
from datetime import datetime
from pathlib import Path, PurePosixPath
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

from athena_ros2 import defaults
from athena_ros2.aaa.retry import validate_retry_evidence
from athena_ros2.atlas_stage import read_scenario, stage_atlas
from athena_ros2.defaults import (
    AAA_PI,
    HOTSPOT_PI,
    HOTSPOT_PROFILE,
    LAPTOP_HOTSPOT_PROFILE,
    VICON_PROFILES,
)
from athena_ros2.development_container import IMAGE, DevelopmentContainer
from athena_ros2.evaluation_log import EvaluationLog, measured, record_observed_waits
from athena_ros2.paths import ATLAS_BRINGUP, FEATURE_SUPERVISOR, PLUGIN_ROOT
from athena_ros2.processes import stop_group, tail
from athena_ros2.runs import (
    JOB_WORKER_LOCK,
    SHORT_ID,
    folder_name,
    observed_job_status,
    update_index,
)
from athena_ros2.simulation.aaa_vision import aaa_vision_parameters
from athena_ros2.workspace import (
    CONTAINER_WORKSPACE,
    REPOSITORY_PATH,
    SHA,
    VICON_BRIDGE_SOURCE,
    cache_dir,
    feature_checkout,
    git,
    git_root,
    groundstation_pins,
    is_launch_filename,
    manifest_pins,
    repository_identity,
    resolve_workspace,
    stage_dependencies,
    workspace_lock,
)
from athena_ros2.workspace_settings import checkout_paths
from ros_packages.atlas_bringup.atlas_bringup.config import (
    FENCE_CONFIG_NAME,
    FENCE_PROFILES,
    ORIGIN_HORIZONTAL_TOLERANCE_M,
    ORIGIN_YAW_TOLERANCE_DEG,
    PX4_ARM_BATTERY_MIN_PERCENT,
    RUNNER_ARM_AUTH_TIMEOUT_SECONDS,
)
from ros_packages.atlas_bringup.atlas_bringup.feature_guard import FeatureRegion
from ros_packages.atlas_bringup.atlas_bringup.fence import (
    FENCE_TOLERANCE_M,
    check_targets,
    takeoff_heading_rad,
)
from ros_packages.atlas_bringup.atlas_bringup.portable_maneuvers import (
    waypoint_north_east,
)
from ros_packages.atlas_bringup.atlas_bringup.scenario_plan import (
    SCENARIO_PASS_NAME,
    atlas_flight_code_digest,
    portable_digest,
    verify_scenario_pass,
)
from ros_packages.sim_bringup.sim_bringup.feature_supervisor import (
    ARM_WATCH_ALWAYS,
    ARM_WATCH_FLAGS,
    ARM_WATCH_WITHOUT_ATLAS,
    ARMED_REASON,
    KILL_LOG_PREFIX,
)

IDENTIFIER = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,80}")
DASHBOARD_URL = defaults.AAA_DASHBOARD_URL
BRIDGE_URL = defaults.AAA_BRIDGE_URL
SSH_OPTIONS = ("-o", "BatchMode=yes", "-o", "ConnectTimeout=5")
PI_WORKSPACE = "~/drone-platform/workspace"
PI_TEST_RUNS = PurePosixPath("/home/pi/drone-platform/test-runs")
BENCH_READY_FILE = "arming-watch-ready.flag"
PI_ROS_SETUP = "source /opt/ros/jazzy/setup.bash && source $HOME/drone-platform/workspace/install/setup.bash"
CONTAINER_ROS_SETUP = "source /opt/ros/jazzy/setup.bash && source /home/ws/install/setup.bash"
# Job kinds and the result each must hold before a later job may use it.
JOB_KINDS = {
    "deploy": "pinned Pi deployment",
    "check": "grounded Pi bench check",
    "prepare": "AAA preparation",
    "flight": "AAA flight",
}
SCENARIO_REPLAY_COMMAND = ("-m", "atlas_bringup.simulate_scenario")
FENCE_MODULE = ATLAS_BRINGUP / "atlas_bringup" / "fence.py"
REQUIRED_DEPLOYMENT_INPUTS = ("repository_path", "package_name", "source_sha", "platform_sha", "simulation_result_path")
DEPLOYMENT_INPUTS = (
    *REQUIRED_DEPLOYMENT_INPUTS,
    "world_sha256", "scenario_id", "pi_launch_file", "pi_launch_arguments", "environment_launch_arguments",
    "retry_evidence_path",
)


@dataclass(frozen=True)
class Settings:
    platform: Path
    atlas: Path
    workspace: Path

    @classmethod
    def for_workspace(cls, workspace: Path, *, platform: Path | None = None, atlas: Path | None = None) -> Settings:
        fallbacks = {}
        if platform is None:
            fallbacks["platform_root"] = defaults.PLATFORM_ROOT
        if atlas is None:
            fallbacks["atlas_root"] = defaults.ATLAS_ROOT
        paths = checkout_paths(workspace, **fallbacks) if fallbacks else {}
        platform = platform or paths["platform_root"]
        atlas = atlas or paths["atlas_root"]
        for marker in (
            platform / "scripts/aaa_launching/drone_in_AAA_launch",
            atlas / "scripts/startup_atlas_dashboard.py",
        ):
            if not marker.exists():
                raise ValueError(f"Required Athena path is missing: {marker}")
        return cls(platform, atlas, workspace)

    @property
    def jobs(self) -> Path:
        return self.workspace / "agent/athena/aaa/jobs"


def _worker_environment() -> dict[str, str]:
    # Workers and the bridge can start outside the plugin directory.
    python_path = os.pathsep.join(part for part in (str(PLUGIN_ROOT), os.environ.get("PYTHONPATH")) if part)
    return {**os.environ, "PYTHONPATH": python_path}


def _write_json(path: Path, value: dict) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    temporary.replace(path)


def _run(arguments: list[str], *, timeout: int = 30, env: dict[str, str] | None = None) -> str:
    result = subprocess.run(arguments, capture_output=True, text=True, timeout=timeout, env=env, check=False)
    if result.returncode:
        raise RuntimeError(f"{shlex.join(arguments)} exited {result.returncode}: {(result.stderr or result.stdout)[-1000:]}")
    return result.stdout.strip()


def _run_logged(arguments: list[str], log_path: Path, *, timeout: int | None, env: dict[str, str] | None = None) -> int:
    with log_path.open("ab") as log:
        process = subprocess.Popen(arguments, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        try:
            return process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            stop_group(process)
            raise TimeoutError(f"Command exceeded {timeout}s; inspect {log_path}") from None


def _ssh_command(address: str, command: str) -> list[str]:
    return ["ssh", *SSH_OPTIONS, f"pi@{address}", command]


def _ssh(address: str, command: str, *, timeout: int = 30) -> str:
    return _run(_ssh_command(address, command), timeout=timeout)


def _copy_pi_log(remote_log: str, local_log: Path) -> None:
    _run(["scp", "-q", *SSH_OPTIONS, f"pi@{AAA_PI}:{remote_log}", str(local_log)], timeout=30)


def _require_pi_source(repository_path: str, sha: str, *, platform_sha: str | None = None) -> str:
    """Confirm the deployed Pi revision and optionally also verify the platform."""

    command = f"git -C {PI_WORKSPACE}/{shlex.quote(repository_path)} rev-parse HEAD"
    if platform_sha is not None:
        command += " && git -C ~/drone-platform/repo rev-parse HEAD"
    observed, _, platform = _ssh(AAA_PI, command).partition("\n")
    if observed != sha:
        raise ValueError(f"Pi source commit changed since deployment: {observed}")
    if platform_sha is not None and platform != platform_sha:
        raise ValueError(f"Pi platform commit differs from the verified deployment: {platform or 'unavailable'}")
    return observed


# Packages and topics that exist only while Athena tests a feature. The
# deployed feature must run without them once testing is over.
TEST_ONLY_PACKAGES = ("sim_bringup", "atlas_bringup")
TEST_ONLY_REFERENCE = re.compile(r"\b(?:sim_bringup|atlas_bringup)\b|atlas/feature\b(?!/request\b)")
# MAVLink libraries reach PX4 past Atlas's guard, which watches only the ROS
# /fmu/in/* topics; the Pi has a MAVLink link to PX4 for the arm authorizer.
MAVLINK_PACKAGES = ("pymavlink", "mavsdk", "dronekit", "mavros", "mavlink_router", "mavproxy")
MAVLINK_REFERENCE = re.compile(r"\b(?:" + "|".join(MAVLINK_PACKAGES) + r")\b|\bmavutil\b|\bmavlink_connection\b",
                               re.IGNORECASE)
TEST_DIRECTORIES = frozenset({"test", "tests"})
SCENARIO_FOLDER = Path("athena")
DOCUMENTATION_SUFFIXES = frozenset({".md", ".rst"})
# package.xml may list the test-only packages as test_depend, never as these.
RUNTIME_DEPENDENCY_TAGS = ("depend", "build_depend", "build_export_depend", "exec_depend", "run_depend")


def _feature_package_files(checkout: Path, package: str) -> tuple[Path, list[str]]:
    """The package folder of ``package`` in ``checkout`` and its committed files, relative to it."""

    tracked = git(checkout, "ls-files", "-z").split("\0")
    roots = []
    for name in tracked:
        if Path(name).name != "package.xml":
            continue
        try:
            if ET.parse(checkout / name).getroot().findtext("name", "").strip() == package:
                roots.append(Path(name).parent)
        except ET.ParseError:
            continue
    if len(roots) != 1:
        raise ValueError(f"Expected one committed package.xml named {package} in {checkout}, found {len(roots)}")
    root = roots[0]
    return checkout / root, [
        Path(name).relative_to(root).as_posix() for name in tracked
        # athena/ holds the repository's Atlas scenarios, staged only for AAA tests.
        if name and Path(name).is_relative_to(root) and not Path(name).is_relative_to(SCENARIO_FOLDER)
    ]


def _require_standalone_feature(checkout: Path, package: str) -> None:
    """Reject a feature whose deployed files depend on Athena's test-only packages or on MAVLink.

    ``sim_bringup`` and ``atlas_bringup`` are never installed on the Pi, and
    the feature publishes to PX4's ``/fmu/in/*`` topics itself while Atlas
    watches. Only
    files under ``test/`` or ``tests/``, the repository's ``athena/`` scenario
    folder and ``test_depend`` entries may name them. Publishing ``done`` or
    ``land_request`` on ``/atlas/feature/request`` stays allowed: without Atlas
    nobody listens, so the feature still works on its own.

    Atlas judges only what the feature publishes on PX4's ROS topics. A MAVLink
    library would reach PX4 through the Pi's MAVLink link unseen, so no
    deployed file or runtime dependency may name one (``MAVLINK_PACKAGES``).
    """

    root, files = _feature_package_files(checkout, package)
    manifest = ET.parse(root / "package.xml").getroot()
    dependencies = [
        (element.tag, (element.text or "").strip())
        for tag in RUNTIME_DEPENDENCY_TAGS for element in manifest.iter(tag)
    ]
    issues = [f"package.xml <{tag}>{name}</{tag}>" for tag, name in dependencies if name in TEST_ONLY_PACKAGES]
    mavlink = [f"package.xml <{tag}>{name}</{tag}>" for tag, name in dependencies if MAVLINK_REFERENCE.search(name)]
    for name in files:
        if name == "package.xml":
            continue
        relative = Path(name)
        if TEST_DIRECTORIES.intersection(relative.parts[:-1]) or relative.suffix in DOCUMENTATION_SUFFIXES:
            continue
        try:
            text = (root / relative).read_text(encoding="utf-8")
        except (OSError, UnicodeDecodeError):
            continue
        found_test_only = found_mavlink = False
        for number, line in enumerate(text.splitlines(), 1):
            if not found_test_only and (match := TEST_ONLY_REFERENCE.search(line)):
                issues.append(f"{name}:{number} references {match.group(0)}")
                found_test_only = True
            if not found_mavlink and (match := MAVLINK_REFERENCE.search(line)):
                mavlink.append(f"{name}:{number} references {match.group(0)}")
                found_mavlink = True
            if found_test_only and found_mavlink:
                break
    if mavlink:
        raise ValueError(
            f"{package} may not talk MAVLink to PX4: Atlas watches only PX4's ROS /fmu/in/* topics during tests, "
            "so commands sent through a MAVLink library would reach PX4 unjudged. Publish to /fmu/in/* instead. "
            "Found: " + "; ".join(mavlink[:10])
        )
    if issues:
        raise ValueError(
            f"{package} must run on the Pi without Athena's test packages. Move test code that uses "
            f"{' or '.join(TEST_ONLY_PACKAGES)} under test/, drop those dependencies from package.xml, and "
            "publish to PX4's /fmu/in/* topics directly instead of /atlas/feature/*: Atlas watches them during "
            "tests. Only /atlas/feature/request may stay. Found: " + "; ".join(issues[:10])
        )


def _require_clean_commit(checkout: Path, sha: str) -> None:
    if git(checkout, "rev-parse", "HEAD") != sha:
        raise ValueError(f"{checkout} is not at expected commit {sha}")
    if git(checkout, "status", "--porcelain=v1", "--untracked-files=all"):
        raise ValueError(f"{checkout} has unpublished local changes")


def _require_identifier(value: object, name: str) -> str:
    if not isinstance(value, str) or not IDENTIFIER.fullmatch(value):
        raise ValueError(f"Invalid {name}")
    return value


def _manifest_url(settings: Settings, path: str, sha: str) -> str:
    """Return the source URL that the development and onboard manifests both pin at sha."""

    if not REPOSITORY_PATH.fullmatch(path):
        raise ValueError("repository_path must be a path under src without traversal")
    urls = set()
    for name in ("onboard.repos", "development.repos"):
        pin = manifest_pins(settings.platform, (name,)).get(Path(path))
        if pin is None or pin.sha != sha:
            raise ValueError(f"{name} does not pin {path} at {sha}")
        urls.add(pin.url)
    if len(urls) != 1:
        raise ValueError("Development and onboard manifests use different source URLs")
    return urls.pop()


def _job_result(settings: Settings, request: dict, kind: str) -> dict:
    """Return the result of the successful job of this kind that request names."""

    field = f"{kind}_job_id"
    job = read_job(request[field], settings)
    if job.get("kind") != kind or job.get("state") != "succeeded":
        raise ValueError(f"{field} must identify a successful {JOB_KINDS[kind]}")
    return job["result"]


# Deploy results from before simulation evidence was recorded lack these keys.
DEPLOY_RESULT_KEYS = ("simulation_result", "simulation_evidence", "pi_launch_arguments", "checkout")


def _deploy_result(settings: Settings, request: dict) -> dict:
    deployed = _job_result(settings, request, "deploy")
    if missing := [key for key in DEPLOY_RESULT_KEYS if key not in deployed]:
        raise ValueError(
            "deploy_job_id names a deployment recorded without " + ", ".join(missing)
            + ". Run preflight_onboard and deploy_onboard again for a current deployment."
        )
    return deployed


def _simulation_result_path(settings: Settings, raw_result_path: str) -> Path:
    result_path = Path(raw_result_path)
    if result_path.is_absolute() and result_path.is_relative_to(CONTAINER_WORKSPACE):
        result_path = settings.workspace / result_path.relative_to(CONTAINER_WORKSPACE)
    result_path = result_path.resolve()
    if not result_path.is_relative_to(settings.workspace / "agent/athena/simulation"):
        raise ValueError("simulation_result_path must be an Athena simulation result in this workspace")
    return result_path


@dataclass(frozen=True)
class SimulationEvidence:
    path: str
    sha256: str
    scenario_id: str
    launch_file: str
    launch_arguments: dict[str, str]
    proof_sha256: str | None = None


def _verified_simulation(
    settings: Settings, checkout: Path, sha: str, raw_result_path: str, *, package: str,
) -> SimulationEvidence:
    result_path = _simulation_result_path(settings, raw_result_path)
    data = result_path.read_bytes()
    result = json.loads(data)
    if not isinstance(result, dict):
        raise ValueError("Simulation result must contain a JSON object")  # noqa: TRY004 - malformed input is a value error to callers
    inputs = result.get("inputs")
    if not isinstance(inputs, dict) or inputs.get("drone_model") != "dev_drone":
        raise ValueError('AAA requires a passing Gazebo simulation with the Dev drone (drone_model="dev_drone")')
    revision = result.get("source_revision") or {}
    if (
        result.get("test_exit_code") != 0
        or result.get("timed_out") is True
        or result.get("diagnostics")
        or not result.get("recording", {}).get("metadata_written")
        or revision.get("repository_path") != _container_path(settings, checkout)
        or revision.get("sha") != sha
        or revision.get("dirty") is not False
        or result.get("source_revision_end") != revision
    ):
        raise ValueError("Simulation did not pass for the clean, published source commit")
    completion = result.get("flight_completion")
    if (
        inputs.get("test_kind") not in ("flight", "failsafe")
        or not isinstance(completion, dict)
        or completion.get("recovery_attempted") is not False
        or any(completion.get(field) is not True for field in (
            "airborne_observed", "recorded_landing_and_disarm", "landed", "disarmed",
        ))
    ):
        raise ValueError("AAA requires a simulated flight with confirmed touchdown and disarm in the scenario")
    scenario_id = _require_identifier(inputs.get("aaa_scenario_id"), "simulation aaa_scenario_id")
    startup = result.get("atlas_startup")
    if not isinstance(startup, dict) or startup.get("scenario_id") != scenario_id or startup.get("passed") is not True:
        raise ValueError("Simulation must record a passing Atlas startup for its AAA scenario")
    launch = inputs.get("application_launch")
    launch_file = launch.get("file") if isinstance(launch, dict) else None
    if not isinstance(launch_file, str) or not is_launch_filename(launch_file):
        raise ValueError("Simulation must record the installed launch of the deployed ROS package")
    if launch.get("package") != package:
        raise ValueError("Simulation launched a different ROS package than the requested deployment")
    proof_data = _replay_proof_bytes(result_path, inputs)
    proof = json.loads(proof_data)
    if not isinstance(proof, dict) or proof.get("status") != "passed" or proof.get("scenario_id") != scenario_id:
        raise ValueError("The simulation did not record a passing replay of its AAA scenario")
    arguments = launch.get("arguments", {})
    if not isinstance(arguments, dict) or any(not name or not isinstance(value, str) for name, value in arguments.items()):
        raise ValueError("Simulation launch arguments must map names to strings")
    _require_fresh_application(result)
    return SimulationEvidence(
        str(result_path), hashlib.sha256(data).hexdigest(), scenario_id, launch_file, arguments,
        hashlib.sha256(proof_data).hexdigest(),
    )


def _launch_arguments(arguments: list[str]) -> dict[str, str]:
    parsed = {}
    for argument in arguments:
        if not isinstance(argument, str):
            raise ValueError("Pi launch arguments must use unique name:=value entries")  # noqa: TRY004 - malformed input is a value error to callers
        name, separator, value = argument.partition(":=")
        if not separator or not name or name in parsed:
            raise ValueError("Pi launch arguments must use unique name:=value entries")
        parsed[name] = value
    return parsed


SIM_TIME_TRUE = frozenset({"true", "1", "yes", "on"})


def _planned_pi_launch(evidence: SimulationEvidence, request: dict) -> list[str]:
    if request.get("scenario_id") not in (None, evidence.scenario_id):
        raise ValueError("The planned AAA scenario differs from the passing simulation")
    if request.get("pi_launch_file") not in (None, evidence.launch_file):
        raise ValueError("The Pi launch file differs from the passing simulation")
    arguments = request.get("pi_launch_arguments")
    if arguments is None:
        arguments = [f"{name}:={value}" for name, value in evidence.launch_arguments.items()]
    planned = _launch_arguments(arguments)
    environment = set(request.get("environment_launch_arguments") or [])
    names = evidence.launch_arguments.keys() | planned.keys()
    if environment - names:
        raise ValueError("Environment-specific launch arguments must occur in the Gazebo or Pi launch")
    changed = sorted(name for name in names - environment if evidence.launch_arguments.get(name) != planned.get(name))
    if changed:
        raise ValueError(f"Pi launch arguments differ from simulation: {', '.join(changed)}")
    if planned.get("use_sim_time", "").strip().lower() in SIM_TIME_TRUE:
        # Nothing publishes /clock on the Pi, so ROS-time timers would never fire.
        raise ValueError(
            "The Pi launch would run with use_sim_time:=true, but nothing publishes /clock on the Pi. "
            "Pass use_sim_time:=false in pi_launch_arguments and list use_sim_time in environment_launch_arguments."
        )
    return arguments


def _require_fresh_application(result: dict) -> None:
    if not (result.get("artifacts") or {}).get("workspace_install"):
        raise ValueError("Replay the AAA scenario with a clean workspace install before using it as evidence.")


def _require_simulation_digest(path: Path, evidence: SimulationEvidence) -> dict:
    data = path.read_bytes()
    if path != Path(evidence.path) or hashlib.sha256(data).hexdigest() != evidence.sha256:
        raise ValueError("The passing simulation result changed. Validate the current result in deployment preflight again.")
    if evidence.proof_sha256 is not None:
        proof_path = path.with_name(SCENARIO_PASS_NAME)
        if not proof_path.is_file() or hashlib.sha256(proof_path.read_bytes()).hexdigest() != evidence.proof_sha256:
            raise ValueError("The Atlas replay proof changed. Run deployment preflight again.")
    result = json.loads(data)
    _require_fresh_application(result)
    return result


@dataclass(frozen=True)
class OnboardNetwork:
    address: str
    vicon_profile: str = "vicon"
    needs_hotspot: bool = False
    vicon_error: str | None = None


def _pi_git_error(address: str, platform_url: str, source_url: str) -> str | None:
    for name, url in (("platform", platform_url), ("feature", source_url)):
        try:
            _ssh(address, "GIT_TERMINAL_PROMPT=0 git ls-remote " + shlex.quote(url) + " HEAD >/dev/null", timeout=10)
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            return f"{name} Git access from the Pi at {address} failed: {str(exc).replace(url, name)}"
    return None


def _pi_wifi_profile(address: str) -> str:
    state, _, profile = _ssh(address, "nmcli -g GENERAL.STATE,GENERAL.CONNECTION device show wlan0", timeout=7).partition("\n")
    if state.split(" ", 1)[0] != "100" or not profile:
        raise RuntimeError(f"Pi Wi-Fi is not active yet: {state}")
    return profile


def _probe_pi(address: str, profiles: Sequence[str]) -> tuple[str | None, str | None]:
    try:
        profile = _pi_wifi_profile(address)
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        return None, f"Wi-Fi probe over SSH to the Pi at {address} failed: {exc}"
    if profile not in profiles:
        return None, f"The Pi at {address} reports Wi-Fi profile {profile!r}; expected {' or '.join(profiles)}."
    return profile, None


def _check_laptop_hotspot() -> None:
    profile = os.environ.get("PI_HOTSPOT_PROFILE", LAPTOP_HOTSPOT_PROFILE)
    settings = _run([
        "nmcli", "-g", "connection.interface-name,802-11-wireless.mode,802-11-wireless.ssid,ipv4.method",
        "connection", "show", "id", profile,
    ], timeout=5).splitlines()
    if len(settings) != 4 or settings[1:] != ["ap", HOTSPOT_PROFILE, "shared"]:
        raise RuntimeError(f"Configure {profile} as a shared {HOTSPOT_PROFILE} access point on the USB adapter.")
    interface = os.environ.get("WIFI_IFACE") or settings[0]
    if not interface or interface == "--":
        raise RuntimeError(f"Bind {profile} to the USB Wi-Fi adapter or set WIFI_IFACE.")
    if _run(["nmcli", "-g", "GENERAL.TYPE", "device", "show", interface], timeout=5) != "wifi":
        raise RuntimeError(f"Connect the Wi-Fi adapter {interface} configured for {profile}.")
    for destination in (AAA_PI, "1.1.1.1"):
        route = _run(["ip", "-4", "route", "get", destination], timeout=5).split()
        if "dev" not in route or route[route.index("dev") + 1] == interface:
            raise RuntimeError(f"Use a separate Wi-Fi adapter for {HOTSPOT_PROFILE} so {interface} can leave its client network.")


def _pi_network_command(address: str, *arguments: str, timeout: int = 12) -> str:
    return _ssh(address, shlex.join(["sudo", "-n", "/usr/local/sbin/aaa-deploy-network", *arguments]), timeout=timeout)


def _onboard_network(platform_url: str, source_url: str) -> OnboardNetwork:
    vicon, vicon_error = _probe_pi(AAA_PI, VICON_PROFILES)
    if vicon:
        vicon_error = _pi_git_error(AAA_PI, platform_url, source_url)
        if vicon_error is None:
            return OnboardNetwork(AAA_PI, vicon)

    hotspot, hotspot_error = _probe_pi(HOTSPOT_PI, (HOTSPOT_PROFILE,))
    if hotspot:
        hotspot_error = _pi_git_error(HOTSPOT_PI, platform_url, source_url)
        if hotspot_error:
            raise RuntimeError(f"{vicon_error}\n{hotspot_error}")
    if not vicon and not hotspot:
        raise RuntimeError(f"{vicon_error}\n{hotspot_error}\nRestore either Pi network before deploying.")

    address = HOTSPOT_PI if hotspot else AAA_PI
    try:
        _check_laptop_hotspot()
        _pi_network_command(address, "check")
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError(
            f"{vicon_error}\nHotspot handoff preflight failed: {exc}\n"
            "Verify the laptop USB hotspot profile and the Pi's platform Wi-Fi helper (aaa-deploy-network)."
        ) from exc
    return OnboardNetwork(address, vicon or "vicon", not hotspot, vicon_error)


def _network_preflight(platform_url: str, source_url: str) -> dict[str, object]:
    plan = _onboard_network(platform_url, source_url)
    return {
        "pi_address": plan.address,
        "git_reachable": not plan.needs_hotspot,
        "hotspot_switch_required": plan.needs_hotspot,
        "vicon_error": plan.vicon_error,
    }


def _switch_pi_wifi(address: str, profile: str, target: str, expected: Sequence[str]) -> str:
    try:
        checkpoint = _pi_network_command(address, "switch", profile, timeout=45)
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        hint = "\nCheck the USB adapter's band and channel if the hotspot is missing from the scan." if profile == HOTSPOT_PROFILE else ""
        raise RuntimeError(f"Could not start the Pi Wi-Fi switch to {profile}: {exc}{hint}") from exc
    if not re.fullmatch(r"/org/freedesktop/NetworkManager/Checkpoint/[0-9]+", checkpoint):
        raise RuntimeError("The Pi returned an invalid Wi-Fi checkpoint. The previous connection will recover on timeout.")
    deadline = time.monotonic() + 35
    error = None
    while time.monotonic() < deadline:
        connected, error = _probe_pi(target, expected)
        if connected:
            return checkpoint
        time.sleep(1)
    raise RuntimeError(
        f"Pi Wi-Fi switch to {profile} at {target} timed out: {error}. "
        "NetworkManager will restore its previous Wi-Fi connection."
    )


def _wait_for_vicon(profiles: Sequence[str]) -> None:
    dds_profile = "/etc/microxrce-agent/fastdds_vicon.xml"
    runtime = "/etc/drone-platform/runtime.env"
    check = (
        f"test \"$(readlink -f /etc/microxrce-agent/fastdds_active.xml)\" = {dds_profile} && "
        f"grep -Fxq ROS_DOMAIN_ID=87 {runtime} && "
        f"grep -Fxq FASTDDS_DEFAULT_PROFILES_FILE={dds_profile} {runtime} && "
        f"grep -Fxq FASTRTPS_DEFAULT_PROFILES_FILE={dds_profile} {runtime} && "
        f"grep -Fxq QGC_HOST=192.168.200.178 {runtime} && "
        "grep -Fxq 'Address = 192.168.200.178' /etc/mavlink-router/main.conf || "
        "{ echo 'Vicon ROS and QGroundControl settings are not active yet' >&2; exit 1; }"
    )
    # The preference timer can write the Vicon settings before XRCE has
    # resumed publishing. Use the same live sensor topic as platform setup.
    sample = (
        f"{PI_ROS_SETUP} && export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET ROS_LOCALHOST_ONLY= "
        f"FASTDDS_DEFAULT_PROFILES_FILE={dds_profile} FASTRTPS_DEFAULT_PROFILES_FILE={dds_profile} && "
        "timeout 8s ros2 topic echo --qos-profile sensor_data /fmu/out/sensor_combined --once >/dev/null"
    )
    # The Pi refreshes its ROS network settings on the next preference timer run.
    deadline = time.monotonic() + 120
    previous = None
    error = None
    while time.monotonic() < deadline:
        profile, error = _probe_pi(AAA_PI, profiles)
        if profile:
            try:
                _ssh(AAA_PI, check, timeout=7)
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
                profile, error = None, str(exc)
        if profile and profile == previous:
            try:
                _ssh(AAA_PI, "bash -lc " + shlex.quote(sample), timeout=15)
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
                error = f"Vicon settings are active, but the Pi received no live PX4 ROS sample: {exc}"
            else:
                return
        previous = profile
        time.sleep(2)
    raise RuntimeError(error or "Vicon SSH and network settings did not stay ready after the hotspot was stopped")


def _pi_disarmed(settings: Settings, address: str) -> None:
    script = settings.platform / "scripts/aaa_launching/aaa_px4_check.py"
    output = _run(
        [sys.executable, str(script), "disarmed", "--master", f"tcp:{address}:5760"],
        timeout=20,
    )
    try:
        result = json.loads(output.splitlines()[-1])
    except (IndexError, ValueError) as exc:
        raise RuntimeError("PX4 disarm probe returned invalid JSON") from exc
    if result.get("ok") is not True or result.get("armed") is not False:
        raise RuntimeError(f"PX4 disarm is not confirmed: {result}")


def _published_main(checkout: Path) -> str:
    result = git(checkout, "ls-remote", "--exit-code", "origin", "refs/heads/main")
    return result.split()[0]


def _deployment_worktree(settings: Settings, sha: str) -> Path:
    repository = git(settings.platform, "rev-parse", "--path-format=absolute", "--git-common-dir")
    repository_key = hashlib.sha256(repository.encode()).hexdigest()[:16]
    path = settings.jobs.parent / "platform-worktrees" / repository_key / sha
    with workspace_lock(settings.workspace):
        if not path.exists() and not path.is_symlink():
            path.parent.mkdir(parents=True, exist_ok=True)
            if git(settings.platform, "cat-file", "-e", f"{sha}^{{commit}}", required=False) is None:
                git(settings.platform, "fetch", "--no-tags", "origin", "refs/heads/main", timeout=120)
            git(settings.platform, "worktree", "add", "--detach", str(path), sha, timeout=120)
        if path.resolve() != path or git_root(path) != path or git(
            path, "rev-parse", "--path-format=absolute", "--git-common-dir",
        ) != repository:
            raise ValueError(f"Expected an Athena platform worktree at {path}")
        _require_clean_commit(path, sha)
    return path


@dataclass(frozen=True)
class ValidatedDeployment:
    platform: Path
    checkout: Path
    platform_url: str
    source_url: str
    simulation: SimulationEvidence
    launch_arguments: list[str]


def _validate_deployment(settings: Settings, request: dict, preflight: dict | None = None) -> ValidatedDeployment:
    path, package, source_sha, platform_sha, result_path = (request[field] for field in REQUIRED_DEPLOYMENT_INPUTS)
    if not IDENTIFIER.fullmatch(package) or not SHA.fullmatch(source_sha) or not SHA.fullmatch(platform_sha):
        raise ValueError("Invalid package name or commit SHA")
    platform_url = git(settings.platform, "remote", "get-url", "origin")
    # Preflight records do not expire, so publication is re-checked at deployment too.
    if _published_main(settings.platform) != platform_sha:
        raise ValueError("Publish the platform main commit before Pi deployment")
    platform = _deployment_worktree(settings, platform_sha)
    source_url = (
        _manifest_url(replace(settings, platform=platform), path, source_sha)
        if preflight is None else preflight["source_url"]
    )
    checkout = feature_checkout(settings.workspace, path, source_url)
    if preflight is None:
        simulation = _verified_simulation(settings, checkout, source_sha, result_path, package=package)
        launch_arguments = _planned_pi_launch(simulation, request)
    else:
        # The clean pinned platform tree and exact result bytes were validated before confirmation.
        if preflight["platform_url"] != platform_url or preflight["checkout"] != str(checkout):
            raise ValueError("Deployment checkout or origin changed. Run deployment preflight again.")
        simulation = SimulationEvidence(**preflight["simulation"])
        _require_simulation_digest(_simulation_result_path(settings, result_path), simulation)
        launch_arguments = preflight["launch_arguments"]
    _require_clean_commit(checkout, source_sha)
    _require_standalone_feature(checkout, package)
    # The Pi commit check follows the install.
    if repository_identity(git(checkout, "remote", "get-url", "origin")) != repository_identity(source_url):
        raise ValueError("The feature checkout origin differs from the platform pin")
    if _published_main(checkout) != source_sha:
        raise ValueError("Publish the feature main commit before Pi deployment")
    if preflight is None:
        _validate_replay(replace(settings, platform=platform), checkout, source_sha, package, simulation,
                         request.get("world_sha256"))
    elif simulation.proof_sha256 is None:
        raise ValueError("The deployment preflight needs a verified Atlas replay proof. Run preflight again.")
    return ValidatedDeployment(platform, checkout, platform_url, source_url, simulation, launch_arguments)


def preflight_deployment(settings: Settings, request: dict) -> dict[str, object]:
    validated = _validate_deployment(settings, request)
    retry_evidence = validate_retry_evidence(settings.workspace, settings.jobs, validated.simulation.scenario_id, request)
    result = _network_preflight(validated.platform_url, validated.source_url)
    changes = _ssh(
        str(result["pi_address"]),
        "git --no-optional-locks -C ~/drone-platform/repo status --porcelain=v1 --untracked-files=all",
    )
    if changes:
        raise ValueError("The Pi platform checkout has local changes. Resolve them before deployment.")
    preflight_id = uuid.uuid4().hex
    folder = settings.jobs.parent / "preflights"
    folder.mkdir(parents=True, exist_ok=True)
    _write_json(folder / f"{preflight_id}.json", {
        "platform": str(settings.platform),
        "inputs": {field: request.get(field) for field in DEPLOYMENT_INPUTS},
        "validated": {
            "checkout": str(validated.checkout),
            "platform_url": validated.platform_url,
            "source_url": validated.source_url,
            "simulation": asdict(validated.simulation),
            "launch_arguments": validated.launch_arguments,
            "retry_evidence": retry_evidence,
        },
    })
    return {
        **result, "preflight_id": preflight_id, "platform_worktree": str(validated.platform),
        "scenario_id": validated.simulation.scenario_id, "pi_launch_file": validated.simulation.launch_file,
        "pi_launch_arguments": validated.launch_arguments,
        "retry_evidence": retry_evidence,
    }


def require_deployment_preflight(settings: Settings, preflight_id: str | None, request: dict) -> dict:
    if not preflight_id or not re.fullmatch(r"[0-9a-f]{32}", preflight_id):
        raise ValueError("preflight_id must be a 32-character hex ID")
    path = settings.jobs.parent / "preflights" / f"{preflight_id}.json"
    if not path.is_file():
        raise ValueError("Unknown deployment preflight in this workspace")
    record = json.loads(path.read_text(encoding="utf-8"))
    inputs = record.get("inputs") or {}
    if (
        record.get("platform") != str(settings.platform)
        or (inputs | {"retry_evidence_path": inputs.get("retry_evidence_path")})
        != {field: request.get(field) for field in DEPLOYMENT_INPUTS}
        or not isinstance(record.get("validated"), dict)
    ):
        raise ValueError("Deployment inputs changed. Run preflight_onboard for the current inputs.")
    validated = record["validated"]
    retry_evidence = validate_retry_evidence(
        settings.workspace, settings.jobs, validated["simulation"]["scenario_id"], request,
    )
    if retry_evidence != validated.get("retry_evidence"):
        raise ValueError("Physical replay evidence changed. Run preflight_onboard again.")
    return validated


def ground_setup_evidence(request: dict) -> dict[str, bool]:
    if request.get("ground_setup_confirmed") is True:
        return {"ground_setup_confirmed": True}
    raise ValueError("Obtain fresh operator confirmation of the ground setup with confirm_ground_setup.")


def deploy(settings: Settings, job_dir: Path, request: dict) -> dict:
    ground_setup = ground_setup_evidence(request)
    path = request["repository_path"]
    package = request["package_name"]
    source_sha = request["source_sha"]
    platform_sha = request["platform_sha"]
    _set_job_phase(job_dir, "validating_deployment")
    preflight = require_deployment_preflight(settings, request.get("preflight_id"), request)
    validated = _validate_deployment(settings, request, preflight)
    if settings.platform != validated.platform:
        settings = replace(settings, platform=validated.platform)

    network = str(settings.platform / "scripts/networking/operator_network.sh")
    _set_job_phase(job_dir, "checking_pi_network")
    plan = _onboard_network(validated.platform_url, validated.source_url)
    address = plan.address
    _pi_disarmed(settings, address)
    if plan.needs_hotspot:
        _set_job_phase(job_dir, "switching_to_hotspot")
        _run([network, "hotspot"], timeout=30)
        checkpoint = _switch_pi_wifi(address, HOTSPOT_PROFILE, HOTSPOT_PI, (HOTSPOT_PROFILE,))
        address = HOTSPOT_PI
        if error := _pi_git_error(address, validated.platform_url, validated.source_url):
            raise RuntimeError(f"{plan.vicon_error}\n{error}\nNetworkManager will restore the Pi's Vicon connection.")
        _pi_disarmed(settings, address)
        _pi_network_command(address, "finish", checkpoint)
    log = job_dir / "deployment.log"
    _set_job_phase(job_dir, "installing_on_pi")
    code = _run_logged(
        _ssh_command(address, "cd ~/drone-platform/repo && python3 scripts/onboard/deploy.py ros"),
        log, timeout=3600,
    )
    if code:
        raise RuntimeError(f"Pi ROS deployment exited {code}; inspect {log}: {tail(log)}")
    _set_job_phase(job_dir, "verifying_pi_install")
    check = (
        "git -C ~/drone-platform/repo rev-parse HEAD && "
        f"git -C {PI_WORKSPACE}/{shlex.quote(path)} rev-parse HEAD && "
        "bash -lc " + shlex.quote(f"{PI_ROS_SETUP} && ros2 pkg prefix {shlex.quote(package)}")
    )
    lines = _ssh(address, check).splitlines()
    if len(lines) < 3 or lines[0] != platform_sha or lines[1] != source_sha:
        raise RuntimeError(f"Pi commit verification failed: {lines}")
    used_hotspot = address == HOTSPOT_PI
    if used_hotspot:
        _set_job_phase(job_dir, "restoring_vicon_network")
        expected = VICON_PROFILES if plan.vicon_profile == "vicon" else (plan.vicon_profile,)
        try:
            checkpoint = _switch_pi_wifi(address, plan.vicon_profile, AAA_PI, expected)
            _pi_network_command(AAA_PI, "finish", checkpoint)
            _run([network, "normal"], timeout=60)
            _wait_for_vicon(expected)
        except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
            raise RuntimeError(f"Pi ROS deployment and both commits verified. Network restoration failed: {exc}; see {log}") from exc
    return {
        "platform_sha": platform_sha,
        "source_sha": source_sha,
        "package_prefix": lines[-1],
        "deployment_log": str(log),
        "simulation_result": validated.simulation.path,
        "simulation_evidence": asdict(validated.simulation),
        "pi_launch_arguments": validated.launch_arguments,
        "repository_path": path,
        "checkout": str(validated.checkout),
        "platform_worktree": str(validated.platform),
        "package_name": package,
        "used_hotspot": used_hotspot,
        "ground_setup": ground_setup,
        "retry_evidence": preflight.get("retry_evidence"),
    }


def _get_json(url: str, timeout: float = 3) -> dict:
    with urlopen(url, timeout=timeout) as response:
        value = json.load(response)
    if not isinstance(value, dict):
        raise ValueError(f"Expected JSON object from {url}")  # noqa: TRY004 - malformed input is a value error to callers
    return value


def _bringup_digest(package: Path) -> str:
    digest = hashlib.sha256()
    for path in sorted(package.rglob("*")):
        if ".git" in path.parts or "__pycache__" in path.parts or path.suffix == ".pyc":
            continue
        if path.is_symlink():
            digest.update(f"link:{path.relative_to(package)}:{os.readlink(path)}\n".encode())
        elif path.is_file():
            digest.update(f"file:{path.relative_to(package)}:".encode())
            with path.open("rb") as stream:
                digest.update(hashlib.file_digest(stream, "sha256").digest())
    return digest.hexdigest()


def _container_path(settings: Settings, host_path: Path) -> str:
    return str(CONTAINER_WORKSPACE / host_path.resolve().relative_to(settings.workspace))


def _atlas_shell(settings: Settings, atlas_setup: Path, command: str) -> str:
    """A drone-aaa shell command with ROS, the workspace, and the staged atlas_bringup sourced."""

    return f"{CONTAINER_ROS_SETUP} && source {shlex.quote(_container_path(settings, atlas_setup))} && {command}"


def _docker_ros(settings: Settings, arguments: list[str], atlas_setup: Path) -> list[str]:
    return [
        "docker", "exec",
        "--user", f"{os.getuid()}:{os.getgid()}",
        "--workdir", str(CONTAINER_WORKSPACE), "drone-aaa", "bash", "-lc",
        _atlas_shell(settings, atlas_setup, "exec " + shlex.join(arguments)),
    ]


def _start_dashboard(settings: Settings, job_dir: Path) -> None:
    dashboard = urlsplit(DASHBOARD_URL)
    health_url = DASHBOARD_URL + "/api/atlas/px4-checker"
    try:
        health = _get_json(health_url)
    except OSError:
        health = None
    except ValueError as exc:
        raise RuntimeError(f"Port {dashboard.port} serves something other than the Atlas dashboard: {exc}") from exc
    if health is not None:
        if health.get("configured") is not True or health.get("drone_platform_path") != str(settings.platform):
            raise RuntimeError(f"Port {dashboard.port} has an Atlas dashboard configured for another platform")
        return
    log = (job_dir / "dashboard.log").open("ab")
    try:
        subprocess.Popen(
            [sys.executable, str(settings.atlas / "scripts/startup_atlas_dashboard.py"),
             "--host", str(dashboard.hostname), "--port", str(dashboard.port),
             "--drone-platform-path", str(settings.platform)],
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
        )
    finally:
        log.close()
    for _ in range(30):
        try:
            if _get_json(health_url, 1).get("configured") is True:
                return
        except (OSError, ValueError):
            pass  # Still starting.
        time.sleep(0.3)
    raise RuntimeError(f"Atlas dashboard did not start; inspect {job_dir / 'dashboard.log'}")


def _stop_staged_bridge(container: str, bridge_id: str) -> None:
    # ROS launch and its child nodes inherit the marker. Find them even if the
    # launch process exited before recording a PID or left a child behind.
    script = """
from contextlib import suppress
from pathlib import Path
import os
import signal
import sys

marker = ("ATHENA_ATLAS_BRIDGE_ID=" + sys.argv[1]).encode()
for entry in Path("/proc").iterdir():
    if not entry.name.isdecimal():
        continue
    with suppress(FileNotFoundError, ProcessLookupError, PermissionError):
        fd = os.pidfd_open(int(entry.name))
        try:
            if marker in (entry / "environ").read_bytes().split(b"\\0"):
                signal.pidfd_send_signal(fd, signal.SIGTERM)
        finally:
            os.close(fd)
"""
    _run(["docker", "exec", "--user", f"{os.getuid()}:{os.getgid()}", container, "python3", "-c", script, bridge_id])


def _bridge_port_in_use() -> bool:
    try:
        with socket.create_connection((defaults.AAA_BRIDGE_HOST, defaults.AAA_BRIDGE_PORT), timeout=0.5):
            return True
    except ConnectionRefusedError:
        return False


def _start_staged_bridge(settings: Settings, job_dir: Path, atlas_setup: Path, pose_topic: str) -> tuple[str, str]:
    runtime = _aaa_runtime_directory()
    identity = _run(["docker", "inspect", "--format", "{{.Id}}", "drone-aaa"])
    ownership = runtime / "bridge.json"
    owner = {}
    with suppress(OSError, ValueError):
        owner = json.loads(ownership.read_text(encoding="utf-8"))
    if isinstance(owner, dict) and owner.get("container") == identity:
        old_id = owner.get("bridge_id")
        old_pid = owner.get("pid")
        if isinstance(old_id, str) and re.fullmatch(r"[0-9a-f]{32}", old_id):
            _stop_staged_bridge(identity, old_id)
        elif type(old_pid) is int and old_pid > 1 and _bridge_port_in_use():
            # Older preparations tracked only the ROS launch PID.
            arguments = _run(["docker", "exec", identity, "cat", f"/proc/{old_pid}/cmdline"])
            if "\0launch\0atlas_bringup\0atlas_bringup.launch.py\0" not in arguments:
                raise RuntimeError("The running Atlas bridge does not match Athena's previous preparation.")
            _run(["docker", "exec", identity, "kill", "-TERM", str(old_pid)])
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and _bridge_port_in_use():
            time.sleep(0.2)
    if _bridge_port_in_use():
        raise RuntimeError(
            f"Port {defaults.AAA_BRIDGE_PORT} is still in use. Stop the previous Atlas bridge before preparing AAA."
        )

    bridge_id = uuid.uuid4().hex
    _write_json(ownership, {"container": identity, "bridge_id": bridge_id})
    bridge_log = job_dir / "atlas_bringup.log"
    shell = _atlas_shell(
        settings, atlas_setup,
        f"exec ros2 launch atlas_bringup atlas_bringup.launch.py {shlex.quote(f'pose_topic:={pose_topic}')} "
        f">> {shlex.quote(_container_path(settings, bridge_log))} 2>&1",
    )
    try:
        _run([
            "docker", "exec", "-d", "--user", f"{os.getuid()}:{os.getgid()}",
            "--env", f"ATHENA_ATLAS_BRIDGE_ID={bridge_id}", identity, "bash", "-lc", shell,
        ])
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            with suppress(OSError, ValueError):
                snapshot = _get_json(BRIDGE_URL + "/v1/atlas/snapshot", 1)
                if snapshot.get("bridge_id") == bridge_id:
                    return identity, bridge_id
            time.sleep(0.2)
        raise RuntimeError(f"Atlas bridge did not start; inspect {bridge_log}: {tail(bridge_log)}")
    except Exception:
        with suppress(OSError, RuntimeError, subprocess.SubprocessError):
            _stop_staged_bridge(identity, bridge_id)
        raise


def _deployed_checkout(settings: Settings, deployed: dict) -> Path:
    checkout = Path(deployed["checkout"]).resolve()
    if not checkout.is_relative_to(settings.workspace):
        raise ValueError("The deployment belongs to a different workspace")
    return checkout


def _deployment_simulation(settings: Settings, deployed: dict) -> tuple[SimulationEvidence, dict]:
    evidence = SimulationEvidence(**deployed["simulation_evidence"])
    result = _require_simulation_digest(_simulation_result_path(settings, deployed["simulation_result"]), evidence)
    return evidence, result


def _fence_configuration(settings: Settings, profile: str) -> dict:
    """Read the saved fence from the launcher checkout, in a fresh process for its current files."""

    return json.loads(_run([
        sys.executable, "-B", str(FENCE_MODULE), str(settings.platform / "scripts/aaa_launching"), profile,
    ]))


def _replay_proof_bytes(result_path: Path, inputs: dict) -> bytes:
    """Read the proof from a run that executed the Atlas replay command."""

    test_argv = inputs.get("test_argv")
    if not isinstance(test_argv, list) or test_argv[1:3] != list(SCENARIO_REPLAY_COMMAND):
        raise ValueError(
            "The AAA simulation must replay the committed Atlas scenario with "
            "python3 -m atlas_bringup.simulate_scenario"
        )
    proof_path = result_path.with_name(SCENARIO_PASS_NAME)
    if not proof_path.is_file():
        raise ValueError("The simulation run did not produce an Atlas scenario pass")
    return proof_path.read_bytes()


def _replay_proof(result_path: Path, inputs: dict) -> dict:
    return json.loads(_replay_proof_bytes(result_path, inputs))


def _validate_replay(settings: Settings, checkout: Path, sha: str, package: str,
                     evidence: SimulationEvidence, world_sha256: str | None) -> None:
    if not isinstance(world_sha256, str) or not re.fullmatch(r"[0-9a-f]{64}", world_sha256):
        raise ValueError("Specify the SHA-256 of the agreed Gazebo world in world_sha256")
    result_path = Path(evidence.path)
    result = _require_simulation_digest(result_path, evidence)
    inputs = result["inputs"]
    if inputs.get("world_sha256") != world_sha256:
        raise ValueError("The simulation used a different Gazebo world than the agreed world")
    proof = _replay_proof(result_path, inputs)
    profile = proof.get("fence_profile")
    if profile not in FENCE_PROFILES:
        raise ValueError("The Atlas replay did not record a valid AAA fence profile")
    fence = _fence_configuration(settings, profile)
    with tempfile.TemporaryDirectory(prefix="athena-replay-") as staging:
        staged, manifest = stage_atlas(Path(staging), checkout, sha, evidence.scenario_id, package)
        scenario = read_scenario(manifest, evidence.scenario_id, package)
        module_path = staged / "atlas_bringup/scenarios" / f"{evidence.scenario_id}.py"
        source = module_path.read_text(encoding="utf-8") if module_path.is_file() else None
        _scenario_pass(settings, scenario, source, evidence.path, fence)


def _scenario_pass(
    settings: Settings, scenario: dict, module_source: str | None, simulation_result: str, fence: dict,
) -> dict:
    result_path = Path(simulation_result)
    result = json.loads(result_path.read_text(encoding="utf-8"))
    inputs = result["inputs"]
    profile_parameters = aaa_vision_parameters(settings.platform / "scripts")
    bridge = groundstation_pins(settings.platform, (VICON_BRIDGE_SOURCE,))[VICON_BRIDGE_SOURCE]
    used = inputs.get("px4_parameters") or {}
    vicon = result.get("simulated_vicon") or {}
    if (
        not vicon.get("px4_external_vision")
        or (vicon.get("px4_bridge") or {}).get("revision") != bridge.sha
        or any(used.get(name) != value for name, value in profile_parameters.items())
    ):
        raise ValueError(
            "The scenario simulation did not fly PX4 on the simulated Vicon through the pinned px4_ros_bridge "
            "with the matching AAA PX4 settings; replay the scenario again"
        )
    if scenario.get("feature_node") and (inputs.get("application_launch") or {}).get("package") != scenario["feature_package"]:
        raise ValueError("The scenario simulation did not launch the deployed feature package")
    proof = _replay_proof(result_path, inputs)
    verify_scenario_pass(scenario, module_source, proof)
    if proof.get("fence_profile") != fence["profile"]:
        raise ValueError("The scenario simulation used a different AAA fence profile")
    if proof.get("fence") != fence:
        raise ValueError("The scenario simulation used a different saved AAA fence. Replay with the current plan.")
    world_sha256 = inputs.get("world_sha256")
    if (
        not isinstance(world_sha256, str)
        or not re.fullmatch(r"[0-9a-f]{64}", world_sha256)
        or proof.get("world_sha256") != world_sha256
    ):
        raise ValueError("The Atlas replay proof does not match the Gazebo world in the result")
    if used.get("COM_RC_IN_MODE") != 1:
        raise ValueError("The AAA replay requires COM_RC_IN_MODE=1")
    spawn = inputs.get("spawn_pose", {})
    x, y, yaw = fence["takeoff_pose"]
    if not all(isinstance(spawn.get(key), (int, float)) and math.isfinite(spawn[key]) for key in ("x_m", "y_m", "yaw_rad")):
        raise ValueError("The scenario simulation must record a Gazebo start pose")
    yaw_error = (math.degrees(spawn["yaw_rad"]) - yaw + 180) % 360 - 180
    if math.hypot(spawn["x_m"] - x, spawn["y_m"] - y) > ORIGIN_HORIZONTAL_TOLERANCE_M or abs(yaw_error) > ORIGIN_YAW_TOLERANCE_DEG:
        raise ValueError("The Gazebo start pose does not match the selected AAA takeoff pose")
    return proof


def _configured_vicon(settings: Settings) -> tuple[str, str, str]:
    config = runpy.run_path(str(settings.platform / "scripts/config.py"))
    if "aaa_vicon_pose_topics" not in config:
        raise ValueError("Update the drone_platform checkout to configure the AAA Vicon object")
    pose_topic, root_topic = config["aaa_vicon_pose_topics"]()
    return config["AAA_VICON_OBJECT_NAME"], pose_topic, root_topic


def _verify_vicon_selection(settings: Settings, selection: dict | None) -> dict:
    object_name, pose_topic, root_topic = _configured_vicon(settings)
    if (
        not isinstance(selection, dict) or selection.get("object_name") != object_name
        or selection.get("pose_topic") != pose_topic or selection.get("source_topic") not in (pose_topic, root_topic)
    ):
        raise ValueError("The Vicon object or pose topic differs from AAA preparation; prepare AAA again")
    return selection


def _connect_dashboard_bridge(settings: Settings, job_dir: Path, atlas_setup: Path, pose_topic: str) -> None:
    owner = _start_staged_bridge(settings, job_dir, atlas_setup, pose_topic)
    try:
        # Atlas caches the displayed fence by bridge URL. Reconnect through the
        # loopback alias first so a new preparation clears the earlier readback.
        for host in ("localhost", "127.0.0.1"):
            dashboard_request = Request(
                DASHBOARD_URL + "/api/atlas/connect",
                data=json.dumps({"host": host, "port": defaults.AAA_BRIDGE_PORT}).encode(),
                headers={"Content-Type": "application/json"}, method="POST",
            )
            with urlopen(dashboard_request, timeout=5) as response:
                connected = json.load(response)
            if connected.get("connected") is not True:
                raise RuntimeError(f"Atlas dashboard bridge connection failed: {connected}")
    except Exception:
        with suppress(OSError, RuntimeError, subprocess.SubprocessError):
            _stop_staged_bridge(*owner)
        raise


def _prepare_platform(
    settings: Settings, job_dir: Path, run_id: str, fence: dict, atlas_setup: Path,
    *, expected_vicon: dict | None = None,
) -> tuple[Path, Path, dict]:
    profile = fence["profile"]
    _, pose_topic, _ = _configured_vicon(settings)
    _start_dashboard(settings, job_dir)
    launcher = settings.platform / "scripts/aaa_launching/drone_in_AAA_launch"
    selection_path = job_dir / "vicon.json"
    env = {
        **_worker_environment(),
        "WORKSPACE": str(settings.workspace),
        "ATHENA_VICON_SELECTION_FILE": str(selection_path),
    }
    log = job_dir / "aaa_prepare.log"
    code = _run_logged(
        [sys.executable, str(launcher), "--prepare-only", "--dashboard-url", DASHBOARD_URL,
         "--run-id", run_id, "--fence-profile", profile,
         "--dashboard-bridge-command", sys.executable, "-m", "athena_ros2.aaa.workflow",
         "--connect-dashboard-bridge", str(job_dir), str(atlas_setup), pose_topic,
         str(settings.workspace), str(settings.platform), str(settings.atlas)],
        log, timeout=1800, env=env,
    )
    if code:
        raise RuntimeError(f"AAA preparation failed; inspect {log}: {tail(log)}")
    if not selection_path.is_file():
        raise ValueError("AAA preparation did not report the Vicon source; update the drone_platform checkout")
    vicon = _verify_vicon_selection(settings, json.loads(selection_path.read_text(encoding="utf-8")))
    if vicon["pose_topic"] != pose_topic:
        raise ValueError("The Vicon pose topic changed during AAA preparation; prepare AAA again")
    if expected_vicon is not None and vicon != expected_vicon:
        raise ValueError("The Vicon source changed during battery recovery; prepare AAA again")
    _get_json(DASHBOARD_URL + "/api/atlas/snapshot")
    return log, job_dir / "atlas_bringup.log", vicon


# Shared AAA Atlas builds, one per staged package, under the workspace cache.
ATLAS_CACHE = "atlas_aaa"
ATLAS_DEPENDENCIES = ("px4_ros_bridge", "vicon_receiver", "vicon_velocity_estimator", "drone_bringup")


def _read_record(path: Path) -> dict | None:
    with suppress(OSError, ValueError):
        record = json.loads(path.read_text(encoding="utf-8"))
        return record if isinstance(record, dict) else None
    return None


def _prepare_atlas_install(
    settings: Settings, staged: Path, bringup_digest: str,
) -> tuple[Path, Path, Path, str, bool]:
    """Build each staged Atlas package once and share its install between AAA jobs.

    The cache entry is named after the staged files and the container image.
    A complete entry is never changed, and flight checks both digests again
    before it uses one. Returns the cached package, its setup.bash, the Atlas
    build log, the install digest, and whether an earlier Atlas build was reused.
    """

    cache = cache_dir(settings.workspace, ATLAS_CACHE)
    image = _run(["docker", "image", "inspect", "--format", "{{.Id}}", IMAGE])
    root = cache / hashlib.sha256(f"{image}\0{bringup_digest}".encode()).hexdigest()[:16]
    package, install = root / "atlas_bringup", root / "atlas_install"
    setup = install / "setup.bash"
    complete = _read_record(root / "complete.json")
    atlas_built = (
        complete is not None and setup.is_file() and _bringup_digest(package) == bringup_digest
        and _bringup_digest(install) == complete.get("install_digest")
    )
    # The platform packages Atlas runs with are built into the workspace itself.
    install_root = settings.workspace / "install"
    dependency_inputs = {
        "platform": str(settings.platform),
        "manifests": _bringup_digest(settings.platform / "manifests"),
        "image": image,
    }
    dependencies_path = cache / "dependencies.json"
    dependencies = _read_record(dependencies_path)
    if (
        atlas_built and dependencies is not None and dependencies.get("inputs") == dependency_inputs
        and _bringup_digest(install_root) == dependencies.get("underlay_digest")
        and _bringup_digest(settings.workspace / "src") == dependencies.get("source_digest")
    ):
        stage_dependencies(settings.platform, settings.workspace, "aaa")
        return package, setup, Path(complete["build_log"]), complete["install_digest"], True

    if not atlas_built:
        shutil.rmtree(root, ignore_errors=True)
        root.mkdir()
        staged.rename(package)
    with closing(DevelopmentContainer(platform=settings.platform, workspace=settings.workspace)) as development:
        build = development.call("build_atlas", {
            "targets": ATLAS_DEPENDENCIES,
            "scaffold": None if atlas_built else _container_path(settings, package),
            "install": None if atlas_built else _container_path(settings, install),
        }, dependencies="aaa", workspace_locked=True)
    build_log = settings.workspace / Path(build["log_path"]).relative_to(CONTAINER_WORKSPACE)
    if build["timed_out"] or build["exit_code"] != 0 or not setup.is_file():
        target = "Atlas dependency" if atlas_built else "atlas_bringup"
        raise RuntimeError(f"{target} build failed; inspect {build_log}: {tail(build_log)}")
    if atlas_built:
        build_log, install_digest = Path(complete["build_log"]), complete["install_digest"]
    else:
        if _bringup_digest(package) != bringup_digest:
            raise ValueError("Staged AAA bringup or scenario changed during the build; prepare AAA again")
        install_digest = _bringup_digest(install)
        # Colcon setup files keep their install prefix, so the entry stays where it was built.
        _write_json(root / "complete.json", {"build_log": str(build_log), "install_digest": install_digest})
    _write_json(dependencies_path, {
        "inputs": dependency_inputs,
        "underlay_digest": _bringup_digest(install_root),
        "source_digest": _bringup_digest(settings.workspace / "src"),
    })
    return package, setup, build_log, install_digest, atlas_built


def _heading_drift_m(maneuver: dict) -> float:
    """How far a forward/right waypoint moves if launch yaw is off by the allowed tolerance."""

    if maneuver.get("north_m") is not None:
        return 0.0
    distance = math.hypot(maneuver["forward_m"], maneuver["right_m"])
    return 2 * distance * math.sin(math.radians(ORIGIN_YAW_TOLERANCE_DEG) / 2)


def prepare(settings: Settings, job_dir: Path, run_id: str, request: dict) -> dict:
    _set_job_phase(job_dir, "staging_atlas")
    profile = request.get("fence_profile", defaults.AAA_FENCE_PROFILE)
    if profile not in FENCE_PROFILES:
        raise ValueError("AAA fence_profile must be original or alternative")
    _configured_vicon(settings)
    deployed = _deploy_result(settings, request)
    checkout = _deployed_checkout(settings, deployed)
    scenario_id = _require_identifier(request["scenario_id"], "scenario_id")
    simulation, _ = _deployment_simulation(settings, deployed)
    if scenario_id != simulation.scenario_id:
        raise ValueError("AAA preparation scenario differs from the verified simulation")
    # Staging reads the scenario from the deployed commit, not the working tree.
    # Stage beside the shared Atlas builds so a new build moves in without a copy.
    with tempfile.TemporaryDirectory(prefix=".stage-", dir=cache_dir(settings.workspace, ATLAS_CACHE)) as staging_dir:
        package, manifest = stage_atlas(Path(staging_dir), checkout, deployed["source_sha"], scenario_id, deployed["package_name"])
        scenario = read_scenario(manifest, scenario_id, deployed["package_name"])
        portable = portable_digest(scenario) is not None
        # Check planned waypoints and feature regions against the saved fence. The
        # flight session checks every target again from the measured launch point.
        fence = _fence_configuration(settings, profile)
        takeoff_heading = takeoff_heading_rad(fence)
        regions = []
        for step in scenario["steps"] if portable else ():
            maneuver = step["maneuver"]
            if maneuver["kind"] == "goto":
                regions.append((*waypoint_north_east(maneuver, takeoff_heading),
                                FENCE_TOLERANCE_M + ORIGIN_HORIZONTAL_TOLERANCE_M + _heading_drift_m(maneuver)))
            if maneuver["kind"] == "feature_phase":
                # No polygon means the whole room: the session keeps the feature
                # inside the fence tolerance itself.
                polygon = FeatureRegion.from_mapping(maneuver.get("region")).polygon or ()
                regions.extend(
                    (north, east, FENCE_TOLERANCE_M + ORIGIN_HORIZONTAL_TOLERANCE_M)
                    for north, east in polygon
                )
        check_targets(fence, regions)
        module = package / "atlas_bringup/scenarios" / f"{scenario_id}.py"
        module_source = None if portable else module.read_text(encoding="utf-8")
        _write_json(
            manifest.with_name(SCENARIO_PASS_NAME), _scenario_pass(settings, scenario, module_source, simulation.path, fence),
        )
        _write_json(manifest.with_name(FENCE_CONFIG_NAME), fence)
        bringup_digest = _bringup_digest(package)
        with workspace_lock(settings.workspace):
            package, atlas_setup, build_log, install_digest, reused = _prepare_atlas_install(settings, package, bringup_digest)
    manifest = package / "config" / manifest.name
    _set_job_phase(job_dir, "live_preflight")
    log, bridge_log, vicon = _prepare_platform(settings, job_dir, run_id, fence, atlas_setup)
    return {
        "run_id": run_id,
        "dashboard_url": DASHBOARD_URL,
        "prepare_log": str(log),
        "bridge_log": str(bridge_log),
        "vicon": vicon,
        "deploy_job_id": request["deploy_job_id"],
        "scenario_id": scenario_id,
        "source_sha": deployed["source_sha"],
        "fence_profile": profile,
        "takeoff_pose_vicon": dict(zip(("x_m", "y_m", "yaw_deg"), fence["takeoff_pose"])),
        "manifest": str(manifest),
        "atlas_setup": str(atlas_setup),
        "bringup_digest": bringup_digest,
        "atlas_flight_code_digest": atlas_flight_code_digest(package / "atlas_bringup"),
        "install_digest": install_digest,
        "bringup_build_log": str(build_log),
        "bringup_build_reused": reused,
    }


def _start_pi_launch(
    run_id: str, package: str, launch_file: str, arguments: list[str], *, arm_watch: str,
) -> tuple[int, str]:
    if not IDENTIFIER.fullmatch(package) or not is_launch_filename(launch_file):
        raise ValueError("pi_package and pi_launch_file must name a ROS package and launch file")
    if any(not isinstance(item, str) or not item for item in arguments):
        raise ValueError("pi_launch_arguments must be nonempty strings")
    _require_identifier(run_id, "Pi run ID")
    # A battery-change retry can reuse the Atlas run ID. Keep the previous log if its copy failed.
    remote_dir = PI_TEST_RUNS / f"{run_id}-{uuid.uuid4().hex[:12]}"
    remote_log = f"{remote_dir}/{package}.log"
    # The feature publishes to PX4 directly. Athena's supervisor, which lives
    # only in this run's folder, kills it when Atlas takes over or falls silent,
    # and when PX4 arms: always in the grounded check, and in a flight while no
    # Atlas session is attached (a forced arm would skip SH unseen).
    if arm_watch not in ARM_WATCH_FLAGS:
        raise ValueError(f"Unknown arming watch {arm_watch!r}")
    supervisor = f"{remote_dir}/{FEATURE_SUPERVISOR.name}"
    content = base64.b64encode(FEATURE_SUPERVISOR.read_bytes()).decode()
    flags = [ARM_WATCH_FLAGS[arm_watch]]
    if arm_watch == ARM_WATCH_ALWAYS:
        flags.extend(["--ready-file", str(remote_dir / BENCH_READY_FILE)])
    ros = f"{PI_ROS_SETUP} && exec " + shlex.join([
        "python3", supervisor, *flags, "--",
        "ros2", "launch", package, launch_file, *arguments,
    ])
    command = (
        f"mkdir -p {PI_TEST_RUNS} && mkdir {remote_dir} || exit; "
        f"echo {content} | base64 -d >{supervisor} || exit; "
        f"setsid bash -lc {shlex.quote(ros)} </dev/null >{remote_log} 2>&1 & echo $!"
    )
    output = _ssh(AAA_PI, command)
    pid = int(output.splitlines()[-1])
    return pid, remote_log


def _stop_pi_launch(pid: int) -> None:
    def running() -> bool:
        # A failed SSH probe cannot confirm the process group went away.
        return str(pid) in _ssh(AAA_PI, "ps -eo pgid=", timeout=5).split()

    if not running():
        return
    _ssh(AAA_PI, f"kill -INT -- -{pid}")
    for _ in range(20):
        if not running():
            return
        time.sleep(0.5)
    raise RuntimeError(f"Pi test launch process group {pid} did not stop after SIGINT")


def _cleanup_pi_run(
    remote_log: str | None, *, stopped: bool, disarmed: bool, log_copied: bool,
) -> tuple[bool, str | None]:
    if remote_log is None or not (stopped and disarmed and log_copied):
        return False, None
    directory = PurePosixPath(remote_log).parent
    run_id, _, suffix = directory.name.rpartition("-")
    if directory.parent != PI_TEST_RUNS or not IDENTIFIER.fullmatch(run_id) or not re.fullmatch(r"[0-9a-f]{12}", suffix):
        return False, f"Unexpected Pi test run directory: {directory}"
    try:
        _ssh(AAA_PI, shlex.join(["rm", "-rf", "--", str(directory)]))
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        return False, f"Pi test directory cleanup failed: {exc}"
    return True, None


def _supervisor_kill(log: Path) -> str | None:
    """The reason the feature supervisor killed the feature, from the copied Pi log."""

    try:
        text = log.read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None
    for line in text.splitlines():
        if line.startswith(KILL_LOG_PREFIX):
            return line.removeprefix(KILL_LOG_PREFIX).strip()
    return None


def _pi_publisher_probe(
    expected: dict[str, str | None], *, pid: int | None = None, baseline: dict | None = None,
    timeout: int = 2, observe_seconds: int = 0, supervisor_ready_file: str | None = None,
) -> dict:
    script = Path(__file__).with_name("bench_probe.py").read_text(encoding="utf-8")
    query = json.dumps({
        "expected": expected, "pid": pid, "baseline": baseline or {},
        "timeout": timeout, "observe_seconds": observe_seconds,
        "supervisor_ready_file": supervisor_ready_file,
    })
    command = f"{PI_ROS_SETUP} && exec " + shlex.join(["python3", "-c", script, query])
    return json.loads(_ssh(AAA_PI, "bash -lc " + shlex.quote(command), timeout=timeout + 15))


# Rates measured over a shorter window are too coarse to judge.
MINIMUM_RATE_WINDOW_SECONDS = 2


def _minimum_rates(value: object, expected: dict, observe_seconds: int) -> dict[str, float]:
    """Validate minimum_rates_hz: positive rates for topics the check already expects."""

    if value is None:
        return {}
    if not isinstance(value, dict) or any(
        not isinstance(topic, str) or isinstance(rate, bool) or not isinstance(rate, (int, float))
        or not math.isfinite(rate) or rate <= 0
        for topic, rate in value.items()
    ):
        raise ValueError("minimum_rates_hz must map ROS topics to positive rates in Hz")
    if unknown := sorted(set(value) - set(expected)):
        raise ValueError(f"Add {', '.join(unknown)} to expected_topics or expected_publishers to check its rate")
    if value and observe_seconds < MINIMUM_RATE_WINDOW_SECONDS:
        raise ValueError(f"Checking minimum_rates_hz needs observe_seconds of at least {MINIMUM_RATE_WINDOW_SECONDS}")
    return {topic: float(rate) for topic, rate in value.items()}


def _slow_topics(minimum_rates: dict[str, float], traffic: dict, window_seconds: object) -> list[str]:
    """One problem per topic that published slower than agreed during the observation window."""

    problems = []
    for topic, minimum in sorted(minimum_rates.items()):
        observed = traffic.get(topic) or {}
        if observed.get("error"):
            problems.append(f"{topic} rate could not be measured: {observed['error']}")
        elif (observed.get("rate_hz") or 0.0) < minimum:
            window = f" over {window_seconds:.1f} s" if isinstance(window_seconds, (int, float)) else ""
            problems.append(
                f"{topic} published {observed.get('messages', 0)} messages ({observed.get('rate_hz', 0.0):.1f} Hz)"
                f"{window}; expected at least {minimum:g} Hz"
            )
    return problems


def check_onboard(settings: Settings, job_dir: Path, request: dict) -> dict:
    """Exercise the deployed launch on a grounded, disarmed vehicle."""

    ground_setup = ground_setup_evidence(request)
    deployed = _deploy_result(settings, request)
    package = deployed["package_name"]
    launch_file = deployed["simulation_evidence"]["launch_file"]
    arguments = deployed["pi_launch_arguments"]
    expected_topics = request.get("expected_topics") or []
    if not isinstance(expected_topics, list) or any(
        not isinstance(topic, str) or not topic.startswith("/") or " " in topic
        for topic in expected_topics
    ):
        raise ValueError("expected_topics must contain absolute ROS topic names")
    expected_publishers = request.get("expected_publishers") or {}
    if not isinstance(expected_publishers, dict) or any(
        not isinstance(value, str) or not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z_0-9]*)+", value)
        for pair in expected_publishers.items() for value in pair
    ):
        raise ValueError("expected_publishers must map absolute ROS topics to fully qualified node names")
    expected = dict.fromkeys(expected_topics) | expected_publishers
    duration = request.get("duration_seconds", 10)
    if type(duration) is not int or not 5 <= duration <= 60:
        raise ValueError("duration_seconds must be an integer from 5 to 60")
    observe_seconds = request.get("observe_seconds", 1)
    if type(observe_seconds) is not int or not 0 <= observe_seconds < duration:
        raise ValueError("observe_seconds must be a nonnegative integer below duration_seconds")
    minimum_rates = _minimum_rates(request.get("minimum_rates_hz"), expected, observe_seconds)
    pi_sha = _require_pi_source(deployed["repository_path"], deployed["source_sha"])
    _set_job_phase(job_dir, "checking_existing_publishers")
    baseline = _pi_publisher_probe(expected) if expected else {}
    _pi_disarmed(settings, AAA_PI)
    _set_job_phase(job_dir, "starting_pi_launch")
    # No Atlas runs here, so nothing else would stop a feature that arms PX4.
    pid, remote_log = _start_pi_launch(job_dir.name, package, launch_file, arguments, arm_watch=ARM_WATCH_ALWAYS)
    error: str | None = None
    publishers: dict = {}
    traffic: dict = {}
    pi_cpu: dict | None = None
    disarmed = False
    stopped = False
    supervisor_ready = False
    local_log = job_dir / "pi_check.log"
    log_copied = False
    try:
        _set_job_phase(job_dir, "checking_ros_topics")
        readiness = _pi_publisher_probe(
            expected, pid=pid, baseline=baseline, timeout=duration, observe_seconds=observe_seconds,
            supervisor_ready_file=str(PurePosixPath(remote_log).with_name(BENCH_READY_FILE)),
        )
        publishers = readiness["publishers"]
        traffic = readiness.get("traffic") or {}
        pi_cpu = readiness.get("cpu")
        supervisor_ready = readiness.get("supervisor_ready") is True
        problems = []
        # Missing publishers come first: a feature that failed to start is the likelier cause.
        if readiness.get("missing"):
            problems.append(f"Expected new Pi publishers were absent: {readiness['missing']}")
        if not supervisor_ready:
            problems.append("The feature supervisor did not confirm a disarmed PX4 status during the bench check")
        if not problems and not readiness["ready"]:
            problems.append(f"Pi launch readiness did not persist for {observe_seconds} seconds")
        if not problems:
            problems.extend(_slow_topics(minimum_rates, traffic, readiness.get("window_seconds")))
        if problems:
            raise RuntimeError("; ".join(problems))
    except Exception as exc:  # noqa: BLE001 - any failure must still reach cleanup and the job report
        error = f"{type(exc).__name__}: {exc}"
    _set_job_phase(job_dir, "verifying_shutdown")
    # Stop the feature first, whatever else failed: on the ground nothing needs
    # it, and a running feature can command PX4 with no Atlas to take over.
    try:
        _stop_pi_launch(pid)
        stopped = True
    except Exception as exc:  # noqa: BLE001 - any failure must still reach cleanup and the job report
        error = (error + "; " if error else "") + f"Pi launch stop failed: {exc}"
    try:
        _pi_disarmed(settings, AAA_PI)
        disarmed = True
    except Exception as exc:  # noqa: BLE001 - any failure must still reach cleanup and the job report
        error = (error + "; " if error else "") + f"PX4 disarm is not confirmed after shutdown: {exc}"
    try:
        _copy_pi_log(remote_log, local_log)
    except Exception as exc:  # noqa: BLE001 - any failure must still reach cleanup and the job report
        error = (error + "; " if error else "") + f"Pi log copy failed: {exc}"
    else:
        log_copied = local_log.is_file()
    supervisor_kill = _supervisor_kill(local_log) if log_copied else None
    if supervisor_kill is not None:
        # The probe fails too once the supervisor exits; lead with the cause.
        error = f"The feature supervisor killed the feature: {supervisor_kill}" + (f"; {error}" if error else "")
    pi_run_removed, pi_run_cleanup_error = _cleanup_pi_run(
        remote_log, stopped=stopped, disarmed=disarmed, log_copied=log_copied,
    )
    outcome = {
        "deploy_job_id": request["deploy_job_id"],
        "ground_setup": ground_setup,
        "package_name": package,
        "pi_launch_file": launch_file,
        "pi_launch_arguments": arguments,
        "source_sha": pi_sha,
        "pi_launch_pid": pid,
        "pi_launch_log": remote_log,
        "pi_launch_log_copy": str(local_log) if log_copied else None,
        "pi_run_removed": pi_run_removed,
        "pi_run_cleanup_error": pi_run_cleanup_error,
        "observed_topics": sorted(topic for topic, names in publishers.items() if names),
        "expected_topics": expected_topics,
        "observed_publishers": publishers,
        "expected_publishers": expected_publishers,
        "minimum_rates_hz": minimum_rates,
        "message_traffic": traffic,
        "pi_cpu": pi_cpu,
        "disarmed_confirmed": disarmed,
        "pi_launch_stopped": stopped,
        "armed_during_check": supervisor_kill == ARMED_REASON,
        "supervisor_kill": supervisor_kill,
        "supervisor_ready": supervisor_ready,
        "error": error,
    }
    _write_json(job_dir / "outcome.json", outcome)
    if error or not disarmed or not stopped:
        detail = f"Pi check failed; inspect {job_dir / 'outcome.json'}"
        if not disarmed or not stopped:
            detail += (
                ". Keep clear of the aircraft and maintain the approved ground setup until the operator verifies "
                "launch shutdown and PX4 disarm."
            )
        raise RuntimeError(detail)
    return outcome


def _emergency_land(settings: Settings, job_dir: Path, run_id: str, scenario_id: str, artifact: Path,
                    atlas_setup: Path, pose_topic: str) -> dict:
    command = _docker_ros(settings, [
        "ros2", "run", "atlas_bringup", "atlas-scenario-runner",
        "--emergency-land", "--scenario-id", scenario_id,
        "--run-id", run_id, "--artifact-dir", _container_path(settings, artifact),
        "--vicon-pose-topic", pose_topic,
    ], atlas_setup)
    log = job_dir / "emergency.log"
    _run_logged(command, log, timeout=120)
    result_path = artifact / "emergency_result.json"
    return json.loads(result_path.read_text(encoding="utf-8")) if result_path.is_file() else {}


def _planned_flight_path(scenario: dict, fence: dict) -> dict:
    """Preview declared legs in launch-relative east, north, and up."""

    heading = takeoff_heading_rad(fence)
    point = (0.0, 0.0, 0.0)
    segments = []
    segment = []
    incomplete = False
    for step in scenario["steps"]:
        action = step.get("maneuver", {})
        kind = action.get("kind")
        if kind in {"hover", "set_mode", "turn"}:
            continue
        if kind == "goto":
            north, east = waypoint_north_east(action, heading)
            target = (round(east, 3), round(north, 3), action["altitude_up_m"])
        elif kind in {"takeoff", "land"} and point is not None:
            target = (*point[:2], action["altitude_up_m"] if kind == "takeoff" else 0.0)
        else:
            # Feature-owned and relative moves depend on measured state. Do not connect across them.
            incomplete = True
            point = None
            segment = []
            continue
        if not segment:
            segment = [point] if point is not None else []
            segments.append(segment)
        if not segment or target != segment[-1]:
            segment.append(target)
        point = target
    status = "unavailable" if not segments else "partial" if incomplete else "complete"
    return {"segments": segments, "status": status}


def _expected_replay_path(
    settings: Settings, job_dir: Path, simulation: SimulationEvidence, package: str,
    launch_arguments: list[str], atlas_setup: Path, fence_config: Path,
) -> dict | None:
    if package not in {"athena_figure_eight", "offboard_helix_demo"}:
        return None
    if _launch_arguments(launch_arguments) != simulation.launch_arguments:
        return None
    command = _docker_ros(settings, [
        "python3", "-m", "atlas_bringup.replay_path",
        _container_path(settings, Path(simulation.path)), _container_path(settings, fence_config),
    ], atlas_setup)
    try:
        segments = json.loads(_run(command, timeout=15))
    except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
        # Preview evidence is optional. A missing or unreadable bag leaves the usual layout review available.
        (job_dir / "expected_path.log").write_text(f"{type(exc).__name__}: {exc}\n", encoding="utf-8")
        return None
    return {"segments": segments, "status": "expected"} if segments else None


def _layout_prompt_content(
    replay: dict, message: str, takeoff_pose: list[float] | None = None, *, planned_path: dict | None = None,
) -> tuple[str, dict | None]:
    objects = (replay.get("world_layout") or {}).get("objects")
    rows = []
    layout = {"message": message, "rows": rows, "omitted": 0}
    if takeoff_pose is not None:
        layout.update(frame_id="map", takeoff_pose=takeoff_pose)
    if objects is None:
        message += " Object summary unavailable for this replay. Use the agreed layout to check positions and sizes."
    elif not objects:
        message += " The replay summary lists no obstacle or fixture geometry."
    if not objects and takeoff_pose is None:
        return message, None
    layout["message"] = message
    summary = (
        " Replay objects (F = forward and R = right from takeoff, Z = world height; positive yaw turns left)."
        if objects else ""
    )
    for index, item in enumerate(objects or []):
        name = " ".join(item["name"].split())
        forward, right, height = item["position_m"]
        roll, pitch, yaw = item["rotation_deg"]
        size = item["size_m"]
        position = f"F {forward:+z.2f}, R {right:+z.2f}, Z {height:+z.2f} m"
        if size is None:
            position = f"model origin {position}"
        angle = f"{yaw:+z.0f}°"
        tilt = f", roll {roll:+z.0f}°, pitch {pitch:+z.0f}°" if round(roll) or round(pitch) else ""
        dimensions = "Unavailable" if size is None else f"{' × '.join(f'{value:.2f}' for value in size)} m"
        row = {
            "name": name, "position": position, "size": dimensions, "yaw": angle + tilt,
            "position_m": item["position_m"], "size_m": size, "rotation_deg": item["rotation_deg"],
        }
        size_note = "unavailable. Check the agreed dimensions" if size is None else f"{dimensions} (model X/Y/Z)"
        line = f" • {name}: {position}; yaw {angle}{tilt}; size {size_note}."
        # Keep both formats within Atlas's 4096-byte prompt limit, including request metadata and the omission notice.
        contents = {"message": message + summary + line, "layout": {**layout, "rows": [*rows, row]}}
        if len(json.dumps(contents, ensure_ascii=False).encode()) > 3800:
            layout["omitted"] = len(objects) - index
            summary += f" • {layout['omitted']} more. Check the remaining objects against the agreed layout."
            break
        rows.append(row)
        summary += line
    message += summary
    if takeoff_pose is not None and planned_path is not None:
        contents = {"message": message, "layout": {**layout, "planned_path": planned_path}}
        # Keep the obstacle evidence if the whole route cannot fit in the same request.
        layout["planned_path"] = (
            planned_path if len(json.dumps(contents, ensure_ascii=False).encode()) <= 3800 else {"status": "too_large"}
        )
    return message, layout


def flight(
    settings: Settings, job_dir: Path, request: dict, *,
    status_dir: Path | None = None, evaluation: EvaluationLog | None = None,
) -> dict:
    prepared = _job_result(settings, request, "prepare")
    deploy_job_id = prepared["deploy_job_id"]
    deployed = _deploy_result(settings, {"deploy_job_id": deploy_job_id})
    checked = _job_result(settings, request, "check")
    if checked["deploy_job_id"] != deploy_job_id:
        raise ValueError("The Pi check belongs to another deployment than the AAA preparation")
    if prepared.get("source_sha") != deployed["source_sha"]:
        raise ValueError("AAA preparation belongs to a different feature revision")
    if prepared.get("atlas_flight_code_digest") != atlas_flight_code_digest():
        raise ValueError("AAA preparation belongs to a different Atlas version. Prepare AAA again.")
    profile = prepared.get("fence_profile")
    run_id = str(prepared["run_id"])
    scenario_id = prepared["scenario_id"]
    manifest = Path(prepared["manifest"])
    fence_config = manifest.with_name(FENCE_CONFIG_NAME)
    atlas_setup = Path(prepared["atlas_setup"])
    _container_path(settings, manifest)
    _container_path(settings, atlas_setup)
    # The staged digest covers the scenario, fence, and maneuver evidence written during preparation.
    if (
        not manifest.is_file() or not fence_config.is_file() or not atlas_setup.is_file()
        or _bringup_digest(manifest.parent.parent) != prepared["bringup_digest"]
        or _bringup_digest(atlas_setup.parent) != prepared["install_digest"]
    ):
        raise ValueError("Staged AAA bringup or scenario changed; prepare AAA again")
    fence = json.loads(fence_config.read_text(encoding="utf-8"))
    if profile not in FENCE_PROFILES or fence != _fence_configuration(settings, profile):
        raise ValueError("Platform fence differs from the prepared fence; prepare AAA again")
    vicon = _verify_vicon_selection(settings, prepared.get("vicon"))
    simulation, replay = _deployment_simulation(settings, deployed)
    package = checked["package_name"]
    scenario = read_scenario(manifest, scenario_id, package)
    launch_file = checked["pi_launch_file"]
    launch_arguments = checked["pi_launch_arguments"]
    pi_sha = _require_pi_source(
        deployed["repository_path"], deployed["source_sha"], platform_sha=deployed.get("platform_sha"),
    )
    _pi_disarmed(settings, AAA_PI)
    status_dir = status_dir or job_dir
    _set_job_phase(status_dir, "confirming_layout")
    world_sdf = replay["inputs"].get("world_sdf")
    replay_name = Path(simulation.path).parent.name
    world = f"{Path(world_sdf).name} from replay {replay_name}" if world_sdf else f"the world from replay {replay_name}"
    planned_path = _expected_replay_path(
        settings, job_dir, simulation, package, launch_arguments, atlas_setup, fence_config,
    ) or _planned_flight_path(scenario, fence)
    message, layout = _layout_prompt_content(replay, (
        f"Verify the physical AAA layout for {scenario_id} ({profile} fence) against {world}. "
        "Check obstacle and fixture positions, sizes, and orientations. "
        "If the layouts differ or you cannot verify a match, cancel the run."
    ), fence["takeoff_pose"], planned_path=planned_path)
    prompt_id = _await_dashboard_confirmation(
        run_id, wait_name="layout_confirmation", confirm="Layout matches", evaluation=evaluation,
        message=message, layout=layout,
    )
    if prompt_id is None:
        raise _OperatorCancelled("The operator cancelled the AAA layout confirmation")
    # An operator may take time to inspect the arena. Check disarm again before launching on the Pi.
    _pi_disarmed(settings, AAA_PI)
    _set_job_phase(status_dir, "starting_flight", started_at=time.time())
    pid: int | None = None
    remote_log: str | None = None
    artifact = job_dir / "flight"
    artifact.mkdir()
    result: dict = {}
    runner_error: str | None = None
    try:
        pid, remote_log = _start_pi_launch(
            run_id, package, launch_file, launch_arguments, arm_watch=ARM_WATCH_WITHOUT_ATLAS,
        )
        _pi_disarmed(settings, AAA_PI)
        _ssh(AAA_PI, f"kill -0 -- -{pid}")
        command = _docker_ros(settings, [
            "ros2", "run", "atlas_bringup", "atlas-scenario-runner",
            "--manifest", _container_path(settings, manifest),
            "--scenario-id", scenario_id,
            "--run-id", run_id,
            "--attempt", "1",
            "--artifact-dir", _container_path(settings, artifact),
            "--vicon-pose-topic", vicon["pose_topic"],
            "--confirm-flight",
        ], atlas_setup)
        log = job_dir / "runner.log"
        # Atlas deliberately keeps supervising when landing is uncertain. Do not
        # terminate that process on a host timeout while the vehicle may be armed.
        code = _run_logged(command, log, timeout=None)
        result_path = artifact / "result.json"
        if not result_path.is_file():
            raise RuntimeError(f"Runner returned {code} without a result; inspect {log}")
        result = json.loads(result_path.read_text(encoding="utf-8"))
        if code and result.get("status") == "passed":
            raise RuntimeError(f"Runner exited {code} despite reporting passed; inspect {log}")
    except Exception as exc:  # noqa: BLE001 - any failure must still reach cleanup and the job report
        runner_error = f"{type(exc).__name__}: {exc}"
        try:
            result = _emergency_land(settings, job_dir, run_id, scenario_id, artifact, atlas_setup, vicon["pose_topic"])
        except Exception as emergency_exc:  # noqa: BLE001 - any failure must still reach cleanup and the job report
            runner_error += f"; emergency landing unavailable: {type(emergency_exc).__name__}: {emergency_exc}"
            result = {"status": "emergency_unconfirmed", "landing_confirmed": False}
    disarmed = False
    try:
        _pi_disarmed(settings, AAA_PI)
        disarmed = True
    except Exception:  # noqa: BLE001, S110 - disarm then stays unconfirmed
        pass
    launch_stopped = False
    local_pi_log: str | None = None
    pi_log_copy_error: str | None = None
    touchdown_confirmed = result.get("landing_confirmed") is True
    if pid is not None and disarmed and (touchdown_confirmed or result.get("flight_started") is False):
        try:
            _stop_pi_launch(pid)
            launch_stopped = True
        except Exception as exc:  # noqa: BLE001 - any failure must still reach cleanup and the job report
            runner_error = (runner_error + "; " if runner_error else "") + f"Pi test launch cleanup failed: {exc}"
        if launch_stopped and remote_log is not None:
            try:
                _pi_disarmed(settings, AAA_PI)
            except Exception as exc:  # noqa: BLE001 - keep the run folder if disarm cannot be verified after shutdown
                disarmed = False
                runner_error = (runner_error + "; " if runner_error else "") + f"PX4 disarm is not confirmed after shutdown: {exc}"
            local_path = job_dir / "pi_launch.log"
            try:
                _copy_pi_log(remote_log, local_path)
                if local_path.is_file():
                    local_pi_log = str(local_path)
            except Exception as exc:  # noqa: BLE001 - any failure must still reach cleanup and the job report
                pi_log_copy_error = str(exc)
    supervisor_kill = _supervisor_kill(Path(local_pi_log)) if local_pi_log else None
    if supervisor_kill == ARMED_REASON:
        # Only a feature's own arm, before Atlas attached or after it released, gets here.
        runner_error = (runner_error + "; " if runner_error else "") + (
            "The feature supervisor killed the feature: " + supervisor_kill
        )
    pi_run_removed, pi_run_cleanup_error = _cleanup_pi_run(
        remote_log, stopped=launch_stopped, disarmed=disarmed, log_copied=local_pi_log is not None,
    )
    outcome = {
        "run_id": run_id,
        "deploy_job_id": deploy_job_id,
        "check_job_id": request["check_job_id"],
        "prepare_job_id": request["prepare_job_id"],
        "scenario_id": scenario_id,
        "fence_profile": profile,
        "layout_confirmation": {
            "prompt_id": prompt_id, "world_sdf": world_sdf, "world_sha256": replay["inputs"]["world_sha256"],
        },
        "vicon": vicon,
        "runner_result": result,
        "runner_error": runner_error,
        "pi_launch_pid": pid,
        "pi_launch_log": remote_log,
        "pi_launch_log_copy": local_pi_log,
        "pi_log_copy_error": pi_log_copy_error,
        "pi_run_removed": pi_run_removed,
        "pi_run_cleanup_error": pi_run_cleanup_error,
        "pi_launch_stopped": launch_stopped,
        "supervisor_kill": supervisor_kill,
        "disarmed_confirmed": disarmed,
        "landing_confirmed": touchdown_confirmed,
        "artifact_dir": str(artifact),
        "dashboard_url": DASHBOARD_URL,
        "deployed_source_sha": deployed["source_sha"],
        "repository_path": deployed["repository_path"],
        "package_name": deployed["package_name"],
        "observed_pi_sha": pi_sha,
        "simulation_result": deployed["simulation_result"],
    }
    _write_json(job_dir / "outcome.json", outcome)
    clean_ground_state = touchdown_confirmed and disarmed and launch_stopped and runner_error is None
    if clean_ground_state and result.get("status") == "battery_change_required" and result.get("flight_started") is False:
        return outcome
    if not (clean_ground_state and result.get("status") == "passed" and result.get("flight_started") is True):
        arm_failures = result.get("arm_failures", [])
        reason = runner_error or result.get("error") or (arm_failures[-1]["message"] if arm_failures else "")
        details = ["AAA scenario did not pass."]
        if touchdown_confirmed and disarmed:
            details.append("Touchdown and disarm were confirmed.")
        if reason:
            details.append(reason)
        details.append(f"See {job_dir / 'outcome.json'}")
        raise RuntimeError(" ".join(details))
    return outcome


class _OperatorCancelled(RuntimeError):
    pass


def _await_dashboard_confirmation(
    run_id: str, *, wait_name: str, message: str, confirm: str,
    evaluation: EvaluationLog | None = None, kind: str = "aaa", layout: dict | None = None,
) -> str | None:
    """Return this prompt's ID on confirmation, or None on operator cancellation."""

    endpoint = DASHBOARD_URL + "/api/atlas/operator-prompt"
    label = wait_name.replace("_", " ")
    prompt = {
        "action": "request", "kind": kind, "run_id": run_id, "id": uuid.uuid4().hex,
        "message": message, "choices": [confirm, "Cancel run"],
    }
    if layout is not None:
        prompt["layout"] = layout
    with urlopen(Request(endpoint, data=json.dumps(prompt, ensure_ascii=False).encode(),
                         headers={"Content-Type": "application/json"}, method="POST"), timeout=5) as response:
        if json.load(response).get("accepted") is not True:
            raise RuntimeError(f"Atlas dashboard did not accept the {label} prompt")
    with measured(evaluation, wait_name, kind="wait", phase="aaa", interval_id=prompt["id"]) as wait:
        deadline = time.monotonic() + 900
        while time.monotonic() < deadline:
            status = _get_json(endpoint)
            if status.get("run_id") != run_id or status.get("id") != prompt["id"]:
                raise RuntimeError(f"The Atlas {label} prompt was superseded")
            if status.get("answer") == confirm:
                return prompt["id"]
            if status.get("answer") == "Cancel run":
                wait["outcome"] = "cancelled"
                return None
            time.sleep(1)
        raise TimeoutError(f"The operator did not confirm the Atlas {label}")


def _await_battery_change(run_id: str, percent: float, evaluation: EvaluationLog | None = None) -> None:
    prompt_id = _await_dashboard_confirmation(
        run_id, wait_name="battery_change", confirm="Battery changed", kind="battery_change", evaluation=evaluation,
        message=f"PX4 reports {percent:.1f}% battery. Change it while landed and disarmed, repower the drone, then confirm.",
    )
    if prompt_id is None:
        raise _OperatorCancelled("The operator cancelled the battery change and flight")


def _wait_for_pi_disarm(settings: Settings) -> None:
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline:
        for address in (AAA_PI, HOTSPOT_PI):
            try:
                _pi_disarmed(settings, address)
                return
            except (OSError, RuntimeError, subprocess.TimeoutExpired):
                continue
        time.sleep(2)
    raise TimeoutError("PX4 disarm could not be verified after the battery change")


def _flight_with_battery_recovery(
    settings: Settings, job_dir: Path, request: dict, evaluation: EvaluationLog | None = None,
) -> dict:
    attempt_dir = job_dir
    battery_changes = []
    while True:
        try:
            outcome = flight(settings, attempt_dir, request, status_dir=job_dir, evaluation=evaluation)
        except Exception:
            if battery_changes and (attempt_dir / "outcome.json").is_file():
                outcome = json.loads((attempt_dir / "outcome.json").read_text(encoding="utf-8"))
                _write_json(job_dir / "outcome.json", {**outcome, "battery_changes": battery_changes})
            raise
        result = outcome["runner_result"]
        if result.get("status") != "battery_change_required":
            if battery_changes:
                outcome["battery_changes"] = battery_changes
                _write_json(job_dir / "outcome.json", outcome)
            return outcome
        percent = result.get("battery_percent")
        if type(percent) not in (int, float) or not 0 <= percent < PX4_ARM_BATTERY_MIN_PERCENT:
            raise ValueError("Atlas returned an invalid low-battery reading")
        battery_changes.append({"battery_percent": percent, "artifact_dir": outcome["artifact_dir"]})
        _write_json(job_dir / "outcome.json", {**outcome, "battery_changes": battery_changes})
        _set_job_phase(job_dir, "battery_change", battery_percent=percent)
        if evaluation:
            _await_battery_change(outcome["run_id"], percent, evaluation=evaluation)
        else:
            _await_battery_change(outcome["run_id"], percent)
        _set_job_phase(job_dir, "battery_recovery", battery_percent=None, started_at=time.time())
        _wait_for_pi_disarm(settings)
        prepared = _job_result(settings, request, "prepare")
        fence = json.loads(Path(prepared["manifest"]).with_name(FENCE_CONFIG_NAME).read_text(encoding="utf-8"))
        vicon = _verify_vicon_selection(settings, prepared.get("vicon"))
        attempt_dir = job_dir / f"resume-{len(battery_changes)}"
        attempt_dir.mkdir()
        _prepare_platform(settings, attempt_dir, outcome["run_id"], fence, Path(prepared["atlas_setup"]), expected_vicon=vicon)
        _set_job_phase(job_dir, "starting_flight", started_at=time.time())


def _job_dir(settings: Settings, job_id: str) -> Path:
    """The folder of an AAA job: readable names end with the ID's first characters."""

    if not re.fullmatch(r"[0-9a-f]{32}", job_id):
        raise ValueError("job_id must be a 32-character hex ID")
    # Jobs started before readable folder names use the bare ID.
    if (settings.jobs / job_id).is_dir():
        return settings.jobs / job_id
    for folder in settings.jobs.glob(f"*_{job_id[:SHORT_ID]}"):
        with suppress(OSError, ValueError):
            if json.loads((folder / "request.json").read_text(encoding="utf-8")).get("job_id") == job_id:
                return folder
    raise ValueError(f"Unknown AAA job: {job_id}")


def _job_label(settings: Settings, payload: dict) -> str | None:
    """What the job is about, for its folder name: the scenario or package, or that of the job it follows."""

    for key in ("scenario_id", "package_name"):
        if isinstance(payload.get(key), str):
            return payload[key]
    for key in ("prepare_job_id", "deploy_job_id"):
        with suppress(AttributeError, KeyError, OSError, TypeError, ValueError):
            request = json.loads((_job_dir(settings, payload.get(key)) / "request.json").read_text(encoding="utf-8"))
            return request.get("label") or _job_label(settings, request["payload"])
    return None


def _job_evaluation(settings: Settings, payload: dict) -> tuple[EvaluationLog, bool]:
    """Follow the deployment request or the replay result to its evaluation."""
    evaluation_id = None
    try:
        if simulation := payload.get("simulation_result_path"):
            result = json.loads(_simulation_result_path(settings, simulation).read_text(encoding="utf-8"))
            evaluation_id = result.get("evaluation_id")
    except (OSError, ValueError, TypeError, AttributeError):
        pass
    evaluation = EvaluationLog.existing(settings.workspace, evaluation_id)
    if evaluation is not None and not evaluation.finished():
        return evaluation, False
    for key in ("deploy_job_id", "prepare_job_id", "check_job_id"):
        if predecessor := payload.get(key):
            with suppress(OSError, ValueError, TypeError, AttributeError):
                request = json.loads((_job_dir(settings, predecessor) / "request.json").read_text(encoding="utf-8"))
                evaluation = EvaluationLog.existing(settings.workspace, request.get("evaluation_id"))
                if evaluation and not evaluation.finished():
                    return evaluation, request.get("standalone_evaluation") is True
    evaluation = EvaluationLog.start(settings.workspace, "athena_aaa")
    for phase in ("planning", "ros_coding"):
        evaluation.mark("phase_skipped", phase=phase, outcome="skipped")
    return evaluation, True


def start_job(kind: str, payload: dict, project_dir: str) -> dict[str, str]:
    if kind not in JOB_KINDS:
        raise ValueError(f"Unknown AAA job kind: {kind}")
    settings = Settings.for_workspace(resolve_workspace(project_dir))
    with workspace_lock(settings.workspace):
        settings.jobs.mkdir(parents=True, exist_ok=True)
        job_id = uuid.uuid4().hex
        label = _job_label(settings, payload)
        started = datetime.now().astimezone()
        job_dir = settings.jobs / folder_name(kind, label, job_id, started)
        job_dir.mkdir()
        evaluation, standalone = _job_evaluation(settings, payload)
        request = {"job_id": job_id, "kind": kind, "label": label, "started_at": started.timestamp(),
                   "payload": payload, "workspace": str(settings.workspace),
                   "platform": str(settings.platform), "atlas": str(settings.atlas),
                   "evaluation_id": evaluation.id, "standalone_evaluation": standalone}
        request_path = job_dir / "request.json"
        _write_json(request_path, request)
        _write_json(job_dir / "status.json", {"job_id": job_id, "kind": kind, "state": "queued"})
        update_index(settings.workspace)
    evaluation.mark("operation_started", interval_id=job_id, phase="aaa", job=kind)
    if standalone:
        evaluation.mark("phase_started", interval_id="aaa", phase="aaa")
    try:
        with (job_dir / "worker.log").open("ab") as log:
            subprocess.Popen(
                [sys.executable, "-m", "athena_ros2.aaa.workflow", "--run-job", str(request_path)],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=_worker_environment(),
            )
    except OSError:
        evaluation.mark("operation_finished", interval_id=job_id, phase="aaa", job=kind, outcome="failed")
        if standalone and kind == "flight":
            evaluation.mark("phase_finished", interval_id="aaa", phase="aaa", outcome="failed")
            evaluation.finish("failed")
        raise
    return {
        "job_id": job_id, "status_path": str(job_dir / "status.json"),
        "evaluation_id": evaluation.id, "evaluation_log": evaluation.relative_path,
    }


def _set_job_phase(job_dir: Path, phase: str, **details: object) -> None:
    status_path = job_dir / "status.json"
    # Progress reporting must never interrupt a network rollback or disarm check.
    with suppress(OSError, ValueError):
        status = json.loads(status_path.read_text(encoding="utf-8"))
        _write_json(status_path, {**status, "phase": phase, **details})


def _dashboard_status(status: dict, timeout: float) -> None:
    if status.get("kind") not in {"prepare", "flight"}:
        return
    snapshot = {}
    with suppress(OSError, ValueError):
        snapshot = _get_json(DASHBOARD_URL + "/api/atlas/snapshot", timeout)
        status["dashboard"] = snapshot
    run_id = status.get("run_id")
    started = status.get("started_at")
    if status["state"] != "running" or not run_id or not isinstance(started, (int, float)):
        return
    prompt = {}
    with suppress(OSError, ValueError):
        prompt = _get_json(DASHBOARD_URL + "/api/atlas/operator-prompt", timeout)
    if (
        prompt.get("run_id") == run_id and prompt.get("answer") is None
        and isinstance(prompt.get("created_at"), (int, float)) and prompt["created_at"] >= started
    ):
        status["operator_action"] = {
            "kind": prompt.get("kind"), "id": prompt.get("id"), "message": prompt.get("message"),
            "choices": prompt.get("choices"), "dashboard_url": DASHBOARD_URL,
        }
        return
    if status.get("phase") != "starting_flight":
        return
    scenario = snapshot.get("scenario")
    if not isinstance(scenario, dict) or scenario.get("run_id") != run_id:
        return
    try:
        timestamp = datetime.fromisoformat(scenario.get("timestamp", "")).timestamp()
    except (TypeError, ValueError):
        return
    if timestamp < started:
        return
    phase = scenario.get("state")
    if not isinstance(phase, str):
        return
    status["phase"] = phase
    status["active_step_id"] = scenario.get("active_step_id")
    readiness = snapshot.get("readiness")
    if (
        phase == "awaiting_confirmation" and scenario.get("confirmation_status") == "pending"
        and isinstance(readiness, dict)
        and readiness.get("run_id") == run_id and readiness.get("scenario_id") == scenario.get("scenario_id")
        and readiness.get("ready") is True
    ):
        status["operator_action"] = {
            "kind": "confirm_flight", "id": scenario.get("confirmation_id"), "dashboard_url": DASHBOARD_URL,
            "message": "Review and confirm the scenario in Atlas.",
        }
    elif phase == "arming" and time.time() - timestamp < RUNNER_ARM_AUTH_TIMEOUT_SECONDS:
        status["operator_action"] = {
            "kind": "pull_sh", "dashboard_url": DASHBOARD_URL,
            "message": "Pull SH when prompted by Atlas to authorize arming.",
        }


def read_job(
    job_id: str, settings: Settings, *, wait_seconds: int = 0, after_revision: str | None = None,
) -> dict[str, object]:
    status_path = _job_dir(settings, job_id) / "status.json"
    if not status_path.is_file():
        raise ValueError(f"Unknown AAA job: {job_id}")

    deadline = time.monotonic() + wait_seconds
    baseline = after_revision
    timed_out = False
    while True:
        status = observed_job_status(status_path, json.loads(status_path.read_text(encoding="utf-8")))
        status.setdefault("phase", status["state"])
        if status["phase"] != "worker_interrupted":
            _dashboard_status(status, 0.5 if wait_seconds else 2)
        # Keep the revision stable while telemetry and log lines are changing.
        progress = {key: status.get(key) for key in (
            "job_id", "state", "phase", "active_step_id", "operator_action",
        )}
        revision = hashlib.sha256(json.dumps(progress, sort_keys=True).encode()).hexdigest()
        if (
            not wait_seconds or status["state"] in {"succeeded", "failed"}
            or (baseline is not None and revision != baseline)
            or (baseline is None and "operator_action" in status)
        ):
            break
        baseline = revision
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            timed_out = True
            break
        time.sleep(min(1, remaining))
    status["revision"] = revision
    status["wait_timed_out"] = timed_out
    logs = sorted(status_path.parent.glob("*.log"), key=lambda path: path.stat().st_mtime)
    status["logs"] = [str(path) for path in logs]
    if logs:
        status["latest_log_tail"] = tail(logs[-1], 2000)
    outcome = status_path.parent / "outcome.json"
    if outcome.is_file() and "outcome" not in status:
        status["outcome"] = json.loads(outcome.read_text(encoding="utf-8"))
    return status


def _aaa_runtime_directory() -> Path:
    return Path.home() / ".cache/athena-ros2/aaa"


def hardware_lease() -> Path:
    """The lock every running AAA job holds on the physical setup."""

    return _aaa_runtime_directory() / "hardware.lock"


def current_preparation() -> Path:
    """The record of the prepare job run_aaa_test accepts: its job ID and workspace."""

    return _aaa_runtime_directory() / "prepared.json"


def _link_job_result(
    evaluation: EvaluationLog, settings: Settings, job_dir: Path, kind: str, job_id: str, outcome: str,
    result: dict,
) -> None:
    simulation = None
    with suppress(OSError, ValueError, TypeError, AttributeError):
        if raw_path := result.get("simulation_result"):
            simulation = evaluation.ref(_simulation_result_path(settings, raw_path))
            evaluation.artifact("simulation", simulation, role="aaa_rehearsal", job_id=job_id)
    evaluation.artifact(
        "aaa", job_dir / "status.json", role="aaa_job_status", job=kind, job_id=job_id,
        outcome=outcome, simulation_result=simulation,
    )
    if kind != "flight":
        return
    for folder in (job_dir, *sorted(job_dir.glob("resume-*"))):
        flight_path = folder / "flight" / "result.json"
        with suppress(OSError, ValueError, TypeError, AttributeError):
            flight_result = json.loads(flight_path.read_text(encoding="utf-8"))
            evaluation.artifact(
                "aaa", flight_path, role="aaa_result", job_id=job_id,
                outcome=flight_result.get("status"), simulation_result=simulation,
                source_revision=result.get("deployed_source_sha"), scenario_id=flight_result.get("scenario_id"),
            )
            record_observed_waits(evaluation, flight_result.get("operator_waits") or [], evaluation.ref(flight_path))
    if (job_dir / "outcome.json").is_file():
        evaluation.artifact(
            "aaa", job_dir / "outcome.json", role="aaa_outcome", job_id=job_id, simulation_result=simulation,
        )


def run_job(request_path: Path) -> None:
    job_dir = request_path.parent
    request = json.loads(request_path.read_text(encoding="utf-8"))
    job_id = request.get("job_id", job_dir.name)
    kind = request["kind"]
    payload = request["payload"]
    status_path = job_dir / "status.json"
    workspace = Path(request["workspace"]).resolve()
    evaluation = EvaluationLog.existing(workspace, request.get("evaluation_id"))
    standalone = request.get("standalone_evaluation") is True
    result: dict = {}
    outcome = "inconclusive"
    settings = None
    if evaluation:
        evaluation.mark("operation_started", interval_id=job_id, phase="aaa", job=kind)
        if standalone:
            evaluation.mark("phase_started", interval_id="aaa", phase="aaa")
    with ExitStack() as stack:
        try:
            settings = Settings.for_workspace(
                workspace,
                platform=Path(request["platform"]) if "platform" in request else None,
                atlas=Path(request["atlas"]) if "atlas" in request else None,
            )
            if job_dir.resolve() != _job_dir(settings, job_id).resolve():
                raise ValueError("AAA job does not belong to the requested workspace")
            runtime = _aaa_runtime_directory()
            runtime.mkdir(mode=0o700, parents=True, exist_ok=True)
            # Finalization uses the same lease. Keep it through the terminal status write.
            lease = stack.enter_context(hardware_lease().open("a"))
            try:
                fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError(
                    "Another Athena job, or finalize_runs, holds the physical AAA setup lease. Retry when it ends."
                ) from exc
            # Status readers use this job's lock even when another job owns the hardware lease.
            worker = stack.enter_context((job_dir / JOB_WORKER_LOCK).open("a"))
            fcntl.flock(worker, fcntl.LOCK_EX)
            _write_json(status_path, {
                "job_id": job_id, "kind": kind, "state": "running", "started_at": time.time(),
                "run_id": job_id if kind == "prepare" else payload.get("prepare_job_id"),
                "phase": "starting_flight" if kind == "flight" else "starting",
            })
            update_index(settings.workspace)
            prepared = current_preparation()
            if kind == "deploy":
                prepared.unlink(missing_ok=True)
                result = deploy(settings, job_dir, payload)
            elif kind == "prepare":
                prepared.unlink(missing_ok=True)
                result = prepare(settings, job_dir, job_id, payload)
                _write_json(prepared, {"job_id": job_id, "workspace": str(settings.workspace)})
            elif kind == "check":
                result = check_onboard(settings, job_dir, payload)
            elif kind == "flight":
                expected = {"job_id": payload["prepare_job_id"], "workspace": str(settings.workspace)}
                if not prepared.is_file() or json.loads(prepared.read_text(encoding="utf-8")) != expected:
                    raise ValueError("Use the current AAA preparation job for this workspace.")
                with workspace_lock(settings.workspace):
                    if evaluation:
                        result = _flight_with_battery_recovery(settings, job_dir, payload, evaluation=evaluation)
                    else:
                        result = _flight_with_battery_recovery(settings, job_dir, payload)
            else:
                raise ValueError(f"Unknown AAA job kind: {kind}")
            _write_json(status_path, {"job_id": job_id, "kind": kind, "state": "succeeded", "result": result})
            outcome = "passed"
        except Exception as exc:
            if isinstance(exc, _OperatorCancelled):
                outcome = "cancelled"
            elif isinstance(exc, (TimeoutError, subprocess.TimeoutExpired)):
                outcome = "timeout"
            else:
                outcome = "failed"
            status = {
                "job_id": job_id, "kind": kind, "state": "failed",
                "error": f"{type(exc).__name__}: {exc}",
            }
            outcome_path = job_dir / "outcome.json"
            if outcome_path.is_file():
                status["outcome"] = result = json.loads(outcome_path.read_text(encoding="utf-8"))
                if result.get("runner_result", {}).get("status") == "cancelled":
                    outcome = "cancelled"
            _write_json(status_path, status)
            raise
        finally:
            update_index(workspace)
            if evaluation:
                evaluation.mark("operation_finished", interval_id=job_id, phase="aaa", job=kind, outcome=outcome)
                if settings:
                    _link_job_result(evaluation, settings, job_dir, kind, job_id, outcome, result)
                # Only the flight ends a standalone attempt. A failed deploy, prepare, or check can be
                # retried, and the retry rejoins this evaluation through its predecessor job.
                if standalone and kind == "flight":
                    evaluation.mark("phase_finished", interval_id="aaa", phase="aaa", outcome=outcome)
                    evaluation.finish(outcome)


def main() -> None:
    parser = argparse.ArgumentParser()
    operation = parser.add_mutually_exclusive_group(required=True)
    operation.add_argument("--run-job", type=Path)
    operation.add_argument(
        "--connect-dashboard-bridge", nargs=6,
        metavar=("JOB_DIR", "ATLAS_SETUP", "POSE_TOPIC", "WORKSPACE", "PLATFORM", "ATLAS"),
    )
    args = parser.parse_args()
    if args.run_job:
        run_job(args.run_job)
    else:
        job_dir, atlas_setup, pose_topic, workspace, platform, atlas = args.connect_dashboard_bridge
        settings = Settings.for_workspace(resolve_workspace(workspace), platform=Path(platform), atlas=Path(atlas))
        _connect_dashboard_bridge(settings, Path(job_dir), Path(atlas_setup), pose_topic)


if __name__ == "__main__":
    main()
