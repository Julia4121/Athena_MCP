"""Local MCP servers for Athena ROS 2 development and Gazebo simulation."""

import argparse
import inspect
import json
import os
import re
import shlex
import subprocess
import sys
import tarfile
import threading
import uuid
from datetime import UTC, datetime
from functools import partial, wraps
from pathlib import Path
from typing import Annotated, Literal

from anyio import to_thread
from mcp.server import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from mcp.types import ToolAnnotations
from pydantic import Field, validate_call
from pydantic_core import to_jsonable_python

from athena_ros2 import defaults
from athena_ros2.aaa.workflow import current_preparation, hardware_lease
from athena_ros2.atlas_stage import atlas_build_args
from athena_ros2.development_container import DevelopmentContainer
from athena_ros2.evaluation_log import PHASES, EvaluationLog, measured
from athena_ros2.paths import ATLAS_BRINGUP, SIM_BRINGUP
from athena_ros2.processes import stop_group, tail
from athena_ros2.runs import finalize, simulation_passed
from athena_ros2.simulation.jobs import read_job as read_simulation_job
from athena_ros2.simulation.jobs import start_job as start_simulation_job
from athena_ros2.simulation.runner import (
    ApplicationLaunch,
    SpawnPose,
    ros_runtime_environment,
    run_test,
)
from athena_ros2.simulation.world import ModelInclude, WorldObject, build_world_file
from athena_ros2.tool_icons import DEVELOPMENT_ICONS, PLANNING_ICONS, SIMULATION_ICONS
from athena_ros2.workspace import (
    CONTAINER_WORKSPACE,
    colcon_sources,
    resolve_workspace,
    workspace_lock,
)
from athena_ros2.workspace_settings import simulation_options

mcp = MCPServer("athena-ros2", title="Athena ROS 2", icons=DEVELOPMENT_ICONS)
simulation_mcp = MCPServer("athena-simulation", title="Athena Simulation", icons=SIMULATION_ICONS)
runtimes: dict[Path, DevelopmentContainer] = {}
runtime_lock = threading.Lock()
WORKER_TOOLS = {}


def local_runtime() -> bool:
    """Run tools in this process when the server already runs inside a ROS/Gazebo/PX4 image."""
    return os.environ.get("ATHENA_LOCAL_RUNTIME") == "1"


def development_tool(function, *, mcp_server=mcp, name=None, icons=DEVELOPMENT_ICONS, worker_only=()):
    signature = inspect.signature(function)
    signature = signature.replace(parameters=[
        parameter for parameter in signature.parameters.values() if parameter.name not in worker_only
    ])
    WORKER_TOOLS[function.__name__] = validate_call(function)

    @wraps(function)
    async def call_in_container(*args, **kwargs):
        # The MCP SDK replaces any other exception's text with a bare "Error
        # executing tool", which leaves the agent guessing at a bad argument
        # or missing input. Report Athena's own message instead.
        try:
            return await run_tool(*args, **kwargs)
        except ToolError:
            raise
        except Exception as exc:
            raise ToolError(f"{type(exc).__name__}: {exc}") from exc

    call_in_container.__signature__ = signature

    async def run_tool(*args, **kwargs):
        arguments = signature.bind(*args, **kwargs).arguments
        workspace = resolve_workspace(arguments.pop("project_dir", None))
        if function.__name__ != "run_simulation_test":
            return await to_thread.run_sync(invoke, workspace, arguments)
        arguments.update(simulation_options(workspace, arguments))
        background = arguments.pop("background")
        supplied = EvaluationLog.existing(workspace, arguments.get("evaluation_id"))
        evaluation = supplied or EvaluationLog.start(workspace, "athena_simulation")
        arguments["evaluation_id"] = evaluation.id
        if supplied is None:
            for phase in ("planning", "ros_coding", "aaa"):
                evaluation.mark("phase_skipped", interval_id=f"skipped:{phase}", phase=phase, outcome="skipped")

        def execute(run_id=None):
            operation: dict = {}
            try:
                with measured(evaluation, "simulation", operation="simulation_tool") as operation:
                    result = invoke(workspace, {**arguments, "run_id": run_id} if run_id else arguments)
                    operation["outcome"] = (
                        "timeout" if result.get("timed_out") else "passed" if simulation_passed(result) else "failed"
                    )
                    return result
            finally:
                if supplied is None:
                    evaluation.finish(operation.get("outcome", "inconclusive"))

        if background:
            application = to_jsonable_python(arguments.get("application_launch")) or {}
            subject = arguments.get("aaa_scenario_id") or application.get("package")
            try:
                return start_simulation_job(workspace, subject, evaluation.id, execute)
            except Exception:
                if supplied is None:
                    evaluation.finish("failed")
                raise
        return await to_thread.run_sync(execute)

    def invoke(workspace: Path, arguments: dict):
        arguments = to_jsonable_python(arguments)
        if local_runtime():
            # No development container or px4_msgs staging: the caller's image
            # provides the ROS underlay and mounts the workspace at /home/ws.
            if workspace != CONTAINER_WORKSPACE:
                raise ValueError(f"ATHENA_LOCAL_RUNTIME needs the workspace at {CONTAINER_WORKSPACE}; got {workspace}.")
            worker = WORKER_TOOLS[function.__name__]
            if function.__name__ in {"run_simulation_test", "build_packages"}:
                with workspace_lock(workspace):
                    return worker(**arguments)
            return worker(**arguments)
        with runtime_lock:
            if workspace not in runtimes:
                runtimes[workspace] = DevelopmentContainer(workspace=workspace)
            runtime = runtimes[workspace]
        return runtime.call(function.__name__, arguments)

    mcp_server.add_tool(call_in_container, name=name, icons=icons)
    return function


simulation_tool = partial(development_tool, mcp_server=simulation_mcp, icons=SIMULATION_ICONS)


def dev_exec_environment() -> dict[str, str]:
    """ROS environment with the bundled sim_bringup helpers and Atlas's FlightSession importable.

    The paths are appended before the shell sources ROS and the workspace, so
    packages built in the workspace still take precedence.
    """

    environment = ros_runtime_environment(CONTAINER_WORKSPACE)
    environment["PYTHONPATH"] = os.pathsep.join(
        part for part in (environment.get("PYTHONPATH", ""), str(SIM_BRINGUP), str(ATLAS_BRINGUP)) if part
    )
    return environment


OUTPUT_TAIL_BYTES = 32000


@development_tool
def dev_exec(command: str, cwd: str = "/home/ws", timeout_seconds: int = defaults.DEVELOPMENT_EXEC_TIMEOUT_SECONDS,
             project_dir: str | None = None) -> dict[str, object]:
    """Run a bash command in this server's ROS 2 Jazzy container.

    The workspace is mounted at /home/ws. ROS and, once built, the workspace's
    install/setup.bash are already sourced, and sim_bringup and atlas_bringup are importable. The
    full output goes to log_path under /home/ws/agent/athena/commands;
    output_tail holds its last 32 KB. After timeout_seconds (1 to 3600) the
    command's process group is stopped and timed_out is true. Pass the Codex
    launch folder as project_dir.
    """

    if not command.strip():
        raise ValueError("command must not be empty")
    if not 1 <= timeout_seconds <= 3600:
        raise ValueError("timeout_seconds must be between 1 and 3600")
    directory = Path(cwd).resolve()
    if not directory.is_dir():
        raise ValueError(f"cwd does not exist in the development container: {cwd}")
    logs = Path("/home/ws/agent/athena/commands")
    logs.mkdir(parents=True, exist_ok=True)
    name = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid.uuid4().hex[:8]
    log_path = logs / f"{name}.log"
    shell = (
        "source /opt/ros/jazzy/setup.bash && "
        "{ test ! -f /home/ws/install/setup.bash || source /home/ws/install/setup.bash; } && "
        + command
    )
    with log_path.open("wb") as log:
        process = subprocess.Popen(
            ["bash", "-lc", shell], cwd=directory, stdout=log,
            stderr=subprocess.STDOUT, start_new_session=True,
            env=dev_exec_environment(),
        )
        timed_out = False
        try:
            exit_code = process.wait(timeout=timeout_seconds)
        except subprocess.TimeoutExpired:
            timed_out = True
            exit_code = stop_group(process)
    return {
        "exit_code": exit_code,
        "timed_out": timed_out,
        "log_path": str(log_path),
        "output_tail": tail(log_path, OUTPUT_TAIL_BYTES),
    }


# Live ROS and Gazebo diagnostics need the simulation container's local network.
simulation_tool(dev_exec, name="sim_exec")


@development_tool
def build_packages(packages: list[str], project_dir: str | None = None) -> dict[str, object]:
    """Build named ROS packages and their workspace dependencies with colcon.

    Stages the pinned px4_msgs first when a package depends on it. Returns the
    same fields as dev_exec. Pass the Codex launch folder as project_dir.
    """
    if not packages or any(not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]*", package) for package in packages):
        raise ValueError("Provide at least one valid ROS package name.")
    command = ["colcon", "build", *colcon_sources(CONTAINER_WORKSPACE), "--packages-up-to", *packages]
    return dev_exec(shlex.join(command))


def build_atlas(targets: list[str], scaffold: str | None = None, install: str | None = None) -> dict[str, object]:
    """Build Atlas's workspace dependencies, then the staged atlas_bringup unless it is already built."""

    if (scaffold is None) != (install is None):
        raise ValueError("Pass scaffold and install together, or neither to build only the dependencies.")
    command = shlex.join(["colcon", "build", *colcon_sources(CONTAINER_WORKSPACE), "--packages-up-to", *targets])
    if scaffold is not None:
        command += " && source /home/ws/install/setup.bash && " + shlex.join(atlas_build_args(scaffold, install))
    return dev_exec(command, timeout_seconds=1200)


WORKER_TOOLS["build_atlas"] = validate_call(build_atlas)


@simulation_tool
def build_world(
    base_world_sdf: str,
    output_world_sdf: str,
    objects: list[WorldObject] | None = None,
    project_dir: str | None = None,
    model_includes: list[ModelInclude] | None = None,
) -> dict[str, object]:
    """Add objects to an SDF world copy and validate it with Gazebo.

    objects places pillars, tables, chairs, and boxes on the floor of a
    supported empty room. model_includes places arbitrary Gazebo models by URI
    and instance name in any single named world, including populated scenes.
    Poses use world ENU metres and roll, pitch, yaw in radians. Put local models
    under /home/ws/models/<name>/ and use model://<name>. For a bundled AprilTag
    use model://apriltag_36h11_0. Output must be a different path under /home/ws.
    """

    return build_world_file(CONTAINER_WORKSPACE, base_world_sdf, output_world_sdf, objects, model_includes)


@partial(simulation_tool, worker_only=("run_id",))
def run_simulation_test(
    world_sdf: str,
    spawn_pose: SpawnPose,
    test_argv: list[str],
    drone_sdf: str | None = None,
    application_launch: ApplicationLaunch | None = None,
    timeout_seconds: int | None = None,
    record_topics: list[str] | None = None,
    px4_parameters: dict[str, int | float] | None = None,
    source_repository_path: str | None = None,
    disable_rendering_sensors: bool = defaults.SIMULATION_DISABLE_RENDERING_SENSORS,
    drone_model: defaults.DroneModel | None = None,
    test_kind: defaults.TestKind = defaults.SIMULATION_TEST_KIND,
    headed: bool | None = None,
    project_dir: str | None = None,
    aaa_scenario_id: str | None = None,
    evaluation_id: str | None = None,
    background: bool | None = None,
    *,
    run_id: str | None = None,
) -> dict[str, object]:
    """Start Gazebo, PX4 SITL, and a rosbag, run test_argv, and return the observed evidence.

    test_argv is the scenario command, run from /home/ws, for example
    ["python3", "/home/ws/agent/athena/tests/hover.py"]. Paths are container
    paths under /home/ws. spawn_pose is in Gazebo world coordinates (ENU,
    metres, radians); put z_m on the floor surface, plus 0.058 m for the Dev
    drone. application_launch starts an installed ROS launch file before the
    test.

    drone_model="dev_drone" uses the bundled Dev SDF and its PX4 parameters;
    drone_sdf replaces that SDF. The "x500" model needs drone_sdf.

    test_kind: "flight" must take off, touch down, and disarm, with no
    unplanned failsafe and no contact other than landing gear on the floor.
    It requires complete recording from the drone's contact sensors.
    "failsafe" tests a planned PX4 response. "diagnostic" is ground-only.

    Omit drone_model, headed, background, or timeout_seconds to use the
    workspace defaults. Set headed=True to watch the run in a Gazebo window.
    Set background=True to get a job ID immediately. Follow it with
    simulation_status for live phases and the final evidence, and keep the
    Athena simulation server running until the job ends.
    For an AAA test, set aaa_scenario_id to check the installed Atlas runner
    and the committed scenario before test_argv begins, and to publish the
    Gazebo drone pose as Vicon on /vicon/tas/tas, which AAA's pinned
    px4_ros_bridge feeds to PX4 to fuse with the AAA estimator settings
    instead of GNSS. Provide the clean
    source_repository_path and application_launch with drone_model="dev_drone".
    Replay the scenario with atlas_bringup.simulate_scenario as test_argv.
    """

    return run_test(
        CONTAINER_WORKSPACE,
        drone_sdf,
        world_sdf,
        spawn_pose,
        application_launch,
        test_argv,
        timeout_seconds=defaults.SIMULATION_TEST_TIMEOUT_SECONDS if timeout_seconds is None else timeout_seconds,
        record_topics=record_topics,
        px4_parameters=px4_parameters,
        source_repository_path=source_repository_path,
        disable_rendering_sensors=disable_rendering_sensors,
        drone_model=defaults.SIMULATION_DRONE_MODEL if drone_model is None else drone_model,
        test_kind=test_kind,
        headed=defaults.SIMULATION_HEADED if headed is None else headed,
        aaa_scenario_id=aaa_scenario_id,
        evaluation_id=evaluation_id,
        run_id=run_id,
    )


@simulation_mcp.tool(icons=SIMULATION_ICONS, annotations=ToolAnnotations(read_only_hint=True))
async def simulation_status(
    job_id: str, project_dir: str | None = None,
    wait_seconds: Annotated[int, Field(ge=0, le=30)] = 0, after_revision: str | None = None,
) -> dict[str, object]:
    """Read a background simulation job's live phase or final evidence.

    To wait for a change or completion, pass wait_seconds (up to 30) and the
    last revision as after_revision. If the wait expires, reuse the job ID.
    """
    try:
        workspace = resolve_workspace(project_dir)
        return await to_thread.run_sync(
            read_simulation_job, workspace, job_id, wait_seconds, after_revision, abandon_on_cancel=True,
        )
    except (OSError, ValueError) as exc:
        raise ToolError(str(exc)) from exc


@mcp.tool(icons=PLANNING_ICONS)
def log_workflow_event(
    event: Literal[
        "begin", "finish", "phase_started", "phase_finished", "phase_skipped", "wait_started", "wait_finished",
    ],
    project_dir: str | None = None,
    evaluation_id: str | None = None,
    phase: Literal["planning", "ros_coding", "simulation", "aaa"] | None = None,
    interval_id: str | None = None,
    wait: str | None = None,
    outcome: Literal["passed", "failed", "blocked", "cancelled", "timeout", "skipped", "inconclusive", "complete"] | None = None,
) -> dict[str, object]:
    """Record Athena workflow boundaries in the workspace evaluation log.

    Begin once and carry the evaluation ID through development and testing. For each
    phase or operator prompt, use a fresh interval ID and repeat it when finishing
    that interval. Supply the outcome when closing an interval or the evaluation.
    """
    workspace = resolve_workspace(project_dir)
    if event == "begin":
        log = EvaluationLog.start(workspace, "athena")
        return {"evaluation_id": log.id, "recorded": EvaluationLog.existing(workspace, log.id) is not None}
    log = EvaluationLog.existing(workspace, evaluation_id)
    if log is None:
        return {"recorded": False, "diagnostic": "Evaluation log is unavailable"}
    if event == "finish":
        if outcome is None:
            raise ToolError("An outcome is required to finish an evaluation")
        return {"recorded": log.finish(outcome), "evaluation_log": log.relative_path}
    if phase not in PHASES or (event != "phase_skipped" and not interval_id):
        raise ToolError("A phase and interval ID are required")
    if event.startswith("wait_") and not wait:
        raise ToolError("A wait reason is required")
    if event.endswith("_finished") and outcome is None:
        raise ToolError("An outcome is required to finish an interval")
    fields: dict[str, object] = {"phase": phase}
    if wait:
        fields["wait"] = wait
    if outcome:
        fields["outcome"] = outcome
    return {"recorded": log.mark(event, interval_id=interval_id, **fields)}


@mcp.tool(icons=PLANNING_ICONS)
async def finalize_runs(project_dir: str | None = None) -> dict[str, object]:
    """Archive the runs and jobs a finished task no longer needs.

    Call this once the acceptance checklist is closed. For each scenario or
    package, it keeps the newest passing AAA flight together with the
    prepare, check, deploy and simulation run that flight used, plus the newest
    passing simulation run. It also keeps the current AAA preparation, with
    its deploy and newest successful check, so run_aaa_test can still fly it.
    Every other run and job, and command logs older
    than an hour, are packed into a unique archive under agent/athena/archive with the
    index as it was, then removed from the workspace. INDEX.md is rewritten.
    Returns the kept folders with the reason for each, the archived folders,
    and the archive path. Refuses while an AAA job or a recent simulation run
    is still in progress. Pass the Codex launch folder as project_dir.
    """

    try:
        workspace = resolve_workspace(project_dir)
        return await to_thread.run_sync(
            lambda: finalize(workspace, hardware_lease=hardware_lease(), preparation=current_preparation()),
        )
    except (OSError, RuntimeError, ValueError, tarfile.TarError) as exc:
        raise ToolError(str(exc)) from exc


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--worker", choices=WORKER_TOOLS)
    mode.add_argument("--simulation", action="store_true", help="Serve the Gazebo tools over MCP.")
    args = parser.parse_args()
    if args.worker:
        result = WORKER_TOOLS[args.worker](**json.load(sys.stdin))
        json.dump(result, sys.stdout)
    else:
        try:
            (simulation_mcp if args.simulation else mcp).run()
        finally:
            with runtime_lock:
                for runtime in runtimes.values():
                    runtime.close()


if __name__ == "__main__":
    main()
