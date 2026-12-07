"""Local MCP server for Athena ROS 2 tools."""

import argparse
import inspect
import json
import os
import re
import shlex
import signal
import subprocess
import sys
import uuid
from datetime import datetime, timezone
from functools import wraps
from pathlib import Path

from anyio import to_thread
from mcp.server import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from pydantic import validate_call
from pydantic_core import to_jsonable_python

from development_container import DevelopmentContainer
from simulation import config
from simulation.runner import BUNDLED_SCAFFOLD, ApplicationLaunch, SpawnPose, ros_runtime_environment, run_test
from simulation.world import WorldObject, build_world_file
from workspace import CONTAINER_WORKSPACE, colcon_sources, resolve_workspace

mcp = MCPServer("athena-ros2")
runtimes: dict[Path, DevelopmentContainer] = {}
WORKER_TOOLS = {}


def local_runtime() -> bool:
    """Run tools in this process when the server already runs inside a ROS/Gazebo/PX4 image."""
    return os.environ.get("ATHENA_LOCAL_RUNTIME") == "1"


def development_tool(function):
    signature = inspect.signature(function)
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

    async def run_tool(*args, **kwargs):
        arguments = signature.bind(*args, **kwargs).arguments
        workspace = resolve_workspace(arguments.pop("project_dir", None))
        if arguments.get("workspace_path", "/home/ws") != "/home/ws":
            raise ValueError("workspace_path is /home/ws inside the container; pass the host folder as project_dir.")
        if local_runtime():
            # No development container or px4_msgs staging: the caller's image
            # provides the ROS underlay and mounts the workspace at /home/ws.
            if workspace != CONTAINER_WORKSPACE:
                raise ValueError(f"ATHENA_LOCAL_RUNTIME needs the workspace at {CONTAINER_WORKSPACE}; got {workspace}.")
            worker = WORKER_TOOLS[function.__name__]
            arguments = to_jsonable_python(arguments)
            return await to_thread.run_sync(lambda: worker(**arguments))
        if workspace not in runtimes:
            runtimes[workspace] = DevelopmentContainer(workspace=workspace)
        runtime = runtimes[workspace]
        arguments = to_jsonable_python(arguments)
        return await to_thread.run_sync(runtime.call, function.__name__, arguments)

    mcp.add_tool(call_in_container)
    return function


def dev_exec_environment() -> dict[str, str]:
    """ROS environment with the bundled sim_bringup helpers importable.

    The path is appended before the shell sources ROS and the workspace, so a
    sim_bringup built in the workspace still takes precedence.
    """

    environment = ros_runtime_environment()
    environment["PYTHONPATH"] = os.pathsep.join(
        part for part in (environment.get("PYTHONPATH", ""), str(BUNDLED_SCAFFOLD)) if part
    )
    return environment


@development_tool
def dev_exec(command: str, cwd: str = "/home/ws", timeout_seconds: int = 600,
             project_dir: str | None = None) -> dict[str, object]:
    """Run a development command in the session's ROS container."""

    if not command.strip():
        raise ValueError("command must not be empty")
    if not 1 <= timeout_seconds <= 3600:
        raise ValueError("timeout_seconds must be between 1 and 3600")
    directory = Path(cwd).resolve()
    if not directory.is_dir():
        raise ValueError(f"cwd does not exist in the development container: {cwd}")
    logs = Path("/home/ws/agent/athena/commands")
    logs.mkdir(parents=True, exist_ok=True)
    name = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + "-" + uuid.uuid4().hex[:8]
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
            os.killpg(process.pid, signal.SIGTERM)
            try:
                exit_code = process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                exit_code = process.wait()
    with log_path.open("rb") as log:
        log.seek(max(0, log_path.stat().st_size - 32000))
        output_tail = log.read().decode(errors="replace")
    return {
        "exit_code": exit_code,
        "timed_out": timed_out,
        "log_path": str(log_path),
        "output_tail": output_tail,
    }


@development_tool
def build_packages(packages: list[str], project_dir: str | None = None) -> dict[str, object]:
    """Build named ROS packages and their workspace dependencies. Pass the Codex host folder as project_dir."""
    if not packages or any(not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_-]*", package) for package in packages):
        raise ValueError("Provide at least one valid ROS package name.")
    command = ["colcon", "build", *colcon_sources(CONTAINER_WORKSPACE), "--packages-up-to", *packages]
    return dev_exec(shlex.join(command))


def build_atlas(scaffold: str, install: str, targets: list[str]) -> dict[str, object]:
    job_dir = Path(scaffold).parent
    dependencies = ["colcon", "build", *colcon_sources(CONTAINER_WORKSPACE), "--packages-up-to", *targets]
    atlas = [
        "colcon", "--log-base", str(job_dir / "atlas_colcon_logs"), "build", "--base-paths", scaffold,
        "--packages-select", "atlas_bringup", "--build-base", str(job_dir / "atlas_build"),
        "--install-base", install,
    ]
    return dev_exec(
        shlex.join(dependencies) + " && source /home/ws/install/setup.bash && " + shlex.join(atlas),
        timeout_seconds=1200,
    )


WORKER_TOOLS["build_atlas"] = validate_call(build_atlas)


@development_tool
def build_world(
    workspace_path: str,
    base_world_sdf: str,
    output_world_sdf: str,
    objects: list[WorldObject],
    project_dir: str | None = None,
) -> dict[str, object]:
    """Add pillars, tables, chairs, and boxes to a copy of an empty supported room SDF."""

    return build_world_file(workspace_path, base_world_sdf, output_world_sdf, objects)


@development_tool
def run_simulation_test(
    workspace_path: str,
    world_sdf: str,
    spawn_pose: SpawnPose,
    drone_sdf: str | None = None,
    application_launch: ApplicationLaunch | None = None,
    test_argv: list[str] | None = None,
    timeout_seconds: int = config.TEST_TIMEOUT_SECONDS,
    record_topics: list[str] | None = None,
    px4_parameters: dict[str, int | float] | None = None,
    source_repository_path: str | None = None,
    disable_rendering_sensors: bool = False,
    drone_model: config.DroneModel = "x500",
    test_kind: config.TestKind = "flight",
    headed: bool = False,
    rerun_after_pass_reason: str | None = None,
    project_dir: str | None = None,
) -> dict[str, object]:
    """Run a Gazebo, PX4, and ROS test and return observed evidence.

    Supply drone_sdf for the default X500-compatible model. Select
    drone_model="dev_drone" for Dev PX4 defaults, with an optional drone_sdf
    to use a configured Dev model in place of the bundled SDF.
    Flight tests require touchdown and disarm. Select failsafe for a planned
    PX4 response test or diagnostic for a ground-only probe.
    Set headed=True when the user wants to watch the run in a Gazebo window.
    A flight fails on any contact other than landing gear on the floor. After a
    flight passes, another flight is refused unless rerun_after_pass_reason
    names a plan requirement the passing run misses.
    """

    return run_test(
        workspace_path,
        drone_sdf,
        world_sdf,
        spawn_pose,
        application_launch,
        test_argv,
        timeout_seconds,
        record_topics,
        px4_parameters,
        source_repository_path,
        disable_rendering_sensors,
        drone_model=drone_model,
        test_kind=test_kind,
        headed=headed,
        rerun_after_pass_reason=rerun_after_pass_reason,
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worker", choices=WORKER_TOOLS)
    args = parser.parse_args()
    if args.worker:
        result = WORKER_TOOLS[args.worker](**json.load(sys.stdin))
        json.dump(result, sys.stdout)
    else:
        try:
            mcp.run()
        finally:
            for runtime in runtimes.values():
                runtime.close()


if __name__ == "__main__":
    main()
