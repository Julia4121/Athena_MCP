"""Local MCP server for Athena ROS 2 tools."""

import argparse
import inspect
import json
import os
import signal
import subprocess
import sys
import uuid
from datetime import datetime, timezone
from functools import wraps
from pathlib import Path

from anyio import to_thread
from mcp.server import MCPServer
from pydantic import validate_call
from pydantic_core import to_jsonable_python

from development_container import DevelopmentContainer
from simulation import config
from simulation.runner import ApplicationLaunch, SpawnPose, ros_runtime_environment, run_test
from simulation.world import WorldObject, build_world_file

mcp = MCPServer("athena-ros2")
runtime = DevelopmentContainer()
WORKER_TOOLS = {}


def development_tool(function):
    signature = inspect.signature(function)
    WORKER_TOOLS[function.__name__] = validate_call(function)

    @wraps(function)
    async def call_in_container(*args, **kwargs):
        arguments = to_jsonable_python(signature.bind(*args, **kwargs).arguments)
        return await to_thread.run_sync(runtime.call, function.__name__, arguments)

    mcp.add_tool(call_in_container)
    return function


@development_tool
def dev_exec(command: str, cwd: str = "/home/ws", timeout_seconds: int = 600) -> dict[str, object]:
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
            env=ros_runtime_environment(),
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
def build_world(
    workspace_path: str,
    base_world_sdf: str,
    output_world_sdf: str,
    objects: list[WorldObject],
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
) -> dict[str, object]:
    """Run a Gazebo, PX4, and ROS test and return observed evidence.

    Supply drone_sdf for the default X500-compatible model. Select
    drone_model="dev_drone" for Dev PX4 defaults, with an optional drone_sdf
    to use a configured Dev model in place of the bundled SDF.
    Flight tests require touchdown and disarm. Select failsafe for a planned
    PX4 response test or diagnostic for a ground-only probe.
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
            runtime.close()


if __name__ == "__main__":
    main()
