"""Host-side MCP entry point for supervised AAA operations.

Use preflight_onboard to check deployment inputs and Pi connectivity. Use
aaa_status to follow each background job: deploy_onboard, check_onboard, prepare_aaa,
then run_aaa_test.
"""

import subprocess
from typing import Annotated, Literal

from anyio import to_thread
from mcp.server import MCPServer
from mcp.server.mcpserver import Elicit, ElicitationResult, Resolve
from mcp.server.mcpserver.exceptions import ToolError
from mcp_types import ToolAnnotations
from pydantic import BaseModel, ConfigDict, Field, StrictBool

from athena_ros2 import defaults
from athena_ros2.aaa.workflow import (
    Settings,
    ground_setup_evidence,
    preflight_deployment,
    read_job,
    require_deployment_preflight,
    start_job,
)
from athena_ros2.tool_icons import AAA_ICONS, PLANNING_ICONS
from athena_ros2.workspace import resolve_workspace

mcp = MCPServer("athena-aaa", title="Athena AAA", icons=AAA_ICONS)


class GroundSetupConfirmation(BaseModel):
    # Codex expects the MCP form schema without Pydantic's top-level title.
    model_config = ConfigDict(json_schema_extra=lambda schema: schema.pop("title", None))
    confirmed: StrictBool = Field(title="I confirm these conditions")


def _ground_setup_prompt(operation: Literal["deployment", "bench check"]) -> Elicit[GroundSetupConfirmation]:
    message = (
        f"Confirm the Athena {operation} ground setup. PX4 is disarmed and the aircraft is grounded, "
        "with either all propellers removed or everyone behind the AAA-approved barrier at the required "
        "clearance with access to the aircraft side controlled."
    )
    if operation == "bench check":
        message += " Maintain this setup and keep clear until launch shutdown and PX4 disarm are verified."
    # Resolve lets the SDK return a form as part of the tool call on connections without a back-channel.
    return Elicit(message, GroundSetupConfirmation)


def _confirmed_ground_setup(ground_setup_confirmed: bool) -> dict[str, bool]:
    try:
        return ground_setup_evidence({"ground_setup_confirmed": ground_setup_confirmed})
    except ValueError as exc:
        raise ToolError(str(exc)) from exc


@mcp.tool(
    title="Confirm Athena ground setup",
    icons=PLANNING_ICONS,
    annotations=ToolAnnotations(read_only_hint=True),
)
def confirm_ground_setup(
    operation: Literal["deployment", "bench check"],
    response: Annotated[ElicitationResult[GroundSetupConfirmation], Resolve(_ground_setup_prompt)],
) -> dict[str, bool]:
    """Show an operator confirmation card before deployment or a bench check.

    Call this when a fresh confirmation is needed. It only collects the
    operator's answer. Continue the requested operation with
    ground_setup_confirmed=true only if the result explicitly confirms it.
    """
    return {"ground_setup_confirmed": response.action == "accept" and response.data.confirmed}


@mcp.tool(icons=PLANNING_ICONS)
def preflight_onboard(
    repository_path: str, package_name: str, source_sha: str, platform_sha: str, simulation_result_path: str,
    world_sha256: str,
    project_dir: str, scenario_id: str | None = None, pi_launch_file: str | None = None,
    pi_launch_arguments: list[str] | None = None, environment_launch_arguments: list[str] | None = None,
    retry_evidence_path: str | None = None,
) -> dict[str, object]:
    """Validate a proposed deployment before asking for ground confirmation.

    Checks the published commits, manifest pins, simulation evidence, Pi
    connectivity, and Pi platform checkout. The simulation result must
    identify the AAA scenario, passing Atlas startup and application launch.
    Pass the SHA-256 of the Gazebo world agreed for this AAA test.
    Supply the planned scenario_id and Pi launch, or use the defaults from the
    Gazebo result. List the names of agreed environment-specific arguments in
    environment_launch_arguments when their Pi values differ. On success keep
    preflight_id, ask for fresh ground confirmation, and pass the ID and the
    same inputs to deploy_onboard. The check leaves the Pi on its current
    network. For a retry after a failed physical flight, supply the workspace
    JSON retry_evidence_path with the passing physical replay or a documented
    reason replay cannot test the failed criterion and a follow-up check.
    """
    try:
        return preflight_deployment(Settings.for_workspace(resolve_workspace(project_dir)), {
            "repository_path": repository_path, "package_name": package_name, "source_sha": source_sha,
            "platform_sha": platform_sha, "simulation_result_path": simulation_result_path, "world_sha256": world_sha256,
            "scenario_id": scenario_id, "pi_launch_file": pi_launch_file, "pi_launch_arguments": pi_launch_arguments,
            "environment_launch_arguments": environment_launch_arguments,
            "retry_evidence_path": retry_evidence_path,
        })
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as exc:
        raise ToolError(str(exc)) from exc


@mcp.tool(icons=AAA_ICONS)
def deploy_onboard(
    repository_path: str,
    package_name: str,
    source_sha: str,
    platform_sha: str,
    simulation_result_path: str,
    preflight_id: str,
    world_sha256: str,
    project_dir: str,
    ground_setup_confirmed: bool = False,
    scenario_id: str | None = None,
    pi_launch_file: str | None = None,
    pi_launch_arguments: list[str] | None = None,
    environment_launch_arguments: list[str] | None = None,
    retry_evidence_path: str | None = None,
) -> dict[str, str]:
    """Deploy a published ROS source commit to the disarmed Pi.

    Pass the same inputs as the successful preflight_onboard call and its
    preflight_id. Set ground_setup_confirmed only after confirm_ground_setup
    returns a positive answer for this deployment. The job re-checks the
    simulation and retry evidence, clean checkouts, live network, and disarm, installs on
    the Pi, and verifies both Pi commits.
    """

    ground_setup = _confirmed_ground_setup(ground_setup_confirmed)
    request = {
        "repository_path": repository_path,
        "package_name": package_name,
        "source_sha": source_sha,
        "platform_sha": platform_sha,
        "simulation_result_path": simulation_result_path,
        "world_sha256": world_sha256,
        "scenario_id": scenario_id,
        "pi_launch_file": pi_launch_file,
        "pi_launch_arguments": pi_launch_arguments,
        "environment_launch_arguments": environment_launch_arguments,
        "retry_evidence_path": retry_evidence_path,
    }
    try:
        require_deployment_preflight(Settings.for_workspace(resolve_workspace(project_dir)), preflight_id, request)
    except (OSError, ValueError) as exc:
        raise ToolError(str(exc)) from exc
    return start_job("deploy", {**request, **ground_setup, "preflight_id": preflight_id}, project_dir)


@mcp.tool(icons=PLANNING_ICONS)
def check_onboard(
    deploy_job_id: str,
    project_dir: str,
    ground_setup_confirmed: bool = False,
    expected_topics: list[str] | None = None,
    expected_publishers: dict[str, str] | None = None,
    duration_seconds: int = 10,
    observe_seconds: int = 1,
    minimum_rates_hz: dict[str, float] | None = None,
) -> dict[str, str]:
    """Briefly run the deployed launch on a grounded, disarmed vehicle.

    Set ground_setup_confirmed only after a fresh positive confirm_ground_setup
    answer for the bench check. Uses the verified deployment launch and
    arguments. Waits up to duration_seconds (5 to 60) for new publishers on
    expected_topics, or from the fully qualified nodes in expected_publishers
    (topic to node). The observation window starts once the supervisor sees
    disarmed PX4 status and the expected publishers are available. Checks
    disarm before launch and after shutdown. run_aaa_test reuses this launch.

    The outcome reports each expected topic's message count, rate, and largest
    gap over the observation window, plus Pi and launch CPU load. A publisher
    can exist without sending anything, so for each periodic output list the
    lowest acceptable rate in minimum_rates_hz (topic to Hz, below the nominal
    rate); the check then fails when that topic publishes slower. Rate checks
    need observe_seconds of at least 2.
    """

    return start_job("check", {
        "deploy_job_id": deploy_job_id,
        **_confirmed_ground_setup(ground_setup_confirmed),
        "expected_topics": expected_topics,
        "expected_publishers": expected_publishers,
        "duration_seconds": duration_seconds,
        "observe_seconds": observe_seconds,
        "minimum_rates_hz": minimum_rates_hz,
    }, project_dir)


@mcp.tool(icons=AAA_ICONS)
def prepare_aaa(
    deploy_job_id: str,
    scenario_id: str,
    project_dir: str,
    fence_profile: Literal["original", "alternative"] = defaults.AAA_FENCE_PROFILE,
) -> dict[str, str]:
    """Stage the verified feature scenario and start its supervised Atlas bridge.

    Reads athena/aaa/<scenario_id>/manifest.json and scenario.py from the
    deployed feature commit, builds atlas_bringup with them, and connects the
    local Atlas dashboard before asking the operator for placement.
    Select the fence profile used in the simulation plan. Atlas checks takeoff
    at that fence's Home, facing Vicon +X for original or +Y for alternative.
    """

    return start_job("prepare", {
        "deploy_job_id": deploy_job_id, "scenario_id": scenario_id, "fence_profile": fence_profile,
    }, project_dir)


@mcp.tool(icons=AAA_ICONS)
def run_aaa_test(prepare_job_id: str, check_job_id: str, project_dir: str) -> dict[str, str]:
    """Fly the prepared Atlas scenario with the Pi launch from check_onboard.

    The preparation job fixes the deployment and scenario. The bench check must
    belong to the same deployment. The operator confirms the physical layout
    matches the Gazebo replay before the Pi launch starts, then approves the
    scenario in Atlas and pulls SH when prompted to authorize arming.
    """

    return start_job("flight", {"prepare_job_id": prepare_job_id, "check_job_id": check_job_id}, project_dir)


@mcp.tool(icons=AAA_ICONS, annotations=ToolAnnotations(read_only_hint=True))
async def aaa_status(
    job_id: str, project_dir: str,
    wait_seconds: Annotated[int, Field(ge=0, le=30)] = 0, after_revision: str | None = None,
) -> dict[str, object]:
    """Read a job's phase, operator action, logs, and outcome.

    Set wait_seconds (up to 30) to wait for a meaningful change or terminal
    result. Pass the previous revision as after_revision on subsequent calls.
    A wait_timed_out response returns the current status and can be followed
    using the same job_id and revision. A worker_interrupted phase means the
    worker exited before reporting a result and hardware state is unconfirmed.
    """
    try:
        settings = Settings.for_workspace(resolve_workspace(project_dir))
        return await to_thread.run_sync(
            lambda: read_job(job_id, settings, wait_seconds=wait_seconds, after_revision=after_revision),
            abandon_on_cancel=True,
        )
    except (OSError, ValueError) as exc:
        raise ToolError(str(exc)) from exc


if __name__ == "__main__":
    mcp.run()
