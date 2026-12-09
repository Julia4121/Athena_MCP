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

from aaa_workflow import (
    Settings, ground_setup_evidence, onboard_preflight, preflight_deployment, read_job,
    require_deployment_preflight, start_job,
)

mcp = MCPServer("athena-aaa")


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


def _confirmed_ground_setup(
    props_removed_confirmed: bool, protected_ground_setup_confirmed: bool, *, ground_setup_confirmed: bool = False,
) -> dict[str, bool]:
    try:
        return ground_setup_evidence({
            "props_removed_confirmed": props_removed_confirmed,
            "protected_ground_setup_confirmed": protected_ground_setup_confirmed,
            "ground_setup_confirmed": ground_setup_confirmed,
        })
    except ValueError as exc:
        raise ToolError(str(exc)) from exc


@mcp.tool(title="Confirm Athena ground setup", annotations=ToolAnnotations(read_only_hint=True))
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


@mcp.tool()
def preflight_onboard(
    repository_path: str, source_sha: str, project_dir: str | None = None,
    package_name: str | None = None, platform_sha: str | None = None, simulation_result_path: str | None = None,
    scenario_id: str | None = None, pi_launch_file: str | None = None, pi_launch_arguments: list[str] | None = None,
    environment_launch_arguments: list[str] | None = None,
) -> dict[str, object]:
    """Validate a proposed deployment before asking for ground confirmation.

    Pass package_name, platform_sha, and simulation_result_path together to
    check the published commits, manifest pins, simulation evidence, and Pi
    platform checkout. The result must identify the AAA scenario, passing
    Atlas startup and application launch. Supply the planned scenario_id and
    Pi launch, or use the defaults from the Gazebo result. List the names of
    agreed environment-specific arguments in environment_launch_arguments
    when their Pi values differ. On success keep preflight_id, ask for fresh
    ground confirmation, and pass the ID and the same inputs to deploy_onboard.
    With only repository_path and source_sha, check connectivity.
    Both modes leave the Pi on its current network.
    """
    try:
        settings = Settings.from_env(project_dir)
        fields = (package_name, platform_sha, simulation_result_path)
        plan = (scenario_id, pi_launch_file, pi_launch_arguments, environment_launch_arguments)
        if all(value is None for value in (*fields, *plan)):
            return onboard_preflight(settings, repository_path, source_sha)
        if any(value is None for value in fields):
            raise ValueError("Pass package_name, platform_sha, and simulation_result_path together")
        return preflight_deployment(settings, {
            "repository_path": repository_path, "package_name": package_name, "source_sha": source_sha,
            "platform_sha": platform_sha, "simulation_result_path": simulation_result_path,
            "scenario_id": scenario_id, "pi_launch_file": pi_launch_file, "pi_launch_arguments": pi_launch_arguments,
            "environment_launch_arguments": environment_launch_arguments,
        })
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired) as exc:
        raise ToolError(str(exc)) from exc


@mcp.tool()
def deploy_onboard(
    repository_path: str,
    package_name: str,
    source_sha: str,
    platform_sha: str,
    simulation_result_path: str,
    props_removed_confirmed: bool = False,
    project_dir: str | None = None,
    protected_ground_setup_confirmed: bool = False,
    ground_setup_confirmed: bool = False,
    preflight_id: str | None = None,
    scenario_id: str | None = None,
    pi_launch_file: str | None = None,
    pi_launch_arguments: list[str] | None = None,
    environment_launch_arguments: list[str] | None = None,
) -> dict[str, str]:
    """Deploy a published ROS source commit to the disarmed Pi.

    repository_path is the feature repository's manifest path, such as
    "src/new_sensor"; the development and onboard manifests must pin it at
    source_sha. source_sha and platform_sha must be the published main commits
    of the feature repository and drone_platform. simulation_result_path is the
    result.json of a passing run_simulation_test flight with
    drone_model="dev_drone" on that same clean commit. Use confirm_ground_setup
    for the operator card. Ask the operator to confirm PX4 disarm and that the
    aircraft is grounded with either all propellers removed or everyone behind
    the AAA-approved barrier at the required clearance with access to the
    aircraft side controlled. Set ground_setup_confirmed only after explicit
    confirmation. Either setup qualifies without identifying which is in place.
    The setup-specific flags are also accepted. Pass preflight_id from the
    complete preflight_onboard check with the same scenario and launch
    inputs. The worker reuses the manifest and simulation validation after
    checking their commit and digest, then refreshes live network and disarm.
    """

    ground_setup = _confirmed_ground_setup(
        props_removed_confirmed, protected_ground_setup_confirmed, ground_setup_confirmed=ground_setup_confirmed,
    )
    request = {
        "repository_path": repository_path,
        "package_name": package_name,
        "source_sha": source_sha,
        "platform_sha": platform_sha,
        "simulation_result_path": simulation_result_path,
        "scenario_id": scenario_id,
        "pi_launch_file": pi_launch_file,
        "pi_launch_arguments": pi_launch_arguments,
        "environment_launch_arguments": environment_launch_arguments,
    }
    if preflight_id is None:
        checked = preflight_onboard(project_dir=project_dir, **request)
        preflight_id = checked.get("preflight_id")
    else:
        try:
            require_deployment_preflight(Settings.from_env(project_dir), preflight_id, request)
        except (OSError, ValueError) as exc:
            raise ToolError(str(exc)) from exc
    return start_job("deploy", {**request, **ground_setup, "preflight_id": preflight_id}, project_dir)


@mcp.tool()
def check_onboard(
    deploy_job_id: str,
    pi_launch_file: str | None = None,
    props_removed_confirmed: bool = False,
    pi_launch_arguments: list[str] | None = None,
    expected_topics: list[str] | None = None,
    duration_seconds: int = 10,
    project_dir: str | None = None,
    protected_ground_setup_confirmed: bool = False,
    ground_setup_confirmed: bool = False,
    expected_publishers: dict[str, str] | None = None,
    observe_seconds: int = 1,
) -> dict[str, str]:
    """Briefly run the deployed launch on a grounded, disarmed vehicle.

    Use confirm_ground_setup for the operator card. Ask the operator to confirm
    that PX4 is disarmed and the aircraft is grounded with either all propellers
    removed or everyone behind the AAA-approved barrier at the required clearance
    with access to the aircraft side controlled. Set ground_setup_confirmed after explicit
    confirmation. Either setup qualifies without identifying which is in place.
    Keep clear of the aircraft and maintain the approved ground setup until
    shutdown and PX4 disarm are verified. The setup-specific flags are also accepted.
    Defaults to the verified deployment launch and arguments. Supplied launch
    inputs must match. Waits up to duration_seconds (5 to 60) for new publishers
    on expected_topics. Map topics to fully qualified node names in
    expected_publishers for node-specific evidence. Readiness must persist for
    observe_seconds before shutdown. Checks disarm before stopping the launch
    and after shutdown. run_aaa_test reuses this launch file and its arguments.
    """

    return start_job("check", {
        "deploy_job_id": deploy_job_id,
        "pi_launch_file": pi_launch_file,
        **_confirmed_ground_setup(
            props_removed_confirmed, protected_ground_setup_confirmed, ground_setup_confirmed=ground_setup_confirmed,
        ),
        "pi_launch_arguments": pi_launch_arguments,
        "expected_topics": expected_topics,
        "expected_publishers": expected_publishers,
        "duration_seconds": duration_seconds,
        "observe_seconds": observe_seconds,
    }, project_dir)


@mcp.tool()
def prepare_aaa(
    deploy_job_id: str,
    scenario_id: str,
    project_dir: str | None = None,
    fence_profile: Literal["original", "alternative"] = "original",
) -> dict[str, str]:
    """Stage the verified feature scenario and start its supervised Atlas bridge.

    Reads athena/aaa/<scenario_id>/manifest.json and scenario.py from the
    deployed feature commit, builds atlas_bringup with them, and connects the
    dashboard at http://127.0.0.1:8081 before asking the operator for placement.
    Select the fence profile used in the simulation plan. Atlas checks takeoff
    at that fence's Home, facing Vicon
    +X for original or +Y for alternative.
    """

    return start_job("prepare", {
        "deploy_job_id": deploy_job_id, "scenario_id": scenario_id, "fence_profile": fence_profile,
    }, project_dir)


@mcp.tool()
def run_aaa_test(
    deploy_job_id: str,
    check_job_id: str,
    prepare_job_id: str,
    scenario_id: str,
    pi_package: str | None = None,
    pi_launch_file: str | None = None,
    pi_launch_arguments: list[str] | None = None,
    project_dir: str | None = None,
) -> dict[str, str]:
    """Fly a prepared Atlas scenario with the Pi launch from check_onboard.

    The operator confirms the scenario in the dashboard and pulls SH when
    prompted to authorize arming. Script the pilot actions in the Atlas
    scenario, including takeoff, positioning, mode switches, and landing.
    Pi launch inputs are optional and must match the check_onboard job when
    supplied.
    """

    return start_job("flight", {
        "deploy_job_id": deploy_job_id,
        "check_job_id": check_job_id,
        "prepare_job_id": prepare_job_id,
        "scenario_id": scenario_id,
        "pi_package": pi_package,
        "pi_launch_file": pi_launch_file,
        "pi_launch_arguments": pi_launch_arguments,
    }, project_dir)


@mcp.tool(annotations=ToolAnnotations(read_only_hint=True))
async def aaa_status(
    job_id: str, project_dir: str | None = None,
    wait_seconds: Annotated[int, Field(ge=0, le=30)] = 0, after_revision: str | None = None,
) -> dict[str, object]:
    """Read a job's phase, operator action, logs, and outcome.

    Set wait_seconds (up to 30) to wait for a meaningful change or terminal
    result. Pass the previous revision as after_revision on subsequent calls.
    A wait_timed_out response returns the current status and can be followed
    using the same job_id and revision.
    """
    try:
        settings = Settings.from_env(project_dir)
        return await to_thread.run_sync(
            lambda: read_job(job_id, settings, wait_seconds=wait_seconds, after_revision=after_revision),
            abandon_on_cancel=True,
        )
    except (OSError, ValueError) as exc:
        raise ToolError(str(exc)) from exc


if __name__ == "__main__":
    mcp.run()
