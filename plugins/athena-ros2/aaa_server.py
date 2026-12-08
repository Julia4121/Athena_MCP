"""Host-side MCP entry point for supervised AAA operations.

Use preflight_onboard to diagnose Pi connectivity. After preflight, poll
aaa_status for each background job: deploy_onboard, check_onboard, prepare_aaa,
then run_aaa_test.
"""

import subprocess
from typing import Literal

from mcp.server import MCPServer
from mcp.server.mcpserver.exceptions import ToolError

from aaa_workflow import Settings, ground_setup_evidence, onboard_preflight, read_job, start_job

mcp = MCPServer("athena-aaa")


def _confirmed_ground_setup(props_removed_confirmed: bool, protected_ground_setup_confirmed: bool) -> dict[str, bool]:
    try:
        return ground_setup_evidence({
            "props_removed_confirmed": props_removed_confirmed,
            "protected_ground_setup_confirmed": protected_ground_setup_confirmed,
        })
    except ValueError as exc:
        raise ToolError(str(exc)) from exc


@mcp.tool()
def preflight_onboard(repository_path: str, source_sha: str, project_dir: str | None = None) -> dict[str, object]:
    """Check laptop-to-Pi SSH, Pi-to-Git access, and any required hotspot setup.

    The check leaves the Pi on its current network. A successful response
    with hotspot_switch_required=true means deploy_onboard must switch Wi-Fi
    after the operator confirms disarm and the ground setup.
    """
    try:
        return onboard_preflight(Settings.from_env(project_dir), repository_path, source_sha)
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
) -> dict[str, str]:
    """Deploy a published ROS source commit to the disarmed Pi.

    repository_path is the feature repository's manifest path, such as
    "src/new_sensor"; the development and onboard manifests must pin it at
    source_sha. source_sha and platform_sha must be the published main commits
    of the feature repository and drone_platform. simulation_result_path is the
    result.json of a passing run_simulation_test flight with
    drone_model="dev_drone" on that same clean commit. Obtain fresh operator
    confirmation of disarm and either props_removed_confirmed (all propellers
    removed) or protected_ground_setup_confirmed (grounded aircraft, everyone
    behind an AAA-approved barrier at the required clearance, and controlled
    access to the aircraft side). Connectivity preflight runs before queuing.
    """

    ground_setup = _confirmed_ground_setup(props_removed_confirmed, protected_ground_setup_confirmed)
    preflight_onboard(repository_path, source_sha, project_dir)
    return start_job("deploy", {
        "repository_path": repository_path,
        "package_name": package_name,
        "source_sha": source_sha,
        "platform_sha": platform_sha,
        "simulation_result_path": simulation_result_path,
        **ground_setup,
    }, project_dir)


@mcp.tool()
def check_onboard(
    deploy_job_id: str,
    pi_launch_file: str,
    props_removed_confirmed: bool = False,
    pi_launch_arguments: list[str] | None = None,
    expected_topics: list[str] | None = None,
    duration_seconds: int = 10,
    project_dir: str | None = None,
    protected_ground_setup_confirmed: bool = False,
) -> dict[str, str]:
    """Briefly run the deployed launch on a grounded, disarmed vehicle.

    Obtain fresh operator confirmation before setting props_removed_confirmed
    or protected_ground_setup_confirmed. For a protected setup, everyone stays
    behind the AAA-approved barrier at the required clearance, with access to
    the grounded aircraft side controlled until shutdown and disarm are verified.
    Runs pi_launch_file for duration_seconds (5 to 60), checks expected_topics,
    stops the launch after confirmed disarm, and verifies disarm after shutdown.
    run_aaa_test reuses this launch file and its arguments.
    """

    return start_job("check", {
        "deploy_job_id": deploy_job_id,
        "pi_launch_file": pi_launch_file,
        **_confirmed_ground_setup(props_removed_confirmed, protected_ground_setup_confirmed),
        "pi_launch_arguments": pi_launch_arguments,
        "expected_topics": expected_topics,
        "duration_seconds": duration_seconds,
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
    dashboard at http://127.0.0.1:8081. Select the fence profile used in the
    simulation plan. Atlas checks takeoff at that fence's Home, facing Vicon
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

    The operator approves the flight on the dashboard. Pi launch inputs are
    optional; when supplied, they must match the check_onboard job.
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


@mcp.tool()
def aaa_status(job_id: str, project_dir: str | None = None) -> dict[str, object]:
    """Return a deploy, Pi check, prepare, or flight job's state, logs, and evidence."""

    return read_job(job_id, Settings.from_env(project_dir))


if __name__ == "__main__":
    mcp.run()
