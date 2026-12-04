"""Host-side MCP entry point for supervised AAA operations."""

from mcp.server import MCPServer

from aaa_workflow import Settings, read_job, start_job

mcp = MCPServer("athena-aaa")


@mcp.tool()
def deploy_onboard(
    repository_path: str,
    package_name: str,
    source_sha: str,
    platform_sha: str,
    simulation_result_path: str,
    props_removed_confirmed: bool,
    project_dir: str | None = None,
) -> dict[str, str]:
    """Deploy a published ROS source commit to the disarmed Pi."""

    payload = dict(locals())
    payload.pop("project_dir")
    return start_job("deploy", payload, project_dir)


@mcp.tool()
def check_onboard(
    deploy_job_id: str,
    pi_launch_file: str,
    props_removed_confirmed: bool,
    pi_launch_arguments: list[str] | None = None,
    expected_topics: list[str] | None = None,
    duration_seconds: int = 10,
    project_dir: str | None = None,
) -> dict[str, str]:
    """Briefly run the deployed launch on a propellers-off, disarmed Pi."""

    return start_job(
        "bench",
        {
            "deploy_job_id": deploy_job_id,
            "pi_launch_file": pi_launch_file,
            "props_removed_confirmed": props_removed_confirmed,
            "pi_launch_arguments": pi_launch_arguments or [],
            "expected_topics": expected_topics or [],
            "duration_seconds": duration_seconds,
        }, project_dir,
    )


@mcp.tool()
def prepare_aaa(deploy_job_id: str, scenario_id: str, project_dir: str | None = None) -> dict[str, str]:
    """Stage the verified feature scenario and start its supervised Atlas bridge."""

    return start_job("prepare", {"deploy_job_id": deploy_job_id, "scenario_id": scenario_id}, project_dir)


@mcp.tool()
def run_aaa_test(
    deploy_job_id: str,
    bench_job_id: str,
    prepare_job_id: str,
    scenario_id: str,
    pi_package: str | None = None,
    pi_launch_file: str | None = None,
    pi_launch_arguments: list[str] | None = None,
    project_dir: str | None = None,
) -> dict[str, str]:
    """Run an Atlas scenario with the bench-checked launch and fresh operator approval.

    Optional Pi launch inputs must match the bench check when supplied.
    """

    return start_job(
        "flight",
        {
            "deploy_job_id": deploy_job_id,
            "bench_job_id": bench_job_id,
            "prepare_job_id": prepare_job_id,
            "scenario_id": scenario_id,
            "pi_package": pi_package,
            "pi_launch_file": pi_launch_file,
            "pi_launch_arguments": pi_launch_arguments,
        }, project_dir,
    )


@mcp.tool()
def aaa_status(job_id: str, project_dir: str | None = None) -> dict[str, object]:
    """Return a deployment, preparation, or flight job's current evidence."""

    return read_job(job_id, Settings.from_env(project_dir))


if __name__ == "__main__":
    mcp.run()
