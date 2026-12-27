"""Run Athena tools in-process when the caller's image already provides ROS, Gazebo, and PX4."""

import json
from pathlib import Path
from threading import Event

import anyio
import pytest
from mcp.server.mcpserver.exceptions import ToolError

from athena_ros2 import server
from athena_ros2.aaa import server as aaa_server
from athena_ros2.paths import ATLAS_BRINGUP, SIM_BRINGUP
from athena_ros2.simulation.jobs import publish_status


def _register(monkeypatch, calls):
    registered = []
    monkeypatch.setattr(server.mcp, "add_tool", lambda tool, **_: registered.append(tool))

    def local_probe(value: str = "probe") -> dict[str, object]:
        calls.append(value)
        return {"value": value}

    server.development_tool(local_probe)
    monkeypatch.delitem(server.WORKER_TOOLS, "local_probe")
    monkeypatch.setitem(server.WORKER_TOOLS, "local_probe", local_probe)
    return registered[0]


def test_local_runtime_calls_the_tool_without_a_development_container(monkeypatch, tmp_path):
    monkeypatch.setenv("ATHENA_LOCAL_RUNTIME", "1")
    monkeypatch.setenv("ATHENA_WORKSPACE", str(tmp_path / "stale"))
    monkeypatch.setattr(server, "CONTAINER_WORKSPACE", tmp_path)
    monkeypatch.setattr(server, "DevelopmentContainer", pytest.fail)
    calls = []
    tool = _register(monkeypatch, calls)

    assert anyio.run(lambda: tool(value="x", project_dir=str(tmp_path))) == {"value": "x"}
    assert calls == ["x"]
    assert server.runtimes == {}


def test_local_runtime_requires_the_container_workspace_path(monkeypatch, tmp_path):
    monkeypatch.setenv("ATHENA_LOCAL_RUNTIME", "1")
    calls = []
    tool = _register(monkeypatch, calls)

    with pytest.raises(ToolError, match="ValueError: ATHENA_LOCAL_RUNTIME"):
        anyio.run(lambda: tool(project_dir=str(tmp_path)))
    assert calls == []


def test_tool_errors_reach_the_agent_with_their_message(monkeypatch):
    monkeypatch.delenv("ATHENA_LOCAL_RUNTIME", raising=False)
    tool = _register(monkeypatch, [])

    with pytest.raises(ToolError, match="ValueError: The Athena workspace must be an absolute host path"):
        anyio.run(lambda: tool(project_dir="relative"))


def test_dev_exec_can_import_bundled_sim_bringup(monkeypatch):
    monkeypatch.setenv("PYTHONPATH", "/home/ws/extra")
    environment = server.dev_exec_environment()
    assert environment["PYTHONPATH"].split(server.os.pathsep) == [
        "/home/ws/extra", str(SIM_BRINGUP), str(ATLAS_BRINGUP),
    ]
    assert (SIM_BRINGUP / "sim_bringup" / "checks.py").is_file()


def test_simulation_tools_use_the_simulation_server_and_icon():
    dev_tools = {tool.name for tool in anyio.run(server.mcp.list_tools)}
    sim_tools = {tool.name: tool.icons for tool in anyio.run(server.simulation_mcp.list_tools)}

    assert "dev_exec" in dev_tools
    assert dev_tools.isdisjoint(sim_tools)
    assert sim_tools.keys() == {"build_world", "run_simulation_test", "sim_exec", "simulation_status"}
    assert server.simulation_mcp.name == "athena-simulation"
    assert server.simulation_mcp.icons == server.SIMULATION_ICONS
    assert all(icons == server.simulation_mcp.icons for icons in sim_tools.values())


def test_workspace_scoped_mcp_tools_require_project_dir(monkeypatch, tmp_path):
    monkeypatch.setenv("ATHENA_WORKSPACE", str(tmp_path))
    for mcp in (server.mcp, server.simulation_mcp, aaa_server.mcp):
        for tool in anyio.run(mcp.list_tools):
            if tool.name != "confirm_ground_setup":
                assert "project_dir" in tool.input_schema["required"], tool.name

    with pytest.raises(ToolError, match="project_dir"):
        anyio.run(server.simulation_mcp.call_tool, "simulation_status", {"job_id": "example"})


def test_simulation_tool_startup_timeout_leaves_an_evaluation(monkeypatch, tmp_path):
    monkeypatch.delenv("ATHENA_LOCAL_RUNTIME", raising=False)
    monkeypatch.setattr(server, "runtimes", {})

    def fail_to_start(**_):
        raise TimeoutError("Simulation container startup expired")

    monkeypatch.setattr(server, "DevelopmentContainer", fail_to_start)
    with pytest.raises(ToolError, match="startup expired"):
        anyio.run(
            server.simulation_mcp.call_tool,
            "run_simulation_test",
            {"world_sdf": "test.sdf", "spawn_pose": {"x_m": 0, "y_m": 0, "z_m": 0},
             "test_argv": ["true"], "background": False, "project_dir": str(tmp_path)},
        )
    log = next(tmp_path.glob("agent/evaluation/*/events.jsonl"))
    events = [json.loads(line) for line in log.read_text().splitlines()]
    assert events[-1]["outcome"] == "timeout"
    assert "simulation" in events[-1]["phase_seconds"]
    assert all(row["event"] != "artifact" for row in events)


def test_simulation_defaults_follow_tool_and_workspace_precedence(monkeypatch, tmp_path):
    monkeypatch.setenv("ATHENA_LOCAL_RUNTIME", "1")
    monkeypatch.setattr(server, "CONTAINER_WORKSPACE", tmp_path)
    config = tmp_path / "athena.toml"
    config.write_text('[simulation]\ndrone_model = "dev_drone"\nheaded = false\nbackground = false\ntimeout_seconds = 90\n')
    received = []

    def simulate(**arguments):
        received.append((arguments["drone_model"], arguments["headed"], arguments["timeout_seconds"]))
        return {"test_exit_code": 0}

    monkeypatch.setitem(server.WORKER_TOOLS, "run_simulation_test", simulate)

    def run(**overrides):
        result = anyio.run(server.simulation_mcp.call_tool, "run_simulation_test", {
            "project_dir": str(tmp_path), "world_sdf": "test.sdf", "test_argv": ["true"],
            "spawn_pose": {"x_m": 0, "y_m": 0, "z_m": 0}, **overrides,
        })
        assert result.structured_content == {"test_exit_code": 0}

    run()
    assert received[-1] == ("dev_drone", False, 90)

    monkeypatch.setenv("ATHENA_SIMULATION_DRONE_MODEL", "x500")
    monkeypatch.setenv("ATHENA_SIMULATION_HEADED", "1")
    monkeypatch.setenv("ATHENA_SIMULATION_TIMEOUT_SECONDS", "120")
    monkeypatch.setenv("ATHENA_SIMULATION_BACKGROUND", "true")
    run()
    assert received[-1] == ("dev_drone", False, 90)

    config.write_text('[simulation]\ndrone_model = "dev_drone"\nheaded = true\nbackground = true\ntimeout_seconds = 90\n')
    run(drone_model="x500", headed=False, timeout_seconds=45, background=False)
    assert received[-1] == ("x500", False, 45)


def test_background_simulation_reports_progress_and_final_result(monkeypatch, tmp_path):
    monkeypatch.setenv("ATHENA_LOCAL_RUNTIME", "1")
    monkeypatch.setattr(server, "CONTAINER_WORKSPACE", tmp_path)
    (tmp_path / "athena.toml").write_text("[simulation]\nbackground = true\n")
    release = Event()

    def simulate(run_id, **_arguments):
        folder = tmp_path / "agent/athena/simulation" / run_id
        publish_status(folder, "dependency_build")
        assert release.wait(10)
        publish_status(folder, "viewer")
        publish_status(folder, "test")
        result = {"run_id": run_id, "test_exit_code": 0}
        (folder / "result.json").write_text(json.dumps(result))
        return result

    monkeypatch.setitem(server.WORKER_TOOLS, "run_simulation_test", simulate)

    async def exercise():
        async def call(name, arguments):
            result = await server.simulation_mcp.call_tool(name, {**arguments, "project_dir": str(tmp_path)})
            assert not result.is_error
            return result.structured_content

        first = await call("run_simulation_test", {
            "world_sdf": "test.sdf", "spawn_pose": {"x_m": 0, "y_m": 0, "z_m": 0},
            "test_argv": ["true"],
        })
        assert first["state"] == "queued"
        job_id = first["job_id"]
        revision = first["revision"]
        try:
            with anyio.fail_after(5):
                while True:
                    status = await call("simulation_status", {
                        "job_id": job_id, "wait_seconds": 1, "after_revision": revision,
                    })
                    revision = status["revision"]
                    if status["phase"] == "dependency_build":
                        break
            assert status["state"] == "running"
        finally:
            release.set()
        with anyio.fail_after(5):
            while status["state"] == "running":
                status = await call("simulation_status", {
                    "job_id": job_id, "wait_seconds": 1, "after_revision": status["revision"],
                })
        assert status["state"] == "succeeded"
        assert status["result"] == {"run_id": job_id, "test_exit_code": 0}
        assert Path(status["result_path"]).is_file()
        history = [row["phase"] for row in status["phase_history"]]
        assert history == ["queued", "runtime_setup", "dependency_build", "viewer", "test", "complete"]

    anyio.run(exercise)
