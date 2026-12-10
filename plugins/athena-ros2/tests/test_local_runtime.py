"""Run Athena tools in-process when the caller's image already provides ROS, Gazebo, and PX4."""

import anyio
import pytest
from mcp.server.mcpserver.exceptions import ToolError

import server


def _register(monkeypatch, calls):
    registered = []
    monkeypatch.setattr(server.mcp, "add_tool", registered.append)

    def local_probe(value: str = "probe", project_dir: str | None = None) -> dict[str, object]:
        calls.append(value)
        return {"value": value}

    server.development_tool(local_probe)
    monkeypatch.delitem(server.WORKER_TOOLS, "local_probe")
    monkeypatch.setitem(server.WORKER_TOOLS, "local_probe", local_probe)
    return registered[0]


def test_local_runtime_calls_the_tool_without_a_development_container(monkeypatch, tmp_path):
    monkeypatch.setenv("ATHENA_LOCAL_RUNTIME", "1")
    monkeypatch.setenv("ATHENA_WORKSPACE", str(tmp_path))
    monkeypatch.setattr(server, "CONTAINER_WORKSPACE", tmp_path)
    monkeypatch.setattr(server, "DevelopmentContainer", pytest.fail)
    calls = []
    tool = _register(monkeypatch, calls)

    assert anyio.run(lambda: tool(value="x")) == {"value": "x"}
    assert calls == ["x"]
    assert server.runtimes == {}


def test_local_runtime_requires_the_container_workspace_path(monkeypatch, tmp_path):
    monkeypatch.setenv("ATHENA_LOCAL_RUNTIME", "1")
    monkeypatch.setenv("ATHENA_WORKSPACE", str(tmp_path))
    calls = []
    tool = _register(monkeypatch, calls)

    with pytest.raises(ToolError, match="ValueError: ATHENA_LOCAL_RUNTIME"):
        anyio.run(tool)
    assert calls == []


def test_tool_errors_reach_the_agent_with_their_message(monkeypatch):
    monkeypatch.delenv("ATHENA_LOCAL_RUNTIME", raising=False)
    monkeypatch.delenv("ATHENA_WORKSPACE", raising=False)
    tool = _register(monkeypatch, [])

    with pytest.raises(ToolError, match="ValueError: Pass the Codex launch folder as project_dir"):
        anyio.run(tool)


def test_dev_exec_can_import_bundled_sim_bringup(monkeypatch):
    monkeypatch.setenv("PYTHONPATH", "/home/ws/extra")
    environment = server.dev_exec_environment()
    assert environment["PYTHONPATH"].split(server.os.pathsep) == [
        "/home/ws/extra", str(server.BUNDLED_SCAFFOLD), str(server.BUNDLED_SCAFFOLD.parent / "atlas_bringup"),
    ]
    assert (server.BUNDLED_SCAFFOLD / "sim_bringup" / "checks.py").is_file()
