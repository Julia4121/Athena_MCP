"""Run Athena tools in-process when the caller's image already provides ROS, Gazebo, and PX4."""

import anyio
import pytest

import server
from mcp.server.mcpserver.exceptions import ToolError


def _register(monkeypatch, calls):
    registered = []
    monkeypatch.setattr(server.mcp, "add_tool", registered.append)

    def local_probe(workspace_path: str = "/home/ws", project_dir: str | None = None) -> dict[str, object]:
        calls.append(workspace_path)
        return {"workspace_path": workspace_path}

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

    assert anyio.run(lambda: tool(workspace_path="/home/ws")) == {"workspace_path": "/home/ws"}
    assert calls == ["/home/ws"]
    assert server.runtimes == {}


def test_local_runtime_requires_the_container_workspace_path(monkeypatch, tmp_path):
    monkeypatch.setenv("ATHENA_LOCAL_RUNTIME", "1")
    monkeypatch.setenv("ATHENA_WORKSPACE", str(tmp_path))
    calls = []
    tool = _register(monkeypatch, calls)

    with pytest.raises(ToolError, match="ValueError: ATHENA_LOCAL_RUNTIME"):
        anyio.run(lambda: tool(workspace_path="/home/ws"))
    assert calls == []


def test_tool_errors_reach_the_agent_with_their_message(monkeypatch, tmp_path):
    monkeypatch.delenv("ATHENA_LOCAL_RUNTIME", raising=False)
    monkeypatch.setenv("ATHENA_WORKSPACE", str(tmp_path))
    tool = _register(monkeypatch, [])

    with pytest.raises(ToolError, match="workspace_path is /home/ws inside the container"):
        anyio.run(lambda: tool(workspace_path=str(tmp_path)))


def test_dev_exec_can_import_bundled_sim_bringup(monkeypatch):
    monkeypatch.setenv("PYTHONPATH", "/home/ws/extra")
    environment = server.dev_exec_environment()
    assert environment["PYTHONPATH"].split(server.os.pathsep) == ["/home/ws/extra", str(server.BUNDLED_SCAFFOLD)]
    assert (server.BUNDLED_SCAFFOLD / "sim_bringup" / "checks.py").is_file()
