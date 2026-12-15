"""Exercise desktop discovery and the idle timer without starting Docker."""

import socket
from concurrent.futures import ThreadPoolExecutor
from os import path
from pathlib import Path
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from athena_ros2 import development_container as development
from athena_ros2.workspace import CONTAINER_WORKSPACE, PX4_MSGS_TREES, git


def test_background_process_gets_display_from_desktop_session(monkeypatch, tmp_path):
    monkeypatch.delenv("DISPLAY", raising=False)
    monkeypatch.delenv("XAUTHORITY", raising=False)
    monkeypatch.delenv("XDG_RUNTIME_DIR", raising=False)
    monkeypatch.setattr(development, "X11_SOCKETS", tmp_path)
    run = Mock(return_value=SimpleNamespace(stdout="DISPLAY=:7\nXAUTHORITY=/run/user/x11-auth\n"))
    monkeypatch.setattr(development.subprocess, "run", run)

    with socket.socket(socket.AF_UNIX) as server:
        server.bind(str(tmp_path / "X7"))
        assert development._desktop_display() == (":7", "/run/user/x11-auth")

    assert run.call_args.args[0] == ["systemctl", "--user", "show-environment"]
    assert run.call_args.kwargs["env"]["XDG_RUNTIME_DIR"] == f"/run/user/{development.os.getuid()}"


def test_container_mounts_private_display_cookie_and_cleans_it_up(monkeypatch, tmp_path):
    runtime = development.DevelopmentContainer(workspace=tmp_path)
    monkeypatch.setattr(development, "_desktop_display", lambda: (":7", "/run/user/x11-auth"))
    run = Mock(side_effect=[SimpleNamespace(stdout=b"0100 abcdef\n"), None])
    monkeypatch.setattr(development.subprocess, "run", run)

    try:
        options = runtime._display_options()
        source, target, mode = options[-1].split(":")
        cookie = Path(source)
        assert "DISPLAY=:7" in options
        assert f"XAUTHORITY={target}" in options
        assert mode == "ro"
        assert cookie.stat().st_mode & 0o777 == 0o600
        assert run.call_args.kwargs["input"] == b"ffff abcdef\n"
    finally:
        runtime.close()
    assert not cookie.exists()


def test_only_the_current_idle_timer_can_stop_the_container(monkeypatch, tmp_path):
    runtime = development.DevelopmentContainer(workspace=tmp_path)
    start, stop = Mock(), Mock()
    monkeypatch.setattr(runtime, "_start", start)
    monkeypatch.setattr(runtime, "_stop", stop)
    monkeypatch.setattr(runtime, "_call_worker", lambda *_args: {})
    timers = []

    def timer(_seconds, expire, *, args):
        alarm = Mock()
        alarm.fire = lambda: expire(*args)
        timers.append(alarm)
        return alarm

    monkeypatch.setattr(development.threading, "Timer", timer)
    start.assert_not_called()
    assert runtime.call("dev_exec", {}) == {}
    assert runtime.call("dev_exec", {}) == {}
    timers[0].cancel.assert_called_once()
    timers[0].fire()
    stop.assert_not_called()
    timers[1].fire()
    stop.assert_called_once()


def test_closing_the_session_waits_for_the_active_tool(monkeypatch, tmp_path):
    runtime = development.DevelopmentContainer(workspace=tmp_path)
    stop = Mock()
    started, done = Event(), Event()
    monkeypatch.setattr(runtime, "_start", Mock())
    monkeypatch.setattr(runtime, "_stop", stop)

    def run(*_args, **_kwargs):
        started.set()
        assert done.wait(5)
        return {}

    monkeypatch.setattr(runtime, "_call_worker", run)
    with ThreadPoolExecutor() as executor:
        job = executor.submit(runtime.call, "dev_exec", {})
        assert started.wait(5)
        runtime.close()
        stop.assert_not_called()
        done.set()
        assert job.result(timeout=5) == {}
    stop.assert_called_once()


def test_an_aaa_replay_stages_the_vicon_bridge(monkeypatch, tmp_path):
    runtime = development.DevelopmentContainer(workspace=tmp_path)
    for name in ("_start", "_stop"):
        monkeypatch.setattr(runtime, name, Mock())
    monkeypatch.setattr(runtime, "_call_worker", lambda *_args: {})
    monkeypatch.setattr(runtime, "_px4_msgs_cache", lambda: None)
    stage = Mock()
    monkeypatch.setattr(development, "stage_dependencies", stage)
    runtime.call("run_simulation_test", {})
    runtime.call("run_simulation_test", {"aaa_scenario_id": "hover"})
    assert [recorded.args[2] for recorded in stage.call_args_list] == ["px4", "vicon"]
    runtime.close()


@pytest.mark.parametrize("px4_ready", [True, False])
def test_first_simulation_saves_a_verified_px4_msgs_build(monkeypatch, tmp_path, px4_ready):
    workspace = tmp_path / "workspace"
    cache = tmp_path / "px4-cache"
    runtime = development.DevelopmentContainer(workspace=workspace)
    monkeypatch.setattr(runtime, "_px4_msgs_cache", lambda: cache)
    monkeypatch.setattr(runtime, "_start", Mock())
    monkeypatch.setattr(development, "stage_dependencies", Mock())

    def simulate(*_args):
        for tree in PX4_MSGS_TREES:
            (workspace / tree).mkdir(parents=True, exist_ok=True)
        package = workspace / "install/px4_msgs/share/px4_msgs/package.xml"
        package.parent.mkdir(parents=True)
        package.write_text("<package><name>px4_msgs</name></package>")
        # A later scenario failure can still leave a verified build to cache.
        return {"px4_msgs_ready": px4_ready, "test_exit_code": 1}

    monkeypatch.setattr(runtime, "_call_worker", simulate)
    try:
        runtime.call("run_simulation_test", {})
    finally:
        runtime.close()
    assert cache.is_dir() is px4_ready


@pytest.mark.parametrize("relative_pointer", [True, False])
def test_nested_worktree_mounts_include_its_index_and_shared_refs(tmp_path, relative_pointer):
    primary = tmp_path / "primary"
    primary.mkdir()
    git(primary, "init", "--quiet")
    git(primary, "-c", "user.name=Athena Test", "-c", "user.email=test@example.invalid", "commit", "--allow-empty", "-qm", "Fixture")
    workspace = tmp_path / "workspace"
    feature = workspace / "src/feature"
    feature.parent.mkdir(parents=True)
    git(primary, "worktree", "add", "--quiet", "--detach", str(feature))
    git_dir = Path(git(feature, "rev-parse", "--absolute-git-dir"))
    common_dir = primary / ".git"
    git_target, common_target = git_dir, common_dir
    if relative_pointer:
        relative = path.relpath(git_dir, feature)
        (feature / ".git").write_text(f"gitdir: {relative}\n")
        git_target = Path(path.normpath(CONTAINER_WORKSPACE / "src/feature" / relative))
        common_target = git_target.parent.parent
    runtime = development.DevelopmentContainer(workspace=workspace)
    assert runtime._source_mounts("/home/ws/src/feature") == {(git_dir, git_target), (common_dir, common_target)}
    assert runtime._source_mounts(None) == set()


def test_container_waits_to_add_worktree_mounts_until_active_tools_finish(monkeypatch, tmp_path):
    platform = tmp_path / "platform"
    shell = platform / "containers/development/dev_shell.sh"
    shell.parent.mkdir(parents=True)
    shell.touch()
    runtime = development.DevelopmentContainer(platform=platform, workspace=tmp_path / "workspace")
    git_dir = tmp_path / ".git-common"
    first = Mock(poll=Mock(return_value=None))
    second = Mock(poll=Mock(return_value=None))
    launch = Mock(side_effect=[first, second])
    monkeypatch.setattr(development, "subprocess", SimpleNamespace(
        Popen=launch, PIPE=-1, DEVNULL=-3, run=Mock(return_value=SimpleNamespace(returncode=0, stdout="true\n")),
    ))
    monkeypatch.setattr(runtime, "_display_options", lambda: [])
    monkeypatch.setattr(runtime, "_px4_msgs_cache", lambda: None)
    monkeypatch.setattr(development, "stage_dependencies", Mock())
    monkeypatch.setattr(runtime, "_source_mounts", lambda source: {(git_dir, git_dir)} if source else set())

    started, waiting, release = Event(), Event(), Event()
    wait = runtime._lock.wait

    def observe_wait(*args, **kwargs):
        waiting.set()
        return wait(*args, **kwargs)

    def worker(tool, _arguments):
        if tool == "dev_exec":
            started.set()
            assert release.wait(5)
        return {"tool": tool}

    monkeypatch.setattr(runtime._lock, "wait", observe_wait)
    monkeypatch.setattr(runtime, "_call_worker", worker)
    try:
        with ThreadPoolExecutor() as executor:
            active = executor.submit(runtime.call, "dev_exec", {})
            try:
                assert started.wait(5)
                replay = executor.submit(runtime.call, "run_simulation_test", {"source_repository_path": "/home/ws/src/feature"})
                assert waiting.wait(5)
                first.stdin.close.assert_not_called()
                assert launch.call_count == 1
            finally:
                release.set()
            assert active.result(timeout=5) == {"tool": "dev_exec"}
            assert replay.result(timeout=5) == {"tool": "run_simulation_test"}
        first.stdin.close.assert_called_once()
        assert launch.call_count == 2
        assert f"{git_dir}:{git_dir}:ro" in launch.call_args.args[0]
        runtime.call("run_simulation_test", {"source_repository_path": "/home/ws/src/feature"})
        assert launch.call_count == 2
    finally:
        runtime.close()
