"""Exercise desktop discovery and the idle timer without starting Docker."""

import socket
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Event
from types import SimpleNamespace
from unittest.mock import Mock

import development_container as development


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
