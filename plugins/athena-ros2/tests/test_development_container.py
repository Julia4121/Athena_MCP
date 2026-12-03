"""Exercise the session idle timer without starting Docker."""

from concurrent.futures import ThreadPoolExecutor
from subprocess import CompletedProcess
from threading import Event
from unittest.mock import Mock

import development_container as development


def test_only_the_current_idle_timer_can_stop_the_container(monkeypatch, tmp_path):
    runtime = development.DevelopmentContainer(workspace=tmp_path)
    start, stop = Mock(), Mock()
    monkeypatch.setattr(runtime, "_start", start)
    monkeypatch.setattr(runtime, "_stop", stop)
    monkeypatch.setattr(development.subprocess, "run", lambda *_args, **_kwargs: CompletedProcess([], 0, "{}"))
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
        return CompletedProcess([], 0, "{}")

    monkeypatch.setattr(development.subprocess, "run", run)
    with ThreadPoolExecutor() as executor:
        job = executor.submit(runtime.call, "dev_exec", {})
        assert started.wait(5)
        runtime.close()
        stop.assert_not_called()
        done.set()
        assert job.result(timeout=5) == {}
    stop.assert_called_once()
