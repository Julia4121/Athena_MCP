"""The bench observation window starts after the arming watch is ready."""

import os

import pytest

from athena_ros2.aaa import bench_probe


@pytest.mark.parametrize("start_watch", [False, True])
def test_default_bench_check_waits_for_supervisor_status(monkeypatch, tmp_path, start_watch):
    ready = tmp_path / "ready.flag"
    elapsed = 0

    def spin_once(_node, *, timeout_sec):
        nonlocal elapsed
        elapsed += 1
        if start_watch and elapsed == 2:
            ready.touch()

    monkeypatch.setattr(bench_probe.time, "monotonic", lambda: elapsed)
    monkeypatch.setattr(bench_probe.rclpy, "spin_once", spin_once)
    result = bench_probe.probe(None, {}, {}, os.getpid(), 10, 1, str(ready))
    assert result["ready"] is start_watch
    assert result["supervisor_ready"] is start_watch
    assert elapsed == (3 if start_watch else 10)
