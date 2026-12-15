"""Reap process groups even when their launch leader exits first."""

import os
import signal
import subprocess
import sys

import pytest

from athena_ros2.processes import _group_active, stop_group, stop_groups


@pytest.mark.parametrize("owned", [True, False])
def test_cleanup_stops_a_descendant_after_the_leader_exits(tmp_path, owned):
    ready = tmp_path / "ready"
    descendant = """
import pathlib, signal, sys, time
signal.signal(signal.SIGTERM, signal.SIG_IGN)
pathlib.Path(sys.argv[1]).touch()
time.sleep(30)
"""
    leader = """
import pathlib, subprocess, sys, time
subprocess.Popen([sys.executable, '-c', sys.argv[1], sys.argv[2]])
while not pathlib.Path(sys.argv[2]).exists():
    time.sleep(0.01)
"""
    process = subprocess.Popen([sys.executable, "-c", leader, descendant, str(ready)], start_new_session=True)
    try:
        assert process.wait(timeout=5) == 0
        assert _group_active(process.pid)
        if owned:
            assert stop_group(process, grace=0.1) == 0
        else:
            assert stop_groups({"launch": process.pid}, grace=0.1) == {"launch": False}
        assert not _group_active(process.pid)
    finally:
        if _group_active(process.pid):
            os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=5)
