"""Process-group shutdown and log tails shared by the Athena tools."""

from __future__ import annotations

import os
import signal
import subprocess
import time
from contextlib import suppress
from pathlib import Path


def _signal_group(pgid: int, signal_number: int) -> None:
    try:
        os.killpg(pgid, signal_number)
    except ProcessLookupError:
        pass


def stop_group(process: subprocess.Popen, *, grace: float = 8.0) -> int:
    """Stop a process started with start_new_session=True, with every process in its group.

    The group can outlive its leader (for example, a crashed launch process),
    so the whole group gets SIGTERM, then SIGKILL after the grace period.
    """

    _signal_group(process.pid, signal.SIGTERM)
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline:
        process.poll()  # Reap the leader, which can exit before its children.
        if not _group_active(process.pid):
            return process.wait()
        time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))
    if _group_active(process.pid):
        _signal_group(process.pid, signal.SIGKILL)
    process.wait()
    _wait_for_groups([process.pid], 2)
    return process.returncode


def _group_active(pgid: int) -> bool:
    """Check Linux process-group membership, excluding zombies."""

    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    for path in Path("/proc").glob("[0-9]*/stat"):
        with suppress(FileNotFoundError, ProcessLookupError, PermissionError):
            fields = path.read_text(errors="replace").rpartition(")")[2].split(maxsplit=3)
            if len(fields) >= 3 and fields[0] != "Z" and fields[2] == str(pgid):
                return True
    return False


def _wait_for_groups(groups: list[int], grace: float) -> None:
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline and any(_group_active(group) for group in groups):
        time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))


def _pid_active(pid: int) -> bool:
    """Whether a process exists and is not a zombie."""

    try:
        raw = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8")
    except (FileNotFoundError, ProcessLookupError):
        return False
    return raw.rsplit(")", 1)[1].split()[0] != "Z"


def _active(pid: int) -> bool:
    # A recorded PID need not lead a group (a ros2 launch Node shares the launch's group).
    return _group_active(pid) or _pid_active(pid)


def _signal(pid: int, signal_number: int) -> None:
    _signal_group(pid, signal_number)
    with suppress(ProcessLookupError):
        os.kill(pid, signal_number)


def stop_groups(pids: dict[str, int], *, grace: float = 5.0) -> dict[str, bool]:
    """Stop groups started elsewhere and report which groups or processes remain active."""

    for pid in pids.values():
        _signal(pid, signal.SIGTERM)
    _wait_until_stopped(list(pids.values()), grace)
    for pid in pids.values():
        if _active(pid):
            _signal(pid, signal.SIGKILL)
    _wait_until_stopped(list(pids.values()), 2)
    return {name: _active(pid) for name, pid in pids.items()}


def _wait_until_stopped(pids: list[int], grace: float) -> None:
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline and any(_active(pid) for pid in pids):
        time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))


def tail(path: Path, limit: int = 4000) -> str:
    """Return about the last limit bytes of a log file, or an empty string."""

    if not path.is_file():
        return ""
    with path.open("rb") as stream:
        stream.seek(max(0, path.stat().st_size - limit))
        return stream.read().decode(errors="replace")
