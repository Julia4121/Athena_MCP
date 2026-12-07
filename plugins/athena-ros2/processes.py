"""Process-group shutdown and log tails shared by the Athena tools."""

from __future__ import annotations

import os
import signal
import subprocess
import time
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
    try:
        return process.wait(timeout=grace)
    except subprocess.TimeoutExpired:
        _signal_group(process.pid, signal.SIGKILL)
        return process.wait()


def pid_active(pid: int) -> bool:
    """Whether a process exists and is not a zombie."""

    try:
        raw = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8")
    except (FileNotFoundError, ProcessLookupError):
        return False
    return raw.rsplit(")", 1)[1].split()[0] != "Z"


def stop_groups(pids: dict[str, int], *, grace: float = 5.0) -> dict[str, bool]:
    """Stop process groups that this process did not start; return which leaders remain."""

    for pid in pids.values():
        _signal_group(pid, signal.SIGTERM)
    deadline = time.monotonic() + grace
    while time.monotonic() < deadline and any(pid_active(pid) for pid in pids.values()):
        time.sleep(0.1)
    for pid in pids.values():
        if pid_active(pid):
            _signal_group(pid, signal.SIGKILL)
    return {name: pid_active(pid) for name, pid in pids.items()}


def tail(path: Path, limit: int = 4000) -> str:
    """Return about the last limit bytes of a log file, or an empty string."""

    if not path.is_file():
        return ""
    with path.open("rb") as stream:
        stream.seek(max(0, path.stat().st_size - limit))
        return stream.read().decode(errors="replace")
