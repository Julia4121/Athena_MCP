"""The feature supervisor kills the feature's whole process group when Atlas takes over or falls silent."""

from __future__ import annotations

import signal
import sys
import time
from pathlib import Path

import pytest

from athena_ros2.processes import _pid_active
from ros_packages.atlas_bringup.atlas_bringup import feature_guard, px4_topics
from ros_packages.sim_bringup.sim_bringup import topics as sim_topics
from ros_packages.sim_bringup.sim_bringup.feature_supervisor import (
    ARM_WATCH_ALWAYS,
    ARM_WATCH_FLAGS,
    ARM_WATCH_WITHOUT_ATLAS,
    ARMED_REASON,
    HEARTBEAT,
    RELEASE,
    STATUS_TIMEOUT_SECONDS,
    STOP_PREFIX,
    SUPERVISOR_TOPIC,
    Supervisor,
    _arguments,
)


def test_protocol_matches_atlas() -> None:
    """The supervisor runs without Atlas, so it keeps its own copy of the protocol; both must agree."""

    assert SUPERVISOR_TOPIC == feature_guard.FEATURE_SUPERVISOR_TOPIC
    assert HEARTBEAT == feature_guard.SUPERVISOR_HEARTBEAT
    assert RELEASE == feature_guard.SUPERVISOR_RELEASE
    assert STOP_PREFIX == feature_guard.SUPERVISOR_STOP_PREFIX


def test_athena_tool_component_matches() -> None:
    """Atlas's guard recognises the commands sim_bringup's tools send by this component."""

    assert sim_topics.ATHENA_TOOL_COMPONENT_ID == px4_topics.ATHENA_TOOL_COMPONENT_ID

# A launch stand-in that starts a grandchild, as ros2 launch starts the feature's nodes.
FAMILY = (
    "import subprocess, sys, time; "
    "child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(60)']); "
    "open(sys.argv[1], 'w').write(str(child.pid)); time.sleep(60)"
)


def _start_family(tmp_path: Path, **options: object) -> tuple[Supervisor, int]:
    pid_file = tmp_path / "grandchild.pid"
    supervisor = Supervisor([sys.executable, "-c", FAMILY, str(pid_file)], **options)
    supervisor.start()
    deadline = time.monotonic() + 10
    while not (pid_file.is_file() and pid_file.read_text()) and time.monotonic() < deadline:
        time.sleep(0.02)
    return supervisor, int(pid_file.read_text())


def _assert_exited(pid: int) -> None:
    deadline = time.monotonic() + 5
    while (remaining := deadline - time.monotonic()) > 0:
        if not _pid_active(pid):
            return
        time.sleep(min(0.02, remaining))

    try:
        stat = Path(f"/proc/{pid}/stat").read_text(encoding="utf-8")
    except (FileNotFoundError, ProcessLookupError):
        return
    state, parent, group, *_ = stat.rsplit(")", 1)[1].split()
    if state != "Z":
        pytest.fail(f"Grandchild PID {pid} did not exit within 5 s (state={state}, PPID={parent}, PGID={group})")


def test_a_stop_from_atlas_kills_the_whole_feature(tmp_path):
    supervisor, grandchild = _start_family(tmp_path)
    supervisor.receive("stop:Atlas refused /fmu/in/vehicle_command")
    assert supervisor.process.wait(5) == -signal.SIGKILL
    _assert_exited(grandchild)
    assert supervisor.killed == "Atlas took over: Atlas refused /fmu/in/vehicle_command"


def test_heartbeat_silence_kills_the_feature_only_once_atlas_has_started(tmp_path):
    supervisor, grandchild = _start_family(tmp_path, watchdog_seconds=0.5)
    try:
        supervisor.check_watchdog(time.monotonic() + 60)  # No heartbeat yet: no watchdog.
        assert supervisor.process.poll() is None
        supervisor.receive("run")
        supervisor.check_watchdog()
        assert supervisor.process.poll() is None
        supervisor.check_watchdog(time.monotonic() + 1)
        assert supervisor.process.wait(5) == -signal.SIGKILL
        _assert_exited(grandchild)
        assert "heartbeat stopped" in supervisor.killed
    finally:
        supervisor.kill("test cleanup")


def test_a_released_feature_keeps_running_until_the_next_heartbeat(tmp_path):
    supervisor, _grandchild = _start_family(tmp_path, watchdog_seconds=0.5)
    try:
        supervisor.receive("run")
        supervisor.receive("release")
        supervisor.check_watchdog(time.monotonic() + 60)
        assert supervisor.process.poll() is None and supervisor.killed is None
    finally:
        supervisor.kill("test cleanup")


def test_a_graceful_stop_signals_the_group_and_reports_no_kill(tmp_path):
    supervisor, grandchild = _start_family(tmp_path)
    supervisor.stop(signal.SIGTERM)
    assert supervisor.process.poll() == -signal.SIGTERM
    _assert_exited(grandchild)
    assert supervisor.killed is None


def test_without_atlas_the_feature_is_killed_as_soon_as_px4_arms(tmp_path):
    supervisor, grandchild = _start_family(tmp_path, arm_watch=ARM_WATCH_ALWAYS)
    supervisor.vehicle_status(armed=False)
    assert supervisor.process.poll() is None
    supervisor.vehicle_status(armed=True)
    assert supervisor.process.wait(5) == -signal.SIGKILL
    _assert_exited(grandchild)
    assert supervisor.killed == ARMED_REASON


@pytest.mark.parametrize("armed", [False, True])
def test_bench_ready_file_requires_a_disarmed_status(tmp_path, armed):
    ready = tmp_path / "ready.flag"
    supervisor = Supervisor(["unused"], arm_watch=ARM_WATCH_ALWAYS, ready_file=ready)
    assert not ready.exists()
    supervisor.vehicle_status(armed=armed)
    assert ready.is_file() is not armed


def test_without_px4_status_the_arming_watch_is_blind_so_the_feature_is_killed(tmp_path):
    supervisor, grandchild = _start_family(tmp_path, arm_watch=ARM_WATCH_ALWAYS)
    supervisor.check_status(supervisor.started_at + STATUS_TIMEOUT_SECONDS / 2)
    assert supervisor.process.poll() is None
    supervisor.check_status(supervisor.started_at + STATUS_TIMEOUT_SECONDS + 1)
    assert supervisor.process.wait(5) == -signal.SIGKILL
    _assert_exited(grandchild)
    assert "no PX4 vehicle_status" in supervisor.killed


def test_in_a_flight_arming_is_watched_only_while_atlas_is_detached(tmp_path):
    supervisor, grandchild = _start_family(tmp_path, arm_watch=ARM_WATCH_WITHOUT_ATLAS)
    supervisor.vehicle_status(armed=False)
    supervisor.receive(HEARTBEAT)
    assert supervisor.attached
    supervisor.vehicle_status(armed=True)  # Atlas's session runs: its guard judges arming.
    assert supervisor.process.poll() is None and supervisor.killed is None
    supervisor.receive(RELEASE)
    supervisor.vehicle_status(armed=True)  # Still armed after Atlas left: nothing can take over.
    assert supervisor.process.wait(5) == -signal.SIGKILL
    _assert_exited(grandchild)
    assert supervisor.killed == ARMED_REASON


def test_the_bench_watch_requires_continuous_px4_status(tmp_path):
    supervisor, grandchild = _start_family(tmp_path, arm_watch=ARM_WATCH_ALWAYS)
    try:
        supervisor.vehicle_status(armed=False)
        last_status = time.monotonic()
        supervisor.check_status(last_status + STATUS_TIMEOUT_SECONDS / 2)
        assert supervisor.process.poll() is None
        supervisor.check_status(last_status + STATUS_TIMEOUT_SECONDS + 1)
        assert supervisor.process.wait(5) == -signal.SIGKILL
        _assert_exited(grandchild)
        assert "vehicle_status stopped" in supervisor.killed
    finally:
        supervisor.kill("test cleanup")


def test_in_a_flight_an_arm_before_atlas_attaches_kills_the_feature(tmp_path):
    supervisor, grandchild = _start_family(tmp_path, arm_watch=ARM_WATCH_WITHOUT_ATLAS)
    supervisor.vehicle_status(armed=True)
    assert supervisor.process.wait(5) == -signal.SIGKILL
    _assert_exited(grandchild)
    assert supervisor.killed == ARMED_REASON


def test_with_atlas_arming_is_atlas_business(tmp_path):
    supervisor, _grandchild = _start_family(tmp_path)
    try:
        supervisor.vehicle_status(armed=True)
        supervisor.check_status(time.monotonic() + 60)
        assert supervisor.process.poll() is None and supervisor.killed is None
    finally:
        supervisor.kill("test cleanup")


def test_arguments_take_the_command_after_the_separator():
    args = _arguments(["--watchdog-seconds", "2", "--", "ros2", "launch", "demo", "demo.launch.py", "--ros-args"])
    assert args.watchdog_seconds == 2 and args.command == ["ros2", "launch", "demo", "demo.launch.py", "--ros-args"]
    assert args.arm_watch is None
    for watch, flag in ARM_WATCH_FLAGS.items():
        assert _arguments([flag, "--", "ros2", "launch", "demo", "x"]).arm_watch == watch
    assert _arguments(["--kill-on-arm", "--", "ros2", "launch", "demo", "x"]).arm_watch == ARM_WATCH_ALWAYS
    without = _arguments(["--kill-on-arm-without-atlas", "--", "ros2", "launch", "demo", "x"])
    assert without.arm_watch == ARM_WATCH_WITHOUT_ATLAS
    with pytest.raises(SystemExit):
        _arguments(["--kill-on-arm", "--kill-on-arm-without-atlas", "--", "ros2"])
    with pytest.raises(SystemExit):
        _arguments(["--"])
