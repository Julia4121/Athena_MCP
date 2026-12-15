"""Run a feature's launch during an Athena test and kill it when Atlas takes over.

The feature publishes to PX4's ``/fmu/in/*`` topics itself, exactly as when it
flies without Athena. Atlas only watches. To take over, Atlas must stop the
feature, so Athena starts the feature through this script::

    python3 feature_supervisor.py -- ros2 launch <package> <launch file> [arguments]

The script starts the command in its own process group and listens on
``/atlas/feature/supervisor``:

- ``run``: Atlas's heartbeat (5 Hz). The first one arms the watchdog.
- ``stop:<reason>``: Atlas takes over; the whole process group is killed.
- ``release``: Atlas's flight session closed cleanly; the watchdog disarms
  until the next ``run``.

While the watchdog is armed, a heartbeat gap longer than ``--watchdog-seconds``
kills the feature too: without Atlas nothing can take over from it.

With ``--kill-on-arm`` (the grounded Pi check, where no Atlas runs) the script
also watches PX4's ``vehicle_status`` and kills the feature as soon as PX4
reports armed, or if status is absent for more than ``STATUS_TIMEOUT_SECONDS``.

``--kill-on-arm-without-atlas`` (AAA flights and their Gazebo replays) watches
arming the same way, but only while no Atlas session is attached: from the
start until Atlas's first heartbeat, and again after ``release``. Atlas's
session starts before the runner asks the pilot to arm, and from then on
Atlas's guard judges the feature's commands; before that, a feature's forced
arm would skip PX4's SH arm authorization unseen.

The script needs only Python, rclpy and std_msgs (and px4_msgs with
either arming option), so Athena copies it to the Pi for each AAA run; the
deployed feature never depends on it. SIGINT or
SIGTERM stops the feature gracefully (SIGKILL after ten seconds), and if this
script dies, the kernel sends the launch SIGTERM.
"""

from __future__ import annotations

import argparse
import ctypes
import os
import signal
import subprocess
import sys
import threading
import time
from collections.abc import Sequence
from pathlib import Path

# Atlas's side of this protocol is in atlas_bringup/feature_guard.py
# (FEATURE_SUPERVISOR_TOPIC, SUPERVISOR_*); tests/test_feature_supervisor.py
# checks that both sides match. This script imports nothing from Atlas because
# it runs on the Pi without it.
SUPERVISOR_TOPIC = "/atlas/feature/supervisor"
HEARTBEAT = "run"
RELEASE = "release"
STOP_PREFIX = "stop:"
WATCHDOG_SECONDS = 1.0
STATUS_TIMEOUT_SECONDS = 5.0
# Arming watches: always (no Atlas at all) or only while no Atlas session is attached.
ARM_WATCH_ALWAYS = "always"
ARM_WATCH_WITHOUT_ATLAS = "without_atlas"
# The command-line flag that selects each arming watch.
ARM_WATCH_FLAGS = {ARM_WATCH_ALWAYS: "--kill-on-arm", ARM_WATCH_WITHOUT_ATLAS: "--kill-on-arm-without-atlas"}
# Log lines the AAA workflow looks for in the Pi launch log.
KILL_LOG_PREFIX = "feature_supervisor: Killing the feature: "
ARMED_REASON = "PX4 armed while the feature ran without Atlas"
GRACEFUL_STOP_SECONDS = 10.0
_PR_SET_PDEATHSIG = 1


def _die_with_parent() -> None:
    """Runs in the child before exec: SIGTERM the launch if this script dies."""

    try:
        ctypes.CDLL(None, use_errno=True).prctl(_PR_SET_PDEATHSIG, signal.SIGTERM)
    except (AttributeError, OSError):
        pass  # Not Linux; the parent still forwards signals.
    os.setsid()


class Supervisor:
    """The process group and the watchdog; ROS-free so tests can drive it."""

    def __init__(
        self, command: Sequence[str], *, watchdog_seconds: float = WATCHDOG_SECONDS, arm_watch: str | None = None,
        ready_file: Path | None = None,
    ) -> None:
        if not command:
            raise ValueError("feature_supervisor needs the command to run.")
        if arm_watch not in (None, ARM_WATCH_ALWAYS, ARM_WATCH_WITHOUT_ATLAS):
            raise ValueError(f"Unknown arming watch {arm_watch!r}")
        self.command = list(command)
        self.watchdog_seconds = watchdog_seconds
        self.arm_watch = arm_watch
        self.ready_file = ready_file
        # An Atlas session is attached from its first heartbeat until it releases the feature.
        self.attached = False
        self.process: subprocess.Popen[bytes] | None = None
        self.killed: str | None = None
        self.started_at: float | None = None
        self._last_status: float | None = None
        self._last_heartbeat: float | None = None
        self._lock = threading.Lock()

    def start(self) -> subprocess.Popen[bytes]:
        self.process = subprocess.Popen(self.command, preexec_fn=_die_with_parent)  # noqa: PLW1509
        self.started_at = time.monotonic()
        return self.process

    def vehicle_status(self, armed: bool) -> None:
        """PX4's arming state, watched only with an arming watch."""

        if self.arm_watch is None:
            return
        first_status = self._last_status is None
        if first_status:
            self._log(f"PX4 status received; the drone is {'armed' if armed else 'disarmed'}.")
        with self._lock:
            self._last_status = time.monotonic()
            watching = self.arm_watch == ARM_WATCH_ALWAYS or not self.attached
        if armed and watching:
            self.kill(ARMED_REASON)
        elif first_status and not armed and self.ready_file is not None:
            self.ready_file.touch()

    def check_status(self, now: float | None = None) -> None:
        """Without PX4's status the arming watch is blind, so the feature may not run."""

        if self.arm_watch is None or self.started_at is None:
            return
        now = time.monotonic() if now is None else now
        with self._lock:
            last_status = self._last_status
            watching = self.arm_watch == ARM_WATCH_ALWAYS or not self.attached
        if last_status is None and now - self.started_at > STATUS_TIMEOUT_SECONDS:
            self.kill(f"no PX4 vehicle_status within {STATUS_TIMEOUT_SECONDS:g} s, so arming cannot be watched")
        elif last_status is not None and watching and now - last_status > STATUS_TIMEOUT_SECONDS:
            self.kill(f"PX4 vehicle_status stopped for {now - last_status:.1f} s, so arming cannot be watched")

    def receive(self, text: str) -> None:
        text = text.strip()
        with self._lock:
            if text == HEARTBEAT:
                self._last_heartbeat = time.monotonic()
                if not self.attached:
                    self.attached = True
                    if self.arm_watch == ARM_WATCH_WITHOUT_ATLAS:
                        self._log("Atlas is attached; its guard judges the feature's arming from now on.")
            elif text == RELEASE:
                self._last_heartbeat = None
                self.attached = False
                self._log("Atlas released the feature; the watchdog is off until its next heartbeat.")
            elif text.startswith(STOP_PREFIX):
                self.kill(f"Atlas took over: {text.removeprefix(STOP_PREFIX).strip() or 'no reason given'}")

    def check_watchdog(self, now: float | None = None) -> None:
        with self._lock:
            last = self._last_heartbeat
            if last is None:
                return
            silence = (time.monotonic() if now is None else now) - last
            if silence > self.watchdog_seconds:
                self._last_heartbeat = None
                self.kill(f"Atlas's heartbeat stopped for {silence:.1f} s")

    def kill(self, reason: str) -> None:
        process = self.process
        if self.killed is not None or process is None or process.poll() is not None:
            return
        self.killed = reason
        print(KILL_LOG_PREFIX + reason, file=sys.stderr, flush=True)
        try:
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass

    def stop(self, signal_number: int = signal.SIGINT) -> None:
        """Stop the feature gracefully, as Ctrl-C would, then force it."""

        process = self.process
        if process is None:
            return
        deadline = time.monotonic() + GRACEFUL_STOP_SECONDS
        try:
            # Signal the group even when launch already exited: its children may still run.
            os.killpg(process.pid, signal_number)
            process.wait(timeout=GRACEFUL_STOP_SECONDS)
            # Launch can exit before its children finish handling the signal. Give them the rest of the grace.
            while time.monotonic() < deadline:
                os.killpg(process.pid, 0)  # Raises ProcessLookupError once the group is empty.
                time.sleep(0.05)
            os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            self.kill(f"it did not stop {GRACEFUL_STOP_SECONDS:g} s after signal {signal_number}")

    @staticmethod
    def _log(text: str) -> None:
        print(f"feature_supervisor: {text}", file=sys.stderr, flush=True)


def _arguments(argv: Sequence[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--watchdog-seconds", type=float, default=WATCHDOG_SECONDS)
    parser.add_argument("--ready-file", type=Path, help="mark the first disarmed PX4 status during a bench check")
    watch = parser.add_mutually_exclusive_group()
    watch.add_argument(
        ARM_WATCH_FLAGS[ARM_WATCH_ALWAYS], dest="arm_watch", action="store_const", const=ARM_WATCH_ALWAYS,
        help="kill the feature when PX4 arms; for checks that run without Atlas",
    )
    watch.add_argument(
        ARM_WATCH_FLAGS[ARM_WATCH_WITHOUT_ATLAS], dest="arm_watch", action="store_const",
        const=ARM_WATCH_WITHOUT_ATLAS,
        help="kill the feature when PX4 arms while no Atlas session is attached; for AAA flights and replays",
    )
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    if args.command[:1] == ["--"]:
        args.command = args.command[1:]
    if not args.command:
        parser.error("give the feature's command after --")
    if not args.watchdog_seconds > 0:
        parser.error("--watchdog-seconds must be positive")
    if args.ready_file is not None and args.arm_watch != ARM_WATCH_ALWAYS:
        parser.error("--ready-file requires --kill-on-arm")
    return args


def main(argv: Sequence[str] | None = None) -> int:
    args = _arguments(sys.argv[1:] if argv is None else argv)
    supervisor = Supervisor(
        args.command, watchdog_seconds=args.watchdog_seconds, arm_watch=args.arm_watch, ready_file=args.ready_file,
    )
    stopping = threading.Event()

    def on_signal(signal_number: int, _frame: object) -> None:
        stopping.set()
        threading.Thread(target=supervisor.stop, args=(signal_number,), daemon=True).start()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    process = supervisor.start()

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    # This script handles SIGINT and SIGTERM itself, to stop the feature first.
    rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("athena_feature_supervisor")
    qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(String, SUPERVISOR_TOPIC, lambda message: supervisor.receive(message.data), qos)
    if args.arm_watch is not None:
        from px4_msgs.msg import VehicleStatus

        version = getattr(VehicleStatus, "MESSAGE_VERSION", 0)
        status_topic = "/fmu/out/vehicle_status" + (f"_v{version}" if version else "")
        # Best effort matches PX4's telemetry publisher.
        status_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)

        def receive_status(message: VehicleStatus) -> None:
            state = message.arming_state
            if state in (VehicleStatus.ARMING_STATE_DISARMED, VehicleStatus.ARMING_STATE_ARMED):
                supervisor.vehicle_status(state == VehicleStatus.ARMING_STATE_ARMED)

        node.create_subscription(VehicleStatus, status_topic, receive_status, status_qos)
        Supervisor._log(
            f"Watching PX4 arming on {status_topic}; the feature is killed if PX4 arms"
            + (" while no Atlas session is attached." if args.arm_watch == ARM_WATCH_WITHOUT_ATLAS else ".")
        )
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while process.poll() is None:
            executor.spin_once(timeout_sec=0.05)
            supervisor.check_watchdog()
            supervisor.check_status()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
        supervisor.stop(signal.SIGTERM)
    code = process.wait()
    if supervisor.killed is not None:
        Supervisor._log(f"The feature was killed ({supervisor.killed}).")
        return 1
    if code < 0:
        return 0 if stopping.is_set() else 128 - code
    return code


if __name__ == "__main__":
    raise SystemExit(main())
