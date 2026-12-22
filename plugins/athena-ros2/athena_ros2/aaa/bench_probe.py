"""Read publisher readiness, message traffic, and CPU load on the Pi without relying on the ROS CLI daemon."""

import json
import os
import sys
import time
from itertools import pairwise
from pathlib import Path

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

# Best effort and volatile match every publisher, reliable or not, without asking for history.
TRAFFIC_QOS = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)


def publishers(node, expected: dict[str, str | None]) -> dict[str, dict[str, str]]:
    observed = {}
    for topic, expected_node in expected.items():
        endpoints = {}
        for info in node.get_publishers_info_by_topic(topic):
            name = f"{info.node_namespace.rstrip('/')}/{info.node_name}"
            if expected_node is None or name == expected_node:
                endpoints[bytes(info.endpoint_gid).hex()] = name
        observed[topic] = endpoints
    return observed


class Traffic:
    """Receive each expected topic as raw bytes and keep the arrival times."""

    def __init__(self, node, topics) -> None:
        self.node = node
        self.pending = set(topics)
        self.arrivals: dict[str, list[float]] = {topic: [] for topic in topics}
        self.types: dict[str, str] = {}
        self.errors: dict[str, str] = {}

    def subscribe_published(self) -> None:
        if not self.pending:
            return
        from rosidl_runtime_py.utilities import get_message

        types = dict(self.node.get_topic_names_and_types())
        for topic in sorted(self.pending):
            if not types.get(topic):
                continue
            self.pending.discard(topic)
            self.types[topic] = types[topic][0]
            try:
                message_type = get_message(self.types[topic])
            except (AttributeError, ModuleNotFoundError, ValueError) as exc:
                self.errors[topic] = f"Cannot import {self.types[topic]}: {exc}"
                continue
            self.node.create_subscription(
                message_type, topic, lambda _data, topic=topic: self.arrivals[topic].append(time.monotonic()),
                TRAFFIC_QOS, raw=True,
            )

    def summary(self, start: float, end: float) -> dict[str, dict]:
        """Per-topic counts in [start, end]. rate_hz counts intervals from the first message to the window end,
        so a stream that stops early reads slower than it ran; largest_gap_s includes the age at the end."""

        report = {}
        for topic, arrivals in self.arrivals.items():
            times = [moment for moment in arrivals if start <= moment <= end]
            entry: dict = {"type": self.types.get(topic), "messages": len(times)}
            if topic in self.errors:
                entry["error"] = self.errors[topic]
            elif topic in self.pending:
                entry["error"] = "No publisher type was discovered"
            entry["rate_hz"] = (len(times) - 1) / (end - times[0]) if len(times) > 1 and end > times[0] else 0.0
            edges = [*times, end] if times else [start, end]
            entry["largest_gap_s"] = max(later - earlier for earlier, later in pairwise(edges)) if len(edges) > 1 else 0.0
            report[topic] = entry
        return report


def _system_ticks() -> tuple[int, int] | None:
    """Busy and total CPU ticks over all cores, from /proc/stat."""

    try:
        fields = [int(value) for value in Path("/proc/stat").read_text().splitlines()[0].split()[1:]]
    except (OSError, ValueError, IndexError):
        return None
    idle = fields[3] + (fields[4] if len(fields) > 4 else 0)
    return sum(fields) - idle, sum(fields)


def _group_ticks(group: int) -> int:
    """User and system CPU ticks of the live processes in a process group."""

    total = 0
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            fields = (entry / "stat").read_text().rpartition(")")[2].split()
        except OSError:
            continue
        # After the command name: state ppid pgrp ... utime (index 11) stime (index 12).
        if len(fields) > 12 and fields[2] == str(group):
            total += int(fields[11]) + int(fields[12])
    return total


def cpu_snapshot(group: int | None) -> dict:
    return {"time": time.monotonic(), "system": _system_ticks(), "group": None if group is None else _group_ticks(group)}


def cpu_load(before: dict, after: dict) -> dict:
    """System CPU in percent of all cores, and the launch's CPU in percent of one core."""

    elapsed = after["time"] - before["time"]
    report: dict = {"cores": os.cpu_count(), "window_seconds": elapsed}
    if before["system"] and after["system"] and after["system"][1] > before["system"][1]:
        busy = after["system"][0] - before["system"][0]
        report["system_percent"] = 100.0 * busy / (after["system"][1] - before["system"][1])
    if before["group"] is not None and after["group"] is not None and elapsed > 0:
        ticks = max(0, after["group"] - before["group"])
        report["launch_percent_of_one_core"] = 100.0 * ticks / os.sysconf("SC_CLK_TCK") / elapsed
    return report


def probe(node, expected, baseline, pid, timeout, observe_seconds, supervisor_ready_file=None):
    deadline = time.monotonic() + timeout
    ready_since = None
    window_cpu = None
    traffic = Traffic(node, expected) if pid is not None and node is not None else None
    while True:
        if pid is not None:
            os.kill(pid, 0)
        if traffic is not None:
            traffic.subscribe_published()
        observed = publishers(node, expected)
        now = time.monotonic()
        if pid is None:
            # Take the baseline before the launch to distinguish new endpoints from existing ones.
            if now >= deadline:
                return observed
        else:
            new = {
                topic: sorted({name for gid, name in endpoints.items() if gid not in baseline.get(topic, {})})
                for topic, endpoints in observed.items()
            }
            missing = sorted(topic for topic, names in new.items() if not names)
            supervisor_ready = supervisor_ready_file is not None and os.path.isfile(supervisor_ready_file)
            if missing or not supervisor_ready:
                ready_since = None
            elif ready_since is None:
                ready_since = now
                # The launch was started with setsid, so its PID is also its process group.
                window_cpu = cpu_snapshot(pid)
            ready = ready_since is not None and now - ready_since >= observe_seconds
            if ready or now >= deadline:
                result = {"ready": ready, "publishers": new, "missing": missing, "supervisor_ready": supervisor_ready}
                if ready_since is not None:
                    result["window_seconds"] = now - ready_since
                    if traffic is not None:
                        result["traffic"] = traffic.summary(ready_since, now)
                    result["cpu"] = cpu_load(window_cpu, cpu_snapshot(pid))
                return result
        rclpy.spin_once(node, timeout_sec=min(0.2, deadline - now))


def main():
    arguments = json.loads(sys.argv[1])
    rclpy.init(args=[])
    node = rclpy.create_node("athena_bench_probe", enable_rosout=False, start_parameter_services=False)
    try:
        print(json.dumps(probe(node, **arguments)))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
