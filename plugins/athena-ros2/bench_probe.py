"""Read publisher readiness on the Pi without relying on the ROS CLI daemon."""

import json
import os
import sys
import time

import rclpy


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


def probe(node, expected, baseline, pid, timeout, observe_seconds, supervisor_ready_file=None):
    deadline = time.monotonic() + timeout
    ready_since = None
    while True:
        if pid is not None:
            os.kill(pid, 0)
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
            ready = ready_since is not None and now - ready_since >= observe_seconds
            if ready or now >= deadline:
                return {"ready": ready, "publishers": new, "missing": missing, "supervisor_ready": supervisor_ready}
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
