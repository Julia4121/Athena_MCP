"""The bench observation window starts after the arming watch is ready and measures traffic in it."""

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


def test_traffic_rate_counts_from_the_first_message_to_the_window_end():
    traffic = bench_probe.Traffic(None, ["/steady", "/stopped", "/silent"])
    traffic.types = dict.fromkeys(traffic.arrivals, "std_msgs/msg/Header")
    traffic.pending.clear()
    # Messages before the window opened are not counted.
    traffic.arrivals["/steady"] = [9.0] + [10.2 + 0.1 * index for index in range(29)]
    traffic.arrivals["/stopped"] = [10.1, 10.2, 10.3]
    summary = traffic.summary(10.0, 13.0)
    assert summary["/steady"]["messages"] == 29
    assert 9.5 < summary["/steady"]["rate_hz"] <= 10.0
    assert summary["/steady"]["largest_gap_s"] < 0.25
    # A stream that stops early reads slow, and its gap includes the age at the window end.
    assert summary["/stopped"]["rate_hz"] < 1.0
    assert abs(summary["/stopped"]["largest_gap_s"] - 2.7) < 1e-9
    assert summary["/silent"] == {
        "type": "std_msgs/msg/Header", "messages": 0, "rate_hz": 0.0, "largest_gap_s": 3.0,
    }


def test_traffic_reports_topics_it_could_not_subscribe_to():
    traffic = bench_probe.Traffic(None, ["/custom", "/unseen"])
    traffic.pending.discard("/custom")
    traffic.errors["/custom"] = "Cannot import my_msgs/msg/Thing"
    summary = traffic.summary(0.0, 2.0)
    assert summary["/custom"]["error"] == "Cannot import my_msgs/msg/Thing"
    assert summary["/unseen"]["error"] == "No publisher type was discovered"


def test_cpu_load_reports_system_and_launch_shares(monkeypatch):
    monkeypatch.setattr(bench_probe.os, "sysconf", lambda _name: 100)
    before = {"time": 10.0, "system": (1_000, 10_000), "group": 50}
    after = {"time": 12.0, "system": (1_200, 10_800), "group": 90}
    load = bench_probe.cpu_load(before, after)
    assert load["system_percent"] == 25.0
    # 40 ticks at 100 Hz over 2 s is 20 % of one core.
    assert load["launch_percent_of_one_core"] == 20.0
    assert load["window_seconds"] == 2.0


def test_cpu_snapshot_reads_this_machine():
    snapshot = bench_probe.cpu_snapshot(os.getpgid(0))
    assert snapshot["system"] is None or snapshot["system"][1] >= snapshot["system"][0] >= 0
    assert snapshot["group"] >= 0


def test_probe_measures_a_live_publisher(tmp_path):
    import threading

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import Header

    ready = tmp_path / "ready.flag"
    ready.touch()
    rclpy.init()
    talker = rclpy.create_node("bench_probe_talker")
    listener = rclpy.create_node("bench_probe_listener")
    publisher = talker.create_publisher(Header, "/bench_probe/header", 10)
    talker.create_timer(0.05, lambda: publisher.publish(Header()))
    executor = SingleThreadedExecutor()
    executor.add_node(talker)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        result = bench_probe.probe(
            listener, {"/bench_probe/header": "/bench_probe_talker"}, {}, os.getpid(), 15, 3, str(ready),
        )
    finally:
        executor.shutdown()
        thread.join(timeout=5)
        talker.destroy_node()
        listener.destroy_node()
        rclpy.shutdown()
    assert result["ready"] is True
    traffic = result["traffic"]["/bench_probe/header"]
    assert traffic["type"] == "std_msgs/msg/Header"
    # 20 Hz nominal; discovery can delay the first message but the rate counts from it.
    assert 12 < traffic["rate_hz"] <= 21, traffic
    assert result["cpu"]["window_seconds"] >= 3
