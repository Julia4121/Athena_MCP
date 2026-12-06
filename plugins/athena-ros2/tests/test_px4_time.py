"""PX4 command timestamps follow observed PX4 boot time."""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

pytest.importorskip("rclpy.node")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scaffold" / "sim_bringup"))

from sim_bringup import test_support  # noqa: E402


def test_px4_clock_uses_fresh_telemetry_and_rejects_stale_time(monkeypatch) -> None:
    now = 10_000_000_000
    monkeypatch.setattr(test_support.time, "monotonic_ns", lambda: now)
    clock = test_support.Px4Time(max_age_seconds=1)
    with pytest.raises(RuntimeError, match="No PX4 timestamp"):
        clock.now_us()
    clock.observe(SimpleNamespace(timestamp=50_000_000))
    now += 500_000_000
    assert clock.now_us() == 50_500_000
    now += 600_000_000
    with pytest.raises(RuntimeError, match="too old"):
        clock.now_us()


def test_topic_resolution_prefers_a_published_variant(monkeypatch) -> None:
    # The test's own subscription makes the unversioned name visible without a
    # publisher; PX4 publishes the _v1 variant.
    publishers = {"/fmu/out/vehicle_status": 0, "/fmu/out/vehicle_status_v1": 1}
    node = SimpleNamespace(
        get_topic_names_and_types=lambda: [(name, []) for name in publishers],
        count_publishers=lambda name: publishers[name],
    )
    assert (
        test_support.resolve_px4_topic(node, "/fmu/out/vehicle_status")
        == "/fmu/out/vehicle_status_v1"
    )

    publishers["/fmu/out/vehicle_status_v1"] = 0
    monkeypatch.setattr(test_support.rclpy, "spin_once", lambda *_a, **_k: None)
    assert (
        test_support.resolve_px4_topic(node, "/fmu/out/vehicle_status", timeout_seconds=0.05)
        == "/fmu/out/vehicle_status"
    )
