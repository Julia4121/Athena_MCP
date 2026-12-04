"""The Atlas scenario holds position before selecting Offboard and climbing."""

from __future__ import annotations

import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest

SCENARIO = (
    Path(__file__).resolve().parents[1]
    / "atlas_bringup/scenarios/aaa-vicon-origin-hover-land-v1.py"
)
spec = importlib.util.spec_from_file_location("atlas_test_direct_offboard", SCENARIO)
assert spec is not None and spec.loader is not None
scenario = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scenario)


class Publisher:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, message) -> None:
        self.messages.append(message)


class Node:
    def __init__(self) -> None:
        self.publishers = {}
        self.timer = SimpleNamespace(cancelled=False)
        self.timer.cancel = lambda: setattr(self.timer, "cancelled", True)

    def create_publisher(self, message_type, topic, depth):
        publisher = Publisher()
        self.publishers[message_type] = publisher
        return publisher

    def create_timer(self, period, callback):
        assert period == 0.05
        self.callback = callback
        return self.timer

    def get_clock(self):
        return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=123_000_000))


def test_stream_holds_then_climbs_only_when_commanded() -> None:
    node = Node()
    local = SimpleNamespace(x=1.0, y=2.0, z=-0.1, heading=0.3)
    stream = scenario.OffboardSetpointStream(SimpleNamespace(node=node), local)
    target_pub = node.publishers[scenario.TrajectorySetpoint]
    mode_pub = node.publishers[scenario.OffboardControlMode]

    stream.publish()
    assert list(target_pub.messages[-1].position) == pytest.approx([1.0, 2.0, -0.1])
    assert mode_pub.messages[-1].position is True
    stream.climb(0.75)
    stream.publish()
    assert list(target_pub.messages[-1].position) == pytest.approx([1.0, 2.0, -0.85])
    assert target_pub.messages[-1].yaw == pytest.approx(0.3)

    stream.stop()
    count = len(target_pub.messages)
    stream.publish()
    assert node.timer.cancelled
    assert len(target_pub.messages) == count
