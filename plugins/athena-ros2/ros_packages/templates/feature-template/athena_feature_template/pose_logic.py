"""Frame conversion and freshness rules, kept free of ROS so they are unit-tested directly."""

from __future__ import annotations

import math


def ned_to_enu(north_m: float, east_m: float, down_m: float) -> tuple[float, float, float]:
    """PX4 local NED position to ENU (x east, y north, z up)."""

    return east_m, north_m, -down_m


def enu_yaw_from_ned_heading(heading_rad: float) -> float:
    """PX4 heading (from north, clockwise) to ENU yaw (from east, counterclockwise), wrapped to [-pi, pi)."""

    return (math.pi / 2 - heading_rad + math.pi) % (2 * math.pi) - math.pi


def yaw_quaternion(yaw_rad: float) -> tuple[float, float, float, float]:
    """Quaternion (x, y, z, w) for a rotation of yaw_rad about +Z."""

    return 0.0, 0.0, math.sin(yaw_rad / 2), math.cos(yaw_rad / 2)


def is_fresh(received_s: float | None, now_s: float, timeout_s: float) -> bool:
    """Whether a sample received at received_s is still usable at now_s, on one monotonic clock."""

    return received_s is not None and 0.0 <= now_s - received_s <= timeout_s
