"""Fly a 1 m out-and-back line on the takeoff heading and check every hold in Vicon.

Atlas's flight session (`context.flight`) flies the route and checks PX4 position,
health, and limits. This scenario adds the independent Vicon checks. The runner
owns arming and lands after run() returns.
"""

from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

from atlas_bringup.config import DASHBOARD_POSE_TOPIC_DEFAULT
from atlas_bringup.flight import Pose
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data

HEIGHT_M = 1.0
TOLERANCE_M = 0.15
YAW_TOLERANCE_DEG = 10.0
HOLD_SECONDS = 2.0
SPEED_MPS = 0.5
# Each leg ends this far along the takeoff heading from the takeoff point.
LEGS = (("forward-2m-hover", 2.0), ("backward-4m-hover", -2.0), ("return-2m-hover", 0.0))


class ViconTrack:
    """Keep the latest Vicon pose; the scenario node spins in the background."""

    def __init__(self, node: Any) -> None:
        self._lock = threading.Lock()
        self._latest: tuple[PoseStamped, float] | None = None
        node.create_subscription(
            PoseStamped, DASHBOARD_POSE_TOPIC_DEFAULT, self._receive, qos_profile_sensor_data
        )

    def _receive(self, message: PoseStamped) -> None:
        with self._lock:
            self._latest = message, time.monotonic()

    def fresh(self) -> bool:
        with self._lock:
            return self._latest is not None and time.monotonic() - self._latest[1] <= 0.5

    def sample(self) -> tuple[float, float, float, float]:
        """Return the map-frame x, y, z, and yaw of a fresh pose."""

        if not self.fresh():
            raise RuntimeError("Vicon pose is stale or missing")
        with self._lock:
            pose = self._latest[0].pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        values = (pose.position.x, pose.position.y, pose.position.z, yaw)
        if not all(math.isfinite(value) for value in values):
            raise RuntimeError("Vicon pose is not finite")
        return values


def _wrap_deg(radians: float) -> float:
    return math.degrees(math.atan2(math.sin(radians), math.cos(radians)))


def vicon_line_yaw(ground: tuple[float, float, float, float], sample: tuple[float, float, float, float]) -> float:
    """Return the Vicon direction of the first leg; it must follow the takeoff yaw."""

    line_yaw = math.atan2(sample[1] - ground[1], sample[0] - ground[0])
    if abs(_wrap_deg(line_yaw - ground[3])) > YAW_TOLERANCE_DEG:
        raise RuntimeError(
            f"The flown line is {_wrap_deg(line_yaw - ground[3]):.1f} degrees from the Vicon takeoff yaw"
        )
    return line_yaw


def vicon_line_error(
    ground: tuple[float, float, float, float],
    sample: tuple[float, float, float, float],
    along_m: float,
    line_yaw: float,
) -> dict[str, float]:
    """Measure a Vicon sample against its planned point on the line through takeoff."""

    x0, y0, z0, yaw0 = ground
    x, y, z, yaw = sample
    dx, dy = x - x0, y - y0
    errors = {
        "along_m": dx * math.cos(line_yaw) + dy * math.sin(line_yaw) - along_m,
        "cross_m": -dx * math.sin(line_yaw) + dy * math.cos(line_yaw),
        "height_m": z - z0 - HEIGHT_M,
        "yaw_deg": _wrap_deg(yaw - yaw0),
    }
    if (
        max(abs(errors[key]) for key in ("along_m", "cross_m", "height_m")) > TOLERANCE_M
        or abs(errors["yaw_deg"]) > YAW_TOLERANCE_DEG
    ):
        raise RuntimeError(f"Vicon hold is outside tolerance: {errors}")
    return errors


def run(context: Any, scenario: dict[str, Any]) -> None:
    flight = context.flight
    vicon = ViconTrack(context.node)
    ground: dict[str, Any] = {}

    def line_pose(along_m: float) -> Pose:
        heading = flight.launch_heading_rad
        return Pose(along_m * math.cos(heading), along_m * math.sin(heading), HEIGHT_M, heading)

    def hold_and_check(step_id: str, along_m: float) -> None:
        result = flight.hold(HOLD_SECONDS, tolerance_m=TOLERANCE_M, height_tolerance_m=TOLERANCE_M)
        sample = vicon.sample()
        # PX4 flies along its own heading estimate. Vicon checks that the line it
        # flew follows the Vicon takeoff yaw, then the distances along that line.
        if along_m and "line" not in ground:
            ground["line"] = vicon_line_yaw(ground["vicon"], sample)
        line_yaw = ground.get("line", ground["vicon"][3])
        result["vicon_error"] = vicon_line_error(ground["vicon"], sample, along_m, line_yaw)
        context.event("hold_verified", step_id=step_id, message=json.dumps(result, allow_nan=False))

    def preflight_route() -> None:
        context.wait_for_condition(vicon.fresh, timeout_seconds=3, description="a fresh Vicon pose")
        ground["vicon"] = vicon.sample()
        context.event("route_baseline", step_id="preflight-route", message=json.dumps({
            "vicon_ground": ground["vicon"], "px4_heading_rad": flight.launch_heading_rad,
        }))

    def takeoff_hover() -> None:
        flight.takeoff(HEIGHT_M, timeout_seconds=15)
        flight.set_mode("offboard")
        flight.goto(line_pose(0.0), tolerance_m=TOLERANCE_M, height_tolerance_m=TOLERANCE_M, timeout_seconds=8)
        hold_and_check("takeoff-hover", 0.0)

    def leg(step_id: str, along_m: float) -> None:
        flight.goto(
            line_pose(along_m), speed_mps=SPEED_MPS, tolerance_m=TOLERANCE_M,
            height_tolerance_m=TOLERANCE_M, timeout_seconds=16,
        )
        hold_and_check(step_id, along_m)

    context.run_step("preflight-route", preflight_route)
    context.run_step("takeoff-hover", takeoff_hover)
    for step_id, along_m in LEGS:
        context.run_step(step_id, lambda step_id=step_id, along_m=along_m: leg(step_id, along_m))
