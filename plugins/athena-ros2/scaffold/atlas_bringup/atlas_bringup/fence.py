"""The saved AAA fence polygon in launch-relative metres, for checking flight targets."""

from __future__ import annotations

import importlib.util
import json
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

# Planning tolerance: every planned target, region and feature setpoint stays
# this far inside the saved fence. PX4's own geofence is never shrunk; this
# only keeps normal tracking error from triggering its failsafe. Horizontal only.
FENCE_TOLERANCE_M = 0.3
PLATFORM_AAA_SCRIPTS = Path("/opt/drone_platform/scripts/aaa_launching")
# Vicon yaw at each fence's Home: +X for original, +Y along the alternative polygon's long side.
TAKEOFF_YAW_DEG = {"original": 0.0, "alternative": 90.0}


def _metres_per_degree(latitude: float) -> tuple[float, float]:
    """WGS84 metres per degree of latitude and longitude, as the AAA launcher computes them."""

    radians = math.radians(latitude)
    sine2 = math.sin(radians) ** 2
    major = 6_378_137.0
    eccentricity2 = 0.00669437999014
    meridian = major * (1 - eccentricity2) / (1 - eccentricity2 * sine2) ** 1.5
    prime = major / math.sqrt(1 - eccentricity2 * sine2)
    return math.pi * meridian / 180, math.pi * prime * math.cos(radians) / 180


def polygon_clearance(vertices: Sequence[tuple[float, float]], north_m: float, east_m: float) -> float:
    """Distance to the nearest polygon edge: positive inside, negative outside."""

    inside = False
    nearest = math.inf
    count = len(vertices)
    for index, (a_north, a_east) in enumerate(vertices):
        b_north, b_east = vertices[(index + 1) % count]
        d_north, d_east = b_north - a_north, b_east - a_east
        length2 = d_north * d_north + d_east * d_east
        fraction = 0.0 if length2 == 0 else max(0.0, min(1.0, (
            (north_m - a_north) * d_north + (east_m - a_east) * d_east
        ) / length2))
        nearest = min(nearest, math.hypot(
            north_m - (a_north + fraction * d_north), east_m - (a_east + fraction * d_east)
        ))
        if (a_east > east_m) != (b_east > east_m) and north_m < (
            a_north + (east_m - a_east) * d_north / d_east
        ):
            inside = not inside
    return nearest if inside else -nearest


@dataclass(frozen=True)
class FenceArea:
    """Inclusion polygon as (north, east) metres from the launch point."""

    profile: str
    vertices: tuple[tuple[float, float], ...]

    @classmethod
    def from_config(cls, config: Mapping[str, Any], launch_vicon_xy: Sequence[float]) -> FenceArea:
        """Read the prepared fence and place the origin at the measured Vicon launch point.

        The plan's Home is the takeoff pose, and Vicon x and y are east and north of it.
        """

        plan = config["plan"]
        home = [float(value) for value in plan["mission"]["plannedHomePosition"]]
        polygons = [polygon for polygon in plan["geoFence"]["polygons"] if polygon.get("inclusion")]
        if len(polygons) != 1:
            raise ValueError("The AAA fence needs exactly one inclusion polygon")
        home_x, home_y = (float(value) for value in config["takeoff_pose"][:2])
        launch_east = float(launch_vicon_xy[0]) - home_x
        launch_north = float(launch_vicon_xy[1]) - home_y
        north_scale, east_scale = _metres_per_degree(home[0])
        vertices = tuple(
            (
                (float(latitude) - home[0]) * north_scale - launch_north,
                (float(longitude) - home[1]) * east_scale - launch_east,
            )
            for latitude, longitude in polygons[0]["polygon"]
        )
        values = [*home, launch_north, launch_east, *(value for vertex in vertices for value in vertex)]
        if len(vertices) < 3 or not all(math.isfinite(value) for value in values):
            raise ValueError("The AAA fence polygon or launch point is invalid")
        area = cls(str(config["profile"]), vertices)
        if area.clearance_m(0.0, 0.0) <= 0:
            raise ValueError("The launch point is outside the saved AAA fence")
        return area

    def clearance_m(self, north_m: float, east_m: float) -> float:
        """Distance to the nearest fence edge: positive inside, negative outside."""

        return polygon_clearance(self.vertices, north_m, east_m)

    def target_issue(self, north_m: float, east_m: float, clearance_m: float = FENCE_TOLERANCE_M) -> str | None:
        clearance = self.clearance_m(north_m, east_m)
        if clearance >= clearance_m:
            return None
        where = f"{-clearance:.2f} m outside" if clearance < 0 else f"only {clearance:.2f} m inside"
        return (
            f"Target {north_m:.2f} m north, {east_m:.2f} m east of launch is {where} the saved "
            f"{self.profile} AAA fence; keep {clearance_m:g} m inside"
        )


def platform_fence_config(profile: str, scripts: Path = PLATFORM_AAA_SCRIPTS) -> dict[str, Any]:
    """Load a saved fence as AAA preparation records it, from the platform's AAA launcher."""

    spec = importlib.util.spec_from_file_location("aaa_common", scripts / "aaa_common.py")
    if spec is None or spec.loader is None or not (scripts / "aaa_common.py").is_file():
        raise FileNotFoundError(f"The drone_platform AAA launcher is not available at {scripts}")
    common = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(common)
    path = common.fence_plan_path(profile)
    home, _ = common.load_room_plan(path)
    x, y = common.vicon_xy_for_home(home)
    return {
        "profile": profile,
        "plan": json.loads(path.read_text(encoding="utf-8")),
        "takeoff_pose": [x, y, TAKEOFF_YAW_DEG[profile]],
    }


def takeoff_heading_rad(config: Mapping[str, Any]) -> float:
    """PX4 NED heading at the fence's takeoff pose (Vicon yaw is counterclockwise from +X/east)."""

    return math.radians(90.0 - float(config["takeoff_pose"][2]))


def check_targets(config: Mapping[str, Any], targets: Sequence[tuple[float, float, float]]) -> None:
    """Require each (north, east, clearance) target around Home to keep its clearance inside the fence."""

    if not targets:
        return
    area = FenceArea.from_config(config, config["takeoff_pose"][:2])
    for north, east, clearance in targets:
        if issue := area.target_issue(north, east, clearance):
            raise ValueError(issue.replace("of launch", "of Home"))


if __name__ == "__main__":
    # AAA preparation runs this in a fresh process so each read sees the current platform checkout.
    import sys

    print(json.dumps(platform_fence_config(sys.argv[2], Path(sys.argv[1])), allow_nan=False))
