"""Read the active PX4 fence and express it in the Vicon map frame."""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Any


def metres_per_degree(latitude: float) -> tuple[float, float]:
    radians = math.radians(latitude)
    sine_squared = math.sin(radians) ** 2
    major = 6_378_137.0
    eccentricity_squared = 0.00669437999014
    meridian = major * (1 - eccentricity_squared) / (
        1 - eccentricity_squared * sine_squared
    ) ** 1.5
    prime = major / math.sqrt(1 - eccentricity_squared * sine_squared)
    return math.pi * meridian / 180, math.pi * prime * math.cos(radians) / 180


def fence_in_map(
    items: list[Any],
    origin: Any,
    home: Any,
    max_height_m: float,
    *,
    inclusion_command: int,
    global_frames: tuple[int, ...],
) -> dict[str, Any]:
    """Accept only the platform's single inclusion polygon geometry."""

    if not 3 <= len(items) <= 100:
        raise ValueError("PX4 fence has no supported inclusion polygon")
    if any(
        item.command != inclusion_command
        or item.frame not in global_frames
        or int(item.param1) != len(items)
        for item in items
    ):
        raise ValueError("PX4 fence includes an unsupported shape")
    if not all(
        math.isfinite(float(value))
        for value in (origin.latitude, origin.longitude, origin.altitude,
                      home.altitude, max_height_m)
    ):
        raise ValueError("PX4 fence reference or ceiling is invalid")
    origin_lat = origin.latitude / 1e7
    origin_lon = origin.longitude / 1e7
    if not -90 <= origin_lat <= 90 or not -180 <= origin_lon <= 180:
        raise ValueError("PX4 global origin is invalid")
    north_scale, east_scale = metres_per_degree(origin_lat)
    polygon = []
    for item in items:
        latitude, longitude = item.x / 1e7, item.y / 1e7
        if not -90 <= latitude <= 90 or not -180 <= longitude <= 180:
            raise ValueError("PX4 fence vertex is invalid")
        polygon.append([
            (longitude - origin_lon) * east_scale,
            (latitude - origin_lat) * north_scale,
        ])
    twice_area = sum(
        x * polygon[(index + 1) % len(polygon)][1]
        - y * polygon[(index + 1) % len(polygon)][0]
        for index, (x, y) in enumerate(polygon)
    )
    if abs(twice_area) < 0.01:
        raise ValueError("PX4 fence polygon has no area")

    ceiling = None
    if max_height_m > 0:
        ceiling = (home.altitude - origin.altitude) / 1000 + max_height_m
        if not math.isfinite(ceiling):
            raise ValueError("PX4 fence ceiling is invalid")
    return {"frame_id": "map", "polygon_xy_m": polygon, "ceiling_z_m": ceiling}


def request_message(master: Any, message_id: int, message_name: str, mavutil: Any) -> Any:
    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,
        0, float(message_id), 0, 0, 0, 0, 0, 0,
    )
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline:
        message = master.recv_match(
            type=message_name,
            blocking=True,
            timeout=min(0.5, max(0.01, deadline - time.monotonic())),
        )
        if (
            message is not None
            and message.get_srcSystem() == master.target_system
            and message.get_srcComponent() == master.target_component
        ):
            return message
    raise TimeoutError(f"PX4 did not return {message_name}")


def probe(master_url: str, platform_root: Path) -> dict[str, Any]:
    os.environ["MAVLINK20"] = "1"
    sys.path.insert(0, str(platform_root / "scripts" / "aaa_launching"))
    from px4_param_utils import request_param, wait_px4_heartbeat
    from pymavlink import mavutil
    from upload_vicon_room_fence import read_fence

    master = mavutil.mavlink_connection(
        master_url, source_system=248, source_component=192, autoreconnect=False
    )
    try:
        wait_px4_heartbeat(master, 3)
        origin = request_message(
            master, mavutil.mavlink.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN,
            "GPS_GLOBAL_ORIGIN", mavutil,
        )
        home = request_message(
            master, mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION,
            "HOME_POSITION", mavutil,
        )
        action, _ = request_param(master, "GF_ACTION", 2)
        radius, _ = request_param(master, "GF_MAX_HOR_DIST", 2)
        height, _ = request_param(master, "GF_MAX_VER_DIST", 2)
        if not math.isfinite(float(radius)) or float(radius) != 0:
            raise ValueError("PX4 fence includes a separate horizontal radius")
        if int(action) == 0:
            raise ValueError("PX4 geofence is disabled")
        items = read_fence(master, mavutil)
        return fence_in_map(
            items, origin, home, float(height),
            inclusion_command=mavutil.mavlink.MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION,
            global_frames=(
                mavutil.mavlink.MAV_FRAME_GLOBAL,
                mavutil.mavlink.MAV_FRAME_GLOBAL_INT,
            ),
        )
    finally:
        master.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--master", required=True)
    parser.add_argument("--platform-root", type=Path, required=True)
    args = parser.parse_args()
    try:
        payload = {"ok": True, **probe(args.master, args.platform_root)}
    except (OSError, RuntimeError, TimeoutError, ValueError, TypeError, AttributeError, ImportError) as exc:
        payload = {"ok": False, "reason": str(exc)}
    print(json.dumps(payload))
    return 0 if payload["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
