"""Check both route projections against a saved AAA fence polygon."""

import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def heading_line():
    path = Path(__file__).resolve().parents[3] / "examples/aaa/aaa-vicon-heading-line-1m-hover-v1/scenario.py"
    spec = importlib.util.spec_from_file_location("heading_line", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def route(heading_line):
    # Use an asymmetric polygon with the original plan's Vicon bounds.
    lat, lon = 47.4, 8.6
    north_scale = math.pi / 180.0 * heading_line.EARTH_RADIUS_M
    east_scale = north_scale * math.cos(math.radians(lat))
    return {
        "plan": {
            "mission": {"plannedHomePosition": [lat, lon, 0.0]},
            "geoFence": {"polygons": [{
                "inclusion": True,
                "polygon": [
                    [lat + y / north_scale, lon + x / east_scale]
                    for x, y in [(-4, -4), (6, -4), (6, 4), (-4, 4)]
                ],
            }]},
        },
        "local": SimpleNamespace(xy_global=True, ref_lat=lat, ref_lon=lon, x=0.0, y=0.0,
                                 heading=math.pi / 2),
        "home_vicon_xy": (0.0, 0.0),
        "vicon_xy": (0.0, 0.0),
        "vicon_yaw": 0.0,
        "distance_samples": [-2.0, 0.0, 2.0],
    }


def test_route_uses_saved_polygon_in_both_frames(heading_line, route):
    px4, vicon = heading_line._route_fence_check(**route)
    assert px4["point_clearances_m"] == pytest.approx([2.0, 4.0, 4.0])
    assert [point["boundary_margin_m"] for point in vicon] == pytest.approx([2.0, 4.0, 4.0])


def test_vicon_route_approaching_saved_edge_is_rejected(heading_line, route):
    route["vicon_xy"] = (-1.8, 0.0)
    with pytest.raises(RuntimeError, match="Vicon route has only 0.20 m saved-fence margin"):
        heading_line._route_fence_check(**route)


def test_px4_route_crossing_saved_edge_is_rejected(heading_line, route):
    route["local"].y = -2.2
    with pytest.raises(RuntimeError, match="PX4 route exits the saved fence"):
        heading_line._route_fence_check(**route)


def test_alternative_route_projects_vicon_relative_to_offset_home(heading_line, route):
    lat, lon, _ = route["plan"]["mission"]["plannedHomePosition"]
    north_scale = math.pi / 180.0 * heading_line.EARTH_RADIUS_M
    east_scale = north_scale * math.cos(math.radians(lat))
    route["plan"]["geoFence"]["polygons"][0]["polygon"] = [
        [lat + y / north_scale, lon + x / east_scale]
        for x, y in [(-3, -3), (1.5, -3), (1.5, 3), (-3, 3)]
    ]
    route.update(home_vicon_xy=(11.425, -0.053), vicon_xy=(11.425, -0.053), vicon_yaw=math.pi / 2)
    route["local"].heading = 0.0
    px4, vicon = heading_line._route_fence_check(**route)
    assert px4["point_clearances_m"] == pytest.approx([1.0, 1.5, 1.0])
    assert [point["boundary_margin_m"] for point in vicon] == pytest.approx([1.0, 1.5, 1.0])
    assert [point["x_m"] for point in vicon] == pytest.approx([11.425] * 3)

    route["vicon_yaw"] = 0.0
    with pytest.raises(RuntimeError, match="Vicon route exits the saved fence"):
        heading_line._route_fence_check(**route)
