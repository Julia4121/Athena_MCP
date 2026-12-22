import math

import pytest
from athena_feature_template.pose_logic import (
    enu_yaw_from_ned_heading,
    is_fresh,
    ned_to_enu,
    yaw_quaternion,
)


def test_ned_to_enu_swaps_horizontal_axes_and_flips_height():
    assert ned_to_enu(1.0, 2.0, -3.0) == (2.0, 1.0, 3.0)


@pytest.mark.parametrize(("heading", "yaw"), [
    (0.0, math.pi / 2),  # Facing north is +90 degrees from east.
    (math.pi / 2, 0.0),  # Facing east.
    (math.pi, -math.pi / 2),  # Facing south.
    (-math.pi / 2, -math.pi),  # Facing west wraps to -pi.
])
def test_heading_to_enu_yaw(heading, yaw):
    assert enu_yaw_from_ned_heading(heading) == pytest.approx(yaw)


def test_yaw_quaternion_is_unit_length():
    x, y, z, w = yaw_quaternion(1.2)
    assert (x, y) == (0.0, 0.0)
    assert math.hypot(z, w) == pytest.approx(1.0)


def test_freshness():
    assert is_fresh(10.0, 10.4, 0.5)
    assert not is_fresh(10.0, 10.6, 0.5)
    assert not is_fresh(None, 10.0, 0.5)
    assert not is_fresh(10.0, 9.0, 0.5)  # A sample from the future is a clock error, not fresh.
