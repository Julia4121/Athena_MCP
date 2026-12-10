"""Atlas checks flight targets against the saved AAA fence, not a fixed circle."""

from types import SimpleNamespace

import pytest
from atlas_bringup.feature_guard import GuardState, measured_violation
from atlas_bringup.fence import FENCE_TOLERANCE_M, FenceArea, _metres_per_degree
from atlas_bringup.flight import (
    FEATURE_BRAKING_SECONDS,
    FeatureRegion,
    FlightPolicy,
    FlightSession,
    Pose,
)

HOME = (47.4, 8.6, 400.0)


def fence_config(profile, east_north, takeoff_xy=(0.0, 0.0)):
    """A fence plan whose polygon is given in metres east and north of Home."""

    north_scale, east_scale = _metres_per_degree(HOME[0])
    return {
        "profile": profile,
        "plan": {
            "mission": {"plannedHomePosition": list(HOME)},
            "geoFence": {"polygons": [{"inclusion": True, "polygon": [
                [HOME[0] + north / north_scale, HOME[1] + east / east_scale] for east, north in east_north
            ]}]},
        },
        "takeoff_pose": [*takeoff_xy, 0.0],
    }


# The saved alternative fence: Home is 1.5 m from its east edge.
ALTERNATIVE = fence_config("alternative", [(-3, -3), (1.5, -3), (1.5, 3), (-3, 3)], (11.425, -0.053))


def test_alternative_fence_rejects_targets_the_old_circle_allowed():
    area = FenceArea.from_config(ALTERNATIVE, (11.425, -0.053))
    assert area.clearance_m(0, 0) == pytest.approx(1.5)
    assert area.target_issue(2.0, 0.0) is None
    issue = area.target_issue(0.0, 2.0)
    assert "0.50 m outside the saved alternative AAA fence" in issue
    assert "only 0.20 m inside" in area.target_issue(0.0, 1.3)


def test_launch_offset_from_home_moves_the_fence():
    # Launch 0.1 m east of Home leaves 1.4 m to the east edge.
    area = FenceArea.from_config(ALTERNATIVE, (11.525, -0.053))
    assert area.clearance_m(0, 0) == pytest.approx(1.4)


def test_launch_outside_the_fence_is_rejected():
    with pytest.raises(ValueError, match="outside the saved AAA fence"):
        FenceArea.from_config(ALTERNATIVE, (0.0, 0.0))


def _session(fence):
    return SimpleNamespace(
        _origin=(1.0, 2.0, -0.1), fence=fence, policy=FlightPolicy.AAA,
        _max_up_from_launch=lambda: 1.8, _require_position=lambda: SimpleNamespace(heading=0.0),
    )


def test_flight_targets_use_the_saved_fence():
    original = FenceArea.from_config(fence_config("original", [(-4, -4), (6, -4), (6, 4), (-4, 4)]), (0, 0))
    # Inside the original fence but beyond the 3 m fallback circle.
    assert FlightSession._absolute(_session(original), Pose(0.0, 4.5, 1.0)) == (1.0, 6.5, -1.1, 0.0)
    alternative = FenceArea.from_config(ALTERNATIVE, (11.425, -0.053))
    with pytest.raises(ValueError, match="outside the saved alternative AAA fence"):
        FlightSession._absolute(_session(alternative), Pose(0.0, 2.0, 1.0))
    with pytest.raises(ValueError, match="within 3.0 m of launch"):
        FlightSession._absolute(_session(None), Pose(0.0, 4.5, 1.0))


def test_feature_region_corners_keep_the_tolerance_inside_the_fence():
    alternative = FenceArea.from_config(ALTERNATIVE, (11.425, -0.053))
    # The east edge is 1.5 m away: a 1.2 m circle plus the 0.3 m tolerance fits exactly.
    assert FENCE_TOLERANCE_M == 0.3
    fits = FeatureRegion.circle(1.2, min_up_m=0.5, max_up_m=1.5)
    too_wide = FeatureRegion.circle(1.3, min_up_m=0.5, max_up_m=1.5)
    assert fits.issues(ceiling_m=1.8, fence=alternative, tolerance_m=FENCE_TOLERANCE_M) == []
    assert "feature region does not fit" in " ".join(
        too_wide.issues(ceiling_m=1.8, fence=alternative, tolerance_m=FENCE_TOLERANCE_M)
    )
    # The polygon is inscribed: it never reaches beyond the circle.
    assert max(east for _north, east in fits.polygon) == pytest.approx(1.2)
    assert FeatureRegion.from_mapping({"radius_m": 1.2}).polygon == FeatureRegion.circle(1.2).polygon
    with pytest.raises(ValueError):
        FeatureRegion.circle(0.0)


def test_feature_braking_projection_must_stay_inside_the_saved_fence():
    alternative = FenceArea.from_config(ALTERNATIVE, (11.425, -0.053))

    def violation(east, east_speed, fence=None):
        position = SimpleNamespace(x=0.0, y=east, z=-1.0, vx=0.0, vy=east_speed, vz=0.0)
        state = GuardState(
            policy=FlightPolicy.AAA, phase=True, landed=False, origin=(0.0, 0.0, 0.0), ceiling_up_m=1.8, fence=fence,
        )
        return measured_violation(position, state, braking_seconds=FEATURE_BRAKING_SECONDS)

    assert violation(1.2, 0.5) is None  # The 3 m circle allows it.
    assert "flight envelope" in violation(1.2, 1.0, alternative)
    assert violation(1.2, 0.0, alternative) is None


def _stick_session(fence, east, east_speed=0.0):
    session = FlightSession.__new__(FlightSession)
    position = SimpleNamespace(x=0.0, y=east, z=-1.0, vx=0.0, vy=east_speed, vz=0.0)
    session._origin = (0.0, 0.0, 0.0)
    session.fence = fence
    session._mode = "position"
    session._override = None
    session._require_active = lambda: position
    session._require_position = lambda: position
    session._require_airborne = lambda: None
    session._wait_motion_ready = lambda _deadline: None
    session._max_up_from_launch = lambda: 1.8
    return session


def test_stick_input_stops_at_the_saved_fence_not_the_launch_circle():
    alternative = FenceArea.from_config(ALTERNATIVE, (11.425, -0.053))
    sticks = {"roll": 0.1, "pitch": 0.0, "yaw": 0.0, "throttle": 0.0}
    # 2 m east is inside the 3 m circle but 0.5 m outside the alternative fence.
    with pytest.raises(RuntimeError, match="flight boundary"):
        FlightSession.set_sticks(_stick_session(alternative, 2.0), **sticks)
    FlightSession.set_sticks(_stick_session(None, 2.0), **sticks)
    # 4.5 m east is beyond the circle but well inside the original fence.
    original = FenceArea.from_config(fence_config("original", [(-4, -4), (6, -4), (6, 4), (-4, 4)]), (0, 0))
    FlightSession.set_sticks(_stick_session(original, 4.5), **sticks)


def test_stick_pulse_reserves_braking_travel_inside_the_saved_fence():
    alternative = FenceArea.from_config(ALTERNATIVE, (11.425, -0.053))
    session = _stick_session(alternative, 1.2, east_speed=0.5)
    session.hold = lambda *_args, **_kwargs: None
    session._sample = lambda *_args: None
    # Inside the fence now, but one second of drift ends 0.2 m outside it.
    with pytest.raises(RuntimeError, match="displacement limit"):
        FlightSession.stick(
            session, roll=0.1, pitch=0.0, yaw=0.0, throttle=0.0,
            duration_seconds=1.0, max_displacement_m=5.0, timeout_seconds=5.0,
        )
