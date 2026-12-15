from __future__ import annotations

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros_packages" / "sim_bringup"))

from sim_bringup.checks import HoldMonitor, check_hold


def _samples(profile, rate_hz=10.0, seconds=14.0):
    return [(i / rate_hz, *profile(i / rate_hz)) for i in range(int(seconds * rate_hz) + 1)]


def test_hold_timer_starts_on_arrival_and_ignores_overshoot_in_the_grace() -> None:
    result = check_hold(
        _samples(lambda t: (0.3, 0.4) if t < 1.5 else (0.05, 0.05)),
        duration_s=10.0, max_position_m=0.2, max_speed_mps=0.2,
    )
    assert result["start_s"] == pytest.approx(0.0)
    assert result["end_s"] == pytest.approx(10.0)
    assert result["max_position_error_m"] == pytest.approx(0.05)


def test_hold_reports_a_break_after_the_grace() -> None:
    with pytest.raises(AssertionError, match="Hold broke 6.00 s into the 10 s hold.*speed 0.300"):
        check_hold(
            _samples(lambda t: (0.05, 0.3) if 6.0 <= t < 6.2 else (0.05, 0.05)),
            duration_s=10.0, max_position_m=0.2, max_speed_mps=0.2,
        )


def test_hold_reports_a_vehicle_still_moving_after_the_grace() -> None:
    with pytest.raises(AssertionError, match="Hold broke 2.00 s into"):
        check_hold(
            _samples(lambda t: (0.5, 0.5)),
            duration_s=10.0, max_position_m=0.2, max_speed_mps=0.2,
        )


def test_hold_reports_a_short_recording() -> None:
    with pytest.raises(AssertionError, match="Hold lasted 6.00 s of 10 s"):
        check_hold(
            _samples(lambda t: (0.05, 0.05), seconds=6.0),
            duration_s=10.0, max_position_m=0.2, max_speed_mps=0.2,
        )


def test_hold_monitor_ends_an_offboard_handover_ten_seconds_after_arrival() -> None:
    hold = HoldMonitor(duration_s=10.0, max_position_m=0.2, max_speed_mps=0.2)
    finished_at = None
    for time_s, error, speed in _samples(lambda t: (0.4, 0.5) if t < 0.8 else (0.1, 0.1), seconds=20):
        if hold.add(time_s + 30.0, error, speed):
            finished_at = time_s + 30.0
            break
    assert hold.done
    assert finished_at == pytest.approx(40.0)
    assert hold.result()["start_s"] == pytest.approx(30.0)


def test_hold_monitor_has_a_fixed_grace_and_explains_missing_samples() -> None:
    with pytest.raises(ValueError, match="arrival grace"):
        HoldMonitor(duration_s=2.0, max_position_m=0.2, max_speed_mps=0.2)
    with pytest.raises(TypeError):
        HoldMonitor(duration_s=10.0, max_position_m=0.2, max_speed_mps=0.2, grace_s=0.0)
    with pytest.raises(AssertionError, match="No hold samples"):
        HoldMonitor(duration_s=10.0, max_position_m=0.2, max_speed_mps=0.2).result()


def test_count_visits_counts_separate_passes_with_hysteresis() -> None:
    from sim_bringup.checks import count_visits

    path = [(0.0, 0.0), (0.0, 1.9), (0.0, 2.1), (0.0, 1.8), (0.0, 1.0), (0.0, 0.0), (0.0, 2.0)]
    assert count_visits(path, (0.0, 2.0), enter_m=0.35, leave_m=0.8) == 2
    # Lingering at the enter boundary is one visit.
    assert count_visits([(0.0, 1.66), (0.0, 1.5), (0.0, 1.7)], (0.0, 2.0), enter_m=0.35, leave_m=0.8) == 1
    assert count_visits([(0.0, 0.0)], (0.0, 2.0), enter_m=0.35, leave_m=0.8) == 0
    with pytest.raises(ValueError, match="enter_m < leave_m"):
        count_visits(path, (0.0, 2.0), enter_m=0.8, leave_m=0.35)
    with pytest.raises(ValueError, match="same number of coordinates"):
        count_visits([(0.0, 0.0, 1.0)], (0.0, 2.0), enter_m=0.35, leave_m=0.8)
