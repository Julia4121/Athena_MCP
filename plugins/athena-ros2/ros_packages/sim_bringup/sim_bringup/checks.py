"""Pure checks for recorded flight samples, usable in tests and on saved bags."""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence


class HoldMonitor:
    """Check a timed hold sample by sample, with the timer starting on arrival.

    Feed it (time_s, position_error_m, speed_mps) in sim or PX4 time from the
    moment the vehicle arrives at the hold point, for example from
    atlas_bringup's FlightSession.feature_phase on_sample callback, and use
    ``done`` as the phase's until condition. The first sample starts the timer, and the
    hold is complete duration_s later; nothing waits for the vehicle to settle.
    Samples in the first ARRIVAL_GRACE_S seconds absorb the arrival overshoot
    and are not checked. A later sample outside the limits raises
    AssertionError. This is how Athena measures a planned hold: the grace is
    fixed, and the timer never waits for the vehicle to settle.
    """

    ARRIVAL_GRACE_S = 2.0

    def __init__(
        self,
        *,
        duration_s: float,
        max_position_m: float,
        max_speed_mps: float,
    ) -> None:
        grace_s = self.ARRIVAL_GRACE_S
        if duration_s <= grace_s:
            raise ValueError(f"duration_s must be longer than the {grace_s:g} s arrival grace.")
        self.duration_s = duration_s
        self.max_position_m = max_position_m
        self.max_speed_mps = max_speed_mps
        self.grace_s = grace_s
        self._start: float | None = None
        self._last_time: float | None = None
        self._checked = 0
        self._max_error = 0.0
        self._max_speed = 0.0
        self._result: dict[str, float] | None = None

    @property
    def done(self) -> bool:
        return self._result is not None

    def add(self, time_s: float, position_error_m: float, speed_mps: float) -> bool:
        """Record one sample and return whether the full hold has been observed."""

        if self._result is not None:
            return True
        if self._start is None:
            self._start = time_s
        self._last_time = time_s
        elapsed = time_s - self._start
        if elapsed >= self.grace_s:
            if position_error_m > self.max_position_m or speed_mps > self.max_speed_mps:
                raise AssertionError(
                    f"Hold broke {elapsed:.2f} s into the {self.duration_s:g} s hold "
                    f"(after the {self.grace_s:g} s arrival grace): position error "
                    f"{position_error_m:.3f} m (limit {self.max_position_m:g}), "
                    f"speed {speed_mps:.3f} m/s (limit {self.max_speed_mps:g})."
                )
            self._checked += 1
            self._max_error = max(self._max_error, position_error_m)
            self._max_speed = max(self._max_speed, speed_mps)
        if elapsed >= self.duration_s:
            self._result = {
                "start_s": self._start,
                "end_s": time_s,
                "duration_s": elapsed,
                "grace_s": self.grace_s,
                "checked_samples": self._checked,
                "max_position_error_m": self._max_error,
                "max_speed_mps": self._max_speed,
            }
            return True
        return False

    def result(self) -> dict[str, float]:
        """Return the hold summary, or raise AssertionError explaining why it is incomplete."""

        if self._result is not None:
            return self._result
        if self._start is None or self._last_time is None:
            raise AssertionError("No hold samples were recorded.")
        raise AssertionError(
            f"Hold lasted {self._last_time - self._start:.2f} s of {self.duration_s:g} s "
            "before samples ended."
        )


def check_hold(
    samples: Iterable[tuple[float, float, float]],
    *,
    duration_s: float,
    max_position_m: float,
    max_speed_mps: float,
) -> dict[str, float]:
    """Check a recorded hold with HoldMonitor, for example on samples read from a saved bag.

    The first sample is the arrival at the hold point.
    """

    monitor = HoldMonitor(
        duration_s=duration_s,
        max_position_m=max_position_m,
        max_speed_mps=max_speed_mps,
    )
    for time_s, error_m, speed_mps in samples:
        if monitor.add(time_s, error_m, speed_mps):
            break
    return monitor.result()


def count_visits(
    path: Iterable[Sequence[float]],
    target: Sequence[float],
    *,
    enter_m: float,
    leave_m: float,
) -> int:
    """Count separate visits of a recorded path to a planned point.

    A visit starts when the path comes within enter_m of target and ends once
    it is farther than leave_m, so lingering near the edge counts once. Pass
    points and target with the same number of coordinates, for example
    (north, east) samples relative to the planned origin. Use it to derive a
    completion count from the flown path, such as visits to each loop's far
    point or to each waypoint, independently of the count the application reports.
    """

    if not (0 < enter_m < leave_m) or not all(map(math.isfinite, (enter_m, leave_m))):
        raise ValueError("count_visits needs 0 < enter_m < leave_m.")
    visits, inside = 0, False
    for point in path:
        if len(point) != len(target):
            raise ValueError("Path points and target need the same number of coordinates.")
        distance = math.dist(point, target)
        if not inside and distance <= enter_m:
            visits, inside = visits + 1, True
        elif inside and distance > leave_m:
            inside = False
    return visits
