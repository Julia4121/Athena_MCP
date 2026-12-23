"""Safety rules for one flight session: ``AAA`` or ``Open``.

The policy is the only place where AAA flights (and their Gazebo replays) and
simulation-only Gazebo tests differ. ``AAA`` is the default. ``Open`` can only
be built inside Athena's isolated simulation, so a misconfigured deployment
ends up with more restrictions, never fewer.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import ClassVar

from .config import isolated_simulation_directory
from .fence import FENCE_TOLERANCE_M


@dataclass(frozen=True)
class FlightPolicy:
    """Limits the flight session and the feature guard apply.

    ``None`` means no limit. Build ``Open`` with ``FlightPolicy.open()``.
    """

    name: str
    # Height above Home; the session subtracts the launch height above Home.
    max_up_m: float | None
    # Launch circle used only when no saved fence is given.
    max_horizontal_m: float | None
    max_speed_mps: float | None
    max_tolerance_m: float | None
    fence_tolerance_m: float = FENCE_TOLERANCE_M
    # Every arm after the first needs a fresh operator confirmation.
    rearm_confirmation: bool = True
    # The Vicon bridge owns the estimator inputs at AAA.
    estimator_inputs: bool = False
    # Test-only tools that provoke PX4 failsafes, such as stop_offboard_stream.
    failsafe_tools: bool = False
    feature_setpoint_horizontal_mps: float | None = 1.0
    feature_setpoint_vertical_mps: float | None = 0.5
    # Measured limits sit below the runner's 2 m/s and 1 m/s landing guard.
    feature_measured_horizontal_mps: float | None = 1.5
    feature_measured_vertical_mps: float | None = 0.8
    # Atlas takes over before PX4's 1 s Offboard-loss failsafe would.
    feature_stream_timeout_seconds: float | None = 0.5
    # Gentle touchdowns: within this height of the ground, descent is limited.
    touchdown_band_m: float | None = 0.5
    touchdown_setpoint_descent_mps: float | None = 0.3
    touchdown_measured_descent_mps: float | None = 0.5

    AAA: ClassVar[FlightPolicy]

    def __post_init__(self) -> None:
        if self.name not in {"AAA", "Open"}:
            raise ValueError(f"Unknown flight policy {self.name!r}")
        if self.name == "Open" and isolated_simulation_directory() is None:
            raise RuntimeError(
                "The Open flight policy is only available inside Athena's isolated "
                "simulation; AAA flights use FlightPolicy.AAA"
            )

    @property
    def is_open(self) -> bool:
        return self.name == "Open"

    @classmethod
    def open(cls) -> FlightPolicy:
        """No geofence or limits, for simulation-only Gazebo tests."""

        return cls(
            name="Open",
            max_up_m=None,
            max_horizontal_m=None,
            max_speed_mps=None,
            max_tolerance_m=None,
            rearm_confirmation=False,
            estimator_inputs=True,
            failsafe_tools=True,
            feature_setpoint_horizontal_mps=None,
            feature_setpoint_vertical_mps=None,
            feature_measured_horizontal_mps=None,
            feature_measured_vertical_mps=None,
            # PX4's own Offboard-loss failsafe decides, so tests can observe it.
            feature_stream_timeout_seconds=None,
            touchdown_band_m=None,
            touchdown_setpoint_descent_mps=None,
            touchdown_measured_descent_mps=None,
        )


FlightPolicy.AAA = FlightPolicy(
    name="AAA",
    max_up_m=2.3,  # 0.2 m below AAA's 2.5 m vertical fence.
    # Without a saved fence, targets stay inside a circle that fits the
    # original AAA fence. With one, every target is checked against the polygon.
    max_horizontal_m=3.0,
    max_speed_mps=1.0,
    max_tolerance_m=0.5,
)
