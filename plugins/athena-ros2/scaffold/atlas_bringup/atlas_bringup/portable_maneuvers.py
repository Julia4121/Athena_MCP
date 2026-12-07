"""Typed flight commands shared by simulated and physical dev-drone scenarios."""

from __future__ import annotations

import hashlib
import json
import math
import re
import time
from collections.abc import Mapping
from pathlib import Path
from typing import Any

from .flight import (
    FEATURE_HANDOVER_SECONDS,
    FEATURE_MAX_DURATION_SECONDS,
    FeatureRegion,
    FlightSession,
    Pose,
)

MODES = {"position", "offboard", "altitude"}
ACTIONS = {
    "takeoff", "goto", "move_relative", "turn", "hover", "set_mode", "land",
    "feature_flight",
}
FEATURE_RETURN_MODES = {"position", "altitude"}
IDENTIFIER = re.compile(r"[A-Za-z][A-Za-z0-9_]*")


def maneuver_digest(scenario: Mapping[str, Any]) -> str:
    """Bind the ordered commands and budgets to the shared implementation."""
    digest = hashlib.sha256()
    for name in ("portable_maneuvers.py", "flight.py"):
        digest.update(Path(__file__).with_name(name).read_bytes())
    program = {
        "scenario_id": scenario["scenario_id"],
        "scenario_deadline_seconds": scenario["scenario_deadline_seconds"],
        "steps": [
            (
                step["step_id"],
                step["time_budget_seconds"],
                step.get("maneuver", step["action"]),
            )
            for step in scenario["steps"]
        ],
    }
    digest.update(
        json.dumps(
            program, sort_keys=True, allow_nan=False, separators=(",", ":")
        ).encode()
    )
    return digest.hexdigest()


def maneuver_diagnostics(scenario: Mapping[str, Any]) -> list[str]:
    """Reject maneuvers outside the shared runner's verified command vocabulary."""
    steps = scenario["steps"]
    actions = [step.get("maneuver", step["action"]) for step in steps]
    kinds = [action["kind"] for action in actions]
    errors = []
    if not IDENTIFIER.fullmatch(scenario["scenario_id"]):
        errors.append("Use a Python identifier for a hardware scenario ID.")
    if (
        len(kinds) < 2
        or kinds[0] != "takeoff"
        or kinds[-1] != "land"
        or kinds.count("takeoff") != 1
        or kinds.count("land") != 1
    ):
        errors.append(
            "Hardware scenarios must start with one native takeoff and end with one native land."
        )
    mode = None
    for step, action in zip(steps, actions, strict=True):
        kind = action["kind"]
        prefix = f"{step['step_id']}: "
        if kind == "feature_flight":
            errors.extend(prefix + issue for issue in _feature_flight_issues(step, action, mode))
            mode = action.get("return_mode", "position")
            continue
        if kind in {"takeoff", "goto", "hover", "set_mode"} and "mode" in action:
            mode = action["mode"]
        if kind not in ACTIONS:
            errors.append(
                prefix
                + f"{kind} is simulation-only. Use goto waypoints for a hardware route."
            )
        if ("mode" in action and action["mode"] not in MODES) or action.get(
            "external_offboard"
        ):
            errors.append(
                prefix
                + "The shared runner requires Position, Altitude, or Atlas-owned Offboard."
            )
        if (
            kind in {"goto", "move_relative"}
            and action["speed_mps"] > FlightSession.MAX_SPEED_MPS
        ):
            errors.append(
                prefix + f"Speed exceeds {FlightSession.MAX_SPEED_MPS:g} m/s."
            )
        if (
            kind in {"takeoff", "goto"}
            and not 0 < action["altitude_up_m"] <= FlightSession.MAX_UP_M
        ):
            errors.append(
                prefix
                + f"Flight height must be within (0, {FlightSession.MAX_UP_M:g}] m."
            )
        if kind == "goto":
            coordinates = (
                (action["north_m"], action["east_m"])
                if action.get("north_m") is not None
                else (action["forward_m"], action["right_m"])
            )
            if math.hypot(*coordinates) > FlightSession.MAX_HORIZONTAL_M:
                errors.append(
                    prefix
                    + f"Waypoint exceeds {FlightSession.MAX_HORIZONTAL_M:g} m from launch."
                )
        for key in ("tolerance_m", "height_tolerance_m", "maximum_drift_m"):
            if action.get(key) is not None and not 0 < action[key] <= 0.5:
                errors.append(prefix + f"{key} must be within (0, 0.5] m.")
        if (
            kind == "hover"
            and action["duration_seconds"] >= step["time_budget_seconds"]
        ):
            errors.append(
                prefix
                + "The hover budget must allow settling before its full hold duration."
            )
    return errors


def _feature_flight_issues(
    step: Mapping[str, Any], action: Mapping[str, Any], mode: str | None
) -> list[str]:
    """Check one Offboard handover to the approved feature."""

    issues = []
    if mode not in FEATURE_RETURN_MODES:
        issues.append("A feature flight must start from Position or Altitude mode.")
    if action.get("return_mode", "position") not in FEATURE_RETURN_MODES:
        issues.append("A feature flight must return to Position or Altitude mode.")
    duration = action.get("duration_seconds")
    if (
        not isinstance(duration, (int, float))
        or isinstance(duration, bool)
        or not math.isfinite(duration)
        or not 0 < duration <= FEATURE_MAX_DURATION_SECONDS
    ):
        issues.append(
            f"Feature flight duration must be within (0, {FEATURE_MAX_DURATION_SECONDS:g}] s."
        )
    elif step["time_budget_seconds"] < duration + FEATURE_HANDOVER_SECONDS:
        issues.append(
            f"The step budget must allow {FEATURE_HANDOVER_SECONDS:g} s beyond the feature "
            "duration for handover and return."
        )
    try:
        region = FeatureRegion.from_mapping(action["region"])
    except (KeyError, TypeError, ValueError):
        issues.append("A feature flight needs a region with radius_m, min_up_m, and max_up_m.")
    else:
        issues.extend(
            region.issues(
                max_horizontal_m=FlightSession.MAX_HORIZONTAL_M,
                max_up_m=FlightSession.MAX_UP_M,
            )
        )
    return issues


def _rotate(forward: float, right: float, yaw: float) -> tuple[float, float]:
    return forward * math.cos(yaw) - right * math.sin(yaw), forward * math.sin(
        yaw
    ) + right * math.cos(yaw)


def execute_maneuver(
    flight: FlightSession, action: Mapping[str, Any], deadline: float
) -> dict[str, Any]:
    """Execute the exact same maneuver with either runner's flight session."""

    def remaining() -> float:
        seconds = deadline - time.monotonic()
        if seconds <= 0:
            raise TimeoutError("The shared maneuver exhausted its time budget")
        return seconds

    kind = action["kind"]
    if kind == "feature_flight":
        return flight.feature_flight(
            action["duration_seconds"],
            FeatureRegion.from_mapping(action["region"]),
            return_mode=action.get("return_mode", "position"),
            timeout_seconds=remaining(),
        )
    if kind == "takeoff":
        result = flight.takeoff(action["altitude_up_m"], timeout_seconds=remaining())
        result["mode_change"] = flight.set_mode(
            action["mode"], timeout_seconds=remaining()
        )
        return result
    if kind == "land":
        return flight.land(timeout_seconds=remaining())
    if kind == "set_mode":
        return flight.set_mode(action["mode"], timeout_seconds=remaining())
    if kind in {"goto", "hover"} and flight.mode != action["mode"]:
        flight.set_mode(action["mode"], timeout_seconds=remaining())
    if kind == "hover":
        return flight.hold(
            action["duration_seconds"],
            tolerance_m=action["maximum_drift_m"],
            height_tolerance_m=action.get("height_tolerance_m"),
            timeout_seconds=remaining(),
        )
    if kind == "goto":
        north, east = action.get("north_m"), action.get("east_m")
        if north is None:
            north, east = _rotate(
                action["forward_m"], action["right_m"], flight.launch_heading_rad
            )
        pose = Pose(north, east, action["altitude_up_m"])
        return flight.goto(
            pose,
            speed_mps=action["speed_mps"],
            tolerance_m=action["tolerance_m"],
            height_tolerance_m=action.get("height_tolerance_m"),
            settling_seconds=action["settling_seconds"],
            timeout_seconds=remaining(),
        )
    if kind in {"move_relative", "turn"}:
        current = flight.pose()
        if kind == "turn":
            sign = 1 if action["direction"] == "clockwise" else -1
            return flight.turn_to(
                current.yaw_rad + sign * math.radians(action["angle_degrees"]),
                tolerance_degrees=action["tolerance_degrees"],
                timeout_seconds=remaining(),
            )
        forward, right = {
            "forward": (1, 0),
            "backward": (-1, 0),
            "left": (0, -1),
            "right": (0, 1),
        }[action["direction"]]
        north, east = _rotate(forward, right, current.yaw_rad)
        return flight.goto(
            Pose(
                current.north_m + north * action["distance_m"],
                current.east_m + east * action["distance_m"],
                current.up_m,
                current.yaw_rad,
            ),
            speed_mps=action["speed_mps"],
            tolerance_m=action["tolerance_m"],
            timeout_seconds=remaining(),
        )
    raise ValueError(f"Unsupported shared maneuver {kind!r}")
