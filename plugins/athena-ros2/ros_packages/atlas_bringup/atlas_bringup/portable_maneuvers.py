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

from .feature_guard import allowed_feature_modes
from .fence import FENCE_TOLERANCE_M
from .flight import (
    FEATURE_HANDOVER_SECONDS,
    FEATURE_START_TIMEOUT_SECONDS,
    FeatureRegion,
    FlightSession,
    Pose,
)

MODES = {"position", "offboard", "altitude"}
ACTIONS = {
    "takeoff", "goto", "move_relative", "turn", "hover", "set_mode", "land",
    "feature_phase",
}
TAKEOFF_METHODS = {"native", "stick"}
FEATURE_RETURN_MODES = {"position", "altitude"}
# Every module whose code flies a portable scenario; a change invalidates scenario passes.
FLIGHT_CODE = (
    "portable_maneuvers.py", "flight.py", "flight_px4.py", "flight_policy.py",
    "feature_guard.py", "fence.py",
)
IDENTIFIER = re.compile(r"[A-Za-z][A-Za-z0-9_]*")


def maneuver_digest(scenario: Mapping[str, Any]) -> str:
    """Bind the ordered commands and budgets to the shared implementation."""
    digest = hashlib.sha256()
    for name in FLIGHT_CODE:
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
    """Reject maneuvers outside the shared runner's verified command vocabulary.

    A hardware scenario starts on the ground and ends landed and disarmed.
    Takeoffs and landings in between may be Atlas's or the feature's.
    """
    steps = scenario["steps"]
    actions = [step.get("maneuver", step["action"]) for step in steps]
    errors = []
    if not IDENTIFIER.fullmatch(scenario["scenario_id"]):
        errors.append("Use a Python identifier for a hardware scenario ID.")
    if not steps:
        errors.append("A hardware scenario needs at least one step.")
    mode = None
    airborne = False
    for step, action in zip(steps, actions, strict=True):
        kind = action["kind"]
        prefix = f"{step['step_id']}: "
        if kind not in ACTIONS:
            message = (
                "feature_flight was replaced by feature_phase." if kind == "feature_flight"
                else f"{kind} is simulation-only. Use goto waypoints for a hardware route."
            )
            errors.append(prefix + message)
            continue
        if kind == "feature_phase":
            errors.extend(prefix + issue for issue in _feature_phase_issues(step, action, mode, airborne))
            airborne = not action.get("ends_landed", False)
            mode = action.get("return_mode", "position") if airborne else None
            continue
        if kind == "takeoff":
            if airborne:
                errors.append(prefix + "A takeoff must start on the ground.")
            method = action.get("method", "native")
            if method not in TAKEOFF_METHODS:
                errors.append(prefix + "Takeoff method must be native or stick.")
            if method == "stick" and action.get("mode") != "position" and action.get("height_tolerance_m") is not None:
                errors.append(prefix + "An explicit stick takeoff height tolerance requires Position mode.")
            airborne = True
        elif kind == "land":
            if not airborne:
                errors.append(prefix + "Landing needs the drone in the air.")
            airborne = False
            mode = None
        elif not airborne:
            errors.append(prefix + f"{kind} needs the drone in the air; take off first.")
        if kind in {"takeoff", "goto", "hover", "set_mode"} and "mode" in action:
            mode = action["mode"]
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
        if kind == "hover" and action.get("altitude_up_m") is not None and (
            mode != "position" or not 0 < action["altitude_up_m"] <= FlightSession.MAX_UP_M
        ):
            errors.append(prefix + f"A hover altitude needs Position mode and must be within (0, {FlightSession.MAX_UP_M:g}] m.")
        # AAA preparation and the flight session check waypoints against the saved fence.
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
    if airborne:
        errors.append(
            "Hardware scenarios must end landed and disarmed: finish with land, or a "
            "feature_phase with ends_landed true."
        )
    return errors


def _positive_number(value: Any) -> bool:
    return (
        isinstance(value, (int, float)) and not isinstance(value, bool)
        and math.isfinite(value) and value > 0
    )


def _feature_phase_issues(
    step: Mapping[str, Any], action: Mapping[str, Any], mode: str | None, airborne: bool,
) -> list[str]:
    """Check one feature phase: who flies, where, and how it ends."""

    issues = []
    if airborne and mode not in FEATURE_RETURN_MODES:
        issues.append("A feature phase in the air must start from Position or Altitude mode.")
    if action.get("return_mode", "position") not in FEATURE_RETURN_MODES:
        issues.append("A feature phase must return to Position or Altitude mode.")
    if not isinstance(action.get("ends_landed", False), bool):
        issues.append("ends_landed must be true or false.")
    try:
        allowed_feature_modes(action.get("allowed_modes"))
    except (TypeError, ValueError) as exc:
        issues.append(str(exc))
    for key in ("duration_seconds", "start_timeout_seconds"):
        if action.get(key) is not None and not _positive_number(action[key]):
            issues.append(f"{key} must be a positive number of seconds.")
    duration = action.get("duration_seconds")
    reserve = (duration if _positive_number(duration) else 0) + FEATURE_HANDOVER_SECONDS
    if step["time_budget_seconds"] < reserve:
        issues.append(
            f"The step budget must allow {FEATURE_HANDOVER_SECONDS:g} s beyond the feature "
            "duration for handover and return."
        )
    try:
        region = FeatureRegion.from_mapping(action.get("region"))
    except (KeyError, TypeError, ValueError) as exc:
        issues.append(f"A feature region is a polygon of [north_m, east_m] corners with optional heights: {exc}")
    else:
        # AAA preparation and the flight session check the region against the saved fence.
        issues.extend(region.issues(ceiling_m=FlightSession.MAX_UP_M, fence=None, tolerance_m=FENCE_TOLERANCE_M))
    return issues


def waypoint_north_east(action: Mapping[str, Any], launch_heading_rad: float) -> tuple[float, float]:
    """Launch-relative north and east of a goto waypoint."""

    if action.get("north_m") is not None:
        return action["north_m"], action["east_m"]
    return _rotate(action["forward_m"], action["right_m"], launch_heading_rad)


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
    if kind == "feature_phase":
        result = flight.feature_phase(
            FeatureRegion.from_mapping(action.get("region")),
            return_mode=action.get("return_mode", "position"),
            duration_seconds=action.get("duration_seconds"),
            start_timeout_seconds=action.get("start_timeout_seconds", FEATURE_START_TIMEOUT_SECONDS),
            timeout_seconds=remaining(),
            allowed_modes=action.get("allowed_modes"),
        )
        landed = result["ended_by"] in {"landed", "land_request"}
        if landed != action.get("ends_landed", False):
            raise RuntimeError(
                f"The feature phase ended by {result['ended_by']}, but the scenario expects it to end "
                + ("landed" if action.get("ends_landed", False) else "in the air")
            )
        return result
    if kind == "takeoff":
        if not flight.armed():
            # After a landing, every re-arm needs a fresh operator confirmation.
            result_arm = flight.arm("position")
        else:
            result_arm = None
        method = action.get("method", "native")
        result = flight.takeoff(
            action["altitude_up_m"], method=method,
            mode=action["mode"], height_tolerance_m=action.get("height_tolerance_m"),
            timeout_seconds=remaining(),
        )
        if method == "stick":
            if action["mode"] == "position":
                # The takeoff already confirmed Position with the sticks parked.
                result["mode_change"] = {"mode": "position"}
            else:
                # Capture the measured pose for the next maneuver.
                result["mode_change"] = flight.set_mode(action["mode"], timeout_seconds=remaining())
        if result_arm is not None:
            result["rearm"] = True
        return result
    if kind == "land":
        return flight.land(timeout_seconds=remaining())
    if kind == "set_mode":
        return flight.set_mode(action["mode"], timeout_seconds=remaining())
    if kind in {"goto", "hover"} and flight.mode != action["mode"]:
        flight.set_mode(action["mode"], timeout_seconds=remaining())
    if kind == "hover":
        if action["mode"] == "position":
            return flight.observe_position_hover(
                action["duration_seconds"],
                tolerance_m=action["maximum_drift_m"],
                height_tolerance_m=action.get("height_tolerance_m"),
                altitude_up_m=action.get("altitude_up_m"),
                timeout_seconds=remaining(),
            )
        return flight.hold(
            action["duration_seconds"],
            tolerance_m=action["maximum_drift_m"],
            height_tolerance_m=action.get("height_tolerance_m"),
            timeout_seconds=remaining(),
        )
    if kind == "goto":
        north, east = waypoint_north_east(action, flight.launch_heading_rad)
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
