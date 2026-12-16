"""Read the AAA PX4 settings shared with Gazebo from the drone_platform checkout.

At AAA, PX4 has no GNSS. It fuses Vicon as external vision for position, height,
and yaw, with its global origin at the Vicon origin. The AAA launcher sets these
values; reading them from the same files keeps the simulated replay in step.
"""

from __future__ import annotations

import ast
import math
from pathlib import Path

PLATFORM_SCRIPTS = Path("/opt/drone_platform/scripts")
# The Gazebo drone has a GNSS receiver; the AAA drone has none indoors.
SIMULATION_ONLY_PARAMETERS = {"EKF2_GPS_CTRL": 0}
# Match the hardware profile for battery behavior, Return heights, and hover thrust.
MATCHED_PREFLIGHT_PARAMETERS = frozenset({
    "COM_ARM_BAT_MIN",
    "BAT_LOW_THR",
    "BAT_CRIT_THR",
    "BAT_EMERGEN_THR",
    "COM_LOW_BAT_ACT",
    "COM_FLTT_LOW_ACT",
    "RTL_RETURN_ALT",
    "RTL_DESCEND_ALT",
    "MPC_THR_HOVER",
})


def _assignments(path: Path) -> dict[str, ast.expr]:
    tree = ast.parse(path.read_text(encoding="utf-8"), str(path))
    return {
        node.targets[0].id: node.value
        for node in tree.body
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name)
    }


def aaa_vision_parameters(scripts: Path = PLATFORM_SCRIPTS) -> dict[str, int | float]:
    """Read shared PX4 settings and disable simulated GNSS for the replay."""

    path = scripts / "aaa_launching/prepare_px4_vicon_room.py"
    assignments = _assignments(path)
    parameters: dict[str, int | float] = {}
    for group in ("EXTERNAL_VISION_POSITION_MODE_PARAMS", "PREFLIGHT_PARAMS"):
        node = assignments.get(group)
        if not isinstance(node, ast.Tuple):
            raise ValueError(f"{path} no longer defines {group}")  # noqa: TRY004 - a changed platform file
        for spec in node.elts:
            if not (isinstance(spec, ast.Call) and len(spec.args) >= 2):
                continue
            name = ast.literal_eval(spec.args[0])
            if (
                group == "EXTERNAL_VISION_POSITION_MODE_PARAMS"
                or name.startswith("EKF2_")
                or name in MATCHED_PREFLIGHT_PARAMETERS
            ):
                parameters[name] = ast.literal_eval(spec.args[1])
    if parameters.get("EKF2_EV_CTRL") is None:
        raise ValueError(f"{path} does not configure PX4 external vision")
    if missing := sorted(MATCHED_PREFLIGHT_PARAMETERS - parameters.keys()):
        raise ValueError(f"{path} does not set {', '.join(missing)}")
    return {**parameters, **SIMULATION_ONLY_PARAMETERS}


def aaa_vicon_origin(scripts: Path = PLATFORM_SCRIPTS) -> tuple[float, float, float]:
    """PX4's global origin at AAA: the Vicon origin's latitude, longitude, and altitude."""

    path = scripts / "config.py"
    node = _assignments(path).get("AAA_VICON_ORIGIN")
    origin = tuple(float(value) for value in ast.literal_eval(node)) if node is not None else ()
    if len(origin) != 3 or not all(math.isfinite(value) for value in origin):
        raise ValueError(f"{path} does not define a finite AAA_VICON_ORIGIN")
    return origin
