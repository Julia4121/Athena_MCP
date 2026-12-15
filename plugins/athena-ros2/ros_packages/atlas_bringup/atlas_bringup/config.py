"""Dashboard and operator-confirmation settings for Atlas runs.

The bridge (``dashboard_bridge``) is this package's ROS-to-HTTP server on port
8765. The dashboard UI on port 8081 is the separate Atlas dashboard that proxies
the bridge and owns PX4 health and operator prompts.
"""

import os
from pathlib import Path

# The environment variable names predate the bridge/UI split; keep them stable.
BRIDGE_BIND_HOST_ENVIRONMENT_VARIABLE = "ATLAS_DASHBOARD_BIND_HOST"
BRIDGE_BIND_HOST_DEFAULT = "127.0.0.1"
BRIDGE_PORT_ENVIRONMENT_VARIABLE = "ATLAS_DASHBOARD_PORT"
BRIDGE_PORT_DEFAULT = 8765
BRIDGE_URL = f"http://127.0.0.1:{BRIDGE_PORT_DEFAULT}"
DASHBOARD_UI_URL = "http://127.0.0.1:8081"
DEFAULT_FENCE_PROFILE = "original"
FENCE_PROFILES = ("original", "alternative")
FENCE_CONFIG_NAME = "fence.json"
DASHBOARD_PROGRESS_TOPIC = "/atlas/dashboard/scenario_progress"
DASHBOARD_POSE_TOPIC_DEFAULT = "/vicon/tas/tas"
DASHBOARD_VEHICLE_CONTROL_MODE_TOPIC_DEFAULT = "/fmu/out/vehicle_control_mode"

DASHBOARD_ROOM = {
    "preset": "TripleA",
    "length_m": 34.0,
    "width_m": 15.5,
    "height_m": 10.8,
    "frame_id": "map",
    "origin_x_m": 0.0,
    "origin_y_m": 0.0,
    "origin_z_m": 0.0,
    "yaw_rad": 0.0,
}

RUNNER_ARM_AUTH_TIMEOUT_SECONDS = 11.0
EMERGENCY_LAND_CONFIRM_TIMEOUT_SECONDS = 90.0
ORIGIN_HORIZONTAL_TOLERANCE_M = 0.15
ORIGIN_YAW_TOLERANCE_DEG = 10.0
ORIGIN_STABLE_SECONDS = 2.0
VICON_STALE_SECONDS = 0.25
PX4_STALE_SECONDS = 3.0
# The observed ROS publication gap can exceed eight seconds while position
# and control telemetry continue. New asserted flags still fail immediately.
PX4_FAILSAFE_STALE_SECONDS = 10.0
# PX4's COM_ARM_BAT_MIN (0.35), set by the AAA launcher and read back before
# flight. PX4 refuses to arm below it; Atlas uses the value only to tell the
# operator: a dashboard warning before approval, then a battery-change prompt
# once PX4 has refused.
PX4_ARM_BATTERY_MIN_PERCENT = 35.0
BATTERY_STALE_SECONDS = 5.0
TOUCHDOWN_SAMPLE_MAX_AGE_SECONDS = 1.5


def px4_health_url(fence_profile: str) -> str:
    return f"{DASHBOARD_UI_URL}/api/atlas/px4-health?profile={fence_profile}"


def isolated_simulation_directory() -> Path | None:
    directory = os.environ.get("ATHENA_SIMULATION_RUN_DIR")
    if (
        directory
        and os.environ.get("ROS_DOMAIN_ID") == "145"
        and os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
        and os.environ.get("GZ_PARTITION", "").startswith("athena_")
    ):
        return Path(directory).resolve()
    return None
