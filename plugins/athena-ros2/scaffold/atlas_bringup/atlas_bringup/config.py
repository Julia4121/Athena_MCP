"""Dashboard and operator-confirmation settings for Atlas runs."""

DASHBOARD_BIND_HOST_ENVIRONMENT_VARIABLE = "ATLAS_DASHBOARD_BIND_HOST"
DASHBOARD_BIND_HOST_DEFAULT = "127.0.0.1"
DASHBOARD_PORT_ENVIRONMENT_VARIABLE = "ATLAS_DASHBOARD_PORT"
DASHBOARD_PORT_DEFAULT = 8765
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

RUNNER_CONFIRMATION_TIMEOUT_SECONDS = None
RUNNER_ARM_AUTH_TIMEOUT_SECONDS = 11.0
EMERGENCY_LAND_CONFIRM_TIMEOUT_SECONDS = 90.0
RUNNER_DASHBOARD_BRIDGE_URL = "http://127.0.0.1:8765"
DASHBOARD_UI_URL = "http://127.0.0.1:8081"
ORIGIN_HORIZONTAL_TOLERANCE_M = 0.15
ORIGIN_YAW_TOLERANCE_DEG = 10.0
ORIGIN_STABLE_SECONDS = 2.0
VICON_STALE_SECONDS = 0.25
PX4_STALE_SECONDS = 3.0
# The observed ROS publication gap can exceed eight seconds while position
# and control telemetry continue. New asserted flags still fail immediately.
PX4_FAILSAFE_STALE_SECONDS = 10.0
