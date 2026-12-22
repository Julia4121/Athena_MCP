"""Built-in defaults for the Athena plugin's repository, development, and test workflows."""

from typing import Literal

from athena_ros2.paths import PLUGIN_ROOT
from ros_packages.atlas_bringup.atlas_bringup import config as atlas_config

# Repository creation and host checkouts. The workspace itself comes from the
# Codex launch directory, an explicit workspace argument, or ATHENA_WORKSPACE.
GITHUB_OWNER = "Julia4121"
PLATFORM_ROOT = "~/drone_platform"
ATLAS_ROOT = str(PLUGIN_ROOT)
DEPENDENCY_MANIFESTS = ("development.repos", "groundstation.repos", "onboard.repos")

# Development container and shell commands.
DEVELOPMENT_IMAGE = "drone-development-jazzy:latest"
DEVELOPMENT_IDLE_SECONDS = 300
DEVELOPMENT_EXEC_TIMEOUT_SECONDS = 600
DEVELOPMENT_TIMEZONE = "Europe/Zurich"

# Gazebo test options and timing.
DroneModel = Literal["x500", "dev_drone"]
TestKind = Literal["flight", "failsafe", "diagnostic"]
SIMULATION_DRONE_MODEL: DroneModel = "x500"
SIMULATION_TEST_KIND: TestKind = "flight"
SIMULATION_HEADED = True
SIMULATION_BACKGROUND = True
SIMULATION_DISABLE_RENDERING_SENSORS = False
SIMULATION_STARTUP_TIMEOUT_SECONDS = 240
SIMULATION_TEST_TIMEOUT_SECONDS = 600
SIMULATION_MAX_TEST_TIMEOUT_SECONDS = 1800
SIMULATION_SHUTDOWN_GRACE_SECONDS = 8

# AeroAquaArena connectivity.
AAA_PI = "192.168.200.28"
HOTSPOT_PI = "10.42.0.92"
HOTSPOT_PROFILE = "DronePiNet"
LAPTOP_HOTSPOT_PROFILE = "drone-pi-usb-hotspot"
VICON_PROFILES = ("vicon-flyingroom-5g2", "vicon-flyingroom-5g")

# The staged Atlas package also uses these settings when it runs independently.
AAA_FENCE_PROFILE = atlas_config.DEFAULT_FENCE_PROFILE
AAA_DASHBOARD_URL = atlas_config.DASHBOARD_UI_URL
AAA_BRIDGE_HOST = atlas_config.BRIDGE_BIND_HOST_DEFAULT
AAA_BRIDGE_PORT = atlas_config.BRIDGE_PORT_DEFAULT
AAA_BRIDGE_URL = atlas_config.BRIDGE_URL
