"""Paths to files bundled with the Codex plugin."""

from pathlib import Path

PLUGIN_ROOT = Path(__file__).resolve().parents[1]
ATLAS_BRINGUP = PLUGIN_ROOT / "ros_packages" / "atlas_bringup"
SIM_BRINGUP = PLUGIN_ROOT / "ros_packages" / "sim_bringup"

# Gazebo runs this from sim_bringup, and the AAA workflow copies it to the Pi.
FEATURE_SUPERVISOR = SIM_BRINGUP / "sim_bringup" / "feature_supervisor.py"
