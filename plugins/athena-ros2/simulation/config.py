"""Runtime constants shared by the simulation tools."""

from pathlib import Path
from typing import Literal

PLUGIN_ROOT = Path(__file__).resolve().parents[1]
MODEL_ROOT = PLUGIN_ROOT / "models"
# Starts a feature's launch and kills it when Atlas takes over. Gazebo runs it
# from sim_bringup; the AAA workflow copies it into the Pi's test-run folder.
FEATURE_SUPERVISOR = PLUGIN_ROOT / "scaffold/sim_bringup/sim_bringup/feature_supervisor.py"
ENVIRONMENT_MODELS = MODEL_ROOT / "environments"

DroneModel = Literal["x500", "dev_drone"]
TestKind = Literal["flight", "failsafe", "diagnostic"]
DEV_DRONE_SDF = MODEL_ROOT / "dev_drone" / "model.sdf"
DEV_DRONE_PX4_PARAMETERS: dict[str, int | float] = {
    # Dev CAD rotor centers in PX4's forward-right-down frame and motor order.
    "CA_ROTOR0_PX": 0.092049,
    "CA_ROTOR0_PY": 0.126569,
    "CA_ROTOR1_PX": -0.092049,
    "CA_ROTOR1_PY": -0.114722,
    "CA_ROTOR2_PX": 0.092049,
    "CA_ROTOR2_PY": -0.126569,
    "CA_ROTOR3_PX": -0.092049,
    "CA_ROTOR3_PY": 0.114722,
    # Match the armed motor speed range used by the Dev Gazebo model.
    "SIM_GZ_EC_MIN1": 200,
    "SIM_GZ_EC_MIN2": 200,
    "SIM_GZ_EC_MIN3": 200,
    "SIM_GZ_EC_MIN4": 200,
    "SIM_GZ_EC_MAX1": 2105,
    "SIM_GZ_EC_MAX2": 2105,
    "SIM_GZ_EC_MAX3": 2105,
    "SIM_GZ_EC_MAX4": 2105,
    "MPC_THR_HOVER": 0.32,
    "BAT1_N_CELLS": 4,
    "BAT1_V_CHARGED": 4.05,
    "BAT1_V_EMPTY": 3.6,
}

STARTUP_TIMEOUT_SECONDS = 240
TEST_TIMEOUT_SECONDS = 600
MAX_TEST_TIMEOUT_SECONDS = 1800
SHUTDOWN_GRACE_SECONDS = 8

FURNITURE_FOOTPRINTS_M = {
    "cardboard_box": (0.60, 0.50),
    "table": (1.70, 1.00),
    "chair": (1.00, 1.00),
}
FURNITURE_MODELS = {
    "cardboard_box": "cardboard_box",
    "table": "Table",
    "chair": "Office Chair",
}
