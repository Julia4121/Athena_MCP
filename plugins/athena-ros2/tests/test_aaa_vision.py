"""Simulated AAA replays read AAA's Vicon-only estimator from the drone_platform checkout."""

from __future__ import annotations

import textwrap
from pathlib import Path

import pytest

from athena_ros2.simulation.aaa_vision import aaa_vicon_origin, aaa_vision_parameters
from athena_ros2.workspace import CONTAINER_PLATFORM


def _platform(root: Path) -> Path:
    (root / "aaa_launching").mkdir(parents=True)
    (root / "config.py").write_text("import re\nAAA_VICON_ORIGIN = (47.4023749, 8.6114852, 0.0)\n")
    (root / "aaa_launching/prepare_px4_vicon_room.py").write_text(textwrap.dedent("""\
        from pymavlink import mavutil
        INT32 = mavutil.mavlink.MAV_PARAM_TYPE_INT32
        PREFLIGHT_PARAMS = (
            ParamSpec("UXRCE_DDS_DOM_ID", AAA_ROS_DOMAIN_ID, INT32),
            ParamSpec("MPC_THR_HOVER", 0.31, REAL32),
            ParamSpec("EKF2_BARO_CTRL", 0, INT32),
            ParamSpec("COM_ARM_BAT_MIN", 0.35, REAL32),
            ParamSpec("BAT_LOW_THR", 0.25, REAL32),
            ParamSpec("BAT_CRIT_THR", 0.15, REAL32),
            ParamSpec("BAT_EMERGEN_THR", 0.03, REAL32),
            ParamSpec("COM_LOW_BAT_ACT", 2, INT32),
            ParamSpec("COM_FLTT_LOW_ACT", 1, INT32),
            ParamSpec("RTL_RETURN_ALT", 1.5, REAL32),
            ParamSpec("RTL_DESCEND_ALT", 1.5, REAL32),
        )
        EXTERNAL_VISION_POSITION_MODE_PARAMS = (
            ParamSpec("EKF2_EV_CTRL", 11, INT32),
            ParamSpec("EKF2_HGT_REF", 3, INT32),
            ParamSpec("COM_ARM_WO_GPS", 1, INT32),
        )
        """))
    return root


def test_px4_settings_come_from_the_launcher_without_importing_it(tmp_path):
    scripts = _platform(tmp_path)
    assert aaa_vision_parameters(scripts) == {
        "EKF2_EV_CTRL": 11, "EKF2_HGT_REF": 3, "COM_ARM_WO_GPS": 1, "EKF2_BARO_CTRL": 0, "EKF2_GPS_CTRL": 0,
        "COM_ARM_BAT_MIN": 0.35, "BAT_LOW_THR": 0.25, "BAT_CRIT_THR": 0.15, "BAT_EMERGEN_THR": 0.03,
        "COM_LOW_BAT_ACT": 2, "COM_FLTT_LOW_ACT": 1, "RTL_RETURN_ALT": 1.5, "RTL_DESCEND_ALT": 1.5,
        "MPC_THR_HOVER": 0.31,
    }
    assert aaa_vicon_origin(scripts) == (47.4023749, 8.6114852, 0.0)


def test_a_launcher_without_external_vision_is_rejected(tmp_path):
    scripts = _platform(tmp_path)
    path = scripts / "aaa_launching/prepare_px4_vicon_room.py"
    path.write_text(path.read_text().replace('"EKF2_EV_CTRL"', '"EKF2_EV_OFF"'))
    with pytest.raises(ValueError, match="does not configure PX4 external vision"):
        aaa_vision_parameters(scripts)


@pytest.mark.parametrize("name", ["COM_ARM_BAT_MIN", "MPC_THR_HOVER"])
def test_a_launcher_missing_a_required_preflight_parameter_is_rejected(tmp_path, name):
    scripts = _platform(tmp_path)
    path = scripts / "aaa_launching/prepare_px4_vicon_room.py"
    path.write_text(path.read_text().replace(f'"{name}"', '"UNRELATED_PARAM"'))
    with pytest.raises(ValueError, match=f"does not set {name}"):
        aaa_vision_parameters(scripts)


@pytest.mark.skipif(not (CONTAINER_PLATFORM / "scripts/config.py").is_file(), reason="needs the drone_platform checkout")
def test_the_real_launcher_enables_vision_position_height_and_yaw():
    parameters = aaa_vision_parameters(CONTAINER_PLATFORM / "scripts")
    assert parameters["EKF2_EV_CTRL"] == 11 and parameters["EKF2_HGT_REF"] == 3
    assert parameters["EKF2_GPS_CTRL"] == 0
    assert parameters["COM_ARM_BAT_MIN"] == 0.35 and parameters["COM_LOW_BAT_ACT"] == 2
