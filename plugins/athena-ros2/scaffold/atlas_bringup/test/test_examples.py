"""The bundled AAA examples are valid plans, and the Python one checks holds in Vicon."""

import importlib.util
import json
import math
from pathlib import Path

import pytest
from atlas_bringup.scenario_plan import portable_digest

EXAMPLES = Path(__file__).resolve().parents[3] / "examples/aaa"
HEADING_LINE = EXAMPLES / "aaa-vicon-heading-line-1m-hover-v1"


def _scenario(folder: Path) -> dict:
    return json.loads((folder / "manifest.json").read_text(encoding="utf-8"))["scenarios"][0]


@pytest.fixture(scope="module")
def heading_line():
    spec = importlib.util.spec_from_file_location("heading_line", HEADING_LINE / "scenario.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_examples_are_one_portable_and_one_python_scenario():
    assert portable_digest(_scenario(EXAMPLES / "aaa_vicon_origin_hover_land_v1")) is not None
    scenario = _scenario(HEADING_LINE)
    assert portable_digest(scenario) is None
    assert scenario["monitor_flight_health"] is True


def test_heading_line_steps_match_the_manifest(heading_line):
    planned = [step["step_id"] for step in _scenario(HEADING_LINE)["steps"]]
    assert planned == ["preflight-route", "takeoff-hover", *(step for step, _ in heading_line.LEGS)]


def test_vicon_checks_the_flown_line_against_the_takeoff_yaw(heading_line):
    # Facing Vicon +Y (alternative fence): the first leg ends near +2 m in y.
    ground = (11.4, -0.05, 0.06, math.pi / 2)
    first = (11.55, 1.95, 1.1, math.pi / 2 + 0.05)
    line_yaw = heading_line.vicon_line_yaw(ground, first)
    assert math.degrees(line_yaw) == pytest.approx(85.7, abs=0.1)
    errors = heading_line.vicon_line_error(ground, first, 2.0, line_yaw)
    assert errors["cross_m"] == pytest.approx(0.0, abs=1e-9)
    assert errors["height_m"] == pytest.approx(0.04)
    behind = heading_line.vicon_line_error(ground, (11.25, -2.05, 1.0, math.pi / 2), -2.0, line_yaw)
    assert abs(behind["cross_m"]) < 0.01
    with pytest.raises(RuntimeError, match="Vicon hold is outside tolerance"):
        heading_line.vicon_line_error(ground, (11.4, -2.05, 1.06, 0.0), -2.0, line_yaw)
    with pytest.raises(RuntimeError, match="degrees from the Vicon takeoff yaw"):
        heading_line.vicon_line_yaw(ground, (12.4, 1.7, 1.0, math.pi / 2))
