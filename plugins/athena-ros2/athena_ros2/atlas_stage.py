"""Stage the same committed Atlas scenario for simulation and AAA."""

import json
import re
import shutil
from pathlib import Path

from athena_ros2.paths import ATLAS_BRINGUP
from athena_ros2.workspace import git
from ros_packages.atlas_bringup.atlas_bringup.scenario_plan import (
    compile_scenario,
    portable_digest,
)


def read_scenario(manifest: Path, scenario_id: str, package: str) -> dict:
    document = json.loads(manifest.read_text(encoding="utf-8"))
    scenarios = document.get("scenarios") if isinstance(document, dict) else None
    if not isinstance(scenarios, list) or len(scenarios) != 1 or not isinstance(scenarios[0], dict):
        raise ValueError("The AAA feature manifest must contain one scenario.")
    scenario = scenarios[0]
    if scenario.get("scenario_id") != scenario_id:
        raise ValueError(f"Scenario {scenario_id!r} is missing from {manifest}")
    if scenario.get("feature_package") != package:
        raise ValueError("AAA scenario must identify the deployed feature_package")
    if not isinstance(document.get("recording_topics"), list) or not isinstance(scenario.get("steps"), list):
        raise ValueError("The AAA manifest must define recording_topics and scenario steps")  # noqa: TRY004 - malformed input is a value error to callers
    deadline = scenario.get("scenario_deadline_seconds")
    if type(deadline) is not int or deadline <= 0:
        raise ValueError("The AAA scenario must define a positive scenario_deadline_seconds")
    return scenario


def stage_atlas(
    job_dir: Path, checkout: Path, sha: str, scenario_id: str, feature_package: str,
) -> tuple[Path, Path]:
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,80}", scenario_id):
        raise ValueError("Invalid AAA scenario_id")
    source = f"{sha}:athena/aaa/{scenario_id}"
    manifest_text = git(checkout, "show", f"{source}/manifest.json")
    package = shutil.copytree(
        ATLAS_BRINGUP, job_dir / "atlas_bringup",
        ignore=shutil.ignore_patterns("__pycache__", "*.pyc"),
    )
    manifest = package / "config/scenario_manifest.json"
    manifest.write_text(manifest_text + "\n", encoding="utf-8")
    scenario = read_scenario(manifest, scenario_id, feature_package)
    if portable_digest(scenario) is None:
        module_text = git(checkout, "show", f"{source}/scenario.py")
        module = package / "atlas_bringup/scenarios" / f"{scenario_id}.py"
        try:
            compile_scenario(module_text, f"{source}/scenario.py")
        except SyntaxError as exc:
            raise ValueError(f"Invalid Atlas scenario Python in {source}/scenario.py: {exc}") from exc
        module.write_text(module_text + "\n", encoding="utf-8")
    return package, manifest


def atlas_build_args(package: str, install: str) -> list[str]:
    job_dir = Path(package).parent
    return [
        "colcon", "--log-base", str(job_dir / "atlas_colcon_logs"), "build", "--base-paths", package,
        "--packages-select", "atlas_bringup", "--build-base", str(job_dir / "atlas_build"),
        "--install-base", install,
    ]
