"""The ROS 2 development skill's feature template deploys as is and keeps simulation time off by default."""

from __future__ import annotations

import ast
import shutil
import subprocess
from pathlib import Path

from athena_ros2.aaa import workflow as aaa

TEMPLATE = Path(__file__).resolve().parents[1] / "skills/ros2-development/assets/feature-template"
PACKAGE = "athena_feature_template"


def test_template_passes_the_deployment_standalone_check(tmp_path) -> None:
    checkout = tmp_path / "feature"
    shutil.copytree(TEMPLATE, checkout, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
    subprocess.run(["git", "init", "-q", "-b", "main"], cwd=checkout, check=True)
    subprocess.run(["git", "add", "-A"], cwd=checkout, check=True)
    aaa._require_standalone_feature(checkout, PACKAGE)


def test_template_node_needs_only_vehicle_packages() -> None:
    modules = set()
    for path in (TEMPLATE / PACKAGE).glob("*.py"):
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            if isinstance(node, ast.Import | ast.ImportFrom):
                modules.update(
                    (node.module if isinstance(node, ast.ImportFrom) else alias.name).split(".")[0]
                    for alias in node.names
                )
    assert modules <= {"__future__", "math", "re", "time", "rclpy", "px4_msgs", "geometry_msgs", PACKAGE}


def test_template_launch_defaults_to_wall_time() -> None:
    launch = (TEMPLATE / "launch/feature.launch.py").read_text(encoding="utf-8")
    assert 'DeclareLaunchArgument("use_sim_time", default_value="false"' in launch
