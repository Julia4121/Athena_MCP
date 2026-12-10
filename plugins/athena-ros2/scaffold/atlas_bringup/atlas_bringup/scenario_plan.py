"""Validate an Atlas scenario plan and the simulation pass that replayed it."""

import hashlib
import json
import re
from pathlib import Path

from .feature_guard import ESTIMATOR_TOPICS, FEATURE_PREFIX
from .portable_maneuvers import maneuver_diagnostics, maneuver_digest

SCENARIO_PASS_NAME = "scenario_pass.json"
# The Atlas code that flies a scenario, in the Gazebo replay and at AAA. A pass
# counts only for the Atlas version that will fly it.
ATLAS_FLIGHT_CODE = (
    "config.py", "feature_guard.py", "fence.py", "flight.py", "flight_policy.py", "flight_px4.py",
    "portable_maneuvers.py", "px4_topics.py", "scenario_child.py", "scenario_context.py",
    "scenario_plan.py", "simulate_scenario.py",
)
PX4_INPUT_TOPIC = re.compile(r"^/fmu/in/([a-z0-9_]+?)(_v\d+)?$")
FEATURE_TOPIC = re.compile(rf"^{re.escape(FEATURE_PREFIX)}/")
ATLAS_NODES = frozenset({"/atlas_scenario_supervisor", "/atlas_scenario_child"})


def portable_digest(scenario: dict) -> str | None:
    steps = scenario["steps"]
    if not any(isinstance(step, dict) and "maneuver" in step for step in steps):
        return None
    if not all(isinstance(step, dict) and isinstance(step.get("maneuver"), dict) for step in steps):
        raise ValueError("Every portable scenario step must define a typed maneuver")
    if any(
        not isinstance(step.get("step_id"), str) or type(step.get("time_budget_seconds")) is not int
        or step["time_budget_seconds"] <= 0 for step in steps
    ) or len({step["step_id"] for step in steps}) != len(steps):
        raise ValueError("Portable maneuvers require unique step IDs and positive time budgets")
    if any(step["maneuver"].get("kind") in {"feature_phase", "feature_flight"} for step in steps):
        node = scenario.get("feature_node")
        if not isinstance(node, str) or not re.fullmatch(r"(?:/[A-Za-z_][A-Za-z0-9_]*)+", node):
            raise ValueError("Feature-controlled flight requires the feature's fully qualified ROS feature_node")
    # The shared helper also accepts plans with the action in a standalone field.
    program = {**scenario, "steps": [{"action": step["maneuver"], **step} for step in steps]}
    try:
        issues = maneuver_diagnostics(program)
        digest = maneuver_digest(program)
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError(f"Invalid portable maneuver plan: {exc}") from exc
    if issues:
        raise ValueError(" ".join(issues))
    return digest


def atlas_flight_code_digest() -> str:
    digest = hashlib.sha256()
    for name in ATLAS_FLIGHT_CODE:
        digest.update(name.encode() + b"\0" + Path(__file__).with_name(name).read_bytes() + b"\0")
    return digest.hexdigest()


def scenario_digest(scenario: dict, module_source: str | None) -> str:
    """Identify the manifest entry, a Python scenario's module source, and the Atlas flight code."""

    portable_digest(scenario)  # Reject an invalid portable plan before it can pass.
    text = json.dumps(scenario, sort_keys=True, separators=(",", ":"), allow_nan=False)
    digest = hashlib.sha256(atlas_flight_code_digest().encode() + b"\0" + text.encode())
    if module_source is not None:
        digest.update(b"\0" + module_source.strip().encode())
    return digest.hexdigest()


def scenario_pass(scenario: dict, module_source: str | None, fence_profile: str) -> dict:
    return {
        "status": "passed", "scenario_id": scenario["scenario_id"],
        "scenario_digest": scenario_digest(scenario, module_source),
        "feature_node": scenario.get("feature_node"), "fence_profile": fence_profile,
        "completed_steps": sorted(step["step_id"] for step in scenario["steps"]),
    }


def verify_scenario_pass(scenario: dict, module_source: str | None, evidence: dict) -> None:
    if (
        not isinstance(evidence, dict)
        or evidence.get("status") != "passed"
        or evidence.get("scenario_id") != scenario["scenario_id"]
        or evidence.get("scenario_digest") != scenario_digest(scenario, module_source)
        or evidence.get("feature_node") != scenario.get("feature_node")
        or evidence.get("completed_steps") != sorted(step["step_id"] for step in scenario["steps"])
    ):
        raise ValueError("No complete simulation pass for the staged Atlas scenario")


def publisher_issue(graph, feature_node: str | None) -> str | None:
    """Only Atlas publishes PX4's inputs; the feature reaches PX4 only through Atlas's guard.

    The Vicon bridge may also feed PX4's estimator inputs, but the feature never does.
    """

    def publisher_name(info) -> str:
        return f"{info.node_namespace.rstrip('/')}/{info.node_name}"

    for topic, _types in graph.get_topic_names_and_types():
        if match := PX4_INPUT_TOPIC.fullmatch(topic):
            publishers = {publisher_name(info) for info in graph.get_publishers_info_by_topic(topic)}
            if match.group(1) in ESTIMATOR_TOPICS:
                if feature_node is not None and feature_node in publishers:
                    return f"The feature may not publish {topic}; Atlas's guard decides PX4's estimator inputs."
            elif publishers - ATLAS_NODES:
                return f"Only Atlas may publish {topic} during a verified maneuver."
        elif FEATURE_TOPIC.match(topic):
            publishers = {publisher_name(info) for info in graph.get_publishers_info_by_topic(topic)}
            if publishers - {feature_node}:
                return f"Only the approved feature may publish {topic}."
    return None
