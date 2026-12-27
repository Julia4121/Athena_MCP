"""Validate an Atlas scenario plan and the simulation pass that replayed it."""

import ast
import hashlib
import json
import re
from itertools import pairwise
from pathlib import Path
from types import CodeType

from .feature_guard import (
    ATLAS_INPUT_TOPICS,
    COMMAND,
    ESTIMATOR,
    EXTERNAL_MODE,
    FEATURE_REQUEST_TOPIC,
    FEATURE_SUPERVISOR_TOPIC,
    FEATURE_TOPICS,
    SENSOR,
    SETPOINT,
    VEHICLE_COMMAND_SERVICE,
)
from .portable_maneuvers import maneuver_diagnostics, maneuver_digest
from .px4_topics import publisher_name

SCENARIO_PASS_NAME = "scenario_pass.json"
# The Atlas code that flies a scenario, in the Gazebo replay and at AAA. A pass
# counts only for the Atlas version that will fly it.
ATLAS_FLIGHT_CODE = (
    "config.py", "feature_guard.py", "fence.py", "flight.py", "flight_policy.py", "flight_px4.py",
    "portable_maneuvers.py", "preflight.py", "px4_topics.py", "scenario_child.py", "scenario_context.py",
    "scenario_plan.py", "scenario_runner.py", "simulate_scenario.py",
)
PX4_INPUT_TOPIC = re.compile(r"^/fmu/in/([a-z0-9_]+?)(_v\d+)?$")
ATLAS_CHILD_NODE = "/atlas_scenario_child"
ATLAS_NODES = frozenset({"/atlas_scenario_supervisor", ATLAS_CHILD_NODE})


def _timestamp_field(expression: ast.expr) -> str | None:
    # Recognize a timestamp with a literal tolerance, without treating a
    # duration or an explicitly converted timestamp as a raw clock value.
    if (
        isinstance(expression, ast.BinOp)
        and isinstance(expression.op, (ast.Add, ast.Sub))
        and isinstance(expression.right, ast.Constant)
        and type(expression.right.value) in (int, float)
    ):
        expression = expression.left
    if isinstance(expression, ast.Attribute):
        return expression.attr
    return None


def compile_scenario(source: str, filename: str) -> CodeType:
    """Reject direct mixed-clock expressions before running a Python scenario."""
    tree = ast.parse(source, filename=filename)
    for node in ast.walk(tree):
        if isinstance(node, ast.Compare):
            operands = pairwise((node.left, *node.comparators))
        elif isinstance(node, ast.BinOp) and isinstance(node.op, ast.Sub):
            operands = ((node.left, node.right),)
        else:
            continue
        for left, right in operands:
            if {_timestamp_field(left), _timestamp_field(right)} == {"timestamp", "nav_state_timestamp"}:
                raise ValueError(
                    f"{filename}:{node.lineno}: PX4 nav_state_timestamp uses boot time, while DDS can "
                    "synchronize message timestamp fields to ROS time. Use message timestamps from the "
                    "same clock. For an Offboard-to-Position handback, use "
                    "atlas_bringup.flight_px4.verify_offboard_handoff."
                )
    return compile(tree, filename, "exec")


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


def atlas_flight_code_digest(directory: Path = Path(__file__).parent) -> str:
    digest = hashlib.sha256()
    for name in ATLAS_FLIGHT_CODE:
        digest.update(name.encode() + b"\0" + (directory / name).read_bytes() + b"\0")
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
    """Who may publish PX4's inputs while Atlas supervises a feature.

    The feature publishes its setpoints, commands, external-mode and sensor
    messages to PX4 directly; Atlas's guard judges them. Only Atlas publishes
    the pilot joystick and the ground-station heartbeat, the Vicon bridge or
    the simulation feeds the estimator inputs, and nobody publishes the
    low-level control topics that the guard refuses.
    """

    feature = {feature_node} if feature_node is not None else set()
    for topic, _types in graph.get_topic_names_and_types():
        if match := PX4_INPUT_TOPIC.fullmatch(topic):
            name = match.group(1)
            publishers = {publisher_name(info) for info in graph.get_publishers_info_by_topic(topic)}
            kind = FEATURE_TOPICS.get(name, ("", ""))[1]
            if name in ATLAS_INPUT_TOPICS:
                if publishers - ATLAS_NODES:
                    return f"Only Atlas may publish {topic}."
            elif kind == ESTIMATOR:
                if publishers & feature:
                    return f"The feature may not publish {topic}; the Vicon bridge owns PX4's estimator inputs."
            elif kind in {SETPOINT, COMMAND, EXTERNAL_MODE, SENSOR}:
                if strangers := publishers - ATLAS_NODES - feature:
                    return (
                        f"Only Atlas and the approved feature may publish {topic}; "
                        f"found {', '.join(sorted(strangers))}."
                    )
            elif publishers:
                return f"Nobody may publish {topic} during a supervised flight; Atlas refuses it."
        elif topic == FEATURE_REQUEST_TOPIC:
            publishers = {publisher_name(info) for info in graph.get_publishers_info_by_topic(topic)}
            if publishers - feature:
                return f"Only the approved feature may publish {topic}."
        elif topic == FEATURE_SUPERVISOR_TOPIC:
            publishers = {publisher_name(info) for info in graph.get_publishers_info_by_topic(topic)}
            if publishers - ATLAS_NODES:
                return f"Only Atlas may publish {topic}."
    return vehicle_command_service_issue(graph)


def vehicle_command_service_issue(graph) -> str | None:
    """Nobody may call PX4's vehicle command service during a supervised flight.

    A request to the service becomes a vehicle command inside PX4 without
    passing /fmu/in/vehicle_command, so the guard would never judge it.
    """

    list_nodes = getattr(graph, "get_node_names_and_namespaces", None)
    count_clients = getattr(graph, "count_clients", None)
    if list_nodes is None or (count_clients is not None and count_clients(VEHICLE_COMMAND_SERVICE) == 0):
        # The runner checks the graph at 10 Hz; a node-by-node search only when a client exists.
        return None
    for name, namespace in list_nodes():
        try:
            clients = graph.get_client_names_and_types_by_node(name, namespace)
        except Exception:  # noqa: BLE001, S112 - the node left the graph meanwhile.
            continue
        if any(service == VEHICLE_COMMAND_SERVICE for service, _types in clients):
            return (
                f"{namespace.rstrip('/')}/{name} is a client of PX4's {VEHICLE_COMMAND_SERVICE} service. "
                "Its commands would reach PX4 without Atlas judging them; publish to "
                "/fmu/in/vehicle_command instead."
            )
    return None
