"""Replay a committed Atlas scenario in Athena's isolated Dev-drone simulation.

The replay stands in for the AAA runner's pilot role: it arms in Position,
starts the same scenario child code (portable maneuvers or the scenario's
run(context, scenario)), and lands afterwards as the runner does. Athena's
simulated Vicon relay supplies the Vicon pose the scenario reads at AAA.
A complete replay writes the scenario pass that AAA preparation requires.
"""

import argparse
import ast
import contextlib
import json
import math
import os
import threading
import types
from pathlib import Path

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import TelemetryStatus
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data

from .config import (
    DASHBOARD_POSE_TOPIC_DEFAULT,
    FENCE_PROFILES,
    isolated_simulation_directory,
)
from .fence import PLATFORM_AAA_SCRIPTS, FenceArea, platform_fence_config
from .px4_topics import px4_topic_for_message
from .scenario_context import ScenarioContext
from .scenario_plan import (
    SCENARIO_PASS_NAME,
    compile_scenario,
    portable_digest,
    publisher_issue,
    scenario_pass,
)

MODULE_NAME = "scenario.py"


def _load_run(module_path: Path, source: str, scenario_id: str):
    # Execute the source directly: an import would write bytecode into the clean feature checkout.
    module = types.ModuleType(f"athena_simulated_scenario_{scenario_id.replace('-', '_')}")
    module.__file__ = str(module_path)
    exec(compile_scenario(source, str(module_path)), module.__dict__)  # noqa: S102 - the committed scenario
    run = getattr(module, "run", None)
    if not callable(run):
        raise ValueError("Custom scenario must define run(context, scenario)")  # noqa: TRY004 - matches scenario_child
    return run


def _vicon_ground(context: ScenarioContext) -> tuple[float, float, float]:
    """Read the grounded Vicon position from the simulated relay, as AAA preflight does."""

    received: list[PoseStamped] = []
    ready = threading.Event()

    def receive(message: PoseStamped) -> None:
        received.append(message)
        ready.set()

    subscription = context.node.create_subscription(
        PoseStamped, DASHBOARD_POSE_TOPIC_DEFAULT, receive, qos_profile_sensor_data,
    )
    try:
        if not ready.wait(5):
            raise RuntimeError(
                f"No simulated Vicon pose on {DASHBOARD_POSE_TOPIC_DEFAULT}; run with aaa_scenario_id"
            )
    finally:
        context.node.destroy_subscription(subscription)
    point = received[-1].pose.position
    ground = (point.x, point.y, point.z)
    if not all(math.isfinite(value) for value in ground):
        raise RuntimeError("The simulated Vicon pose is not finite")
    return ground


def platform_return_altitudes(scripts: Path = PLATFORM_AAA_SCRIPTS) -> tuple[float, float] | None:
    """RTL_RETURN_ALT and RTL_DESCEND_ALT as the AAA launcher sets them; the replay applies the same values."""

    path = scripts / "prepare_px4_vicon_room.py"
    try:
        tree = ast.parse(path.read_text(encoding="utf-8"), str(path))
    except OSError:
        return None
    values: dict[str, float] = {}
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call) and len(node.args) >= 2
            and isinstance(node.args[0], ast.Constant) and node.args[0].value in {"RTL_RETURN_ALT", "RTL_DESCEND_ALT"}
        ):
            values[node.args[0].value] = float(ast.literal_eval(node.args[1]))
    if len(values) != 2:
        return None
    return values["RTL_RETURN_ALT"], values["RTL_DESCEND_ALT"]


def run_simulated_scenario(manifest: Path, directory: Path, profile: str) -> None:
    world_sha256 = os.environ.get("ATHENA_REPLAY_WORLD_SHA256")
    if not world_sha256:
        raise RuntimeError("Run the replay with aaa_scenario_id to record its world identity.")
    scenarios = json.loads(manifest.read_text(encoding="utf-8"))["scenarios"]
    if len(scenarios) != 1:
        raise ValueError("The simulation manifest must contain one scenario")
    scenario = scenarios[0]
    portable = portable_digest(scenario) is not None
    module_source = None
    run = None
    if not portable:
        module_path = manifest.with_name(MODULE_NAME)
        module_source = module_path.read_text(encoding="utf-8")
        run = _load_run(module_path, module_source, scenario["scenario_id"])
    context = ScenarioContext(scenario, directory, directory.name, simulation=True)
    flight = context.flight
    telemetry = context.node.create_publisher(
        TelemetryStatus, px4_topic_for_message("/fmu/in/telemetry_status", TelemetryStatus), 10,
    )

    def ground_station_heartbeat() -> None:
        timestamp = flight.px4_time_us()
        if timestamp is not None:
            telemetry.publish(TelemetryStatus(timestamp=timestamp, heartbeat_type_gcs=True))

    context.node.create_timer(0.5, ground_station_heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME))
    try:
        vicon_ground = _vicon_ground(context)
        # Fly inside the same saved fence as AAA. Gazebo world x and y stand in for
        # Vicon, so the spawn must be the fence's takeoff pose.
        fence_config = platform_fence_config(profile)
        fence = FenceArea.from_config(fence_config, vicon_ground[:2])

        def only_atlas_publishes() -> None:
            if issue := publisher_issue(context.node, scenario.get("feature_node")):
                raise RuntimeError(issue)
            # The supervisor kills the feature on an arm it sees before Atlas's heartbeat.
            if not flight.confirm_feature_supervisor():
                raise RuntimeError(
                    "The feature supervisor has not acknowledged Atlas's heartbeat; it would kill the feature on arming"
                )

        armed = flight.arm("position", before_arming=only_atlas_publishes)
        # As at AAA, monitored flight health starts for portable or opted-in custom scenarios.
        if portable or scenario.get("monitor_flight_health") is True:
            flight.start(
                armed["ground_ned"], armed["home_alt_amsl_m"], vicon_ground_up_m=vicon_ground[2], fence=fence,
                rtl_altitudes_m=platform_return_altitudes(),
            )
            (directory / "flight_health_ready.flag").touch()
        context.start()
        # The AAA runner lands after the child, whether or not it passed.
        try:
            if run is None:
                context.run_maneuvers()
            else:
                run(context, scenario)
            context.verify_complete()
        except BaseException:
            if not flight.landed_and_disarmed():
                with contextlib.suppress(Exception):  # Report the scenario failure, not the landing.
                    flight.land()
            raise
        if not flight.landed_and_disarmed():
            flight.land()
        proof = scenario_pass(scenario, module_source, profile)
        proof.update(fence=fence_config, world_sha256=world_sha256)
        (directory / SCENARIO_PASS_NAME).write_text(json.dumps(proof, indent=2) + "\n", encoding="utf-8")
    finally:
        context.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--fence-profile", choices=FENCE_PROFILES, required=True)
    args = parser.parse_args()
    directory = isolated_simulation_directory()
    if directory is None:
        parser.error("Run this command through Athena's isolated simulation tool")
    run_simulated_scenario(args.manifest, directory, args.fence_profile)


if __name__ == "__main__":
    main()
