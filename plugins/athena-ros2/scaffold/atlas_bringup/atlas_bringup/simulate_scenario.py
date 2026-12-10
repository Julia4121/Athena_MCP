"""Replay a committed Atlas scenario in Athena's isolated Dev-drone simulation.

The replay stands in for the AAA runner's pilot role: it arms in Position,
starts the same scenario child code (portable maneuvers or the scenario's
run(context, scenario)), and lands afterwards as the runner does. Athena's
simulated Vicon relay supplies the Vicon pose the scenario reads at AAA.
A complete replay writes the scenario pass that AAA preparation requires.
"""

import argparse
import contextlib
import json
import math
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
from .fence import FenceArea, platform_fence_config
from .px4_topics import px4_topic_for_message
from .scenario_context import ScenarioContext
from .scenario_plan import (
    SCENARIO_PASS_NAME,
    portable_digest,
    publisher_issue,
    scenario_pass,
)

MODULE_NAME = "scenario.py"


def _load_run(module_path: Path, source: str, scenario_id: str):
    # Execute the source directly: an import would write bytecode into the clean feature checkout.
    module = types.ModuleType(f"athena_simulated_scenario_{scenario_id.replace('-', '_')}")
    module.__file__ = str(module_path)
    exec(compile(source, str(module_path), "exec"), module.__dict__)  # noqa: S102 - the committed scenario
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


def run_simulated_scenario(manifest: Path, directory: Path, profile: str) -> None:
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
        fence = FenceArea.from_config(platform_fence_config(profile), vicon_ground[:2])

        def only_atlas_publishes() -> None:
            if issue := publisher_issue(context.node, scenario.get("feature_node")):
                raise RuntimeError(issue)

        ground, home = flight.arm_in_position(before_arming=only_atlas_publishes)
        # As at AAA, monitored flight health starts for portable or opted-in custom scenarios.
        if portable or scenario.get("monitor_flight_health") is True:
            flight.start((ground.x, ground.y, ground.z), home.alt, vicon_ground_up_m=vicon_ground[2], fence=fence)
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
        (directory / SCENARIO_PASS_NAME).write_text(
            json.dumps(scenario_pass(scenario, module_source, profile), indent=2) + "\n", encoding="utf-8",
        )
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
