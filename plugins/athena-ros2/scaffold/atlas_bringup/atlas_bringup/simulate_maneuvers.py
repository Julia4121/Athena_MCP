"""Run the same typed maneuvers in Athena's isolated Dev-drone simulation."""

import argparse
import json
import math
import os
from pathlib import Path

from px4_msgs.msg import TelemetryStatus, VehicleCommand
from rclpy.clock import Clock, ClockType

from .config import FENCE_PROFILES
from .px4_topics import px4_topic_for_message
from .scenario_context import ScenarioContext
from .scenario_plan import MANEUVER_PASS_NAME, portable_digest, publisher_issue


def run_simulated_maneuvers(manifest: Path, directory: Path, profile: str) -> None:
    scenarios = json.loads(manifest.read_text(encoding="utf-8"))["scenarios"]
    if len(scenarios) != 1 or (digest := portable_digest(scenarios[0])) is None:
        raise ValueError("The simulation manifest must contain one typed maneuver scenario")
    scenario = scenarios[0]
    context = ScenarioContext(scenario, directory, directory.name, simulation=True)
    flight = context.flight
    telemetry = context.node.create_publisher(
        TelemetryStatus, px4_topic_for_message("/fmu/in/telemetry_status", TelemetryStatus), 10,
    )

    def ground_station_heartbeat() -> None:
        timestamp = flight._now_us()
        if timestamp is not None:
            telemetry.publish(TelemetryStatus(timestamp=timestamp, heartbeat_type_gcs=True))

    context.node.create_timer(0.5, ground_station_heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME))
    try:
        flight.wait_manual_ready()
        deadline = flight._deadline(15)
        flight._command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, (1.0, 3.0), deadline)
        context.wait_for_condition(lambda: flight._mode_confirmed("position"), timeout_seconds=5,
                                   description="simulated PX4 Position mode")
        context.wait_for_condition(lambda: bool(getattr(flight._sample("status", 3), "pre_flight_checks_pass", False)),
                                   timeout_seconds=8, description="simulated PX4 pre-arm health")
        if issue := publisher_issue(context.node, scenario.get("feature_node")):
            raise RuntimeError(issue)
        ground = flight._require_position()
        flight._command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, (1.0,), deadline)
        flight._wait_armed(deadline)

        def valid_home() -> bool:
            home = flight._sample("home")
            return home is not None and home.valid_alt and home.valid_hpos and math.isfinite(home.alt)

        context.wait_for_condition(valid_home, timeout_seconds=5, description="simulated PX4 Home")
        home = flight._sample("home")
        flight.start((ground.x, ground.y, ground.z), home.alt, vicon_ground_up_m=0.0)
        (directory / "flight_health_ready.flag").touch()
        context.start()
        context.run_maneuvers()
        context.verify_complete()
        (directory / MANEUVER_PASS_NAME).write_text(json.dumps({
            "status": "passed", "scenario_id": scenario["scenario_id"], "maneuver_digest": digest,
            "feature_node": scenario.get("feature_node"),
            "fence_profile": profile, "completed_steps": sorted(step["step_id"] for step in scenario["steps"]),
        }, indent=2) + "\n", encoding="utf-8")
    finally:
        context.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--fence-profile", choices=FENCE_PROFILES, required=True)
    args = parser.parse_args()
    directory = os.environ.get("ATHENA_SIMULATION_RUN_DIR")
    if (
        not directory or os.environ.get("ROS_DOMAIN_ID") != "145"
        or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        or not os.environ.get("GZ_PARTITION", "").startswith("athena_")
    ):
        parser.error("Run this command through Athena's isolated simulation tool")
    run_simulated_maneuvers(args.manifest, Path(directory), args.fence_profile)


if __name__ == "__main__":
    main()
