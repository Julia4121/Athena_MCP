"""Check the final PX4 state and optionally recover a simulated vehicle."""

from __future__ import annotations

import argparse
import json
import os
import time
from pathlib import Path

import rclpy
from px4_msgs.msg import VehicleCommand, VehicleLandDetected, VehicleStatus
from rclpy.qos import DurabilityPolicy
from sim_bringup.test_support import (
    Px4Time,
    px4_subscription_qos,
    resolve_px4_topic,
    send_vehicle_command,
)

OBSERVATION_SECONDS = 8.0
RECOVERY_SECONDS = 45.0
FRESH_SECONDS = 3.0


def finish_flight(node, recover: bool) -> dict[str, bool | str]:
    clock = Px4Time()
    status = None
    landed = None
    status_at = land_at = float("-inf")

    def receive_status(message: VehicleStatus) -> None:
        nonlocal status, status_at
        status, status_at = message, time.monotonic()
        clock.observe(message)

    def receive_land(message: VehicleLandDetected) -> None:
        nonlocal landed, land_at
        landed, land_at = message.landed, time.monotonic()

    qos = px4_subscription_qos()
    # Cached DDS samples can describe the state before the test started.
    qos.durability = DurabilityPolicy.VOLATILE
    node.create_subscription(VehicleStatus, resolve_px4_topic(node, "/fmu/out/vehicle_status", 3), receive_status, qos)
    node.create_subscription(VehicleLandDetected, resolve_px4_topic(node, "/fmu/out/vehicle_land_detected", 3), receive_land, qos)

    def state() -> dict[str, bool]:
        now = time.monotonic()
        return {
            "landed": landed is True and now - land_at <= FRESH_SECONDS,
            "disarmed": (
                now - status_at <= FRESH_SECONDS
                and status.arming_state == VehicleStatus.ARMING_STATE_DISARMED
            ),
        }

    def observe(deadline: float, *, initial: bool = False) -> dict[str, bool]:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=min(0.1, max(0.0, deadline - time.monotonic())))
            evidence = state()
            if all(evidence.values()):
                return evidence
            if (
                initial and status is not None and landed is not None
                and time.monotonic() - min(status_at, land_at) <= FRESH_SECONDS
            ):
                return evidence
        return state()

    evidence = observe(time.monotonic() + OBSERVATION_SECONDS, initial=recover)
    attempted = (
        recover
        and time.monotonic() - status_at <= FRESH_SECONDS
        and status.arming_state == VehicleStatus.ARMING_STATE_ARMED
    )
    command_error = None
    if attempted:
        if os.environ.get("ROS_DOMAIN_ID") != "145" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
            return {**evidence, "recovery_attempted": False, "error": "Auto Land recovery requires the local SITL ROS domain."}
        deadline = time.monotonic() + RECOVERY_SECONDS
        if status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
            try:
                ack = send_vehicle_command(
                    node, VehicleCommand.VEHICLE_CMD_NAV_LAND, timeout_seconds=4,
                    timestamp_source=clock.now_us,
                )
                if ack.result not in (ack.VEHICLE_CMD_RESULT_ACCEPTED, ack.VEHICLE_CMD_RESULT_IN_PROGRESS):
                    command_error = f"PX4 rejected Auto Land with result {ack.result}."
            except (RuntimeError, TimeoutError) as exc:
                # A lost acknowledgement does not rule out a successful landing.
                command_error = str(exc)
        evidence = observe(deadline)

    result = {**evidence, "recovery_attempted": attempted}
    if not all(evidence.values()):
        result["error"] = command_error or "Fresh PX4 telemetry did not confirm landing and disarm."
    return result


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--recover", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("athena_finish_simulated_flight")
    try:
        try:
            result = finish_flight(node, args.recover)
        except (RuntimeError, TimeoutError) as exc:
            result = {"landed": False, "disarmed": False, "error": str(exc)}
        args.output.write_text(json.dumps(result, sort_keys=True) + "\n", encoding="utf-8")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
