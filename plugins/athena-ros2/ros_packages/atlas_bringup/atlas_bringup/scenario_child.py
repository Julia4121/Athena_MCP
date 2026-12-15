"""Execute one generated scenario in a supervised child process."""

from __future__ import annotations

import argparse
import importlib
import json
import sys
import time
from pathlib import Path

from .config import (
    DASHBOARD_POSE_TOPIC_DEFAULT,
    FENCE_CONFIG_NAME,
    isolated_simulation_directory,
)
from .fence import FenceArea
from .scenario_context import ScenarioContext, write_child_result
from .scenario_plan import SCENARIO_PASS_NAME, portable_digest, verify_scenario_pass


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--artifact-dir", type=Path, required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--vicon-pose-topic", default=DASHBOARD_POSE_TOPIC_DEFAULT)
    parser.add_argument("--check-startup", action="store_true")
    args = parser.parse_args()
    simulation_dir = isolated_simulation_directory()
    if args.check_startup and (simulation_dir is None or not args.artifact_dir.resolve().is_relative_to(simulation_dir)):
        parser.error("--check-startup requires Athena's isolated simulation")
    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    scenario = next(
        (
            item
            for item in manifest["scenarios"]
            if item["scenario_id"] == args.scenario_id
        ),
        None,
    )
    if scenario is None:
        raise SystemExit(f"Unknown scenario {args.scenario_id!r}")
    context = ScenarioContext(
        scenario, args.artifact_dir, args.run_id, vicon_pose_topic=args.vicon_pose_topic
    )
    started = False
    try:
        digest = portable_digest(scenario)
        run = None
        module_source = None
        if digest is None:
            module = importlib.import_module(f"atlas_bringup.scenarios.{args.scenario_id}")
            run = getattr(module, "run", None)
            if not callable(run):
                raise ValueError("Custom scenario must define run(context, scenario)")
            module_source = Path(module.__file__).read_text(encoding="utf-8")
        if args.check_startup:
            return 0
        # Fly only the exact scenario that passed its simulated replay.
        proof = json.loads(args.manifest.with_name(SCENARIO_PASS_NAME).read_text(encoding="utf-8"))
        verify_scenario_pass(scenario, module_source, proof)
        context.flight.wait_manual_ready()
        (args.artifact_dir / "control_ready.flag").touch()
        while not (args.artifact_dir / "start.flag").exists():
            time.sleep(0.05)
        started = True
        context.start()
        # Monitored custom maneuvers need the same verified flight origin as portable maneuvers.
        if digest is not None or scenario.get("monitor_flight_health") is True:
            preflight = json.loads((args.artifact_dir / "preflight.json").read_text(encoding="utf-8"))
            local = preflight["px4_local_ground_ned_m"]
            health = preflight["px4_health"]
            vicon = preflight["vicon_ground_m"]
            fence = json.loads(args.manifest.with_name(FENCE_CONFIG_NAME).read_text(encoding="utf-8"))
            context.flight.start(
                (local["x"], local["y"], local["z"]), health["home_alt_amsl_m"],
                vicon_ground_up_m=vicon["z"],
                stabilized_hover_thrust_mpc=health.get("stabilized_hover_thrust_mpc"),
                fence=FenceArea.from_config(fence, (vicon["x"], vicon["y"])),
                rtl_altitudes_m=health.get("rtl_altitudes_m"),
            )
        if run is None:
            context.run_maneuvers()
        else:
            run(context, scenario)
        context.verify_complete()
        write_child_result(context.result_path, passed=True)
        return 0
    except (Exception, KeyboardInterrupt) as exc:  # noqa: BLE001 - child errors become parent diagnostics
        error = f"{type(exc).__name__}: {exc}"
        context.event("scenario_failed", message=error)
        write_child_result(context.result_path, passed=False, error=error)
        print(error, file=sys.stderr, flush=True)
        return 1
    finally:
        if started:
            context.flight.park()
            while not (args.artifact_dir / "release.flag").exists():
                time.sleep(0.1)
        context.close()


if __name__ == "__main__":
    raise SystemExit(main())
