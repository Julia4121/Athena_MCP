"""Execute one generated scenario in a supervised child process."""

from __future__ import annotations

import argparse
import importlib
import json
import sys
import time
from pathlib import Path

from .scenario_context import ScenarioContext, write_child_result
from .scenario_plan import MANEUVER_PASS_NAME, portable_digest, verify_maneuver_pass


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument("--manifest", type=Path, required=True)
    parser.add_argument("--artifact-dir", type=Path, required=True)
    parser.add_argument("--run-id", required=True)
    args = parser.parse_args()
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
    context = ScenarioContext(scenario, args.artifact_dir, args.run_id)
    started = False
    try:
        digest = portable_digest(scenario)
        if digest is not None:
            proof = json.loads(args.manifest.with_name(MANEUVER_PASS_NAME).read_text(encoding="utf-8"))
            verify_maneuver_pass(scenario, proof)
        context.flight.wait_manual_ready()
        (args.artifact_dir / "control_ready.flag").touch()
        while not (args.artifact_dir / "start.flag").exists():
            time.sleep(0.05)
        started = True
        context.start()
        if digest is None:
            module = importlib.import_module(f"atlas_bringup.scenarios.{args.scenario_id}")
            module.run(context, scenario)
        else:
            preflight = json.loads((args.artifact_dir / "preflight.json").read_text(encoding="utf-8"))
            local = preflight["px4_local_ground_ned_m"]
            health = preflight["px4_health"]
            context.flight.start(
                (local["x"], local["y"], local["z"]), health["home_alt_amsl_m"],
                vicon_ground_up_m=preflight["vicon_ground_m"]["z"],
                stabilized_hover_thrust_mpc=health.get("stabilized_hover_thrust_mpc"),
            )
            context.run_maneuvers()
        context.verify_complete()
        write_child_result(context.result_path, passed=True)
        return 0
    except (Exception, KeyboardInterrupt) as exc:  # Child errors become parent diagnostics.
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
