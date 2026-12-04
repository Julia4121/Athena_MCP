"""Execute one generated scenario in a supervised child process."""

from __future__ import annotations

import argparse
import importlib
import json
import sys
from pathlib import Path

from .scenario_context import ScenarioContext, write_child_result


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
    try:
        module = importlib.import_module(f"atlas_bringup.scenarios.{args.scenario_id}")
        module.run(context, scenario)
        context.verify_complete()
        write_child_result(context.result_path, passed=True)
        return 0
    except Exception as exc:  # noqa: BLE001 - child errors become parent diagnostics.
        error = f"{type(exc).__name__}: {exc}"
        context.event("scenario_failed", message=error)
        write_child_result(context.result_path, passed=False, error=error)
        print(error, file=sys.stderr, flush=True)
        return 1
    finally:
        context.close()


if __name__ == "__main__":
    raise SystemExit(main())
