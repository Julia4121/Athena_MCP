"""Generate Athena simulation inputs or inspect the sensors in a drone SDF."""

from __future__ import annotations

import argparse
import json
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def sensor_inventory(tree: ET.ElementTree) -> dict[str, list]:
    """Report what the XML declares. Includes need separate resource resolution."""
    sensors = []
    for model in tree.iter("model"):
        for link in model.findall("link"):
            for sensor in link.findall("sensor"):
                pose = sensor.find("pose")
                sensors.append({
                    "model": model.get("name"),
                    "link": link.get("name"),
                    "name": sensor.get("name"),
                    "type": sensor.get("type"),
                    "topic": sensor.findtext("topic"),
                    "frame_id": sensor.findtext("gz_frame_id"),
                    "update_rate_hz": sensor.findtext("update_rate"),
                    "pose": pose.text if pose is not None else None,
                    "relative_to": pose.get("relative_to") if pose is not None else None,
                })
    return {
        "sensors": sensors,
        "includes": [uri.text for uri in tree.findall(".//include/uri") if uri.text],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    inspect = commands.add_parser("inspect-drone", help="print the declared sensors as JSON")
    inspect.add_argument("input", help="drone SDF path or - for stdin")
    for kind in ("drone", "environment"):
        command = commands.add_parser(kind, help="read a configurator JSON manifest from stdin")
        command.add_argument("--output", type=Path, help="new SDF path, or omit to preview XML")
        if kind == "environment":
            command.add_argument("--model-sdf", type=Path, help="selected drone SDF on the host")
    args = parser.parse_args()

    try:
        if args.command == "inspect-drone":
            source = sys.stdin if args.input == "-" else Path(args.input).expanduser()
            print(json.dumps(sensor_inventory(ET.parse(source)), indent=2))
            return 0

        manifest = json.load(sys.stdin)
        if not isinstance(manifest, dict):
            raise ValueError("The configurator manifest must be a JSON object.")  # noqa: TRY004 - malformed input is a value error to callers
        output = args.output.expanduser().resolve() if args.output else None
        if output is not None and output.exists():
            raise FileExistsError(f"Choose a new output path. The file already exists: {output}")

        default_root = Path.home() / "Projects/agentic.worktrees/sim_gap_reduction"
        root = Path(os.environ.get("ATHENA_CONFIGURATOR_ROOT", default_root)).expanduser().resolve()
        if not (root / "models" / f"{args.command}_sdf.py").is_file():
            raise FileNotFoundError(f"Configurator checkout unavailable at {root}. Set ATHENA_CONFIGURATOR_ROOT.")
        sys.path.insert(0, str(root))
        if args.command == "drone":
            from models.drone_sdf import build_drone_sdf as build
            from models.drone_sdf import write_drone_sdf as write

            options = {}
        else:
            from models.environment_sdf import build_environment_sdf as build
            from models.environment_sdf import write_environment_sdf as write

            model = args.model_sdf.expanduser().resolve(strict=True) if args.model_sdf else None
            options = {"model_sdf_path": model}
        if output is None:
            tree = build(manifest, **options)
            ET.indent(tree, space="  ")
            sys.stdout.write(ET.tostring(tree.getroot(), encoding="unicode") + "\n")
        else:
            print(write(manifest, output_path=output, **options))
        return 0
    except (ImportError, OSError, ValueError, KeyError, TypeError, ET.ParseError) as error:
        print(f"SDF {args.command}: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
