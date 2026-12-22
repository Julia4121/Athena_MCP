"""Request, resolve, or generate Athena simulation inputs and inspect drone sensors."""

from __future__ import annotations

import argparse
import json
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from uuid import uuid4

SCRIPT = Path(__file__).resolve()
sys.path.insert(0, str(SCRIPT.parents[1]))

from athena_ros2.configurator import drone_sdf, environment_sdf, server  # noqa: E402


def resolve_export(root: Path, kind: str, request_id: str) -> Path:
    receipt = root / ".sdf-exports" / "requests" / request_id / f"{kind}.json"
    try:
        record = json.loads(receipt.read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise FileNotFoundError(f"No {kind} export for this request yet. Generate it from the original Codex link.") from None
    if (
        not isinstance(record, dict)
        or record.get("kind") != kind
        or record.get("request_id") != request_id
        or not isinstance(record.get("path"), str)
    ):
        raise ValueError("Invalid SDF export receipt.")

    relative_path = Path(record["path"])
    parts = relative_path.parts
    filenames = ("drone.sdf", "dev_drone.sdf") if kind == "drone" else ("environment.sdf",)
    # A receipt must point to a uniquely saved file of the requested kind inside this checkout.
    if len(parts) != 3 or parts[0] != ".sdf-exports" or not server.valid_export_id(parts[1]) or parts[2] not in filenames:
        raise ValueError("The receipt does not point to a configurator export of the requested kind.")
    path = root / relative_path
    if path.resolve(strict=True) != path:
        raise ValueError("The saved SDF path must point directly to the configurator export.")
    sdf = ET.parse(path).getroot()
    element = "model" if kind == "drone" else "world"
    if sdf.tag != "sdf" or sdf.find(element) is None:
        raise ValueError(f"The saved SDF must contain a top-level {element}.")
    return path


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
    request = commands.add_parser("request-sdf", help="print a configurator link with a fresh request ID")
    request.add_argument("kind", choices=server.PAGES)
    resolve = commands.add_parser("resolve-sdf", help="print the validated export path for a request")
    resolve.add_argument("kind", choices=server.PAGES)
    resolve.add_argument("request_id", help="request_id from the configurator link")
    for command in (request, resolve):
        command.add_argument("--workspace", type=Path, help="ROS workspace, defaults to ATHENA_WORKSPACE or the current directory")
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

        override = os.environ.get("ATHENA_CONFIGURATOR_ROOT")
        legacy = Path(override).expanduser().resolve() if override else None
        if args.command in ("request-sdf", "resolve-sdf"):
            if legacy is None:
                workspace = (args.workspace or Path(os.environ.get("ATHENA_WORKSPACE") or Path.cwd())).expanduser().resolve()
                if not workspace.is_dir():
                    raise ValueError(f"ROS workspace does not exist: {workspace}")
                root = workspace / "agent/athena/fixtures"
            else:
                root = legacy
            if args.command == "request-sdf":
                url = "http://127.0.0.1:5173" if legacy else server.configurator_url(root, SCRIPT)
                print(f"{url}/{server.PAGES[args.kind]}?request_id={uuid4().hex}")
                return 0
            if not server.valid_export_id(args.request_id):
                raise ValueError("The request ID must be 32 lowercase hexadecimal characters.")
            print(resolve_export(root, args.kind, args.request_id))
            return 0

        manifest = json.load(sys.stdin)
        if not isinstance(manifest, dict):
            raise ValueError("The configurator manifest must be a JSON object.")  # noqa: TRY004 - malformed input is a value error to callers
        output = args.output.expanduser().resolve() if args.output else None
        if output is not None and output.exists():
            raise FileExistsError(f"Choose a new output path. The file already exists: {output}")

        if legacy is not None:
            if not (legacy / "models" / f"{args.command}_sdf.py").is_file():
                raise FileNotFoundError(f"Configurator checkout unavailable at {legacy}. Check ATHENA_CONFIGURATOR_ROOT.")
            sys.path.insert(0, str(legacy))
            if args.command == "drone":
                from models import drone_sdf as generator
            else:
                from models import environment_sdf as generator
        else:
            generator = drone_sdf if args.command == "drone" else environment_sdf

        if args.command == "environment":
            model = args.model_sdf.expanduser().resolve(strict=True) if args.model_sdf else None
            options = {"model_sdf_path": model}
            build, write = generator.build_environment_sdf, generator.write_environment_sdf
        else:
            options = {}
            build, write = generator.build_drone_sdf, generator.write_drone_sdf
        if output is None:
            tree = build(manifest, **options)
            ET.indent(tree, space="  ")
            sys.stdout.write(ET.tostring(tree.getroot(), encoding="unicode") + "\n")
        else:
            print(write(manifest, output_path=output, **options))
        return 0
    except (ImportError, OSError, RuntimeError, ValueError, KeyError, TypeError, ArithmeticError, ET.ParseError) as error:
        print(f"SDF {args.command}: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "_serve":
        server.serve(Path(sys.argv[2]))
        raise SystemExit(0)
    raise SystemExit(main())
