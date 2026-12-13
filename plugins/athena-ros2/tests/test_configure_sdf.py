"""Check that Athena plans use the export tied to a configurator link."""

import json
import os
import subprocess
import sys
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "configure_sdf.py"


def run_sdf_tool(root, *args):
    return subprocess.run(
        [sys.executable, str(SCRIPT), *args],
        env={**os.environ, "ATHENA_CONFIGURATOR_ROOT": str(root)},
        capture_output=True,
        text=True,
        check=False,
    )


@pytest.mark.parametrize(
    ("kind", "page", "filename", "element"),
    [
        ("drone", "/drone_configurator/drone.html", "dev_drone.sdf", "model"),
        ("environment", "/env_configurator/environment.html", "environment.sdf", "world"),
    ],
)
def test_request_link_resolves_only_its_saved_sdf(tmp_path, kind, page, filename, element):
    def request_link():
        result = run_sdf_tool(tmp_path, "request-sdf", kind)
        assert result.returncode == 0, result.stderr
        return urlsplit(result.stdout.strip())

    first, second = request_link(), request_link()
    assert first.path == page
    request_id = parse_qs(first.query)["request_id"][0]
    other_id = parse_qs(second.query)["request_id"][0]
    assert request_id != other_id

    relative = Path(".sdf-exports") / ("a" * 32) / filename
    sdf = tmp_path / relative
    sdf.parent.mkdir(parents=True)
    sdf.write_text(f"<sdf><{element}/></sdf>", encoding="utf-8")
    receipt = tmp_path / ".sdf-exports" / "requests" / request_id / f"{kind}.json"
    receipt.parent.mkdir(parents=True)
    record = {"kind": kind, "request_id": request_id, "path": relative.as_posix()}
    receipt.write_text(json.dumps(record), encoding="utf-8")

    pending = run_sdf_tool(tmp_path, "resolve-sdf", kind, other_id)
    assert pending.returncode == 1
    assert f"No {kind} export for this request yet" in pending.stderr
    selected = run_sdf_tool(tmp_path, "resolve-sdf", kind, request_id)
    assert selected.returncode == 0, selected.stderr
    assert Path(selected.stdout.strip()) == sdf

    sdf.write_text("<sdf/>", encoding="utf-8")
    assert run_sdf_tool(tmp_path, "resolve-sdf", kind, request_id).returncode == 1

    receipt.write_text(json.dumps({**record, "path": f"../{filename}"}), encoding="utf-8")
    assert run_sdf_tool(tmp_path, "resolve-sdf", kind, request_id).returncode == 1
