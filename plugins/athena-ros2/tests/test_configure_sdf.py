"""Check that Athena plans use the export tied to a configurator link."""

import json
import os
import subprocess
import sys
import xml.etree.ElementTree as ET
from http import HTTPStatus
from pathlib import Path
from threading import Thread
from urllib.error import HTTPError
from urllib.parse import parse_qs, urlsplit
from urllib.request import Request, urlopen

import pytest

from athena_ros2.configurator.server import ConfiguratorServer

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


@pytest.mark.parametrize(
    ("kind", "manifest", "element"),
    [
        ("drone", {"model": "dev_drone", "sensors": []}, "model"),
        (
            "environment",
            {
                "environment": "tripleA",
                "pillars": {"shape": "circular", "radius_m": 0.2, "height_m": 3.5, "count": 0, "positions": []},
                "objects": [],
            },
            "world",
        ),
    ],
)
def test_bundled_browser_exports_and_cli_use_the_same_workspace(tmp_path, kind, manifest, element):
    env = os.environ.copy()
    env.pop("ATHENA_CONFIGURATOR_ROOT", None)
    env["ATHENA_WORKSPACE"] = str(tmp_path / "stale")
    root = tmp_path / "agent/athena/fixtures"
    with ConfiguratorServer(root) as server:
        worker = Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            state = root / ".sdf-exports"
            state.mkdir(parents=True)
            (state / "port.json").write_text(str(server.server_port), encoding="utf-8")

            def cli(*args):
                return subprocess.run(
                    [sys.executable, str(SCRIPT), *args], cwd=tmp_path, env=env, check=True, capture_output=True, text=True,
                ).stdout.strip()

            link = cli("request-sdf", kind, "--workspace", str(tmp_path))
            parsed = urlsplit(link)
            assert parsed.netloc == urlsplit(server.url).netloc
            with urlopen(link, timeout=5) as response:
                assert 'id="generate-sdf"' in response.read().decode()

            endpoint = f"{server.url}/api/{kind}/generate-sdf?{parsed.query}"
            request = Request(endpoint, json.dumps(manifest).encode(), {"Content-Type": "application/json"})
            with urlopen(request, timeout=5) as response:
                exported = Path(json.load(response)["absolute_path"])
            assert ET.parse(exported).getroot().find(element) is not None
            request_id = parse_qs(parsed.query)["request_id"][0]
            assert Path(cli("resolve-sdf", kind, request_id)) == exported
            assert Path(cli("resolve-sdf", kind, request_id, "--workspace", str(tmp_path))) == exported

            bad_request = Request(endpoint, b"[]", {"Content-Type": "application/json"})
            with pytest.raises(HTTPError) as error:
                urlopen(bad_request, timeout=5)
            assert error.value.code == HTTPStatus.BAD_REQUEST
            assert Path(cli("resolve-sdf", kind, request_id, "--workspace", str(tmp_path))) == exported
        finally:
            server.shutdown()
            worker.join(timeout=5)
