"""Serve the bundled configurators and save their exports in a ROS workspace."""

from __future__ import annotations

import fcntl
import json
import mimetypes
import os
import select
import subprocess
import sys
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from tempfile import mkstemp
from urllib.parse import parse_qs, unquote, urlsplit
from urllib.request import urlopen
from uuid import uuid4

from athena_ros2.paths import PLUGIN_ROOT

from . import drone_sdf, environment_sdf

PAGES = {
    "drone": "drone_configurator/drone.html",
    "environment": "env_configurator/environment.html",
}
ASSET_DIRECTORIES = {"drone_configurator", "env_configurator", "shared", "vendor"}
MODEL_ASSETS = {
    "x500.glb",
    "dev_drone.glb",
    "environments/basement_wall/basement_wall.jpg",
    "environments/brick_box_3x1x3/materials/textures/simple_box.png",
    "environments/floor/floor_texture.jpg",
    "environments/cardboard_box/materials/textures/cardboard_box.png",
    "environments/cardboard_box/meshes/cardboard_box.dae",
    "environments/cardboard_box/meshes/cardboard_box.png",
    "environments/Table/Table_Diffuse.jpg",
    "environments/Office Chair/meshes/officechair.dae",
    "environments/Office Chair/materials/textures/OfficeChair_Albedo.png",
}
EXPORT_ROUTES = {f"/api/{kind}/generate-sdf": kind for kind in PAGES}
STATUS_ROUTE = "/api/athena/configurator"
MAX_BODY = 1024 * 1024


def valid_export_id(value: str) -> bool:
    return len(value) == 32 and all(character in "0123456789abcdef" for character in value)


def write_json(path: Path, data: dict | int) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, name = mkstemp(dir=path.parent)
    temporary = Path(name)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            json.dump(data, stream)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def save_export(root: Path, kind: str, manifest: dict, request_id: str | None) -> dict:
    directory = root / ".sdf-exports" / uuid4().hex
    if kind == "drone":
        filename = "dev_drone.sdf" if manifest.get("model") == "dev_drone" else "drone.sdf"
        path = drone_sdf.write_drone_sdf(manifest, output_path=directory / filename)
    else:
        path = environment_sdf.write_environment_sdf(
            manifest, output_path=directory / "environment.sdf", include_sensors=True,
        )
    relative = path.relative_to(root).as_posix()
    result = {"path": relative, "absolute_path": str(path)}
    if request_id is not None:
        receipt = root / ".sdf-exports" / "requests" / request_id / f"{kind}.json"
        write_json(receipt, {"kind": kind, "request_id": request_id, "path": relative})
        result["request_id"] = request_id
    return result


class ConfiguratorServer(ThreadingHTTPServer):
    def __init__(self, root: Path) -> None:
        super().__init__(("127.0.0.1", 0), ConfiguratorHandler)
        self.root = root
        self.url = f"http://127.0.0.1:{self.server_port}"
        self.identity = {"root": str(root), "plugin": str(PLUGIN_ROOT)}


class ConfiguratorHandler(SimpleHTTPRequestHandler):
    server: ConfiguratorServer

    def _is_local_host(self) -> bool:
        return self.headers.get("Host") == urlsplit(self.server.url).netloc

    def _send_json(self, status: HTTPStatus, payload: dict) -> None:
        body = json.dumps(payload).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def send_head(self):
        if not self._is_local_host():
            self.send_error(HTTPStatus.FORBIDDEN)
            return None
        route = unquote(urlsplit(self.path).path).lstrip("/")
        if route == STATUS_ROUTE.lstrip("/"):
            if self.command == "HEAD":
                self.send_error(HTTPStatus.METHOD_NOT_ALLOWED)
            else:
                self._send_json(HTTPStatus.OK, self.server.identity)
            return None
        if not route:
            route = PAGES["drone"]
        first, _, relative = route.partition("/")
        if first == "models" and relative in MODEL_ASSETS:
            base = PLUGIN_ROOT / "models"
        elif first in ASSET_DIRECTORIES:
            base = PLUGIN_ROOT / "frontend" / first
        else:
            self.send_error(HTTPStatus.NOT_FOUND)
            return None
        path = (base / relative).resolve()
        if not path.is_relative_to(base) or not path.is_file():
            self.send_error(HTTPStatus.NOT_FOUND)
            return None
        source = path.open("rb")
        content_type = {
            ".js": "text/javascript", ".mjs": "text/javascript",
            ".glb": "model/gltf-binary", ".dae": "application/xml",
        }.get(path.suffix)
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", content_type or mimetypes.guess_type(path.name)[0] or "application/octet-stream")
        self.send_header("Content-Length", str(path.stat().st_size))
        self.end_headers()
        return source

    def do_POST(self) -> None:
        url = urlsplit(self.path)
        kind = EXPORT_ROUTES.get(url.path)
        if kind is None:
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        if not self._is_local_host() or self.headers.get("Origin") not in (None, self.server.url):
            self._send_json(HTTPStatus.FORBIDDEN, {"error": "Use the local Athena configurator link."})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if self.headers.get_content_type() != "application/json" or not 0 < size <= MAX_BODY:
                raise ValueError("Expected a JSON configuration of at most 1 MiB.")
            manifest = json.loads(self.rfile.read(size))
            if not isinstance(manifest, dict):
                raise ValueError("Configuration must be a JSON object.")
            values = parse_qs(url.query, keep_blank_values=True).get("request_id")
            request_id = None
            if values is not None:
                if len(values) != 1 or not valid_export_id(values[0]):
                    raise ValueError("Invalid SDF export request ID.")
                request_id = values[0]
            result = save_export(self.server.root, kind, manifest, request_id)
        except (KeyError, TypeError, ValueError, ArithmeticError, drone_sdf.DroneSDFError) as error:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(error)})
            return
        except OSError as error:
            self._send_json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": f"Unable to save SDF: {error}"})
            return
        self._send_json(HTTPStatus.OK, {"ok": True, **result})


def serve(root: Path) -> None:
    with ConfiguratorServer(root) as server:
        print(server.server_port, flush=True)
        server.serve_forever()


def configurator_url(root: Path, cli: Path) -> str:
    """Reuse the workspace's local service or start it on a free port."""

    state = root / ".sdf-exports"
    state.mkdir(parents=True, exist_ok=True)
    port_file = state / "port.json"
    with (state / "server.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            port = json.loads(port_file.read_text(encoding="utf-8"))
            if type(port) is not int or not 0 < port <= 65535:
                raise ValueError("Invalid configurator port.")
            url = f"http://127.0.0.1:{port}"
            with urlopen(url + STATUS_ROUTE, timeout=0.5) as response:
                if json.load(response) == {"root": str(root), "plugin": str(PLUGIN_ROOT)}:
                    return url
        except (OSError, ValueError):
            pass

        log = state / "server.log"
        with log.open("ab") as errors:
            process = subprocess.Popen(
                [sys.executable, str(cli), "_serve", str(root)],
                stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=errors,
                start_new_session=True,
            )
        try:
            with process.stdout as output:
                if not select.select([output], [], [], 5)[0]:
                    raise ValueError("Timed out waiting for the configurator.")
                port = int(output.readline())
                write_json(port_file, port)
        except (OSError, ValueError):
            process.terminate()
            process.wait()
            raise RuntimeError(f"Unable to start the SDF configurator. See {log}.") from None
        return f"http://127.0.0.1:{port}"
