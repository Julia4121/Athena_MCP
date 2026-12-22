"""Serve the Atlas dashboard and proxy its local bridge API."""

from __future__ import annotations

import argparse
import ipaddress
import json
import mimetypes
import re
import socket
import subprocess
import sys
import threading
import time
from datetime import UTC, datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, unquote, urlsplit
from urllib.request import Request, urlopen

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DASHBOARD_ROOT = PROJECT_ROOT / "frontend" / "atlas_dashboard"
CONNECT_ROUTE = "/api/atlas/connect"
SNAPSHOT_ROUTE = "/api/atlas/snapshot"
STREAM_ROUTE = "/api/atlas/stream"
CONFIRM_ROUTE = "/api/atlas/scenario-confirmation"
CANCEL_ROUTE = "/api/atlas/scenario-cancellation"
OPERATOR_ROUTE = "/api/atlas/operator-prompt"
PX4_HEALTH_ROUTE = "/api/atlas/px4-health"
PX4_DISARMED_ROUTE = "/api/atlas/px4-disarmed"
PX4_CHECKER_ROUTE = "/api/atlas/px4-checker"
PX4_FENCE_ROUTE = "/api/atlas/px4-fence"
PX4_RC_ROUTE = "/api/atlas/px4-rc"
FENCE_PROFILE_FILES = {"alternative": "vicon_room_fence.plan", "original": "original_fence.plan"}
SNAPSHOT_PATH = "/v1/atlas/snapshot"
STREAM_PATH = "/v1/atlas/stream"
CONFIRM_PATH = "/v1/atlas/scenario-confirmation"
CANCEL_PATH = "/v1/atlas/scenario-cancellation"
DEFAULT_DRONE_PORT = 8765
MAX_CONNECT_BODY_BYTES = 4096
_HOST_LABEL = re.compile(r"^[a-zA-Z0-9](?:[a-zA-Z0-9-]{0,61}[a-zA-Z0-9])?$")


def _is_loopback_host(host: str) -> bool:
    normalized = host.strip().strip("[]").casefold()
    if normalized == "localhost":
        return True
    try:
        return ipaddress.ip_address(normalized).is_loopback
    except ValueError:
        return False


def validate_bind_host(host: str, *, allow_non_loopback: bool = False) -> None:
    """Keep the unauthenticated dashboard server on loopback by default."""

    if _is_loopback_host(host) or allow_non_loopback:
        return
    raise ValueError(
        f"refusing non-loopback host '{host}'; use --allow-non-loopback "
        "only when remote dashboard access is intentional"
    )


def build_drone_url(host: object, port: object) -> str:
    """Validate a bridge address and return its fixed Atlas API origin."""

    if not isinstance(host, str):
        raise TypeError("Enter the bridge's IP address or hostname.")
    normalized = host.strip()
    if normalized.startswith("[") or normalized.endswith("]"):
        if not normalized.startswith("[") or not normalized.endswith("]"):
            raise ValueError("Use brackets only around a complete IPv6 address.")
        normalized = normalized[1:-1]
    normalized = normalized.rstrip(".")
    if not normalized or len(normalized) > 253:
        raise ValueError("Enter a valid bridge IP address or hostname.")
    if any(character in normalized for character in "/\\@?#"):
        raise ValueError("Enter a host only; paths and URLs are not accepted.")

    try:
        address = ipaddress.ip_address(normalized)
    except ValueError:
        if normalized.casefold().endswith(".localhost"):
            raise ValueError("Use localhost or a bridge host address.")
        if normalized.casefold() == "localhost":
            authority = "localhost"
        else:
            labels = normalized.split(".")
            if any(not _HOST_LABEL.fullmatch(label) for label in labels) or all(
                label.isdigit() for label in labels
            ):
                raise ValueError("Enter a valid bridge IP address or hostname.")
            authority = normalized
    else:
        checked_address = getattr(address, "ipv4_mapped", None) or address
        if (
            checked_address.is_link_local
            or checked_address.is_unspecified
            or checked_address.is_multicast
            or (checked_address != address and checked_address.is_loopback)
        ):
            raise ValueError("Enter a valid bridge IP address.")
        authority = (
            f"[{address.compressed}]" if address.version == 6 else address.compressed
        )

    if isinstance(port, bool):
        raise TypeError("Port must be a number between 1 and 65535.")
    if isinstance(port, int):
        port_number = port
    elif isinstance(port, str) and re.fullmatch(r"[0-9]+", port.strip()):
        port_number = int(port.strip())
    else:
        raise ValueError("Port must be a whole number between 1 and 65535.")
    if not 1 <= port_number <= 65535:
        raise ValueError("Port must be a number between 1 and 65535.")
    return f"http://{authority}:{port_number}"


class AtlasDashboardHTTPServer(ThreadingHTTPServer):
    """Keep the selected drone address for dashboard API requests."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        address: tuple[str, int],
        *,
        drone_platform_path: Path | None = None,
        px4_master: str = "tcp:192.168.200.28:5760",
    ) -> None:
        self.address_family = (
            socket.AF_INET6 if ":" in address[0].strip("[]") else socket.AF_INET
        )
        self.drone_url_lock = threading.Lock()
        self.drone_url: str | None = None
        self.prompt_lock = threading.Lock()
        self.operator_prompt: dict[str, Any] | None = None
        self.drone_platform_path = drone_platform_path
        self.px4_master = px4_master
        self.viewer_probe_locks = {
            PX4_FENCE_ROUTE: threading.Lock(), PX4_RC_ROUTE: threading.Lock()
        }
        self.viewer_probe_cache: dict[str, tuple[float, dict[str, Any]]] = {}
        super().__init__(address, AtlasDashboardRequestHandler)


class AtlasDashboardRequestHandler(BaseHTTPRequestHandler):
    """Serve dashboard assets and proxy the selected bridge API."""

    server_version = "AtlasDashboardUI/1.0"

    def do_GET(self) -> None:
        path = urlsplit(self.path).path
        if path == PX4_CHECKER_ROUTE:
            platform = self.server.drone_platform_path  # type: ignore[attr-defined]
            script = (
                platform / "scripts" / "aaa_launching" / "aaa_px4_check.py"
                if platform is not None
                else None
            )
            self._send_json(
                HTTPStatus.OK,
                {
                    "configured": bool(script and script.is_file()),
                    "drone_platform_path": str(platform.resolve()) if platform else None,
                    "px4_master": self.server.px4_master,  # type: ignore[attr-defined]
                },
            )
            return
        if path in {PX4_HEALTH_ROUTE, PX4_DISARMED_ROUTE}:
            self._px4_probe(path, urlsplit(self.path).query)
            return
        if path in {PX4_FENCE_ROUTE, PX4_RC_ROUTE}:
            self._viewer_probe(path)
            return
        if path == OPERATOR_ROUTE:
            with self.server.prompt_lock:  # type: ignore[attr-defined]
                prompt = self.server.operator_prompt  # type: ignore[attr-defined]
                self._send_json(HTTPStatus.OK, prompt or {})
            return
        if path in {SNAPSHOT_ROUTE, STREAM_ROUTE}:
            self._proxy_drone(path)
            return
        self._serve_dashboard_file(path)

    def _px4_probe(self, route: str, query: str) -> None:
        """Run the platform's read-only MAVLink check on the laptop host."""

        if not _is_loopback_host(self.client_address[0]):
            self._send_json(HTTPStatus.FORBIDDEN, {"ok": False, "errors": ["Local access required"]})
            return
        platform = self.server.drone_platform_path  # type: ignore[attr-defined]
        if platform is None:
            self._send_json(HTTPStatus.SERVICE_UNAVAILABLE, {"ok": False, "errors": ["drone_platform_path is not configured"]})
            return
        script = platform / "scripts" / "aaa_launching" / "aaa_px4_check.py"
        if not script.is_file():
            self._send_json(HTTPStatus.SERVICE_UNAVAILABLE, {"ok": False, "errors": [f"PX4 checker is missing: {script}"]})
            return
        profiles = parse_qs(query, keep_blank_values=True).get("profile", ["alternative"])
        if len(profiles) != 1 or profiles[0] not in FENCE_PROFILE_FILES:
            self._send_json(HTTPStatus.BAD_REQUEST, {"ok": False, "errors": ["Unknown fence profile"]})
            return
        plan = platform / "config" / "platforms" / "prototype-uav-01" / "px4" / FENCE_PROFILE_FILES[profiles[0]]
        check = "health" if route == PX4_HEALTH_ROUTE else "disarmed"
        try:
            result = subprocess.run(
                [sys.executable, str(script), check, "--master", self.server.px4_master,
                 "--plan", str(plan)],  # type: ignore[attr-defined]
                capture_output=True,
                text=True,
                timeout=16 if check == "health" else 11,
                check=False,
            )
            lines = [line for line in result.stdout.splitlines() if line.strip()]
            payload = json.loads(lines[-1]) if lines else None
            if not isinstance(payload, dict):
                raise TypeError("PX4 checker returned no JSON object")
            if result.returncode != 0:
                payload["ok"] = False
                if not payload.get("errors"):
                    payload["errors"] = [
                        f"PX4 checker exited {result.returncode}: {result.stderr.strip()[-300:]}"
                    ]
        except (OSError, TypeError, ValueError, subprocess.TimeoutExpired) as exc:
            payload = {"ok": False, "errors": [f"PX4 {check} check failed: {exc}"]}
        self._send_json(HTTPStatus.OK, payload)

    def _viewer_probe(self, route: str) -> None:
        """Serve bounded PX4 readbacks with one in-flight probe per metric."""

        if not _is_loopback_host(self.client_address[0]):
            self._send_json(HTTPStatus.FORBIDDEN, {"ok": False, "reason": "Local access required"})
            return
        with self.server.drone_url_lock:  # type: ignore[attr-defined]
            drone_url = self.server.drone_url  # type: ignore[attr-defined]
        if not drone_url or not _is_loopback_host(urlsplit(drone_url).hostname or ""):
            self._send_json(HTTPStatus.CONFLICT, {"ok": False, "reason": "Connect to the local Atlas bridge first"})
            return
        platform = self.server.drone_platform_path  # type: ignore[attr-defined]
        if platform is None:
            self._send_json(HTTPStatus.SERVICE_UNAVAILABLE, {"ok": False, "reason": "drone_platform_path is not configured"})
            return

        if route == PX4_FENCE_ROUTE:
            command = [
                sys.executable, str(PROJECT_ROOT / "scripts" / "probe_px4_fence.py"),
                "--master", self.server.px4_master, "--platform-root", str(platform),  # type: ignore[attr-defined]
            ]
            interval, timeout = 30, 20
        else:
            script = platform / "scripts" / "aaa_launching" / "aaa_px4_check.py"
            if not script.is_file():
                self._send_json(HTTPStatus.SERVICE_UNAVAILABLE, {"ok": False, "reason": f"PX4 checker is missing: {script}"})
                return
            command = [
                sys.executable, str(script), "rc", "--master",
                self.server.px4_master,  # type: ignore[attr-defined]
            ]
            interval, timeout = 5, 16

        lock = self.server.viewer_probe_locks[route]  # type: ignore[attr-defined]
        with lock:
            cached = self.server.viewer_probe_cache.get(route)  # type: ignore[attr-defined]
            if cached and cached[0] > time.monotonic():
                payload = cached[1]
            else:
                try:
                    result = subprocess.run(
                        command, capture_output=True, text=True, timeout=timeout,
                        check=False,
                    )
                    lines = [line for line in result.stdout.splitlines() if line.strip()]
                    result_payload = json.loads(lines[-1]) if lines else None
                    if not isinstance(result_payload, dict):
                        raise TypeError("PX4 probe returned no JSON object")
                    if result.returncode or result_payload.get("ok") is not True:
                        reasons = result_payload.get("errors") or []
                        reason = result_payload.get("reason") or "; ".join(map(str, reasons))
                        raise ValueError(reason or "PX4 probe failed")
                    if route == PX4_RC_ROUTE:
                        quality = int(result_payload.get("link_quality", -1))
                        if not 0 <= quality <= 100:
                            raise ValueError("PX4 RC link quality is unavailable")
                        payload = {"ok": True, "link_quality_percent": quality}
                    else:
                        payload = result_payload
                except (OSError, TypeError, ValueError, subprocess.TimeoutExpired) as exc:
                    payload = {"ok": False, "reason": str(exc)}
                payload = {
                    **payload,
                    "checked_at": datetime.now(UTC).isoformat(timespec="milliseconds").replace("+00:00", "Z"),
                }
                # The imported fence stays fixed for this dashboard connection;
                # failed imports can still retry, and RC quality keeps expiring.
                cache_seconds = (
                    float("inf")
                    if route == PX4_FENCE_ROUTE and payload.get("ok") is True
                    else interval
                )
                self.server.viewer_probe_cache[route] = (time.monotonic() + cache_seconds, payload)  # type: ignore[attr-defined]
        self._send_json(HTTPStatus.OK, payload)

    def do_POST(self) -> None:
        path = urlsplit(self.path).path
        if path == CONNECT_ROUTE:
            self._connect_drone()
            return
        if path in {CONFIRM_ROUTE, CANCEL_ROUTE}:
            self._proxy_confirmation(path)
            return
        if path == OPERATOR_ROUTE:
            self._operator_prompt()
            return
        self.send_error(HTTPStatus.NOT_FOUND)

    def _proxy_confirmation(self, route: str = CONFIRM_ROUTE) -> None:
        """Relay an operator approval only to a bridge on this machine."""

        if not _is_loopback_host(self.client_address[0]):
            self._send_json(
                HTTPStatus.FORBIDDEN,
                {"error": "Use the local dashboard to confirm a scenario."},
            )
            return
        if self.headers.get_content_type() != "application/json":
            self._send_json(
                HTTPStatus.UNSUPPORTED_MEDIA_TYPE,
                {"error": "Confirmation requires application/json."},
            )
            return
        with self.server.drone_url_lock:  # type: ignore[attr-defined]
            drone_url = self.server.drone_url  # type: ignore[attr-defined]
        if not drone_url or not _is_loopback_host(urlsplit(drone_url).hostname or ""):
            self._send_json(
                HTTPStatus.CONFLICT,
                {"error": "Connect to the local Atlas bridge before confirming."},
            )
            return
        try:
            content_length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            content_length = 0
        if not 0 < content_length <= MAX_CONNECT_BODY_BYTES:
            self._send_json(
                HTTPStatus.BAD_REQUEST,
                {"error": "Provide a small confirmation request."},
            )
            return
        body = self.rfile.read(content_length)
        try:
            with urlopen(
                Request(
                    f"{drone_url}{CONFIRM_PATH if route == CONFIRM_ROUTE else CANCEL_PATH}",
                    data=body,
                    headers={
                        "Content-Type": "application/json",
                        "Accept": "application/json",
                    },
                    method="POST",
                ),
                timeout=5,
            ) as response:
                self._send_upstream(
                    response.status,
                    response.headers.get_content_type(),
                    response.read(),
                )
        except HTTPError as exc:
            self._send_upstream(exc.code, exc.headers.get_content_type(), exc.read())
        except (TimeoutError, URLError, OSError) as exc:
            self._send_json(
                HTTPStatus.BAD_GATEWAY,
                {"error": f"Unable to reach the Atlas bridge: {exc}"},
            )

    def _operator_prompt(self) -> None:
        """Exchange nonce-bound AAA startup responses with the local operator."""

        if not _is_loopback_host(self.client_address[0]):
            self._send_json(
                HTTPStatus.FORBIDDEN, {"error": "Local operator access required"}
            )
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= MAX_CONNECT_BODY_BYTES:
                raise ValueError("Invalid prompt request length")
            value = json.loads(self.rfile.read(length).decode("utf-8"))
            if not isinstance(value, dict):
                raise TypeError("Prompt request must be an object")
        except (TypeError, ValueError, UnicodeDecodeError) as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
            return
        action = value.get("action")
        with self.server.prompt_lock:  # type: ignore[attr-defined]
            current = self.server.operator_prompt  # type: ignore[attr-defined]
            if action == "request" and all(
                isinstance(value.get(key), str) and value[key]
                for key in ("run_id", "id", "message")
            ):
                choices = value.get("choices")
                kind = value.get("kind", "aaa")
                if (
                    not isinstance(choices, list)
                    or not choices
                    or any(
                        not isinstance(choice, str) or not choice for choice in choices
                    )
                    or not isinstance(kind, str)
                    or kind not in {"aaa", "battery_change"}
                ):
                    self._send_json(
                        HTTPStatus.BAD_REQUEST, {"error": "Valid prompt kind and choices are required"}
                    )
                    return
                layout = value.get("layout")
                if layout is not None and (
                    kind != "aaa"
                    or not isinstance(layout, dict)
                    or not isinstance(layout.get("message"), str)
                    or not layout["message"]
                    or type(layout.get("omitted")) is not int
                    or layout["omitted"] < 0
                    or not isinstance(layout.get("rows"), list)
                    or any(
                        not isinstance(row, dict)
                        or any(not isinstance(row.get(key), str) for key in ("name", "position", "size", "yaw"))
                        for row in layout["rows"]
                    )
                ):
                    self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Invalid AAA layout table"})
                    return
                self.server.operator_prompt = {  # type: ignore[attr-defined]
                    "run_id": value["run_id"],
                    "id": value["id"],
                    "kind": kind,
                    "message": value["message"],
                    "choices": choices,
                    "answer": None,
                    "created_at": time.time(),
                    **({"layout": layout} if layout is not None else {}),
                }
                response = {"accepted": True}
            elif (
                action == "respond"
                and current
                and all(current.get(key) == value.get(key) for key in ("run_id", "id"))
                and value.get("answer") in current["choices"]
            ):
                current["answer"] = value["answer"]
                response = {"accepted": True}
            else:
                self._send_json(
                    HTTPStatus.CONFLICT, {"error": "Stale or invalid operator prompt"}
                )
                return
        self._send_json(HTTPStatus.OK, response)

    def _connect_drone(self) -> None:
        try:
            content_length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Invalid request body."})
            return
        if content_length <= 0 or content_length > MAX_CONNECT_BODY_BYTES:
            self._send_json(
                HTTPStatus.BAD_REQUEST,
                {"error": "Provide the bridge host and port in a small JSON request."},
            )
            return
        try:
            payload = json.loads(self.rfile.read(content_length).decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Invalid JSON body."})
            return
        if not isinstance(payload, dict):
            self._send_json(
                HTTPStatus.BAD_REQUEST,
                {"error": "Request body must be a JSON object."},
            )
            return

        host = payload.get("host")
        port = payload.get("port", DEFAULT_DRONE_PORT)
        try:
            drone_url = build_drone_url(host, port)
        except (TypeError, ValueError) as exc:
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": str(exc)})
            return

        try:
            with urlopen(
                Request(
                    f"{drone_url}{SNAPSHOT_PATH}",
                    headers={"Accept": "application/json"},
                ),
                timeout=4,
            ) as response:
                connected = response.status == HTTPStatus.OK
                error = None
                if connected:
                    try:
                        json.loads(response.read().decode("utf-8"))
                    except (UnicodeDecodeError, json.JSONDecodeError):
                        connected = False
                        error = "Bridge returned an invalid dashboard snapshot."
                else:
                    error = f"Atlas bridge returned HTTP {response.status}."
        except HTTPError as exc:
            connected = False
            error = f"Atlas bridge returned HTTP {exc.code}."
        except (TimeoutError, URLError, OSError, ValueError) as exc:
            connected = False
            error = f"Unable to reach the Atlas bridge: {exc}"

        # A browser may retry a saved address after the local bridge is already
        # connected. Keep the working proxy target if that address is unreachable.
        if connected:
            with self.server.drone_url_lock:  # type: ignore[attr-defined]
                previous_url = self.server.drone_url  # type: ignore[attr-defined]
                self.server.drone_url = drone_url  # type: ignore[attr-defined]
            if previous_url != drone_url:
                for route, lock in self.server.viewer_probe_locks.items():  # type: ignore[attr-defined]
                    with lock:
                        self.server.viewer_probe_cache.pop(route, None)  # type: ignore[attr-defined]

        self._send_json(
            HTTPStatus.OK,
            {
                "connected": connected,
                "host": host.strip(),
                "port": int(port),
                "error": error,
            },
        )

    def _proxy_drone(self, route: str) -> None:
        with self.server.drone_url_lock:  # type: ignore[attr-defined]
            drone_url = self.server.drone_url  # type: ignore[attr-defined]
        if not drone_url:
            self._send_json(
                HTTPStatus.CONFLICT,
                {"error": "Connect to an Atlas bridge before requesting telemetry."},
            )
            return

        streaming = route == STREAM_ROUTE
        path = STREAM_PATH if streaming else SNAPSHOT_PATH
        headers = {"Accept": "text/event-stream" if streaming else "application/json"}
        try:
            with urlopen(
                Request(f"{drone_url}{path}", headers=headers),
                timeout=3600 if streaming else 5,
            ) as response:
                if streaming:
                    self._send_stream(response)
                else:
                    self._send_upstream(
                        response.status,
                        response.headers.get_content_type(),
                        response.read(),
                    )
        except HTTPError as exc:
            self._send_upstream(exc.code, exc.headers.get_content_type(), exc.read())
        except (BrokenPipeError, ConnectionResetError):
            return
        except (TimeoutError, URLError, OSError) as exc:
            self._send_json(
                HTTPStatus.BAD_GATEWAY,
                {"error": f"Unable to reach the Atlas bridge: {exc}"},
            )

    def _serve_dashboard_file(self, requested_path: str) -> None:
        decoded_path = unquote(requested_path)
        relative = (
            "atlas_dashboard.html" if decoded_path == "/" else decoded_path.lstrip("/")
        )
        candidate = (DASHBOARD_ROOT / relative).resolve()
        try:
            candidate.relative_to(DASHBOARD_ROOT.resolve())
        except ValueError:
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        if not candidate.is_file():
            self.send_error(HTTPStatus.NOT_FOUND)
            return

        content_type = mimetypes.guess_type(candidate.name)[0]
        if candidate.suffix in {".js", ".mjs"}:
            content_type = "text/javascript; charset=utf-8"
        elif candidate.suffix == ".css":
            content_type = "text/css; charset=utf-8"
        content_type = content_type or "application/octet-stream"
        body = candidate.read_bytes()
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_stream(self, response: Any) -> None:
        self.send_response(response.status)
        self.send_header(
            "Content-Type",
            response.headers.get("Content-Type", "text/event-stream; charset=utf-8"),
        )
        self.send_header(
            "Cache-Control", response.headers.get("Cache-Control", "no-cache")
        )
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True

        while True:
            try:
                chunk = response.read1(16_384)
            except (TimeoutError, OSError) as exc:
                self.log_error(
                    "Atlas dashboard event stream ended unexpectedly: %s", exc
                )
                return
            if not chunk:
                return
            self.wfile.write(chunk)
            self.wfile.flush()

    def _send_json(self, status: HTTPStatus, payload: object) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_upstream(self, status: int, content_type: str, body: bytes) -> None:
        self.send_response(status)
        self.send_header("Content-Type", content_type or "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1", help="UI bind address.")
    parser.add_argument("--port", type=int, default=8081, help="UI port.")
    parser.add_argument("--drone-platform-path", type=Path)
    parser.add_argument("--px4-master", default="tcp:192.168.200.28:5760")
    parser.add_argument(
        "--allow-non-loopback",
        action="store_true",
        help="Allow binding the unauthenticated dashboard beyond loopback.",
    )
    return parser.parse_args()


def main() -> None:
    settings = parse_args()
    try:
        validate_bind_host(
            settings.host,
            allow_non_loopback=settings.allow_non_loopback,
        )
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        raise SystemExit(2) from exc
    if settings.allow_non_loopback and not _is_loopback_host(settings.host):
        print(
            "WARNING: the dashboard is unauthenticated and proxies telemetry "
            "from the selected drone.",
            file=sys.stderr,
        )

    server = AtlasDashboardHTTPServer(
        (settings.host, settings.port),
        drone_platform_path=settings.drone_platform_path,
        px4_master=settings.px4_master,
    )
    print(f"Atlas dashboard: http://{settings.host}:{settings.port}/")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("Stopping Atlas dashboard.")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
