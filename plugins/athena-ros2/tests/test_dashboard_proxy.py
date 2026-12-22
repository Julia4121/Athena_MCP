"""Standalone Atlas dashboard server and drone address validation tests."""

from __future__ import annotations

import importlib.util
import json
import sys
from collections.abc import Iterator
from contextlib import AbstractContextManager, contextmanager
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock, Thread
from types import SimpleNamespace
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

from ros_packages.atlas_bringup.atlas_bringup.config import DASHBOARD_ROOM

PROJECT_ROOT = Path(__file__).resolve().parents[1]
DASHBOARD_SERVER_PATH = PROJECT_ROOT / "scripts" / "startup_atlas_dashboard.py"
spec = importlib.util.spec_from_file_location(
    "atlas_dashboard_server", DASHBOARD_SERVER_PATH
)
assert spec is not None and spec.loader is not None
dashboard_ui = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = dashboard_ui
spec.loader.exec_module(dashboard_ui)


class _DroneHandler(BaseHTTPRequestHandler):
    stream_requests = 0
    stream_lock = Lock()
    last_confirmation: dict[str, object] | None = None

    def do_GET(self) -> None:
        if self.path == "/v1/atlas/snapshot":
            self._json(
                HTTPStatus.OK,
                {
                    "schema_version": 1,
                    "revision": 0,
                    "room": DASHBOARD_ROOM,
                    "telemetry": None,
                    "scenario": None,
                    "trajectory": [],
                    "events": [],
                },
            )
            return
        if self.path == "/v1/atlas/stream":
            with self.stream_lock:
                type(self).stream_requests += 1
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            self.wfile.write(b'id: 1\nevent: snapshot\ndata: {"schema_version":1}\n\n')
            self.wfile.flush()
            return
        self._json(HTTPStatus.NOT_FOUND, {"error": "Not found."})

    def do_POST(self) -> None:
        responses = {
            "/v1/atlas/scenario-confirmation": "confirmed",
            "/v1/atlas/scenario-cancellation": "cancelled",
        }
        result = responses.get(self.path)
        if result is None:
            self._json(HTTPStatus.NOT_FOUND, {"error": "Not found."})
            return
        type(self).last_confirmation = json.loads(
            self.rfile.read(int(self.headers["Content-Length"]))
        )
        self._json(HTTPStatus.OK, {result: True})

    def _json(self, status: HTTPStatus, payload: object) -> None:
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *_: object) -> None:
        return


@contextmanager
def _serve(server: ThreadingHTTPServer) -> Iterator[str]:
    # Tests issue real HTTP requests but can stop polling as soon as they finish.
    thread = Thread(
        target=server.serve_forever, kwargs={"poll_interval": 0.01}, daemon=True
    )
    thread.start()
    try:
        host, port = server.server_address[:2]
        yield f"http://{host}:{port}"
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def _serve_drone() -> AbstractContextManager[str]:
    return _serve(ThreadingHTTPServer(("127.0.0.1", 0), _DroneHandler))


def _serve_dashboard(
    *, drone_platform_path: Path | None = None
) -> AbstractContextManager[str]:
    server = dashboard_ui.AtlasDashboardHTTPServer(
        ("127.0.0.1", 0), drone_platform_path=drone_platform_path
    )
    return _serve(server)


def _request_json(
    url: str, payload: object | None = None
) -> tuple[int, dict[str, object]]:
    request = Request(url, method="GET" if payload is None else "POST")
    if payload is not None:
        request.add_header("Content-Type", "application/json")
        request.data = json.dumps(payload).encode("utf-8")
    try:
        with urlopen(request, timeout=3) as response:
            return response.status, json.loads(response.read().decode("utf-8"))
    except HTTPError as exc:
        return exc.code, json.loads(exc.read().decode("utf-8"))


def test_dashboard_address_validation_rejects_urls_and_fractional_ports() -> None:
    assert dashboard_ui.build_drone_url("192.168.1.42", 8765) == (
        "http://192.168.1.42:8765"
    )
    assert dashboard_ui.build_drone_url("[2001:db8::42]", "8765") == (
        "http://[2001:db8::42]:8765"
    )
    assert dashboard_ui.build_drone_url("127.0.0.1", 8765) == "http://127.0.0.1:8765"
    assert dashboard_ui.build_drone_url("localhost", 8765) == "http://localhost:8765"
    for host, port in (
        ("https://drone", 8765),
        ("127.0.0.01", 8765),
        ("::ffff:127.0.0.1", 8765),
        ("drone.local", 4.5),
    ):
        with pytest.raises(ValueError):
            dashboard_ui.build_drone_url(host, port)


def test_standalone_dashboard_connects_and_relays_stream(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    _DroneHandler.stream_requests = 0
    with _serve_drone() as drone_url, _serve_dashboard() as dashboard_url:
        monkeypatch.setattr(
            dashboard_ui, "build_drone_url", lambda host, port: drone_url
        )

        status, result = _request_json(
            f"{dashboard_url}/api/atlas/connect",
            {"host": "drone.local", "port": 8765},
        )
        assert status == HTTPStatus.OK
        assert result["connected"] is True

        status, snapshot = _request_json(f"{dashboard_url}/api/atlas/snapshot")
        assert status == HTTPStatus.OK
        assert snapshot["schema_version"] == 1

        for _ in range(2):
            with urlopen(f"{dashboard_url}/api/atlas/stream", timeout=3) as response:
                assert response.headers.get_content_type() == "text/event-stream"
                assert b"event: snapshot" in response.read()
        assert _DroneHandler.stream_requests == 2


def test_failed_saved_address_keeps_working_bridge(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    with _serve_drone() as drone_url, _serve_dashboard() as dashboard_url:
        monkeypatch.setattr(
            dashboard_ui,
            "build_drone_url",
            lambda host, port: "http://127.0.0.1:1"
            if host == "saved-unreachable"
            else drone_url,
        )
        connect = f"{dashboard_url}/api/atlas/connect"
        status, result = _request_json(connect, {"host": "local", "port": 8765})
        assert status == HTTPStatus.OK and result["connected"] is True

        status, result = _request_json(
            connect, {"host": "saved-unreachable", "port": 8765}
        )
        assert status == HTTPStatus.OK and result["connected"] is False
        status, snapshot = _request_json(f"{dashboard_url}/api/atlas/snapshot")
        assert status == HTTPStatus.OK
        assert snapshot["schema_version"] == 1


def test_aaa_operator_prompt_is_nonce_bound() -> None:
    with _serve_dashboard() as dashboard_url:
        endpoint = f"{dashboard_url}/api/atlas/operator-prompt"
        status, prompt = _request_json(endpoint)
        assert status == HTTPStatus.OK and prompt == {}
        status, response = _request_json(
            endpoint,
            {
                "action": "request",
                "run_id": "run-1",
                "id": "nonce-1",
                "message": "Place the drone at origin",
                "choices": ["READY", "CANCEL"],
            },
        )
        assert status == HTTPStatus.OK and response["accepted"] is True
        status, prompt = _request_json(endpoint)
        assert prompt["message"] == "Place the drone at origin"
        assert prompt["kind"] == "aaa"
        assert prompt["answer"] is None
        status, _ = _request_json(
            endpoint,
            {
                "action": "respond",
                "run_id": "run-1",
                "id": "old",
                "answer": "READY",
            },
        )
        assert status == HTTPStatus.CONFLICT
        status, response = _request_json(
            endpoint,
            {
                "action": "respond",
                "run_id": "run-1",
                "id": "nonce-1",
                "answer": "READY",
            },
        )
        assert status == HTTPStatus.OK and response["accepted"] is True
        assert _request_json(endpoint)[1]["answer"] == "READY"


def test_battery_prompt_kind_keeps_nonce_binding() -> None:
    with _serve_dashboard() as dashboard_url:
        endpoint = f"{dashboard_url}/api/atlas/operator-prompt"
        status, response = _request_json(endpoint, {
            "action": "request", "kind": "battery_change", "run_id": "run-1",
            "id": "battery-1", "message": "Change the battery",
            "choices": ["Battery changed", "Cancel run"],
        })
        assert status == HTTPStatus.OK and response["accepted"] is True
        assert _request_json(endpoint)[1]["kind"] == "battery_change"
        status, _ = _request_json(endpoint, {
            "action": "respond", "run_id": "run-1", "id": "old",
            "answer": "Battery changed",
        })
        assert status == HTTPStatus.CONFLICT
        status, response = _request_json(endpoint, {
            "action": "respond", "run_id": "run-1", "id": "battery-1",
            "answer": "Battery changed",
        })
        assert status == HTTPStatus.OK and response["accepted"] is True
        assert _request_json(endpoint)[1]["answer"] == "Battery changed"


def test_layout_table_is_available_on_the_operator_prompt() -> None:
    layout = {
        "message": "Compare the physical layout with the replay.",
        "frame_id": "map", "takeoff_pose": [0, 0, 0],
        "planned_path": {"status": "partial", "segments": [[[0, 0, 0], [0, 0, 1]], [[4, 2, 1], [4, 2, 0]]]},
        "rows": [{"name": "box_1", "position": "F +2.00, R -0.50, Z +0.25 m",
                  "size": "0.70 × 0.60 × 0.50 m", "yaw": "+90°", "position_m": [2, -0.5, 0.25],
                  "size_m": [0.7, 0.6, 0.5], "rotation_deg": [0, 0, 90]}],
        "omitted": 0,
    }
    prompt = {
        "action": "request", "run_id": "run-1", "id": "layout-1", "message": "Compare the replay with box_1.",
        "choices": ["Layout matches", "Cancel run"], "layout": layout,
    }
    with _serve_dashboard() as dashboard_url:
        endpoint = f"{dashboard_url}/api/atlas/operator-prompt"
        status, response = _request_json(endpoint, prompt)
        assert status == HTTPStatus.OK and response["accepted"] is True
        status, shown = _request_json(endpoint)
        assert status == HTTPStatus.OK and shown["layout"] == layout
        assert shown["message"] == prompt["message"]

        status, _ = _request_json(endpoint, {**prompt, "layout": {**layout, "rows": [{"name": "incomplete"}]}})
        assert status == HTTPStatus.BAD_REQUEST
        assert _request_json(endpoint)[1]["layout"] == layout


def test_dashboard_proxies_fixed_read_only_px4_checks(tmp_path: Path) -> None:
    script = tmp_path / "scripts" / "aaa_launching" / "aaa_px4_check.py"
    script.parent.mkdir(parents=True)
    script.write_text(
        "import json, sys\n"
        "print(json.dumps({'ok': True, 'armed': False, 'check': sys.argv[1]}))\n",
        encoding="utf-8",
    )
    with _serve_dashboard(drone_platform_path=tmp_path) as dashboard_url:
        status, checker = _request_json(f"{dashboard_url}/api/atlas/px4-checker")
        assert status == HTTPStatus.OK
        assert checker["configured"] is True
        assert checker["drone_platform_path"] == str(tmp_path.resolve())
        for route, check in (("px4-health", "health"), ("px4-disarmed", "disarmed")):
            status, result = _request_json(f"{dashboard_url}/api/atlas/{route}")
            assert status == HTTPStatus.OK
            assert result == {"ok": True, "armed": False, "check": check}
        status, _ = _request_json(f"{dashboard_url}/api/atlas/px4-health?profile=invalid")
        assert status == HTTPStatus.BAD_REQUEST


def test_dashboard_selects_original_plan_for_health(tmp_path: Path) -> None:
    script = tmp_path / "scripts" / "aaa_launching" / "aaa_px4_check.py"
    script.parent.mkdir(parents=True)
    script.write_text(
        "import json, sys\nprint(json.dumps({'ok': True, 'plan': sys.argv[-1]}))\n",
        encoding="utf-8",
    )
    with _serve_dashboard(drone_platform_path=tmp_path) as dashboard_url:
        status, result = _request_json(
            f"{dashboard_url}/api/atlas/px4-health?profile=original"
        )
    assert status == HTTPStatus.OK
    assert result["plan"].endswith("/original_fence.plan")


def test_viewer_probes_keep_imported_fence_and_refresh_numeric_rc(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    checker = tmp_path / "scripts" / "aaa_launching" / "aaa_px4_check.py"
    checker.parent.mkdir(parents=True)
    checker.write_text("# test checker\n", encoding="utf-8")
    calls: list[list[str]] = []
    now = [100.0]
    monkeypatch.setattr(dashboard_ui, "time", SimpleNamespace(monotonic=lambda: now[0]))

    def fake_run(command: list[str], **_: object) -> SimpleNamespace:
        calls.append(command)
        payload = (
            {"ok": True, "frame_id": "map", "polygon_xy_m": [[-5, -5], [5, -5], [5, 5]], "ceiling_z_m": 2}
            if "probe_px4_fence.py" in command[1]
            else {"ok": True, "link_quality": "98"}
        )
        return SimpleNamespace(stdout=json.dumps(payload), stderr="", returncode=0)

    monkeypatch.setattr(dashboard_ui.subprocess, "run", fake_run)
    with _serve_drone() as bridge_url, _serve_dashboard(drone_platform_path=tmp_path) as dashboard_url:
        monkeypatch.setattr(dashboard_ui, "build_drone_url", lambda host, port: bridge_url)
        _request_json(f"{dashboard_url}/api/atlas/connect", {"host": "127.0.0.1", "port": 8765})
        for _ in range(2):
            status, fence = _request_json(f"{dashboard_url}/api/atlas/px4-fence")
            assert status == HTTPStatus.OK
            assert fence["ok"] is True
            assert fence["polygon_xy_m"][0] == [-5, -5]
            assert isinstance(fence["checked_at"], str)
            status, rc = _request_json(f"{dashboard_url}/api/atlas/px4-rc")
            assert status == HTTPStatus.OK
            assert rc["link_quality_percent"] == 98
            now[0] += 31
        assert sum("probe_px4_fence.py" in call[1] for call in calls) == 1
        assert sum("aaa_px4_check.py" in call[1] for call in calls) == 2


def test_viewer_probe_retries_unsupported_fence_without_shading_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    now = [100.0]
    calls = [0]
    monkeypatch.setattr(dashboard_ui, "time", SimpleNamespace(monotonic=lambda: now[0]))

    def fake_run(*args: object, **kwargs: object) -> SimpleNamespace:
        calls[0] += 1
        return SimpleNamespace(
            stdout=(
                '{"ok": false, "reason": "Unsupported PX4 fence shape"}'
                if calls[0] == 1
                else '{"ok": true, "frame_id": "map", "polygon_xy_m": [[-5, -5], [5, -5], [5, 5]], "ceiling_z_m": 2}'
            ),
            stderr="", returncode=1 if calls[0] == 1 else 0,
        )

    monkeypatch.setattr(
        dashboard_ui.subprocess,
        "run",
        fake_run,
    )
    with _serve_drone() as bridge_url, _serve_dashboard(drone_platform_path=tmp_path) as dashboard_url:
        monkeypatch.setattr(dashboard_ui, "build_drone_url", lambda host, port: bridge_url)
        _request_json(f"{dashboard_url}/api/atlas/connect", {"host": "127.0.0.1", "port": 8765})
        status, fence = _request_json(f"{dashboard_url}/api/atlas/px4-fence")
        assert status == HTTPStatus.OK
        assert fence["ok"] is False
        assert fence["reason"] == "Unsupported PX4 fence shape"
        assert "polygon_xy_m" not in fence
        now[0] += 31
        status, fence = _request_json(f"{dashboard_url}/api/atlas/px4-fence")
        assert status == HTTPStatus.OK
        assert fence["ok"] is True
        assert calls[0] == 2


def test_imported_fence_is_cleared_for_a_different_bridge(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    calls = [0]

    def fake_run(*args: object, **kwargs: object) -> SimpleNamespace:
        calls[0] += 1
        return SimpleNamespace(
            stdout='{"ok": true, "frame_id": "map", "polygon_xy_m": [[-5, -5], [5, -5], [5, 5]], "ceiling_z_m": 2}',
            stderr="", returncode=0,
        )

    monkeypatch.setattr(dashboard_ui.subprocess, "run", fake_run)
    with (
        _serve_drone() as first_bridge,
        _serve_drone() as second_bridge,
        _serve_dashboard(drone_platform_path=tmp_path) as dashboard_url,
    ):
        monkeypatch.setattr(
            dashboard_ui, "build_drone_url",
            lambda host, port: first_bridge if port == 8765 else second_bridge,
        )
        _request_json(f"{dashboard_url}/api/atlas/connect", {"host": "127.0.0.1", "port": 8765})
        _request_json(f"{dashboard_url}/api/atlas/px4-fence")
        _request_json(f"{dashboard_url}/api/atlas/connect", {"host": "127.0.0.1", "port": 8765})
        _request_json(f"{dashboard_url}/api/atlas/px4-fence")
        assert calls[0] == 1
        _request_json(f"{dashboard_url}/api/atlas/connect", {"host": "127.0.0.1", "port": 8766})
        _request_json(f"{dashboard_url}/api/atlas/px4-fence")
        assert calls[0] == 2


@pytest.mark.parametrize(("route", "response_key"), [
    ("scenario-confirmation", "confirmed"),
    ("scenario-cancellation", "cancelled"),
])
def test_standalone_dashboard_relays_local_scenario_decision(
    monkeypatch: pytest.MonkeyPatch, route: str, response_key: str,
) -> None:
    _DroneHandler.last_confirmation = None
    with _serve_drone() as bridge_url, _serve_dashboard() as dashboard_url:
        monkeypatch.setattr(
            dashboard_ui, "build_drone_url", lambda host, port: bridge_url
        )
        status, result = _request_json(
            f"{dashboard_url}/api/atlas/connect",
            {"host": "127.0.0.1", "port": 8765},
        )
        assert status == HTTPStatus.OK and result["connected"] is True
        request = {
            "run_id": "run-42",
            "scenario_id": "hover",
            "confirmation_id": "nonce",
        }
        status, result = _request_json(
            f"{dashboard_url}/api/atlas/{route}", request
        )
        assert status == HTTPStatus.OK and result[response_key] is True
        assert _DroneHandler.last_confirmation == request


def test_standalone_dashboard_reports_invalid_host() -> None:
    with _serve_dashboard() as dashboard_url:
        invalid_status, invalid = _request_json(
            f"{dashboard_url}/api/atlas/connect",
            {"host": "http://drone.local", "port": 8765},
        )
        assert invalid_status == HTTPStatus.BAD_REQUEST
        assert "host" in str(invalid["error"]).lower()


def test_standalone_dashboard_does_not_proxy_unreachable_drone(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    with _serve_dashboard() as dashboard_url:
        monkeypatch.setattr(
            dashboard_ui,
            "build_drone_url",
            lambda host, port: "http://127.0.0.1:1",
        )
        status, result = _request_json(
            f"{dashboard_url}/api/atlas/connect",
            {"host": "drone.local", "port": 8765},
        )
        assert status == HTTPStatus.OK
        assert result["connected"] is False
        assert "unable to reach" in str(result["error"]).lower()

        proxy_status, error = _request_json(f"{dashboard_url}/api/atlas/snapshot")
        assert proxy_status == HTTPStatus.CONFLICT
        assert "connect" in str(error["error"]).lower()


def test_dashboard_page_is_served_at_its_standalone_root() -> None:
    with _serve_dashboard() as dashboard_url:
        with urlopen(f"{dashboard_url}/", timeout=3) as response:
            page = response.read().decode("utf-8")
        assert "2D + altitude" in page
        assert "Room map" in page
        assert "Failed checks" not in page
        assert "Flight zone" not in page
        assert "app-nav" not in page
