"""Dashboard state, scenario confirmation, and HTTP transport for Atlas."""

from __future__ import annotations

import ipaddress
import json
import math
import socket
import threading
import time
from collections import deque
from collections.abc import Callable, Mapping
from datetime import UTC, datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any
from urllib.parse import urlsplit
from uuid import uuid4

from .config import PX4_ARM_BATTERY_MIN_PERCENT

SNAPSHOT_PATH = "/v1/atlas/snapshot"
STREAM_PATH = "/v1/atlas/stream"
CONFIRM_PATH = "/v1/atlas/scenario-confirmation"
CANCEL_PATH = "/v1/atlas/scenario-cancellation"
TRAJECTORY_CAPACITY = 4000
EVENT_CAPACITY = 24
STREAM_MIN_INTERVAL_SECONDS = 0.25


def utc_timestamp() -> str:
    """Return an ISO-8601 UTC timestamp suitable for dashboard events."""

    return datetime.now(UTC).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def _finite_number(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    number = float(value)
    return number if math.isfinite(number) else None


class DashboardState:
    """Keep a bounded, thread-safe snapshot of Vicon and runner progress."""

    def __init__(self, room: dict[str, Any], *, bridge_id: str | None = None) -> None:
        self._room = dict(room)
        self._bridge_id = bridge_id
        self._condition = threading.Condition(threading.RLock())
        self._revision = 0
        self._telemetry: dict[str, Any] | None = None
        self._status: dict[str, Any] | None = None
        self._battery: dict[str, Any] | None = None
        self._rc_signal: dict[str, Any] | None = None
        self._speed: dict[str, Any] | None = None
        self._last_status_at: float | None = None
        self._scenario: dict[str, Any] | None = None
        self._readiness: dict[str, Any] | None = None
        self._trajectory: deque[dict[str, Any]] = deque(maxlen=TRAJECTORY_CAPACITY)
        self._events: deque[dict[str, Any]] = deque(maxlen=EVENT_CAPACITY)
        self._last_trajectory_point: dict[str, Any] | None = None

    def _changed(self) -> None:
        """Publish a new revision to stream waiters; call with the lock held."""

        self._revision += 1
        self._condition.notify_all()

    def update_pose(
        self,
        x: float,
        y: float,
        z: float,
        frame_id: str,
        timestamp: str | None = None,
        *,
        yaw_deg: float | None = None,
    ) -> bool:
        """Record a Vicon pose and attach the latest PX4 flight status."""

        coordinates = tuple(_finite_number(value) for value in (x, y, z))
        if any(value is None for value in coordinates) or not frame_id:
            return False
        timestamp = timestamp or utc_timestamp()
        position = {
            "x": coordinates[0],
            "y": coordinates[1],
            "z": coordinates[2],
            "frame_id": frame_id,
        }
        with self._condition:
            status_fresh = (
                self._last_status_at is not None
                and time.monotonic() - self._last_status_at < 2.0
            )
            status = self._status if status_fresh else None
            flight_state = status or {}
            self._telemetry = {
                "timestamp": timestamp,
                "position": position,
                "yaw_deg": _finite_number(yaw_deg),
                "armed": flight_state.get("armed"),
                "nav_state_name": flight_state.get("nav_state_name", "Unavailable"),
                "frame_id": frame_id,
            }
            # Keep hand-carried or reacquired Vicon poses out of the flight trace.
            record_trajectory = self._scenario is None or (
                self._scenario.get("state") in {"arming", "running"}
                and flight_state.get("armed") is True
            )
            if record_trajectory and frame_id == self._room.get("frame_id"):
                self._append_position(position, timestamp)
            self._changed()
        return True

    def update_status(self, armed: bool, mode: str) -> None:
        """Remember recent PX4 arming and control mode for the next Vicon snapshot."""

        with self._condition:
            self._status = {"armed": armed, "nav_state_name": mode}
            self._last_status_at = time.monotonic()

    def update_battery(
        self, remaining: float, connected: bool, timestamp: str | None = None
    ) -> None:
        """Keep battery data independent of Vicon pose availability.

        The arming minimum lets the dashboard warn before approval; PX4 still
        makes the arming decision.
        """

        fraction = _finite_number(remaining)
        battery = (
            {
                "percent": fraction * 100,
                "arm_min_percent": PX4_ARM_BATTERY_MIN_PERCENT,
                "timestamp": timestamp or utc_timestamp(),
            }
            if connected and fraction is not None and 0 <= fraction <= 1
            else None
        )
        with self._condition:
            self._battery = battery
            self._changed()

    def update_rc_signal(self, lost: bool, timestamp: str | None = None) -> None:
        """Keep PX4's RC loss flag independent of the slower link probe."""

        with self._condition:
            self._rc_signal = (
                {"lost": lost, "timestamp": timestamp or utc_timestamp()}
                if isinstance(lost, bool)
                else None
            )
            self._changed()

    def update_speed(
        self, vx: float, vy: float, vz: float, valid: bool,
        timestamp: str | None = None,
    ) -> None:
        """Keep PX4's measured 3D speed independent of Vicon pose updates."""

        components = tuple(_finite_number(value) for value in (vx, vy, vz))
        speed = None
        if valid and all(value is not None for value in components):
            speed = math.sqrt(sum(float(value) ** 2 for value in components))
        with self._condition:
            self._speed = (
                {"mps": speed, "timestamp": timestamp or utc_timestamp()}
                if speed is not None else None
            )
            self._changed()

    def update_scenario_progress(self, value: object) -> tuple[bool, str | None]:
        """Accept a versioned runner update and add its event to the short log."""

        if not isinstance(value, dict):
            return False, "scenario progress must be a JSON object"
        if value.get("schema_version") != 1 or value.get("kind") != "scenario_progress":
            return False, "unsupported scenario progress schema"
        required_text = ("timestamp", "run_id", "scenario_id", "name", "state")
        if any(not isinstance(value.get(field), str) for field in required_text):
            return False, "scenario progress is missing required text fields"
        index = value.get("scenario_index")
        total = value.get("scenario_total")
        steps = value.get("steps")
        if (
            isinstance(index, bool)
            or not isinstance(index, int)
            or isinstance(total, bool)
            or not isinstance(total, int)
            or index < 1
            or total < index
        ):
            return False, "scenario index and total must be positive and consistent"
        if not isinstance(steps, list):
            return False, "scenario steps must be a list"
        scenario_state = value.get("state")
        if not isinstance(scenario_state, str) or scenario_state not in {
            "pending",
            "awaiting_confirmation",
            "arming",
            "running",
            "completed",
            "failed",
        }:
            return False, "scenario state is unsupported"
        active_step_id = value.get("active_step_id")
        if active_step_id is not None and not isinstance(active_step_id, str):
            return False, "active step ID must be text or null"
        confirmation_id = value.get("confirmation_id")
        if scenario_state == "awaiting_confirmation" and (
            not isinstance(confirmation_id, str) or not confirmation_id
        ):
            return False, "awaiting confirmation requires a confirmation ID"
        objective = value.get("objective", "")
        success_criteria = value.get("success_criteria", [])
        failure_criteria = value.get("failure_criteria", [])
        if not isinstance(objective, str) or any(
            not isinstance(items, list)
            or any(not isinstance(item, str) for item in items)
            for items in (success_criteria, failure_criteria)
        ):
            return False, "scenario objective and criteria are invalid"

        clean_steps: list[dict[str, str]] = []
        valid_states = {"pending", "running", "completed", "failed"}
        for step in steps:
            if not isinstance(step, dict):
                return False, "each scenario step must be an object"
            if not all(
                isinstance(step.get(field), str) for field in ("step_id", "label")
            ):
                return False, "scenario step is missing its ID or label"
            state = step.get("state")
            if not isinstance(state, str) or state not in valid_states:
                return False, "scenario step has an unsupported state"
            clean_steps.append(
                {
                    "step_id": step["step_id"],
                    "label": step["label"],
                    "state": state,
                }
            )

        scenario = {
            "timestamp": value["timestamp"],
            "run_id": value["run_id"],
            "scenario_id": value["scenario_id"],
            "scenario_index": index,
            "scenario_total": total,
            "name": value["name"],
            "objective": objective,
            "success_criteria": list(success_criteria),
            "failure_criteria": list(failure_criteria),
            "state": scenario_state,
            "confirmation_id": confirmation_id
            if scenario_state == "awaiting_confirmation"
            else None,
            "confirmation_status": "pending"
            if scenario_state == "awaiting_confirmation"
            else None,
            "active_step_id": active_step_id,
            "steps": clean_steps,
        }
        event = value.get("event")
        if event is not None and not isinstance(event, dict):
            return False, "scenario event must be an object or null"

        with self._condition:
            previous = self._scenario
            if (
                previous is not None
                and scenario_state == "awaiting_confirmation"
                and previous.get("run_id") == scenario["run_id"]
                and previous.get("scenario_id") == scenario["scenario_id"]
                and previous.get("confirmation_id") == confirmation_id
                and previous.get("confirmation_status") == "approved"
            ):
                scenario["confirmation_status"] = "approved"
            self._scenario = scenario
            if isinstance(event, dict):
                event_name = event.get("name")
                event_message = event.get("message")
                if isinstance(event_name, str) and isinstance(event_message, str):
                    self._events.append(
                        {
                            "timestamp": str(
                                event.get("timestamp") or value["timestamp"]
                            ),
                            "source": "scenario",
                            "name": event_name,
                            "message": event_message,
                        }
                    )
            self._changed()
        return True, None

    def approve_confirmation(self, value: object) -> tuple[bool, str | None]:
        """Approve only the currently pending run, scenario, and request ID."""

        if not isinstance(value, dict) or any(
            not isinstance(value.get(field), str) or not value[field]
            for field in ("run_id", "scenario_id", "confirmation_id")
        ):
            return False, "run_id, scenario_id, and confirmation_id are required"
        with self._condition:
            scenario = self._scenario
            if (
                scenario is None
                or scenario.get("state") != "awaiting_confirmation"
                or any(
                    scenario.get(field) != value[field]
                    for field in ("run_id", "scenario_id", "confirmation_id")
                )
            ):
                return False, "No matching scenario is awaiting confirmation"
            if scenario.get("confirmation_status") not in {"pending", "approved"}:
                return False, "Confirmation was cancelled or superseded"
            readiness = self._readiness or {}
            if (
                readiness.get("run_id") != value["run_id"]
                or readiness.get("scenario_id") != value["scenario_id"]
                or not readiness.get("ready")
                or time.monotonic() - float(readiness.get("received_at", 0)) > 1.0
            ):
                return (
                    False,
                    "Takeoff placement, PX4 fusion, landing, and disarm are not currently ready",
                )
            if scenario["confirmation_status"] == "approved":
                return True, None
            scenario["confirmation_status"] = "approved"
            self._changed()
        return True, None

    def update_readiness(self, value: object) -> tuple[bool, str | None]:
        if not isinstance(value, dict) or value.get("kind") != "preflight_readiness":
            return False, "Invalid preflight readiness message"
        if any(
            not isinstance(value.get(key), str)
            for key in ("run_id", "scenario_id", "timestamp")
        ):
            return False, "Readiness is missing run, scenario, or timestamp"
        if not isinstance(value.get("ready"), bool) or not isinstance(
            value.get("reasons"), list
        ):
            return False, "Readiness needs a boolean and reasons"
        with self._condition:
            self._readiness = {**value, "received_at": time.monotonic()}
            self._changed()
        return True, None

    def add_notice(self, message: str) -> None:
        with self._condition:
            self._events.append(
                {
                    "timestamp": utc_timestamp(),
                    "source": "atlas",
                    "name": "Operator action",
                    "message": message,
                }
            )
            self._changed()

    def cancel_confirmation(self, value: object) -> tuple[bool, str | None]:
        if not isinstance(value, dict):
            return False, "Cancellation requires run and scenario IDs"
        with self._condition:
            scenario = self._scenario
            if (
                scenario is None
                or scenario.get("run_id") != value.get("run_id")
                or scenario.get("scenario_id") != value.get("scenario_id")
                or scenario.get("state") != "awaiting_confirmation"
                or scenario.get("confirmation_status") != "pending"
            ):
                return False, "No matching scenario can be cancelled"
            scenario["state"] = "cancelled"
            scenario["confirmation_status"] = "cancelled"
            self._events.append(
                {
                    "timestamp": utc_timestamp(),
                    "source": "scenario",
                    "name": "Scenario cancelled",
                    "message": "Scenario cancelled before arming.",
                }
            )
            self._changed()
        return True, None

    def snapshot(self) -> dict[str, Any]:
        with self._condition:
            return self._snapshot_unlocked()

    def wait_for_update(
        self, after_revision: int, timeout: float
    ) -> tuple[int, dict[str, Any] | None]:
        with self._condition:
            changed = self._condition.wait_for(
                lambda: self._revision > after_revision, timeout=timeout
            )
            if not changed:
                return self._revision, None
            return self._revision, self._snapshot_unlocked()

    def _snapshot_unlocked(self) -> dict[str, Any]:
        return {
            "schema_version": 1,
            **({"bridge_id": self._bridge_id} if self._bridge_id else {}),
            "revision": self._revision,
            "updated_at": (
                self._telemetry["timestamp"]
                if self._telemetry is not None
                else self._scenario["timestamp"]
                if self._scenario is not None
                else None
            ),
            "room": dict(self._room),
            "telemetry": dict(self._telemetry) if self._telemetry is not None else None,
            "battery": dict(self._battery) if self._battery is not None else None,
            "rc_signal": dict(self._rc_signal) if self._rc_signal is not None else None,
            "speed": dict(self._speed) if self._speed is not None else None,
            "scenario": dict(self._scenario) if self._scenario is not None else None,
            "readiness": (
                {
                    **{
                        key: value
                        for key, value in self._readiness.items()
                        if key != "received_at"
                    },
                    "ready": bool(self._readiness.get("ready"))
                    and time.monotonic() - self._readiness["received_at"] <= 1.0,
                }
                if self._readiness is not None
                else None
            ),
            "trajectory": list(self._trajectory),
            "events": list(self._events),
        }

    def _append_position(self, position: dict[str, Any], timestamp: str) -> None:
        current = {**position, "timestamp": timestamp}
        previous = self._last_trajectory_point
        if previous is None or previous["frame_id"] != current["frame_id"]:
            if previous is not None:
                self._trajectory.clear()
            self._trajectory.append(current)
            self._last_trajectory_point = current
            return

        distance = math.sqrt(
            sum((current[axis] - previous[axis]) ** 2 for axis in ("x", "y", "z"))
        )
        elapsed = _timestamp_age_seconds(timestamp, previous["timestamp"])
        if distance >= 0.03 or elapsed >= 0.5:
            self._trajectory.append(current)
            self._last_trajectory_point = current


class DashboardProgressReporter:
    """Publish versioned scenario and step progress without coupling to ROS."""

    def __init__(
        self,
        scenarios: list[Mapping[str, Any]],
        run_id: str,
        publish: Callable[[dict[str, Any]], None],
        *,
        on_error: Callable[[str], None] | None = None,
    ) -> None:
        self._scenarios: list[dict[str, Any]] = []
        for scenario in scenarios:
            scenario_id = scenario.get("scenario_id")
            steps = scenario.get("steps")
            if not isinstance(scenario_id, str) or not isinstance(steps, list):
                continue
            name = str(scenario.get("name") or scenario_id).strip()
            prefix = "atlas-supervised "
            if name.lower().startswith(prefix):
                name = name[len(prefix):].lstrip()
            success_criteria = scenario.get("success_criteria")
            failure_criteria = scenario.get("failure_criteria")
            clean_steps = [
                {
                    "step_id": step["step_id"],
                    "label": str(step.get("label") or step["step_id"]),
                }
                for step in steps
                if isinstance(step, Mapping) and isinstance(step.get("step_id"), str)
            ]
            self._scenarios.append(
                {
                    "scenario_id": scenario_id,
                    "name": name or scenario_id,
                    "objective": str(scenario.get("objective") or ""),
                    "success_criteria": [
                        item for item in success_criteria if isinstance(item, str)
                    ]
                    if isinstance(success_criteria, list)
                    else [],
                    "failure_criteria": [
                        item for item in failure_criteria if isinstance(item, str)
                    ]
                    if isinstance(failure_criteria, list)
                    else [],
                    "steps": clean_steps,
                }
            )

        self._run_id = run_id
        self._publish_callback = publish
        self._on_error = on_error
        self._step_states: list[str] = []
        self._scenario_index = 0
        self._scenario_state = "pending"
        self._active_step_id: str | None = None
        self._confirmation_id: str | None = None

    @property
    def run_id(self) -> str:
        return self._run_id

    def request_scenario_confirmation(self, scenario_id: str) -> str | None:
        """Publish a dashboard approval request before this scenario may arm."""

        if not self._select_scenario(scenario_id, "awaiting_confirmation"):
            return None
        self._confirmation_id = uuid4().hex
        name = self._scenarios[self._scenario_index]["name"]
        self._emit_event(
            "Scenario confirmation required",
            f"Review {name} on the Atlas dashboard before arming.",
        )
        return self._confirmation_id

    def start_scenario(self, scenario_id: str) -> None:
        """Publish a new scenario and initialize its step states."""

        if not self._select_scenario(scenario_id, "running"):
            return
        self._confirmation_id = None
        name = self._scenarios[self._scenario_index]["name"]
        self._emit_event("Scenario started", f"Started {name}.")

    def _select_scenario(self, scenario_id: str, state: str) -> bool:
        """Reset progress for a known scenario before publishing its new state."""

        index = next(
            (
                candidate_index
                for candidate_index, scenario in enumerate(self._scenarios)
                if scenario["scenario_id"] == scenario_id
            ),
            None,
        )
        if index is None:
            self._report_error(f"Unknown dashboard scenario {scenario_id!r}.")
            return False
        self._scenario_index = index
        self._scenario_state = state
        self._active_step_id = None
        self._step_states = ["pending"] * len(self._scenarios[index]["steps"])
        return True

    def arm_requested(self) -> None:
        """Tell the dashboard that PX4 is waiting for the operator's SH pull."""

        if self._scenario_state != "awaiting_confirmation":
            self._report_error("Cannot report arming without a pending scenario.")
            return
        self._scenario_state = "arming"
        self._confirmation_id = None
        self._emit_event("Arm request sent", "Pull SH now to authorize arming.")

    def confirmation_received(self) -> None:
        """Record dashboard approval on the ROS progress topic for the rosbag."""

        if self._scenario_state != "awaiting_confirmation":
            self._report_error("Cannot report approval without a pending scenario.")
            return
        self._emit_event("Scenario confirmed", "Operator approved this scenario.")

    def start_step(self, step_id: str) -> None:
        """Mark one known step as active and publish progress."""

        index = self._step_index(step_id)
        if index is None or self._scenario_state != "running":
            self._report_error(
                f"Cannot start unknown or inactive dashboard step {step_id!r}."
            )
            return
        self._active_step_id = step_id
        self._step_states[index] = "running"
        self._emit_event("Step started", self._step_label(index))

    def finish_step(
        self, step_id: str, *, succeeded: bool, message: str | None = None
    ) -> None:
        """Mark a step complete or failed and publish its outcome."""

        index = self._step_index(step_id)
        if index is None or self._scenario_state != "running":
            self._report_error(
                f"Cannot finish unknown or inactive dashboard step {step_id!r}."
            )
            return
        state = "completed" if succeeded else "failed"
        self._step_states[index] = state
        if self._active_step_id == step_id:
            self._active_step_id = None
        self._emit_event(
            "Step completed" if succeeded else "Step failed",
            message or self._step_label(index),
        )

    def finish_scenario(self, *, succeeded: bool, message: str | None = None) -> None:
        """Publish the final outcome of the active scenario."""

        if (
            self._scenario_state not in {"running", "awaiting_confirmation", "arming"}
            or not self._scenarios
            or (self._scenario_state != "running" and succeeded)
        ):
            self._report_error("Cannot finish a dashboard scenario that is not active.")
            return
        self._scenario_state = "completed" if succeeded else "failed"
        self._active_step_id = None
        scenario = self._scenarios[self._scenario_index]
        self._emit_event(
            "Scenario completed" if succeeded else "Scenario failed",
            message or scenario["name"],
        )

    def _step_index(self, step_id: str) -> int | None:
        if not self._scenarios or self._scenario_state != "running":
            return None
        for index, step in enumerate(self._scenarios[self._scenario_index]["steps"]):
            if step["step_id"] == step_id:
                return index
        return None

    def _step_label(self, index: int) -> str:
        return self._scenarios[self._scenario_index]["steps"][index]["label"]

    def _emit_event(self, name: str, message: str) -> None:
        scenario = self._scenarios[self._scenario_index]
        self._publish(
            {
                "schema_version": 1,
                "kind": "scenario_progress",
                "timestamp": utc_timestamp(),
                "run_id": self._run_id,
                "scenario_id": scenario["scenario_id"],
                "scenario_index": self._scenario_index + 1,
                "scenario_total": len(self._scenarios),
                "name": scenario["name"],
                "objective": scenario["objective"],
                "success_criteria": scenario["success_criteria"],
                "failure_criteria": scenario["failure_criteria"],
                "state": self._scenario_state,
                "confirmation_id": self._confirmation_id,
                "active_step_id": self._active_step_id,
                "steps": [
                    {**step, "state": state}
                    for step, state in zip(scenario["steps"], self._step_states)
                ],
                "event": {
                    "timestamp": utc_timestamp(),
                    "name": name,
                    "message": message,
                },
            }
        )

    def _publish(self, message: dict[str, Any]) -> None:
        try:
            self._publish_callback(message)
        except Exception as exc:  # noqa: BLE001 - Dashboard reporting cannot interrupt flight.
            self._report_error(f"Unable to publish dashboard progress: {exc}")

    def _report_error(self, message: str) -> None:
        if self._on_error is not None:
            try:
                self._on_error(message)
            except Exception:  # noqa: BLE001 - Ignore failures in best-effort diagnostics.
                return


def _timestamp_age_seconds(later: str, earlier: str) -> float:
    try:
        later_value = datetime.fromisoformat(later)
        earlier_value = datetime.fromisoformat(earlier)
        return max(0.0, (later_value - earlier_value).total_seconds())
    except (TypeError, ValueError):
        return 0.0


class DashboardRequestHandler(BaseHTTPRequestHandler):
    """Expose telemetry and a local-only scenario approval endpoint."""

    server_version = "AtlasDashboard/1.0"

    @property
    def state(self) -> DashboardState:
        return self.server.dashboard_state  # type: ignore[attr-defined]

    def do_GET(self) -> None:
        path = urlsplit(self.path).path
        if path not in {SNAPSHOT_PATH, STREAM_PATH}:
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        if path == SNAPSHOT_PATH:
            self._send_json(HTTPStatus.OK, self.state.snapshot())
        else:
            self._send_stream()

    def do_POST(self) -> None:
        path = urlsplit(self.path).path
        if path not in {CONFIRM_PATH, CANCEL_PATH}:
            self.send_error(HTTPStatus.NOT_FOUND)
            return
        address = ipaddress.ip_address(self.client_address[0])
        if not address.is_loopback:
            self._send_json(
                HTTPStatus.FORBIDDEN,
                {"error": "Confirmation requires a local dashboard."},
            )
            return
        if self.headers.get_content_type() != "application/json":
            self._send_json(
                HTTPStatus.UNSUPPORTED_MEDIA_TYPE,
                {"error": "Confirmation requires application/json."},
            )
            return
        try:
            content_length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            content_length = 0
        if not 0 < content_length <= 2048:
            self._send_json(
                HTTPStatus.BAD_REQUEST,
                {"error": "Provide a small confirmation request."},
            )
            return
        try:
            payload = json.loads(self.rfile.read(content_length).decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            self._send_json(HTTPStatus.BAD_REQUEST, {"error": "Invalid JSON body."})
            return
        accepted, error = (
            self.state.approve_confirmation(payload)
            if path == CONFIRM_PATH
            else self.state.cancel_confirmation(payload)
        )
        self._send_json(
            HTTPStatus.OK if accepted else HTTPStatus.CONFLICT,
            ({"confirmed": True} if path == CONFIRM_PATH else {"cancelled": True})
            if accepted
            else {"error": error},
        )

    def _send_json(self, status: HTTPStatus, value: object) -> None:
        body = json.dumps(value, separators=(",", ":")).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _send_stream(self) -> None:
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache, no-store")
        self.send_header("Connection", "close")
        self.end_headers()
        self.close_connection = True

        revision = -1
        next_send_at = 0.0
        while True:
            try:
                # Vicon updates far faster than the browser can draw the full
                # trajectory. Send the latest snapshot at most four times a
                # second so readiness and the arm prompt stay responsive.
                time.sleep(max(0.0, next_send_at - time.monotonic()))
                next_revision, snapshot = self.state.wait_for_update(revision, 15.0)
                if snapshot is None:
                    self.wfile.write(b": keep-alive\n\n")
                else:
                    data = json.dumps(snapshot, separators=(",", ":"))
                    payload = (
                        f"id: {next_revision}\nevent: snapshot\ndata: {data}\n\n"
                    ).encode()
                    self.wfile.write(payload)
                    revision = next_revision
                    next_send_at = time.monotonic() + STREAM_MIN_INTERVAL_SECONDS
                self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                return


class DashboardHTTPServer(ThreadingHTTPServer):
    """Threaded HTTP server that serves the current in-memory ROS snapshot."""

    daemon_threads = True
    allow_reuse_address = True

    def __init__(
        self,
        address: tuple[str, int],
        state: DashboardState,
    ) -> None:
        self.address_family = (
            socket.AF_INET6 if ":" in address[0].strip("[]") else socket.AF_INET
        )
        super().__init__(address, DashboardRequestHandler)
        self.dashboard_state = state
