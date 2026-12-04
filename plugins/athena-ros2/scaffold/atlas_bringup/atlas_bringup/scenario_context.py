"""Scenario-side ROS context with explicit steps and bounded command helpers."""

from __future__ import annotations

import json
import os
import threading
import time
from collections.abc import Callable, Mapping
from pathlib import Path
from typing import Any
from urllib.request import Request, urlopen
from uuid import uuid4

import rclpy
from px4_msgs.msg import VehicleCommand
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from .config import DASHBOARD_UI_URL
from .px4_topics import px4_topic_for_message


class ScenarioContext:
    """Give generated scripts controlled access to ROS and step accounting."""

    def __init__(
        self, scenario: Mapping[str, Any], artifact_dir: Path, run_id: str
    ) -> None:
        self.scenario = dict(scenario)
        self.run_id = run_id
        self.artifact_dir = artifact_dir
        self.artifact_dir.mkdir(parents=True, exist_ok=True)
        self.events_path = artifact_dir / "steps.jsonl"
        self.result_path = artifact_dir / "child_result.json"
        self._owns_ros = not rclpy.ok()
        if self._owns_ros:
            rclpy.init()
        self.node = Node("atlas_scenario_child")
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self.node)
        self._spin = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin.start()
        self._command_publisher = self.node.create_publisher(
            VehicleCommand,
            px4_topic_for_message("/fmu/in/vehicle_command", VehicleCommand),
            10,
        )
        self._steps = {str(step["step_id"]): dict(step) for step in scenario["steps"]}
        self._order = list(self._steps)
        self._completed: set[str] = set()
        self._started_at = time.monotonic()
        self._scenario_deadline = self._started_at + int(
            scenario["scenario_deadline_seconds"]
        )

    def event(self, kind: str, step_id: str | None = None, message: str = "") -> None:
        payload = {
            "kind": kind,
            "step_id": step_id,
            "message": message,
            "timestamp_monotonic": time.monotonic(),
        }
        with self.events_path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(payload, allow_nan=False) + "\n")
            stream.flush()
            os.fsync(stream.fileno())

    def run_step(self, step_id: str, callback: Callable[[], Any]) -> Any:
        """Run one planned step; the parent runner also enforces its deadline."""

        if step_id not in self._steps:
            raise ValueError(f"Unplanned scenario step: {step_id}")
        if step_id in self._completed:
            raise ValueError(f"Scenario step already completed: {step_id}")
        if step_id != self._order[len(self._completed)]:
            raise ValueError(
                f"Scenario steps must follow the plan; expected {self._order[len(self._completed)]}"
            )
        budget = int(self._steps[step_id]["time_budget_seconds"])
        deadline = min(self._scenario_deadline, time.monotonic() + budget)
        self.event("step_started", step_id)
        try:
            result = callback()
            if time.monotonic() > deadline:
                raise TimeoutError(f"Step {step_id} exceeded its {budget}s budget")
        except Exception as exc:
            self.event("step_failed", step_id, f"{type(exc).__name__}: {exc}")
            raise
        self._completed.add(step_id)
        self.event("step_completed", step_id)
        return result

    def observe_step(self, step_id: str, callback: Callable[[], Any]) -> Any:
        return self.run_step(step_id, callback)

    def wait_for_condition(
        self,
        condition: Callable[[], bool],
        *,
        timeout_seconds: float,
        description: str,
    ) -> None:
        deadline = min(self._scenario_deadline, time.monotonic() + timeout_seconds)
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(0.05)
        raise TimeoutError(f"Timed out waiting for {description}")

    def ask_operator(
        self, message: str, choices: tuple[str, ...] = ("READY", "CANCEL")
    ) -> str:
        """Pause a planned manual step for a fresh dashboard operator response."""

        nonce = uuid4().hex
        endpoint = DASHBOARD_UI_URL.rstrip("/") + "/api/atlas/operator-prompt"
        payload = {
            "action": "request",
            "run_id": self.run_id,
            "id": nonce,
            "message": message,
            "choices": list(choices),
        }
        request = Request(
            endpoint,
            data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urlopen(request, timeout=5):
            pass
        self.event("operator_prompt", message=message)
        while time.monotonic() < self._scenario_deadline:
            with urlopen(endpoint, timeout=5) as response:
                current = json.load(response)
            if current.get("run_id") == self.run_id and current.get("id") == nonce:
                answer = current.get("answer")
                if answer in choices:
                    self.event("operator_response", message=str(answer))
                    if answer == "CANCEL":
                        raise RuntimeError("Operator cancelled the scenario step")
                    return str(answer)
            time.sleep(0.2)
        raise TimeoutError("Operator did not respond before the scenario deadline")

    def flight_command(
        self,
        command: int,
        *,
        param1: float = 0.0,
        param2: float = 0.0,
        param3: float = 0.0,
        param4: float = 0.0,
        param5: float = 0.0,
        param6: float = 0.0,
        param7: float = 0.0,
    ) -> None:
        """Publish a bounded PX4 command; arming is owned by the parent runner."""

        allowed = {
            VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF,
            VehicleCommand.VEHICLE_CMD_NAV_LAND,
            VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH,
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
        }
        if command not in allowed:
            raise ValueError(f"Scenario scripts cannot send PX4 command {command}")
        message = VehicleCommand()
        message.timestamp = self.node.get_clock().now().nanoseconds // 1000
        message.command = int(command)
        for index, value in enumerate(
            (param1, param2, param3, param4, param5, param6, param7), start=1
        ):
            setattr(message, f"param{index}", float(value))
        message.target_system = 1
        message.target_component = 1
        message.source_system = 1
        message.source_component = 1
        message.from_external = True
        self._command_publisher.publish(message)
        self.event("vehicle_command", message=str(command))

    def request_land(self) -> None:
        self.flight_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def verify_complete(self) -> None:
        missing = set(self._steps) - self._completed
        if missing:
            raise RuntimeError(
                f"Scenario finished without completing steps: {sorted(missing)}"
            )

    def close(self) -> None:
        self._executor.shutdown(timeout_sec=2)
        self._spin.join(timeout=2)
        self.node.destroy_node()
        if self._owns_ros and rclpy.ok():
            rclpy.shutdown()


def write_child_result(path: Path, *, passed: bool, error: str = "") -> None:
    temporary = path.with_suffix(".tmp")
    temporary.write_text(
        json.dumps({"passed": passed, "error": error}) + "\n", encoding="utf-8"
    )
    os.replace(temporary, path)
