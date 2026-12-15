"""Append-only workflow measurements, shared in format with the LangGraph runtime."""

from __future__ import annotations

import asyncio
import fcntl
import json
import logging
import re
import subprocess
import time
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from uuid import uuid4

from athena_ros2.workspace import ignore_athena_runtime

LOGGER = logging.getLogger(__name__)
PHASES = ("planning", "ros_coding", "simulation", "aaa")
ROOT = Path("agent/evaluation")


def _seconds(nanoseconds: int) -> float:
    return round(max(0, nanoseconds) / 1_000_000_000, 6)


def _covered_seconds(intervals: list[tuple[int, int]]) -> float:
    total = end = 0
    for start, finish in sorted(intervals):
        total += max(0, finish - max(start, end))
        end = max(end, finish)
    return _seconds(total)


@dataclass(frozen=True)
class EvaluationLog:
    workspace: Path
    id: str
    enabled: bool = True

    @property
    def relative_path(self) -> str:
        return (ROOT / self.id / "events.jsonl").as_posix()

    @property
    def path(self) -> Path:
        if re.fullmatch(r"[0-9a-f]{32}", self.id) is None:
            raise ValueError("Invalid evaluation ID")
        relative = self.relative_path
        workspace = self.workspace.resolve()
        path = workspace / relative
        if path.resolve() != path:
            raise ValueError("Evaluation log path must not traverse a symlink")
        return path

    @classmethod
    def start(cls, workspace: Path, workflow: str) -> EvaluationLog:
        evaluation_id = uuid4().hex
        try:
            ignore_athena_runtime(workspace)
        except (OSError, ValueError, subprocess.TimeoutExpired):
            LOGGER.warning("Could not prepare the Athena evaluation directory", exc_info=True)
            return cls(workspace, evaluation_id, enabled=False)
        log = cls(workspace, evaluation_id)
        log.mark("attempt_started", interval_id=log.id, workflow=workflow)
        return log

    @classmethod
    def existing(cls, workspace: Path, evaluation_id: str | None) -> EvaluationLog | None:
        if not isinstance(evaluation_id, str) or not evaluation_id:
            return None
        log = cls(workspace, evaluation_id)
        try:
            if log.path.is_file():
                return log
        except (ValueError, OSError, RuntimeError):
            pass
        LOGGER.warning("Evaluation log is unavailable for ID %s", evaluation_id)
        return None

    def ref(self, path: str | Path | None) -> str | None:
        if not path:
            return None
        candidate = Path(path)
        workspace = self.workspace.resolve()
        if not candidate.is_absolute():
            candidate = workspace / candidate
        try:
            return candidate.resolve().relative_to(workspace).as_posix()
        except (OSError, ValueError, RuntimeError):
            LOGGER.warning("Evaluation artifact is outside the workspace: %s", path)
            return None

    def mark(
        self, event: str, *, interval_id: str | None = None, at_ns: int | None = None, **fields: object,
    ) -> bool:
        """Append a measurement without changing the outcome of the measured operation."""
        if not self.enabled:
            return False
        try:
            when = time.time_ns() if at_ns is None else at_ns
            row = {
                "schema_version": 1,
                "evaluation_id": self.id,
                "event": event,
                "timestamp": datetime.fromtimestamp(when / 1e9, UTC).isoformat(),
                "time_ns": when,
                **fields,
            }
            if interval_id is not None:
                row["interval_id"] = interval_id
            path = self.path
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("a+", encoding="utf-8") as stream:
                fcntl.flock(stream, fcntl.LOCK_EX)
                stream.seek(0)
                rows = []
                line = ""
                for line in stream:
                    try:
                        previous = json.loads(line)
                    except ValueError:
                        continue
                    if isinstance(previous, dict):
                        rows.append(previous)
                if interval_id and any(
                    item.get("event") == event and item.get("interval_id") == interval_id for item in rows
                ):
                    return True
                if event.endswith("_finished"):
                    started = event.removesuffix("_finished") + "_started"
                    start_id = self.id if event == "attempt_finished" else interval_id
                    begin = next((
                        item["time_ns"] for item in rows
                        if item.get("event") == started and item.get("interval_id") == start_id
                    ), None)
                    row["elapsed_seconds"] = _seconds(when - begin) if begin is not None else None
                    if event == "attempt_finished":
                        row.update(self._summary(rows))
                if line and not line.endswith("\n"):
                    stream.write("\n")
                stream.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
                stream.flush()
            return True
        except (OSError, ValueError, TypeError, KeyError, OverflowError, RuntimeError):
            LOGGER.warning("Could not write evaluation event %s for %s", event, self.id, exc_info=True)
            return False

    @staticmethod
    def _summary(rows: list[dict]) -> dict:
        starts = {
            (row["event"], row["interval_id"]): row for row in rows
            if row.get("event") in {"phase_started", "wait_started"}
        }
        finishes = {
            (row["event"].removesuffix("_finished") + "_started", row["interval_id"]): row
            for row in rows if row.get("event") in {"phase_finished", "wait_finished"}
        }
        waits = []
        phases: dict[str, list[tuple[int, int]]] = {}
        for key in starts.keys() & finishes.keys():
            start = starts[key]
            interval = (start["time_ns"], finishes[key]["time_ns"])
            if key[0] == "wait_started":
                waits.append(interval)
            else:
                phases.setdefault(start["phase"], []).append(interval)
        return {
            "operator_wait_seconds": _covered_seconds(waits),
            "phase_seconds": {phase: _covered_seconds(phases[phase]) for phase in PHASES if phase in phases},
            "incomplete_interval_ids": [key[1] for key in starts if key not in finishes],
            "unmeasured_phases": [
                phase for phase in PHASES if not any(
                    row.get("phase") == phase and row.get("event") in {"phase_started", "phase_skipped"}
                    for row in rows
                )
            ],
        }

    def finished(self) -> bool:
        finished = False
        try:
            with self.path.open(encoding="utf-8") as stream:
                fcntl.flock(stream, fcntl.LOCK_SH)
                for line in stream:
                    try:
                        event = json.loads(line).get("event")
                    except (ValueError, AttributeError):
                        continue
                    if event in {"attempt_finished", "attempt_resumed"}:
                        finished = event == "attempt_finished"
        except (OSError, ValueError, RuntimeError):
            pass
        return finished

    def finish(self, outcome: str, *, interval_id: str | None = None) -> bool:
        return self.mark("attempt_finished", interval_id=interval_id or self.id, outcome=outcome)

    def artifact(
        self, phase: str, path: str | Path | None, *, artifact_workspace: Path | None = None, **fields: object,
    ) -> None:
        owner = self if artifact_workspace is None else EvaluationLog(artifact_workspace, self.id)
        if ref := owner.ref(path):
            if owner.workspace.resolve() != self.workspace.resolve():
                fields["artifact_workspace"] = str(owner.workspace.resolve())
            self.mark("artifact", phase=phase, path=ref, **fields)


@contextmanager
def measured(
    log: EvaluationLog | None, name: str, *, kind: str = "phase", interval_id: str | None = None,
    **fields: object,
) -> Iterator[dict]:
    """Measure an operation with a domain outcome when the caller can supply one."""
    result = {"outcome": "complete"}
    key = interval_id or uuid4().hex
    label = {kind: name, **fields}
    if log:
        log.mark(f"{kind}_started", interval_id=key, **label)
    try:
        yield result
    except (TimeoutError, subprocess.TimeoutExpired):
        result["outcome"] = "timeout"
        raise
    except (asyncio.CancelledError, KeyboardInterrupt, GeneratorExit):
        result["outcome"] = "cancelled"
        raise
    except BaseException:
        result["outcome"] = "failed"
        raise
    finally:
        if log:
            log.mark(f"{kind}_finished", interval_id=key, **label, **result)


def record_observed_waits(log: EvaluationLog | None, observations: list, run_key: str) -> None:
    """Import timestamps collected in memory by a physical runner."""
    if log is None:
        return
    for index, observation in enumerate(observations):
        if not isinstance(observation, dict):
            continue
        wait = observation.get("wait")
        start, finish = observation.get("started_ns"), observation.get("finished_ns")
        if not isinstance(wait, str) or type(start) is not int or type(finish) is not int:
            continue
        key = f"{run_key}:wait:{index}"
        log.mark("wait_started", interval_id=key, at_ns=start, wait=wait, phase="aaa")
        log.mark("wait_finished", interval_id=key, at_ns=finish, wait=wait, phase="aaa",
                 outcome=observation.get("outcome") or "inconclusive")
