"""Readable folder names for Athena's runs and jobs, the workspace index that lists them,
and the finalize step that archives everything a finished task no longer needs.

Folder names start with the local start time so a plain listing is chronological:
``2026-12-09_1416_flight_figure-eight-aaa_09ba0326``. The IDs Athena reports stay
unchanged; the name only ends with their first eight characters.
"""

from __future__ import annotations

import contextlib
import fcntl
import json
import os
import re
import shutil
import tarfile
import time
import uuid
from dataclasses import dataclass, field
from datetime import UTC, datetime, timedelta
from pathlib import Path

from athena_ros2.aaa.retry import latest_physical_flights
from athena_ros2.evaluation_log import ROOT as EVALUATION_ROOT
from athena_ros2.evaluation_log import EvaluationLog
from athena_ros2.workspace import workspace_lock

ATHENA = Path("agent/athena")
INDEX_NAME = "INDEX.md"
SIMULATION = "simulation"
JOBS = "aaa/jobs"
JOB_WORKER_LOCK = "worker.lock"
COMMANDS = "commands"
ARCHIVE = "archive"
SHORT_ID = 8
LABEL_LENGTH = 40
# The longest simulation test is 30 minutes; a run without a result after this was abandoned.
ABANDONED_RUN = timedelta(hours=2)
# dev_exec allows commands up to an hour, and writes their log while they run.
COMMAND_LOG_AGE = timedelta(hours=1)
# A queued job's worker takes the hardware lease within seconds of start_job.
ABANDONED_QUEUE = timedelta(minutes=10)
# Names written before readable folders: 20261208T113656Z-5a3a542f and a bare job ID.
LEGACY_RUN = re.compile(r"(\d{8}T\d{6}Z)-[0-9a-f]{8}")
READABLE = re.compile(r"(\d{4}-\d{2}-\d{2}_\d{4})_([a-z]+)_([a-z0-9-]+)_([0-9a-f]{8})")


def folder_name(kind: str, label: str | None, identifier: str, started: datetime | None = None) -> str:
    """``<local date>_<HHMM>_<kind>_<label>_<first 8 ID characters>``."""

    started = started or datetime.now().astimezone()
    slug = re.sub(r"[^a-z0-9]+", "-", (label or "").lower()).strip("-")[:LABEL_LENGTH].strip("-")
    return f"{started:%Y-%m-%d_%H%M}_{kind}_{slug or 'unnamed'}_{identifier[:SHORT_ID]}"


@dataclass
class Entry:
    """One simulation run or AAA job, as its own records describe it."""

    folder: Path
    started: datetime
    kind: str  # "simulation" or the AAA job kind
    subject: str
    result: str
    finished: bool
    passed: bool
    uses: list[tuple[str, Path]] = field(default_factory=list)
    job_id: str | None = None

    @property
    def label(self) -> str:
        return "simulation" if self.kind == "simulation" else f"AAA {self.kind}"


def _read(path: Path) -> dict:
    with contextlib.suppress(OSError, ValueError):
        value = json.loads(path.read_text(encoding="utf-8"))
        if isinstance(value, dict):
            return value
    return {}


def observed_job_status(path: Path, status: dict) -> dict:
    """Recognize an interrupted worker without rewriting its last report."""

    if status.get("state") == "queued":
        # The worker writes "running" before any hardware step, so a job still queued long after it
        # started has a worker that never got going (an import error, or killed early).
        started = _read(path.with_name("request.json")).get("started_at")
        if type(started) in (int, float) and time.time() - started > ABANDONED_QUEUE.total_seconds():
            latest = _read(path) or status
            if latest.get("state") == "queued":
                return {
                    **latest, "state": "failed", "phase": "worker_not_started",
                    "error": "The AAA worker never started; no hardware step ran. See worker.log.",
                }
            return latest
        return status
    if status.get("state") != "running":
        return status
    try:
        with path.with_name(JOB_WORKER_LOCK).open("r+") as worker:
            fcntl.flock(worker, fcntl.LOCK_EX | fcntl.LOCK_NB)
            # The worker may have written a terminal status before releasing the lock.
            latest = _read(path) or status
            if latest.get("state") != "running":
                return latest
            return {
                **latest, "state": "failed", "phase": "worker_interrupted",
                "error": "The AAA worker exited before reporting a result. Hardware state is unconfirmed.",
            }
    except OSError:
        return status


def _started(folder: Path, fallback: Path, timestamp: object = None) -> datetime:
    if type(timestamp) in (int, float):
        with contextlib.suppress(ValueError, OverflowError, OSError):
            return datetime.fromtimestamp(timestamp, UTC).astimezone()
    if match := READABLE.fullmatch(folder.name):
        return datetime.strptime(match[1], "%Y-%m-%d_%H%M").astimezone()
    if match := LEGACY_RUN.fullmatch(folder.name):
        return datetime.strptime(match[1], "%Y%m%dT%H%M%SZ").replace(tzinfo=UTC).astimezone()
    try:
        return datetime.fromtimestamp(fallback.stat().st_mtime).astimezone()
    except OSError:
        return datetime.fromtimestamp(0).astimezone()


def simulation_passed(result: dict) -> bool:
    return (
        type(result.get("test_exit_code")) is int
        and result["test_exit_code"] == 0
        and not result.get("timed_out")
        and not result.get("diagnostics")
        and not result.get("failure_summary")
        and not (result.get("flight_completion") or {}).get("recovery_attempted")
    )


def simulation_job_status(folder: Path) -> dict:
    status = _read(folder / "status.json")
    if status.get("state") not in {"queued", "running"}:
        return status
    try:
        with (folder / JOB_WORKER_LOCK).open("r+") as worker:
            fcntl.flock(worker, fcntl.LOCK_EX | fcntl.LOCK_NB)
            status = _read(folder / "status.json") or status
            if status.get("state") in {"queued", "running"}:
                if result := _read(folder / "result.json"):
                    return {**status, "state": "succeeded" if simulation_passed(result) else "failed",
                            "phase": "complete", "message": "Simulation result is available",
                            "result_path": str(folder / "result.json")}
                return {**status, "state": "failed", "phase": "worker_interrupted",
                        "message": "Simulation worker interrupted",
                        "error": "The Athena simulation worker stopped before writing a result."}
    except OSError:
        pass
    return status


def _simulation(folder: Path) -> Entry:
    result = _read(folder / "result.json")
    status = simulation_job_status(folder)
    inputs = result.get("inputs") or {}
    application = inputs.get("application_launch") or {}
    subject = inputs.get("aaa_scenario_id") or application.get("package") or status.get("subject") or "test"
    if inputs.get("test_kind") not in (None, "flight"):
        subject += f" ({inputs['test_kind']})"
    passed = simulation_passed(result)
    active = status.get("state") in {"queued", "running"}
    if active:
        outcome = status.get("message") or status["state"]
    elif not result and status.get("state") == "failed":
        outcome = status.get("error") or "simulation job failed"
    elif not result:
        outcome = "no result yet"
    elif result.get("timed_out"):
        outcome = f"timed out in {result.get('timeout_phase') or result.get('last_phase')}"
    elif passed:
        outcome = "test passed"
        if (folder / "scenario_pass.json").is_file():
            outcome += ", AAA replay proof"
    elif failure := result.get("failure_summary") or result.get("diagnostics"):
        reason = failure.get("reason") if isinstance(failure, dict) else failure[0]
        outcome = f"test failed: {reason}"
    elif result.get("test_exit_code") not in (None, 0):
        outcome = f"test failed (exit {result['test_exit_code']})"
    else:
        outcome = f"stopped in {result.get('last_phase')}"
    finished = not active and (bool(result) or status.get("state") == "failed")
    return Entry(folder, _started(folder, folder, result.get("started_at")), "simulation", subject,
                 outcome, finished, finished and passed, job_id=status.get("job_id"))


def _job(folder: Path, jobs: dict[str, Path], runs: Path) -> Entry:
    status_path = folder / "status.json"
    status = observed_job_status(status_path, _read(status_path))
    request = _read(folder / "request.json")
    payload = request.get("payload") or {}
    state = status.get("state", "unknown")
    if state == "failed":
        # Keep the reason: drop the exception type and the log path, which the folder already holds.
        error = re.sub(r"^\w+(Error|Exception): ", "", str(status.get("error", "no error recorded")))
        outcome = "failed: " + re.split(r";? inspect /", error)[0]
    elif state == "running":
        outcome = f"running ({status.get('phase', 'starting')})"
    else:
        outcome = state
    uses = []
    result = status.get("result") or status.get("outcome") or _read(folder / "outcome.json")
    for key, kind in (("deploy_job_id", "deploy"), ("check_job_id", "check"), ("prepare_job_id", "prepare")):
        if (target := jobs.get(payload.get(key) or result.get(key))) is not None:
            uses.append((kind, target))
    simulation = payload.get("simulation_result_path")
    if isinstance(simulation, str):
        # Deploy records the container path; the run folder name is the same on both sides.
        target = runs / Path(simulation).parent.name
        if target.is_dir():
            uses.append(("simulation", target))
    return Entry(
        folder, _started(folder, folder / "request.json", request.get("started_at")),
        str(status.get("kind") or request.get("kind") or "job"),
        request.get("label") or payload.get("scenario_id") or payload.get("package_name") or "",
        outcome, state in {"succeeded", "failed"}, state == "succeeded", uses,
        request.get("job_id") or status.get("job_id"),
    )


def collect(workspace: Path) -> list[Entry]:
    """Every simulation run and AAA job in the workspace, newest first."""

    root = workspace / ATHENA
    runs, jobs_root = root / SIMULATION, root / JOBS
    jobs = {}
    for folder in jobs_root.glob("*/") if jobs_root.is_dir() else ():
        job_id = _read(folder / "request.json").get("job_id") or _read(folder / "status.json").get("job_id")
        if isinstance(job_id, str):
            jobs[job_id] = folder
    entries = [_simulation(folder) for folder in runs.glob("*/") if folder.is_dir()]
    entries += [_job(folder, jobs, runs) for folder in jobs.values()]
    entries.sort(key=lambda entry: (entry.started.timestamp(), entry.folder.name), reverse=True)
    subjects = {entry.folder: entry.subject for entry in entries}
    for entry in entries:
        # Older checks and flights only name the job they follow.
        entry.subject = entry.subject or next((subjects[t] for _, t in entry.uses if subjects.get(t)), "")
    return entries


def _cell(text: object, limit: int = 90) -> str:
    text = " ".join(str(text).split()).replace("|", "\\|")
    return text if len(text) <= limit else text[: limit - 1] + "…"


def _size(size: int) -> str:
    for unit in ("B", "KB", "MB"):
        if size < 1024:
            return f"{size:.0f} {unit}"
        size /= 1024
    return f"{size:.1f} GB"


def write_index(workspace: Path) -> Path:
    """Rewrite ``agent/athena/INDEX.md`` from every run's and job's own records."""

    root = workspace / ATHENA
    root.mkdir(parents=True, exist_ok=True)
    with (root / ".index.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        return _write_index(workspace, root)


def _write_index(workspace: Path, root: Path) -> Path:
    entries = collect(workspace)
    started = {entry.folder: entry.started for entry in entries}

    def link(folder: Path, text: str) -> str:
        return f"[{text}]({folder.relative_to(root).as_posix()}/)"

    lines = [
        "# Athena runs", "",
        (
            "Newest first. Athena rewrites this file from each folder's records whenever a run or job "
            "starts or ends, so edits here are lost. Times are local."
        ),
        "",
        "| Started | Kind | Subject | Result | Uses | Folder |",
        "|---|---|---|---|---|---|",
    ]
    for entry in entries:
        uses = ", ".join(
            link(target, f"{kind} {started[target]:%m-%d %H:%M}") if target in started else kind
            for kind, target in entry.uses
        )
        lines.append(" | ".join((
            f"| {entry.started:%Y-%m-%d %H:%M}", entry.label, _cell(entry.subject, 40),
            _cell(entry.result), uses, link(entry.folder, entry.folder.name) + " |",
        )))
    archives = sorted((root / ARCHIVE).glob("*.tar.gz"), reverse=True)
    if archives:
        lines += ["", "## Archives", "", "Runs and jobs that `finalize_runs` packed away, with the index they had then.", ""]
        lines += [f"- [{path.name}]({ARCHIVE}/{path.name}) ({_size(path.stat().st_size)})" for path in archives]
    index = root / INDEX_NAME
    temporary = index.with_name(f".{INDEX_NAME}.{os.getpid()}.tmp")
    temporary.write_text("\n".join(lines) + "\n", encoding="utf-8")
    temporary.replace(index)
    return index


def update_index(workspace: Path) -> None:
    """Rewrite the index without ever failing the run or job that asked for it."""

    with contextlib.suppress(OSError, ValueError):
        write_index(workspace)


def _keep(entries: list[Entry], current_prepare: str | None = None, *, pending_retries: set[Path] | None = None) -> dict[Path, str]:
    """Each subject's newest passing AAA flight with everything it used, its newest passing
    simulation, and the current AAA preparation with the deploy and check a flight of it needs."""

    by_folder = {entry.folder: entry for entry in entries}
    keep: dict[Path, str] = {}

    def add(entry: Entry, reason: str) -> None:
        pending = [entry]
        while pending:
            current = pending.pop()
            if current.folder not in keep:
                keep[current.folder] = reason
                pending += [by_folder[target] for _, target in current.uses if target in by_folder]

    proven, simulated = set(), set()
    for entry in entries:  # newest first
        if pending_retries and entry.folder in pending_retries:
            add(entry, "latest unresolved physical AAA failure and what it used")
        if entry.passed and entry.kind == "flight" and entry.subject not in proven:
            proven.add(entry.subject)
            add(entry, f"newest passing AAA flight of {entry.subject} ({entry.started:%Y-%m-%d %H:%M}) and what it used")
        if entry.passed and entry.kind == "simulation" and entry.subject not in simulated:
            simulated.add(entry.subject)
            keep.setdefault(entry.folder, f"newest passing simulation of {entry.subject}")
    prepare = next((entry for entry in entries if entry.kind == "prepare" and entry.job_id == current_prepare), None)
    if prepare is not None and prepare.passed:
        reason = f"current AAA preparation of {prepare.subject} ({prepare.started:%Y-%m-%d %H:%M}), ready to fly"
        add(prepare, reason)
        deploys = {target for kind, target in prepare.uses if kind == "deploy"}
        check = next((
            entry for entry in entries  # newest first
            if entry.kind == "check" and entry.passed and any(target in deploys for _, target in entry.uses)
        ), None)
        if check is not None:
            add(check, reason)
    return keep


def _current_prepare(workspace: Path, preparation: Path | None) -> str | None:
    """The prepare job ID run_aaa_test accepts, if that preparation belongs to this workspace."""

    record = _read(preparation) if preparation is not None else {}
    with contextlib.suppress(KeyError, OSError, TypeError):
        if Path(record["workspace"]).resolve() == workspace.resolve():
            return record.get("job_id")
    return None


def _active(entries: list[Entry], now: datetime) -> list[str]:
    """Why archiving now could remove a run or job that is still being written."""

    problems = []
    for entry in entries:
        if entry.kind == "simulation" and not entry.finished and (entry.job_id or now - entry.started < ABANDONED_RUN):
            problems.append(f"Simulation run {entry.folder.name} has no result yet; finalize after it ends.")
        if entry.kind != "simulation" and entry.result == "queued" and now - entry.started < ABANDONED_QUEUE:
            problems.append(f"AAA job {entry.folder.name} is queued; finalize after it ends.")
    return problems


def finalize(
    workspace: Path, *, hardware_lease: Path | None = None, preparation: Path | None = None,
) -> dict[str, object]:
    """Pack every run and job the finished task no longer needs into one archive.

    Keeps, for each scenario or package, the newest passing AAA flight with the
    prepare, check, deploy, and simulation run it used, and the newest passing
    simulation run. Also keeps the current AAA preparation, which the
    ``preparation`` record names, with its deploy and newest successful check.
    Keeps each unresolved physical failure and its dependencies for retry validation.
    Everything else, and command logs older than an hour, goes into
    a uniquely named archive under ``agent/athena/archive/`` with the original index.
    The folders are removed once the archive is complete.
    """

    with contextlib.ExitStack() as locks:
        # AAA flight workers take the hardware lease before the workspace lock.
        if hardware_lease is not None:
            hardware_lease.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            lease = locks.enter_context(hardware_lease.open("a"))
            try:
                fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise RuntimeError("An AAA job is running. Finalize after it ends.") from exc
        locks.enter_context(workspace_lock(workspace, blocking=False))
        return _finalize(workspace, preparation)


def _finalize(workspace: Path, preparation: Path | None) -> dict[str, object]:
    root = workspace / ATHENA
    now = datetime.now().astimezone()
    entries = collect(workspace)
    if problems := _active(entries, now):
        raise RuntimeError(" ".join(problems))
    pending = {flight.folder for flight in latest_physical_flights(root / JOBS).values() if not flight.passed}
    keep = _keep(entries, _current_prepare(workspace, preparation), pending_retries=pending)
    archived = [entry.folder for entry in entries if entry.folder not in keep]
    logs = [
        path for path in sorted((root / COMMANDS).glob("*.log"))
        if path.is_file() and time.time() - path.stat().st_mtime > COMMAND_LOG_AGE.total_seconds()
    ]
    archived_bytes = sum(
        path.stat().st_size for folder in archived for path in folder.rglob("*") if path.is_file()
    ) + sum(path.stat().st_size for path in logs)
    plan: dict[str, object] = {
        "kept": [{"folder": str(folder.relative_to(root)), "reason": reason} for folder, reason in keep.items()],
        "archived": [str(folder.relative_to(root)) for folder in archived],
        "archived_command_logs": len(logs),
        "archived_bytes": archived_bytes,
        "archive": None,
    }
    if not (archived or logs):
        return plan

    archive_root = root / ARCHIVE
    archive_root.mkdir(exist_ok=True)
    archive = archive_root / f"{now:%Y-%m-%d_%H%M%S}_{uuid.uuid4().hex[:12]}.tar.gz"
    partial = archive.with_name(f".{archive.name}.partial")
    write_index(workspace)
    try:
        with tarfile.open(partial, "w:gz", compresslevel=6) as tar:
            tar.add(root / INDEX_NAME, arcname=INDEX_NAME)
            for path in [*archived, *logs]:
                tar.add(path, arcname=path.relative_to(root).as_posix())
        partial.replace(archive)
    except BaseException:
        partial.unlink(missing_ok=True)
        raise
    _link_archived_evidence(workspace, root, archive, archived)
    for folder in archived:
        shutil.rmtree(folder)
    for path in logs:
        path.unlink()
    write_index(workspace)
    plan["archive"] = str(archive)
    plan["archive_bytes"] = archive.stat().st_size
    return plan


def _link_archived_evidence(workspace: Path, root: Path, archive: Path, folders: list[Path]) -> None:
    """Keep evaluation links usable when an Athena run moves into an archive."""
    moved = {folder.relative_to(workspace) for folder in folders}
    if not moved:
        return
    for path in (workspace / EVALUATION_ROOT).glob("*/events.jsonl"):
        with contextlib.suppress(OSError, ValueError, AttributeError, KeyError):
            evaluation = EvaluationLog.existing(workspace, path.parent.name)
            if not evaluation:
                continue
            references = {}
            with path.open(encoding="utf-8") as stream:
                fcntl.flock(stream, fcntl.LOCK_SH)
                for line in stream:
                    try:
                        event = json.loads(line)
                    except ValueError:
                        continue  # A torn line must not drop the links for the rest of the log.
                    if not isinstance(event, dict) or event.get("event") != "artifact":
                        continue
                    linked = Path(event["path"])
                    if moved.intersection(linked.parents):
                        references[linked.as_posix()] = linked.relative_to(root.relative_to(workspace)).as_posix()
            if references:
                evaluation.mark(
                    "artifacts_archived", interval_id=archive.name, archive=evaluation.ref(archive),
                    members=references,
                )
