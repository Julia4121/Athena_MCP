"""Start and follow simulation runs independently of an MCP tool call."""

import fcntl
import json
import threading
import time
import uuid
from pathlib import Path

from athena_ros2.runs import (
    ATHENA,
    JOB_WORKER_LOCK,
    READABLE,
    SIMULATION,
    folder_name,
    simulation_job_status,
    simulation_passed,
    update_index,
)
from athena_ros2.workspace import ignore_athena_runtime

PHASE_MESSAGES = {
    "queued": "Queued for the simulation worker",
    "runtime_setup": "Waiting for the workspace and preparing the simulation runtime",
    "preflight": "Checking the world, vehicle, and source revision",
    "dependency_build": "Preparing pinned ROS dependencies",
    "application_build": "Building the ROS application",
    "application_preflight": "Checking the installed launch",
    "atlas_build": "Preparing the Atlas scenario",
    "scaffold_build": "Preparing the simulation launch tools",
    "bringup": "Starting Gazebo, PX4, and ROS telemetry",
    "viewer": "Opening the Gazebo viewer",
    "vicon_relay": "Starting simulated Vicon",
    "evidence_recording": "Starting the flight recording",
    "application_launch": "Launching the ROS application",
    "atlas_startup": "Checking Atlas readiness",
    "test": "Running the test scenario",
    "test_finished": "The test scenario has ended",
    "finalization": "Stopping processes and checking the recorded evidence",
    "complete": "Simulation job complete",
}


def publish_status(folder: Path, phase: str, *, state: str = "running", **details) -> dict:
    path = folder / "status.json"
    status = json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}
    status.update(details, state=state, phase=phase, message=PHASE_MESSAGES[phase],
                  revision=uuid.uuid4().hex)
    status.setdefault("phase_history", []).append({"phase": phase, "message": status["message"], "at": time.time()})
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(status, indent=2) + "\n", encoding="utf-8")
    temporary.replace(path)
    return status


def job_folder(workspace: Path, job_id: str) -> Path:
    match = READABLE.fullmatch(job_id)
    if not match or match[2] != "sim":
        raise ValueError(f"Unknown simulation job: {job_id}")
    return workspace / ATHENA / SIMULATION / job_id


def start_job(workspace: Path, subject: str | None, evaluation_id: str, execute) -> dict:
    ignore_athena_runtime(workspace)
    job_id = folder_name("sim", subject, uuid.uuid4().hex)
    folder = job_folder(workspace, job_id)
    folder.mkdir(parents=True)
    # Hold this from submission through final status so a reader can detect a lost server.
    lease = (folder / JOB_WORKER_LOCK).open("a+")
    fcntl.flock(lease, fcntl.LOCK_EX)
    try:
        status = publish_status(folder, "queued", state="queued", job_id=job_id, subject=subject,
                                evaluation_id=evaluation_id, status_path=str(folder / "status.json"))
        update_index(workspace)

        def work():
            with lease:
                try:
                    publish_status(folder, "runtime_setup")
                    result = execute(job_id)
                    state = "succeeded" if simulation_passed(result) else "failed"
                    publish_status(folder, "complete", state=state, result_path=str(folder / "result.json"))
                except Exception as exc:  # noqa: BLE001 - The caller needs a result even if the worker raises.
                    publish_status(folder, "complete", state="failed", error=f"{type(exc).__name__}: {exc}")
                finally:
                    update_index(workspace)

        threading.Thread(target=work, name=job_id, daemon=True).start()
    except BaseException:
        lease.close()
        raise
    return status


def read_job(workspace: Path, job_id: str, wait_seconds: int, after_revision: str | None) -> dict:
    folder = job_folder(workspace, job_id)
    deadline = time.monotonic() + wait_seconds
    baseline = after_revision
    while True:
        status = simulation_job_status(folder)
        if not status:
            raise ValueError(f"Unknown simulation job: {job_id}")
        terminal = status["state"] in {"succeeded", "failed"}
        changed = baseline is not None and status["revision"] != baseline
        remaining = deadline - time.monotonic()
        if terminal or changed or remaining <= 0:
            status["wait_timed_out"] = bool(wait_seconds and not terminal and not changed)
            if terminal and (result_path := folder / "result.json").is_file():
                status["result"] = json.loads(result_path.read_text(encoding="utf-8"))
            return status
        baseline = status["revision"]
        time.sleep(min(0.25, remaining))
