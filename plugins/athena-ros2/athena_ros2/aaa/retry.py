"""Physical flight history and evidence required for an AAA retry deployment."""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path

import yaml

from athena_ros2.workspace import CONTAINER_WORKSPACE


@dataclass(frozen=True)
class PhysicalFlight:
    job_id: str
    folder: Path
    source_sha: str
    passed: bool
    bag: str | None


def _record(path: Path) -> dict:
    try:
        data = json.loads(path.read_bytes())
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def latest_physical_flights(jobs: Path) -> dict[tuple[str, str, str], PhysicalFlight]:
    """Find the last completed armed attempt for each repository, package, and scenario."""

    records = [(path.parent, _record(path)) for path in jobs.glob("*/status.json")]
    deployments = {status.get("job_id"): status.get("result", {}) for _, status in records
                   if status.get("kind") == "deploy" and status.get("state") == "succeeded"}
    latest: dict[tuple[str, str, str], tuple[float, PhysicalFlight]] = {}
    for folder, status in records:
        if status.get("kind") != "flight" or status.get("state") not in {"failed", "succeeded"}:
            continue
        outcome = status.get("result") or status.get("outcome") or _record(folder / "outcome.json")
        runner = outcome.get("runner_result", {})
        if runner.get("flight_started") is not True or runner.get("status") == "cancelled":
            continue
        deployment = deployments.get(outcome.get("deploy_job_id"), {})
        key = (outcome.get("repository_path") or deployment.get("repository_path"),
               outcome.get("package_name") or deployment.get("package_name"), outcome.get("scenario_id"))
        source_sha = outcome.get("deployed_source_sha") or deployment.get("source_sha")
        job_id = status.get("job_id")
        if not all(isinstance(value, str) and value for value in (*key, source_sha, job_id)):
            continue
        started = _record(folder / "request.json").get("started_at") or (folder / "status.json").stat().st_mtime
        # Older runners only put the bag in their result on successful flights.
        artifact = outcome.get("artifact_dir") or runner.get("artifact_dir") or folder / "flight"
        bag = runner.get("bag") or str(Path(artifact) / "rosbag")
        flight = PhysicalFlight(job_id, folder, source_sha, status["state"] == "succeeded", bag)
        if key not in latest or (started, job_id) > (latest[key][0], latest[key][1].job_id):
            latest[key] = started, flight
    return {key: flight for key, (_, flight) in latest.items()}


def _workspace_path(workspace: Path, raw: str) -> Path:
    path = Path(raw)
    if path.is_relative_to(CONTAINER_WORKSPACE):
        path = path.relative_to(CONTAINER_WORKSPACE)
    path = (workspace / path).resolve()
    if not path.is_relative_to(workspace.resolve()):
        raise ValueError("Physical replay paths must stay inside this workspace.")
    return path


def _bag(workspace: Path, flight: PhysicalFlight) -> tuple[Path | None, set[str]]:
    """Resolve the runner's bag and check that its recorded data files still exist."""

    if not flight.bag:
        return None, set()
    try:
        bag = _workspace_path(workspace, flight.bag)
        if not bag.is_relative_to(flight.folder.resolve()):
            return None, set()
        metadata = yaml.safe_load((bag / "metadata.yaml").read_text(encoding="utf-8"))["rosbag2_bagfile_information"]
        files = [(bag / name).resolve() for name in metadata["relative_file_paths"]]
        if not files or not all(path.is_relative_to(bag) and path.is_file() and path.stat().st_size for path in files):
            return None, set()
        topics = {entry["topic_metadata"]["name"] for entry in metadata["topics_with_message_count"]
                  if entry["message_count"] > 0}
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
        return None, set()
    return bag, topics


def _require_text_fields(report: dict, *fields: str) -> None:
    for field in fields:
        if not isinstance(report.get(field), str) or not report[field].strip():
            raise ValueError(f"Physical replay evidence requires a nonempty {field}.")


def validate_retry_evidence(workspace: Path, jobs: Path, scenario_id: str, request: dict) -> dict | None:
    key = (request.get("repository_path"), request.get("package_name"), scenario_id)
    flight = latest_physical_flights(jobs).get(key)
    report_path = request.get("retry_evidence_path")
    if flight is None or flight.passed:
        if report_path:
            raise ValueError("There is no unresolved physical flight failure for this deployment.")
        return None
    if not report_path:
        raise ValueError(
            f"Retry of failed physical flight {flight.job_id} requires retry_evidence_path. "
            "Supply the physical bag replay result or document why replay cannot test the failed criterion."
        )
    try:
        path = _workspace_path(workspace, report_path)
        data = path.read_bytes()
        report = json.loads(data)
    except (OSError, ValueError) as exc:
        raise ValueError(f"Cannot read physical replay evidence: {exc}") from exc
    expected = {"flight_job_id": flight.job_id, "baseline_sha": flight.source_sha,
                "candidate_sha": request["source_sha"], "candidate_platform_sha": request["platform_sha"]}
    if not isinstance(report, dict) or any(report.get(field) != value for field, value in expected.items()):
        raise ValueError(f"Physical replay evidence must match failed flight {flight.job_id} and the exact candidate pins.")
    _require_text_fields(report, "criterion")
    verdict = report.get("verdict")
    if verdict not in ("passed", "not_applicable"):
        raise ValueError(f"Physical retry remains blocked by replay verdict {verdict!r}.")
    bag, topics = _bag(workspace, flight)
    if verdict == "passed":
        _require_text_fields(report, "bag", "replay_command", "baseline_result", "candidate_result")
        if report.get("baseline_verdict") != "failed":
            raise ValueError("A passing physical replay requires the failed criterion to reproduce on the baseline.")
        if bag is None or _workspace_path(workspace, report["bag"]) != bag:
            raise ValueError("Physical replay evidence must use the recorded bag of the failed flight.")
        window = report.get("window_s")
        if not (isinstance(window, list) and len(window) == 2
                and all(type(value) in (int, float) and math.isfinite(value) for value in window)
                and 0 <= window[0] < window[1]):
            raise ValueError("Physical replay evidence requires an increasing window_s relative to the bag start.")
    else:
        _require_text_fields(report, "reason", "explanation", "follow_up_check")
        reason = report["reason"]
        if reason == "missing_inputs":
            missing = report.get("missing_topics")
            if (bag is None or not isinstance(missing, list) or not missing
                    or any(not isinstance(topic, str) or not topic.startswith("/") or topic in topics for topic in missing)):
                raise ValueError("List the required missing_topics without recorded samples in the failed flight bag.")
        elif reason == "no_usable_bag":
            if bag is not None:
                raise ValueError("The failed flight has a usable bag. Use replay or identify why it cannot test the criterion.")
        elif reason not in ("closed_loop", "physical_setup"):
            raise ValueError(f"Unknown reason for physical replay being inapplicable: {reason!r}.")
    return {"flight_job_id": flight.job_id, "verdict": verdict, "path": str(path),
            "sha256": hashlib.sha256(data).hexdigest()}
