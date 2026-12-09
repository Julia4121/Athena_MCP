from __future__ import annotations

import json
from pathlib import Path

import pytest

from simulation import runner


INPUTS = {"test_kind": "flight", "world_sha256": "world-one", "aaa_scenario_id": "route-one"}


def _workspace(tmp_path: Path) -> tuple[Path, Path, list[str]]:
    workspace = tmp_path / "ws"
    (workspace / "src" / "pkg" / "pkg").mkdir(parents=True)
    (workspace / "src" / "pkg" / "pkg" / "node.py").write_text("A = 1\n", encoding="utf-8")
    (workspace / "src" / "vendor" / "px4_msgs").mkdir(parents=True)
    (workspace / "src" / "vendor" / "px4_msgs" / "x.msg").write_text("int32 a\n", encoding="utf-8")
    test = workspace / "agent" / "scenario.py"
    test.parent.mkdir(parents=True)
    test.write_text("assert True\n", encoding="utf-8")
    run_root = workspace / "agent" / "athena" / "simulation"
    run_root.mkdir(parents=True)
    return workspace, run_root, ["python3", str(test)]


def _record(run_root: Path, name: str, fingerprint: dict, **result) -> None:
    run = run_root / name
    run.mkdir()
    (run / runner.CODE_FINGERPRINT_FILE).write_text(json.dumps(fingerprint), encoding="utf-8")
    data = {"inputs": INPUTS, "test_exit_code": 0, "diagnostics": [],
            "flight_completion": {"recovery_attempted": False}}
    data.update(result)
    (run / "result.json").write_text(json.dumps(data), encoding="utf-8")


def test_fingerprint_covers_sources_and_test_but_not_vendor(tmp_path: Path) -> None:
    workspace, _, argv = _workspace(tmp_path)
    assert sorted(runner._code_fingerprint(workspace, argv)) == [
        "agent/scenario.py", "src/pkg/pkg/node.py",
    ]
    assert runner._code_fingerprint(workspace, ["python3", "agent/scenario.py"]) == runner._code_fingerprint(workspace, argv)


def test_no_guard_before_any_pass(tmp_path: Path) -> None:
    workspace, run_root, argv = _workspace(tmp_path)
    _record(run_root, "20260101T000000Z-a", {}, test_exit_code=1)
    assert runner._guard_rerun_after_pass(run_root, INPUTS, None, runner._code_fingerprint(workspace, argv), None) is None


def test_unchanged_rerun_after_pass_is_refused(tmp_path: Path) -> None:
    workspace, run_root, argv = _workspace(tmp_path)
    fingerprint = runner._code_fingerprint(workspace, argv)
    _record(run_root, "20260101T000000Z-a", fingerprint)
    with pytest.raises(ValueError, match="20260101T000000Z-a already passed with the same source and inputs"):
        runner._guard_rerun_after_pass(run_root, INPUTS, None, fingerprint, None)


def test_only_matching_source_and_inputs_require_a_rerun_reason(tmp_path: Path) -> None:
    workspace, run_root, argv = _workspace(tmp_path)
    previous = runner._code_fingerprint(workspace, argv)
    _record(run_root, "20260101T000000Z-a", previous)
    _record(run_root, "20260101T000100Z-b", {}, test_exit_code=1)
    _record(run_root, "20260101T000200Z-c", previous, inputs=INPUTS | {"aaa_scenario_id": "other-route"})
    (workspace / "agent" / "scenario.py").write_text("assert 1\n", encoding="utf-8")
    fingerprint = runner._code_fingerprint(workspace, argv)
    assert runner._guard_rerun_after_pass(run_root, INPUTS, None, fingerprint, None) is None
    assert runner._guard_rerun_after_pass(run_root, INPUTS | {"world_sha256": "new-world"}, None, previous, None) is None
    assert runner._guard_rerun_after_pass(run_root, INPUTS, {"sha": "new-commit"}, previous, None) is None
    allowed = runner._guard_rerun_after_pass(run_root, INPUTS, None, previous, "Another agreed trial")
    assert allowed == {
        "previous_pass": "20260101T000000Z-a",
        "reason": "Another agreed trial",
        "changed_files": [],
    }


def test_recovered_or_diagnostic_runs_do_not_count_as_passes(tmp_path: Path) -> None:
    workspace, run_root, argv = _workspace(tmp_path)
    fingerprint = runner._code_fingerprint(workspace, argv)
    _record(run_root, "20260101T000000Z-a", fingerprint, flight_completion={"recovery_attempted": True})
    _record(run_root, "20260101T000100Z-b", fingerprint, inputs={"test_kind": "diagnostic"})
    _record(run_root, "20260101T000200Z-c", fingerprint, diagnostics=["Collision"])
    assert runner._guard_rerun_after_pass(run_root, INPUTS, None, fingerprint, None) is None


def test_fingerprint_covers_a_package_at_the_workspace_root(tmp_path: Path) -> None:
    workspace = tmp_path / "ws"
    (workspace / "demo").mkdir(parents=True)
    (workspace / "package.xml").write_text("<package><name>demo</name></package>", encoding="utf-8")
    (workspace / "demo" / "node.py").write_text("A = 1\n", encoding="utf-8")
    for generated in ("build/demo/node.py", "install/x.py", "log/latest.txt", "agent/athena/x.json", ".git/HEAD"):
        path = workspace / generated
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("generated", encoding="utf-8")
    assert sorted(runner._code_fingerprint(workspace, [])) == ["demo/node.py", "package.xml"]


def test_fingerprint_rehashes_only_changed_files(monkeypatch, tmp_path: Path) -> None:
    workspace, _, argv = _workspace(tmp_path)
    first = runner._code_fingerprint(workspace, argv)
    hashed: list[str] = []
    sha256 = runner._sha256
    monkeypatch.setattr(runner, "_sha256", lambda path: hashed.append(path.name) or sha256(path))
    assert runner._code_fingerprint(workspace, argv) == first
    assert hashed == []
    (workspace / "src" / "pkg" / "pkg" / "node.py").write_text("A = 22\n", encoding="utf-8")
    changed = runner._code_fingerprint(workspace, argv)
    assert hashed == ["node.py"]
    assert changed["src/pkg/pkg/node.py"] != first["src/pkg/pkg/node.py"]
