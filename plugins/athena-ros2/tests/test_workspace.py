"""Host workspace selection and manifest staging without ROS or network access."""

import os
import subprocess
import sys
from pathlib import Path

import pytest
import yaml

from athena_ros2.workspace import (
    MANIFESTS,
    colcon_sources,
    feature_checkout,
    git,
    manifest_pins,
    needs_px4,
    prepare_directories,
    px4_msgs_cache,
    resolve_workspace,
    restore_px4_msgs,
    save_px4_msgs,
    save_replay_px4_msgs,
    stage_dependencies,
    workspace_lock,
)


def _commit(path: Path, filename: str = "code.py", content: str = "content") -> str:
    path.mkdir(parents=True, exist_ok=True)
    git(path, "init", "--quiet")
    (path / filename).write_text(content)
    git(path, "add", filename)
    git(path, "-c", "user.name=Athena Test", "-c", "user.email=athena@example.invalid", "commit", "--quiet", "-m", "Fixture")
    return git(path, "rev-parse", "HEAD")


def _manifest(platform: Path, name: str, repos: dict) -> None:
    (platform / "manifests").mkdir(parents=True, exist_ok=True)
    (platform / "manifests" / name).write_text(yaml.safe_dump({"repositories": repos}))


def _pin(path: Path, sha: str) -> dict:
    return {"type": "git", "url": str(path), "version": sha}


def test_workspace_selection_uses_the_explicit_path(tmp_path, monkeypatch) -> None:
    first = tmp_path / "first"
    second = tmp_path / "second"
    first.mkdir()
    second.mkdir()
    assert resolve_workspace(str(first)) == first
    assert resolve_workspace(str(second)) == second
    monkeypatch.setenv("ATHENA_WORKSPACE", str(first))
    assert resolve_workspace(str(second)) == second
    with pytest.raises(ValueError, match="absolute host path"):
        resolve_workspace("relative")
    with pytest.raises(ValueError, match="not a directory"):
        resolve_workspace(str(tmp_path / "missing"))


def test_stages_all_three_manifests_and_reuses_shared_entries(tmp_path) -> None:
    platform = tmp_path / "platform"
    workspace = tmp_path / "task"
    _commit(workspace)
    paths = ["src/dev_only", "src/px4_bridge", "src/vendor/onboard_only"]
    pins = {}
    for path in paths:
        upstream = tmp_path / "upstream" / Path(path).name
        pins[path] = _pin(upstream, _commit(upstream))
    _manifest(platform, MANIFESTS[0], {paths[0]: pins[paths[0]], "src/athena_01": pins[paths[0]]})
    _manifest(platform, MANIFESTS[1], {paths[1]: pins[paths[1]]})
    _manifest(platform, MANIFESTS[2], {path: pins[path] for path in paths[1:]})
    with workspace_lock(workspace):
        prepare_directories(workspace)
        stage_dependencies(platform, workspace, "aaa")
        stage_dependencies(platform, workspace, "aaa")
    assert not (workspace / "src/athena_01").exists()
    assert [git(workspace / path, "rev-parse", "HEAD") for path in paths] == [pins[path]["version"] for path in paths]
    (workspace / "src/feature").mkdir()
    (workspace / "src/feature/user.py").touch()
    (workspace / "build").mkdir()
    changed = git(workspace, "status", "--porcelain", "--untracked-files=all")
    assert changed == "?? src/feature/user.py"
    (workspace / paths[1] / "code.py").write_text("locally edited")
    with pytest.raises(ValueError, match="files were preserved"):
        stage_dependencies(platform, workspace, "aaa")
    assert (workspace / paths[1] / "code.py").read_text() == "locally edited"


def test_precreated_athena_fixtures_and_results_do_not_dirty_the_checkout(tmp_path) -> None:
    _commit(tmp_path)
    athena = tmp_path / "agent/athena"
    fixture = athena / "fixtures/hover/world.sdf"
    fixture.parent.mkdir(parents=True)
    fixture.write_text('<sdf version="1.8"><world name="environment"/></sdf>')
    with workspace_lock(tmp_path):
        assert git(tmp_path, "status", "--porcelain", "--untracked-files=all") == ""
        prepare_directories(tmp_path)
        (athena / "INDEX.md").touch()
        (athena / "tests").mkdir()
        (athena / "tests/hover.py").touch()
    assert git(tmp_path, "status", "--porcelain", "--untracked-files=all") == "?? agent/athena/tests/hover.py"


def test_conflicting_pins_fail_before_staging(tmp_path) -> None:
    for manifest, value in zip(MANIFESTS, "aab", strict=True):
        _manifest(tmp_path, manifest, {"src/px4_bridge": _pin(tmp_path, value * 40)})
    with pytest.raises(ValueError, match="Conflicting platform manifest pins"):
        manifest_pins(tmp_path)


def test_selects_packages_at_workspace_root_and_under_src(tmp_path) -> None:
    project = tmp_path
    dependency = project / "src/driver"
    dependency.mkdir(parents=True)
    legacy = project / "src/athena_01"
    legacy.mkdir()
    (project / "package.xml").write_text("<package><name>demo</name><depend>driver</depend></package>")
    (dependency / "package.xml").write_text("<package><name>driver</name><exec_depend>px4_msgs</exec_depend></package>")
    assert needs_px4(project, ["demo"])
    assert needs_px4(project, ["driver"])
    assert not needs_px4(project, ["other"])
    assert colcon_sources(project) == ["--base-paths", str(dependency), "--paths", str(project)]


def test_feature_checkout_can_be_launch_folder(tmp_path) -> None:
    _commit(tmp_path)
    origin = "git@example.org:team/feature.git"
    git(tmp_path, "remote", "add", "origin", origin)
    assert feature_checkout(tmp_path, "src/feature", origin) == tmp_path
    with pytest.raises(ValueError, match="No feature checkout"):
        feature_checkout(tmp_path, "src/feature", "git@example.org:team/other.git")


def test_stages_only_px4_for_simulation_and_reuses_an_existing_path(tmp_path) -> None:
    platform = tmp_path / "platform"
    upstream = tmp_path / "upstream"
    sha = _commit(upstream, "package.xml", "<package><name>px4_msgs</name></package>")
    _manifest(platform, "groundstation.repos", {
        "src/vendor/px4_msgs": _pin(upstream, sha), "src/unused": _pin(tmp_path / "missing", "a" * 40),
    })
    workspace = tmp_path / "task"
    (workspace / "src").mkdir(parents=True)
    subprocess.run(["git", "clone", "--quiet", str(upstream), str(workspace / "src/px4")], check=True)
    stage_dependencies(platform, workspace, "px4")
    assert not (workspace / "src/vendor/px4_msgs").exists()
    assert not (workspace / "src/unused").exists()


def test_aaa_replay_stages_the_ground_station_vicon_bridge(tmp_path) -> None:
    platform = tmp_path / "platform"
    pins = {}
    for path in ("src/vendor/px4_msgs", "src/vendor/px4_ros_com", "src/px4_ros_bridge"):
        name = Path(path).name
        upstream = tmp_path / "upstream" / name
        pins[path] = _pin(upstream, _commit(upstream, "package.xml", f"<package><name>{name}</name></package>"))
    _manifest(platform, "groundstation.repos", {path: pins[path] for path in list(pins)[:2]})
    workspace = tmp_path / "task"
    (workspace / "src").mkdir(parents=True)
    with pytest.raises(ValueError, match="must pin src/px4_ros_bridge"):
        stage_dependencies(platform, workspace, "vicon")
    _manifest(platform, "groundstation.repos", {**pins, "src/unused": _pin(tmp_path / "missing", "a" * 40)})
    # The workspace's own checkout of a pinned package is used where it is.
    subprocess.run(["git", "clone", "--quiet", pins["src/px4_ros_bridge"]["url"], str(workspace / "src/bridge")], check=True)
    stage_dependencies(platform, workspace, "vicon")
    assert [git(workspace / path, "rev-parse", "HEAD") for path in list(pins)[:2]] == [
        pins[path]["version"] for path in list(pins)[:2]
    ]
    assert not (workspace / "src/px4_ros_bridge").exists()
    assert not (workspace / "src/unused").exists()


def test_px4_msgs_build_is_cached_and_restored_with_its_timestamps(tmp_path, monkeypatch) -> None:
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path / "cache"))
    platform = tmp_path / "platform"
    upstream = tmp_path / "upstream"
    sha = _commit(upstream, "package.xml", "<package><name>px4_msgs</name></package>")
    _manifest(platform, "groundstation.repos", {"src/vendor/px4_msgs": _pin(upstream, sha)})
    cache = px4_msgs_cache(platform, "sha256:0123456789abcdef")
    assert cache.name == f"{sha[:12]}-0123456789ab"

    built = tmp_path / "built"
    (built / "src").mkdir(parents=True)
    stage_dependencies(platform, built, "px4")
    (built / "build/px4_msgs").mkdir(parents=True)
    generated = built / "build/px4_msgs/generated.cpp"
    generated.write_text("generated")
    os.utime(generated, (1_000_000, 1_000_000))
    (built / "install/px4_msgs/share/px4_msgs").mkdir(parents=True)
    (built / "install/px4_msgs/share/px4_msgs/package.xml").write_text("<package/>")
    assert save_px4_msgs(built, cache)
    assert not save_px4_msgs(built, cache)

    fresh = tmp_path / "fresh"
    (fresh / "src").mkdir(parents=True)
    assert restore_px4_msgs(fresh, cache)
    assert (fresh / "build/px4_msgs/generated.cpp").stat().st_mtime == 1_000_000
    # The restored checkout passes the pinned, clean check without a new clone.
    stage_dependencies(platform, fresh, "px4")
    assert not restore_px4_msgs(fresh, cache)

    replay = tmp_path / "replay"
    (replay / "src").mkdir(parents=True)
    assert restore_px4_msgs(replay, cache, source_only=True)
    assert git(replay / "src/vendor/px4_msgs", "rev-parse", "HEAD") == sha
    assert not (replay / "build").exists()
    assert not (replay / "install").exists()
    # A later build in the replay workspace still reuses the cached build.
    assert restore_px4_msgs(replay, cache)
    assert (replay / "build/px4_msgs/generated.cpp").stat().st_mtime == 1_000_000
    assert not restore_px4_msgs(replay, cache)


def test_px4_msgs_cache_is_not_saved_from_an_incomplete_build(tmp_path) -> None:
    workspace = tmp_path / "task"
    (workspace / "src/vendor/px4_msgs").mkdir(parents=True)
    (workspace / "build/px4_msgs").mkdir(parents=True)
    cache = tmp_path / "cache/entry"
    assert not save_px4_msgs(workspace, cache)
    assert not cache.exists()


@pytest.mark.parametrize("pinned_cache", ["shared", "replay", None])
def test_test_runner_selects_only_the_cache_for_the_platform_pin(tmp_path, monkeypatch, pinned_cache) -> None:
    platform = tmp_path / "platform"
    _manifest(platform, "groundstation.repos", {"src/vendor/px4_msgs": _pin(tmp_path, "a" * 40)})
    (tmp_path / "athena.toml").write_text('[paths]\nplatform_root = "platform"\n')
    monkeypatch.setenv("ATHENA_PLATFORM_ROOT", str(tmp_path / "stale"))
    monkeypatch.setenv("XDG_CACHE_HOME", str(tmp_path / "xdg"))
    image_id = "sha256:0123456789abcdef"
    expected = px4_msgs_cache(platform, image_id)
    obsolete = expected.with_name("000000000001-0123456789ab-replay")
    for cache in [obsolete, expected] if pinned_cache == "shared" else [obsolete]:
        setup = cache / "install/px4_msgs/share/px4_msgs/local_setup.bash"
        setup.parent.mkdir(parents=True)
        setup.touch()
    if pinned_cache == "replay":
        workspace = tmp_path / "workspace"
        install = "agent/athena/simulation/test-run/workspace_install"
        setup = workspace / install / "px4_msgs/share/px4_msgs/local_setup.bash"
        setup.parent.mkdir(parents=True)
        setup.write_text("# Replay-built setup")
        save_replay_px4_msgs(workspace, expected, f"/home/ws/{install}")
        assert not expected.exists()
        expected = expected.with_name(expected.name + "-replay")
        assert (expected / "install/px4_msgs/share/px4_msgs/local_setup.bash").read_text() == setup.read_text()

    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    docker = bin_dir / "docker"
    docker.write_text(f'#!/bin/sh\nif [ "$1" = image ]; then echo {image_id}; else printf "%s\\n" "$@"; fi\n')
    uv = bin_dir / "uv"
    uv.write_text(f'#!/bin/sh\nshift 3\nexec "{sys.executable}" "$@"\n')
    for executable in (docker, uv):
        executable.chmod(0o700)
    monkeypatch.setenv("PATH", f"{bin_dir}{os.pathsep}{os.environ['PATH']}")
    script = Path(__file__).resolve().parents[1] / "scripts/run_tests.sh"
    result = subprocess.run(["bash", str(script), "--workspace", str(tmp_path)], capture_output=True, text=True, check=False)
    if pinned_cache:
        assert result.returncode == 0, result.stderr
        assert f"{platform}:/opt/drone_platform:ro" in result.stdout.splitlines()
        assert f"{expected}:/px4cache:ro" in result.stdout.splitlines()
    else:
        assert result.returncode == 1
        assert str(expected) in result.stderr
        assert not result.stdout
