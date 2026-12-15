"""Keep dependency reuse independent of a replay's fresh application build."""

import subprocess
from pathlib import Path

from athena_ros2.simulation import dependencies
from athena_ros2.workspace import PX4_MSGS_SOURCE, Pin


def test_underlay_reuses_only_complete_builds_with_matching_inputs(monkeypatch, tmp_path):
    workspace = tmp_path / "workspace"
    run_dir = tmp_path / "run"
    run_dir.mkdir()
    pins = {PX4_MSGS_SOURCE: Pin("https://example.test/px4_msgs", "a" * 40)}
    monkeypatch.setattr(dependencies, "pinned_dependencies", lambda *_: pins)
    installs = []

    def build(command, **_kwargs):
        install = Path(command[command.index("--install-base") + 1])
        installs.append(install)
        manifest = install / "px4_msgs/share/px4_msgs/package.xml"
        manifest.parent.mkdir(parents=True)
        manifest.touch()
        (install / "local_setup.bash").touch()
        return subprocess.CompletedProcess(command, 0)

    monkeypatch.setattr(dependencies.subprocess, "run", build)

    def underlay(image="image-a", flags=""):
        return dependencies.build_underlay(workspace, run_dir, [], {"CXXFLAGS": flags}, image,
                                           aaa=False, application="demo")

    first = underlay()
    assert first["reused"] is False
    assert underlay() == {**first, "reused": True}
    assert len(installs) == 1
    (installs[0] / "local_setup.bash").unlink()
    assert underlay() == first
    assert underlay(image="image-b")["install"] != first["install"]
    assert underlay(flags="-O2")["install"] != first["install"]
    pins[PX4_MSGS_SOURCE] = Pin(pins[PX4_MSGS_SOURCE].url, "b" * 40)
    assert underlay()["install"] != first["install"]
    assert len(installs) == 5
