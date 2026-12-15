"""Launch installation errors should be found before simulator startup."""

from __future__ import annotations

import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import pytest

from athena_ros2.simulation import runner
from athena_ros2.simulation.runner import (
    ApplicationLaunch,
    _validate_application_launch,
)


class LaunchPreflightTests(unittest.TestCase):
    def test_installed_launch_file_is_accepted(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            workspace = Path(directory)
            prefix = workspace / "install/demo"
            launch = prefix / "share/demo/launch/demo.launch.py"
            launch.parent.mkdir(parents=True)
            launch.write_text("# example\n", encoding="utf-8")
            with patch.object(
                runner.subprocess, "run",
                return_value=subprocess.CompletedProcess([], 0, stdout=str(prefix), stderr=""),
            ) as command:
                _validate_application_launch(
                    ApplicationLaunch(package="demo", file="demo.launch.py"), workspace, {}
                )
            self.assertEqual(command.call_args.args[0], ["ros2", "pkg", "prefix", "demo"])

    def test_missing_or_prefixed_launch_file_is_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            workspace = Path(directory)
            prefix = workspace / "install/demo"
            with patch.object(
                runner.subprocess, "run",
                return_value=subprocess.CompletedProcess([], 0, stdout=str(prefix), stderr=""),
            ):
                with self.assertRaisesRegex(ValueError, "not installed"):
                    _validate_application_launch(
                        ApplicationLaunch(package="demo", file="demo.launch.py"), workspace, {}
                    )
            for filename in ("launch/demo.launch.py", "..", "--debug"):
                with self.subTest(filename=filename), self.assertRaisesRegex(ValueError, "filename"):
                    _validate_application_launch(ApplicationLaunch(package="demo", file=filename), workspace, {})

    def test_package_from_another_underlay_is_rejected(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            underlay = root / "underlay"
            launch = underlay / "share/demo/launch/demo.launch.py"
            launch.parent.mkdir(parents=True)
            launch.write_text("# example\n", encoding="utf-8")
            with patch.object(
                runner.subprocess, "run",
                return_value=subprocess.CompletedProcess([], 0, stdout=str(underlay), stderr=""),
            ):
                with self.assertRaisesRegex(ValueError, "this workspace"):
                    _validate_application_launch(
                        ApplicationLaunch(package="demo", file="demo.launch.py"), root / "workspace", {}
                    )


    def test_existing_workspace_launch_cannot_satisfy_a_fresh_build(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            workspace = Path(directory)
            prefix = workspace / "install/demo"
            launch = prefix / "share/demo/launch/demo.launch.py"
            launch.parent.mkdir(parents=True)
            launch.touch()
            with patch.object(
                runner.subprocess, "run",
                return_value=subprocess.CompletedProcess([], 0, stdout=str(prefix), stderr=""),
            ), self.assertRaisesRegex(ValueError, "did not resolve to this run's fresh install"):
                _validate_application_launch(ApplicationLaunch(package="demo", file="demo.launch.py"), workspace, {},
                                             workspace_install=workspace / "run/workspace_install")


@pytest.mark.parametrize("filename", ["old.launch.py", "new.launch.py", None])
def test_revision_backed_launch_uses_the_fresh_install(monkeypatch, tmp_path, filename):
    workspace = tmp_path / "ws"
    source = workspace / "src/demo"
    source.mkdir(parents=True)
    (source / "package.xml").write_text("<package><name>demo</name></package>")
    stale = workspace / "install/demo/share/demo/launch/old.launch.py"
    stale.parent.mkdir(parents=True)
    stale.touch()
    shared_setup = workspace / "install/setup.bash"
    shared_setup.touch()
    stale_python = stale.parents[3] / "lib/python3.12/site-packages"
    monkeypatch.setenv("PYTHONPATH", str(stale_python))
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(workspace / "install/demo"))
    run_dir = workspace / "run"
    run_dir.mkdir()
    run = runner._Run(workspace, run_dir, {"artifacts": {}, "last_phase": "preflight", "phase_seconds": {}, "run_id": "test"})
    install = run_dir / "workspace_install"
    local_setup = install / "local_setup.bash"
    commands = []
    sourced = []

    def source_env(files, inherited):
        assert shared_setup not in files
        assert str(stale_python) not in inherited.get("PYTHONPATH", "")
        sourced.append(files)
        return {"APP_PREFIX": str(install / "demo") if local_setup in files else "/opt/ros/jazzy"}

    def command(argv, *, env, **_kwargs):
        commands.append(argv)
        if "--install-base" in argv:
            fresh = install / "demo/share/demo/launch/new.launch.py"
            fresh.parent.mkdir(parents=True)
            fresh.touch()
        return subprocess.CompletedProcess(argv, 0, stdout=env["APP_PREFIX"], stderr="")

    monkeypatch.setattr(runner, "_source_env", source_env)
    monkeypatch.setattr(runner.subprocess, "run", command)
    application = ApplicationLaunch(package="demo", file=filename) if filename else None
    application_source = source if application else None
    if filename == "old.launch.py":
        with pytest.raises(ValueError, match="Application launch file is not installed"):
            runner._build_application(run, application, clean=True, application_source=application_source)
    else:
        underlay = runner._build_application(run, application, clean=True, application_source=application_source)
        assert underlay["APP_PREFIX"] == "/opt/ros/jazzy"
        scaffold = tmp_path / "sim_bringup"
        environment = runner._run_environment(run, underlay, scaffold, tmp_path / "drone", tmp_path / "world")
        assert sourced[-1] == [local_setup, scaffold / "local_setup.bash"]
        assert environment["APP_PREFIX"] == str(install / "demo")
    assert run.result["artifacts"]["workspace_install"] == str(install)
    assert commands[0][-4:] == ["--build-base", str(run_dir / "workspace_build"), "--install-base", str(install)]
    if application:
        assert commands[0][-6:-4] == ["--packages-up-to", "demo"]
    else:
        assert "--packages-up-to" not in commands[0]
    assert sum("--install-base" in command for command in commands) == 1
    assert stale.is_file()


if __name__ == "__main__":
    unittest.main()
