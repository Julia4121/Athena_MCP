"""Verify workspace TOML settings at the checkout and simulation entry points."""

import pytest

from athena_ros2.aaa.workflow import Settings
from athena_ros2.development_container import DevelopmentContainer
from athena_ros2.paths import PLUGIN_ROOT
from athena_ros2.workspace_settings import simulation_options


def test_checkout_paths_use_the_workspace_and_environment(monkeypatch, tmp_path):
    monkeypatch.delenv("ATHENA_WORKSPACE", raising=False)
    monkeypatch.delenv("ATHENA_PLATFORM_ROOT", raising=False)
    monkeypatch.delenv("ATHENA_ATLAS_ROOT", raising=False)
    monkeypatch.setenv("HOME", str(tmp_path))
    workspace = tmp_path / "workspace"
    platform = workspace / "platform"
    atlas = tmp_path / "atlas"
    for marker in (platform / "scripts/aaa_launching/drone_in_AAA_launch", atlas / "scripts/startup_atlas_dashboard.py"):
        marker.parent.mkdir(parents=True)
        marker.touch()
    (workspace / "athena.toml").write_text('[paths]\nplatform_root = "platform"\n')
    assert Settings.from_env(str(workspace)) == Settings(platform, PLUGIN_ROOT, workspace)

    (workspace / "athena.toml").write_text('[paths]\nplatform_root = "platform"\natlas_root = "~/atlas"\n')

    assert DevelopmentContainer(workspace=workspace).platform == platform
    assert Settings.from_env(str(workspace)) == Settings(platform, atlas, workspace)

    monkeypatch.setenv("ATHENA_PLATFORM_ROOT", str(platform / "scripts"))
    assert DevelopmentContainer(workspace=workspace).platform == platform / "scripts"
    assert DevelopmentContainer(workspace=workspace, platform=platform).platform == platform
    monkeypatch.setenv("ATHENA_PLATFORM_ROOT", str(platform))
    monkeypatch.setenv("ATHENA_ATLAS_ROOT", str(atlas))
    (workspace / "athena.toml").write_text('[paths]\nplatform_root = false\natlas_root = ""\n')
    assert Settings.from_env(str(workspace)) == Settings(platform, atlas, workspace)


@pytest.mark.parametrize(("contents", "message"), [
    ('paths = "platform"', "paths in .*athena.toml must be a TOML table"),
    ('[paths]\nunknown = "platform"', r"Unknown setting in \[paths\].*unknown"),
    ('[simulation]\nheaded = "false"', r"simulation\.headed .* must be true or false"),
    ('[simulation]\ntimeout_seconds = true', r"simulation\.timeout_seconds .* must be an integer"),
    ('[simulation]\ntimeout_seconds = 1801', r"simulation\.timeout_seconds .* must be an integer"),
    ('[simulation]\ndrone_model = "unknown"', r"simulation\.drone_model .* must be"),
])
def test_invalid_workspace_settings(monkeypatch, tmp_path, contents, message):
    for key in ("DRONE_MODEL", "HEADED", "TIMEOUT_SECONDS"):
        monkeypatch.delenv(f"ATHENA_SIMULATION_{key}", raising=False)
    (tmp_path / "athena.toml").write_text(contents)
    with pytest.raises(ValueError, match=message):
        simulation_options(tmp_path, {})
