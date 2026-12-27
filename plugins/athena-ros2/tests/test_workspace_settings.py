"""Verify workspace TOML settings at the checkout and simulation entry points."""

import pytest

from athena_ros2 import defaults
from athena_ros2.aaa.workflow import Settings
from athena_ros2.development_container import DevelopmentContainer
from athena_ros2.paths import PLUGIN_ROOT
from athena_ros2.workspace_settings import simulation_options


def test_checkout_paths_use_workspace_settings_and_ignore_old_overrides(monkeypatch, tmp_path):
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setenv("ATHENA_PLATFORM_ROOT", str(tmp_path / "stale-platform"))
    monkeypatch.setenv("ATHENA_ATLAS_ROOT", str(tmp_path / "stale-atlas"))
    workspace = tmp_path / "workspace"
    platform = workspace / "platform"
    atlas = tmp_path / "atlas"
    for marker in (platform / "scripts/aaa_launching/drone_in_AAA_launch", atlas / "scripts/startup_atlas_dashboard.py"):
        marker.parent.mkdir(parents=True)
        marker.touch()
    (workspace / "athena.toml").write_text('[paths]\nplatform_root = "platform"\n')
    assert Settings.for_workspace(workspace) == Settings(platform, PLUGIN_ROOT, workspace)

    (workspace / "athena.toml").write_text('[paths]\nplatform_root = "platform"\natlas_root = "~/atlas"\n')

    assert DevelopmentContainer(workspace=workspace).platform == platform
    assert Settings.for_workspace(workspace) == Settings(platform, atlas, workspace)

    (workspace / "athena.toml").write_text('[paths]\nplatform_root = false\n')
    with pytest.raises(ValueError, match=r"paths\.platform_root"):
        Settings.for_workspace(workspace)
    assert Settings.for_workspace(workspace, platform=platform, atlas=atlas) == Settings(platform, atlas, workspace)
    assert DevelopmentContainer(workspace=workspace, platform=platform).platform == platform
    (workspace / "athena.toml").unlink()
    assert DevelopmentContainer(workspace=workspace).platform == tmp_path / "drone_platform"


def test_simulation_uses_built_in_values_for_omitted_or_null_arguments(tmp_path):
    assert simulation_options(tmp_path, {"headed": None, "timeout_seconds": None}) == {
        "drone_model": defaults.SIMULATION_DRONE_MODEL,
        "headed": defaults.SIMULATION_HEADED,
        "background": defaults.SIMULATION_BACKGROUND,
        "timeout_seconds": defaults.SIMULATION_TEST_TIMEOUT_SECONDS,
    }


@pytest.mark.parametrize(("contents", "message"), [
    ('paths = "platform"', "paths in .*athena.toml must be a TOML table"),
    ('[paths]\nunknown = "platform"', r"Unknown setting in \[paths\].*unknown"),
    ('[simulation]\nheaded = "false"', r"simulation\.headed .* must be true or false"),
    ('[simulation]\ntimeout_seconds = true', r"simulation\.timeout_seconds .* must be an integer"),
    ('[simulation]\ntimeout_seconds = 1801', r"simulation\.timeout_seconds .* must be an integer"),
    ('[simulation]\ndrone_model = "unknown"', r"simulation\.drone_model .* must be"),
])
def test_invalid_workspace_settings(tmp_path, contents, message):
    (tmp_path / "athena.toml").write_text(contents)
    with pytest.raises(ValueError, match=message):
        simulation_options(tmp_path, {})
