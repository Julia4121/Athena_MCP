"""Repository placement checks for new feature packages."""

from __future__ import annotations

import os
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from athena_ros2.repositories import main, prepare_feature, repository_layout


def _repo(path: Path, *packages: str) -> None:
    path.mkdir(parents=True)
    subprocess.run(["git", "init", "-q", "-b", "main", str(path)], check=True)
    for package in packages:
        source = path / package
        source.mkdir()
        (source / "package.xml").write_text(f"<package><name>{package}</name></package>\n")


class RepositoryPlacementTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.workspace = Path(self.temporary.name)
        (self.workspace / "src").mkdir()

    def test_adds_feature_to_single_repository_workspace(self) -> None:
        root = self.workspace / "src/drone_workspace"
        _repo(root, "camera", "flight_controller")
        result = prepare_feature(self.workspace, "new_sensor", "Julia4121")
        self.assertEqual(repository_layout(self.workspace)[0], "monorepo")
        self.assertEqual(result["repository"], str(root))
        self.assertEqual(result["package_path"], str(root / "new_sensor"))
        self.assertFalse(result["created_repository"])

    def test_adds_feature_under_src_when_workspace_itself_is_one_repository(self) -> None:
        subprocess.run(["git", "init", "-q", "-b", "main", str(self.workspace)], check=True)
        package = self.workspace / "src/camera"
        package.mkdir()
        (package / "package.xml").write_text("<package><name>camera</name></package>\n")
        result = prepare_feature(self.workspace, "new_sensor", "Julia4121")
        self.assertEqual(repository_layout(self.workspace), ("monorepo", self.workspace))
        self.assertEqual(result["package_path"], str(self.workspace / "src/new_sensor"))
        self.assertFalse(result["created_repository"])

    def test_first_feature_uses_the_workspace_checkout(self) -> None:
        subprocess.run(["git", "init", "-q", "-b", "main", str(self.workspace)], check=True)
        result = prepare_feature(self.workspace, "new_sensor", "Julia4121")
        self.assertEqual(result["repository"], str(self.workspace))
        self.assertEqual(result["package_path"], str(self.workspace / "src/new_sensor"))
        self.assertFalse(result["created_repository"])

    def test_creates_named_repo_in_separate_repository_workspace(self) -> None:
        for name in ("drone_bringup", "px4_ros_bridge", "offboard_trajectory"):
            _repo(self.workspace / "src" / name, name)
        with patch("athena_ros2.repositories._token_for_owner", return_value="test-token"), patch(
            "athena_ros2.repositories._create_private_repository", return_value="git@github.com:Julia4121/new_sensor.git"
        ) as create:
            result = prepare_feature(self.workspace, "new_sensor", "Julia4121")
        create.assert_called_once_with("new_sensor", "test-token")
        self.assertEqual(result["repository"], str(self.workspace / "src/new_sensor"))
        self.assertEqual(result["package_path"], str(self.workspace / "src/new_sensor"))
        self.assertTrue(result["created_repository"])

    def test_new_repository_owner_precedence_and_workspace_edits(self) -> None:
        for name in ("camera", "controller"):
            _repo(self.workspace / "src" / name, name)
        config = self.workspace / "athena.toml"
        with patch.dict(os.environ, {"ATHENA_GITHUB_OWNER": "stale-owner"}), patch(
            "athena_ros2.defaults.GITHUB_OWNER", "plugin-owner",
        ):
            with patch("athena_ros2.repositories._token_for_owner", return_value="test-token") as token, patch(
                "athena_ros2.repositories._create_private_repository", return_value="git@github.com:Example/new_sensor.git"
            ):
                prepare_feature(self.workspace, "default_owner")
                token.assert_called_with("plugin-owner")

                config.touch()
                prepare_feature(self.workspace, "empty_config")
                token.assert_called_with("plugin-owner")

                config.write_text('github_owner = "workspace-owner"\n[paths]\nplatform_root = "~/drone_platform"\n'
                                  '[simulation]\nheaded = false\n')
                prepare_feature(self.workspace, "workspace_owner")
                token.assert_called_with("workspace-owner")

                config.write_text('github_owner = "edited-owner"\n')
                prepare_feature(self.workspace, "edited_owner")
                token.assert_called_with("edited-owner")

                prepare_feature(self.workspace, "explicit_owner", "explicit-owner")
                token.assert_called_with("explicit-owner")

    def test_invalid_workspace_settings_fail_before_github_access(self) -> None:
        for name in ("camera", "controller"):
            _repo(self.workspace / "src" / name, name)
        config = self.workspace / "athena.toml"
        with patch("athena_ros2.repositories._token_for_owner") as token:
            for contents in ('github_owner = "incomplete', "github_owner = 42", 'github_owne = "someone"'):
                with self.subTest(contents=contents):
                    config.write_text(contents)
                    with self.assertRaisesRegex(ValueError, r"athena\.toml"):
                        prepare_feature(self.workspace, "new_sensor")
            token.assert_not_called()

    def test_cli_requires_an_explicit_workspace(self) -> None:
        args = ["repositories", "feature", "--package", "new_sensor"]
        with patch.dict(os.environ, {"ATHENA_WORKSPACE": str(self.workspace)}), patch("sys.argv", args):
            with self.assertRaises(SystemExit) as error:
                main()
            self.assertEqual(error.exception.code, 2)

        args += ["--workspace", str(self.workspace), "--owner", "explicit-owner"]
        with patch.dict(os.environ, {"ATHENA_WORKSPACE": str(self.workspace / "stale")}), patch("sys.argv", args), patch(
            "athena_ros2.repositories.prepare_feature", return_value={}
        ) as prepare:
            main()
        prepare.assert_called_once_with(self.workspace, "new_sensor", "explicit-owner")

    def test_mixed_layout_requires_a_choice(self) -> None:
        _repo(self.workspace / "src/multi", "camera", "controller")
        _repo(self.workspace / "src/sensor", "sensor")
        with self.assertRaisesRegex(ValueError, "Mixed ROS repository layout"):
            repository_layout(self.workspace)


if __name__ == "__main__":
    unittest.main()
