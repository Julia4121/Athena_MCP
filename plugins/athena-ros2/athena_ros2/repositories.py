"""Choose a source repository for a new ROS feature package."""

from __future__ import annotations

import argparse
import json
import os
import re
import urllib.request
from collections import Counter
from pathlib import Path

from athena_ros2 import defaults
from athena_ros2.workspace import git, git_root, ros_packages
from athena_ros2.workspace_settings import read_settings

PACKAGE_NAME = re.compile(r"[a-z][a-z0-9_]*")


def _source_packages(workspace: Path) -> list[tuple[Path, Path]]:
    packages: list[tuple[Path, Path]] = []
    for manifest, package in ros_packages(workspace):
        if "vendor" in manifest.relative_to(workspace).parts or not package.findtext("name"):
            continue
        root = git_root(manifest.parent)
        if root is not None and root.is_relative_to(workspace.resolve()):
            packages.append((manifest.parent, root))
    return packages


def repository_layout(workspace: Path) -> tuple[str, Path | None]:
    """Return monorepo or separate; leave an unclear mixed layout to the operator."""

    packages = _source_packages(workspace)
    roots = Counter(root for _, root in packages)
    if not packages:
        if git_root(workspace) == workspace:
            return "monorepo", workspace
        raise ValueError("No existing first-party ROS packages establish a repository layout")
    if len(roots) == 1 and (len(packages) > 1 or workspace.resolve() in roots):
        return "monorepo", next(iter(roots))
    individually_owned = sum(count for count in roots.values() if count == 1)
    if individually_owned > len(packages) / 2:
        return "separate", None
    raise ValueError("Mixed ROS repository layout; choose the package owner before creating a repository")


def _github_request(method: str, path: str, token: str, payload: dict | None = None) -> dict | list:
    request = urllib.request.Request(
        "https://api.github.com" + path,
        data=json.dumps(payload).encode() if payload is not None else None,
        method=method,
        headers={
            "Authorization": f"Bearer {token}",
            "Accept": "application/vnd.github+json",
            "X-GitHub-Api-Version": "2022-11-28",
            "Content-Type": "application/json",
        },
    )
    with urllib.request.urlopen(request, timeout=20) as response:
        return json.load(response)


def _repository_owner(workspace: Path) -> str:
    owner = os.environ.get("ATHENA_GITHUB_OWNER")
    if owner is not None:
        return owner

    owner = read_settings(workspace).get("github_owner", defaults.GITHUB_OWNER)
    if not isinstance(owner, str) or not owner.strip():
        raise ValueError(f"github_owner in {workspace / 'athena.toml'} must be a non-empty string")
    return owner.strip()


def _token_for_owner(owner: str) -> str:
    token = os.environ.get("GITHUB_TOKEN", "")
    if not token:
        raise ValueError("GITHUB_TOKEN is required to create a private ROS repository")
    identity = _github_request("GET", "/user", token)
    if not isinstance(identity, dict) or str(identity.get("login", "")).casefold() != owner.casefold():
        raise ValueError(f"GITHUB_TOKEN must belong to {owner}")
    return token


def _create_private_repository(name: str, token: str) -> str:
    response = _github_request(
        "POST", "/user/repos", token,
        {"name": name, "private": True, "auto_init": False},
    )
    if not isinstance(response, dict) or not isinstance(response.get("ssh_url"), str):
        raise RuntimeError("GitHub did not return a repository SSH URL")  # noqa: TRY004 - an unexpected GitHub response, not a caller error
    return response["ssh_url"]


def _init_checkout(path: Path, remote_url: str) -> None:
    path.mkdir(parents=True, exist_ok=False)
    try:
        git(path, "init", "-b", "main")
        git(path, "remote", "add", "origin", remote_url)
    except ValueError as exc:
        raise RuntimeError(f"Created {remote_url}, but local Git setup failed: {exc}") from exc


def prepare_feature(workspace: Path, package_name: str, owner: str | None = None) -> dict[str, str | bool]:
    if not PACKAGE_NAME.fullmatch(package_name):
        raise ValueError("package_name must be a valid lowercase ROS package name")
    if any(package.findtext("name") == package_name for _, package in ros_packages(workspace)):
        raise ValueError(f"ROS package {package_name} already exists; edit its owning repository")
    layout, root = repository_layout(workspace)
    if layout == "monorepo":
        assert root is not None
        package_path = (workspace / "src" / package_name) if root == workspace.resolve() else (root / package_name)
        return {
            "layout": layout,
            "repository": str(root),
            "package_path": str(package_path),
            "created_repository": False,
        }
    root = workspace / "src" / package_name
    if root.exists():
        raise ValueError(f"Checkout path already exists: {root}")
    if owner is None:
        owner = _repository_owner(workspace)
    token = _token_for_owner(owner)
    url = _create_private_repository(package_name, token)
    _init_checkout(root, url)
    return {
        "layout": layout,
        "repository": str(root),
        "package_path": str(root),
        "created_repository": True,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("feature",))
    parser.add_argument(
        "--workspace", type=Path, default=os.environ.get("ATHENA_WORKSPACE") or None,
        help="ROS workspace directory (defaults to ATHENA_WORKSPACE)",
    )
    parser.add_argument("--package", required=True)
    parser.add_argument("--owner", help="Override the GitHub login used to create a private repository")
    args = parser.parse_args()
    if args.workspace is None:
        parser.error("pass --workspace or set ATHENA_WORKSPACE")
    workspace = args.workspace.expanduser().resolve()
    if not workspace.is_dir():
        parser.error(f"ROS workspace directory is missing: {workspace}")
    try:
        result = prepare_feature(workspace, args.package, args.owner)
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
