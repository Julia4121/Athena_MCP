"""Select a host workspace and prepare its pinned ROS sources."""
from __future__ import annotations

import fcntl
import os
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

import yaml

from athena_ros2 import defaults
from athena_ros2.workspace_settings import checkout_paths

CONTAINER_WORKSPACE = Path("/home/ws")
MANIFESTS = defaults.DEPENDENCY_MANIFESTS
NUMBERED_BRINGUP = re.compile(r"athena_\d+")
REPOSITORY_PATH = re.compile(r"src/[A-Za-z0-9_-]+(?:/[A-Za-z0-9_-]+)*")
SHA = re.compile(r"[0-9a-f]{40}")
ATHENA_RUNTIME = Path("agent/athena")
# Athena rebuilds anything under this workspace folder when it is missing.
CACHE = ATHENA_RUNTIME / "cache"
ATHENA_GENERATED = (
    "aaa/", "archive/", "cache/", "commands/", "fixtures/", "simulation/", ".index.lock", "INDEX.md", "workspace.lock",
)


def is_launch_filename(value: str) -> bool:
    """Recognize a package launch filename without a path or CLI option."""
    return value not in ("", ".", "..") and not value.startswith("-") and Path(value).name == value


def platform_root(workspace: Path | None = None) -> Path:
    return checkout_paths(workspace, platform_root=defaults.PLATFORM_ROOT)["platform_root"]


def resolve_workspace(project_dir: str | None = None) -> Path:
    override = os.environ.get("ATHENA_WORKSPACE")
    if not override and not project_dir:
        raise ValueError("Pass the Codex launch folder as project_dir or set ATHENA_WORKSPACE.")
    path = Path(override or project_dir).expanduser()
    if not path.is_absolute():
        raise ValueError("The Athena workspace must be an absolute host path.")
    path = path.resolve()
    if not path.is_dir() and (not override or path.exists()):
        raise ValueError(f"Athena workspace is not a directory: {path}")
    return path


def git(path: Path, *arguments: str, required: bool = True, timeout: int = 30) -> str | None:
    if not path.is_dir() and not required:
        return None
    result = subprocess.run(
        ["git", "-C", str(path), *arguments], capture_output=True, text=True, timeout=timeout, check=False,
    )
    if result.returncode == 0:
        return result.stdout.strip()
    if required:
        raise ValueError(f"Git {' '.join(arguments[:2])} failed in {path}: {result.stderr.strip()}")
    return None


def git_root(path: Path) -> Path | None:
    root = git(path, "rev-parse", "--show-toplevel", required=False)
    return Path(root).resolve() if root else None


def _ignore_generated(workspace: Path, paths: list[Path], *, athena_runtime: bool = False) -> None:
    root = git_root(workspace)
    if root is None:
        return
    target = Path(git(workspace, "rev-parse", "--path-format=absolute", "--git-path", "info/exclude"))
    patterns = []
    # Existing generic build paths can contain user source. Athena owns only the listed runtime paths.
    generated = [(path, True) for path in paths if not path.exists() and not path.is_symlink()]
    if athena_runtime:
        generated.extend((workspace / ATHENA_RUNTIME / name, name.endswith("/")) for name in ATHENA_GENERATED)
        generated.append((workspace / "agent/evaluation", True))
    for path, directory in generated:
        relative = path.relative_to(root).as_posix()
        if "\n" in relative or "\r" in relative:
            continue
        pattern = re.sub(r"([\\*?\[\] ])", r"\\\1", relative)
        patterns.append(f"/{pattern}/" if directory else f"/{pattern}")
    if not patterns:
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    with target.open("a+", encoding="utf-8") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        stream.seek(0)
        existing = stream.read()
        new = [pattern for pattern in patterns if pattern not in existing.splitlines()]
        if new:
            stream.write("\n" + "\n".join(new) + "\n")


def ignore_athena_runtime(workspace: Path) -> None:
    """Keep known generated paths out of Git status without editing the checkout."""
    _ignore_generated(workspace, [], athena_runtime=True)


@contextmanager
def workspace_lock(workspace: Path, *, blocking: bool = True):
    workspace.mkdir(parents=True, exist_ok=True)
    path = workspace / ATHENA_RUNTIME / "workspace.lock"
    # Claim the runtime directory before creating the lock file.
    ignore_athena_runtime(workspace)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a") as stream:
        flags = fcntl.LOCK_EX if blocking else fcntl.LOCK_EX | fcntl.LOCK_NB
        try:
            fcntl.flock(stream, flags)
        except BlockingIOError as exc:
            raise RuntimeError("An Athena operation is using the workspace. Try again after it ends.") from exc
        yield


def cache_dir(workspace: Path, name: str) -> Path:
    """The workspace cache folder for one kind of rebuildable output."""

    root = workspace / CACHE
    root.mkdir(parents=True, exist_ok=True)
    # Keep a plain colcon build from finding cached packages; explicit --base-paths still work.
    (root / "COLCON_IGNORE").touch()
    path = root / name
    path.mkdir(exist_ok=True)
    return path


def prepare_directories(workspace: Path) -> None:
    workspace.mkdir(parents=True, exist_ok=True)
    _ignore_generated(workspace, [workspace / name for name in ("build", "install", "log")], athena_runtime=True)
    (workspace / "src").mkdir(exist_ok=True)


@dataclass(frozen=True)
class Pin:
    url: str
    sha: str


def manifest_pins(platform: Path, manifests: tuple[str, ...] = MANIFESTS) -> dict[Path, Pin]:
    pins = {}
    for name in manifests:
        document = yaml.safe_load((platform / "manifests" / name).read_text(encoding="utf-8"))
        entries = document.get("repositories", {}) if isinstance(document, dict) else None
        if not isinstance(entries, dict):
            raise ValueError(f"Invalid repository list in {name}")  # noqa: TRY004 - malformed input is a value error to callers
        for raw_path, entry in entries.items():
            if not isinstance(raw_path, str) or not REPOSITORY_PATH.fullmatch(raw_path):
                raise ValueError(f"Invalid repository path in {name}: {raw_path}")
            path = Path(raw_path)
            if len(path.parts) == 2 and NUMBERED_BRINGUP.fullmatch(path.name):
                continue
            if (
                not isinstance(entry, dict) or entry.get("type") != "git"
                or not isinstance(entry.get("url"), str) or not entry["url"].strip()
                or not isinstance(entry.get("version"), str) or not SHA.fullmatch(entry["version"])
            ):
                raise ValueError(f"{name} must pin {path} to an exact Git revision")
            pin = Pin(entry["url"], entry["version"])
            if pins.setdefault(path, pin) != pin:
                raise ValueError(f"Conflicting platform manifest pins for {path}")
    return pins


def repository_identity(url: str) -> str:
    value = re.sub(r"^(?:ssh://git@|git@|https://)", "", url.strip())
    return value.replace("github.com:", "github.com/", 1).removesuffix(".git")


def feature_checkout(workspace: Path, path: str, source_url: str) -> Path:
    if not REPOSITORY_PATH.fullmatch(path):
        raise ValueError("repository_path must be a path under src without traversal")
    candidate = workspace / path
    if candidate.exists() and candidate.resolve().is_relative_to(workspace) and git_root(candidate) == candidate:
        return candidate
    if candidate.exists() or candidate.is_symlink():
        raise ValueError(f"{candidate} already exists and is not a local Git checkout")
    origin = git(workspace, "remote", "get-url", "origin", required=False)
    if git_root(workspace) == workspace and origin and repository_identity(origin) == repository_identity(source_url):
        return workspace
    raise ValueError(f"No feature checkout for {path} in {workspace}")


def _clone_pin(target: Path, pin: Pin, workspace: Path) -> None:
    if target.resolve() != target or target.is_symlink():
        raise ValueError(f"Manifest checkout path traverses a symbolic link: {target}")
    if target.exists():
        origin = git(target, "remote", "get-url", "origin", required=False) if target.is_dir() else None
        if git_root(target) != target or not origin or repository_identity(origin) != repository_identity(pin.url):
            raise ValueError(f"Existing path {target} is not the checkout pinned to {pin.url}")
        if git(target, "rev-parse", "HEAD") != pin.sha or git(target, "status", "--porcelain", "--untracked-files=all"):
            raise ValueError(f"{target} must be clean and at pinned revision {pin.sha}; local files were preserved")
        return
    _ignore_generated(workspace, [target])
    target.parent.mkdir(parents=True, exist_ok=True)
    # A failed fetch cannot leave a partial checkout at the manifest path.
    with tempfile.TemporaryDirectory(prefix=".athena-import-", dir=target.parent) as temporary:
        checkout = Path(temporary) / "checkout"
        checkout.mkdir()
        git(checkout, "init", "--quiet")
        git(checkout, "remote", "add", "origin", pin.url)
        git(checkout, "fetch", "--quiet", "--depth", "1", "origin", pin.sha, timeout=300)
        git(checkout, "checkout", "--quiet", "--detach", pin.sha)
        git(checkout, "submodule", "update", "--init", "--recursive", timeout=300)
        checkout.rename(target)


PX4_MSGS_SOURCE = Path("src/vendor/px4_msgs")
# Source, build, and install trees for the staged px4_msgs package.
PX4_MSGS_TREES = (PX4_MSGS_SOURCE, Path("build/px4_msgs"), Path("install/px4_msgs"))


# AAA's Vicon-to-PX4 bridge runs on the ground station; an AAA replay builds it at that pin.
VICON_BRIDGE_SOURCE = Path("src/px4_ros_bridge")
VICON_BRIDGE_SOURCES = (PX4_MSGS_SOURCE, Path("src/vendor/px4_ros_com"), VICON_BRIDGE_SOURCE)


def groundstation_pins(platform: Path, sources: tuple[Path, ...]) -> dict[Path, Pin]:
    pins = manifest_pins(platform, ("groundstation.repos",))
    missing = [str(source) for source in sources if source not in pins]
    if missing:
        raise ValueError("groundstation.repos must pin " + ", ".join(missing))
    return {source: pins[source] for source in sources}


def px4_msgs_pin(platform: Path) -> Pin:
    return groundstation_pins(platform, (PX4_MSGS_SOURCE,))[PX4_MSGS_SOURCE]


def stage_dependencies(platform: Path, workspace: Path, mode: str, discovered: list | None = None) -> None:
    """Clone the pinned repositories that mode needs.

    "aaa" stages every manifest, "px4" stages px4_msgs, and "vicon" stages
    px4_msgs with AAA's Vicon-to-PX4 bridge for an AAA replay.

    discovered is an earlier ros_packages(workspace) result, to avoid another scan.
    """

    if mode == "aaa":
        pins = manifest_pins(platform)
    elif mode == "px4":
        pins = {PX4_MSGS_SOURCE: px4_msgs_pin(platform)}
    elif mode == "vicon":
        pins = groundstation_pins(platform, VICON_BRIDGE_SOURCES)
    else:
        raise ValueError(f"Unknown Athena dependency mode: {mode}")
    origin = git(workspace, "remote", "get-url", "origin", required=False)
    for path, pin in pins.items():
        target = workspace / path
        if mode != "aaa" and not target.exists():
            # Use the workspace's own checkout of the package; staging checks its pin.
            packages = ros_packages(workspace) if discovered is None else discovered
            locations = [manifest.parent for manifest, package in packages if package.findtext("name") == path.name]
            if len(locations) > 1:
                raise ValueError(f"Multiple {path.name} packages exist in the workspace")
            if locations:
                target = locations[0]
        if (
            not target.exists() and not target.is_symlink() and origin
            and repository_identity(origin) == repository_identity(pin.url) and git_root(workspace) == workspace
        ):
            if git(workspace, "rev-parse", "HEAD") != pin.sha or git(workspace, "status", "--porcelain", "--untracked-files=all"):
                raise ValueError(f"The active checkout {workspace} must be clean and at pinned revision {pin.sha}")
            continue
        _clone_pin(target, pin, workspace)


def px4_msgs_cache(platform: Path, image_id: str) -> Path:
    """Cache folder for one px4_msgs pin built in one development image.

    Building px4_msgs takes about three minutes. Every workspace is mounted at
    /home/ws in the container, so a build from one workspace is valid in any
    other with the same pin and image.
    """

    pin = px4_msgs_pin(platform)
    image = image_id.removeprefix("sha256:")[:12]
    cache_home = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache")
    return cache_home / "athena-ros2" / "px4_msgs" / f"{pin.sha[:12]}-{image}"


def _copy_tree(source: Path, target: Path) -> None:
    # cp -a keeps modification times, so the build sees nothing out of date.
    # Copy beside the target and rename so a failed copy leaves no partial tree.
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".athena-copy-", dir=target.parent) as temporary:
        staged = Path(temporary) / target.name
        subprocess.run(["cp", "-a", "--reflink=auto", str(source), str(staged)], check=True)
        staged.rename(target)


def restore_px4_msgs(workspace: Path, cache: Path, discovered: list | None = None, source_only: bool = False) -> bool:
    """Seed a workspace that has no px4_msgs yet from a cached build."""

    trees = (PX4_MSGS_SOURCE,) if source_only else PX4_MSGS_TREES
    if not all((cache / tree).is_dir() for tree in trees):
        return False
    if not source_only and (workspace / PX4_MSGS_SOURCE).exists():
        # A clean replay seeds only the cached source. A later build can still use the cached build.
        trees = PX4_MSGS_TREES[1:]
        if any((workspace / tree).exists() for tree in trees):
            return False
        head = git(workspace / PX4_MSGS_SOURCE, "rev-parse", "HEAD", required=False)
        if head is None or head != git(cache / PX4_MSGS_SOURCE, "rev-parse", "HEAD", required=False):
            return False
    else:
        if any((workspace / tree).exists() for tree in trees):
            return False
        packages = ros_packages(workspace) if discovered is None else discovered
        if any(package.findtext("name") == "px4_msgs" for _, package in packages):
            return False
        _ignore_generated(workspace, [workspace / PX4_MSGS_SOURCE])
    for tree in trees:
        _copy_tree(cache / tree, workspace / tree)
    return True


def save_replay_px4_msgs(workspace: Path, cache: Path, install: str) -> None:
    """Share the replay's package install with tests that use this pin and image."""

    package = Path("px4_msgs")
    source = workspace / Path(install).relative_to(CONTAINER_WORKSPACE) / package
    target = cache.with_name(cache.name + "-replay") / "install" / package
    setup = Path("share/px4_msgs/local_setup.bash")
    if not (cache / "install" / package / setup).is_file() and not target.exists() and (source / setup).is_file():
        _copy_tree(source, target)


def save_px4_msgs(workspace: Path, cache: Path) -> bool:
    """Keep the first complete px4_msgs build for later workspaces."""

    if cache.exists():
        return False
    if not (workspace / "install/px4_msgs/share/px4_msgs/package.xml").is_file():
        return False
    if not all((workspace / tree).is_dir() for tree in PX4_MSGS_TREES):
        return False
    cache.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=f".{cache.name}-", dir=cache.parent) as temporary:
        staged = Path(temporary) / cache.name
        for tree in PX4_MSGS_TREES:
            _copy_tree(workspace / tree, staged / tree)
        try:
            staged.rename(cache)
        except OSError:
            # Another session saved the same build first.
            return False
    return True


def source_bases(workspace: Path) -> list[Path]:
    src = workspace / "src"
    if (src / "COLCON_IGNORE").exists() or not src.is_dir():
        return []
    return sorted(path for path in src.iterdir() if path.is_dir() and not NUMBERED_BRINGUP.fullmatch(path.name))


def colcon_sources(workspace: Path) -> list[str]:
    # colcon recursively scans the bases, and checks the project root only as one package.
    roots = [path for path in (workspace, workspace / "src") if (path / "package.xml").is_file()]
    return ["--base-paths", *(str(path) for path in source_bases(workspace)), "--paths", *(str(path) for path in roots)]


def ros_packages(workspace: Path):
    """Yield (package.xml path, parsed root) for each ROS package colcon would build."""

    for direct in (workspace, workspace / "src"):
        manifest = direct / "package.xml"
        if manifest.is_file() and not (direct / "COLCON_IGNORE").exists():
            yield manifest, ET.parse(manifest).getroot()
    for base in source_bases(workspace):
        for path, directories, files in os.walk(base):
            if "COLCON_IGNORE" in files:
                directories.clear()
            elif "package.xml" in files:
                directories.clear()
                manifest = Path(path) / "package.xml"
                yield manifest, ET.parse(manifest).getroot()
            else:
                directories[:] = [name for name in directories if not name.startswith(".")]


def needs_px4(workspace: Path, packages: list[str], discovered: list | None = None) -> bool:
    """Whether any named package depends on px4_msgs, directly or through workspace packages."""

    dependencies = {}
    for _, package in ros_packages(workspace) if discovered is None else discovered:
        dependencies[package.findtext("name")] = {
            element.text.strip() for element in package
            if element.tag.endswith("depend") and element.text
        }
    pending = set(packages)
    visited = set()
    while pending:
        package = pending.pop()
        if package == "px4_msgs":
            return True
        visited.add(package)
        pending.update(dependencies.get(package, set()) - visited)
    return False
