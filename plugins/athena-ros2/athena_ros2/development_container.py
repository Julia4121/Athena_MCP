"""Own one on-demand, isolated development container per MCP server."""

from __future__ import annotations

import json
import os
import re
import subprocess
import tempfile
import threading
import time
import uuid
from contextlib import nullcontext
from pathlib import Path

from athena_ros2 import defaults
from athena_ros2.paths import PLUGIN_ROOT
from athena_ros2.workspace import (
    CACHE,
    CONTAINER_WORKSPACE,
    git,
    needs_px4,
    platform_root,
    prepare_directories,
    px4_msgs_cache,
    resolve_workspace,
    restore_px4_msgs,
    ros_packages,
    save_px4_msgs,
    save_replay_px4_msgs,
    stage_dependencies,
    workspace_lock,
)

# How long a replay that needs new Git mounts waits for running commands before it gives up.
MOUNT_WAIT_SECONDS = 30
IMAGE = defaults.DEVELOPMENT_IMAGE
CONTAINER_PLUGIN = "/opt/athena_ros2_plugin"
X11_SOCKETS = Path("/tmp/.X11-unix")
CONTAINER_XAUTHORITY = "/run/athena-xauthority"


def _desktop_display() -> tuple[str, str] | None:
    """Find the local X11 or XWayland display, even from a background Codex process."""

    display = os.environ.get("DISPLAY", "")
    authority = os.environ.get("XAUTHORITY", "")
    if not display:
        manager_env = os.environ.copy()
        manager_env.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
        try:
            result = subprocess.run(
                ["systemctl", "--user", "show-environment"],
                env=manager_env, capture_output=True, text=True, check=True, timeout=3,
            )
        except (OSError, subprocess.SubprocessError):
            return None
        desktop = dict(line.split("=", 1) for line in result.stdout.splitlines()
                       if line.startswith(("DISPLAY=", "XAUTHORITY=")))
        display = desktop.get("DISPLAY", "")
        authority = desktop.get("XAUTHORITY", "")
    match = re.fullmatch(r"(?:unix)?:([0-9]+)(?:\.[0-9]+)?", display)
    if not match or not (X11_SOCKETS / f"X{match[1]}").is_socket():
        return None
    return display, authority or str(Path.home() / ".Xauthority")


def _worktree_mounts(workspace: Path, checkout: Path) -> set[tuple[Path, Path]]:
    pointer = checkout / ".git"
    if not pointer.is_file():
        return set()

    # Resolve relative pointers at the container checkout, where Git will read them.
    container_checkout = CONTAINER_WORKSPACE / checkout.relative_to(workspace)
    git_dir = Path(git(checkout, "rev-parse", "--absolute-git-dir")).resolve()
    git_target = Path(os.path.normpath(container_checkout / pointer.read_text().split(":", 1)[1].strip()))
    mounts = {(git_dir, git_target)}
    common_dir = Path(git(checkout, "rev-parse", "--path-format=absolute", "--git-common-dir")).resolve()
    if common_dir != git_dir:
        common_target = Path(os.path.normpath(git_target / (git_dir / "commondir").read_text().strip()))
        mounts.add((common_dir, common_target))
    return {
        (source, target) for source, target in mounts
        if not source.is_relative_to(workspace) or target != CONTAINER_WORKSPACE / source.relative_to(workspace)
    }


class DevelopmentContainer:
    def __init__(self, *, platform: Path | None = None, workspace: Path | None = None,
                 idle_seconds: float = defaults.DEVELOPMENT_IDLE_SECONDS) -> None:
        self.workspace = (workspace or resolve_workspace()).resolve()
        self.platform = (platform or platform_root(self.workspace)).resolve()
        self.name = f"athena-dev-{uuid.uuid4().hex[:12]}"
        self.idle_seconds = idle_seconds
        self._lock = threading.Condition()
        self._process: subprocess.Popen | None = None
        self._timer: threading.Timer | None = None
        self._idle_deadline: float | None = None
        self._active = 0
        self._workers = 0
        self._mounted_git_dirs: set[tuple[Path, Path]] = set()
        self._closed = False
        self._px4_cache: Path | bool | None = None
        self._image_id = ""
        self._x11_auth: tempfile.TemporaryDirectory | None = None

    def _display_options(self) -> list[str]:
        desktop = _desktop_display()
        if desktop is None:
            return []
        display, authority = desktop
        options = ["--env", f"DISPLAY={display}", "--volume", f"{X11_SOCKETS}:{X11_SOCKETS}:ro"]
        try:
            entries = subprocess.run(
                ["xauth", "-f", authority, "nlist", display],
                capture_output=True, check=True, timeout=3,
            ).stdout.splitlines()
            if not entries:
                return options
            self._x11_auth = tempfile.TemporaryDirectory(prefix="athena-x11-")
            cookie = Path(self._x11_auth.name) / "Xauthority"
            cookie.touch(mode=0o600)
            # FamilyWild lets the selected display cookie match inside Docker's hostname.
            subprocess.run(
                ["xauth", "-f", str(cookie), "nmerge", "-"],
                input=b"".join(b"ffff" + entry[4:] + b"\n" for entry in entries),
                capture_output=True, check=True, timeout=3,
            )
        except (OSError, subprocess.SubprocessError):
            self._clear_display_auth()
            return options
        return [*options, "--env", f"XAUTHORITY={CONTAINER_XAUTHORITY}",
                "--volume", f"{cookie}:{CONTAINER_XAUTHORITY}:ro"]

    def _clear_display_auth(self) -> None:
        if self._x11_auth is not None:
            self._x11_auth.cleanup()
            self._x11_auth = None

    def _source_mounts(self, source_repository_path: str | None) -> set[tuple[Path, Path]]:
        """Git directories a replay's linked worktree checkout needs; the workspace's own come at start."""

        mounts: set[tuple[Path, Path]] = set()
        if source_repository_path is not None:
            source = Path(os.path.normpath(source_repository_path))
            if source.is_relative_to(CONTAINER_WORKSPACE / "src"):
                checkout = (self.workspace / source.relative_to(CONTAINER_WORKSPACE)).resolve()
                if checkout.is_relative_to(self.workspace / "src"):
                    mounts.update(_worktree_mounts(self.workspace, checkout))
        return mounts

    def _running(self) -> bool:
        return self._process is not None and self._process.poll() is None

    def _start(self, source_mounts: set[tuple[Path, Path]]) -> None:
        if self._running() and source_mounts <= self._mounted_git_dirs:
            return
        # Keep earlier checkouts mounted, so alternating replays do not restart the container each time.
        git_mounts = _worktree_mounts(self.workspace, self.workspace) | self._mounted_git_dirs | source_mounts
        if self._process is not None:
            self._stop()
        if not (self.platform / "containers/development/dev_shell.sh").is_file():
            raise ValueError(
                "Set paths.platform_root in athena.toml or ATHENA_PLATFORM_ROOT to the drone_platform checkout. "
                f"Checked {self.platform}."
            )
        self.workspace.mkdir(parents=True, exist_ok=True)
        command = [
            "docker", "run", "--rm", "--interactive", "--init", "--pull=never",
            "--name", self.name, "--label", "io.athena.role=development",
            "--network", "bridge", "--ipc", "private",
            "--env", "ROS_DOMAIN_ID=145", "--env", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
            "--env", "TZ=" + os.environ.get("TZ", defaults.DEVELOPMENT_TIMEZONE),
            "--volume", f"{self.platform}:/opt/drone_platform:ro",
            "--volume", f"{self.workspace}:{CONTAINER_WORKSPACE}:rw",
            "--volume", f"{PLUGIN_ROOT}:{CONTAINER_PLUGIN}:ro",
        ]
        for source, target in sorted(git_mounts):
            command.extend(["--volume", f"{source}:{target}:ro"])
        if Path("/dev/dri").is_dir():
            command.extend(["--device", "/dev/dri"])
        if (socket := os.environ.get("SSH_AUTH_SOCK")) and Path(socket).is_socket():
            command.extend(["--env", "SSH_AUTH_SOCK=/ssh-agent", "--volume", f"{socket}:/ssh-agent"])
        known_hosts = Path.home() / ".ssh/known_hosts"
        if known_hosts.is_file():
            command.extend(["--volume", f"{known_hosts}:/etc/ssh/ssh_known_hosts:ro"])
        if data := os.environ.get("DATA_DIR"):
            data_path = Path(data).expanduser().resolve()
            data_path.mkdir(parents=True, exist_ok=True)
            command.extend(["--volume", f"{data_path}:/data:rw"])

        # The attached stdin pipe keeps cat alive. Closing it or losing this
        # server makes the container exit and lets Docker remove it.
        try:
            command.extend(self._display_options())
            self._process = subprocess.Popen(
                [*command, self._image_id or IMAGE, "sh", "-c", "exec cat >/dev/null"],
                stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
            )
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                if self._process.poll() is not None:
                    raise RuntimeError(f"Docker could not start {IMAGE}. Build the Athena development image first.")
                info = subprocess.run(
                    ["docker", "inspect", "--format", "{{.State.Running}}", self.name],
                    capture_output=True, text=True, timeout=5, check=False,
                )
                if info.returncode == 0 and info.stdout.strip() == "true":
                    self._mounted_git_dirs = git_mounts
                    return
                time.sleep(0.1)
            raise TimeoutError(f"Docker did not start {self.name} in time.")
        except BaseException:
            self._stop()
            raise

    def _stop(self) -> None:
        process = self._process
        self._mounted_git_dirs = set()
        if process is None:
            self._clear_display_auth()
            return
        self._process = None
        process.stdin.close()
        try:
            process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            try:
                subprocess.run(["docker", "stop", "--timeout", "3", self.name],
                               stdout=subprocess.DEVNULL, timeout=8, check=False)
            finally:
                if process.poll() is None:
                    process.kill()
                process.wait()
        finally:
            self._clear_display_auth()

    def _expire(self, deadline: float) -> None:
        with self._lock:
            if self._active == 0 and self._idle_deadline == deadline:
                self._timer = None
                self._idle_deadline = None
                self._stop()

    def _cancel_idle_timer(self) -> None:
        if self._timer is not None:
            self._timer.cancel()
            self._timer = None
        self._idle_deadline = None

    def close(self) -> None:
        with self._lock:
            self._closed = True
            self._cancel_idle_timer()
            if self._active == 0:
                self._stop()

    def call(
        self, tool: str, arguments: dict, *, dependencies: str | None = None, workspace_locked: bool = False,
    ) -> dict:
        with self._lock:
            if self._closed:
                raise RuntimeError("The Athena session is closed.")
            self._cancel_idle_timer()
            self._active += 1
        try:
            # Keep general debugging commands usable while a build or simulation owns the workspace.
            writes_build = tool in {"build_packages", "build_atlas", "run_simulation_test"} or (
                tool == "dev_exec" and re.search(r"\bcolcon\b", arguments.get("command", "")) is not None
            )
            guard = workspace_lock(self.workspace) if not workspace_locked and (writes_build or dependencies) else nullcontext()
            with guard:
                prepare_directories(self.workspace)
                discovered = None
                if dependencies is None and tool in {"build_packages", "run_simulation_test"}:
                    # One scan serves the dependency check, the cache restore, and staging.
                    discovered = list(ros_packages(self.workspace))
                    if tool == "run_simulation_test" and arguments.get("aaa_scenario_id"):
                        dependencies = "vicon"
                    elif tool == "run_simulation_test" or needs_px4(self.workspace, arguments["packages"], discovered):
                        dependencies = "px4"
                cache = self._px4_msgs_cache() if dependencies in {"px4", "vicon"} else None
                clean_replay = tool == "run_simulation_test" and arguments.get("source_repository_path") is not None
                if cache:
                    self._quietly(restore_px4_msgs, cache, discovered, clean_replay)
                if dependencies:
                    stage_dependencies(self.platform, self.workspace, dependencies, discovered)
                source_mounts = self._source_mounts(arguments.get("source_repository_path"))
                with self._lock:
                    # Docker cannot add mounts to a running container. Let current tools finish before replacing it,
                    # but do not hold the workspace lock for a long dev_exec.
                    if not self._lock.wait_for(
                        lambda: self._workers == 0 or (self._running() and source_mounts <= self._mounted_git_dirs),
                        timeout=MOUNT_WAIT_SECONDS,
                    ):
                        raise RuntimeError(
                            "Another development container command is still running, and this checkout needs the "
                            "container restarted with its Git directories. Retry when that command ends."
                        )
                    self._start(source_mounts)
                    self._workers += 1
                try:
                    result = self._call_worker(tool, arguments)
                finally:
                    with self._lock:
                        self._workers -= 1
                        self._lock.notify_all()
                if cache and (
                    (tool == "build_packages" and result.get("exit_code") == 0)
                    or (tool == "run_simulation_test" and result.get("px4_msgs_ready") is True)
                ):
                    if clean_replay:
                        install = (result.get("dependency_cache") or {}).get("install")
                        install = install or result["artifacts"]["workspace_install"]
                        self._quietly(save_replay_px4_msgs, cache, install)
                    else:
                        self._quietly(save_px4_msgs, cache)
                return result
        finally:
            with self._lock:
                self._active -= 1
                if self._active == 0:
                    if self._closed:
                        self._stop()
                    else:
                        self._idle_deadline = time.monotonic() + self.idle_seconds
                        self._timer = threading.Timer(self.idle_seconds, self._expire, args=(self._idle_deadline,))
                        self._timer.daemon = True
                        self._timer.start()

    def _px4_msgs_cache(self) -> Path | None:
        if self._px4_cache is None:
            try:
                # The cache key must name the image actually running this build.
                # A container started earlier for a diagnostic command may predate the inspected tag.
                if not self._image_id:
                    command = (
                        ["docker", "container", "inspect", "--format", "{{.Image}}", self.name] if self._running()
                        else ["docker", "image", "inspect", "--format", "{{.Id}}", IMAGE]
                    )
                    self._image_id = subprocess.run(
                        command, capture_output=True, text=True, timeout=10, check=True,
                    ).stdout.strip()
                self._px4_cache = px4_msgs_cache(self.platform, self._image_id) if self._image_id else False
            except (OSError, subprocess.SubprocessError, ValueError):
                self._px4_cache = False
        return self._px4_cache or None

    def _quietly(self, action, *arguments) -> None:
        # The cache only saves time; a failure falls back to cloning and building.
        try:
            action(self.workspace, *arguments)
        except (OSError, subprocess.SubprocessError, ValueError):
            pass

    def _call_worker(self, tool: str, arguments: dict) -> dict:
        simulation_environment = [
            "--env", f"ATHENA_SIMULATION_IMAGE_ID={self._image_id}",
            "--env", "ATHENA_PLATFORM_ROOT=/opt/drone_platform",
        ] if tool == "run_simulation_test" else []
        result = subprocess.run([
            "docker", "exec", "--interactive", "--user", f"{os.getuid()}:{os.getgid()}",
            "--workdir", CONTAINER_PLUGIN,
            "--env", f"UV_PROJECT_ENVIRONMENT={CONTAINER_WORKSPACE / CACHE}/venv",
            "--env", f"UV_CACHE_DIR={CONTAINER_WORKSPACE / CACHE}/uv",
            *simulation_environment,
            self.name, "uv", "run", "--project", CONTAINER_PLUGIN, "--locked", "python",
            "-m", "athena_ros2.server", "--worker", tool,
        ], input=json.dumps(arguments), capture_output=True, text=True, check=False)
        if result.returncode != 0:
            raise RuntimeError((result.stderr or result.stdout).strip()[-3000:] or f"Athena worker exited {result.returncode}.")
        return json.loads(result.stdout)
