"""Own one on-demand, isolated development container per MCP server."""

from __future__ import annotations

import json
import os
import subprocess
import threading
import time
import uuid
from pathlib import Path

from simulation.config import PLUGIN_ROOT

IDLE_SECONDS = 300
IMAGE = "drone-development-jazzy:latest"
CONTAINER_PLUGIN = "/opt/athena_ros2_plugin"


class DevelopmentContainer:
    def __init__(self, *, platform: Path | None = None, workspace: Path | None = None,
                 idle_seconds: float = IDLE_SECONDS) -> None:
        self.platform = (platform or Path(os.environ.get("ATHENA_PLATFORM_ROOT", Path.home() / "drone_platform"))).expanduser().resolve()
        self.workspace = (workspace or Path(os.environ.get("ATHENA_WORKSPACE", self.platform / ".workspaces/development"))).expanduser().resolve()
        self.name = f"athena-dev-{uuid.uuid4().hex[:12]}"
        self.idle_seconds = idle_seconds
        self._lock = threading.Lock()
        self._process: subprocess.Popen | None = None
        self._timer: threading.Timer | None = None
        self._idle_deadline: float | None = None
        self._active = 0
        self._closed = False

    def _start(self) -> None:
        if self._process is not None and self._process.poll() is None:
            return
        if self._process is not None:
            self._stop()
        if not (self.platform / "containers/development/dev_shell.sh").is_file():
            raise ValueError(f"Set ATHENA_PLATFORM_ROOT to the drone_platform checkout. Checked {self.platform}.")
        self.workspace.mkdir(parents=True, exist_ok=True)
        command = [
            "docker", "run", "--rm", "--interactive", "--init", "--pull=never",
            "--name", self.name, "--label", "io.athena.role=development",
            "--network", "bridge", "--ipc", "private",
            "--env", "ROS_DOMAIN_ID=145", "--env", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
            "--env", "TZ=" + os.environ.get("TZ", "Europe/Zurich"),
            "--volume", f"{self.platform}:/opt/drone_platform:ro",
            "--volume", f"{self.workspace}:/home/ws:rw",
            "--volume", f"{PLUGIN_ROOT}:{CONTAINER_PLUGIN}:ro",
        ]
        if Path("/dev/dri").is_dir():
            command.extend(["--device", "/dev/dri"])
        if display := os.environ.get("DISPLAY"):
            if Path("/tmp/.X11-unix").is_dir():
                subprocess.run(["xhost", "+local:docker"], stdout=subprocess.DEVNULL, check=True, timeout=5)
                command.extend(["--env", f"DISPLAY={display}", "--volume", "/tmp/.X11-unix:/tmp/.X11-unix:rw"])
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
        self._process = subprocess.Popen(
            [*command, IMAGE, "sh", "-c", "exec cat >/dev/null"],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
        )
        try:
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline:
                if self._process.poll() is not None:
                    raise RuntimeError(f"Docker could not start {IMAGE}. Build the Athena development image first.")
                info = subprocess.run(
                    ["docker", "inspect", "--format", "{{.State.Running}}", self.name],
                    capture_output=True, text=True, timeout=5,
                )
                if info.returncode == 0 and info.stdout.strip() == "true":
                    return
                time.sleep(0.1)
            raise TimeoutError(f"Docker did not start {self.name} in time.")
        except BaseException:
            self._stop()
            raise

    def _stop(self) -> None:
        process = self._process
        if process is None:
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

    def call(self, tool: str, arguments: dict) -> dict:
        with self._lock:
            if self._closed:
                raise RuntimeError("The Athena session is closed.")
            self._cancel_idle_timer()
            self._start()
            self._active += 1
        try:
            result = subprocess.run([
                "docker", "exec", "--interactive", "--user", f"{os.getuid()}:{os.getgid()}",
                "--workdir", CONTAINER_PLUGIN,
                "--env", "UV_PROJECT_ENVIRONMENT=/home/ws/.athena-mcp-venv",
                "--env", "UV_CACHE_DIR=/home/ws/.athena-uv-cache",
                self.name, "uv", "run", "--project", CONTAINER_PLUGIN, "--locked", "python",
                f"{CONTAINER_PLUGIN}/server.py", "--worker", tool,
            ], input=json.dumps(arguments), capture_output=True, text=True, check=False)
            if result.returncode != 0:
                raise RuntimeError((result.stderr or result.stdout).strip()[-3000:] or f"Athena worker exited {result.returncode}.")
            return json.loads(result.stdout)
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
