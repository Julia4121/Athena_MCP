"""Supervise one headless Gazebo/PX4 session for Codex-authored tests."""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import signal
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path

SENSOR_BRIDGES = {
    "air_pressure": ("gz.msgs.FluidPressure", "sensor_msgs/msg/FluidPressure"),
    "camera": ("gz.msgs.Image", "sensor_msgs/msg/Image"),
    "thermal_camera": ("gz.msgs.Image", "sensor_msgs/msg/Image"),
    "depth_camera": ("gz.msgs.Image", "sensor_msgs/msg/Image"),
    "gps": ("gz.msgs.NavSat", "sensor_msgs/msg/NavSatFix"),
    "navsat": ("gz.msgs.NavSat", "sensor_msgs/msg/NavSatFix"),
    "gpu_lidar": ("gz.msgs.PointCloudPacked", "sensor_msgs/msg/PointCloud2"),
    "imu": ("gz.msgs.IMU", "sensor_msgs/msg/Imu"),
    "lidar": ("gz.msgs.LaserScan", "sensor_msgs/msg/LaserScan"),
    "ray": ("gz.msgs.LaserScan", "sensor_msgs/msg/LaserScan"),
    "magnetometer": ("gz.msgs.Magnetometer", "sensor_msgs/msg/MagneticField"),
    "contact": ("gz.msgs.Contacts", "ros_gz_interfaces/msg/Contacts"),
}


def _run(command: list[str], env: dict[str, str], timeout: float = 5) -> subprocess.CompletedProcess[str]:
    return subprocess.run(command, env=env, capture_output=True, text=True, timeout=timeout, check=False)


class LogFollower:
    """Return the complete lines a growing log gained since the previous call."""

    def __init__(self, path: Path) -> None:
        self.path = path
        self._offset = 0
        self._partial = b""

    def new_lines(self) -> list[str]:
        try:
            with self.path.open("rb") as stream:
                stream.seek(self._offset)
                data = stream.read()
        except FileNotFoundError:
            return []
        self._offset += len(data)
        *lines, self._partial = (self._partial + data).split(b"\n")
        return [line.decode("utf-8", errors="replace") for line in lines]


_NUMBER = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"


def logged_parameter(line: str, name: str) -> int | float | None:
    """Parse a PX4 parameter readback from the console."""

    match = re.fullmatch(
        rf"[x ]\s*[+*]?\s*{re.escape(name)}\s+\[\d+,\d+\]\s*:\s*({_NUMBER})\s*",
        line,
    )
    if match is None:
        return None
    value = float(match.group(1))
    return int(value) if value.is_integer() else value


def _quaternion(yaw: float) -> tuple[float, float, float, float]:
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def _sensor_bridges(drone_sdf: Path) -> list[str]:
    root = ET.parse(drone_sdf).getroot()
    topics: dict[str, tuple[str, str]] = {
        "/clock": ("gz.msgs.Clock", "rosgraph_msgs/msg/Clock")
    }
    for sensor in root.findall(".//sensor"):
        topic = (sensor.findtext("topic") or "").strip()
        sensor_type = (sensor.get("type") or "").lower()
        mapping = SENSOR_BRIDGES.get(sensor_type)
        if topic and mapping:
            topics[topic] = mapping
        if sensor_type == "camera":
            camera_info_topic = (sensor.findtext("camera/camera_info_topic") or "").strip()
            if camera_info_topic:
                topics[camera_info_topic] = ("gz.msgs.CameraInfo", "sensor_msgs/msg/CameraInfo")
    return [f"{topic}@{ros_type}[{gz_type}" for topic, (gz_type, ros_type) in topics.items()]


def _sensor_relay_arguments(drone_sdf: Path, prototype_imu: bool) -> tuple[list[str], list[str]]:
    sensors = ET.parse(drone_sdf).getroot().findall(".//sensor")
    remaps, relay = [], []
    for sensor in sensors:
        topic = (sensor.findtext("topic") or "").strip()
        if prototype_imu and sensor.get("type") == "imu" and sensor.get("name") == "imu_sensor" and topic:
            raw_imu = "/athena/sim/raw_imu"
            remaps.extend(("-r", f"{topic}:={raw_imu}"))
            relay.extend(("--imu-input", raw_imu, "--imu-output", topic))
        if (sensor.get("type") == "thermal_camera" and topic == "/thermal_camera/image"
                and sensor.findtext("camera/image/format") == "L16"):
            relay.extend(("--thermal-input", topic))
    return remaps, relay


class Supervisor:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.log_dir = Path(args.log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.status_path = Path(args.status_file)
        self.children: dict[str, subprocess.Popen[bytes]] = {}
        self.logs: dict[str, object] = {}
        self.stop_requested = False
        self.px4_parameters = {
            "NAV_DLL_ACT": 0,
            "UXRCE_DDS_SYNCT": 0,
            **json.loads(args.px4_parameters),
        }
        self.phase = "preflight"
        self.readiness: dict[str, bool] = {
            "gazebo_world": False,
            "drone_entity": False,
            "ros_clock": False,
            "xrce_session": False,
            "px4_telemetry": False,
            "px4_startup": False,
        }
        self.readiness_details: dict[str, object] = {}
        self.observed_parameters: dict[str, int | float] = {}
        self._px4_log = LogFollower(self.log_dir / "px4.log")
        self._xrce_log = LogFollower(self.log_dir / "xrce_agent.log")
        # The runner sets GZ_SIM_RESOURCE_PATH for the bundled, drone, and world models.
        self.env = os.environ.copy()

    def _status(self, *, error: str | None = None) -> None:
        self.status_path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "phase": self.phase,
            "supervisor_pid": os.getpid(),
            "readiness": self.readiness,
            "readiness_details": self.readiness_details,
            "px4_parameters_requested": self.px4_parameters,
            "processes": {name: {"pid": proc.pid, "exit_code": proc.poll()} for name, proc in self.children.items()},
            "error": error,
        }
        temporary = self.status_path.with_name(self.status_path.name + ".tmp")
        temporary.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        temporary.replace(self.status_path)

    def _start(self, name: str, command: list[str], env: dict[str, str], *, px4: bool = False) -> subprocess.Popen[bytes]:
        log = (self.log_dir / f"{name}.log").open("ab", buffering=0)
        self.logs[name] = log
        process = subprocess.Popen(
            command,
            env=env,
            cwd=env.get("PX4_AUTOPILOT_DIR") if px4 else None,
            stdout=log,
            stderr=subprocess.STDOUT,
            stdin=subprocess.PIPE if px4 else subprocess.DEVNULL,
            start_new_session=True,
        )
        self.children[name] = process
        self._status()
        return process

    def _check_children(self) -> None:
        if self.stop_requested:
            raise RuntimeError("Bringup was stopped.")
        for name, child in self.children.items():
            if child.poll() is not None:
                raise RuntimeError(f"{name} exited with code {child.returncode}.")

    def _wait(self, label: str, probe, *, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        detail = ""
        while time.monotonic() < deadline:
            self._check_children()
            try:
                ready, detail = probe()
            except (OSError, subprocess.TimeoutExpired) as exc:
                ready, detail = False, f"{type(exc).__name__}: {exc}"
            if ready:
                self.readiness[label] = True
                self._status()
                return
            time.sleep(0.5)
        raise TimeoutError(f"{label} was not ready: {detail[-500:]}")

    def _world_probe(self) -> tuple[bool, str]:
        services = _run(["gz", "service", "-l"], self.env, timeout=4)
        required = {"/world/environment/create", "/world/environment/scene/graph"}
        if services.returncode or not required.issubset(set(services.stdout.splitlines())):
            return False, (services.stderr or services.stdout)[-500:]
        clock = _run(["gz", "topic", "-e", "-t", "/clock", "-n", "1"], self.env, timeout=4)
        return clock.returncode == 0 and bool(clock.stdout.strip()), (clock.stderr or clock.stdout)[-500:]

    def _spawn(self) -> None:
        x, y, z, w = _quaternion(self.args.spawn_yaw)
        request = (
            f"sdf_filename: {json.dumps(self.args.drone_sdf)} name: \"drone\" "
            f"pose: {{ position: {{ x: {self.args.spawn_x}, y: {self.args.spawn_y}, z: {self.args.spawn_z} }} "
            f"orientation: {{ x: {x}, y: {y}, z: {z}, w: {w} }} }}"
        )
        response = _run(
            ["gz", "service", "-s", "/world/environment/create", "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean", "--timeout", "10000", "--req", request],
            self.env,
            timeout=12,
        )
        (self.log_dir / "spawn.log").write_text(response.stdout + response.stderr, encoding="utf-8")
        if response.returncode or re.search(r"\bdata\s*:\s*true\b", response.stdout, re.IGNORECASE) is None:
            raise RuntimeError("Gazebo rejected the drone spawn request; see spawn.log.")

    def _entity_probe(self) -> tuple[bool, str]:
        response = _run(
            ["gz", "service", "-s", "/world/environment/scene/graph", "--reqtype", "gz.msgs.Empty", "--reptype", "gz.msgs.StringMsg", "--timeout", "4000", "--req", ""],
            self.env,
            timeout=5,
        )
        value = response.stdout.replace(r'\"', '"').replace(r"\n", "\n")
        found = re.search(r'\bdrone \(\d+\)', value) is not None
        return response.returncode == 0 and found, (response.stderr or response.stdout)[-500:]

    def _read_logs(self) -> None:
        """Read process readiness and explicit parameter readbacks from new log lines."""

        if any("session established" in line for line in self._xrce_log.new_lines()):
            self.readiness["xrce_session"] = True
        for line in self._px4_log.new_lines():
            if "Startup script returned successfully" in line:
                self.readiness["px4_startup"] = True
            for name in self.px4_parameters:
                value = logged_parameter(line, name)
                if value is not None:
                    self.observed_parameters[name] = value

    def _parameters_probe(self) -> tuple[bool, str]:
        self._read_logs()
        self.readiness_details["px4_parameters_observed"] = dict(self.observed_parameters)
        differences = []
        for name, requested in self.px4_parameters.items():
            observed = self.observed_parameters.get(name)
            # The PX4 console rounds float parameters to four decimal places.
            tolerance = 0 if isinstance(requested, int) else 0.0000501
            if observed is None:
                differences.append(f"{name} requested {requested}, no readback")
            elif not math.isclose(requested, observed, rel_tol=0, abs_tol=tolerance):
                differences.append(f"{name} requested {requested}, observed {observed}")
        self.readiness_details["px4_parameter_differences"] = differences
        return not differences, ", ".join(differences)

    def _ros_probe(self) -> tuple[bool, str]:
        response = _run(["ros2", "topic", "list", "--no-daemon"], self.env, timeout=5)
        topics = set(response.stdout.splitlines())
        if response.returncode:
            return False, (response.stderr or response.stdout)[-500:]
        if "/clock" in topics and not self.readiness["ros_clock"]:
            sample = _run(
                ["ros2", "topic", "echo", "/clock", "rosgraph_msgs/msg/Clock", "--once", "--no-daemon", "--timeout", "3"],
                self.env,
                timeout=5,
            )
            self.readiness["ros_clock"] = sample.returncode == 0 and bool(sample.stdout.strip())
        self._read_logs()
        status = next((topic for topic in topics if topic.startswith("/fmu/out/vehicle_status")), None)
        publisher_count = 0
        if status and self.readiness["xrce_session"]:
            info = _run(["ros2", "topic", "info", "--verbose", "--no-daemon", status], self.env, timeout=5)
            match = re.search(r"Publisher count:\s*(\d+)", info.stdout)
            if info.returncode == 0 and match:
                publisher_count = int(match.group(1))
        self.readiness_details = {
            "px4_vehicle_status_topic": status,
            "px4_vehicle_status_publishers": publisher_count,
            "px4_parameters_observed": dict(self.observed_parameters),
        }
        self.readiness["px4_telemetry"] = publisher_count > 0
        self._status()
        ready = all(self.readiness.values())
        return ready, (
            f"clock_sample={self.readiness['ros_clock']}, xrce_session={self.readiness['xrce_session']}, "
            f"px4_startup={self.readiness['px4_startup']}, "
            f"px4_topic={status or '<missing>'}, publishers={publisher_count}"
        )

    def run(self) -> None:
        self._status()
        self.phase = "gazebo_world"
        self._start("gazebo", ["gz", "sim", "-r", "-s", self.args.world_sdf], self.env)
        self._wait("gazebo_world", self._world_probe, seconds=90)
        self.phase = "drone_entity"
        self._status()
        self._spawn()
        self._wait("drone_entity", self._entity_probe, seconds=20)
        self.phase = "px4_ros"
        self._status()
        self._start("xrce_agent", ["MicroXRCEAgent", "udp4", "-p", "8888"], self.env)
        px4_env = self.env.copy()
        px4_root = px4_env.get("PX4_AUTOPILOT_DIR", "/opt/PX4-Autopilot")
        px4_env["PX4_AUTOPILOT_DIR"] = px4_root
        px4_env.update(
            {
                "PX4_SYS_AUTOSTART": "4001",
                "PX4_GZ_STANDALONE": "1",
                "PX4_GZ_MODEL_NAME": "drone",
                "PX4_UXRCE_DDS_PORT": "8888",
                **{f"PX4_PARAM_{name}": str(value) for name, value in self.px4_parameters.items()},
            }
        )
        px4_build = Path(px4_root) / "build/px4_sitl_default"
        px4_working = self.log_dir.parent / "px4_rootfs"
        px4_working.mkdir()
        # PX4 creates runtime links and logs in its working directory. The
        # pinned image source tree is root-owned, so each run needs its own.
        px4 = self._start(
            "px4",
            [str(px4_build / "bin/px4"), "-w", str(px4_working), str(px4_build / "etc")],
            px4_env,
            px4=True,
        )
        drone_sdf = Path(self.args.drone_sdf)
        bridges = _sensor_bridges(drone_sdf)
        remaps, relay = _sensor_relay_arguments(drone_sdf, self.args.prototype_imu == "true")
        bridge_command = ["ros2", "run", "ros_gz_bridge", "parameter_bridge", *bridges]
        if remaps:
            bridge_command.extend(("--ros-args", *remaps))
        self._start("ros_gz_bridge", bridge_command, self.env)
        self._wait("px4_telemetry", self._ros_probe, seconds=110)
        if relay:
            self._start("prototype_sensor_relay", ["ros2", "run", "sim_bringup", "sensor_relay", *relay], self.env)
        # PX4 skips a write when the requested value equals the current default.
        # Apply the values again after the airframe has set its own defaults.
        self.phase = "px4_parameters"
        if px4.stdin is None:
            raise RuntimeError("PX4 console is unavailable for parameter verification.")
        commands = "".join(f"param set {name} {value}\nparam show {name}\n"
                           for name, value in self.px4_parameters.items())
        px4.stdin.write(commands.encode())
        px4.stdin.flush()
        self._wait("px4_parameters", self._parameters_probe, seconds=10)
        self.phase = "ready"
        self._status()
        while not self.stop_requested:
            self._check_children()
            time.sleep(0.25)

    def cleanup(self) -> None:
        children = list(reversed(self.children.values()))
        # Signal every group first, so the children stop in parallel.
        for signal_number, wait_seconds in ((signal.SIGTERM, 3), (signal.SIGKILL, 2)):
            running = [child for child in children if child.poll() is None]
            for child in running:
                try:
                    os.killpg(child.pid, signal_number)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + wait_seconds
            for child in running:
                try:
                    child.wait(timeout=max(0.0, deadline - time.monotonic()))
                except subprocess.TimeoutExpired:
                    pass
        for child in children:
            if child.stdin is not None:
                child.stdin.close()
        for stream in self.logs.values():
            stream.close()


def main() -> None:
    parser = argparse.ArgumentParser()
    for field in ("world_sdf", "drone_sdf", "log_dir", "status_file"):
        parser.add_argument("--" + field.replace("_", "-"), required=True)
    for field in ("spawn_x", "spawn_y", "spawn_z", "spawn_yaw"):
        parser.add_argument("--" + field.replace("_", "-"), type=float, required=True)
    parser.add_argument("--px4-parameters", default="{}")
    parser.add_argument("--prototype-imu", choices=("true", "false"), default="false")
    args, _ = parser.parse_known_args()
    supervisor = Supervisor(args)

    def stop(_signum, _frame) -> None:
        supervisor.stop_requested = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    try:
        supervisor.run()
    except Exception as exc:  # Report the observed failed phase before cleanup.
        supervisor._status(error=f"{type(exc).__name__}: {exc}")
        raise
    finally:
        supervisor.cleanup()


if __name__ == "__main__":
    main()
