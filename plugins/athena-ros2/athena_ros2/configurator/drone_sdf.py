"""Generate a standalone Gazebo SDF model from a drone sensor manifest.

The frontend uses glTF coordinates (X forward, Y up, Z lateral), while SDF
uses X forward, Y left, and Z up.  This module keeps that conversion in one
place and keeps airframe templates separate from generated files.
"""

from __future__ import annotations

import copy
import math
import os
import re
import tempfile
import xml.etree.ElementTree as ET
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

from athena_ros2.paths import PLUGIN_ROOT

BASE_TEMPLATE_PATH = PLUGIN_ROOT / "models/x500_base/model.sdf"
MOTOR_TEMPLATE_PATH = Path(__file__).with_name("templates") / "x500/model.sdf"
DEV_TEMPLATE_PATH = PLUGIN_ROOT / "models/dev_drone/model.sdf"
CONTACT_SENSOR_TOPIC = "/drone/contact"
# PX4 1.16 subscribes to these exact paths for the configured environment/drone.
PX4_SENSOR_TOPIC_SUFFIXES = {
    "imu": "sensor/imu_sensor/imu",
    "magnetometer": "sensor/magnetometer_sensor/magnetometer",
    "barometer": "sensor/air_pressure_sensor/air_pressure",
    "gps": "sensor/navsat_sensor/navsat",
}
PX4_SENSOR_TOPICS = {
    sensor_id: f"/world/environment/model/drone/link/base_link/{suffix}"
    for sensor_id, suffix in PX4_SENSOR_TOPIC_SUFFIXES.items()
}

# The X500 GLB is grounded at the model's landing plane.  x500_base's link
# frame is 0.24 m above that plane.
DEFAULT_MODEL_Z_OFFSET = 0.24

DEFAULT_SENSOR_UPDATE_RATES: dict[str, float] = {
    "imu": 250.0,
    "magnetometer": 100.0,
    "barometer": 50.0,
    "gps": 30.0,
    "rgb-camera": 20.0,
    "thermal-camera": 8.7,
    "lidar": 10.0,
    "altimeter": 30.0,
    "rangefinder": 30.0,
    "radar_front": 30.0,
    "radar_top": 30.0,
    "radar_left": 30.0,
    "radar_right": 30.0,
}

OV9281_INTRINSICS = (301.1320792357125, 300.4032088676697, 308.80030402287156, 197.946785362486)
OV9281_DISTORTION = {"k1": -0.2465683499006197, "k2": 0.03943702001893528, "k3": 0.0,
                     "p1": 0.001622022619431492, "p2": -0.002320512001241594}
OV9281_FOV_DEG = 93.48  # Rectilinear FOV from the deployed 640 px calibration, before distortion.
DEFAULT_CAMERA_CONFIGURATION: dict[str, Any] = {
    "update_rate_hz": DEFAULT_SENSOR_UPDATE_RATES["rgb-camera"],
    "image_format": "L8",
    "horizontal_fov_deg": OV9281_FOV_DEG,
    "resolution": {"width": 640, "height": 400},
    "near_clip_m": 0.1,
    "far_clip_m": 100.0,
}
DEFAULT_THERMAL_CONFIGURATION: dict[str, Any] = {
    **DEFAULT_CAMERA_CONFIGURATION,
    "update_rate_hz": DEFAULT_SENSOR_UPDATE_RATES["thermal-camera"],
    "image_format": "L16",
    "horizontal_fov_deg": 57.0,
    "resolution": {"width": 160, "height": 120},
}
DEFAULT_LIDAR_CONFIGURATION: dict[str, Any] = {
    "update_rate_hz": 10.0,
    "horizontal_fov_deg": 360.0,
    "vertical_fov_deg": 0.0,
    "horizontal_samples": 640,
    "vertical_samples": 1,
    "min_range_m": 0.1,
    "max_range_m": 10.0,
    "range_resolution_m": 0.01,
}
DEFAULT_RANGE_CONFIGURATION: dict[str, Any] = {
    "update_rate_hz": 30.0,
    "min_range_m": 0.1,
    "max_range_m": 10.0,
    "range_resolution_m": 0.01,
}
DEFAULT_RADAR_CONFIGURATION: dict[str, Any] = {
    "update_rate_hz": 30.0,
    "min_range_m": 0.1,
    "max_range_m": 10.0,
    "horizontal_fov_deg": 120.0,
    "vertical_fov_deg": 30.0,
    "range_resolution_m": 0.01,
    "angular_resolution_deg": 1.0,
}

SENSOR_TOPIC_SUFFIXES: dict[str, str] = {
    "imu": "imu",
    "magnetometer": "magnetometer",
    "air_pressure": "air_pressure",
    "navsat": "navsat",
    "camera": "image",
    "thermal_camera": "image",
    "lidar": "scan",
    "ray": "scan",
}


class DroneSDFError(RuntimeError):
    """Raised when the configured SDF cannot be generated."""


def _number(value: Any) -> float:
    """Convert a frontend number to a float, preserving useful errors."""

    return float(value)


def _integer(value: Any) -> int:
    """Convert a frontend integer-like value to an integer."""

    converted = int(value)
    return converted


def _format_number(value: Any) -> str:
    """Format numeric XML values compactly and deterministically."""

    number = _number(value)
    if number == 0:
        return "0"
    return format(number, ".12g")


def _set_child(parent: ET.Element, tag: str, value: Any, *, index: int | None = None) -> ET.Element:
    """Set one child element, inserting it when it is not already present."""

    child = parent.find(tag)
    if child is None:
        child = ET.Element(tag)
        if index is None:
            parent.append(child)
        else:
            parent.insert(index, child)
    child.text = str(value)
    return child


def _set_pose(parent: ET.Element, pose: str) -> None:
    """Set a pose as the first child, matching normal SDF layout."""

    _set_child(parent, "pose", pose, index=0)


def _merge_configuration(
    sensor: Mapping[str, Any],
    defaults: Mapping[str, Any],
) -> dict[str, Any]:
    """Merge a shallow frontend configuration with nested camera defaults."""

    configuration = sensor.get("configuration") or {}
    merged = copy.deepcopy(dict(defaults))
    merged.update(configuration)
    if "resolution" in defaults:
        resolution = dict(defaults["resolution"])
        resolution.update(configuration.get("resolution") or {})
        merged["resolution"] = resolution
    return merged


def _gltf_rotation_matrix(rotation: Sequence[Any]) -> list[list[float]]:
    """Return Three.js-compatible XYZ Euler rotation matrix."""

    x, y, z = (_number(value) for value in rotation)
    sx, cx = math.sin(x), math.cos(x)
    sy, cy = math.sin(y), math.cos(y)
    sz, cz = math.sin(z), math.cos(z)
    return [
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ]


def _matmul(left: list[list[float]], right: list[list[float]]) -> list[list[float]]:
    return [
        [sum(left[row][index] * right[index][column] for index in range(3)) for column in range(3)]
        for row in range(3)
    ]


def _transpose(matrix: list[list[float]]) -> list[list[float]]:
    return [[matrix[column][row] for column in range(3)] for row in range(3)]


def _sdf_rotation(rotation: Sequence[Any]) -> tuple[float, float, float]:
    """Convert glTF XYZ Euler angles into SDF XYZ Euler angles."""

    # SDF -> glTF maps (x, y, z) to (x, z, -y).
    axis = [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, -1.0, 0.0],
    ]
    sdf_matrix = _matmul(
        _matmul(_transpose(axis), _gltf_rotation_matrix(rotation)),
        axis,
    )

    pitch = math.asin(max(-1.0, min(1.0, -sdf_matrix[2][0])))
    cosine = math.cos(pitch)
    if abs(cosine) > 1e-8:
        roll = math.atan2(sdf_matrix[2][1], sdf_matrix[2][2])
        yaw = math.atan2(sdf_matrix[1][0], sdf_matrix[0][0])
    else:
        # At gimbal lock, keep roll deterministic and preserve the visible
        # orientation through the remaining yaw angle.
        roll = 0.0
        yaw = math.atan2(-sdf_matrix[0][1], sdf_matrix[1][1])
    return roll, pitch, yaw


def _model_z_offset(model: ET.Element) -> float:
    """Read the model pose's SDF Z offset, falling back to the X500 default."""

    pose = model.findtext("pose")
    if not pose:
        return DEFAULT_MODEL_Z_OFFSET
    values = pose.split()
    if len(values) < 3:
        return DEFAULT_MODEL_Z_OFFSET
    return _number(values[2])


def _sensor_pose(sensor: Mapping[str, Any], model_z_offset: float) -> str:
    """Convert a frontend sensor transform into a base_link SDF pose."""

    position = sensor.get("position", {})
    rotation = sensor.get("rotation", {})
    gltf_position = [_number(position[axis]) for axis in ("x", "y", "z")]
    gltf_rotation = [_number(rotation[axis]) for axis in ("x", "y", "z")]
    sdf_position = (gltf_position[0], -gltf_position[2], gltf_position[1] - model_z_offset)
    sdf_rotation = _sdf_rotation(gltf_rotation)
    return " ".join(_format_number(value) for value in (*sdf_position, *sdf_rotation))


def _sensor_update_rate(sensor: Mapping[str, Any], sensor_id: str) -> Any:
    """Return a configured rate or the standard rate for this sensor ID."""

    configuration = sensor.get("configuration") or {}
    return configuration.get("update_rate_hz", DEFAULT_SENSOR_UPDATE_RATES.get(sensor_id, 30.0))


def _new_sensor(
    sensor_id: str,
    sensor_type: str,
    pose: str,
    update_rate: Any,
) -> ET.Element:
    sensor = ET.Element("sensor", {"name": f"{sensor_id}_sensor", "type": sensor_type})
    _set_pose(sensor, pose)
    _set_child(sensor, "gz_frame_id", "base_link")
    _set_child(sensor, "always_on", "1")
    _set_child(sensor, "update_rate", _format_number(update_rate))
    _ensure_sensor_topic(sensor, sensor_id)
    return sensor


def _add_contact_sensors(model: ET.Element) -> None:
    """Add contact reporting for every collision shape in the drone model.

    SDF contact sensors are bound to one collision on their parent link, so
    each collision gets its own sensor. They share a topic to provide one
    stream for detecting contact anywhere on the drone.
    """

    for link in model.findall("link"):
        link_name = link.get("name", "link")
        for collision in link.findall("collision"):
            collision_name = collision.get("name")
            if not collision_name:
                continue

            sensor_name = re.sub(
                r"[^A-Za-z0-9_]",
                "_",
                f"{link_name}_{collision_name}_contact_sensor",
            ).strip("_")
            sensor = ET.SubElement(
                link,
                "sensor",
                {"name": sensor_name, "type": "contact"},
            )
            _set_child(sensor, "always_on", "1")
            _set_child(sensor, "topic", CONTACT_SENSOR_TOPIC)
            contact = ET.SubElement(sensor, "contact")
            _set_child(contact, "collision", collision_name)
            _set_child(contact, "topic", CONTACT_SENSOR_TOPIC)


def _ensure_sensor_topic(sensor: ET.Element, sensor_id: str) -> None:
    """Set the PX4 Gazebo route or a stable topic for this sensor."""

    topic = sensor.find("topic")
    px4_topic = PX4_SENSOR_TOPICS.get(sensor_id)
    if px4_topic is not None:
        if topic is None:
            topic = ET.Element("topic")
            update_rate = sensor.find("update_rate")
            index = list(sensor).index(update_rate) + 1 if update_rate is not None else 0
            sensor.insert(index, topic)
        topic.text = px4_topic
        return

    if topic is not None and (topic.text or "").strip():
        return

    sensor_type = sensor.get("type", "sensor")
    safe_id = re.sub(r"[^A-Za-z0-9_]", "_", sensor_id).strip("_").lower()
    if not safe_id or safe_id[0].isdigit():
        safe_id = f"sensor_{safe_id}"
    suffix = SENSOR_TOPIC_SUFFIXES.get(sensor_type, sensor_type)
    if topic is None:
        topic = ET.Element("topic")
        update_rate = sensor.find("update_rate")
        index = list(sensor).index(update_rate) + 1 if update_rate is not None else 0
        sensor.insert(index, topic)
    topic.text = f"/{safe_id}/{suffix}"


def _find_template_sensor(model: ET.Element, name: str) -> ET.Element:
    sensor = model.find(f".//sensor[@name='{name}']")
    if sensor is None:
        raise DroneSDFError(f"template sensor {name!r} was not found")
    return sensor


def _clone_template_sensor(
    model: ET.Element,
    sensor_id: str,
    template_name: str,
    pose: str,
    update_rate: Any,
    *,
    keep_name: bool = False,
) -> ET.Element:
    sensor = copy.deepcopy(_find_template_sensor(model, template_name))
    if not keep_name:
        sensor.set("name", f"{sensor_id}_sensor")
    _set_pose(sensor, pose)
    _set_child(sensor, "update_rate", _format_number(update_rate))
    _ensure_sensor_topic(sensor, sensor_id)
    return sensor


def _add_camera_sensor(
    sensor_id: str,
    sensor_type: str,
    pose: str,
    configuration: Mapping[str, Any],
    *,
    dev_drone: bool = False,
) -> ET.Element:
    sensor = _new_sensor(sensor_id, sensor_type, pose, configuration["update_rate_hz"])
    camera = ET.SubElement(sensor, "camera")
    image = ET.SubElement(camera, "image")
    clip = ET.SubElement(camera, "clip")
    if dev_drone:
        _set_child(sensor, "gz_frame_id", "base_link")

    field_of_view = _number(configuration["horizontal_fov_deg"])
    resolution = configuration["resolution"]
    width, height = _integer(resolution["width"]), _integer(resolution["height"])
    if not 0 < field_of_view < 180 or min(width, height) <= 0:
        raise DroneSDFError("Camera horizontal FOV must be between 0 and 180 degrees and resolution must be positive.")
    _set_child(
        camera,
        "horizontal_fov",
        _format_number(math.radians(field_of_view)),
        index=0,
    )
    _set_child(image, "width", width)
    _set_child(image, "height", height)
    _set_child(image, "format", configuration["image_format"])
    _set_child(clip, "near", _format_number(configuration["near_clip_m"]))
    _set_child(clip, "far", _format_number(configuration["far_clip_m"]))
    if sensor_type == "camera":
        _set_child(camera, "camera_info_topic", "/rgb_camera/camera_info")
        _set_child(image, "anti_aliasing", "0")
        fx, fy, cx, cy = OV9281_INTRINSICS
        zoom = math.tan(math.radians(OV9281_FOV_DEG / 2)) / math.tan(math.radians(field_of_view / 2))
        intrinsics = ET.SubElement(ET.SubElement(camera, "lens"), "intrinsics")
        values = {"fx": fx * width / 640 * zoom, "fy": fy * height / 400 * zoom,
                  "cx": cx * width / 640, "cy": cy * height / 400, "s": 0}
        for field, value in values.items():
            _set_child(intrinsics, field, _format_number(value))
        distortion = ET.SubElement(camera, "distortion")
        for field, value in OV9281_DISTORTION.items():
            _set_child(distortion, field, _format_number(value))
        _set_child(distortion, "center", f"{cx / 640:.12g} {cy / 400:.12g}")
    return sensor


def _add_lidar_sensor(
    sensor_id: str,
    pose: str,
    configuration: Mapping[str, Any],
) -> ET.Element:
    sensor = _new_sensor(sensor_id, "lidar", pose, configuration["update_rate_hz"])
    lidar = ET.SubElement(sensor, "lidar")
    scan = ET.SubElement(lidar, "scan")
    horizontal = ET.SubElement(scan, "horizontal")
    vertical = ET.SubElement(scan, "vertical")
    horizontal_fov = math.radians(_number(configuration["horizontal_fov_deg"]))
    vertical_fov = math.radians(_number(configuration["vertical_fov_deg"]))
    _set_child(horizontal, "samples", _integer(configuration["horizontal_samples"]))
    _set_child(horizontal, "resolution", "1")
    _set_child(horizontal, "min_angle", _format_number(-horizontal_fov / 2))
    _set_child(horizontal, "max_angle", _format_number(horizontal_fov / 2))
    _set_child(vertical, "samples", _integer(configuration["vertical_samples"]))
    _set_child(vertical, "resolution", "1")
    _set_child(vertical, "min_angle", _format_number(-vertical_fov / 2))
    _set_child(vertical, "max_angle", _format_number(vertical_fov / 2))
    _add_range(lidar, configuration)
    return sensor


def _add_range(parent: ET.Element, configuration: Mapping[str, Any]) -> None:
    range_element = ET.SubElement(parent, "range")
    _set_child(range_element, "min", _format_number(configuration["min_range_m"]))
    _set_child(range_element, "max", _format_number(configuration["max_range_m"]))
    _set_child(range_element, "resolution", _format_number(configuration["range_resolution_m"]))


def _add_ray_sensor(
    sensor_id: str,
    pose: str,
    configuration: Mapping[str, Any],
    *,
    radar: bool,
) -> ET.Element:
    sensor = _new_sensor(sensor_id, "ray", pose, configuration["update_rate_hz"])
    ray = ET.SubElement(sensor, "ray")
    scan = ET.SubElement(ray, "scan")
    horizontal = ET.SubElement(scan, "horizontal")
    horizontal_fov = math.radians(_number(configuration.get("horizontal_fov_deg", 0.0)))
    _set_child(horizontal, "samples", _ray_samples(configuration, "horizontal_fov_deg"))
    _set_child(horizontal, "resolution", "1")
    _set_child(horizontal, "min_angle", _format_number(-horizontal_fov / 2))
    _set_child(horizontal, "max_angle", _format_number(horizontal_fov / 2))

    if radar:
        vertical = ET.SubElement(scan, "vertical")
        vertical_fov = math.radians(_number(configuration["vertical_fov_deg"]))
        _set_child(vertical, "samples", _ray_samples(configuration, "vertical_fov_deg"))
        _set_child(vertical, "resolution", "1")
        _set_child(vertical, "min_angle", _format_number(-vertical_fov / 2))
        _set_child(vertical, "max_angle", _format_number(vertical_fov / 2))

    _add_range(ray, configuration)
    return sensor


def _ray_samples(configuration: Mapping[str, Any], fov_key: str) -> int:
    fov = max(0.0, _number(configuration.get(fov_key, 0.0)))
    angular_resolution = max(
        _number(configuration.get("angular_resolution_deg", 1.0)),
        1e-9,
    )
    return max(1, math.ceil(fov / angular_resolution))


def _sensor_element(
    model: ET.Element,
    sensor: Mapping[str, Any],
    model_z_offset: float,
    *,
    dev_drone: bool,
) -> ET.Element:
    """Create one SDF sensor from one frontend sensor entry."""

    sensor_id = str(sensor["id"])
    pose = _sensor_pose(sensor, model_z_offset)
    update_rate = _sensor_update_rate(sensor, sensor_id)

    template_name = {
        "imu": "imu_sensor",
        "magnetometer": "magnetometer_sensor",
        "barometer": "air_pressure_sensor",
        "gps": "navsat_sensor",
    }.get(sensor_id)
    if template_name is not None:
        # The simulation reuses a NavSat sensor only under its template name;
        # any other name makes it add a second GPS publisher on the same topic.
        return _clone_template_sensor(
            model,
            sensor_id,
            template_name,
            pose,
            update_rate,
            keep_name=dev_drone or sensor_id == "gps",
        )
    if sensor_id == "rgb-camera":
        defaults = DEFAULT_CAMERA_CONFIGURATION
        if dev_drone:
            defaults = {**defaults, "near_clip_m": 0.05}
        return _add_camera_sensor(
            sensor_id,
            "camera",
            pose,
            _merge_configuration(sensor, defaults),
            dev_drone=dev_drone,
        )
    if sensor_id == "thermal-camera":
        return _add_camera_sensor(
            sensor_id,
            "thermal_camera",
            pose,
            _merge_configuration(sensor, DEFAULT_THERMAL_CONFIGURATION),
            dev_drone=dev_drone,
        )
    if sensor_id == "lidar":
        return _add_lidar_sensor(
            sensor_id,
            pose,
            _merge_configuration(sensor, DEFAULT_LIDAR_CONFIGURATION),
        )
    if sensor_id in {"altimeter", "rangefinder"}:
        return _add_ray_sensor(
            sensor_id,
            pose,
            _merge_configuration(sensor, DEFAULT_RANGE_CONFIGURATION),
            radar=False,
        )
    if sensor_id.startswith("radar"):
        return _add_ray_sensor(
            sensor_id,
            pose,
            _merge_configuration(sensor, DEFAULT_RADAR_CONFIGURATION),
            radar=True,
        )
    raise DroneSDFError(f"unsupported frontend sensor: {sensor_id}")


def _drone_model(configuration: Mapping[str, Any]) -> str:
    model = configuration.get("model", "x500")
    if model not in ("x500", "dev_drone"):
        raise DroneSDFError(f"unsupported drone model: {model!r}")
    return model


def build_drone_sdf(
    configuration: Mapping[str, Any],
    *,
    base_template: Path | None = None,
    motor_template: Path = MOTOR_TEMPLATE_PATH,
) -> ET.ElementTree:
    """Build a standalone SDF document without writing it to disk."""

    dev_drone = _drone_model(configuration) == "dev_drone"
    base_template = base_template or (DEV_TEMPLATE_PATH if dev_drone else BASE_TEMPLATE_PATH)
    base_root = ET.parse(base_template).getroot()
    model = base_root.find("model")
    if model is None:
        raise DroneSDFError("Drone template must contain a top-level model")

    model.set("name", "drone")
    template_model = copy.deepcopy(model)
    model_z_offset = _model_z_offset(model)
    base_link = model.find("link[@name='base_link']")
    if base_link is None:
        raise DroneSDFError("Drone template does not contain base_link")

    for link in model.findall("link"):
        for sensor in list(link.findall("sensor")):
            if not dev_drone or sensor.get("type") != "contact":
                link.remove(sensor)

    for sensor in configuration.get("sensors", []):
        base_link.append(
            _sensor_element(template_model, sensor, model_z_offset, dev_drone=dev_drone)
        )

    if dev_drone:
        return ET.ElementTree(base_root)

    _add_contact_sensors(model)

    motor_model = ET.parse(motor_template).find("model")
    if motor_model is None:
        raise DroneSDFError("X500 motor template must contain a top-level model")
    for plugin in motor_model.findall("plugin"):
        # The simulation image builds PX4 SITL but does not build this optional
        # Gazebo fault-injection plugin, so copying it leaves an unloadable SDF entry.
        if plugin.get("filename") == "MotorFailurePlugin":
            continue
        model.append(copy.deepcopy(plugin))

    return ET.ElementTree(base_root)


def write_drone_sdf(
    configuration: Mapping[str, Any],
    *,
    output_path: Path,
    base_template: Path | None = None,
    motor_template: Path = MOTOR_TEMPLATE_PATH,
) -> Path:
    """Build and atomically write the configured SDF model."""

    output_path = Path(output_path)
    tree = build_drone_sdf(
        configuration,
        base_template=base_template,
        motor_template=motor_template,
    )
    ET.indent(tree, space="  ")
    output_path.parent.mkdir(parents=True, exist_ok=True)

    file_descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{output_path.name}.",
        suffix=".tmp",
        dir=output_path.parent,
    )
    os.close(file_descriptor)
    temporary_path = Path(temporary_name)
    try:
        tree.write(temporary_path, encoding="utf-8", xml_declaration=True)
        with temporary_path.open("ab") as stream:
            stream.write(b"\n")
        os.replace(temporary_path, output_path)
    finally:
        temporary_path.unlink(missing_ok=True)
    return output_path
