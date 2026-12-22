"""Generate a Gazebo world from the environment configurator manifest.

The browser uses Three.js coordinates (X right, Y up, Z depth).  The
manifest stores only horizontal object positions as ``x`` and ``y`` so that
the generated SDF can use its conventional X/Y ground plane directly.
"""

from __future__ import annotations

import math
import os
import tempfile
import xml.etree.ElementTree as ET
from collections.abc import Mapping, Sequence
from pathlib import Path
from typing import Any

from .sdf_sensor_helpers import (
    SENSORS_SYSTEM_PLUGIN_FILENAME,
    SENSORS_SYSTEM_PLUGIN_NAME,
    SENSORS_SYSTEM_RENDER_ENGINE,
    requires_sensors_system,
)

PX4_SPHERICAL_COORDINATES = {
    "surface_model": "EARTH_WGS84",
    "world_frame_orientation": "ENU",
    "latitude_deg": 47.397971057728974,
    "longitude_deg": 8.546163739800146,
    "elevation": 0.0,
}

WALL_THICKNESS_M = 0.5
PILLAR_CLEARANCE_M = 0.001

ENVIRONMENT_SPECS: dict[str, dict[str, Any]] = {
    "basement": {
        "length_m": 30.0,
        "width_m": 2.5,
        "height_m": 3.5,
        "texture_uri": "model://basement_wall/basement_wall.jpg",
        "floor_texture_uri": "model://floor/floor_texture.jpg",
        "interior_light_positions": (
            (-12.5, 0.0),
            (-7.5, 0.0),
            (-2.5, 0.0),
            (2.5, 0.0),
            (7.5, 0.0),
            (12.5, 0.0),
        ),
    },
    "tripleA": {
        "length_m": 34.0,
        "width_m": 15.5,
        "height_m": 10.8,
        "texture_uri": "model://brick_box_3x1x3/materials/textures/simple_box.png",
        "floor_texture_uri": "model://floor/floor_texture.jpg",
        "interior_light_positions": tuple(
            (x, y)
            for y in (-5.0, 0.0, 5.0)
            for x in (-12.75, -4.25, 4.25, 12.75)
        ),
    },
}

OBJECT_MODEL_URIS = {
    "cardboard_box": "model://cardboard_box",
    "table": "model://Table",
    "chair": "model://Office Chair",
}

FURNITURE_FOOTPRINTS_M = {
    "cardboard_box": (0.60, 0.50),
    "table": (1.70, 1.00),
    "chair": (1.00, 1.00),
}


class EnvironmentSDFError(ValueError):
    """Raised when an environment manifest cannot be represented safely."""


def _number(value: Any, label: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise EnvironmentSDFError(f"{label} must be a number.") from exc
    if not math.isfinite(number):
        raise EnvironmentSDFError(f"{label} must be finite.")
    return number


def _positive(value: Any, label: str) -> float:
    number = _number(value, label)
    if number <= 0:
        raise EnvironmentSDFError(f"{label} must be greater than zero.")
    return number


def _integer(value: Any, label: str) -> int:
    number = _number(value, label)
    if not number.is_integer() or number < 0:
        raise EnvironmentSDFError(f"{label} must be a non-negative integer.")
    return int(number)


def _format_number(value: Any) -> str:
    number = _number(value, "SDF value")
    if number == 0:
        return "0"
    return format(number, ".12g")


def _set_child(parent: ET.Element, tag: str, value: Any) -> ET.Element:
    child = ET.SubElement(parent, tag)
    child.text = str(value)
    return child


def _set_pose(parent: ET.Element, values: Sequence[Any]) -> None:
    _set_child(parent, "pose", " ".join(_format_number(value) for value in values))


def _material(parent: ET.Element, texture_uri: str | None = None, *, white: bool = False) -> None:
    material = ET.SubElement(parent, "material")
    _set_child(material, "ambient", "1 1 1 1")
    _set_child(material, "diffuse", "1 1 1 1")
    if white:
        _set_child(material, "specular", "0.25 0.25 0.25 1")
    if texture_uri:
        pbr = ET.SubElement(material, "pbr")
        metal = ET.SubElement(pbr, "metal")
        _set_child(metal, "albedo_map", texture_uri)


def _box_geometry(parent: ET.Element, size: Sequence[float]) -> None:
    geometry = ET.SubElement(parent, "geometry")
    box = ET.SubElement(geometry, "box")
    _set_child(box, "size", " ".join(_format_number(value) for value in size))


def _cylinder_geometry(parent: ET.Element, radius: float, length: float) -> None:
    geometry = ET.SubElement(parent, "geometry")
    cylinder = ET.SubElement(geometry, "cylinder")
    _set_child(cylinder, "radius", _format_number(radius))
    _set_child(cylinder, "length", _format_number(length))


def _room_link(
    wall_texture_uri: str,
    floor_texture_uri: str,
    length: float,
    width: float,
    height: float,
) -> ET.Element:
    link = ET.Element("link", {"name": "room_link"})
    thickness = WALL_THICKNESS_M
    elements = [
        ("floor", (length + 2 * thickness, width + 2 * thickness, thickness), (0, 0, -thickness / 2)),
        ("ceiling", (length + 2 * thickness, width + 2 * thickness, thickness), (0, 0, height + thickness / 2)),
        ("wall_x_min", (thickness, width, height), (-length / 2 - thickness / 2, 0, height / 2)),
        ("wall_x_max", (thickness, width, height), (length / 2 + thickness / 2, 0, height / 2)),
        ("wall_y_min", (length + 2 * thickness, thickness, height), (0, -width / 2 - thickness / 2, height / 2)),
        ("wall_y_max", (length + 2 * thickness, thickness, height), (0, width / 2 + thickness / 2, height / 2)),
    ]
    for name, size, pose in elements:
        collision = ET.SubElement(link, "collision", {"name": f"{name}_collision"})
        _set_pose(collision, (*pose, 0, 0, 0))
        _box_geometry(collision, size)
        visual = ET.SubElement(link, "visual", {"name": f"{name}_visual"})
        _set_pose(visual, (*pose, 0, 0, 0))
        _box_geometry(visual, size)
        _material(visual, floor_texture_uri if name == "floor" else wall_texture_uri)
    return link


def _position(item: Mapping[str, Any], label: str) -> tuple[float, float]:
    raw_position = item.get("position")
    if not isinstance(raw_position, Mapping):
        raise EnvironmentSDFError(f"{label} must contain a position object.")
    return (
        _number(raw_position.get("x"), f"{label} x position"),
        _number(raw_position.get("y"), f"{label} y position"),
    )


def _yaw(item: Mapping[str, Any], label: str) -> float:
    return _number(item.get("yaw", 0), f"{label} yaw")


def _pillar_dimensions(pillars: Mapping[str, Any], room_height: float) -> tuple[str, float, float, float]:
    shape = pillars.get("shape")
    if shape not in {"circular", "square"}:
        raise EnvironmentSDFError("Pillar shape must be circular or square.")
    if shape == "circular":
        radius = _positive(pillars.get("radius_m"), "Pillar radius")
        return shape, radius, radius, room_height
    length = _positive(pillars.get("length_m"), "Pillar length")
    width = _positive(pillars.get("width_m"), "Pillar width")
    return shape, length, width, room_height


def _validate_pillars(
    pillars: Mapping[str, Any],
    *,
    length: float,
    width: float,
    height: float,
) -> tuple[list[tuple[float, float]], str, float, float, float]:
    count = _integer(pillars.get("count", 0), "Pillar count")
    raw_positions = pillars.get("positions", [])
    if not isinstance(raw_positions, Sequence) or isinstance(raw_positions, (str, bytes)):
        raise EnvironmentSDFError("Pillar positions must be a list.")
    if len(raw_positions) != count:
        raise EnvironmentSDFError("Pillar count must match the number of pillar positions.")

    shape, footprint_x, footprint_y, pillar_height = _pillar_dimensions(pillars, height)
    half_x = footprint_x if shape == "circular" else footprint_x / 2
    half_y = footprint_y if shape == "circular" else footprint_y / 2
    if 2 * half_x > length or 2 * half_y > width:
        raise EnvironmentSDFError("The pillar footprint is larger than the room.")

    positions: list[tuple[float, float]] = []
    for index, raw_item in enumerate(raw_positions, start=1):
        if not isinstance(raw_item, Mapping):
            raise EnvironmentSDFError(f"Pillar {index} must be an object.")
        x, y = _position(raw_item, f"Pillar {index}")
        yaw = _yaw(raw_item, f"Pillar {index}")
        if shape == "square" and abs(yaw) > 1e-9:
            raise EnvironmentSDFError("Square pillars must remain axis-aligned.")
        if abs(x) + half_x > length / 2 or abs(y) + half_y > width / 2:
            raise EnvironmentSDFError(f"Pillar {index} is outside the room.")
        for previous_index, (previous_x, previous_y) in enumerate(positions, start=1):
            if shape == "circular":
                overlaps = math.hypot(x - previous_x, y - previous_y) < 2 * footprint_x + PILLAR_CLEARANCE_M
            else:
                overlaps = (
                    abs(x - previous_x) < footprint_x + PILLAR_CLEARANCE_M
                    and abs(y - previous_y) < footprint_y + PILLAR_CLEARANCE_M
                )
            if overlaps:
                raise EnvironmentSDFError(f"Pillar {index} overlaps pillar {previous_index}.")
        positions.append((x, y))
    return positions, shape, footprint_x, footprint_y, pillar_height


def _rotated_half_extents(width: float, depth: float, yaw: float) -> tuple[float, float]:
    cosine = abs(math.cos(yaw))
    sine = abs(math.sin(yaw))
    return (
        cosine * width / 2 + sine * depth / 2,
        sine * width / 2 + cosine * depth / 2,
    )


def _circle_box_overlap(
    circle_x: float,
    circle_y: float,
    radius: float,
    box_x: float,
    box_y: float,
    half_x: float,
    half_y: float,
) -> bool:
    closest_x = max(box_x - half_x, min(circle_x, box_x + half_x))
    closest_y = max(box_y - half_y, min(circle_y, box_y + half_y))
    return math.hypot(circle_x - closest_x, circle_y - closest_y) < radius + PILLAR_CLEARANCE_M


def _validate_objects(
    raw_objects: Sequence[Any],
    *,
    pillar_positions: Sequence[tuple[float, float]],
    pillar_shape: str,
    pillar_x: float,
    pillar_y: float,
    room_length: float,
    room_width: float,
) -> None:
    objects: list[tuple[int, str, float, float, float, float]] = []
    for index, raw_item in enumerate(raw_objects, start=1):
        if not isinstance(raw_item, Mapping):
            raise EnvironmentSDFError(f"Object {index} must be an object.")
        object_type = raw_item.get("type")
        if object_type not in OBJECT_MODEL_URIS:
            raise EnvironmentSDFError("Object type must be cardboard_box, table, or chair.")
        x, y = _position(raw_item, f"Object {index}")
        yaw = _yaw(raw_item, f"Object {index}")
        width, depth = FURNITURE_FOOTPRINTS_M[object_type]
        half_x, half_y = _rotated_half_extents(width, depth, yaw)
        if abs(x) + half_x > room_length / 2 or abs(y) + half_y > room_width / 2:
            raise EnvironmentSDFError(f"Object {index} is outside the room.")

        for pillar_index, (pillar_position_x, pillar_position_y) in enumerate(pillar_positions, start=1):
            if pillar_shape == "circular":
                overlaps = _circle_box_overlap(
                    pillar_position_x,
                    pillar_position_y,
                    pillar_x,
                    x,
                    y,
                    half_x,
                    half_y,
                )
            else:
                overlaps = (
                    abs(x - pillar_position_x) < half_x + pillar_x / 2 + PILLAR_CLEARANCE_M
                    and abs(y - pillar_position_y) < half_y + pillar_y / 2 + PILLAR_CLEARANCE_M
                )
            if overlaps:
                raise EnvironmentSDFError(f"Object {index} overlaps pillar {pillar_index}.")

        for previous_index, (_, _, previous_x, previous_y, previous_half_x, previous_half_y) in enumerate(objects, start=1):
            overlaps = (
                abs(x - previous_x) < half_x + previous_half_x + PILLAR_CLEARANCE_M
                and abs(y - previous_y) < half_y + previous_half_y + PILLAR_CLEARANCE_M
            )
            if overlaps:
                raise EnvironmentSDFError(f"Object {index} overlaps object {previous_index}.")
        objects.append((index, object_type, x, y, half_x, half_y))


def _add_empty_world_defaults(
    world: ET.Element,
    *,
    model_sdf_path: Path | None,
    include_sensors: bool = False,
) -> None:
    """Add Gazebo defaults and the systems needed by the configured model."""

    physics = ET.SubElement(world, "physics", {"name": "1ms", "type": "ignored"})
    _set_child(physics, "max_step_size", "0.001")
    _set_child(physics, "real_time_factor", "1.0")

    plugins = (
        ("gz-sim-physics-system", "gz::sim::systems::Physics"),
        ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands"),
        ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster"),
        ("gz-sim-contact-system", "gz::sim::systems::Contact"),
        ("gz-sim-imu-system", "gz::sim::systems::Imu"),
        ("gz-sim-air-pressure-system", "gz::sim::systems::AirPressure"),
        ("gz-sim-magnetometer-system", "gz::sim::systems::Magnetometer"),
        ("gz-sim-navsat-system", "gz::sim::systems::NavSat"),
    )
    for filename, name in plugins:
        ET.SubElement(world, "plugin", {"filename": filename, "name": name})

    # A world exported before a drone is selected must support rendering sensors.
    if include_sensors or model_sdf_path is None or requires_sensors_system(Path(model_sdf_path)):
        sensors = ET.SubElement(
            world,
            "plugin",
            {
                "filename": SENSORS_SYSTEM_PLUGIN_FILENAME,
                "name": SENSORS_SYSTEM_PLUGIN_NAME,
            },
        )
        _set_child(sensors, "render_engine", SENSORS_SYSTEM_RENDER_ENGINE)

    spherical_coordinates = ET.SubElement(world, "spherical_coordinates")
    for name, value in PX4_SPHERICAL_COORDINATES.items():
        _set_child(spherical_coordinates, name, value)

    sun = ET.SubElement(world, "light", {"type": "directional", "name": "sun"})
    _set_child(sun, "cast_shadows", "true")
    _set_child(sun, "pose", "0 0 10 0 0 0")
    _set_child(sun, "diffuse", "0.8 0.8 0.8 1")
    _set_child(sun, "specular", "0.2 0.2 0.2 1")
    attenuation = ET.SubElement(sun, "attenuation")
    _set_child(attenuation, "range", "1000")
    _set_child(attenuation, "constant", "0.9")
    _set_child(attenuation, "linear", "0.01")
    _set_child(attenuation, "quadratic", "0.001")
    _set_child(sun, "direction", "-0.5 0.1 -0.9")


def _add_interior_lights(world: ET.Element, spec: Mapping[str, Any]) -> None:
    """Add the fixed ceiling point-light layout for an environment."""

    height = _number(spec["height_m"], "Environment height")
    for index, (x, y) in enumerate(spec["interior_light_positions"], start=1):
        light = ET.SubElement(world, "light", {"type": "point", "name": f"interior_light_{index}"})
        _set_pose(light, (x, y, height - 0.5, 0, 0, 0))
        _set_child(light, "diffuse", "1 1 1 1")
        _set_child(light, "specular", "0.2 0.2 0.2 1")
        attenuation = ET.SubElement(light, "attenuation")
        _set_child(attenuation, "range", "50")
        _set_child(attenuation, "constant", "0")
        _set_child(attenuation, "linear", "0")
        _set_child(attenuation, "quadratic", "0.02")
        _set_child(light, "cast_shadows", "true")
        _set_child(light, "visualize", "false")
        _set_child(light, "intensity", "1.0")


def _add_room_model(world: ET.Element, spec: Mapping[str, Any]) -> None:
    model = ET.SubElement(world, "model", {"name": "room"})
    _set_child(model, "static", "true")
    model.append(
        _room_link(
            spec["texture_uri"],
            spec["floor_texture_uri"],
            spec["length_m"],
            spec["width_m"],
            spec["height_m"],
        )
    )


def _add_pillar(
    world: ET.Element,
    index: int,
    position: tuple[float, float],
    shape: str,
    footprint_x: float,
    footprint_y: float,
    height: float,
    yaw: float,
) -> None:
    model = ET.SubElement(world, "model", {"name": f"pillar_{index}"})
    _set_child(model, "static", "true")
    _set_pose(model, (position[0], position[1], height / 2, 0, 0, yaw))
    link = ET.SubElement(model, "link", {"name": "link"})
    collision = ET.SubElement(link, "collision", {"name": "collision"})
    visual = ET.SubElement(link, "visual", {"name": "visual"})
    if shape == "circular":
        _cylinder_geometry(collision, footprint_x, height)
        _cylinder_geometry(visual, footprint_x, height)
    else:
        size = (footprint_x, footprint_y, height)
        _box_geometry(collision, size)
        _box_geometry(visual, size)
    _material(visual, white=True)


def _add_object(world: ET.Element, index: int, item: Mapping[str, Any]) -> None:
    object_type = item.get("type")
    if object_type not in OBJECT_MODEL_URIS:
        raise EnvironmentSDFError("Object type must be cardboard_box, table, or chair.")
    x, y = _position(item, f"Object {index}")
    yaw = _yaw(item, f"Object {index}")
    include = ET.SubElement(world, "include")
    _set_child(include, "name", str(item.get("id") or f"{object_type}_{index}"))
    _set_child(include, "uri", OBJECT_MODEL_URIS[object_type])
    _set_pose(include, (x, y, 0, 0, 0, yaw))


def build_environment_sdf(
    configuration: Mapping[str, Any],
    *,
    model_sdf_path: Path | None = None,
    include_sensors: bool = False,
) -> ET.ElementTree:
    """Build a validated SDF world without writing it to disk."""

    environment_id = configuration.get("environment")
    if environment_id not in ENVIRONMENT_SPECS:
        raise EnvironmentSDFError("Environment must be basement or tripleA.")
    spec = ENVIRONMENT_SPECS[environment_id]

    pillars = configuration.get("pillars", {})
    if not isinstance(pillars, Mapping):
        raise EnvironmentSDFError("Pillars configuration must be an object.")
    positions, shape, footprint_x, footprint_y, pillar_height = _validate_pillars(
        pillars,
        length=spec["length_m"],
        width=spec["width_m"],
        height=spec["height_m"],
    )

    raw_objects = configuration.get("objects", [])
    if not isinstance(raw_objects, Sequence) or isinstance(raw_objects, (str, bytes)):
        raise EnvironmentSDFError("Objects must be a list.")
    _validate_objects(
        raw_objects,
        pillar_positions=positions,
        pillar_shape=shape,
        pillar_x=footprint_x,
        pillar_y=footprint_y,
        room_length=spec["length_m"],
        room_width=spec["width_m"],
    )

    root = ET.Element("sdf", {"version": "1.6"})
    world = ET.SubElement(root, "world", {"name": "environment"})
    _add_empty_world_defaults(world, model_sdf_path=model_sdf_path, include_sensors=include_sensors)
    _add_interior_lights(world, spec)
    _add_room_model(world, spec)
    for index, position in enumerate(positions, start=1):
        raw_pillar = pillars["positions"][index - 1]
        yaw = _yaw(raw_pillar, f"Pillar {index}") if isinstance(raw_pillar, Mapping) else 0
        _add_pillar(world, index, position, shape, footprint_x, footprint_y, pillar_height, yaw)
    for index, item in enumerate(raw_objects, start=1):
        if not isinstance(item, Mapping):
            raise EnvironmentSDFError(f"Object {index} must be an object.")
        _add_object(world, index, item)
    return ET.ElementTree(root)


def write_environment_sdf(
    configuration: Mapping[str, Any],
    *,
    output_path: Path,
    model_sdf_path: Path | None = None,
    include_sensors: bool = False,
) -> Path:
    """Build and atomically write the configured environment world."""

    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    tree = build_environment_sdf(
        configuration, model_sdf_path=model_sdf_path, include_sensors=include_sensors
    )
    ET.indent(tree, space="  ")

    descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{output_path.name}.",
        suffix=".tmp",
        dir=output_path.parent,
    )
    os.close(descriptor)
    temporary_path = Path(temporary_name)
    try:
        tree.write(temporary_path, encoding="utf-8", xml_declaration=True)
        with temporary_path.open("ab") as stream:
            stream.write(b"\n")
        os.replace(temporary_path, output_path)
    finally:
        temporary_path.unlink(missing_ok=True)
    return output_path
