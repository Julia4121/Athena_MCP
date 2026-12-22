"""Shared rules for Gazebo SDF sensors that need a rendering system."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

SENSORS_SYSTEM_PLUGIN_FILENAME = "gz-sim-sensors-system"
SENSORS_SYSTEM_PLUGIN_NAME = "gz::sim::systems::Sensors"
SENSORS_SYSTEM_RENDER_ENGINE = "ogre2"

# These Harmonic sensor types use Gazebo's rendering sensors implementation.
# ``lidar`` is the type emitted by this project's drone SDF generator.
RENDERING_SENSOR_TYPES = frozenset(
    {
        "camera",
        "depth_camera",
        "gpu_lidar",
        "rgbd_camera",
        "thermal_camera",
        "boundingbox_camera",
        "segmentation_camera",
        "wide_angle_camera",
        "lidar",
    }
)


def requires_sensors_system(source: Path | ET.Element) -> bool:
    """Return whether an SDF has a renderer-backed sensor.

    A path that cannot be read or parsed conservatively requires the system.
    This lets world generation avoid silently omitting a plugin when its model
    SDF is unavailable. Validators can pass an already-parsed root and report
    their own read or parse diagnostic.
    """

    if isinstance(source, ET.Element):
        root = source
    else:
        try:
            root = ET.parse(source).getroot()
        except (OSError, ET.ParseError):
            return True

    return any(
        sensor.get("type") in RENDERING_SENSOR_TYPES for sensor in root.iter("sensor")
    )


__all__ = [
    "RENDERING_SENSOR_TYPES",
    "SENSORS_SYSTEM_PLUGIN_FILENAME",
    "SENSORS_SYSTEM_PLUGIN_NAME",
    "SENSORS_SYSTEM_RENDER_ENGINE",
    "requires_sensors_system",
]
