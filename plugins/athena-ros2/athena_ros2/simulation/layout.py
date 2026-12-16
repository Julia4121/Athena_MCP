"""Summarize replay fixtures using the Gazebo SDFormat bindings."""

from __future__ import annotations

import json
import math
import os
import sys
from itertools import product
from pathlib import Path

import sdformat14 as sdf
from gz.math7 import AxisAlignedBox, Pose3d, Vector3d

ROOM_SURFACES = {"floor", "ceiling", "wall_x_min", "wall_x_max", "wall_y_min", "wall_y_max"}


def _parts(model: sdf.Model, pose: Pose3d, *, room: bool = False):
    for index in range(model.link_count()):
        link = model.link_by_index(index)
        # Fall back to visible geometry for fixtures without a collision, such as markers.
        count, part_at = (
            (link.collision_count(), link.collision_by_index) if link.collision_count()
            else (link.visual_count(), link.visual_by_index)
        )
        for part_index in range(count):
            part = part_at(part_index)
            if room and part.name().removesuffix("_collision").removesuffix("_visual") in ROOM_SURFACES:
                continue
            geometry = part.geometry()
            if geometry is not None and geometry.type() not in {sdf.GeometryType.EMPTY, sdf.GeometryType.PLANE}:
                yield geometry, pose * part.semantic_pose().resolve("__model__")
    for index in range(model.model_count()):
        child = model.model_by_index(index)
        yield from _parts(child, pose * child.semantic_pose().resolve())


def _bounds_in_model(box: AxisAlignedBox, pose: Pose3d) -> AxisAlignedBox:
    low, high = box.min(), box.max()
    corners = [
        pose.pos() + pose.rot().rotate_vector(Vector3d(*corner))
        for corner in product((low.x(), high.x()), (low.y(), high.y()), (low.z(), high.z()))
    ]
    coordinates = (
        [corner.x() for corner in corners], [corner.y() for corner in corners], [corner.z() for corner in corners],
    )
    return AxisAlignedBox(*map(min, coordinates), *map(max, coordinates))


def describe_layout(world_file: Path, spawn: dict, resource_path: str) -> dict:
    """Read the replay world, with horizontal positions relative to takeoff heading."""

    config = sdf.ParserConfig()
    if resource_path:
        config.add_uri_path("model://", resource_path)
        config.add_uri_path("file://", resource_path)
    root = sdf.Root()
    root.load(str(world_file), config)
    if root.world_count() != 1:
        raise ValueError("Expected one world in the Gazebo replay")
    world = root.world_by_index(0)
    # Leave world Z unchanged. In a right-handed takeoff frame, positive Y points left.
    takeoff = Pose3d(spawn["x_m"], spawn["y_m"], 0, 0, 0, spawn["yaw_rad"]).inverse()
    objects = []
    for index in range(world.model_count()):
        model = world.model_by_index(index)
        parts = list(_parts(model, Pose3d.ZERO, room=model.name() == "room"))
        if not parts:
            continue
        pose = takeoff * model.semantic_pose().resolve()
        bounds = AxisAlignedBox()
        size = None
        for geometry, local_pose in parts:
            # SDFormat computes primitive bounds. A mesh needs a mesh loader for its actual dimensions.
            box = geometry.axis_aligned_box(lambda _mesh: None)
            if box is None:
                break
            bounds.merge(_bounds_in_model(box, local_pose))
        else:
            size = bounds.size()
        position = pose.pos() if size is None else pose.pos() + pose.rot().rotate_vector(bounds.center())
        objects.append({
            "name": model.name(),
            "position_m": [position.x(), -position.y(), position.z()],
            "size_m": None if size is None else [size.x(), size.y(), size.z()],
            "rotation_deg": [math.degrees(angle) for angle in (pose.roll(), pose.pitch(), pose.yaw())],
        })
    return {"objects": objects}


if __name__ == "__main__":
    layout = describe_layout(Path(sys.argv[1]), json.load(sys.stdin), os.environ.get("SDF_PATH", ""))
    print(json.dumps(layout, allow_nan=False))
