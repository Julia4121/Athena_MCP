"""Behavioral checks for scene placement and input preservation."""

from __future__ import annotations

import math
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from athena_ros2.simulation.runner import SpawnPose, _replay_world_layout, ros_runtime_environment
from athena_ros2.simulation.world import ModelInclude, WorldObject, build_world_file


def _empty_room(path: Path, width: float = 34, depth: float = 15.5, height: float = 10.8) -> None:
    sdf = ET.Element("sdf", {"version": "1.9"})
    world = ET.SubElement(sdf, "world", {"name": "environment"})
    model = ET.SubElement(world, "model", {"name": "room"})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "walls"})
    geometry = {
        "floor": ((0, 0, -0.1), (width, depth, 0.2)),
        "ceiling": ((0, 0, height + 0.1), (width, depth, 0.2)),
        "wall_x_min": ((-width / 2 - 0.1, 0, height / 2), (0.2, depth, height)),
        "wall_x_max": ((width / 2 + 0.1, 0, height / 2), (0.2, depth, height)),
        "wall_y_min": ((0, -depth / 2 - 0.1, height / 2), (width, 0.2, height)),
        "wall_y_max": ((0, depth / 2 + 0.1, height / 2), (width, 0.2, height)),
    }
    for name, (pose, size) in geometry.items():
        collision = ET.SubElement(link, "collision", {"name": name + "_collision"})
        ET.SubElement(collision, "pose").text = " ".join(map(str, (*pose, 0, 0, 0)))
        box = ET.SubElement(ET.SubElement(collision, "geometry"), "box")
        ET.SubElement(box, "size").text = " ".join(map(str, size))
    ET.ElementTree(sdf).write(path, encoding="utf-8", xml_declaration=True)


class BuildWorldTests(unittest.TestCase):
    def setUp(self) -> None:
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.workspace = Path(self.temporary.name)
        self.base = self.workspace / "room.sdf"
        self.output = self.workspace / "tests" / "scene.sdf"
        _empty_room(self.base)
        self.original = self.base.read_bytes()

    def test_places_all_supported_objects_without_changing_room(self) -> None:
        objects = [
            WorldObject(type="pillar", shape="circular", radius_m=0.3, x_m=-12, y_m=0),
            WorldObject(type="table", x_m=-6, y_m=0),
            WorldObject(type="chair", x_m=0, y_m=0),
            WorldObject(type="cardboard_box", x_m=6, y_m=0),
        ]
        result = build_world_file(str(self.workspace), str(self.base), str(self.output), objects)
        self.assertEqual(self.base.read_bytes(), self.original)
        self.assertEqual(result["world_sdf_path"], str(self.output))
        self.assertEqual(len(result["objects"]), 4)
        self.assertEqual([item["z_m"] for item in result["objects"]], [5.4, 0.0, 0.0, 0.0])
        world = ET.parse(self.output).getroot().find("world")
        self.assertEqual(len(world.findall("model")), 2)
        self.assertEqual(len(world.findall("include")), 3)

    def test_replay_summarizes_geometry_relative_to_takeoff(self) -> None:
        build_world_file(
            self.workspace, str(self.base), str(self.output),
            objects=[
                WorldObject(type="pillar", shape="circular", radius_m=0.3, x_m=1, y_m=2),
                WorldObject(type="table", x_m=4, y_m=0),
            ],
            model_includes=[ModelInclude(uri="model://apriltag_36h11_0", name="marker", x_m=-2, y_m=-2, z_m=1)],
        )
        # An SDF frame moves the pillar independently of its raw pose.
        tree = ET.parse(self.output)
        world = tree.getroot().find("world")
        offset = ET.SubElement(world, "frame", {"name": "offset"})
        ET.SubElement(offset, "pose").text = "0 1 0 0 0 0"
        world.find("model[@name='pillar_1']/pose").set("relative_to", "offset")
        tree.write(self.output)

        spawn = SpawnPose(x_m=1, y_m=-1, z_m=0.058, yaw_rad=math.pi / 2)
        layout = _replay_world_layout(self.output, spawn, ros_runtime_environment(self.workspace))
        self.assertIn("objects", layout, layout)
        objects = {item["name"]: item for item in layout["objects"]}
        self.assertEqual(set(objects), {"pillar_1", "table_1", "marker"})
        pillar = objects["pillar_1"]
        self.assertEqual([round(value, 6) for value in pillar["position_m"]], [4.0, 0.0, 5.4])
        self.assertEqual(pillar["size_m"], [0.6, 0.6, 10.8])
        self.assertAlmostEqual(pillar["rotation_deg"][2], -90.0)
        table = objects["table_1"]
        self.assertEqual([round(value, 6) for value in table["size_m"]], [1.5, 0.8, 1.015])
        self.assertEqual([round(value, 6) for value in table["position_m"]], [1.0, 3.0, 0.5075])
        self.assertIsNone(objects["marker"]["size_m"])
        self.assertEqual([round(value, 6) for value in objects["marker"]["position_m"]], [-1.0, -3.0, 1.0])

    def test_rejects_overlaps_and_outside_placements(self) -> None:
        cases = [
            [WorldObject(type="chair", x_m=0, y_m=0), WorldObject(type="cardboard_box", x_m=0, y_m=0)],
            [WorldObject(type="table", x_m=17, y_m=0)],
            [WorldObject(type="chair", x_m=0, y_m=0, name="same"), WorldObject(type="chair", x_m=4, y_m=0, name="same")],
        ]
        for objects in cases:
            with self.subTest(objects=objects), self.assertRaises(ValueError):
                build_world_file(str(self.workspace), str(self.base), str(self.output), objects)
            self.assertFalse(self.output.exists())
            self.assertEqual(self.base.read_bytes(), self.original)

    def test_basement_room_limits(self) -> None:
        _empty_room(self.base, width=30, depth=2.5, height=3.5)
        result = build_world_file(
            str(self.workspace), str(self.base), str(self.output),
            [WorldObject(type="table", x_m=0, y_m=0)],
        )
        self.assertEqual(result["objects"][0]["z_m"], 0.0)
        valid_output = self.output.read_bytes()
        with self.assertRaises(ValueError):
            build_world_file(
                str(self.workspace), str(self.base), str(self.output),
                [WorldObject(type="table", x_m=0, y_m=1.0)],
            )
        self.assertEqual(self.output.read_bytes(), valid_output)

    def test_adds_workspace_model_to_a_populated_world(self) -> None:
        self.base.write_text(
            '<sdf version="1.9"><world name="arena">'
            '<model name="existing"><static>true</static><link name="link"/></model>'
            '</world></sdf>'
        )
        original = self.base.read_bytes()
        model = self.workspace / "models" / "fixture"
        model.mkdir(parents=True)
        (model / "model.config").write_text('<model><name>Fixture</name><sdf version="1.9">model.sdf</sdf></model>')
        (model / "model.sdf").write_text(
            '<sdf version="1.9"><model name="fixture"><static>true</static><link name="link"/></model></sdf>'
        )
        include = ModelInclude(
            uri="model://fixture", name="wall_fixture", x_m=1, y_m=2, z_m=3,
            roll_rad=0.1, pitch_rad=0.2, yaw_rad=0.3,
        )
        result = build_world_file(self.workspace, str(self.base), str(self.output), model_includes=[include])
        self.assertEqual(self.base.read_bytes(), original)
        self.assertEqual(result["world_name"], "arena")
        self.assertEqual(result["objects"], [{"type": "model_include", **include.model_dump()}])
        world = ET.parse(self.output).getroot().find("world")
        self.assertIsNotNone(world.find("model[@name='existing']"))
        self.assertEqual(world.findtext("include/name"), "wall_fixture")
        self.assertEqual(world.findtext("include/uri"), "model://fixture")
        self.assertEqual(world.findtext("include/pose"), "1 2 3 0.1 0.2 0.3")

    def test_includes_bundled_tag_with_room_objects_and_preserves_valid_output(self) -> None:
        tag = ModelInclude(uri="model://apriltag_36h11_0", name="marker", x_m=0, y_m=0, z_m=1)
        result = build_world_file(
            self.workspace, str(self.base), str(self.output),
            objects=[WorldObject(type="table", x_m=-6, y_m=0)], model_includes=[tag],
        )
        self.assertEqual([obj["name"] for obj in result["objects"]], ["table_1", "marker"])
        valid_output = self.output.read_bytes()
        with self.assertRaisesRegex(ValueError, "must be unique"):
            build_world_file(self.workspace, str(self.base), str(self.output), model_includes=[tag, tag])
        broken = tag.model_copy(update={"uri": "model://missing_athena_test_model"})
        with self.assertRaisesRegex(ValueError, "Gazebo rejected"):
            build_world_file(self.workspace, str(self.base), str(self.output), model_includes=[broken])
        self.assertEqual(self.output.read_bytes(), valid_output)

    def test_copy_keeps_world_local_model_resolvable_from_another_directory(self) -> None:
        model = self.base.parent / "local fixture"
        model.mkdir()
        (model / "model.config").write_text('<model><name>Fixture</name><sdf version="1.9">model.sdf</sdf></model>')
        (model / "model.sdf").write_text(
            '<sdf version="1.9"><model name="fixture"><static>true</static><link name="link"/></model></sdf>'
        )
        self.base.write_text(
            '<sdf version="1.9"><world name="arena"><include><uri>model://local fixture</uri></include></world></sdf>'
        )
        original = self.base.read_bytes()
        build_world_file(self.workspace, str(self.base), str(self.output))
        self.assertEqual(self.base.read_bytes(), original)
        self.assertEqual(ET.parse(self.output).findtext("world/include/uri"), str(model))
        validated = subprocess.run(["gz", "sdf", "-k", str(self.output)], cwd=self.output.parent,
                                   capture_output=True, text=True, timeout=20, check=False)
        self.assertEqual(validated.returncode, 0, validated.stderr)


if __name__ == "__main__":
    unittest.main()
