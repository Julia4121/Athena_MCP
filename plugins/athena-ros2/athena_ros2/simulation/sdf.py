"""Write SDF documents the way Gazebo and the Athena tools expect to read them."""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from pathlib import Path

from athena_ros2.simulation import config


def gazebo_model_paths(environment: dict[str, str], workspace: Path | None = None, *roots: Path) -> None:
    """Give Gazebo Sim and the SDFormat CLI the same model search roots."""

    model_roots = [str(config.MODEL_ROOT), str(config.ENVIRONMENT_MODELS)]
    if workspace is not None:
        model_roots.append(str(workspace / "models"))
    model_roots.extend(str(root) for root in roots)
    # Simulation uses GZ_SIM_RESOURCE_PATH, while `gz sdf` uses SDF_PATH.
    for variable in ("GZ_SIM_RESOURCE_PATH", "SDF_PATH"):
        inherited = [path for path in environment.get(variable, "").split(os.pathsep) if path]
        paths = model_roots + inherited if workspace is not None else inherited + model_roots
        environment[variable] = os.pathsep.join(dict.fromkeys(paths))


def write_sdf(tree: ET.ElementTree, path: Path) -> None:
    """Write an indented SDF file with an XML declaration and a trailing newline."""

    ET.indent(tree, space="  ")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    with path.open("ab") as stream:
        stream.write(b"\n")
