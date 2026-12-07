"""Write SDF documents the way Gazebo and the Athena tools expect to read them."""

from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path


def write_sdf(tree: ET.ElementTree, path: Path) -> None:
    """Write an indented SDF file with an XML declaration and a trailing newline."""

    ET.indent(tree, space="  ")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    with path.open("ab") as stream:
        stream.write(b"\n")
