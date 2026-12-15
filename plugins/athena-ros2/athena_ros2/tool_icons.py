"""Share the packaged skill artwork with the local MCP servers."""

from base64 import b64encode

from mcp.types import Icon

from athena_ros2.paths import PLUGIN_ROOT


def _skill_icons(skill: str) -> list[Icon]:
    path = PLUGIN_ROOT / "skills" / skill / "assets" / "icon.svg"
    # Embed the artwork so stdio clients can resolve it without a local path or URL.
    encoded = b64encode(path.read_bytes()).decode("ascii")
    return [Icon(src=f"data:image/svg+xml;base64,{encoded}", mime_type="image/svg+xml", sizes=["any"])]


PLANNING_ICONS = _skill_icons("athena-planning")
DEVELOPMENT_ICONS = _skill_icons("ros2-development")
SIMULATION_ICONS = _skill_icons("ros2-gazebo-testing")
AAA_ICONS = _skill_icons("ros2-aaa-testing")
