"""PX4 ROS graph topic version resolution without ROS runtime dependencies."""

from __future__ import annotations

import re
from typing import Any

_VERSION_SUFFIX = re.compile(r"_v\d+$")


def px4_topic_for_message(base_topic: str, message_type: Any) -> str:
    """Resolve a PX4 graph topic using the installed message's version.

    The supplied name may already have a version suffix. It is normalized to
    the suffix declared by the installed message so configuration cannot
    accidentally subscribe to a stale version.
    """

    if not isinstance(base_topic, str) or not base_topic.strip():
        raise ValueError("PX4 topic base must be a non-empty string.")
    version = getattr(message_type, "MESSAGE_VERSION", 0)
    if isinstance(version, bool) or not isinstance(version, int) or version < 0:
        raise ValueError(f"Invalid PX4 MESSAGE_VERSION: {version!r}")
    topic = _VERSION_SUFFIX.sub("", base_topic.strip())
    return f"{topic}_v{version}" if version else topic


def navigation_state_name(nav_state: int, message_type: Any) -> str:
    """Return a readable name for a PX4 vehicle navigation state."""

    for name in dir(message_type):
        if not name.startswith("NAVIGATION_STATE_"):
            continue
        if getattr(message_type, name, None) == nav_state:
            return name.removeprefix("NAVIGATION_STATE_").replace("_", " ").title()
    return f"State {nav_state}"
