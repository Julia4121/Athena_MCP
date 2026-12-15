"""PX4 topic and command helpers without ROS runtime dependencies."""

from __future__ import annotations

import re
from collections.abc import Sequence
from typing import Any

_VERSION_SUFFIX = re.compile(r"_v\d+$")
# The source component of commands from Athena's runner, scenario scripts and
# test tools. sim_bringup.topics keeps a copy for vicon_relay and test_support.
ATHENA_TOOL_COMPONENT_ID = 190


def publisher_name(info: Any) -> str:
    """The fully qualified node name in a ROS graph publisher or subscriber info."""

    return f"{info.node_namespace.rstrip('/')}/{info.node_name}"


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


def vehicle_command(
    message_type: Any,
    command: int,
    timestamp_us: int,
    parameters: Sequence[float] = (),
) -> Any:
    """Build an external PX4 VehicleCommand to system and component 1 from Athena's tools.

    The source component tells Atlas's feature guard that the command is not the feature's.
    """

    if len(parameters) > 7:
        raise ValueError("PX4 vehicle commands take at most seven parameters.")
    message = message_type()
    message.timestamp = int(timestamp_us)
    message.command = int(command)
    for index, value in enumerate(parameters, start=1):
        setattr(message, f"param{index}", float(value))
    message.target_system = 1
    message.target_component = 1
    message.source_system = 1
    message.source_component = ATHENA_TOOL_COMPONENT_ID
    message.from_external = True
    return message
