"""PX4 topic names, which can carry a message-version suffix such as _v1."""

from __future__ import annotations

import re
from collections.abc import Iterable

# The source component of Athena's own vehicle commands. Atlas's feature guard
# recognises it; atlas_bringup.px4_topics.ATHENA_TOOL_COMPONENT_ID must match.
ATHENA_TOOL_COMPONENT_ID = 190


def topic_versions(names: Iterable[str], base: str) -> list[str]:
    """Return base and its _vN variants found in names: unversioned first, then by version."""

    pattern = re.compile(re.escape(base) + r"(?:_v(\d+))?")
    found = sorted(
        (int(match.group(1) or -1), name)
        for name in set(names)
        if (match := pattern.fullmatch(name))
    )
    return [name for _, name in found]


def preferred_topic(names: Iterable[str], base: str) -> str | None:
    """Return the unversioned topic when present, otherwise its highest _vN variant."""

    versions = topic_versions(names, base)
    if not versions:
        return None
    return versions[0] if versions[0] == base else versions[-1]
