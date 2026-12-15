#!/usr/bin/env bash
set -euo pipefail

plugin_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
exec uv run --directory "$plugin_root" --locked python -m athena_ros2.server "$@"
