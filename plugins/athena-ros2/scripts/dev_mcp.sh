#!/usr/bin/env bash
set -euo pipefail

plugin_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)"
exec uv run --project "$plugin_root" --locked python "$plugin_root/server.py" "$@"
