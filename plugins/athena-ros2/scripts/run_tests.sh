#!/usr/bin/env bash
# Run the plugin and atlas_bringup tests in the ROS development image.
#
# Needs the development image (drone_platform/containers/development/build_image.sh)
# and a px4_msgs build for that image and the platform pin in the Athena cache. The first
# build_packages or run_simulation_test call that needs px4_msgs creates it.
# An optional leading --workspace PATH selects the workspace's athena.toml.
# Remaining arguments go to pytest. The default runs every test module.
set -euo pipefail

plugin=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cache_home=${XDG_CACHE_HOME:-$HOME/.cache}
cache=$cache_home/athena-ros2
image=drone-development-jazzy:latest
workspace=$PWD
if [ "${1:-}" = --workspace ]; then
  if [ "$#" -lt 2 ]; then
    echo "Pass a directory after --workspace." >&2
    exit 2
  fi
  workspace=$2
  shift 2
fi
workspace=$(cd -- "$workspace" && pwd -P)
platform=$(cd "$plugin" && uv run --locked python -c '
import sys
from pathlib import Path
from athena_ros2.workspace import platform_root

print(platform_root(Path(sys.argv[1])))
' "$workspace")

image_id=$(docker image inspect -f '{{.Id}}' "$image")
px4=$(cd "$plugin" && uv run --locked python -c '
import sys
from pathlib import Path
from athena_ros2.workspace import px4_msgs_cache

print(px4_msgs_cache(Path(sys.argv[1]), sys.argv[2]))
' "$platform" "$image_id")
setup=install/px4_msgs/share/px4_msgs/local_setup.bash
if [ ! -f "$px4/$setup" ] && [ -f "$px4-replay/$setup" ]; then
  px4=$px4-replay
fi
if [ ! -f "$px4/$setup" ]; then
  echo "No px4_msgs build for the platform pin and $image at $px4." >&2
  echo "Run an Athena build_packages or run_simulation_test call that needs px4_msgs first." >&2
  exit 1
fi

mkdir -p "$cache/test-venv" "$cache_home/uv"
[ $# -gt 0 ] || set -- tests ros_packages/atlas_bringup/test

docker run --rm --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 \
  -e UV_PROJECT_ENVIRONMENT=/venv -e UV_CACHE_DIR=/uvcache -e UV_LINK_MODE=copy \
  -v "$plugin:/opt/athena_ros2_plugin:ro" \
  -v "$px4:/px4cache:ro" \
  -v "$platform:/opt/drone_platform:ro" \
  -v "$cache/test-venv:/venv" \
  -v "$cache_home/uv:/uvcache" \
  --workdir /opt/athena_ros2_plugin \
  "$image" bash -lc '
    source /opt/ros/jazzy/setup.bash
    source /px4cache/install/px4_msgs/share/px4_msgs/local_setup.bash
    uv sync --locked -q
    # pytest comes from the ROS image. Start the test process in the venv so
    # stdio server subprocesses use the same installed MCP dependencies.
    PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/usr/lib/python3/dist-packages" \
      exec /venv/bin/python -m pytest -q -p no:cacheprovider "$@"
  ' _ "$@"
