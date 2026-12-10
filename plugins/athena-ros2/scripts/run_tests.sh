#!/usr/bin/env bash
# Run the plugin and atlas_bringup tests in the ROS development image.
#
# Needs the development image (drone_platform/containers/development/build_image.sh)
# and a px4_msgs build for that image in the Athena cache. The first
# build_packages or run_simulation_test call that needs px4_msgs creates it.
# Arguments are passed to pytest; the default runs every test module.
set -euo pipefail

plugin=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
cache_home=${XDG_CACHE_HOME:-$HOME/.cache}
cache=$cache_home/athena-ros2
image=drone-development-jazzy:latest

image_id=$(docker image inspect -f '{{.Id}}' "$image")
image_id=${image_id#sha256:}
px4=$(ls -d "$cache"/px4_msgs/*-"${image_id:0:12}"/ 2>/dev/null | head -1 || true)
if [ -z "$px4" ]; then
  echo "No px4_msgs build for $image under $cache/px4_msgs." >&2
  echo "Run an Athena build_packages or run_simulation_test call that needs px4_msgs first." >&2
  exit 1
fi

# Mount drone_platform as Athena's development container does, so tests that
# read its saved AAA fences and estimator settings run here too.
platform=${ATHENA_PLATFORM_ROOT:-$HOME/drone_platform}
platform_mount=()
[ -d "$platform" ] && platform_mount=(-v "$platform:/opt/drone_platform:ro" -e ATHENA_PLATFORM_ROOT=/opt/drone_platform)

mkdir -p "$cache/test-venv" "$cache_home/uv"
[ $# -gt 0 ] || set -- tests scaffold/atlas_bringup/test

docker run --rm --user "$(id -u):$(id -g)" \
  -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 \
  -e UV_PROJECT_ENVIRONMENT=/venv -e UV_CACHE_DIR=/uvcache -e UV_LINK_MODE=copy \
  -v "$plugin:/opt/athena_ros2_plugin:ro" \
  -v "$px4:/px4cache:ro" \
  "${platform_mount[@]}" \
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
