#!/usr/bin/env bash
# Build (and optionally test) the musashi ROS 2 workspace inside WSL.
# Sources stay on Windows (this repo); build/install/log live in ~/musashi_ws
# on the Linux filesystem, which is much faster than building on /mnt/c.
#
# usage: bash build_wsl.sh [--test] [colcon build args...]
#   bash build_wsl.sh --test --packages-up-to musashi_behavior
set -eo pipefail

SRC_DIR="$(cd "$(dirname "$0")/../src" && pwd)"
WS="${HOME}/musashi_ws"
mkdir -p "${WS}"
ln -sfn "${SRC_DIR}" "${WS}/src"

RUN_TESTS=0
if [ "${1:-}" = "--test" ]; then RUN_TESTS=1; shift; fi

# Not built here: Flatland 2D sim (we go straight to Isaac Sim) and the
# EPOS/camera drivers that need vendor libraries.
IGNORE=(musashi_simulation musashi_movebase musashi_camera)

source /opt/ros/humble/setup.bash
cd "${WS}"
colcon build --symlink-install --packages-ignore "${IGNORE[@]}" "$@" \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo

if [ "${RUN_TESTS}" = 1 ]; then
  colcon test --packages-ignore "${IGNORE[@]}" "$@" --event-handlers console_direct+ || true
  colcon test-result --verbose
fi
