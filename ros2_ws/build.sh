#!/usr/bin/env bash
# Build sp_msgs and dge_nav_bridge in a Linux workspace.
# Keep the generated ROS interfaces off the Windows mount under WSL.
#
# Usage:
#   ./ros2_ws/build.sh
#   source ~/dge_vision_ros2_ws/install/setup.bash
set -eo pipefail

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/src"
BUILD_WS="${DGE_ROS2_WS:-$HOME/dge_vision_ros2_ws}"

mkdir -p "${BUILD_WS}/src"
cp -a "${SRC_DIR}/." "${BUILD_WS}/src/"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

cd "${BUILD_WS}"
colcon build --packages-select sp_msgs dge_nav_bridge "$@"

echo
echo "Built in: ${BUILD_WS}"
echo "Now run: source ${BUILD_WS}/install/setup.bash"
