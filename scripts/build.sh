#!/usr/bin/env bash
# Build the live_map colcon workspace (system Python; ROS 2 Jazzy + ~/ros2_ws overlay for realsense2_camera).
set -eo pipefail
cd "$(dirname "$0")/.."
set +u
. /opt/ros/jazzy/setup.bash
[ -f ~/ros2_ws/install/setup.bash ] && . ~/ros2_ws/install/setup.bash
LIVOX_WS="$PWD/third_party/livox_ws/install/setup.bash"   # scripts/build_livox.sh
[ -f "$LIVOX_WS" ] && . "$LIVOX_WS"
set -u
colcon build --symlink-install --base-paths src "$@"   # third_party/ is built by build_livox.sh
