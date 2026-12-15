#!/usr/bin/env bash
# Build the live_map colcon workspace (system Python; ROS 2 Jazzy + ~/ros2_ws overlay for realsense2_camera).
set -eo pipefail
cd "$(dirname "$0")/.."
set +u
. /opt/ros/jazzy/setup.bash
[ -f ~/ros2_ws/install/setup.bash ] && . ~/ros2_ws/install/setup.bash
set -u
colcon build --symlink-install "$@"
