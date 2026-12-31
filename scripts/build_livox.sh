#!/usr/bin/env bash
# Builds Livox-SDK2 (pinned) into third_party/livox-sdk2 and tools/livox_net against it.
# Nothing is installed into the system. The lidar: Livox Mid-360S at 10.41.11.100, sending to the
# drone's 10.41.11.1 (wired port, "pixhawk-eth" connection), set 2026-12-31 with livox_net.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SDK_REPO=https://github.com/Livox-SDK/Livox-SDK2.git
SDK_COMMIT=c0796f0     # after v1.3.1: Mid-360S support and the Ubuntu 24.04 build fix
SRC="$ROOT/third_party/Livox-SDK2" PREFIX="$ROOT/third_party/livox-sdk2"
[ -d "$SRC/.git" ] || git clone -q "$SDK_REPO" "$SRC"
git -C "$SRC" fetch -q origin && git -C "$SRC" checkout -q "$SDK_COMMIT"
cmake -S "$SRC" -B "$SRC/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$PREFIX" >/dev/null
cmake --build "$SRC/build" -j"$(nproc)" >/dev/null
cmake --install "$SRC/build" >/dev/null
g++ -O2 -std=c++17 -o "$ROOT/tools/livox_net/livox_net" "$ROOT/tools/livox_net/main.cpp" \
    -I"$PREFIX/include" "$PREFIX/lib/liblivox_lidar_sdk_static.a" -lpthread
# livox_ros_driver2 (pinned) in its own colcon workspace, linked to the SDK above; run.sh sources it
DRV_REPO=https://github.com/Livox-SDK/livox_ros_driver2.git
DRV_COMMIT=2144554     # Mid-360S, Ubuntu 24.04, ROS 2 Jazzy
WS="$ROOT/third_party/livox_ws" DRV="$ROOT/third_party/livox_ws/src/livox_ros_driver2"
[ -d "$DRV/.git" ] || { mkdir -p "$WS/src"; git clone -q "$DRV_REPO" "$DRV"; }
git -C "$DRV" fetch -q origin && git -C "$DRV" checkout -q "$DRV_COMMIT"
cp -f "$DRV/package_ROS2.xml" "$DRV/package.xml"; rm -rf "$DRV/launch"; cp -r "$DRV/launch_ROS2" "$DRV/launch"
# needs ros-jazzy-pcl-conversions libpcl-dev libapr1-dev (apt, 2026-12-31)
( set +u; . /opt/ros/jazzy/setup.bash; cd "$WS" && colcon build --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy \
    -DCMAKE_BUILD_TYPE=Release -DLIVOX_LIDAR_SDK_LIBRARY="$PREFIX/lib/liblivox_lidar_sdk_shared.so" \
    -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$PREFIX/include" -DCMAKE_INSTALL_RPATH="$PREFIX/lib" -DCMAKE_BUILD_WITH_INSTALL_RPATH=ON )
echo "built: $PREFIX (Livox-SDK2 $SDK_COMMIT), tools/livox_net/livox_net, $WS (livox_ros_driver2 $DRV_COMMIT)"
