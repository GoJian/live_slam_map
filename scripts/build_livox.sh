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
echo "built: $PREFIX (Livox-SDK2 $SDK_COMMIT), tools/livox_net/livox_net"
