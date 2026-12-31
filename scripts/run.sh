#!/usr/bin/env bash
# Start the live map (what live-map.service runs). Listen-only: nothing here talks to the flight controller.
#   0. wait while another process (flight_recorder opening the camera itself, while the live map was
#      down) holds the RealSense: only one process can open it. Launching anyway would fail and
#      the service would restart every few seconds until that recording ends.
#   1. device info + depth scale from flight_recorder's native helper, before ROS opens the camera
#      (ROS does not expose the depth scale): $LIVE_MAP_RUN/device.json
#   2. ros2 launch x650_live_map live_map.launch.py; it writes $LIVE_MAP_RUN/state.json
set -eo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
RUN="${LIVE_MAP_RUN:-/run/live-map}"
HELPER="${FLIGHT_RECORDER_RS_HELPER:-$ROOT/../flight_recorder/native/build/realsense_record}"
CONFIG="${LIVE_MAP_CONFIG:-$ROOT/install/x650_live_map/share/x650_live_map/config/live_map.yaml}"
mkdir -p "$RUN"
waited=0
while held="$("$ROOT/scripts/camera_holders.sh" $$)" && [ -n "$held" ]; do
  [ "$waited" = 0 ] && echo "live_map: waiting, the camera is held by: $(echo $held)" >&2
  waited=$((waited + 5)); sleep 5
done
[ "$waited" = 0 ] || echo "live_map: the camera is free after ${waited} s; starting" >&2
if [ -x "$HELPER" ]; then
  env -u LD_LIBRARY_PATH timeout 20 "$HELPER" --list > "$RUN/device.json.tmp" 2>/dev/null \
    && mv "$RUN/device.json.tmp" "$RUN/device.json" || { rm -f "$RUN/device.json.tmp"; echo "live_map: no device info from $HELPER" >&2; }
else
  echo "live_map: $HELPER not built; recordings will assume depth scale 0.001" >&2
fi
set +u
. /opt/ros/jazzy/setup.bash
[ -f ~/ros2_ws/install/setup.bash ] && . ~/ros2_ws/install/setup.bash
LIVOX_WS="$ROOT/third_party/livox_ws/install/setup.bash"   # scripts/build_livox.sh
[ -f "$LIVOX_WS" ] && . "$LIVOX_WS"
. "$ROOT/install/setup.bash"
set -u
export RCUTILS_LOGGING_BUFFERED_STREAM=0
exec ros2 launch x650_live_map live_map.launch.py config:="$CONFIG" "$@"
