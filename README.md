# live_map

Onboard live map for the X650 (stage M of workspace record 0001; [ADR 0001](docs/decisions/0001-live-map-onboard.md)).
One always-on ROS 2 container holds the RealSense D415, Isaac ROS cuVSLAM (stereo visual odometry)
and nvblox (3D map from depth). A small bridge writes the state to `/run/live-map/state.json` for the
console and the autonomy. **Listen-only: it sends nothing to the flight controller.**

flight_recorder attaches to this camera while recording (flight_recorder ADR 0004), so the camera
streams at 30 Hz to both without restarting.

## Use
```bash
scripts/build.sh                      # colcon build (ROS 2 Jazzy + ~/ros2_ws overlay)
scripts/run.sh                        # run in the foreground (Ctrl-C stops it)
scripts/install_service.sh            # live-map.service at boot (owner's go-ahead) | --status | --remove
cat /run/live-map/state.json
```
Tests (system Python, ROS sourced): `. install/setup.bash && python3 -m pytest -q src/x650_live_map/test`

## Design
| piece | what |
|---|---|
| `launch/live_map.launch.py` | container `live_map`: realsense2_camera (`/camera/camera`), cuVSLAM, nvblox; static TF `base_link → camera_link` (mount) |
| `config/live_map.yaml` | camera profile (must match flight_recorder's), mount, cuVSLAM and nvblox parameters, state file |
| `x650_live_map/status_bridge.py` | rclpy node: rates, odometry state and pose, map rate, temperature → state file |
| `x650_live_map/state.py` | state file format `aeromosaix.live_map/1` (no ROS imports; unit-tested) |
| `scripts/run.sh` | device info via flight_recorder's helper (`device.json`, depth scale), then `ros2 launch` |

Topics: `/visual_slam/tracking/odometry`, `/visual_slam/status`, `/nvblox_node/static_map_slice`,
`/nvblox_node/static_esdf_pointcloud`, TF `map → odom → base_link`.

## Status
Built and measured on the drone 2026-12-15 ([report](reports/2026-12-15-budget.md)): with the recorder
attached, 3.9 of 8 CPU cores, GPU 11 %, 9.9 W, 67.6 °C steady, every stream recorded at 29.8 Hz.
Open: cuVSLAM in daylight and in motion (emitter question, ADR 0001), camera mount measurement, the
owner's approval before the service is installed.
