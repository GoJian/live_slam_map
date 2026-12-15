# live_slam_map

The drone's live SLAM and 3D map: onboard, in real time, for decisions in flight. AeroSLAM stays
the post-flight product (the quality map and textured model).

Formerly two repositories: `slam_ros` (its plan and its simulation-tested PX4 external-vision
work on branch `m0-m3-foundation-px4-sitl`: [docs/archive](docs/archive/README.md)) and `live_map` (merged here 2026-12-15 with its history).
The ROS package is still `x650_live_map`, and its files keep their names (`/run/live-map/`,
`aeromosaix.live_map/1`, `live-map.service`).

Road ahead (from the slam_ros plan): position from visual odometry instead of PX4 alone (M2), giving
PX4 that position (M3; a SITL-tested bridge is on the slam_ros branch; on the drone it needs its
own decision record and sign-off), and the local map (M4, built).

## The live map

Onboard live map for the X650 (stage M of workspace record 0001; [ADR 0001](docs/decisions/0001-live-map-onboard.md),
[ADR 0002](docs/decisions/0002-any-sensor-map-product-and-map-use.md)).
One always-on ROS 2 container holds the sensors (today the RealSense D415; any depth cameras and a
lidar by config), Isaac ROS cuVSLAM (stereo visual odometry) and nvblox (3D map). A status bridge
writes `/run/live-map/state.json`; the map keeper writes hazards and landing spots to
`/run/live-map/map.json`, the console's 3D view to `view.bin`, and the full map to
`~/Flight_Data/maps/<run>/`. **Listen-only: it sends nothing to the flight controller.**

flight_recorder attaches to this camera while recording (flight_recorder ADR 0004), so the camera
streams at 30 Hz to both without restarting.

## Use
```bash
scripts/build.sh                      # colcon build (ROS 2 Jazzy + ~/ros2_ws overlay)
scripts/run.sh                        # run in the foreground (Ctrl-C stops it)
scripts/install_service.sh            # live-map.service at boot (installed 2026-12-15) | --status | --remove
sudo systemctl stop live-map          # free the camera for a session (starts again at boot)
cat /run/live-map/state.json /run/live-map/map.json
ros2 run x650_live_map live_map_export ~/Flight_Data/maps/<run>    # the run's surface as map.ply
# replay an old native recording (depth + PX4 pose) instead of the camera, in two terminals:
ros2 launch x650_live_map live_map.launch.py config:=install/x650_live_map/share/x650_live_map/config/replay_native.yaml
ros2 run x650_live_map live_map_replay ~/Flight_Data/sessions/2026-11-10_112154
```
Tests (system Python, ROS sourced): `. install/setup.bash && python3 -m pytest -q src/x650_live_map/test`

## Design
| piece | what |
|---|---|
| `launch/live_map.launch.py` | container `live_map`: RealSense drivers, cuVSLAM, nvblox; static TFs for the mounts; status bridge; map keeper |
| `config/live_map.yaml` | `sensors:` (realsense / depth / lidar, mounts), odometry, cuVSLAM, nvblox, keeper, product |
| `x650_live_map/sensors.py` | sensor list → launch plan, validated (no ROS; unit-tested) |
| `x650_live_map/status_bridge.py` | rclpy node: rates, odometry state and pose, map rate, temperature → state file |
| `x650_live_map/map_keeper.py` | rclpy node: nvblox mesh + odometry → map product on disk, `map.json`, `view.bin` |
| `x650_live_map/nav.py` | hazards, landing spots, path clearance, the 3D view (numpy/scipy; unit-tested) |
| `x650_live_map/product.py` | the map product's files, `live_map_export` |
| `x650_live_map/mesh_cdr.py` | nvblox mesh messages straight into numpy |
| `x650_live_map/replay.py` | `live_map_replay`: a native recording's depth + PX4's pose from its MAVLink log |
| `x650_live_map/state.py` | state file format `aeromosaix.live_map/1` (no ROS imports; unit-tested) |
| `scripts/run.sh` | device info via flight_recorder's helper (`device.json`, depth scale), then `ros2 launch` |

Topics: `/visual_slam/tracking/odometry`, `/visual_slam/status`, `/nvblox_node/static_map_slice`,
`/nvblox_node/static_esdf_pointcloud`, TF `map → odom → base_link`.

## Status
Built and measured on the drone 2026-12-15 ([report](reports/2026-12-15-budget.md)): with the recorder
attached, 3.9 of 8 CPU cores, GPU 11 %, 9.9 W, 67.6 °C steady, every stream recorded at 29.8 Hz.
ADR 0002 (2026-12-15): any sensor, map product, console view, hazards and landing spots; tested on
the desk (still camera), a synthetic scene, and a replay of the 2026-11-10 flight
([report](reports/2026-12-15-replay.md)).
Open: a moving daylight test (cuVSLAM, the emitter question, product size, landing/hazard results on
real ground), mount measurement, the owner's approval before the service is installed.
