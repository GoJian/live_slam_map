# CLAUDE.md

- Repository `live_slam_map` (2026-12-15: slam_ros renamed, live_map moved in). `docs/archive/` is
  the old slam_ros plan, for reference only: its Humble / ZED X / OKVIS2-X choices do not apply.
  Do not rename `x650_live_map`, `/run/live-map/` or the `aeromosaix.live_map*` formats: the
  console and flight_recorder depend on them.
- Live map onboard (stage M of `../docs/decisions/0001-command-path-and-onboard-autonomy.md`).
  Conventions: `../docs/CONVENTIONS.md`. Design: `docs/decisions/0001-live-map-onboard.md`.
- ROS 2 Jazzy, system Python, colcon layout (`src/x650_live_map`). Build with `scripts/build.sh`.
- **Listen-only.** Nothing here sends MAVLink or talks to PX4. Feeding PX4 the pose (external
  vision) needs its own decision record and sign-off.
- Sensors are a list (ADR 0002): realsense / depth / lidar. nvblox takes at most 4 depth sensors and
  one lidar. The map product goes to `~/Flight_Data/maps/<run>/`, never into recording sessions.
- `map.json` (`aeromosaix.live_map.map/1`) and `view.bin` (`LMV1`) are read by the console (and the
  autonomy): change them compatibly. They describe the map; acting on them (avoidance, landing at a
  spot, OBSTACLE_DISTANCE to PX4) needs its own decision record and sign-off.
- The RealSense named `camera` in `config/live_map.yaml` must stay equal to flight_recorder's recording profile
  (`test_launch_config.py` checks it): the recorder attaches to this camera (flight_recorder ADR 0004).
- `state.json` (`aeromosaix.live_map/1`) is read by flight_recorder, the console and the autonomy;
  change it only compatibly, or with a decision record and the readers updated.
- The product's `trajectory.csv` and `manifest.json` (`aeromosaix.live_map_product/1`: header stamps,
  odom → base_link, the sensors' `mount`, `odometry.stereo`) are read by AeroSLAM to seed its tracking
  (aeroslam ADR 0006, `aeroslam/io/live_trajectory.py`): change them only with that reader updated.
- The Livox Mid-360S lidar (`driver: livox`, the main mapping sensor) is at 10.41.11.100, sending to the
  drone's 10.41.11.1 (wired port, NetworkManager "pixhawk-eth"). `scripts/build_livox.sh` builds the
  pinned SDK, `tools/livox_net` and livox_ros_driver2 into git-ignored `third_party/`; the live map
  starts the driver. `livox_net set` rewrites the lidar's stored network settings: only on request.
- Lidar IMU and clock (sensor fusion F0, 2027-01-01): `x650_lidar_imu` (C++; rclpy took a third of a
  core and dropped messages) republishes `/livox/imu` (g, frame `livox_frame` with no transform) as
  `/lidar/imu` (m/s², frame `lidar_imu_link`, transform from `lidar_link`: config `imu:` under the lidar,
  Mid-360 default position unverified). Keep `/livox/imu` unchanged: flight_recorder records it raw.
  Clock: `scripts/install_ptp.sh` installs `lidar-ptp.service` (ptp4l, gPTP L2 grandmaster, software
  timestamps, `config/lidar_ptp.cfg`); the Mid-360 ignored the default UDPv4 profile. It changes boot
  behaviour: install only with the owner's go-ahead. Sends PTP frames only, on the lidar's port.
- state.json `environment` (environment.py, 2027-01-01): indoor / outdoor / null from one lidar cloud a
  second (upward cover + walls at the lidar's height), held 5 s; the console's landing monitor picks
  its profile from it (null = indoor). Additive field; the cloud is decoded only once a second.
- Camera-lidar calibration: `tools/calib` (README there). `record_scene.py` (ROS, listen-only) writes
  scenes to `~/Flight_Data/calibration/`, never into recording sessions; `calib-solve` (uv venv, no
  ROS) prints the camera's `mount:`. Measure the lidar's own mount first.
- Only one process can open the RealSense. Stop `live-map.service` before using the camera otherwise.
- Installing the service changes the drone's boot behaviour: only with the owner's go-ahead.
