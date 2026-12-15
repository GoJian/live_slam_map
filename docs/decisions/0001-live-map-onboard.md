# 0001: Live map onboard: RealSense, cuVSLAM and nvblox in one always-on service

Date: 2026-12-15 · Status: built and measured; waiting for the owner's approval (stage M of workspace
record 0001)

## Context
Workspace record 0001 (section 5) asks for a map built in real time from the camera, for the
autonomy's decisions (where it is, where it is safe to land), with AeroSLAM staying the post-flight
product. Gate for stage M: it runs at the same time as the recorder, within the CPU/GPU/thermal
budget, and is listen-only.

The drone has one RealSense D415 (no IMU), and only one process can open it. Until now
flight_recorder opened it only while recording (its ADR 0002). slam_ros is the long-term plan for a
different rig (ZED X, OKVIS2-X), so this is a separate small component for the hardware on the drone.
(2026-12-15: slam_ros was retired and renamed `live_slam_map`; this component moved into it.)

## Decision
- **One container, always on** (`live-map.service`, `scripts/run.sh`): `realsense2_camera`
  (same namespace, node name and profile as flight_recorder: depth, colour, both IR at
  1280×720×30), Isaac ROS **cuVSLAM** (stereo visual odometry on the IR pair, `tracking_mode 0`,
  `odom → base_link`) and **nvblox** (TSDF/ESDF from depth, 10 cm voxels, 8 m integration range,
  map cleared beyond 60 m so memory stays bounded), with intra-process communication.
- **The recorder attaches** while it records: it loads rosbag2's recorder into this container and
  unloads it to stop (flight_recorder ADR 0004). Same topics, same files; the camera never restarts.
- **Status bridge** (rclpy, system Python): writes `/run/live-map/state.json`
  (`aeromosaix.live_map/1`) at 2 Hz: per-stream rates, odometry state, rate and pose, map rate,
  the hottest thermal zone, the container name and the camera profile. Big messages are taken
  serialized, never decoded. Everything outside ROS reads this file, never rclpy.
- **Camera mount**: `base_link → camera_link` comes from `live_map.yaml`; it is not measured yet
  (identity), and the state says so (`mount_measured: false`).
- **Listen-only**: nothing in this component publishes MAVLink or talks to PX4. Feeding PX4 the
  camera pose (external vision) is a separate decision.
- **Emitter unchanged** (`emitter_enabled: 1`, as recorded so far).

## Budget (2026-12-15, MAXN_SUPER, indoors, dark, camera still): `reports/2026-12-15-budget.md`

| run | CPU (cores of 8) | GPU | RAM | power (VDD_IN) | hottest |
|---|---|---|---|---|---|
| recorder alone (camera + MCAP) | 3.3 | 0 % | 3.7 GB | 8.9 W | 65.3 °C |
| live map alone | 2.9 | 19 % | 3.8 GB | 8.7 W | 65.0 °C |
| live map + recorder attached, 5 min | 3.9 (max 5) | 11 % (max 39) | 4.2 GB | 9.9 W | 67.6 °C, flat |

All four streams recorded at 29.8–29.9 Hz while the map ran (9048 frame sets in 5 min); odometry
29.8 Hz, map 4.8 Hz; AeroSLAM extracts the attached recording with 0 frame-number gaps.

## Consequences and open items
- The live map holds the camera from boot. `flight-recorder check` reports the camera from the
  state file instead of opening it. To use the camera any other way, stop the service.
- **cuVSLAM in the dark tracks the projector's dot pattern.** The pattern moves with the camera, so
  near surfaces it would understate motion. Before the autonomy (A0) uses the pose: a daylight
  handheld walk with the emitter on and off, compared with GPS; then decide emitter off in flight
  (the D415's passive stereo works in sunlight) or emitter on/off interleaving. Either changes what
  is recorded, so it needs the owner's choice.
- Outdoor heat (sun, no airflow while hovering) is not measured; the state file carries the
  temperature so the console and autonomy can watch it.
- Measure the camera mount and set `mount.measured: true`.
