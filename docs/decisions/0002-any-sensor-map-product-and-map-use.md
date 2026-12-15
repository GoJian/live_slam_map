# ADR 0002: Any depth sensor, the map kept on disk, the map in the console, and what the map tells the autonomy

Status: **built and tested 2026-12-15** (unit tests; on the drone with the D415, still on a desk;
synthetic scene in the console; replay of the 2026-11-10 flight, `reports/2026-12-15-replay.md`). Listen-only like ADR 0001. Acting on the map is not part of this
record (see "Using the map to fly").

## Context

The project owner, 2026-12-15: the live map should work with any depth camera or lidar (the ZED X
may be too heavy; a lidar or several depth cameras are likely). Show it in the console's Camera &
sensors panel, on the right half. The live map lives in limited GPU memory, but keep the full mapping
product on disk for post-processing into better maps. Use the 3D map for navigation, hazard
avoidance and autonomous landing.

## Decision

### 1. Sensors are a list (`sensors:` in config/live_map.yaml; x650_live_map/sensors.py)

| type | driver | into nvblox |
|---|---|---|
| `realsense` | realsense2_camera inside the container, namespace `/<name>/<name>`, frames `<name>_*` | its depth |
| `depth` | any driver outside (ToF, stereo, ZED, ...): depth image (16UC1 mm / 32FC1 m) + camera_info | that image |
| `lidar` | any driver outside: one `PointCloud2`; width, height, vertical FOV | nvblox's lidar input |

- nvblox takes up to 4 depth sensors and one lidar; more is refused at start with a clear error
  (several lidars need merging into one cloud first).
- Each sensor may have a `mount` (`base_link` → its frame), or none if its driver publishes the
  transform. The state file lists every mapped sensor whose mount is not measured.
- `odometry:` is cuVSLAM on one RealSense's IR pair, or an external `nav_msgs/Odometry` (for a
  lidar-only drone: a lidar odometry, or PX4's estimate brought in by a separate, signed-off path).
- The RealSense named `camera` is still the one flight_recorder records and attaches to (its topics
  are fixed in the recorder's launch file). The old single-camera config is still accepted.

### 2. The map product on disk (x650_live_map/product.py)

nvblox forgets beyond `map_clearing_radius_m` (60 m) to keep GPU memory bounded. The new map keeper
node keeps everything else on disk, one folder per live-map run in `~/Flight_Data/maps/<start time>/`.
These are never added to recording sessions; that is the recorder's contract.

| file | what | why |
|---|---|---|
| `trajectory.csv` | every odometry pose (30 Hz), stamped with the message header | same clock as the recorded camera frames: a recording plus this trajectory can be re-integrated at any voxel size, and AeroSLAM seeds its tracking with it (aeroslam ADR 0006, since 2026-12-15): a contract, change only with that reader |
| `mesh/blocks.bin` | the surface as nvblox meshed it, by 0.8 m block, append-only, newest wins; changed blocks flushed every 10 s | the whole flight's map, including what the GPU forgot; crash-safe (a torn last record is skipped) |
| `nvblox/snap_*.nvblx` | nvblox's own TSDF map of the area it holds, every 120 s | re-meshing, re-loading into nvblox |
| `nvblox/final_2d.png/.yaml` | nvblox's 2D occupancy map at stop (ROS map format) | navigation tools |
| `manifest.json` | `aeromosaix.live_map_product/1`: sensors, mounts, voxel size, counts, start/end, why writing stopped | |

- Writing stops below `min_free_gb` (20 GB) and says so in the console. Mapping goes on.
- `live_map_export <run>` writes the newest surface as one PLY.
- Size: the trajectory is about 2 kB/s. The surface depends on what is seen; it will be measured in
  the first moving test.
- **Higher-quality maps come from the recordings.** The raw 30 Hz depth, colour and IR are in the
  session the recorder writes (attached to the live map). This product adds the pose and the live
  surface for the same time.

### 3. The map in the console (flight_console)

The Camera & sensors panel is split vertically:
- **Left half:** the camera, as before.
- **Right half:** the live map. The page draws it with a small WebGL viewer of its own
  (`static/livemap.js`, about 300 lines, no library, no CDN).
  - The drone writes `/run/live-map/view.bin` once a second: map points within 30 m, 20 cm apart,
    at most 60 000, as int16 cm, about 350 kB at most. The console serves it with an ETag, so an
    unchanged map is not resent.
  - The page fetches it only while the panel is on screen and the map runs.
  - It shows points coloured by height, the drone and its heading, the path flown, home, and landing
    spots. There is a 3D view (drag, zoom) and a top view (heading up).
- Cards under the map: tracking, nearest obstacle (with direction), height above the surface, landing
  spots, map on disk.

The console only reads the live map's files: it starts nothing and imports no ROS. While the live map
runs, the console's Preview does not start its own camera; it shows the live map's streams.

### 4. What the map says (x650_live_map/nav.py, `/run/live-map/map.json`, once a second)

- **Hazards:**
  - the horizontal distance to the nearest surface within ±1 m of the drone's height, in 8 sectors
    relative to its heading;
  - the clearance above;
  - the height above the surface below;
  - the nearest surface in 3D.
- **Landing spots:** built from a top-surface grid (the highest point per 25 cm cell) within 25 m.
  - A pad of 1 m radius qualifies when:
    - at least 85 % of it has been seen;
    - its highest and lowest points are within 15 cm of each other (so nothing stands on it or hangs
      over it);
    - its fitted slope is at most 10°;
    - nothing within 2 m of its edge stands 0.5 m taller;
    - it is at least 1 m below the drone.
  - The best 5 are listed, 2 m apart, scored by flatness, coverage and nearness.
- **Home:** the distance to the map origin (where the live map started, normally the take-off spot)
  and the clearance along the straight line to it at the current height.
- Cost: about 110 ms of one core once a second, for a 360 000-point map.

These describe the map; nothing decides or commands. "Up" is only right once the mounts are measured
and cuVSLAM started with the drone level. Unseen space is not counted as an obstacle: the coverage
figures say how much was seen.

### 5. Remembering beyond what nvblox keeps (changed after the replay test)

nvblox's TSDF decay stays at its default: it is how nvblox frees the free-space blocks it allocates
in view (with decay off, a 5-minute replay ran the GPU out of memory). Remembering is the map
keeper's job:
- When nvblox drops a surface block that no mapped sensor is looking at (range and a 30° cone per
  depth sensor; all round for a lidar), the keeper keeps it in memory, and on disk.
- When a sensor is looking at that place, the removal is real (the space was seen empty).

Ghosts of moved objects may stay, which is the safe side for hazards and landing.

### 6. Replay of old flights (`live_map_replay`, `config/replay_native.yaml`)

The native recordings (depth + colour about 7 Hz, no IR) are replayed with PX4's pose from the
session's MAVLink log, through the `depth` sensor and external odometry. Time alignment uses the
files' last writes, refined by yaw-rate matching. Results: `reports/2026-12-15-replay.md`.

### 7. Running from boot (2026-12-15, the owner's go-ahead)

`live-map.service` starts the live map at boot, so the map exists before take-off with no one
pressing start. Two changes made that safe for a drone left powered on:
- **The camera:** `scripts/run.sh` waits while another process holds the RealSense
  (`scripts/camera_holders.sh`: its USB and video nodes, through sysfs and fuser). That happens when
  a recording started while the live map was down, so flight_recorder opened the camera itself.
  Without the wait the service would fail and restart every 5 s until that recording ended. If the
  live map dies during a flight, the recording's camera part ends (flight_recorder ADR 0004), the
  camera is free, and the live map is back about 5 s later.
- **The disk:** the run's folder in `~/Flight_Data/maps` is created at the drone's first movement
  (`product.Activity`: moved 0.5 m or turned 20°; jumps faster than 15 m/s, such as cuVSLAM starting
  up, do not count). Snapshots are written only while moving, plus one when the drone stops for
  60 s (a hover counts as still). The trajectory stays at full rate once the folder exists: about
  9 MB an hour, and re-integrating a recording needs every pose. nvblox's 2D map at stop goes to
  `/run/live-map/final_2d.*` (the product's folder may not exist). The console shows "starts when
  the drone moves".

## Using the map to fly (not built: each needs its own decision record, SITL tests and sign-off)

Record 0001 already names the map as an input to the RC-loss decision (stage A: "distance and
obstacles on the way", "landing-spot quality"). In order of increasing authority:

1. **A0 (listen-only):** autonomy_manager reads `map.json` and logs what it would do: land here,
   land at spot N, or return because the way home is clear. It is compared in replays and shadow
   flights.
2. **PX4 collision prevention:** send `OBSTACLE_DISTANCE` (72 sectors) from the map to PX4. PX4's own
   Collision Prevention (`CP_DIST`) then stops the pilot from flying into what the map sees, in
   Position mode. This is a new MAVLink output and a PX4 parameter change.
3. **A1, landing at a chosen spot on RC loss:** a reposition to the spot, then Land. This needs the
   map's odom frame tied to PX4's local frame (external vision, or a measured alignment), and new
   commands in fc-command's allow-list.
4. **Avoidance along a route** (offboard setpoints or a planner): the largest step, after the above.

## Consequences

- `state.json` gains `sensors` and `keeper` (additive, schema unchanged). `profile` gains `name` and
  `namespace`; the recorder's tests pass and a real attached recording was re-run (641 frame sets in
  21 s).
- One more Python node (the map keeper) and a little disk per run.
- Open:
  - a moving test (handheld, daylight), to measure the product's size, the mesh rate and how the
    landing and hazard results look on real ground;
  - the mounts;
  - the emitter question from ADR 0001.
