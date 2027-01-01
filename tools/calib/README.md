# Camera-lidar calibration (live map)

Finds where a RealSense sits relative to the Livox lidar, by fitting the camera's 3D points onto
the lidar's surfaces (point-to-plane ICP) in a few still scenes, and prints the camera's `mount:`
for `src/x650_live_map/config/live_map.yaml`. Listen-only: it reads the running live map's topics.

Setup once: `tools/calib/setup.sh` (uv `.venv`: numpy, scipy, pillow; no ROS inside).

## Scenes

1. Mount both sensors in their final places; let the drone warm up 10-15 min.
2. Put the drone on a stand about 1-1.5 m from a room corner, the camera facing it (add a box or a
   chair if you can). Camera depth beyond 2 m is not used (its error grows fast). One flat wall alone
   is not enough.
3. Record (drone still, about 20 s):

       . /opt/ros/jazzy/setup.bash
       python3 tools/calib/record_scene.py --camera camera          # or camera_down, ...

4. Tilt the drone about 15 deg (left, right, nose up, nose down: a block under one side) or turn it
   30-45 deg; record again. 4-5 scenes. Tilts matter: with only vertical walls in view nothing
   fixes the camera's height; tilted, the walls lean in the sensors' view and it is measured.

Scenes go to `~/Flight_Data/calibration/<date>_<camera>/scene_NN.npz` (not a recording session).

## Solve

    tools/calib/.venv/bin/calib-solve ~/Flight_Data/calibration/<date>_<camera>   # --search after a move

It prints each scene's result and the joint one, then checks:

- leaving any one scene out changes the joint result by under 0.5 deg and 1 cm,
- at least half the camera's points sit within 2 cm of the lidar's surfaces,
- no direction is barely pinned down (it names it, e.g. `yaw, y`: add surfaces facing other ways).

`overlay_before.png` / `overlay_after.png` show the lidar's points on the colour image with the
old and the new mount: edges (corners, door frames) should line up after. `result.json` keeps it all.

The lidar's own mount (base_link -> lidar_link in live_map.yaml) is taken as measured (tape or CAD):
measure it first. The camera's mount printed is that mount combined with the fitted transform. Paste
it into live_map.yaml (`measured: true`) and restart the live map (Reset map in the console).

`--search` tries rotations within +-30 deg of the guess first: use it when the camera has moved
and live_map.yaml still has the old mount. Tests: `tools/calib/.venv/bin/python -m pytest tools/calib/tests`.

# Optical flow and rangefinder cross-check (down camera)

Checks PX4's flow sensor and downward rangefinder against the down-facing RealSense (`camera_down`):
the rangefinder against the camera's depth inside its 6 deg beam (offset, scale), and the flow's
angular rate against the camera's image motion (the flow sensor's rotation against the drone, its
scale, mirrored axes, time lag). Listen-only: MAVLink from the console's copy for the recorder
(127.0.0.1:14560, free while nothing records), the camera from the running live map.

1. Drone disarmed, props off, nothing recording; a textured floor (rug, gravel, grass), lit.
2. `python3 tools/calib/record_flow.py` (ROS sourced; 60 s). Move the drone by hand at 0.4-1.5 m:
   slow sweeps forward/back and left/right, small circles, a few tilts, and hold still at 3-4
   heights for a few seconds each. Below about 0.3 m the D415 has no depth.
3. `tools/calib/.venv/bin/flow-check ~/Flight_Data/calibration/<date>_flow/run_00.npz`

It prints the rangefinder-camera difference and fit, and `flow = scale x camera, rotated N deg`.
With the down camera mounted as live_map.yaml says (image top = forward), an aligned, correct
flow sensor reads rotation 0 and scale 1. A rotation of about 90/180/270 deg points to PX4's
flow rotation setting; a scale off 1 to its flow scale factor. Nothing is changed on PX4 from
here: settings are the owner's, after a bench check. The camera's own yaw on the frame is taken
from live_map.yaml (unmeasured).
