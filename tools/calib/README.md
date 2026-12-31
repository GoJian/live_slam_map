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
