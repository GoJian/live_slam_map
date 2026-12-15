# Archive: the slam_ros plan and its M0–M3 work

This repository was `slam_ros` (earlier `3D_SLAMer`): stereo-inertial odometry for PX4 and a
post-flight metric mesh, planned for a ZED X with OKVIS2-X on ROS 2 Humble. On 2026-12-15 the
project owner renamed it `live_slam_map` and moved the live map (`live_map`) into it. The scaffold
packages on `main` were removed; their history stays in git up to commit 347684d.

**The work that was built is on branch `m0-m3-foundation-px4-sitl`** (local name `slam_ros-m0-m3`,
6c1e4ac, 2026-10-27, never merged into main). It has about 7,800 lines, tested only in simulation:
- `x650_px4_bridge` (C++): the camera position to PX4's EKF2 as external vision, over uXRCE-DDS
  (`/fmu/in/vehicle_visual_odometry`), with frame conversion, time mapping and a max-age check.
  Decision 0004 on that branch.
- `x650_estimator_adapter`: any estimator's odometry into one `map -> odom -> base_link`, with
  jumps and resets handled.
- `x650_sim`: a fake visual odometry (Gazebo ground truth + noise, drift, latency, faults), a PX4
  SITL flight test and `reports/2026-10-27_m3_sitl.md` (jumps, dropouts, resets, latency).
- `x650_evaluation`, `x650_recording`, `x650_camera` (USB/V4L2), `x650_description`, `x650_common`.

It is the starting point for giving PX4 the live map's position (plan milestone M3). That sends
data to the flight controller, so using it on the drone needs its own decision record, simulator
tests and the owner's sign-off. It also needs a port from Humble to Jazzy.

These two documents are kept for reference: the technical plan's M2 (odometry), M3 (position to
PX4) and M4 (local geometry) are this repository's road ahead. The rest of the plan (the post-flight
mesh, Gaussian splats) belongs to AeroSLAM.
