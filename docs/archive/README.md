# Archive: the slam_ros plan

This repository was `slam_ros` (earlier `3D_SLAMer`): a scaffold for ZED X stereo-inertial odometry,
PX4 external vision and a post-flight metric mesh, on ROS 2 Humble. Nothing in it was built. On
2026-12-15 the project owner renamed it `live_slam_map` and moved the live map (`live_map`) into
it. The scaffold packages were removed. Their history stays in git, up to commit 347684d.

These two documents are kept for reference: the technical plan's milestones M2 (odometry), M3
(position to PX4) and M4 (local geometry) are this repository's road ahead. The rest of the plan
(the post-flight mesh, Gaussian splats) belongs to AeroSLAM.
