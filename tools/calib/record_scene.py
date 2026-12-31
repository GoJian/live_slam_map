#!/usr/bin/env python3
"""Record one still calibration scene from the running live map (listen-only; ROS 2 system Python).

    . /opt/ros/jazzy/setup.bash
    python3 tools/calib/record_scene.py --camera camera          # the front D436
    python3 tools/calib/record_scene.py --camera camera_down     # the D415 facing the ground

Keep the drone still. It collects the lidar for --lidar-seconds (the Mid-360's pattern fills in a
dense cloud), --depth-frames depth frames (per-pixel median), one colour frame, and the transforms
in force (the live map's mounts and the RealSense driver's own link -> optical frames). Each run
adds scene_NN.npz to ~/Flight_Data/calibration/<date>_<camera>/ (or --out). Then turn or move the
drone 30-45 deg / about a metre and record again: 3-5 scenes, then

    tools/calib/.venv/bin/calib-solve ~/Flight_Data/calibration/<date>_<camera>

Nothing here publishes anything or talks to the flight controller.
"""
import argparse
import json
import os
import time
import warnings
from pathlib import Path

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2
from tf2_ros import Buffer, TransformListener

DTYPES = {7: np.float32, 8: np.float64}


def cloud_xyz(msg: PointCloud2) -> np.ndarray:
    f = {x.name: x for x in msg.fields}
    n = msg.width * msg.height
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(n, msg.point_step)
    out = np.empty((n, 3), np.float32)
    for i, k in enumerate("xyz"):
        out[:, i] = buf[:, f[k].offset:f[k].offset + 4].copy().view(np.float32).ravel()
    return out[np.isfinite(out).all(axis=1) & (np.abs(out).sum(axis=1) > 0)]


def tf_matrix(t) -> np.ndarray:
    q, p = t.transform.rotation, t.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = [p.x, p.y, p.z]
    return T


class Recorder(Node):
    def __init__(self, a):
        super().__init__("calib_record_scene")
        ns = f"/{a.camera}/{a.camera}"
        self.a, self.lidar, self.depth, self.color = a, [], [], None
        self.dinfo = self.cinfo = None
        self.gyro_max, self.lidar_frame, self.t0 = 0.0, None, None
        q = qos_profile_sensor_data
        self.create_subscription(PointCloud2, a.lidar_topic, self.on_lidar, q)
        self.create_subscription(Imu, a.imu_topic, self.on_imu, q)
        self.create_subscription(Image, f"{ns}/depth/image_rect_raw", self.on_depth, q)
        self.create_subscription(CameraInfo, f"{ns}/depth/camera_info", lambda m: setattr(self, "dinfo", m), q)
        self.create_subscription(Image, f"{ns}/color/image_raw", self.on_color, q)
        self.create_subscription(CameraInfo, f"{ns}/color/camera_info", lambda m: setattr(self, "cinfo", m), q)
        self.tf = Buffer(); self.tfl = TransformListener(self.tf, self)

    def on_lidar(self, m):
        if self.t0 is None:
            self.t0 = time.monotonic()
        if time.monotonic() - self.t0 <= self.a.lidar_seconds:
            self.lidar.append(cloud_xyz(m)); self.lidar_frame = m.header.frame_id

    def on_imu(self, m):
        if self.t0 is not None:
            g = m.angular_velocity
            self.gyro_max = max(self.gyro_max, float(np.sqrt(g.x ** 2 + g.y ** 2 + g.z ** 2)))

    def on_depth(self, m):
        if self.t0 is not None and len(self.depth) < self.a.depth_frames and m.encoding in ("16UC1", "mono16"):
            self.depth.append(np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width].copy())

    def on_color(self, m):
        if self.t0 is not None and self.color is None and m.encoding in ("rgb8", "bgr8"):
            c = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
            self.color = c[:, :, ::-1].copy() if m.encoding == "bgr8" else c.copy()

    def done(self):
        return (self.t0 is not None and time.monotonic() - self.t0 > self.a.lidar_seconds
                and len(self.depth) >= self.a.depth_frames and self.dinfo is not None)

    def lookup(self, target, source):
        return tf_matrix(self.tf.lookup_transform(target, source, Time(), timeout=Duration(seconds=2.0)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", default="camera", help="the live map's RealSense name (camera, camera_down, ...)")
    ap.add_argument("--out", help="the scene set's folder (default ~/Flight_Data/calibration/<date>_<camera>)")
    ap.add_argument("--lidar-seconds", type=float, default=20.0)
    ap.add_argument("--depth-frames", type=int, default=15)
    ap.add_argument("--depth-scale", type=float, default=0.001, help="metres per depth unit (D4xx: 0.001)")
    ap.add_argument("--lidar-topic", default="/livox/lidar")
    ap.add_argument("--imu-topic", default="/livox/imu")
    ap.add_argument("--base-frame", default="base_link")
    ap.add_argument("--timeout", type=float, default=60.0)
    a = ap.parse_args()
    out = Path(a.out).expanduser() if a.out else Path.home() / "Flight_Data" / "calibration" / f"{time.strftime('%Y-%m-%d')}_{a.camera}"
    out.mkdir(parents=True, exist_ok=True)
    n = len(list(out.glob("scene_*.npz")))
    path = out / f"scene_{n:02d}.npz"

    rclpy.init()
    node = Recorder(a)
    print(f"recording scene {n} for camera {a.camera}: keep the drone still for about {a.lidar_seconds:.0f} s ...", flush=True)
    t_end = time.monotonic() + a.timeout
    while rclpy.ok() and not node.done() and time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.done():
        what = [k for k, ok in (("lidar", node.t0 is not None), (f"depth ({a.camera})", len(node.depth) > 0),
                                ("depth camera_info", node.dinfo is not None)) if not ok]
        print(f"gave up after {a.timeout:.0f} s: nothing from {', '.join(what) or 'enough frames'} "
              "(is the live map running with this camera and the lidar?)")
        rclpy.shutdown(); return 1
    cam_link, base = f"{a.camera}_link", a.base_frame
    try:
        T_base_lidar = node.lookup(base, node.lidar_frame)
        T_base_cam = node.lookup(base, cam_link)
        T_link_depth = node.lookup(cam_link, node.dinfo.header.frame_id)
        T_link_color = node.lookup(cam_link, node.cinfo.header.frame_id) if node.color is not None and node.cinfo else None
    except Exception as e:  # noqa: BLE001 - tf2 exceptions
        print(f"transform missing: {e}"); rclpy.shutdown(); return 1
    d = np.stack(node.depth).astype(np.float32)
    d[d == 0] = np.nan
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)      # pixels with no depth in any frame
        med = np.nanmedian(d, axis=0)
    depth = np.nan_to_num(med, nan=0).round().astype(np.uint16)
    raw = np.vstack(node.lidar)
    # one point per 5 mm voxel (the solver's finest level is 1 cm): 20 s would be ~3 M points otherwise
    _, keep = np.unique(np.floor(raw / 0.005).astype(np.int64), axis=0, return_index=True)
    lidar = raw[np.sort(keep)]
    meta = {"camera": a.camera, "lidar_frame": node.lidar_frame, "depth_frame": node.dinfo.header.frame_id,
            "time": time.strftime("%Y-%m-%dT%H:%M:%S"), "gyro_max_rad_s": node.gyro_max,
            "lidar_points": int(len(lidar)), "lidar_points_raw": int(len(raw)), "lidar_seconds": a.lidar_seconds, "depth_frames": len(node.depth),
            "depth_valid": float((depth > 0).mean())}
    extra = {}
    if T_link_color is not None:
        extra = {"color": node.color, "K_color": np.array(node.cinfo.k).reshape(3, 3), "T_link_color": T_link_color}
    np.savez_compressed(path, lidar_xyz=lidar, depth=depth, depth_scale=a.depth_scale,
                        K_depth=np.array(node.dinfo.k).reshape(3, 3), T_link_depth=T_link_depth,
                        T_base_lidar=T_base_lidar, T_base_cam=T_base_cam, meta=json.dumps(meta), **extra)
    os.chmod(path, 0o664)
    print(f"saved {path}: {len(lidar):,} lidar points ({len(raw):,} before thinning), depth {depth.shape[1]}x{depth.shape[0]} "
          f"({meta['depth_valid']:.0%} valid), colour {'yes' if extra else 'no'}, gyro max {node.gyro_max:.3f} rad/s")
    if node.gyro_max > 0.05:
        print("WARNING: the drone moved during the recording: record this scene again")
    print(f"next: turn or move the drone (30-45 deg or about a metre) and run again; {n + 1} scene(s) so far")
    node.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
