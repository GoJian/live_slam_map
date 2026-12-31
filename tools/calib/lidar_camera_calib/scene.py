"""One still scene from record_scene.py (scene_NN.npz) as points in the camera's link frame and
the lidar's frame. Keys (all written by record_scene.py):

  lidar_xyz      (N,3) float32  lidar points, accumulated while still, in the lidar's frame
  depth          (H,W) uint16   per-pixel median of the depth frames (0 = no depth)
  depth_scale    float          metres per depth unit
  K_depth        (3,3)          depth intrinsics (optical frame: x right, y down, z forward)
  T_link_depth   (4,4)          camera link <- depth optical frame (the driver's own TF)
  color, K_color, T_link_color  optional colour image (H,W,3 RGB) for the overlay
  T_base_lidar, T_base_cam      the mounts in force when recorded (live_map.yaml): the guess
  meta           JSON string    camera, frames, topics, time, gyro_max_rad_s, counts
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np

from . import geom as G


@dataclass
class Scene:
    path: Path
    lidar: np.ndarray           # lidar frame
    cam: np.ndarray             # camera link frame
    T_base_lidar: np.ndarray
    T_base_cam: np.ndarray
    meta: dict
    color: Optional[np.ndarray] = None
    K_color: Optional[np.ndarray] = None
    T_link_color: Optional[np.ndarray] = None

    @property
    def guess(self) -> np.ndarray:
        """camera link -> lidar, from the mounts in force when recorded."""
        return G.inv(self.T_base_lidar) @ self.T_base_cam


def depth_points(depth: np.ndarray, scale: float, K: np.ndarray, min_m: float, max_m: float) -> np.ndarray:
    v, u = np.nonzero(depth)
    z = depth[v, u].astype(np.float64) * scale
    ok = (z >= min_m) & (z <= max_m)
    u, v, z = u[ok], v[ok], z[ok]
    x = (u - K[0, 2]) * z / K[0, 0]
    y = (v - K[1, 2]) * z / K[1, 1]
    return np.stack([x, y, z], axis=1)


def load(path: Path, min_m: float = 0.3, max_m: float = 4.0, lidar_min_m: float = 0.5) -> Scene:
    d = np.load(path, allow_pickle=False)
    opt = depth_points(d["depth"], float(d["depth_scale"]), d["K_depth"], min_m, max_m)
    cam = G.apply(d["T_link_depth"], opt)
    lid = d["lidar_xyz"].astype(np.float64)
    lid = lid[np.linalg.norm(lid, axis=1) >= lidar_min_m]          # not the drone itself
    has_color = "color" in d.files and d["color"].size > 0
    return Scene(path=Path(path), lidar=lid, cam=cam, T_base_lidar=d["T_base_lidar"], T_base_cam=d["T_base_cam"],
                 meta=json.loads(str(d["meta"])),
                 color=d["color"] if has_color else None, K_color=d["K_color"] if has_color else None,
                 T_link_color=d["T_link_color"] if has_color else None)
