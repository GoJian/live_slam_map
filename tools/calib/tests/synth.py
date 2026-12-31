"""Synthetic still scenes: a room corner with a box, seen by a lidar and a depth camera."""
import json

import numpy as np

from lidar_camera_calib import geom as G

RNG = np.random.default_rng(7)
# camera link -> lidar: camera 12 cm ahead, 10 cm below, pitched 8 deg down, yawed 3 deg
T_TRUE = G.from_xyz_rpy([0.12, 0.01, -0.10], np.radians([1.0, 8.0, 3.0]))
T_BASE_LIDAR = G.from_xyz_rpy([0.0, 0.0, 0.15], [0, 0, 0])
K = np.array([[640.0, 0, 640], [0, 640.0, 360], [0, 0, 1]])
T_LINK_OPT = G.make_T(np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float), [0, 0, 0])   # link <- optical


def plane(origin, u, v, nu, nv, step=0.01):
    a, b = np.meshgrid(np.arange(nu) * step, np.arange(nv) * step)
    return origin + a.reshape(-1, 1) * u + b.reshape(-1, 1) * v


def corner_scene(yaw_deg=0.0, box=True):
    """Points in the lidar frame: two walls meeting 2.5 m ahead, the floor, a box. yaw turns the room."""
    pts = [plane(np.array([2.5, -2.0, -1.0]), np.array([0, 1.0, 0]), np.array([0, 0, 1.0]), 400, 250),   # front wall
           plane(np.array([-0.5, 2.0, -1.0]), np.array([1.0, 0, 0]), np.array([0, 0, 1.0]), 300, 250),   # left wall
           plane(np.array([-0.5, -2.0, -1.0]), np.array([1.0, 0, 0]), np.array([0, 1.0, 0]), 300, 400)]  # floor
    if box:
        o = np.array([1.5, -0.6, -1.0])
        pts += [plane(o, np.array([0, 1.0, 0]), np.array([0, 0, 1.0]), 50, 50),
                plane(o, np.array([1.0, 0, 0]), np.array([0, 0, 1.0]), 50, 50),
                plane(o + np.array([0, 0, 0.5]), np.array([1.0, 0, 0]), np.array([0, 1.0, 0]), 50, 50)]
    p = np.vstack(pts)
    R = G.from_xyz_rpy([0, 0, 0], [0, 0, np.radians(yaw_deg)])
    return G.apply(R, p)


def wall_scene():
    return plane(np.array([2.5, -2.0, -1.0]), np.array([0, 1.0, 0]), np.array([0, 0, 1.0]), 400, 250)


def render_depth(lidar_pts, T_lidar_cam=T_TRUE, noise=0.002, shape=(720, 1280)):
    """Depth image (uint16 mm) the camera sees of the same surfaces, with noise."""
    p_opt = G.apply(G.inv(T_LINK_OPT) @ G.inv(T_lidar_cam), lidar_pts)
    p_opt = p_opt[p_opt[:, 2] > 0.2]
    u = np.round(K[0, 0] * p_opt[:, 0] / p_opt[:, 2] + K[0, 2]).astype(int)
    v = np.round(K[1, 1] * p_opt[:, 1] / p_opt[:, 2] + K[1, 2]).astype(int)
    h, w = shape
    ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
    depth = np.full(shape, np.inf)
    np.minimum.at(depth, (v[ok], u[ok]), p_opt[ok, 2] + RNG.normal(0, noise, ok.sum()))
    depth[~np.isfinite(depth)] = 0
    return np.round(depth * 1000).astype(np.uint16)


def cam_points(lidar_pts, noise=0.002):
    """The camera's points (camera link frame) of the part in front of it."""
    c = G.apply(G.inv(T_TRUE), lidar_pts)
    c = c[(c[:, 0] > 0.3) & (np.abs(c[:, 1]) < c[:, 0] * 0.8) & (np.abs(c[:, 2]) < c[:, 0] * 0.55)]
    return c + RNG.normal(0, noise, c.shape)


def write_scene(path, lidar_pts, guess_err=(0.03, 3.0)):
    """A scene file like record_scene.py writes; the config's camera mount is off by guess_err (m, deg)."""
    T_base_cam_true = T_BASE_LIDAR @ T_TRUE
    T_base_cam_guess = T_base_cam_true @ G.from_xyz_rpy([guess_err[0], -guess_err[0], 0],
                                                        np.radians([guess_err[1], -guess_err[1], guess_err[1]]))
    lid = lidar_pts + RNG.normal(0, 0.005, lidar_pts.shape)
    np.savez_compressed(path, lidar_xyz=lid.astype(np.float32), depth=render_depth(lidar_pts), depth_scale=0.001,
                        K_depth=K, T_link_depth=T_LINK_OPT, T_base_lidar=T_BASE_LIDAR, T_base_cam=T_base_cam_guess,
                        meta=json.dumps({"camera": "camera", "gyro_max_rad_s": 0.003}))
