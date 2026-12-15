"""What the map says about flying and landing (live_map ADR 0002). numpy/scipy only, no ROS.

Inputs are the map's surface points (nvblox mesh vertices, odom frame, z up) and the drone's
position and heading. Everything here describes the map; nothing decides or commands. The
autonomy (record 0001, stage A) reads these results; acting on them is its decision record.

z is "up" only if the sensor mounts are measured and cuVSLAM started with the drone level:
the state file reports unmeasured mounts.
"""
from __future__ import annotations

import json
import math
import struct
from typing import Dict, List, Optional

import numpy as np
from scipy import ndimage

SECTORS = ("front", "front_left", "left", "back_left", "back", "back_right", "right", "front_right")
VIEW_MAGIC = b"LMV1"


def _r(x, nd=2):
    return None if x is None else round(float(x), nd)


def near(points: np.ndarray, pos, radius: float) -> np.ndarray:
    """Points within a horizontal radius of pos."""
    if len(points) == 0:
        return points
    d = points[:, :2] - np.asarray(pos[:2], dtype=np.float32)
    return points[np.einsum("ij,ij->i", d, d) <= radius * radius]


def hazards(points: np.ndarray, pos, yaw_rad: float, radius: float = 15.0,
            band_m: float = 1.0, body_r: float = 0.8) -> dict:
    """Nearest surface around the drone.

    sectors: horizontal distance to the nearest point within +-band_m of the drone's height, in
    eight 45-degree sectors relative to its heading (front = +x of base_link).
    up_m / down_m: clearance above / below, inside a column of radius body_r (down_m is the
    height above the surface below, from the map). nearest_m: the nearest point in 3D."""
    out = {"radius_m": radius, "nearest_m": None, "up_m": None, "down_m": None,
           "sectors": {k: None for k in SECTORS}, "points": 0}
    p = near(points, pos, radius)
    out["points"] = int(len(p))
    if len(p) == 0:
        return out
    rel = p - np.asarray(pos, dtype=np.float32)
    d3 = np.sqrt(np.einsum("ij,ij->i", rel, rel))
    out["nearest_m"] = _r(d3.min())
    c, s = math.cos(-yaw_rad), math.sin(-yaw_rad)
    bx, by = c * rel[:, 0] - s * rel[:, 1], s * rel[:, 0] + c * rel[:, 1]
    dh = np.hypot(bx, by)
    level = np.abs(rel[:, 2]) <= band_m
    if level.any():
        ang = np.arctan2(by[level], bx[level])                      # 0 = front, + = left
        sec = np.floor((ang + math.pi / 8) / (math.pi / 4)).astype(int) % 8
        dl = dh[level]
        for i, k in enumerate(SECTORS):
            m = sec == i
            if m.any():
                out["sectors"][k] = _r(dl[m].min())
    col = dh <= body_r
    up, down = col & (rel[:, 2] > 0), col & (rel[:, 2] <= 0)
    if up.any():
        out["up_m"] = _r(rel[up, 2].min())
    if down.any():
        out["down_m"] = _r(-rel[down, 2].max())
    return out


def segment_clearance(points: np.ndarray, a, b, radius: float = 10.0) -> Optional[float]:
    """Smallest distance from the map's points to the straight segment a-b (None: nothing within
    `radius` of it, i.e. clear as far as the map has seen)."""
    if len(points) == 0:
        return None
    a, b = np.asarray(a, dtype=np.float32), np.asarray(b, dtype=np.float32)
    lo, hi = np.minimum(a, b) - radius, np.maximum(a, b) + radius
    p = points[np.all((points >= lo) & (points <= hi), axis=1)]
    if len(p) == 0:
        return None
    ab = b - a
    L2 = float(ab @ ab)
    t = np.clip(((p - a) @ ab) / L2, 0, 1) if L2 > 0 else np.zeros(len(p))
    d = np.linalg.norm(p - (a + t[:, None] * ab), axis=1)
    m = float(d.min())
    return _r(m) if m <= radius else None


def _disk(r_cells: int) -> np.ndarray:
    y, x = np.mgrid[-r_cells:r_cells + 1, -r_cells:r_cells + 1]
    return (x * x + y * y) <= r_cells * r_cells


def landing_sites(points: np.ndarray, pos, *, radius_m: float = 1.0, search_radius_m: float = 25.0,
                  cell_m: float = 0.25, max_step_m: float = 0.15, max_slope_deg: float = 10.0,
                  min_coverage: float = 0.85, clearance_m: float = 2.0, obstacle_m: float = 0.5,
                  count: int = 5, below_m: float = 1.0) -> dict:
    """Flat, fully seen, unobstructed pads near the drone, best first.

    A top-surface grid (highest point per cell) is built around the drone. A pad of radius_m is a
    candidate where: the share of its cells seen >= min_coverage; its highest minus lowest top
    surface <= max_step_m (so nothing stands on it, and nothing hangs over it: the top surface is
    the highest point); the plane fitted to it is within max_slope_deg; nothing within
    clearance_m of its edge is more than obstacle_m above it; and it is at least below_m below
    the drone. Score (0..1) favours flatness, coverage and nearness."""
    res = {"sites": [], "cells_seen": 0, "search_radius_m": search_radius_m, "pad_radius_m": radius_m}
    p = near(points, pos, search_radius_m)
    if len(p) < 10:
        return res
    n = int(math.ceil(search_radius_m / cell_m))
    size = 2 * n + 1
    ox, oy = float(pos[0]) - n * cell_m, float(pos[1]) - n * cell_m
    ix = np.floor((p[:, 0] - ox) / cell_m).astype(int)
    iy = np.floor((p[:, 1] - oy) / cell_m).astype(int)
    ok = (ix >= 0) & (ix < size) & (iy >= 0) & (iy < size)
    ix, iy, z = ix[ok], iy[ok], p[ok, 2]
    top = np.full((size, size), -np.inf, dtype=np.float32)
    np.maximum.at(top, (iy, ix), z)
    seen = np.isfinite(top)
    res["cells_seen"] = int(seen.sum())
    rc = max(1, int(round(radius_m / cell_m)))
    pad = _disk(rc)
    coverage = ndimage.convolve(seen.astype(np.float32), pad.astype(np.float32) / pad.sum(), mode="constant")
    hi = ndimage.maximum_filter(np.where(seen, top, -np.inf), footprint=pad, mode="constant", cval=-np.inf)
    lo = ndimage.minimum_filter(np.where(seen, top, np.inf), footprint=pad, mode="constant", cval=np.inf)
    step = hi - lo
    ring = 2 * (rc + max(1, int(round(clearance_m / cell_m)))) + 1     # square: separable, fast, conservative
    around = ndimage.maximum_filter(np.where(seen, top, -np.inf), size=ring, mode="constant", cval=-np.inf)
    with np.errstate(invalid="ignore"):               # -inf - -inf where nothing is seen
        cand = (seen & (coverage >= min_coverage) & (step <= max_step_m) & (around - hi <= obstacle_m)
                & (hi <= float(pos[2]) - below_m))
    yy, xx = np.nonzero(cand)
    if len(yy) == 0:
        return res
    cx, cy = ox + (xx + 0.5) * cell_m, oy + (yy + 0.5) * cell_m
    dist = np.hypot(cx - pos[0], cy - pos[1])
    score = (0.45 * (1 - step[yy, xx] / max_step_m) + 0.25 * (coverage[yy, xx] - min_coverage) / max(1e-6, 1 - min_coverage)
             + 0.30 * (1 - np.clip(dist / search_radius_m, 0, 1)))
    order = np.argsort(-score)
    sites: List[dict] = []
    for k in order:
        x, y = float(cx[k]), float(cy[k])
        if any(math.hypot(x - s["x"], y - s["y"]) < 2 * radius_m for s in sites):
            continue
        r0, c0 = yy[k], xx[k]
        win = top[r0 - rc:r0 + rc + 1, c0 - rc:c0 + rc + 1]
        m = pad[:win.shape[0], :win.shape[1]] & np.isfinite(win) if win.shape == pad.shape else None
        if m is None or m.sum() < 3:
            continue
        gy, gx = np.nonzero(m)
        A = np.c_[gx * cell_m, gy * cell_m, np.ones(len(gx))]
        coef, *_ = np.linalg.lstsq(A, win[m].astype(np.float64), rcond=None)
        slope = math.degrees(math.atan(math.hypot(coef[0], coef[1])))
        if slope > max_slope_deg:
            continue
        sites.append({"x": _r(x), "y": _r(y), "z": _r(np.median(win[m])), "dist_m": _r(dist[k], 1),
                      "step_m": _r(step[r0, c0], 3), "slope_deg": _r(slope, 1),
                      "coverage": _r(coverage[r0, c0]), "score": _r(score[k])})
        if len(sites) >= count:
            break
    res["sites"] = sites
    return res


def decimate(points: np.ndarray, voxel: float) -> np.ndarray:
    if len(points) == 0:
        return points
    k = np.floor(points / voxel).astype(np.int64) + (1 << 20)        # +-100 km at 0.1 m: one int64 key
    keys = (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]
    _, first = np.unique(keys, return_index=True)
    return points[np.sort(first)]


def view_bytes(points: np.ndarray, pos, meta: dict, *, radius: float = 30.0, voxel: float = 0.2,
               max_points: int = 60000) -> bytes:
    """The console's 3D view: b"LMV1", uint32 JSON length, JSON, then int16 x,y,z per point in
    centimetres from `origin` (pos rounded to the metre; JSON gives origin, scale, n)."""
    p = decimate(near(points, pos, radius), voxel)
    if len(p) > max_points:
        p = p[np.linspace(0, len(p) - 1, max_points).astype(int)]
    origin = [float(round(v)) for v in pos[:3]]
    q = np.clip(np.round((p - np.asarray(origin, dtype=np.float32)) * 100.0), -32767, 32767).astype("<i2")
    head = dict(meta, origin=origin, scale=0.01, n=int(len(q)))
    js = json.dumps(head, separators=(",", ":")).encode()
    return VIEW_MAGIC + struct.pack("<I", len(js)) + js + q.tobytes()


def read_view(buf: bytes):
    """(meta, points float32 (n,3) in the odom frame). For tests and tools."""
    if buf[:4] != VIEW_MAGIC:
        raise ValueError("not a live map view")
    (n,) = struct.unpack_from("<I", buf, 4)
    meta = json.loads(buf[8:8 + n])
    q = np.frombuffer(buf, dtype="<i2", offset=8 + n).reshape(-1, 3)
    return meta, q.astype(np.float32) * meta["scale"] + np.asarray(meta["origin"], dtype=np.float32)



# ---- what the sensors can see now (the keeper's rule for blocks nvblox drops) -------------------------
def rot_rpy(r: float, p: float, y: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def rot_quat(w: float, x: float, y: float, z: float) -> np.ndarray:
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def sensor_views(sensors: List[dict], nvblox_cfg: dict, cone_deg: float = 30.0) -> List[dict]:
    """For each mapped sensor: its viewing axis in base_link, range and cone (None = all round).
    Depth sensors look along x of their mount frame, or z when the frame is an optical frame
    (`forward:` overrides). A sensor without a mount is taken as looking forward from base_link."""
    depth_r = float(nvblox_cfg.get("static_mapper.projective_integrator_max_integration_distance_m", 7.0))
    lidar_r = float(nvblox_cfg.get("static_mapper.lidar_projective_integrator_max_integration_distance_m", 10.0))
    out = []
    for s in sensors:
        if not s.get("map", True):
            continue
        m = s.get("mount") or {"rpy": [0.0, 0.0, 0.0]}
        R = rot_rpy(*[float(v) for v in m["rpy"]])
        if s["type"] == "lidar":
            out.append({"name": s["name"], "axis": R @ np.array([1.0, 0, 0]), "range": lidar_r, "cone": None})
            continue
        fwd = s.get("forward") or ("z" if str(s.get("frame", "")).endswith("optical_frame") else "x")
        axis = R @ (np.array([0, 0, 1.0]) if fwd == "z" else np.array([1.0, 0, 0]))
        out.append({"name": s["name"], "axis": axis, "range": depth_r, "cone": math.radians(cone_deg)})
    return out


def in_view(centers: np.ndarray, pos, quat_wxyz, views: List[dict]) -> np.ndarray:
    """Which points a mapped sensor is looking at now (inside its range and cone)."""
    c = np.atleast_2d(np.asarray(centers, dtype=np.float64))
    d = c - np.asarray(pos, dtype=np.float64)
    dist = np.linalg.norm(d, axis=1)
    Rb = rot_quat(*quat_wxyz)
    seen = np.zeros(len(c), bool)
    for v in views:
        ok = dist <= v["range"]
        if v["cone"] is not None:
            a = Rb @ v["axis"]
            cosang = (d @ a) / np.maximum(dist, 1e-6)
            ok &= cosang >= math.cos(v["cone"])
        seen |= ok
    return seen
