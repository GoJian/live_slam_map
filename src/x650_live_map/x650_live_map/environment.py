"""Indoor or outdoor, from one lidar cloud a second (pure numpy; the status bridge feeds it).

The Mid-360 sees 360 deg around and from 7 deg below to 52 deg above level. Indoors a ceiling
returns in nearly every upward direction and walls close all round (returns at the lidar's own height in every direction); outdoors the sky returns
nothing. Classes: "indoor", "outdoor", or None (uncertain: a carport, trees, a doorway); a new
class must hold for hold_s before it is reported. Also the ceiling height above the lidar.
Readers (the console's landing monitor) treat None as indoor.
"""
from __future__ import annotations

from typing import Optional

import numpy as np

UP_EL = (30.0, 52.0)       # deg: the upward band of the Mid-360's view
UP_RANGE_M = 10.0
SIDE_Z = (-0.3, 0.8)       # m around the lidar's height: walls return here, a floor or a roof never
SIDE_RANGE_M = 15.0        # horizontal
AZ_BINS, EL_BINS = 36, 4
INDOOR = {"up": 0.6, "side": 0.7}
OUTDOOR_UP = 0.3


def measure(xyz: np.ndarray) -> dict:
    """Upward cover, enclosure and ceiling height from lidar-frame points (level mount)."""
    p = xyz[np.isfinite(xyz).all(axis=1)]
    r = np.linalg.norm(p, axis=1)
    p, r = p[r > 0.3], r[r > 0.3]                       # the drone itself
    if len(p) < 100:
        return {"up": None, "side": None, "ceiling_m": None, "points": int(len(p))}
    el = np.degrees(np.arcsin(np.clip(p[:, 2] / r, -1, 1)))
    az = (np.degrees(np.arctan2(p[:, 1], p[:, 0])) + 360) % 360
    ab = (az / (360 / AZ_BINS)).astype(int) % AZ_BINS

    def cover(lo, hi, rmax, el_bins):
        m = (el >= lo) & (el < hi) & (r < rmax)
        eb = np.clip(((el[m] - lo) / ((hi - lo) / el_bins)).astype(int), 0, el_bins - 1)
        return len(set(zip(ab[m].tolist(), eb.tolist()))) / (AZ_BINS * el_bins)

    up = cover(*UP_EL, UP_RANGE_M, EL_BINS)
    horiz = np.hypot(p[:, 0], p[:, 1])
    wall = (p[:, 2] > SIDE_Z[0]) & (p[:, 2] < SIDE_Z[1]) & (horiz < SIDE_RANGE_M)
    side = len(set(ab[wall].tolist())) / AZ_BINS
    high = p[(el > 40) & (r < UP_RANGE_M)]
    ceiling = float(np.median(high[:, 2])) if len(high) >= 20 else None
    return {"up": round(up, 3), "side": round(side, 3),
            "ceiling_m": round(ceiling, 2) if ceiling is not None else None, "points": int(len(p))}


def classify(m: dict) -> Optional[str]:
    if m.get("up") is None:
        return None
    if m["up"] >= INDOOR["up"] and m["side"] >= INDOOR["side"]:
        return "indoor"
    if m["up"] <= OUTDOOR_UP:
        return "outdoor"
    return None


class Environment:
    def __init__(self, hold_s: float = 5.0):
        self.hold_s = hold_s
        self.cls: Optional[str] = None
        self._cand, self._since = None, None
        self.last: dict = {}
        self.t: Optional[float] = None

    def update(self, xyz: np.ndarray, t: float) -> dict:
        m = measure(xyz)
        c = classify(m)
        if c != self._cand:
            self._cand, self._since = c, t
        if c != self.cls and t - self._since >= self.hold_s:
            self.cls = c
        self.last, self.t = m, t
        return self.report(t)

    def report(self, t: float, stale_s: float = 5.0) -> Optional[dict]:
        if self.t is None:
            return None
        fresh = t - self.t < stale_s
        return dict(self.last, **{"class": self.cls if fresh else None, "source": "lidar",
                                  "age_s": round(t - self.t, 1)})


def cloud_xyz(msg) -> np.ndarray:
    """x, y, z (float32) out of a sensor_msgs/PointCloud2."""
    f = {x.name: x for x in msg.fields}
    n = msg.width * msg.height
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(n, msg.point_step)
    out = np.empty((n, 3), np.float32)
    for i, k in enumerate("xyz"):
        out[:, i] = buf[:, f[k].offset:f[k].offset + 4].copy().view(np.float32).ravel()
    return out
