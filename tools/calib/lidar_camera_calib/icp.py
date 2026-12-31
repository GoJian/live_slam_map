"""Point-to-plane ICP: the camera's points (source) onto the lidar's dense, still cloud (target).

Several scenes can be solved jointly (one transform, all scenes' residuals together). The 6x6
normal matrix also tells whether the scenes pin down every direction (degeneracy)."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import List

import numpy as np
from scipy.spatial import cKDTree

from . import geom as G

LEVELS = ((0.08, 0.40), (0.04, 0.15), (0.02, 0.06), (0.01, 0.03))   # (voxel m, max match distance m)
AXES = ("roll", "pitch", "yaw", "x", "y", "z")


@dataclass
class Target:
    """The lidar cloud with normals, kept at each ICP level's voxel size."""
    levels: list = field(default_factory=list)      # [(points, normals, tree)]

    @classmethod
    def build(cls, lidar: np.ndarray, levels=LEVELS) -> "Target":
        t = cls()
        for vox, _ in levels:
            p = G.voxel_down(lidar, vox / 2)
            n, flat = G.normals(p, k=16)
            keep = flat > 0.6                          # planar neighbourhoods only
            p, n = p[keep], n[keep]
            t.levels.append((p, n, cKDTree(p)))
        return t


@dataclass
class Result:
    T: np.ndarray
    fitness: float              # share of camera points within 2 cm of the lidar surface
    rmse_m: float               # point-to-plane RMS of those points
    H: np.ndarray               # 6x6 normal matrix at the last level (rotation rad, translation m)
    n_points: int


def _system(T, src, tgt, max_d):
    p, n, tree = tgt
    q = G.apply(T, src)
    d, j = tree.query(q, distance_upper_bound=max_d)
    ok = np.isfinite(d)
    q, nn, qq = q[ok], n[j[ok]], p[j[ok]]
    r = np.einsum("ij,ij->i", q - qq, nn)
    J = np.hstack([np.cross(q, nn), nn])            # d r / d [rotvec, t] at the current estimate
    if len(r) == 0:
        return J, r, r, 0
    s = max(np.median(np.abs(r)) * 1.5, 0.003)      # Huber weights
    w = np.where(np.abs(r) <= s, 1.0, s / np.abs(r))
    return J, r, w, len(r)


def solve(T0: np.ndarray, scenes: List[tuple], levels=LEVELS, iters: int = 25, fix=()) -> Result:
    """scenes: [(camera points, Target)]. Returns the transform camera -> lidar.
    fix: translation axes ("x", "y", "z", lidar frame) held at T0's value (a taped measurement the
    scenes cannot determine, e.g. height when every surface is vertical)."""
    T = T0.copy()
    held = [ "xyz".index(a) for a in fix]
    for li, (vox, max_d) in enumerate(levels):
        srcs = [G.voxel_down(c, vox) for c, _ in scenes]
        for _ in range(iters):
            H, g, used = np.zeros((6, 6)), np.zeros(6), 0
            for src, (_, tgt) in zip(srcs, scenes):
                J, r, w, k = _system(T, src, tgt.levels[li], max_d)
                H += J.T @ (J * w[:, None]); g += J.T @ (w * r); used += k
            if used < 30:
                break
            for i in held:                          # no step along a held axis
                H[3 + i, :] = 0; H[:, 3 + i] = 0; H[3 + i, 3 + i] = 1; g[3 + i] = 0
            xi = -np.linalg.solve(H + 1e-9 * np.eye(6), g)
            T = G.exp_se3(xi) @ T
            for i in held:                          # rotation steps move the translation too: reset it
                T[i, 3] = T0[i, 3]
            if np.linalg.norm(xi[:3]) < 1e-6 and np.linalg.norm(xi[3:]) < 1e-5:
                break
    return evaluate(T, scenes, H_level=len(levels) - 1, levels=levels)


def evaluate(T, scenes, H_level=-1, levels=LEVELS, inlier_m: float = 0.02) -> Result:
    H, inl, tot, sq = np.zeros((6, 6)), 0, 0, 0.0
    vox, max_d = levels[H_level]
    for c, tgt in scenes:
        src = G.voxel_down(c, vox)
        J, r, w, k = _system(T, src, tgt.levels[H_level], max_d)
        H += J.T @ J
        good = np.abs(r) < inlier_m
        inl += int(good.sum()); tot += len(src); sq += float((r[good] ** 2).sum())
    return Result(T=T, fitness=inl / max(tot, 1), rmse_m=float(np.sqrt(sq / max(inl, 1))), H=H, n_points=tot)


def weak_directions(H: np.ndarray, ratio: float = 0.02) -> List[str]:
    """Directions the scenes barely constrain (eigenvalue small next to the strongest of its kind).
    Rotations and translations are compared separately (different units)."""
    out = []
    for block, names in ((slice(0, 3), AXES[:3]), (slice(3, 6), AXES[3:])):
        w, v = np.linalg.eigh(H[block, block])
        for val, vec in zip(w, v.T):
            if val < ratio * w[-1]:
                out.append(names[int(np.argmax(np.abs(vec)))])
    return out


def coarse_search(T0, scenes, span_deg: float = 30.0, step_deg: float = 15.0) -> np.ndarray:
    """Try rotations around the guess (roll, pitch, yaw offsets) at the coarsest level; keep the best.
    For a rough guess, e.g. right after the camera moved."""
    from scipy.spatial.transform import Rotation
    offs = np.radians(np.arange(-span_deg, span_deg + 1e-9, step_deg))
    best, best_fit = T0, -1.0
    lv = LEVELS[:1]
    for a in offs:
        for b in offs:
            for c in offs:
                R = Rotation.from_euler("xyz", [a, b, c]).as_matrix()
                T = T0.copy(); T[:3, :3] = R @ T0[:3, :3]
                r = solve(T, scenes, levels=lv, iters=6)
                fit = evaluate(r.T, scenes, H_level=0, levels=lv, inlier_m=0.05).fitness
                if fit > best_fit:
                    best, best_fit = r.T, fit
    return best
