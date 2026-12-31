"""4x4 transforms, ROS-style roll/pitch/yaw, voxel downsampling and normals."""
from __future__ import annotations

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def make_T(R: np.ndarray, t) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, np.asarray(t, float)
    return T


def from_xyz_rpy(xyz, rpy) -> np.ndarray:
    """Like ROS's static_transform_publisher: fixed axes, R = Rz(yaw) Ry(pitch) Rx(roll)."""
    return make_T(Rotation.from_euler("xyz", rpy).as_matrix(), xyz)


def to_xyz_rpy(T: np.ndarray):
    return T[:3, 3].copy(), Rotation.from_matrix(T[:3, :3]).as_euler("xyz")


def inv(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    return make_T(R.T, -R.T @ t)


def apply(T: np.ndarray, p: np.ndarray) -> np.ndarray:
    return p @ T[:3, :3].T + T[:3, 3]


def exp_se3(xi: np.ndarray) -> np.ndarray:
    """Small update [rx, ry, rz, tx, ty, tz] -> 4x4 (rotation vector, then translation)."""
    return make_T(Rotation.from_rotvec(xi[:3]).as_matrix(), xi[3:])


def rot_deg(T: np.ndarray) -> float:
    """Rotation angle of T in degrees."""
    c = (np.trace(T[:3, :3]) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(c, -1, 1))))


def voxel_down(p: np.ndarray, size: float) -> np.ndarray:
    """One point (the mean) per voxel."""
    if len(p) == 0:
        return p
    keys = np.floor(p / size).astype(np.int64)
    _, idx, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    idx = idx.ravel()
    out = np.zeros((len(counts), 3))
    np.add.at(out, idx, p)
    return out / counts[:, None]


def normals(p: np.ndarray, k: int = 20, tree: cKDTree | None = None):
    """Unit normals by PCA of the k nearest neighbours, and planarity (1 = flat, 0 = no plane)."""
    tree = tree or cKDTree(p)
    k = min(k, len(p))
    _, nb = tree.query(p, k=k)
    q = p[nb] - p[nb].mean(axis=1, keepdims=True)
    cov = np.einsum("nki,nkj->nij", q, q) / k
    w, v = np.linalg.eigh(cov)                     # ascending eigenvalues
    n = v[:, :, 0]
    planarity = 1.0 - w[:, 0] / np.maximum(w[:, 1], 1e-12)
    return n, planarity
