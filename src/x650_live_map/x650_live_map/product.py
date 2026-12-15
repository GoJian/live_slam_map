"""The map product on disk (live_map ADR 0002): everything the live map learnt, kept for better
maps afterwards. No ROS imports.

One folder per live-map run, <root>/<YYYY-MM-DD_HH-MM-SS>/ (never inside a recording session):

  manifest.json      schema aeromosaix.live_map_product/1: start/end, sensors, voxel size,
                     mounts, frame, counts, why writing stopped (if it did)
  trajectory.csv     t,x,y,z,qx,qy,qz,qw,state: every odometry message (odom frame, base_link),
                     t = the message's header stamp: the same clock as the recorded camera frames,
                     so a recording plus this trajectory can be re-integrated at any voxel size
  mesh/blocks.bin    the surface, as nvblox meshed it: append-only records, the newest record of a
                     block wins; blocks the GPU map forgets (beyond its radius) stay here
  nvblox/snap_*.nvblx  nvblox's own map (TSDF) of the area it holds, every product.snapshot_s
  nvblox/final_2d.*  nvblox's 2D occupancy map (.png + .yaml, ROS map format), written at stop

Record in blocks.bin: b"BLK1", float64 stamp, int32 ix iy iz, uint32 n_vertices n_indices,
float32 vertices[n_vertices*3], int32 triangle indices[n_indices]. n_vertices = 0 deletes the block.

    live_map_export <run_dir> [-o map.ply]     the newest surface as one PLY mesh
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import struct
import sys
import time
from pathlib import Path
from typing import Dict, Iterator, Optional, Tuple

import numpy as np

SCHEMA = "aeromosaix.live_map_product/1"
REC = struct.Struct("<4sd3i2I")
MAGIC = b"BLK1"


def write_json_atomic(path: Path, obj: dict) -> None:
    tmp = path.with_name("." + path.name + ".tmp")
    tmp.write_text(json.dumps(obj, indent=1))
    os.replace(tmp, path)


class Product:
    def __init__(self, run_dir: Path, *, min_free_gb: float = 20.0, meta: Optional[dict] = None,
                 now: Optional[float] = None):
        self.dir = Path(run_dir)
        self.min_free = float(min_free_gb) * 1e9
        self.stopped: Optional[str] = None
        self.blocks_written = 0
        self.poses = 0
        self.snapshots = 0
        self.on_disk = set()             # blocks with a surface record (deletes only for these)
        self.manifest = {"schema": SCHEMA, "start": now or time.time(), "end": None, "frame": "odom",
                         "pose_child": "base_link", **(meta or {})}
        (self.dir / "mesh").mkdir(parents=True, exist_ok=True)
        (self.dir / "nvblox").mkdir(exist_ok=True)
        self._blocks = open(self.dir / "mesh" / "blocks.bin", "ab")
        new = not (self.dir / "trajectory.csv").exists()
        self._traj = open(self.dir / "trajectory.csv", "a")
        if new:
            self._traj.write("t,x,y,z,qx,qy,qz,qw,state\n")
        self.write_manifest()

    # ---- disk -----------------------------------------------------------------------------------
    def free_ok(self) -> bool:
        if self.stopped:
            return False
        try:
            free = shutil.disk_usage(self.dir).free
        except OSError as exc:
            self.stopped = f"disk error: {exc}"
            return False
        if free < self.min_free:
            self.stopped = f"less than {self.min_free / 1e9:.0f} GB free"
            return False
        return True

    def size(self) -> int:
        return sum(f.stat().st_size for f in self.dir.rglob("*") if f.is_file())

    # ---- writing --------------------------------------------------------------------------------
    def pose(self, t: float, xyz, q, state: int = 1) -> None:
        if self.stopped:
            return
        self._traj.write(f"{t:.6f},{xyz[0]:.4f},{xyz[1]:.4f},{xyz[2]:.4f},"
                         f"{q[0]:.6f},{q[1]:.6f},{q[2]:.6f},{q[3]:.6f},{state}\n")
        self.poses += 1

    def blocks(self, items: Dict[Tuple[int, int, int], Tuple[float, Optional[np.ndarray], Optional[np.ndarray]]]) -> int:
        """Append blocks: index -> (stamp, vertices or None to delete, triangles)."""
        if not items or not self.free_ok():
            return 0
        n = 0
        for (ix, iy, iz), (stamp, v, t) in items.items():
            if v is None or len(v) == 0:
                if (ix, iy, iz) in self.on_disk:
                    self._blocks.write(REC.pack(MAGIC, stamp, ix, iy, iz, 0, 0))
                    self.on_disk.discard((ix, iy, iz))
                    n += 1
                continue
            self.on_disk.add((ix, iy, iz))
            n += 1
            v = np.ascontiguousarray(v, dtype="<f4")
            t = np.ascontiguousarray(t if t is not None else np.zeros(0), dtype="<i4")
            self._blocks.write(REC.pack(MAGIC, stamp, ix, iy, iz, len(v), len(t)))
            self._blocks.write(v.tobytes())
            self._blocks.write(t.tobytes())
        self.blocks_written += n
        return n

    def flush(self) -> None:
        for f in (self._blocks, self._traj):
            try:
                f.flush()
            except OSError:
                pass
        self.write_manifest()

    def write_manifest(self) -> None:
        self.manifest.update(blocks_written=self.blocks_written, poses=self.poses, snapshots=self.snapshots,
                             stopped=self.stopped)
        try:
            write_json_atomic(self.dir / "manifest.json", self.manifest)
        except OSError:
            pass

    def close(self, now: Optional[float] = None) -> None:
        self.manifest["end"] = now or time.time()
        self.flush()
        self._blocks.close()
        self._traj.close()

    def status(self) -> dict:
        return {"dir": str(self.dir), "writing": not self.stopped, "stopped": self.stopped,
                "blocks_written": self.blocks_written, "poses": self.poses, "snapshots": self.snapshots}


# ---- reading ------------------------------------------------------------------------------------
def read_blocks(path: Path) -> Iterator[tuple]:
    """(stamp, (ix, iy, iz), vertices, triangles) per record; a torn last record is ignored."""
    with open(path, "rb") as f:
        data = f.read()
    o = 0
    while o + REC.size <= len(data):
        magic, stamp, ix, iy, iz, nv, nt = REC.unpack_from(data, o)
        if magic != MAGIC:
            raise ValueError(f"bad record at byte {o}")
        end = o + REC.size + nv * 12 + nt * 4
        if end > len(data):
            break
        v = np.frombuffer(data, dtype="<f4", count=nv * 3, offset=o + REC.size).reshape(nv, 3)
        t = np.frombuffer(data, dtype="<i4", count=nt, offset=o + REC.size + nv * 12)
        yield stamp, (ix, iy, iz), v, t
        o = end


def latest_blocks(path: Path) -> Dict[tuple, tuple]:
    out: Dict[tuple, tuple] = {}
    for _stamp, idx, v, t in read_blocks(path):
        if len(v) == 0:
            out.pop(idx, None)
        else:
            out[idx] = (v, t)
    return out


def write_ply(blocks: Dict[tuple, tuple], out: Path) -> Tuple[int, int]:
    verts, faces, base = [], [], 0
    for v, t in blocks.values():
        verts.append(v)
        tri = t[: len(t) // 3 * 3].reshape(-1, 3)
        tri = tri[(tri >= 0).all(axis=1) & (tri < len(v)).all(axis=1)]
        faces.append(tri + base)
        base += len(v)
    V = np.concatenate(verts) if verts else np.zeros((0, 3), "<f4")
    F = np.concatenate(faces) if faces else np.zeros((0, 3), "<i4")
    with open(out, "wb") as f:
        f.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(V)}\n"
                 "property float x\nproperty float y\nproperty float z\n"
                 f"element face {len(F)}\nproperty list uchar int vertex_indices\nend_header\n").encode())
        rec = np.zeros(len(F), dtype=[("n", "u1"), ("i", "<i4", 3)])
        rec["n"], rec["i"] = 3, F
        f.write(V.astype("<f4").tobytes())
        f.write(rec.tobytes())
    return len(V), len(F)


def export_main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="live_map_export", description="A live-map run's surface as one PLY mesh.")
    ap.add_argument("run_dir", type=Path)
    ap.add_argument("-o", "--out", type=Path, help="default: <run_dir>/map.ply")
    a = ap.parse_args(argv)
    src = a.run_dir / "mesh" / "blocks.bin"
    if not src.is_file():
        print(f"no {src}", file=sys.stderr)
        return 1
    blocks = latest_blocks(src)
    out = a.out or a.run_dir / "map.ply"
    nv, nf = write_ply(blocks, out)
    print(f"{out}: {len(blocks)} blocks, {nv} vertices, {nf} triangles")
    return 0


if __name__ == "__main__":
    sys.exit(export_main())


class Activity:
    """Is the drone moving? Moved more than move_m or turned more than turn_deg since the last
    movement, within the last hold_s. The map product starts at the first movement and writes
    nvblox snapshots only while moving (and once when the drone stops), so a drone powered on all
    day on the bench adds almost nothing to the disk. A jump faster than max_speed (odometry starting up or
    resetting: cuVSLAM jumped 5.8 m on a still desk) moves the anchor without counting as motion."""

    def __init__(self, move_m: float = 0.5, turn_deg: float = 20.0, hold_s: float = 60.0,
                 max_speed: float = 15.0):
        self.move_m, self.turn = float(move_m), math.radians(float(turn_deg))
        self.hold_s = float(hold_s)
        self.anchor = None               # (x, y, z, yaw) at the last movement
        self.last_motion: Optional[float] = None
        self.ever = False
        self.max_speed = float(max_speed)
        self.prev = None                 # (t, pos) of the last update

    def update(self, t: float, pos, yaw: float) -> bool:
        jump = self.prev is not None and math.dist(pos, self.prev[1]) > self.max_speed * max(t - self.prev[0], 0.05)
        self.prev = (t, tuple(pos))
        if self.anchor is None or jump:
            self.anchor = (*pos, yaw)
            return self.active(t)
        dyaw = abs((yaw - self.anchor[3] + math.pi) % (2 * math.pi) - math.pi)
        if math.dist(pos, self.anchor[:3]) > self.move_m or dyaw > self.turn:
            self.anchor = (*pos, yaw)
            self.last_motion = t
            self.ever = True
        return self.active(t)

    def active(self, t: float) -> bool:
        return self.last_motion is not None and t - self.last_motion <= self.hold_s
