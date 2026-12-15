"""nvblox_msgs/Mesh straight from its CDR bytes into numpy (no per-vertex Python objects).

    Mesh: std_msgs/Header header, float32 block_size_m, Index3D[] block_indices,
          MeshBlock[] blocks, bool clear
    MeshBlock: Point32[] vertices, Point32[] normals, ColorRGBA[] colors, int32[] triangles

Every field is 4-byte aligned, so the layout is fixed apart from the frame_id string. A block
with no vertices means nvblox deleted it.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import List

import numpy as np


@dataclass
class Mesh:
    stamp: float
    frame_id: str
    block_size: float
    indices: np.ndarray                      # (n, 3) int32
    vertices: List[np.ndarray] = field(default_factory=list)    # per block (k, 3) float32
    triangles: List[np.ndarray] = field(default_factory=list)   # per block (t,) int32, 3 per triangle
    clear: bool = False


class _Reader:
    def __init__(self, buf: bytes):
        if len(buf) < 4:
            raise ValueError("short CDR buffer")
        self.b = memoryview(buf)
        self.e = "<" if buf[1] & 1 else ">"
        self.o = 4                                       # after the encapsulation header

    def align(self, n: int) -> None:
        r = (self.o - 4) % n
        if r:
            self.o += n - r

    def u32(self) -> int:
        self.align(4)
        v = struct.unpack_from(self.e + "I", self.b, self.o)[0]
        self.o += 4
        return v

    def i32(self) -> int:
        self.align(4)
        v = struct.unpack_from(self.e + "i", self.b, self.o)[0]
        self.o += 4
        return v

    def f32(self) -> float:
        self.align(4)
        v = struct.unpack_from(self.e + "f", self.b, self.o)[0]
        self.o += 4
        return v

    def string(self) -> str:
        n = self.u32()
        s = bytes(self.b[self.o:self.o + n]).rstrip(b"\0").decode("utf-8", "replace")
        self.o += n
        return s

    def array(self, kind: str, count: int, width: int) -> np.ndarray:
        self.align(4)
        nbytes = count * width * 4
        if self.o + nbytes > len(self.b):
            raise ValueError("CDR buffer ends inside an array")
        a = np.frombuffer(self.b, dtype=np.dtype(self.e + kind), count=count * width, offset=self.o)
        self.o += nbytes
        return a.reshape(count, width) if width > 1 else a

    def seq(self, kind: str, width: int) -> np.ndarray:
        return self.array(kind, self.u32(), width)


def parse(buf: bytes) -> Mesh:
    try:
        return _parse(buf)
    except struct.error as exc:
        raise ValueError(f"CDR buffer too short: {exc}") from None


def _parse(buf: bytes) -> Mesh:
    r = _Reader(buf)
    sec, nsec = r.i32(), r.u32()
    frame = r.string()
    bs = r.f32()
    idx = r.seq("i4", 3)
    n = r.u32()
    verts, tris = [], []
    for _ in range(n):
        v = r.seq("f4", 3)
        r.seq("f4", 3)                   # normals
        r.seq("f4", 4)                   # colours
        t = r.seq("i4", 1)
        verts.append(np.array(v, dtype=np.float32))
        tris.append(np.array(t, dtype=np.int32))
    clear = bool(r.b[r.o]) if r.o < len(r.b) else False
    if len(idx) != n:
        raise ValueError(f"{len(idx)} block indices for {n} blocks")
    return Mesh(sec + nsec * 1e-9, frame, bs, np.array(idx, dtype=np.int32), verts, tris, clear)
