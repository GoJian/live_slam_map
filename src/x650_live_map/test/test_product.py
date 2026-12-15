"""The map product on disk."""
import json

import numpy as np

from x650_live_map import product as P


def test_blocks_latest_wins_deletes_and_torn_tail(tmp_path):
    pr = P.Product(tmp_path / "run", min_free_gb=0, meta={"voxel_size_m": 0.1}, now=100.0)
    v = np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], np.float32)
    pr.blocks({(0, 0, 0): (1.0, v, np.array([0, 1, 2])), (1, 0, 0): (1.0, v + 1, np.array([0, 1, 2]))})
    pr.blocks({(0, 0, 0): (2.0, v * 2, np.array([0, 2, 1])), (1, 0, 0): (2.0, None, None),
               (9, 9, 9): (2.0, None, None)})            # never written: no delete record
    pr.pose(1.5, (1, 2, 3), (0, 0, 0, 1))
    pr.close(now=200.0)
    path = tmp_path / "run" / "mesh" / "blocks.bin"
    with open(path, "ab") as f:
        f.write(b"BLK1\0\0\0")                        # a write cut off by power loss
    latest = P.latest_blocks(path)
    assert list(latest) == [(0, 0, 0)] and np.allclose(latest[(0, 0, 0)][0], v * 2)
    man = json.loads((tmp_path / "run" / "manifest.json").read_text())
    assert man["schema"] == P.SCHEMA and man["blocks_written"] == 4 and man["poses"] == 1 and man["end"] == 200.0
    assert (tmp_path / "run" / "trajectory.csv").read_text().splitlines()[1].startswith("1.500000,1.0000,2.0000,3.0000")
    assert P.export_main([str(tmp_path / "run")]) == 0
    head = (tmp_path / "run" / "map.ply").read_bytes()[:200]
    assert b"element vertex 3" in head and b"element face 1" in head


def test_stops_writing_when_disk_is_low(tmp_path):
    pr = P.Product(tmp_path / "run", min_free_gb=1e9)
    assert pr.blocks({(0, 0, 0): (1.0, np.zeros((3, 3), np.float32), np.array([0, 1, 2]))}) == 0
    assert pr.status()["writing"] is False and "GB free" in pr.status()["stopped"]
    pr.pose(1.0, (0, 0, 0), (0, 0, 0, 1))
    assert pr.poses == 0
