"""Hazards, landing spots and the view, on synthetic maps."""
import math

import numpy as np
import pytest

from x650_live_map import nav


def ground(size=20.0, step=0.1, z=0.0, cx=0.0, cy=0.0):
    g = np.arange(-size / 2, size / 2, step)
    x, y = np.meshgrid(g + cx, g + cy)
    return np.c_[x.ravel(), y.ravel(), np.full(x.size, z)].astype(np.float32)


def box(x0, x1, y0, y1, h, step=0.1):
    pts = []
    for z in np.arange(0, h + 1e-6, step):
        for x in np.arange(x0, x1 + 1e-6, step):
            pts += [(x, y0, z), (x, y1, z)]
        for y in np.arange(y0, y1 + 1e-6, step):
            pts += [(x0, y, z), (x1, y, z)]
    for x in np.arange(x0, x1 + 1e-6, step):
        for y in np.arange(y0, y1 + 1e-6, step):
            pts.append((x, y, h))
    return np.array(pts, np.float32)


def test_hazard_sectors_follow_heading():
    wall = box(3.0, 3.2, -2, 2, 4.0)             # 3 m in +x
    pts = np.r_[ground(), wall]
    pos = (0.0, 0.0, 2.0)
    h = nav.hazards(pts, pos, 0.0)
    assert h["sectors"]["front"] == pytest.approx(3.0, abs=0.05)
    assert h["sectors"]["back"] is None
    assert h["down_m"] == pytest.approx(2.0, abs=0.01) and h["up_m"] is None
    h = nav.hazards(pts, pos, math.pi / 2)        # facing +y: the wall is on the right
    assert h["sectors"]["right"] == pytest.approx(3.0, abs=0.05) and h["sectors"]["front"] is None
    assert nav.hazards(np.zeros((0, 3), np.float32), pos, 0)["nearest_m"] is None


def test_landing_prefers_flat_open_ground_and_avoids_obstacles():
    rough = ground(6, cx=-6)
    rough[:, 2] = np.random.default_rng(1).uniform(0, 0.5, len(rough))   # rubble west of the drone
    flat = ground(8, cx=6)                                                  # a clear field east
    pts = np.r_[rough, flat, box(5.5, 6.5, 2.5, 3.5, 2.0)]                  # and a crate on its north side
    res = nav.landing_sites(pts, (0.0, 0.0, 10.0), search_radius_m=12.0)
    assert res["sites"], res
    for s in res["sites"]:
        assert s["x"] > 1.5                                   # never on the rubble
        assert s["step_m"] <= 0.15 and s["slope_deg"] <= 10 and s["coverage"] >= 0.85
        d_crate = math.hypot(max(5.5 - s["x"], 0, s["x"] - 6.5), max(2.5 - s["y"], 0, s["y"] - 3.5))
        assert d_crate >= 1.0 + 2.0 - 0.3                     # pad radius + clearance (grid tolerance)
    xs = [(s["x"], s["y"]) for s in res["sites"]]
    assert all(math.hypot(a[0] - b[0], a[1] - b[1]) >= 2.0 for i, a in enumerate(xs) for b in xs[i + 1:])


def test_no_landing_on_a_slope_or_unseen_ground_or_above_the_drone():
    slope = ground(10)
    slope[:, 2] = 0.3 * slope[:, 0]                           # 16.7 degrees
    assert nav.landing_sites(slope, (0, 0, 10), search_radius_m=6)["sites"] == []
    sparse = ground(10, step=0.6)                             # most 0.25 m cells unseen
    assert nav.landing_sites(sparse, (0, 0, 10), search_radius_m=6)["sites"] == []
    assert nav.landing_sites(ground(10), (0, 0, 0.5), search_radius_m=6)["sites"] == []


def test_segment_clearance():
    pts = box(4.8, 5.2, -1, 1, 3)
    assert nav.segment_clearance(pts, (0, 0, 2), (10, 0, 2)) == pytest.approx(0.0, abs=0.05)
    assert nav.segment_clearance(pts, (0, 4, 2), (10, 4, 2)) == pytest.approx(3.0, abs=0.05)
    assert nav.segment_clearance(pts, (0, 40, 2), (10, 40, 2)) is None


def test_view_roundtrip_and_limits():
    pts = np.r_[ground(80, step=0.05)]
    buf = nav.view_bytes(pts, (1.4, -2.6, 3.0), {"pose": {"x": 1.4}}, radius=10, voxel=0.2, max_points=5000)
    meta, p = nav.read_view(buf)
    assert meta["n"] == len(p) <= 5000 and meta["origin"] == [1.0, -3.0, 3.0] and meta["pose"] == {"x": 1.4}
    assert np.all(np.hypot(p[:, 0] - 1.4, p[:, 1] + 2.6) <= 10.01)
    assert np.allclose(p[:, 2], 0, atol=0.006)


def test_sensor_views_and_in_view():
    sens = [{"name": "front", "type": "realsense", "map": True, "frame": "front_link",
             "mount": {"xyz": [0, 0, 0], "rpy": [0, 0, 0]}},
            {"name": "down", "type": "depth", "map": True, "frame": "down_optical_frame",
             "mount": {"xyz": [0, 0, 0], "rpy": [0, 0, 0]}},              # optical: looks along its z (up here)
            {"name": "off", "type": "depth", "map": False}]
    v = nav.sensor_views(sens, {"static_mapper.projective_integrator_max_integration_distance_m": 8.0})
    assert [x["name"] for x in v] == ["front", "down"]
    assert np.allclose(v[0]["axis"], [1, 0, 0]) and np.allclose(v[1]["axis"], [0, 0, 1])
    level = (1.0, 0.0, 0.0, 0.0)
    pts = np.array([[5, 0, 0], [5, 4, 0], [-5, 0, 0], [12, 0, 0], [0, 0, 5]], float)
    assert nav.in_view(pts, (0, 0, 0), level, v[:1]).tolist() == [True, False, False, False, False]
    assert nav.in_view(pts, (0, 0, 0), level, v).tolist() == [True, False, False, False, True]
    yaw180 = (0.0, 0.0, 0.0, 1.0)                                     # turned round: now sees -x
    assert nav.in_view(pts, (0, 0, 0), yaw180, v[:1]).tolist() == [False, False, True, False, False]
    lidar = nav.sensor_views([{"name": "l", "type": "lidar", "map": True, "frame": "l",
                               "mount": {"xyz": [0, 0, 0], "rpy": [0, 0, 0]}}],
                             {"static_mapper.lidar_projective_integrator_max_integration_distance_m": 40.0})
    assert nav.in_view(pts, (0, 0, 0), level, lidar).all()
