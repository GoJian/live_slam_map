import json

import numpy as np
from pymavlink.dialects.v20 import common as M

from lidar_camera_calib import flow

K = np.array([[301.5, 0, 212], [0, 301.0, 120], [0, 0, 1]])


def texture(rng, h=480, w=848):
    from scipy.ndimage import gaussian_filter
    return gaussian_filter(rng.random((h, w)), 2.0) * 255


def shifted(base, x, y, h=240, w=424):
    from scipy.ndimage import shift as sh
    cy, cx = base.shape[0] // 2 - h // 2, base.shape[1] // 2 - w // 2
    # the scene moves by (x, y) in the image: a crop taken from (-x, -y)
    return sh(base, (y, x), order=1, mode="wrap")[cy:cy + h, cx:cx + w]


def test_phase_shift_recovers_a_subpixel_shift():
    rng = np.random.default_rng(0)
    b = texture(rng)
    dx, dy, pk = flow.phase_shift(shifted(b, 0, 0), shifted(b, 3.4, -1.7))
    assert abs(dx - 3.4) < 0.15 and abs(dy + 1.7) < 0.15 and pk > 0.2


def make_run(path, rot_deg=30.0, scale=1.1, range_bias=0.02):
    rng = np.random.default_rng(1)
    base = texture(rng, 700, 1100)
    t_cam = np.arange(0, 60, 1 / 6)
    # image angular rate (rad/s): slow sweeps in both axes
    wx = 0.4 * np.sin(2 * np.pi * t_cam / 9.0)
    wy = 0.35 * np.sin(2 * np.pi * t_cam / 6.5 + 1.0)
    px = np.cumsum(wx * K[0, 0] / 6); py = np.cumsum(wy * K[1, 1] / 6)
    gray = np.stack([shifted(base, x, y) for x, y in zip(px, py)]).clip(0, 255).astype(np.uint8)
    # true rate between frames i-1, i is wx[i]: the flow sensor reads R(rot) * scale * that
    c, s = np.cos(np.radians(rot_deg)), np.sin(np.radians(rot_deg))
    enc = M.MAVLink(None, srcSystem=1, srcComponent=1)
    buf, offs, t_mav = bytearray(), [], []
    h = lambda t: 0.5 + 0.4 * (t / 60)                      # height rises 0.5 -> 0.9 m
    for t in np.arange(0.05, 60, 0.1):
        a = np.interp(t, t_cam, wx); b_ = np.interp(t, t_cam, wy)
        fx, fy = scale * (c * a - s * b_), scale * (s * a + c * b_)
        dt = 0.0159
        for m in (enc.optical_flow_rad_encode(int(t * 1e6), 0, int(dt * 1e6), fx * dt, fy * dt, 0, 0, 0, 0, 120, 0, h(t)),
                  enc.distance_sensor_encode(int(t * 1000), 0, 4000, int(round((h(t) + range_bias) * 100)), 0, 0,
                                             M.MAV_SENSOR_ROTATION_PITCH_270, 0, signal_quality=100)):
            p = m.pack(enc); offs.append((len(buf), len(p))); buf += p; t_mav.append(t)
    t_dep = np.arange(0, 60, 1 / 15)
    np.savez_compressed(path, gray=gray, t_gray=t_cam + 1 / 12, stamp_gray=t_cam, K_color=K,
                        depth_beam_m=h(t_dep), depth_median_m=h(t_dep), depth_valid=np.ones_like(t_dep),
                        t_depth=t_dep, stamp_depth=t_dep, mavlink=np.frombuffer(bytes(buf), np.uint8),
                        mav_off=np.array(offs), t_mav=np.array(t_mav), meta=json.dumps({}))


def test_recovers_rotation_scale_and_range_offset(tmp_path):
    p = tmp_path / "run_00.npz"
    make_run(p)
    rep = flow.analyse(p)
    m, r = rep["motion"], rep["range"]
    assert abs(m["rotation_deg"] - 30.0) < 2.0 and abs(m["scale"] - 1.1) < 0.05, m
    assert not m["mirrored"] and m["r2"] > 0.9
    assert abs(r["mean_diff_m"] - 0.02) < 0.006 and abs(r["fit_scale"] - 1.0) < 0.03, r
    assert flow.main([str(p)]) in (0, 1) and (tmp_path / "run_00.json").is_file()
