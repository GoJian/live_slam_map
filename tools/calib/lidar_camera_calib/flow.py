"""flow-check: cross-validate PX4's optical flow + rangefinder against the down-facing RealSense.

Range: the rangefinder against the camera's depth inside the rangefinder's beam -> offset, scale,
agreement. Motion: the flow sensor's angular rate (integrated_x/y over integration time, not gyro
compensated) against the camera's image angular rate (phase correlation of consecutive colour
frames, pixels / focal length) -> a 2x2 map, read as the flow sensor's rotation and scale.

With the down camera mounted as live_map.yaml says (lens down, image top = forward) and PX4's flow
conventions, an ideal flow sensor aligned with the drone reads the camera's rate unchanged
(identity): flow_x = u'/f, flow_y = v'/f, for sideways motion and for tilting alike. The camera's
factory intrinsics are taken as the truth; its own yaw on the frame is taken from live_map.yaml.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

MIN_RATE = 0.05          # rad/s: slower than this is mostly noise for the fit
SMOOTH_S = 0.5           # both rates averaged over this window before the fit


def mavlink_messages(d):
    from pymavlink.dialects.v20 import common as M
    p = M.MAVLink(None); p.robust_parsing = True
    rng, flow = [], []
    buf = d["mavlink"].tobytes()
    for (o, n), t in zip(d["mav_off"], d["t_mav"]):
        for m in p.parse_buffer(buf[o:o + n]) or []:
            k = m.get_type()
            if k == "DISTANCE_SENSOR" and m.orientation == M.MAV_SENSOR_ROTATION_PITCH_270:
                rng.append((t, m.current_distance / 100.0, m.signal_quality))
            elif k == "OPTICAL_FLOW_RAD" and m.integration_time_us > 0:
                dt = m.integration_time_us * 1e-6
                flow.append((t, m.integrated_x / dt, m.integrated_y / dt, m.quality, m.distance,
                             m.integrated_xgyro / dt, m.integrated_ygyro / dt))
    return np.array(rng, float).reshape(-1, 3), np.array(flow, float).reshape(-1, 7)


def phase_shift(a: np.ndarray, b: np.ndarray):
    """Shift (dx, dy) in pixels that moves image a onto b, and the peak strength (texture/confidence)."""
    h, w = a.shape
    win = np.outer(np.hanning(h), np.hanning(w))
    A, B = np.fft.fft2((a - a.mean()) * win), np.fft.fft2((b - b.mean()) * win)
    R = B * np.conj(A); R /= np.abs(R) + 1e-9
    r = np.fft.ifft2(R).real
    iy, ix = np.unravel_index(np.argmax(r), r.shape)
    def sub(c, n, get):
        # Foroosh et al. 2002: the phase-correlation peak is a sampled sinc, so the side lobe
        # ratio gives the fraction (the parabola fit is biased by ~0.2 px)
        l, m, rr = get((c - 1) % n), get(c), get((c + 1) % n)
        if rr >= l:
            return c + (rr / (rr + m) if rr + m > 1e-12 else 0.0)
        return c - (l / (l + m) if l + m > 1e-12 else 0.0)
    x = sub(ix, w, lambda i: r[iy, i]); y = sub(iy, h, lambda i: r[i, ix])
    x = x - w if x > w / 2 else x
    y = y - h if y > h / 2 else y
    return x, y, float(r[iy, ix])


def camera_rates(gray, t, K, min_peak=0.05):
    fx, fy = K[0, 0], K[1, 1]
    out = []
    g = gray.astype(np.float32)
    for i in range(1, len(g)):
        dt = t[i] - t[i - 1]
        if not 0.05 < dt < 0.5:
            continue
        dx, dy, pk = phase_shift(g[i - 1], g[i])
        if pk >= min_peak:
            out.append((0.5 * (t[i] + t[i - 1]), dx / fx / dt, dy / fy / dt, pk))
    return np.array(out, float).reshape(-1, 4)


def smooth(t, x, grid, w=SMOOTH_S):
    out = np.full((len(grid), x.shape[1]), np.nan)
    for i, g in enumerate(grid):
        m = np.abs(t - g) <= w / 2
        if m.sum() >= 2:
            out[i] = x[m].mean(axis=0)
    return out


def fit_map(cam, flo):
    """flow ~= M @ cam (least squares); M read as scale * rotation (polar decomposition)."""
    M, *_ = np.linalg.lstsq(cam, flo, rcond=None)
    M = M.T
    U, S, Vt = np.linalg.svd(M)
    R = U @ Vt
    ang = float(np.degrees(np.arctan2(R[1, 0], R[0, 0])))
    pred = cam @ M.T
    res = flo - pred
    r2 = 1 - (res ** 2).sum() / max(((flo - flo.mean(0)) ** 2).sum(), 1e-12)
    return M, ang, float(S.mean()), float(S.min() / S.max()), float(np.linalg.det(M)), float(r2), float(np.sqrt((res ** 2).mean()))


def analyse(path: Path, lag_max=0.4) -> dict:
    d = np.load(path)
    rng, flow = mavlink_messages(d)
    rep = {"file": path.name, "rangefinder_msgs": len(rng), "flow_msgs": len(flow), "frames": int(len(d["gray"]))}
    # --- range: rangefinder vs camera depth in its beam
    if len(rng) and len(d["t_depth"]):
        db = np.interp(rng[:, 0], d["t_depth"], d["depth_beam_m"], left=np.nan, right=np.nan)
        ok = np.isfinite(db) & (rng[:, 2] != 1) & (db > 0.2)
        if ok.sum() >= 10:
            s, b = np.polyfit(db[ok], rng[ok, 1], 1)
            diff = rng[ok, 1] - db[ok]
            rep["range"] = {"n": int(ok.sum()), "camera_m": [round(float(db[ok].min()), 3), round(float(db[ok].max()), 3)],
                            "mean_diff_m": round(float(diff.mean()), 4), "sd_diff_m": round(float(diff.std()), 4),
                            "fit_scale": round(float(s), 4), "fit_offset_m": round(float(b), 4),
                            "spread_m": round(float(db[ok].max() - db[ok].min()), 3)}
    # --- motion: flow rate vs camera image rate
    cam = camera_rates(d["gray"], d["t_gray"], d["K_color"])
    rep["camera_rate_samples"] = len(cam)
    if len(cam) >= 20 and len(flow) >= 20:
        grid = np.arange(max(cam[0, 0], flow[0, 0]) + 1, min(cam[-1, 0], flow[-1, 0]) - 1, 0.1)
        best = None
        for lag in np.arange(-lag_max, lag_max + 1e-9, 0.02):
            c = smooth(cam[:, 0] + lag, cam[:, 1:3], grid)
            f = smooth(flow[:, 0], flow[:, 1:3], grid)
            ok = np.isfinite(c).all(1) & np.isfinite(f).all(1) & (np.linalg.norm(c, axis=1) > MIN_RATE)
            if ok.sum() < 30:
                continue
            fit = fit_map(c[ok], f[ok])
            if best is None or fit[5] > best[1][5]:
                best = (lag, fit, int(ok.sum()))
        if best:
            lag, (M, ang, scale, iso, det, r2, rms), n = best
            rep["motion"] = {"n": n, "lag_s": round(float(lag), 2), "M": np.round(M, 3).tolist(),
                             "rotation_deg": round(ang, 1), "scale": round(scale, 3), "isotropy": round(iso, 3),
                             "mirrored": bool(det < 0), "r2": round(r2, 3), "rms_rad_s": round(rms, 3),
                             "flow_quality_mean": round(float(flow[:, 3].mean()), 1)}
    return rep


def verdict(rep) -> list:
    out = []
    r = rep.get("range")
    if not r:
        out.append("range: the camera had no depth under the rangefinder's beam: lift the drone to 0.4 m or more "
                   "(the D415 sees nothing closer than about 0.3 m) over a matte, textured surface")
    else:
        if r["spread_m"] < 0.3:
            out.append(f"range: heights only spanned {r['spread_m']} m: hold still at 3-4 heights over 0.4-1.5 m to check scale")
        if abs(r["sd_diff_m"]) > 0.03:
            out.append(f"range: the two disagree by {r['sd_diff_m'] * 100:.1f} cm (sd): check the surface (shiny, dark) and the camera's depth")
    m = rep.get("motion")
    if not m:
        out.append("motion: not enough movement with texture: sweep the drone over a rug/gravel/grass")
    else:
        if m["r2"] < 0.7:
            out.append(f"motion: weak fit (R2 {m['r2']}): more texture, slower sweeps, or the sensors disagree")
        if m["mirrored"]:
            out.append("motion: the flow axes are MIRRORED against the camera's: a wrong axis sign in the flow driver or mount")
        if m["isotropy"] < 0.85:
            out.append(f"motion: scale differs between axes ({m['isotropy']}): sweep both directions evenly")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Cross-check PX4's optical flow and rangefinder against the down camera")
    ap.add_argument("run", type=Path, help="run_NN.npz from tools/calib/record_flow.py")
    a = ap.parse_args(argv)
    rep = analyse(a.run)
    print(f"{rep['file']}: {rep['frames']} frames ({rep['camera_rate_samples']} with texture), "
          f"{rep['flow_msgs']} flow, {rep['rangefinder_msgs']} rangefinder messages")
    r = rep.get("range")
    if r:
        print(f"range:  rangefinder - camera = {r['mean_diff_m'] * 100:+.1f} cm (sd {r['sd_diff_m'] * 100:.1f} cm) over "
              f"{r['camera_m'][0]}-{r['camera_m'][1]} m; fit rangefinder = {r['fit_scale']} x camera {r['fit_offset_m']:+.3f} m")
    m = rep.get("motion")
    if m:
        print(f"motion: flow = {m['scale']} x camera, rotated {m['rotation_deg']:+.1f} deg{' (MIRRORED)' if m['mirrored'] else ''}; "
              f"R2 {m['r2']}, rms {m['rms_rad_s']} rad/s, lag {m['lag_s']:+.2f} s, {m['n']} samples")
        print(f"        map {m['M']}; PX4 scale factor to try: {1 / m['scale']:.3f} (verify on the bench)")
    probs = verdict(rep)
    print("\n" + ("PROBLEMS:\n  - " + "\n  - ".join(probs) if probs else "OK"))
    out = a.run.with_suffix(".json")
    out.write_text(json.dumps(dict(rep, schema="aeromosaix.flow_check/1", problems=probs), indent=2))
    print(f"wrote {out}")
    return 1 if probs else 0


if __name__ == "__main__":
    sys.exit(main())
