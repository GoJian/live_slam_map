"""calib-solve: camera -> lidar transform from still scenes (record_scene.py), and the camera's
`mount:` for live_map.yaml.

    calib-solve ~/Flight_Data/calibration/2026-12-31_camera [--search] [--fix z] [--max-range 2]

Prints each scene's result and the joint one, how far the scenes disagree, how well the
camera's points sit on the lidar's surfaces, and which directions the scenes barely pin down.
Writes result.json and overlay_before.png / overlay_after.png (lidar points on the colour image)
into the scenes' folder. The lidar's own mount (base_link -> lidar) is taken as measured: the
camera's mount is that mount combined with the solved transform.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from . import geom as G
from . import icp
from .scene import load

# a good calibration: scenes agree this well, and this many camera points sit on the lidar's surfaces
AGREE_DEG, AGREE_M, MIN_FITNESS = 0.5, 0.01, 0.5
TAPE_M = 0.03       # a taped mount is good to about this; moving further hints at a free direction


def fmt(T) -> str:
    xyz, rpy = G.to_xyz_rpy(T)
    return (f"xyz [{xyz[0]:+.3f}, {xyz[1]:+.3f}, {xyz[2]:+.3f}] m  "
            f"rpy [{np.degrees(rpy[0]):+.2f}, {np.degrees(rpy[1]):+.2f}, {np.degrees(rpy[2]):+.2f}] deg")


def overlay(scene, T_lidar_cam, path: Path) -> bool:
    """Lidar points projected onto the colour image, coloured by distance (near red, far blue,
    spread over this scene's distances)."""
    if scene.color is None:
        return False
    from PIL import Image
    img = scene.color.copy()
    T = G.inv(scene.T_link_color) @ G.inv(T_lidar_cam)            # lidar -> colour optical
    p = G.apply(T, scene.lidar)
    p = p[p[:, 2] > 0.2]
    K = scene.K_color
    u = (K[0, 0] * p[:, 0] / p[:, 2] + K[0, 2]).astype(int)
    v = (K[1, 1] * p[:, 1] / p[:, 2] + K[1, 2]).astype(int)
    h, w = img.shape[:2]
    ok = (u >= 0) & (u < w - 1) & (v >= 0) & (v < h - 1)
    u, v, z = u[ok], v[ok], p[ok, 2]
    lo, hi = (np.percentile(z, [5, 95]) if len(z) else (0.5, 4.5))   # colours span this scene's distances
    t = np.clip((z - lo) / max(hi - lo, 0.1), 0, 1)
    col = np.stack([255 * (1 - t), 255 * (1 - np.abs(2 * t - 1)), 255 * t], axis=1).astype(np.uint8)
    for du in (0, 1):
        for dv in (0, 1):
            img[v + dv, u + du] = col
    Image.fromarray(img).save(path)
    return True


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenes", nargs="+", help="scene_NN.npz files, or the folder holding them")
    ap.add_argument("--search", action="store_true", help="coarse search around the guess (after moving the camera)")
    ap.add_argument("--fix", default="", help="translation axes to hold at live_map.yaml's (taped) value, e.g. z "
                    "or xz: for directions the scenes cannot pin down (lidar frame)")
    ap.add_argument("--min-range", type=float, default=0.3, help="camera depth used from (m)")
    ap.add_argument("--max-range", type=float, default=2.0, help="camera depth used up to (m): a D4xx's depth error grows with the square of distance (centimetres at 3 m), and a few far points (a ceiling) tilt the fit")
    a = ap.parse_args(argv)
    fix = tuple(dict.fromkeys(a.fix.lower().replace(",", "")))
    if any(c not in "xyz" for c in fix):
        print("--fix takes x, y and/or z", file=sys.stderr)
        return 2
    files = []
    for s in a.scenes:
        p = Path(s).expanduser()
        files += sorted(p.glob("scene_*.npz")) if p.is_dir() else [p]
    if not files:
        print("no scenes found (scene_*.npz)", file=sys.stderr)
        return 2
    out_dir = files[0].parent
    scenes = [load(f, a.min_range, a.max_range) for f in files]
    cams = {s.meta.get("camera") for s in scenes}
    if len(cams) > 1:
        print(f"scenes from different cameras: {sorted(cams)}", file=sys.stderr)
        return 2
    camera = cams.pop()
    guess = scenes[0].guess
    for s in scenes:
        if s.meta.get("gyro_max_rad_s", 0) > 0.05:
            print(f"warning: {s.path.name}: the drone moved while recording "
                  f"(lidar gyro up to {s.meta['gyro_max_rad_s']:.2f} rad/s)")
    print(f"camera {camera}, {len(scenes)} scene(s); guess (camera link -> lidar, from live_map.yaml):\n  {fmt(guess)}")
    print("building lidar surfaces ...")
    pairs = [(s.cam, icp.Target.build(s.lidar)) for s in scenes]

    start = guess
    if a.search:
        print("coarse search around the guess (+-30 deg) ...")
        start = icp.coarse_search(guess, pairs)
        for c in fix:
            start[:3, 3]["xyz".index(c)] = guess["xyz".index(c), 3]
        print(f"  start: {fmt(start)}")

    per = []
    for s, pr in zip(scenes, pairs):
        r = icp.solve(start, [pr], fix=fix)
        per.append(r)
        print(f"{s.path.name}: {fmt(r.T)}  fit {r.fitness:.0%}  rms {r.rmse_m * 1000:.1f} mm")
    joint = icp.solve(start, pairs, fix=fix)
    print(f"joint:          {fmt(joint.T)}  fit {joint.fitness:.0%}  rms {joint.rmse_m * 1000:.1f} mm")

    # agreement: the joint solve without each scene in turn (leave-one-out). A single scene may not
    # pin every direction down (vertical walls leave the height free), so comparing scenes one by
    # one would be unfair; with 2 scenes there is nothing to leave out, so it compares them directly
    if len(scenes) >= 3:
        loo = [icp.solve(start, pairs[:i] + pairs[i + 1:], fix=fix).T for i in range(len(pairs))]
        for f, T in zip(files, loo):
            print(f"without {f.name}: {fmt(T)}")
    else:
        loo = [r.T for r in per]
    spread_deg = max((G.rot_deg(G.inv(joint.T) @ T) for T in loo), default=0.0)
    spread_m = max((float(np.linalg.norm(T[:3, 3] - joint.T[:3, 3])) for T in loo), default=0.0)
    weak = icp.weak_directions(joint.H)
    moved_deg = G.rot_deg(G.inv(guess) @ joint.T)
    moved_m = float(np.linalg.norm(joint.T[:3, 3] - guess[:3, 3]))
    problems = []
    if len(scenes) < 3:
        problems.append(f"only {len(scenes)} scene(s): record 3-5 to check the result")
    if len(scenes) > 1 and (spread_deg > AGREE_DEG or spread_m > AGREE_M):
        problems.append(f"leaving one scene out changes the result by up to {spread_deg:.2f} deg / {spread_m * 1000:.0f} mm "
                        f"(good: under {AGREE_DEG} deg / {AGREE_M * 1000:.0f} mm)")
    if joint.fitness < MIN_FITNESS:
        problems.append(f"only {joint.fitness:.0%} of the camera's points sit on the lidar's surfaces "
                        "(a poor guess? try --search; or too little overlap)")
    shift = joint.T[:3, 3] - guess[:3, 3]
    big = [f"{'xyz'[i]} {shift[i] * 1000:+.0f} mm" for i in range(3) if abs(shift[i]) > TAPE_M and "xyz"[i] not in fix]
    if big:   # a note, not a problem: taped points are rarely the sensors' optical origins
        print("note: moved from live_map.yaml's mount by " + ", ".join(big) + f" (more than a tape's {TAPE_M * 100:.0f} cm). "
              "Fine if the leave-one-out check passes; otherwise the scenes may not pin it down (add tilted scenes or --fix)")
    if fix:
        print(f"held at live_map.yaml's value: {', '.join(fix)} (lidar frame)")
    if weak:
        problems.append("the scenes barely pin down: " + ", ".join(weak) +
                        " (add surfaces facing other ways: a corner, boxes, steps)")

    T_base_cam = scenes[0].T_base_lidar @ joint.T
    xyz, rpy = G.to_xyz_rpy(T_base_cam)
    print(f"\nchange from the guess: {moved_deg:.2f} deg, {moved_m * 1000:.0f} mm")
    print(f"stable within (leave one scene out): {spread_deg:.2f} deg, {spread_m * 1000:.1f} mm")
    print("\nlive_map.yaml, sensor " + camera + " (with the lidar's mount as it is now):")
    print("    mount:\n      measured: true\n"
          f"      xyz: [{xyz[0]:.4f}, {xyz[1]:.4f}, {xyz[2]:.4f}]\n"
          f"      rpy: [{rpy[0]:.5f}, {rpy[1]:.5f}, {rpy[2]:.5f}]")
    print("\n" + ("PROBLEMS:\n  - " + "\n  - ".join(problems) if problems else "OK: consistent, well constrained"))

    o1 = overlay(scenes[0], guess, out_dir / "overlay_before.png")
    o2 = overlay(scenes[0], joint.T, out_dir / "overlay_after.png")
    res = {"schema": "aeromosaix.lidar_camera_calib/1", "camera": camera, "scenes": [f.name for f in files],
           "T_lidar_camera_link": joint.T.tolist(), "T_base_camera_link": T_base_cam.tolist(),
           "mount": {"xyz": xyz.round(4).tolist(), "rpy": rpy.round(5).tolist()},
           "T_base_lidar": scenes[0].T_base_lidar.tolist(), "fitness": joint.fitness, "rmse_m": joint.rmse_m,
           "fixed": list(fix), "spread_deg": spread_deg, "spread_m": spread_m, "weak": weak, "problems": problems,
           "per_scene": [{"scene": f.name, "T": r.T.tolist(), "fitness": r.fitness, "rmse_m": r.rmse_m}
                         for f, r in zip(files, per)]}
    (out_dir / "result.json").write_text(json.dumps(res, indent=1))
    print(f"\nwrote {out_dir / 'result.json'}" + (f", overlay_before.png, overlay_after.png" if o1 and o2 else ""))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
