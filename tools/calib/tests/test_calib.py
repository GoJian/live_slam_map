import json

import numpy as np

from lidar_camera_calib import geom as G
from lidar_camera_calib import icp, solve
from synth import T_BASE_LIDAR, T_TRUE, cam_points, corner_scene, wall_scene, write_scene


def err(T):
    return G.rot_deg(G.inv(T_TRUE) @ T), float(np.linalg.norm(T[:3, 3] - T_TRUE[:3, 3]))


def guess(dm=0.05, ddeg=5.0):
    return T_TRUE @ G.from_xyz_rpy([dm, -dm, dm], np.radians([ddeg, -ddeg, ddeg]))


def test_rpy_matches_ros_static_transform_convention():
    T = G.from_xyz_rpy([0, 0, 0], [0, np.pi / 2, 0])          # pitch +90: the lens (x) looks down
    assert np.allclose(T[:3, :3] @ [1, 0, 0], [0, 0, -1])
    xyz, rpy = G.to_xyz_rpy(G.from_xyz_rpy([1, 2, 3], [0.1, -0.2, 0.3]))
    assert np.allclose(xyz, [1, 2, 3]) and np.allclose(rpy, [0.1, -0.2, 0.3])


def test_recovers_the_transform_from_a_corner():
    lid = corner_scene()
    r = icp.solve(guess(), [(cam_points(lid), icp.Target.build(lid))])
    deg, m = err(r.T)
    assert deg < 0.2 and m < 0.005 and r.fitness > 0.9
    assert icp.weak_directions(r.H) == []


def test_joint_solve_over_turned_scenes():
    pairs = []
    for yaw in (0, 35, -40):
        lid = corner_scene(yaw)
        pairs.append((cam_points(lid), icp.Target.build(lid)))
    deg, m = err(icp.solve(guess(), pairs).T)
    assert deg < 0.15 and m < 0.004


def test_one_flat_wall_is_reported_as_underconstrained():
    lid = wall_scene()
    r = icp.solve(guess(0.0, 0.0), [(cam_points(lid), icp.Target.build(lid))])
    weak = icp.weak_directions(r.H)
    assert sorted(weak) == ["roll", "y", "z"]      # slides along the wall, spins about its normal (x)


def test_coarse_search_recovers_a_rough_guess():
    lid = corner_scene()
    pairs = [(cam_points(lid), icp.Target.build(lid))]
    start = icp.coarse_search(guess(0.08, 20.0), pairs)
    deg, m = err(icp.solve(start, pairs).T)
    assert deg < 0.2 and m < 0.005


def test_command_end_to_end(tmp_path, capsys):
    for i, yaw in enumerate((0, 30, -30)):
        write_scene(tmp_path / f"scene_{i:02d}.npz", corner_scene(yaw))
    rc = solve.main([str(tmp_path)])
    out = capsys.readouterr().out
    res = json.loads((tmp_path / "result.json").read_text())
    T = np.array(res["T_lidar_camera_link"])
    deg, m = err(T)
    assert deg < 0.3 and m < 0.006, out
    assert np.allclose(np.array(res["T_base_camera_link"]), T_BASE_LIDAR @ T)
    assert rc == 0 and "OK: consistent" in out and "measured: true" in out


def test_fix_holds_a_taped_height_on_vertical_walls():
    from synth import plane
    walls = np.vstack([plane(np.array([2.5, -2.0, -1.0]), np.array([0, 1.0, 0]), np.array([0, 0, 1.0]), 400, 250),
                       plane(np.array([-0.5, 2.0, -1.0]), np.array([1.0, 0, 0]), np.array([0, 0, 1.0]), 300, 250)])
    g = T_TRUE.copy(); g[2, 3] += 0.02                 # taped height 2 cm off
    r = icp.solve(g, [(cam_points(walls), icp.Target.build(walls))], fix=("z",))
    assert abs(r.T[2, 3] - g[2, 3]) < 1e-9             # held exactly
    assert abs(r.T[0, 3] - T_TRUE[0, 3]) < 0.01 and abs(r.T[1, 3] - T_TRUE[1, 3]) < 0.01
