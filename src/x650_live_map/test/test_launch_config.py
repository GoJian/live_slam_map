"""The launch file's parameters, and that the camera matches what flight_recorder records."""
import ast
import importlib.util
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
WS = PKG.parents[2]     # Flight_Autonomy


def launch_module():
    pytest.importorskip("launch_ros")
    spec = importlib.util.spec_from_file_location("live_map_launch", PKG / "launch" / "live_map.launch.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def config():
    import yaml
    return yaml.safe_load((PKG / "config" / "live_map.yaml").read_text())


def test_camera_params_follow_config():
    m, cfg = launch_module(), config()
    p = m.camera_params(cfg["camera"])
    assert p["depth_module.depth_profile"] == "1280x720x30" and p["rgb_camera.color_profile"] == "1280x720x30"
    assert all(p[f"enable_{s}"] is True for s in ("depth", "color", "infra1", "infra2"))
    assert p["publish_tf"] is True and p["align_depth.enable"] is False
    assert "serial_no" not in p
    assert m.camera_params(dict(cfg["camera"], serial="243622063466"))["serial_no"] == "243622063466"


def test_vslam_is_stereo_on_ir_in_base_link():
    m, cfg = launch_module(), config()
    p = m.vslam_params(cfg["vslam"])
    assert p["tracking_mode"] == 0
    assert p["base_frame"] == "base_link" and p["odom_frame"] == "odom"
    assert p["camera_optical_frames"] == ["camera_infra1_optical_frame", "camera_infra2_optical_frame"]


def test_nvblox_bounded_memory():
    m, cfg = launch_module(), config()
    p = m.nvblox_params(cfg["nvblox"])
    assert p["map_clearing_radius_m"] > 0 and p["map_clearing_frame_id"] == "base_link"
    assert p["use_color"] is False and p["num_cameras"] == 1


def test_camera_matches_flight_recorder_defaults():
    """The recorder attaches to this camera, so the live map must stream what it records
    (flight_recorder ADR 0002: depth, colour, both IR at 1280x720x30, namespace /camera/camera)."""
    launch = WS / "flight_recorder" / "ros" / "camera_record.launch.py"
    if not launch.is_file():
        pytest.skip("flight_recorder not checked out next to live_map")
    tree = ast.parse(launch.read_text())
    consts = {t.id: ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
              for t in n.targets if isinstance(t, ast.Name) and t.id in ("NS", "ARGS")}
    cam = config()["camera"]
    assert consts["NS"] == launch_module().NS
    for k in ("depth_profile", "color_profile", "enable_depth", "enable_color", "enable_infra1", "enable_infra2"):
        assert str(cam[k]).lower() == str(consts["ARGS"][k]).lower(), k
