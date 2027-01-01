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


def camera_cfg():
    return next(s for s in config()["sensors"] if s["name"] == "camera")


def test_camera_params_follow_config():
    from x650_live_map import sensors as SN
    p = SN.realsense_params(SN.sensors(config())[0])
    assert p["depth_module.depth_profile"] == "1280x720x30" and p["rgb_camera.color_profile"] == "1280x720x30"
    assert all(p[f"enable_{s}"] is True for s in ("depth", "color", "infra1", "infra2"))
    assert p["publish_tf"] is True and p["align_depth.enable"] is False and p["camera_name"] == "camera"
    assert p["depth_module.infra_profile"] == p["depth_module.depth_profile"]   # the D436 fails depth otherwise
    assert p["enable_accel"] is False and p["enable_gyro"] is False
    assert p["serial_no"] == "264022070305"   # the front D436, named because a second RealSense is connected


def test_vslam_is_stereo_on_ir_in_base_link():
    m, cfg = launch_module(), config()
    p = m.vslam_params(cfg["vslam"])
    assert p["tracking_mode"] == 0
    assert p["base_frame"] == "base_link" and p["odom_frame"] == "odom"
    assert p["camera_optical_frames"] == ["camera_infra1_optical_frame", "camera_infra2_optical_frame"]


def test_nvblox_bounded_memory_and_one_depth_camera():
    from x650_live_map import sensors as SN
    m, cfg = launch_module(), config()
    plan = SN.plan(cfg)
    p = m.nvblox_params(cfg["nvblox"], plan["nvblox"]["params"], "/x/final_2d")
    assert p["map_clearing_radius_m"] > 0 and p["map_clearing_frame_id"] == "base_link"
    assert p["use_color"] is False and p["num_cameras"] == 1 and p["use_lidar"] is True   # + the Livox (2026-12-31)
    assert p["after_shutdown_map_save_path"] == "/x/final_2d"
    assert ("camera_0/depth/image", m.NS + "/depth/image_rect_raw") in plan["nvblox"]["remaps"]
    assert plan["recorder_camera"]["namespace"] == m.NS


def test_camera_matches_flight_recorder_defaults():
    """The recorder attaches to this camera, so the live map must stream what it records
    (flight_recorder ADR 0002: depth, colour, both IR at 1280x720x30, namespace /camera/camera)."""
    launch = WS / "flight_recorder" / "ros" / "camera_record.launch.py"
    if not launch.is_file():
        pytest.skip("flight_recorder not checked out next to live_map")
    tree = ast.parse(launch.read_text())
    consts = {t.id: ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
              for t in n.targets if isinstance(t, ast.Name) and t.id in ("NS", "ARGS")}
    cam = camera_cfg()
    assert consts["NS"] == launch_module().NS
    for k in ("depth_profile", "color_profile", "enable_depth", "enable_color", "enable_infra1", "enable_infra2"):
        assert str(cam[k]).lower() == str(consts["ARGS"][k]).lower(), k


def test_down_camera_streams_but_stays_out_of_the_map():
    """The D415, facing the ground since 2026-12-31 (the rear stand-in from 2026-12-22), is driven and
    reported, but not mapped until its mount is measured; the front `camera` stays the recorder's
    and cuVSLAM's."""
    from x650_live_map import sensors as SN
    cfg = config()
    sens = SN.sensors(cfg)
    rear = next(s for s in sens if s["name"] == "camera_down")
    assert rear["mount"]["rpy"] == [0.0, 1.5708, 0.0]               # pointing down (pitch +90 deg)
    assert rear["type"] == "realsense" and rear["map"] is False and rear["serial"] == "243622063466"
    assert not rear["enable_infra1"] and not rear["enable_infra2"]
    assert rear["enable_color"] and rear["color_profile"] == "424x240x6"   # live view only
    p = SN.realsense_params(rear)
    assert p["depth_module.infra_profile"] == p["depth_module.depth_profile"] == "848x480x15"
    plan = SN.plan(cfg)
    assert [s["name"] for s in plan["realsense"]] == ["camera", "camera_down"]
    assert plan["nvblox"]["params"]["num_cameras"] == 1          # only the front feeds the map
    assert plan["odometry"]["stereo"] == "camera" and plan["recorder_camera"]["name"] == "camera"


def test_the_livox_lidar_maps_from_its_own_subnet():
    """The Livox Mid-360S (2026-12-31): started by the live map, feeds nvblox, 10.41.11.x."""
    from x650_live_map import sensors as SN
    cfg = config()
    plan = SN.plan(cfg)
    (lv,) = plan["livox"]
    assert lv["map"] is True and lv["ip"] == "10.41.11.100" and lv["host_ip"] == "10.41.11.1"
    assert plan["nvblox"]["params"]["use_lidar"] is True
    assert plan["nvblox"]["params"]["lidar_min_valid_range_m"] >= 0.4      # not the drone's own arms
    assert "lidar" not in plan["unmeasured"]                                 # measured 2027-01-01
    m = next(x for x in cfg["sensors"] if x["name"] == "lidar")["mount"]
    assert m["xyz"] == [0.0, 0.0, 0.093] and abs(m["rpy"][0]) < 0.05 and abs(m["rpy"][1]) < 0.05
