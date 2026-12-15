"""Sensor list -> launch plan (sensors.py)."""
import math

import pytest

from x650_live_map import sensors as SN

RS = {"name": "camera", "type": "realsense", "mount": {"measured": False, "xyz": [0, 0, 0], "rpy": [0, 0, 0]}}


def test_single_realsense_defaults():
    p = SN.plan({"sensors": [dict(RS)]})
    assert p["nvblox"]["params"]["num_cameras"] == 1 and p["nvblox"]["params"]["use_depth"] is True
    assert p["odometry"] == {"source": "cuvslam", "stereo": "camera", "topic": "/visual_slam/tracking/odometry"}
    assert p["cuvslam_remaps"][0] == ("visual_slam/image_0", "/camera/camera/infra1/image_rect_raw")
    assert p["mounts"][0]["child"] == "camera_link"
    assert p["unmeasured"] == ["camera"]
    prof = p["recorder_camera"]
    assert prof["depth_profile"] == "1280x720x30" and prof["enable_infra2"] is True and prof["serial"] == ""


def test_old_style_config_still_works():
    p = SN.plan({"camera": {"depth_profile": "848x480x30"}, "mount": {"measured": True, "xyz": [0, 0, 0], "rpy": [0, 0, 0]}})
    assert p["recorder_camera"]["depth_profile"] == "848x480x30" and p["unmeasured"] == []


def test_mixed_sensors_two_depth_and_a_lidar():
    cfg = {"sensors": [dict(RS),
                       {"name": "down", "type": "realsense", "enable_color": False},
                       {"name": "tof", "type": "depth", "image": "/tof/depth", "camera_info": "/tof/info",
                        "frame": "tof_optical", "mount": {"measured": True, "xyz": [0, 0, -0.1], "rpy": [0, 1.57, 0]}},
                       {"name": "lidar", "type": "lidar", "points": "/lidar/points", "width": 1024, "height": 64,
                        "below_deg": 22.5, "above_deg": 22.5, "min_range_m": 0.3},
                       {"name": "spare", "type": "depth", "image": "/s/d", "camera_info": "/s/i", "map": False}]}
    p = SN.plan(cfg)
    n = p["nvblox"]
    assert n["params"]["num_cameras"] == 3 and n["params"]["use_lidar"] is True
    assert n["params"]["lidar_width"] == 1024 and n["params"]["use_non_equal_vertical_fov_lidar_params"] is True
    assert n["params"]["min_angle_below_zero_elevation_rad"] == pytest.approx(math.radians(22.5))
    assert ("camera_1/depth/image", "/down/down/depth/image_rect_raw") in n["remaps"]
    assert ("camera_2/depth/camera_info", "/tof/info") in n["remaps"]
    assert ("pointcloud", "/lidar/points") in n["remaps"]
    assert not any("/s/d" in r[1] for r in n["remaps"])
    assert [m["child"] for m in p["mounts"]] == ["camera_link", "tof_optical"]
    assert [s["name"] for s in p["realsense"]] == ["camera", "down"]


def test_lidar_only_with_external_odometry():
    cfg = {"sensors": [{"name": "lidar", "type": "lidar", "points": "/p", "width": 1800, "height": 16,
                        "vertical_fov_deg": 30}],
           "odometry": {"source": "external", "topic": "/odom"}}
    p = SN.plan(cfg)
    assert p["nvblox"]["params"]["use_depth"] is False and p["nvblox"]["params"]["num_cameras"] == 0
    assert p["cuvslam_remaps"] is None and p["recorder_camera"] is None and p["realsense"] == []
    assert p["odometry"]["topic"] == "/odom"


@pytest.mark.parametrize("cfg, msg", [
    ({"sensors": []}, "non-empty"),
    ({"sensors": [dict(RS), dict(RS)]}, "twice"),
    ({"sensors": [{"name": "x", "type": "sonar"}]}, "type must be"),
    ({"sensors": [{"name": "a-b", "type": "realsense"}]}, "identifier"),
    ({"sensors": [{"name": "t", "type": "depth", "image": "/i"}]}, "camera_info"),
    ({"sensors": [{"name": "l", "type": "lidar", "points": "/p", "width": 10, "height": 2}]}, "vertical_fov"),
    ({"sensors": [{"name": f"c{i}", "type": "depth", "image": "/i", "camera_info": "/c"} for i in range(5)],
      "odometry": {"source": "external", "topic": "/o"}}, "at most 4"),
    ({"sensors": [{"name": f"l{i}", "type": "lidar", "points": "/p", "width": 1, "height": 1,
                   "vertical_fov_deg": 30} for i in range(2)], "odometry": {"source": "external", "topic": "/o"}}, "one"),
    ({"sensors": [{"name": "t", "type": "depth", "image": "/i", "camera_info": "/c"}]}, "needs a RealSense"),
    ({"sensors": [dict(RS, enable_infra2=False)]}, "enable_infra2"),
    ({"sensors": [{"name": "t", "type": "depth", "image": "/i", "camera_info": "/c",
                   "mount": {"xyz": [0, 0, 0], "rpy": [0, 0, 0]}}], "odometry": {"source": "external", "topic": "/o"}}, "frame"),
])
def test_bad_configs_are_refused(cfg, msg):
    with pytest.raises(SN.ConfigError, match=msg):
        SN.plan(cfg)
