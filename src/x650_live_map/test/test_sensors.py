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


LIVOX = {"name": "lidar", "type": "lidar", "driver": "livox", "ip": "10.41.11.100", "host_ip": "10.41.11.1",
         "width": 720, "height": 48, "below_deg": 7.0, "above_deg": 52.0,
         "mount": {"measured": False, "xyz": [0, 0, 0.15], "rpy": [0, 0, 0]}}


def test_livox_lidar_is_started_by_the_live_map():
    p = SN.plan({"sensors": [dict(RS), dict(LIVOX)]})
    (lv,) = p["livox"]
    assert lv["points"] == "/livox/lidar" and lv["frame"] == "lidar_link" and lv["publish_hz"] == 10.0
    assert ("pointcloud", "/livox/lidar") in p["nvblox"]["remaps"]
    assert p["nvblox"]["params"]["pointcloud2_timestamps_are_relative"] is False   # absolute ns per point
    assert p["nvblox"]["params"]["use_lidar_motion_compensation"] is False         # host-clock stamps
    assert {"name": "mount_lidar", "child": "lidar_link", "xyz": [0, 0, 0.15], "rpy": [0, 0, 0],
            "measured": False} in p["mounts"]
    cfg = SN.livox_config(lv)
    assert cfg["lidar_configs"][0]["ip"] == "10.41.11.100"
    for key in ("MID360", "Mid360s"):          # the Mid-360S reports itself as either
        host = cfg[key]["host_net_info"][0]
        assert host["host_ip"] == "10.41.11.1" and host["point_data_port"] == 56301
        assert cfg[key]["lidar_net_info"]["point_data_port"] == 56300
    par = SN.livox_params(lv, "/run/live-map/livox_lidar.json")
    assert par["xfer_format"] == 0 and par["frame_id"] == "lidar_link" and par["multi_topic"] == 0


def test_the_lidar_imu_is_republished_in_si_units_and_its_own_frame():
    (imu,) = SN.plan({"sensors": [dict(RS), dict(LIVOX)]})["livox_imu"]
    assert imu["in"] == "/livox/imu" and imu["out"] == "/lidar/imu"
    assert imu["parent"] == "lidar_link" and imu["frame"] == "lidar_imu_link"
    assert imu["xyz"] == SN.MID360_IMU_XYZ and imu["rpy"] == [0, 0, 0] and not imu["measured"]
    assert imu["accel_scale"] == 9.80665
    (imu,) = SN.plan({"sensors": [dict(RS), dict(LIVOX, imu={"out": "/x/imu", "xyz": [0, 0, 0.01], "rpy": [0.01, 0, 0],
                                                   "measured": True})]})["livox_imu"]
    assert imu["out"] == "/x/imu" and imu["xyz"] == [0, 0, 0.01] and imu["rpy"] == [0.01, 0, 0] and imu["measured"]
    assert SN.plan({"sensors": [dict(RS)]})["livox_imu"] == []


@pytest.mark.parametrize("change, msg", [
    ({"driver": "velodyne"}, "driver must be livox"),
    ({"ip": ""}, "needs `ip`"),
    ({"host_ip": None}, "needs `host_ip`"),
])
def test_bad_livox_configs_are_refused(change, msg):
    with pytest.raises(SN.ConfigError, match=msg):
        SN.plan({"sensors": [dict(RS), dict(LIVOX, **change)]})


def test_one_livox_driver_only():
    two = [dict(LIVOX), dict(LIVOX, name="lidar2", map=False)]
    with pytest.raises(SN.ConfigError, match="one Livox driver"):
        SN.plan({"sensors": [dict(RS)] + two})
