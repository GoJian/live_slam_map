"""Replay helpers: MAVLink decoding, frames, timing."""
import math
import struct
from pathlib import Path

import numpy as np
import pytest
import yaml

from x650_live_map import replay as R
from x650_live_map import sensors as SN

PKG = Path(__file__).resolve().parents[1]


def v2(msgid, payload, sysid=1, comp=1):
    p = payload.rstrip(b"\0") or b"\0"                     # MAVLink 2 trims trailing zeros
    return bytes([0xFD, len(p), 0, 0, 0, sysid, comp, msgid & 0xFF, (msgid >> 8) & 0xFF, 0]) + p + b"\0\0"


def v1(msgid, payload, sysid=1, comp=1):
    return bytes([0xFE, len(payload), 0, sysid, comp, msgid]) + payload + b"\0\0"


def log(tmp_path, pkts):
    f = tmp_path / "mavlink_log_x.bin"
    f.write_bytes(b"".join(R.REC.pack(t, len(p)) + p for t, p in pkts))
    return f


def test_mavlink_messages_v1_v2_trimmed_and_other_systems_ignored(tmp_path):
    lp = struct.pack("<I6f", 1000, 1.0, 2.0, -3.0, 0, 0, 0)         # velocities zero: trimmed
    aq = struct.pack("<I7f", 1000, 1.0, 0.0, 0.0, 0.0, 0, 0, 0.5)
    at = struct.pack("<I6f", 1000, 0, 0, 0, 0, 0, 0.25)
    f = log(tmp_path, [(10.0, v2(32, lp)), (10.1, v1(31, aq)), (10.2, v2(30, at)),
                       (10.3, v2(32, lp, sysid=255)), (10.4, v2(33, b"\1" * 28)), (10.5, b"\x00junk")])
    out = list(R.mavlink_messages(f))
    assert [o[1] for o in out] == ["LOCAL_POSITION_NED", "ATTITUDE_QUATERNION", "ATTITUDE"]
    assert out[0][2][1:4] == (1.0, 2.0, -3.0) and out[0][2][4:] == (0.0, 0.0, 0.0)
    px = R.px4_poses(f)
    assert px["pos"].shape == (1, 4) and px["yawrate"][0, 1] == pytest.approx(0.25)


def test_frames_ned_frd_to_nwu_flu():
    assert R.ned_to_nwu((1.0, 2.0, -3.0)) == (1.0, -2.0, 3.0)                 # 3 m up, 2 m west
    yaw90 = (math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4))           # facing east in NED
    w, x, y, z = R.frd_ned_to_flu_nwu(*yaw90)
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    assert yaw == pytest.approx(-math.pi / 2)                              # east = -90 deg in NWU


def test_pose_interpolates_and_is_none_outside():
    pos = np.array([[0, 0, 0, 0], [2, 2, 0, -4]], float)
    quat = np.array([[0, 1, 0, 0, 0], [2, math.cos(0.5), 0, 0, math.sin(0.5)]], float)
    p = R.Pose({"pos": pos, "quat": quat})
    (x, y, z), q = p.at(1.0)
    assert (x, y, z) == pytest.approx((1.0, 0.0, 2.0))
    assert np.linalg.norm(q) == pytest.approx(1.0)
    assert p.at(-1) is None and p.at(3) is None


def test_refine_offset_finds_the_shift():
    t = np.arange(0, 60, 0.15)
    sig = lambda tt: np.sin(tt * 0.7) + 0.5 * np.sin(tt * 2.3)
    yr = np.c_[1000 + np.arange(-5, 70, 0.02), sig(np.arange(-5, 70, 0.02))]
    off, r = R.refine_offset(t, sig(t + 0.84), yr, coarse=1000.0)
    assert off == pytest.approx(0.84, abs=0.03) and r > 0.99


def test_replay_config_plans_depth_with_external_odometry():
    cfg = yaml.safe_load((PKG / "config" / "replay_native.yaml").read_text())
    p = SN.plan(cfg)
    assert p["realsense"] == [] and p["odometry"] == {"source": "external", "topic": "/replay/odom"}
    assert ("camera_0/depth/image", "/replay/depth/image") in p["nvblox"]["remaps"]
    assert p["mounts"][0]["child"] == "replay_link" and p["recorder_camera"] is None
