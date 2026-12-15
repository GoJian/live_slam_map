import json
import struct
import time

import pytest

from x650_live_map import state as S


def ticks(rate, start, hz, seconds):
    t = start
    while t < start + seconds:
        rate.tick(t)
        t += 1.0 / hz
    return t


def healthy(now):
    cam = {s: S.Rate() for s in S.STREAMS}
    for r in cam.values():
        ticks(r, now - 2.0, 30, 2.0)
    v, m = S.Rate(), S.Rate()
    ticks(v, now - 2.0, 30, 2.0)
    ticks(m, now - 2.0, 5, 2.0)
    return cam, v, m


def test_rate_and_age():
    r = S.Rate(window_s=2.0)
    assert r.hz(0.0) == 0.0 and r.age(0.0) is None
    end = ticks(r, 10.0, 30, 3.0)
    assert r.hz(end) == pytest.approx(30, rel=0.05)
    last = r.times[-1]
    assert r.age(last + 1.0) == pytest.approx(1.0)
    assert r.hz(end + 5.0) == 0.0          # everything left the window


def test_healthy_state_is_ok_but_reports_unmeasured_mount():
    now = 100.0
    cam, v, m = healthy(now)
    st = S.build(now, 1.7e9, cam, v, 1, {"x": 1.0}, 4.5, m, stale_s=2.0, mount_measured=False)
    assert st["ok"] is True
    assert st["vslam"]["state"] == "tracking" and st["vslam"]["pose"] == {"x": 1.0}
    assert len(st["problems"]) == 1 and st["problems"][0].startswith("mount not measured: camera")
    assert st["camera"]["depth"]["hz"] == pytest.approx(30, rel=0.1)
    assert st["schema"] == S.SCHEMA
    assert st["container"] is None and st["profile"] is None
    prof = {"depth_profile": "1280x720x30"}
    st = S.build(now, 0, cam, v, 1, None, None, m, stale_s=2.0, mount_measured=False,
                 container="/live_map", profile=prof)
    assert st["container"] == "/live_map" and st["profile"] == prof


def test_measured_mount_has_no_problems():
    now = 100.0
    cam, v, m = healthy(now)
    st = S.build(now, 0, cam, v, 1, None, None, m, stale_s=2.0, mount_measured=True)
    assert st["ok"] and st["problems"] == []


@pytest.mark.parametrize("vo,expect", [(2, "failed"), (0, "unknown"), (None, "unknown")])
def test_odometry_not_tracking_is_a_problem_and_hides_pose(vo, expect):
    now = 100.0
    cam, v, m = healthy(now)
    st = S.build(now, 0, cam, v, vo, {"x": 1.0}, None, m, stale_s=2.0, mount_measured=True)
    assert st["vslam"]["state"] == expect and st["vslam"]["pose"] is None
    assert not st["ok"] and f"visual odometry {expect}" in st["problems"]


def test_stale_streams_are_down():
    now = 100.0
    cam, v, m = healthy(now - 10.0)      # everything stopped 10 s ago
    st = S.build(now, 0, cam, v, 1, {"x": 1}, None, m, stale_s=2.0, mount_measured=True)
    assert not st["ok"]
    assert st["vslam"]["state"] == "down"
    assert "camera depth stream down" in st["problems"] and "map not updating" in st["problems"]


def test_only_enabled_streams_are_checked():
    now = 100.0
    cam, v, m = healthy(now)
    cam["color"] = S.Rate()                # colour off: never ticks
    st = S.build(now, 0, cam, v, 1, None, None, m, stale_s=2.0, mount_measured=True,
                 enabled=("depth", "infra1", "infra2"))
    assert st["ok"] and "color" not in st["camera"]


def test_header_stamp_from_cdr():
    le = b"\x00\x01\x00\x00" + struct.pack("<iI", 1797316399, 808637939) + b"\x03\x00\x00\x00map\x00"
    assert S.header_stamp(le) == pytest.approx(1797316399.808637939)
    be = b"\x00\x00\x00\x00" + struct.pack(">iI", 12, 500000000)
    assert S.header_stamp(be) == pytest.approx(12.5)
    assert S.header_stamp(b"\x00\x01") is None


def test_yaw():
    assert S.yaw_deg(0, 0, 0, 1) == pytest.approx(0)
    assert S.yaw_deg(0, 0, 0.7071068, 0.7071068) == pytest.approx(90, abs=1e-3)


def test_write_and_read(tmp_path):
    p = tmp_path / "run" / "state.json"
    now = time.time()
    S.write_atomic(p, {"schema": S.SCHEMA, "time": now, "ok": True})
    assert json.loads(p.read_text())["ok"] is True
    assert S.read(p, now)["ok"] is True
    assert S.read(p, now + 10) is None                     # stale
    assert S.read(tmp_path / "missing.json", now) is None
    p.write_text("{not json")
    assert S.read(p, now) is None
    assert [x.name for x in p.parent.iterdir()] == ["state.json"]   # no temp files left


def test_max_temperature(tmp_path):
    for i, (name, mc) in enumerate([("cpu-thermal", 61500), ("gpu-thermal", 63250), ("bad", -256000)]):
        z = tmp_path / f"thermal_zone{i}"
        z.mkdir()
        (z / "type").write_text(name + "\n")
        (z / "temp").write_text(f"{mc}\n")
    assert S.max_temperature(str(tmp_path)) == {"max_c": 63.2, "zone": "gpu-thermal"} or \
        S.max_temperature(str(tmp_path)) == {"max_c": 63.3, "zone": "gpu-thermal"}
    assert S.max_temperature(str(tmp_path / "none")) is None
