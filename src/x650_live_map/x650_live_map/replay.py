"""Replay an old flight into the live map (live_map ADR 0002, "replay"): test only, listen-only.

The first recordings (flight_recorder's native backend, ADR 0001 there) hold depth and colour at
about 7 Hz in a librealsense .db3, and the flight's MAVLink in mavlink_log_*.bin. They have no IR
pair, so cuVSLAM cannot run on them; the pose comes from PX4 instead (LOCAL_POSITION_NED and
ATTITUDE_QUATERNION), which is the live map's "external odometry" path. Played through
config/replay_native.yaml: a `depth` sensor on /replay/depth/*, odometry from /replay/odom.

Frames published (stamped with the time of publishing, so no sim time is needed):
  odom -> base_link     PX4's pose: odom is north-west-up from PX4's local origin, base_link is FLU
  base_link -> replay_link        the camera mount (config/replay_native.yaml, static, by launch)
  replay_link -> replay_depth_optical_frame    the optical convention (z forward, x right, y down)

Timing: the camera file counts from its own start. Its start is found from the two files' last
writes and refined by matching the drone's yaw rate (PX4) with the image's sideways motion.

    ros2 run x650_live_map live_map_replay <session folder> [--rate 1.0] [--start-s 0] [--offset-s X]
"""
from __future__ import annotations

import argparse
import math
import os
import sqlite3
import struct
import sys
import time
from pathlib import Path
from typing import Dict, Optional

import numpy as np

REC = struct.Struct("<dI")           # flight_recorder mavlink_log_*.bin: float64 epoch, uint32 length, packet
MSG = {32: ("LOCAL_POSITION_NED", "<I6f", 28), 31: ("ATTITUDE_QUATERNION", "<I7f", 32), 30: ("ATTITUDE", "<I6f", 28)}
DEPTH = "/device_0/sensor_0/Depth_0/image/"
COLOR = "/device_0/sensor_1/Color_0/image/"


# ---- MAVLink (the three messages we need; no pymavlink in ROS's Python) -------------------------
def mavlink_messages(path: Path):
    """(epoch, name, fields tuple) for LOCAL_POSITION_NED, ATTITUDE_QUATERNION, ATTITUDE from PX4 (sys 1, comp 1)."""
    data = Path(path).read_bytes()
    o = 0
    while o + REC.size <= len(data):
        t, n = REC.unpack_from(data, o)
        pkt = data[o + REC.size:o + REC.size + n]
        o += REC.size + n
        if len(pkt) < 8:
            continue
        if pkt[0] == 0xFD:                    # v2: len, incompat, compat, seq, sys, comp, msgid(3)
            plen, sysid, comp = pkt[1], pkt[5], pkt[6]
            mid = pkt[7] | (pkt[8] << 8) | (pkt[9] << 16)
            payload = pkt[10:10 + plen]
        elif pkt[0] == 0xFE:                  # v1: len, seq, sys, comp, msgid
            plen, sysid, comp, mid = pkt[1], pkt[3], pkt[4], pkt[5]
            payload = pkt[6:6 + plen]
        else:
            continue
        if mid not in MSG or sysid != 1 or comp != 1:
            continue
        name, fmt, size = MSG[mid]
        payload = payload + b"\0" * (size - len(payload))     # v2 trims trailing zeros
        yield t, name, struct.unpack_from(fmt, payload)


def px4_poses(path: Path) -> Dict[str, np.ndarray]:
    """Arrays: pos (t, x, y, z) NED, quat (t, w, x, y, z) body FRD -> NED, yawrate (t, rad/s)."""
    pos, quat, yr = [], [], []
    for t, name, f in mavlink_messages(path):
        if name == "LOCAL_POSITION_NED":
            pos.append((t, f[1], f[2], f[3]))
        elif name == "ATTITUDE_QUATERNION":
            quat.append((t, f[1], f[2], f[3], f[4]))
        else:
            yr.append((t, f[6]))
    return {"pos": np.array(pos), "quat": np.array(quat), "yawrate": np.array(yr)}


def ned_to_nwu(p) -> tuple:
    return (p[0], -p[1], -p[2])


def frd_ned_to_flu_nwu(w, x, y, z) -> tuple:
    """Quaternion body FRD -> NED as body FLU -> NWU (both frames turned 180 deg about x)."""
    return (w, x, -y, -z)


def slerp(q0, q1, a):
    q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
    d = float(q0 @ q1)
    if d < 0:
        q1, d = -q1, -d
    if d > 0.9995:
        q = q0 + a * (q1 - q0)
    else:
        th = math.acos(d)
        q = (math.sin((1 - a) * th) * q0 + math.sin(a * th) * q1) / math.sin(th)
    return q / np.linalg.norm(q)


class Pose:
    """PX4's pose at any time (linear position, slerped attitude), in odom (NWU) / base_link (FLU)."""

    def __init__(self, px4: Dict[str, np.ndarray]):
        self.p, self.q = px4["pos"], px4["quat"]
        if len(self.p) < 2 or len(self.q) < 2:
            raise ValueError("the MAVLink log has no LOCAL_POSITION_NED / ATTITUDE_QUATERNION")

    def at(self, t: float):
        if not (self.p[0, 0] <= t <= self.p[-1, 0]) or not (self.q[0, 0] <= t <= self.q[-1, 0]):
            return None
        xyz = [float(np.interp(t, self.p[:, 0], self.p[:, k])) for k in (1, 2, 3)]
        i = int(np.searchsorted(self.q[:, 0], t))
        i = min(max(i, 1), len(self.q) - 1)
        t0, t1 = self.q[i - 1, 0], self.q[i, 0]
        q = slerp(self.q[i - 1, 1:], self.q[i, 1:], 0.0 if t1 == t0 else (t - t0) / (t1 - t0))
        return ned_to_nwu(xyz), frd_ned_to_flu_nwu(*q)


# ---- the native camera recording ------------------------------------------------------------------
class Native:
    def __init__(self, path: Path):
        self.path = Path(path)
        self.db = sqlite3.connect(f"file:{self.path}?mode=ro", uri=True)
        self.tid = {n: i for i, n in self.db.execute("select id, name from topics")}
        self.last_ns = self.db.execute("select max(timestamp) from messages").fetchone()[0]

    def rows(self, topic: str):
        return self.db.execute("select timestamp, data from messages where topic_id=? order by timestamp",
                               (self.tid[topic],))

    def depth_scale(self) -> float:
        row = self.db.execute("select data from messages where topic_id=?",
                              (self.tid.get(DEPTH.replace("Depth_0/image/", "option/Depth_Units/value"), -1),)).fetchone()
        try:
            return float(row[0][8:].rstrip(b"\0").decode()) if row else 0.001
        except ValueError:
            return 0.001


def decode_depth(data: bytes) -> np.ndarray:
    """compressedDepth (16UC1 PNG after a 12-byte header): millimetres; 65535 (out of range) -> 0."""
    import cv2
    b = bytes(data)
    k = b.find(b"\x89PNG")
    d = cv2.imdecode(np.frombuffer(b[k:], np.uint8), cv2.IMREAD_UNCHANGED)
    d[d == 65535] = 0
    return d


def find_session_files(session: Path):
    db = sorted(Path(session).glob("*.db3"))
    mv = sorted(Path(session).glob("mavlink_log_*.bin"))
    if not db or not mv:
        raise SystemExit(f"{session}: needs a native camera .db3 and a mavlink_log_*.bin")
    return db[0], mv[0]


def coarse_start(db: Path, mav: Path, cam_last_ns: int, mav_last_epoch: float) -> float:
    """Camera start (epoch) from the files' last writes: both closed when the session stopped."""
    return mav_last_epoch + (os.path.getmtime(db) - os.path.getmtime(mav)) - cam_last_ns / 1e9


def image_yaw_rate(native: Native, hfov_deg: float = 69.0):
    """(t_rel s, rad/s) from the colour images' sideways shift (upper half: far scene)."""
    import cv2
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage
    ts, rate, prev = [], [], None
    for t, data in native.rows(COLOR + "data/compressed"):
        m = deserialize_message(data, CompressedImage)
        g = cv2.imdecode(np.frombuffer(m.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        g = np.float32(cv2.resize(g, (320, 180))[30:110])
        if prev is not None and 0 < (t - prev[0]) / 1e9 < 0.5:
            (dx, _), _ = cv2.phaseCorrelate(prev[1], g)
            ts.append(t / 1e9)
            rate.append(-dx * math.radians(hfov_deg) / 320 / ((t - prev[0]) / 1e9))
        prev = (t, g)
    return np.array(ts), np.array(rate)


def refine_offset(ts_rel, rate, yawrate, coarse: float, span_s: float = 3.0, step: float = 0.02):
    best = (0.0, -2.0)
    for off in np.arange(-span_s, span_s + 1e-9, step):
        y = np.interp(ts_rel + coarse + off, yawrate[:, 0], yawrate[:, 1], left=np.nan, right=np.nan)
        ok = np.isfinite(y)
        if ok.sum() < 20:
            continue
        r = float(np.corrcoef(rate[ok], y[ok])[0, 1])
        if r > best[1]:
            best = (float(off), r)
    return best


# ---- the ROS node ---------------------------------------------------------------------------------
def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="live_map_replay", description=__doc__.split("\n\n")[0])
    ap.add_argument("session", type=Path)
    ap.add_argument("--rate", type=float, default=1.0, help="playback speed (1 = real time)")
    ap.add_argument("--start-s", type=float, default=0.0, help="skip this much of the camera recording")
    ap.add_argument("--offset-s", type=float, default=None, help="camera start relative to the coarse estimate (skip the yaw matching)")
    a = ap.parse_args(argv)

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

    db_path, mav_path = find_session_files(a.session)
    native = Native(db_path)
    px4 = px4_poses(mav_path)
    pose = Pose(px4)
    mav_last = max(px4["pos"][-1, 0], px4["quat"][-1, 0])
    coarse = coarse_start(db_path, mav_path, native.last_ns, mav_last)
    if a.offset_s is None:
        ts, rate = image_yaw_rate(native)
        off, r = refine_offset(ts, rate, px4["yawrate"], coarse)
        print(f"time: camera start from file times {coarse:.2f}; yaw-rate match {off:+.2f} s (correlation {r:.2f})", flush=True)
        if r < 0.5:
            print("warning: weak yaw-rate match; check with --offset-s", file=sys.stderr)
    else:
        off = a.offset_s
    cam0 = coarse + off
    scale = native.depth_scale()
    info_rows = {t: d for t, d in native.rows(DEPTH + "camera_info")}

    rclpy.init()
    node = Node("live_map_replay")
    pub_img = node.create_publisher(Image, "/replay/depth/image", 5)
    pub_info = node.create_publisher(CameraInfo, "/replay/depth/camera_info", 5)
    pub_odo = node.create_publisher(Odometry, "/replay/odom", 20)
    tfb, stb = TransformBroadcaster(node), StaticTransformBroadcaster(node)
    st = TransformStamped()
    st.header.stamp = node.get_clock().now().to_msg()
    st.header.frame_id, st.child_frame_id = "replay_link", "replay_depth_optical_frame"
    st.transform.rotation.x, st.transform.rotation.y, st.transform.rotation.z, st.transform.rotation.w = -0.5, 0.5, -0.5, 0.5
    stb.sendTransform(st)

    def send_pose(rec_t: float, stamp):
        pq = pose.at(rec_t)
        if pq is None:
            return False
        (x, y, z), (qw, qx, qy, qz) = pq
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, "odom", "base_link"
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = x, y, z
        r = tf.transform.rotation
        r.w, r.x, r.y, r.z = qw, qx, qy, qz
        tfb.sendTransform(tf)
        od = Odometry()
        od.header.stamp, od.header.frame_id, od.child_frame_id = stamp, "odom", "base_link"
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = x, y, z
        od.pose.pose.orientation = r
        pub_odo.publish(od)
        return True

    frames = [(t, d) for t, d in native.rows(DEPTH + "data/compressedDepth") if t / 1e9 >= a.start_s]
    print(f"replaying {len(frames)} depth frames ({db_path.name}) with PX4's pose ({mav_path.name}) at x{a.rate}",
          flush=True)
    wall0, rel0 = time.monotonic(), frames[0][0] / 1e9 if frames else 0.0
    sent = skipped = 0
    next_odo = 0.0
    from sensor_msgs.msg import CompressedImage
    try:
        for t_ns, data in frames:
            rel = t_ns / 1e9
            due = wall0 + (rel - rel0) / a.rate
            while True:                                       # odometry at ~30 Hz between frames
                now = time.monotonic()
                if now >= due:
                    break
                if now >= next_odo:
                    send_pose(cam0 + rel0 + (now - wall0) * a.rate, node.get_clock().now().to_msg())
                    next_odo = now + 1 / 30
                time.sleep(min(due - now, 1 / 30))
            if not rclpy.ok():
                break
            stamp = node.get_clock().now().to_msg()
            if not send_pose(cam0 + rel, stamp):
                skipped += 1
                continue
            m = deserialize_message(data, CompressedImage)
            d = decode_depth(m.data)
            if abs(scale - 0.001) > 1e-6:
                d = np.clip(d.astype(np.float64) * scale * 1000, 0, 65534).astype(np.uint16)
            img = Image()
            img.header.stamp, img.header.frame_id = stamp, "replay_depth_optical_frame"
            img.height, img.width = d.shape
            img.encoding, img.step = "16UC1", d.shape[1] * 2
            img.data = d.tobytes()
            info = deserialize_message(info_rows.get(t_ns) or next(iter(info_rows.values())), CameraInfo)
            info.header = img.header
            pub_info.publish(info)
            pub_img.publish(img)
            sent += 1
            if sent % 100 == 0:
                print(f"{sent} frames, {rel:.0f} s into the recording", flush=True)
    except KeyboardInterrupt:
        pass
    print(f"done: {sent} frames sent, {skipped} outside the MAVLink log", flush=True)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
