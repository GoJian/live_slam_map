#!/usr/bin/env python3
"""Record a flow/range cross-check run: the down camera and PX4's flow + rangefinder (listen-only).

    . /opt/ros/jazzy/setup.bash
    python3 tools/calib/record_flow.py                  # 60 s; drone disarmed, props off

Move the drone by hand over textured ground (a rug, gravel, grass; not a plain floor), 0.4-1.5 m
up: slow sweeps forward/back and left/right, small circles, a few tilts, and hold still at 3-4
heights for a few seconds each. Then:

    tools/calib/.venv/bin/flow-check ~/Flight_Data/calibration/<date>_flow/run_NN.npz

Reads the down camera's topics (the live map keeps running) and the MAVLink copy the console
forwards to the recorder (127.0.0.1:14560, free while nothing records). Sends nothing.
"""
import argparse
import json
import socket
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

BEAM_HALF_DEG = 3.0          # the rangefinder's 6 deg beam: the depth compared is inside this cone


class Rec(Node):
    def __init__(self, a):
        super().__init__("calib_record_flow")
        ns = f"/{a.camera}/{a.camera}"
        self.gray, self.t_gray, self.s_gray = [], [], []
        self.dep, self.t_dep, self.s_dep = [], [], []
        self.kc = self.kd = None
        q = qos_profile_sensor_data
        self.create_subscription(Image, f"{ns}/color/image_raw", self.on_color, q)
        self.create_subscription(Image, f"{ns}/depth/image_rect_raw", self.on_depth, q)
        self.create_subscription(CameraInfo, f"{ns}/color/camera_info", lambda m: setattr(self, "kc", np.array(m.k).reshape(3, 3)), q)
        self.create_subscription(CameraInfo, f"{ns}/depth/camera_info", lambda m: setattr(self, "kd", np.array(m.k).reshape(3, 3)), q)

    def on_color(self, m):
        if m.encoding not in ("rgb8", "bgr8"):
            return
        c = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        self.gray.append((c.astype(np.uint16).sum(axis=2) // 3).astype(np.uint8))
        self.t_gray.append(time.time()); self.s_gray.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)

    def on_depth(self, m):
        if self.kd is None or m.encoding not in ("16UC1", "mono16"):
            return
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.step // 2)[:, :m.width]
        cx, cy, f = self.kd[0, 2], self.kd[1, 2], self.kd[0, 0]
        r = max(2, int(f * np.tan(np.radians(BEAM_HALF_DEG))))
        roi = d[int(cy) - r:int(cy) + r + 1, int(cx) - r:int(cx) + r + 1]
        v = roi[roi > 0]
        whole = d[d > 0]
        self.dep.append((np.median(v) / 1000 if v.size > roi.size * 0.3 else np.nan,
                         np.median(whole) / 1000 if whole.size else np.nan, v.size / roi.size))
        self.t_dep.append(time.time()); self.s_dep.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--camera", default="camera_down")
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--port", type=int, default=14560, help="the console's MAVLink copy for the recorder")
    ap.add_argument("--out", help="folder (default ~/Flight_Data/calibration/<date>_flow)")
    a = ap.parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("127.0.0.1", a.port))
    except OSError:
        print(f"127.0.0.1:{a.port} is in use: a recording is running (stop it first) or another listener has it")
        return 1
    sock.setblocking(False)
    out = Path(a.out).expanduser() if a.out else Path.home() / "Flight_Data" / "calibration" / f"{time.strftime('%Y-%m-%d')}_flow"
    out.mkdir(parents=True, exist_ok=True)
    path = out / f"run_{len(list(out.glob('run_*.npz'))):02d}.npz"
    rclpy.init()
    node = Rec(a)
    mav, t_mav = bytearray(), []
    offs = []
    print(f"recording {a.seconds:.0f} s: move the drone by hand over textured ground (see --help) ...", flush=True)
    t0 = time.time(); last = t0
    while time.time() - t0 < a.seconds:
        rclpy.spin_once(node, timeout_sec=0.01)
        while True:
            try:
                b = sock.recv(65535)
            except BlockingIOError:
                break
            offs.append((len(mav), len(b))); t_mav.append(time.time()); mav += b
        if time.time() - last > 10:
            last = time.time()
            print(f"  {last - t0:4.0f} s: {len(node.gray)} colour frames, {len(node.dep)} depth, {len(t_mav)} MAVLink datagrams", flush=True)
    sock.close()
    if not node.gray or not t_mav or node.kc is None:
        print("nothing usable: is the live map running with the down camera, and PX4 connected?")
        rclpy.shutdown(); return 1
    dep = np.array(node.dep, float).reshape(-1, 3)
    np.savez_compressed(path, gray=np.stack(node.gray), t_gray=np.array(node.t_gray), stamp_gray=np.array(node.s_gray),
                        K_color=node.kc, depth_beam_m=dep[:, 0], depth_median_m=dep[:, 1], depth_valid=dep[:, 2],
                        t_depth=np.array(node.t_dep), stamp_depth=np.array(node.s_dep),
                        mavlink=np.frombuffer(bytes(mav), np.uint8), mav_off=np.array(offs, np.int64).reshape(-1, 2),
                        t_mav=np.array(t_mav),
                        meta=json.dumps({"camera": a.camera, "seconds": a.seconds, "beam_half_deg": BEAM_HALF_DEG,
                                         "time": time.strftime("%Y-%m-%dT%H:%M:%S")}))
    print(f"saved {path}: {len(node.gray)} colour frames, {len(node.dep)} depth, {len(t_mav)} MAVLink datagrams")
    node.destroy_node(); rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
