"""Status bridge: watches the live map's topics and writes the state file (state.py).

Listen-only. Big messages (camera metadata, depth images, lidar clouds, the nvblox map slice) are
taken serialized (raw=True) and never decoded, so this Python node stays cheap.
"""
from __future__ import annotations

import os
import time
from pathlib import Path

import yaml

from . import environment as E
from . import sensors as SN
from . import state as S


def main(args=None) -> None:
    import rclpy
    from isaac_ros_visual_slam_interfaces.msg import VisualSlamStatus
    from nav_msgs.msg import Odometry
    from nvblox_msgs.msg import DistanceMapSlice
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from realsense2_camera_msgs.msg import Metadata
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image, PointCloud2

    class Bridge(Node):
        def __init__(self):
            super().__init__("live_map_status")
            cfg_path = self.declare_parameter("config", "").value
            cfg = yaml.safe_load(Path(cfg_path).read_text())
            plan = SN.plan(cfg)
            st = cfg["status"]
            self.path = Path(st["path"])
            self.stale_s = float(st["stale_s"])
            self.unmeasured = plan["unmeasured"]
            self.container = "/" + cfg["container"].lstrip("/")
            self.profile = plan["recorder_camera"]
            keeper = cfg.get("keeper") or {}
            self.keeper_file = Path(keeper.get("run_dir", "/run/live-map")) / "map.json"
            self.keeper_on = bool(keeper)
            prof = self.profile or {}
            self.enabled = [s for s in S.STREAMS if prof.get(f"enable_{s}", False)]
            self.camera = {s: S.Rate() for s in S.STREAMS}
            self.vslam, self.map = S.Rate(), S.Rate()
            self.sensors = {}
            self.env, self.env_t = E.Environment(), 0.0
            self.vo_state = None
            self.track_ms = None
            self.pose = None
            q = qos_profile_sensor_data
            ns = SN.rs_ns("camera")
            for s in self.enabled:
                self.create_subscription(Metadata, f"{ns}/{s}/metadata",
                                         lambda _m, s=s: self.camera[s].tick(time.monotonic()), q, raw=True)
            for s in plan["sensors"]:
                r = S.Rate()
                self.sensors[s["name"]] = (s["type"], r)
                tick = (lambda _m, r=r: r.tick(time.monotonic()))
                if s["type"] == "realsense":
                    if s["name"] == "camera":
                        self.sensors[s["name"]] = (s["type"], self.camera["depth"])
                        continue
                    self.create_subscription(Metadata, f"{SN.rs_ns(s['name'])}/depth/metadata", tick, q, raw=True)
                elif s["type"] == "depth":
                    self.create_subscription(Image, s["image"], tick, q, raw=True)
                else:
                    # kept serialized; one cloud a second is decoded for indoor / outdoor (environment.py)
                    def on_cloud(m, r=r, lidar=s["type"] == "lidar"):
                        now = time.monotonic()
                        r.tick(now)
                        if lidar and now - self.env_t >= 1.0:
                            self.env_t = now
                            try:
                                self.env.update(E.cloud_xyz(deserialize_message(m, PointCloud2)), now)
                            except Exception as exc:   # noqa: BLE001 - a bad cloud must not stop the state
                                self.get_logger().warning(f"environment: {exc}", throttle_duration_sec=60.0)
                    self.create_subscription(PointCloud2, s["points"], on_cloud, q, raw=True)
            self.create_subscription(VisualSlamStatus, "/visual_slam/status", self.on_status, q)
            self.create_subscription(Odometry, plan["odometry"]["topic"], self.on_odom, q)
            self.external_odo = plan["odometry"]["source"] == "external"
            self.create_subscription(DistanceMapSlice, "/nvblox_node/static_map_slice",
                                     lambda _m: self.map.tick(time.monotonic()), q, raw=True)
            self.create_timer(1.0 / float(st["rate_hz"]), self.write)
            self.get_logger().info(f"writing {self.path} at {st['rate_hz']} Hz")

        def on_status(self, msg):
            self.vo_state = int(msg.vo_state)
            self.track_ms = msg.track_execution_time * 1000.0

        def on_odom(self, msg):
            self.vslam.tick(time.monotonic())
            if self.external_odo:
                self.vo_state = 1          # an external odometry source reports no tracking state
            p, o = msg.pose.pose.position, msg.pose.pose.orientation
            self.pose = {"x": round(p.x, 3), "y": round(p.y, 3), "z": round(p.z, 3),
                         "yaw_deg": round(S.yaw_deg(o.x, o.y, o.z, o.w), 1), "frame": msg.header.frame_id}

        def keeper_age(self):
            try:
                return max(0.0, time.time() - os.stat(self.keeper_file).st_mtime)
            except OSError:
                return None

        def write(self):
            state = S.build(time.monotonic(), time.time(), self.camera, self.vslam, self.vo_state, self.pose,
                            self.track_ms, self.map, stale_s=self.stale_s, mount_measured=not self.unmeasured,
                            enabled=self.enabled, thermal=S.max_temperature(),
                            container=self.container, profile=self.profile, sensors=self.sensors,
                            unmeasured=self.unmeasured, keeper_age=self.keeper_age(), keeper_on=self.keeper_on,
                            environment=self.env.report(time.monotonic()))
            try:
                S.write_atomic(self.path, state)
            except OSError as exc:
                self.get_logger().warning(f"cannot write {self.path}: {exc}", throttle_duration_sec=30.0)

    rclpy.init(args=args)
    node = Bridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
