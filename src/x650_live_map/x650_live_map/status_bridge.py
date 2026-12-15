"""Status bridge: watches the live map's topics and writes the state file (state.py).

Listen-only. Big messages (camera metadata, the nvblox map slice) are taken serialized
(raw=True) and only their header stamp is read, so this Python node stays cheap.
"""
from __future__ import annotations

import time
from pathlib import Path

import yaml

from . import state as S

NS = "/camera/camera"


def main(args=None) -> None:
    import rclpy
    from isaac_ros_visual_slam_interfaces.msg import VisualSlamStatus
    from nav_msgs.msg import Odometry
    from nvblox_msgs.msg import DistanceMapSlice
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from realsense2_camera_msgs.msg import Metadata

    class Bridge(Node):
        def __init__(self):
            super().__init__("live_map_status")
            cfg_path = self.declare_parameter("config", "").value
            cfg = yaml.safe_load(Path(cfg_path).read_text())
            st = cfg["status"]
            self.path = Path(st["path"])
            self.stale_s = float(st["stale_s"])
            self.mount_measured = bool(cfg["mount"]["measured"])
            self.container = "/" + cfg["container"].lstrip("/")
            self.profile = dict(cfg["camera"])
            self.enabled = [s for s in S.STREAMS if cfg["camera"].get(f"enable_{s}", False)]
            self.camera = {s: S.Rate() for s in S.STREAMS}
            self.vslam, self.map = S.Rate(), S.Rate()
            self.vo_state = None
            self.track_ms = None
            self.pose = None
            q = qos_profile_sensor_data
            for s in self.enabled:
                self.create_subscription(Metadata, f"{NS}/{s}/metadata",
                                         lambda _m, s=s: self.camera[s].tick(time.monotonic()), q, raw=True)
            self.create_subscription(VisualSlamStatus, "/visual_slam/status", self.on_status, q)
            self.create_subscription(Odometry, "/visual_slam/tracking/odometry", self.on_odom, q)
            self.create_subscription(DistanceMapSlice, "/nvblox_node/static_map_slice",
                                     lambda _m: self.map.tick(time.monotonic()), q, raw=True)
            self.create_timer(1.0 / float(st["rate_hz"]), self.write)
            self.get_logger().info(f"writing {self.path} at {st['rate_hz']} Hz")

        def on_status(self, msg):
            self.vo_state = int(msg.vo_state)
            self.track_ms = msg.track_execution_time * 1000.0

        def on_odom(self, msg):
            self.vslam.tick(time.monotonic())
            p, o = msg.pose.pose.position, msg.pose.pose.orientation
            self.pose = {"x": round(p.x, 3), "y": round(p.y, 3), "z": round(p.z, 3),
                         "yaw_deg": round(S.yaw_deg(o.x, o.y, o.z, o.w), 1), "frame": msg.header.frame_id}

        def write(self):
            state = S.build(time.monotonic(), time.time(), self.camera, self.vslam, self.vo_state, self.pose,
                            self.track_ms, self.map, stale_s=self.stale_s, mount_measured=self.mount_measured,
                            enabled=self.enabled, thermal=S.max_temperature(),
                            container=self.container, profile=self.profile)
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
