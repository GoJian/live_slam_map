"""Map keeper (live_map ADR 0002): listen-only.

- Keeps nvblox's surface (the mesh, incremental by 0.8 m blocks) in memory within nvblox's radius,
  and appends every change to the run's map product on disk (product.py).
- nvblox forgets what it does not see for a while (TSDF decay: that is how it frees the GPU
  memory its free space takes). The keeper remembers: when nvblox drops a block, the keeper drops
  it too only if a mapped sensor is looking at that place now (the space was seen empty); a block
  dropped out of view is kept, in memory and on disk. A moved object may leave a ghost: for
  hazards and landing that errs on the safe side.
- Logs every odometry message to the product's trajectory.
- Asks nvblox to save its full map (TSDF) every product.snapshot_s while the drone moves, and
  once when it stops (product.Activity). The run's folder is created at the first movement: a
  drone left on the bench writes nothing. The trajectory is kept at full rate once the folder
  exists (a hover counts as still, and re-integrating a recording needs every pose).
- Once a second: hazards, landing spots and the way home from the map (nav.py), written to
  <run_dir>/map.json, and the console's 3D view to <run_dir>/view.bin. Both atomically.

Nothing here commands the drone.
"""
from __future__ import annotations

import math
import os
import time
from collections import deque
from pathlib import Path

import numpy as np
import yaml

from . import mesh_cdr, nav
from . import sensors as SN
from .product import Activity, Product
from .state import write_atomic

MAP_SCHEMA = "aeromosaix.live_map.map/1"


def write_bytes_atomic(path: Path, data: bytes) -> None:
    tmp = path.with_name("." + path.name + ".tmp")
    with open(tmp, "wb") as f:
        f.write(data)
    os.chmod(tmp, 0o644)
    os.replace(tmp, path)


def main(args=None) -> None:
    import rclpy
    from nav_msgs.msg import Odometry
    from nvblox_msgs.msg import Mesh
    from nvblox_msgs.srv import FilePath
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

    class Keeper(Node):
        def __init__(self):
            super().__init__("live_map_keeper")
            cfg_path = self.declare_parameter("config", "").value
            run_dir = self.declare_parameter("run_dir", "").value
            cfg = yaml.safe_load(Path(cfg_path).read_text())
            plan = SN.plan(cfg)
            self.k = cfg.get("keeper") or {}
            self.lcfg = dict(self.k.get("landing") or {})
            prod = cfg.get("product") or {}
            self.out = Path(self.k.get("run_dir", "/run/live-map"))
            self.out.mkdir(parents=True, exist_ok=True)
            nb = cfg.get("nvblox") or {}
            self.clear_r = float(nb.get("map_clearing_radius_m", 60.0))
            self.views = nav.sensor_views(plan["sensors"], nb)
            self.quat = None
            self.remembered = set()          # blocks nvblox forgot out of view that the keeper still holds
            self.blocks = {}                 # (ix,iy,iz) -> vertices (k,3) float32, odom frame
            self.pending = {}                # changed since the last flush: idx -> (stamp, v|None, t|None)
            self.block_size = 0.8
            self.points = np.zeros((0, 3), np.float32)
            self.points_dirty = False
            self.pos, self.yaw, self.pose_t = None, 0.0, None
            self.trail = deque(maxlen=600)
            self.last_trail = 0.0
            self.mesh_msgs = 0
            self.compute_ms = None
            self.version = 0
            self.was_moving = False
            meta = {"sensors": [{k: v for k, v in s.items() if k not in ("map",)} for s in plan["sensors"]],
                    "odometry": plan["odometry"], "voxel_size_m": nb.get("voxel_size"),
                    "gpu_radius_m": self.clear_r, "config": cfg_path, "host": os.uname().nodename}
            self.product = None
            self.product_dir, self.product_meta = (Path(run_dir) if run_dir else None), meta
            self.min_free_gb = float(prod.get("min_free_gb", 20.0))
            self.product_error = None
            self.activity = Activity(**(prod.get("activity") or {}))
            self.moving = False
            self.flush_s = float(prod.get("flush_s", 10.0))
            self.snapshot_s = float(prod.get("snapshot_s", 300.0))
            self.last_flush = self.last_snapshot = time.monotonic()
            self.save_cli = self.create_client(FilePath, "/nvblox_node/save_map")
            self.snap_busy = False
            rel = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(Mesh, "/nvblox_node/mesh", self.on_mesh, rel, raw=True)
            self.create_subscription(Odometry, plan["odometry"]["topic"], self.on_odom, qos_profile_sensor_data)
            self.create_timer(1.0 / float(self.k.get("rate_hz", 1.0)), self.tick)
            self.get_logger().info(f"map product: {self.product_dir or 'off'} (from the first movement); "
                                   f"status: {self.out / 'map.json'}")

        # ---- inputs ---------------------------------------------------------------------------
        def on_mesh(self, raw):
            try:
                m = mesh_cdr.parse(raw)
            except ValueError as exc:
                self.get_logger().warning(f"bad mesh message: {exc}", throttle_duration_sec=30.0)
                return
            self.mesh_msgs += 1
            self.block_size = m.block_size or self.block_size
            if m.clear:
                self.blocks.clear()
            evict_r = self.clear_r - 2 * self.block_size
            for i in range(len(m.indices)):
                idx = tuple(int(v) for v in m.indices[i])
                v = m.vertices[i]
                if len(v) == 0:
                    if idx not in self.blocks:
                        continue
                    c = (np.asarray(idx) + 0.5) * self.block_size
                    if self.pos is not None and math.hypot(c[0] - self.pos[0], c[1] - self.pos[1]) >= evict_r:
                        self.blocks.pop(idx, None)       # beyond the radius: memory only, stays on disk
                    elif self.pos is not None and self.quat is not None and \
                            nav.in_view(c, self.pos, self.quat, self.views)[0]:
                        self.blocks.pop(idx, None)       # seen empty now: really gone
                        self.pending[idx] = (m.stamp, None, None)
                    else:
                        self.remembered.add(idx)         # decayed out of view: remember it
                else:
                    self.remembered.discard(idx)
                    self.blocks[idx] = v
                    self.pending[idx] = (m.stamp, v, m.triangles[i])
            self.points_dirty = True

        def on_odom(self, msg):
            p, o = msg.pose.pose.position, msg.pose.pose.orientation
            self.pos = (p.x, p.y, p.z)
            self.quat = (o.w, o.x, o.y, o.z)
            self.yaw = math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.pose_t = time.monotonic()
            self.moving = self.activity.update(time.monotonic(), self.pos, self.yaw)
            if self.moving and self.product is None:
                self.open_product()
            if self.product:
                self.product.pose(t, self.pos, (o.x, o.y, o.z, o.w))
            if t - self.last_trail >= 1.0:
                self.trail.append([round(p.x, 2), round(p.y, 2), round(p.z, 2)])
                self.last_trail = t

        # ---- outputs --------------------------------------------------------------------------
        def tick(self):
            t0 = time.monotonic()
            if self.pos is not None and self.blocks:          # keep memory to the GPU map's radius
                far = [i for i in self.blocks
                       if math.hypot((i[0] + 0.5) * self.block_size - self.pos[0],
                                     (i[1] + 0.5) * self.block_size - self.pos[1]) > self.clear_r + 2 * self.block_size]
                for i in far:
                    del self.blocks[i]
                self.points_dirty |= bool(far)
            if self.points_dirty:
                self.points = (np.concatenate(list(self.blocks.values())) if self.blocks
                               else np.zeros((0, 3), np.float32))
                self.points_dirty = False
                self.version += 1
            pos = self.pos
            fresh = pos is not None and self.pose_t is not None and t0 - self.pose_t < 2.0
            haz = sites = home = None
            if fresh:
                haz = nav.hazards(self.points, pos, self.yaw, radius=float(self.k.get("hazard_radius_m", 15.0)))
                sites = nav.landing_sites(self.points, pos, **self.lcfg)
                dist = math.hypot(pos[0], pos[1])
                home = {"x": 0.0, "y": 0.0, "dist_m": round(dist, 1),
                        "clear_m": nav.segment_clearance(self.points, pos, (0.0, 0.0, pos[2])) if dist > 0.5 else None}
            self.compute_ms = round((time.monotonic() - t0) * 1000.0, 1)
            if t0 - self.last_flush >= self.flush_s:
                self.flush()
            moving = self.activity.active(t0)
            if self.product and self.snapshot_s > 0 and (
                    (moving and t0 - self.last_snapshot >= self.snapshot_s)
                    or (not moving and self.was_moving)):              # once when the drone stops
                self.snapshot()
            self.was_moving = moving
            pose = None if pos is None else {"x": round(pos[0], 2), "y": round(pos[1], 2), "z": round(pos[2], 2),
                                             "yaw_deg": round(math.degrees(self.yaw), 1)}
            doc = {"schema": MAP_SCHEMA, "time": round(time.time(), 3), "frame": "odom", "pose": pose,
                   "pose_fresh": fresh, "blocks": len(self.blocks), "points": int(len(self.points)),
                   "block_size_m": self.block_size, "mesh_msgs": self.mesh_msgs, "version": self.version,
                   "remembered_blocks": len(self.remembered & self.blocks.keys()),
                   "hazards": haz, "landing": sites, "home": home, "compute_ms": self.compute_ms,
                   "moving": moving,
                   "product": self.product_status()}
            try:
                write_atomic(self.out / "map.json", doc)
                if pos is not None:
                    meta = {"t": doc["time"], "version": self.version, "frame": "odom", "pose": pose,
                            "trail": list(self.trail), "sites": (sites or {}).get("sites", []),
                            "hazards": haz, "home": home}
                    write_bytes_atomic(self.out / "view.bin", nav.view_bytes(
                        self.points, pos, meta, radius=float(self.k.get("view_radius_m", 30.0)),
                        voxel=float(self.k.get("view_voxel_m", 0.2)),
                        max_points=int(self.k.get("view_max_points", 60000))))
            except OSError as exc:
                self.get_logger().warning(f"cannot write {self.out}: {exc}", throttle_duration_sec=30.0)

        def open_product(self):
            if not self.product_dir or self.product_error:
                return
            try:
                self.product = Product(self.product_dir, min_free_gb=self.min_free_gb, meta=self.product_meta)
                self.product.free_ok()
                self.last_snapshot = time.monotonic()
                self.get_logger().info(f"the drone moved: writing the map product to {self.product_dir}")
            except OSError as exc:
                self.product_error = f"cannot write {self.product_dir}: {exc}"
                self.get_logger().error(f"map product off: {self.product_error}")

        def product_status(self):
            if self.product:
                return dict(self.product.status(), pending=len(self.pending))
            if not self.product_dir or self.product_error:
                return None if not self.product_error else {"dir": str(self.product_dir), "writing": False,
                                                            "stopped": self.product_error}
            return {"dir": str(self.product_dir), "writing": False, "stopped": None, "waiting": "motion",
                    "pending": len(self.pending)}

        def flush(self):
            self.last_flush = time.monotonic()
            if not self.product:
                return                       # before the first movement: pending holds every block's latest state
            self.product.blocks(self.pending)
            self.product.flush()
            self.pending = {}

        def snapshot(self):
            self.last_snapshot = time.monotonic()
            if not self.product or self.snap_busy or not self.product.free_ok() or not self.save_cli.service_is_ready():
                return
            req = FilePath.Request()
            req.file_path = str(self.product.dir / "nvblox" / time.strftime("snap_%H-%M-%S.nvblx"))
            self.snap_busy = True
            fut = self.save_cli.call_async(req)

            def done(f):
                self.snap_busy = False
                try:
                    ok = f.result().success
                except Exception:   # noqa: BLE001
                    ok = False
                if ok:
                    self.product.snapshots += 1
                else:
                    self.get_logger().warning(f"nvblox did not save {req.file_path}")
            fut.add_done_callback(done)

        def close(self):
            self.flush()
            if self.product:
                self.product.close()

    rclpy.init(args=args)
    node = Keeper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
