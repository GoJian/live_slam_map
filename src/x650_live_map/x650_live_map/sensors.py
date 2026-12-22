"""Sensors -> what to launch (live_map ADR 0002). No ROS imports, so it is unit-tested alone.

The live map is not tied to one camera. config `sensors:` lists any mix of:

  realsense  a RealSense driven inside the container (namespace /<name>/<name>, frames <name>_link,
             <name>_depth_optical_frame, ...). Depth goes to nvblox; its IR pair can feed cuVSLAM.
  depth      any other depth camera whose driver runs outside (ToF, stereo, ZED, ...): a depth image
             (16UC1 mm or 32FC1 m) and its camera_info. Up to 4 depth sensors in all (nvblox limit).
  lidar      a lidar whose driver runs outside: one PointCloud2 topic. nvblox takes one lidar.

Each sensor may have a `mount` (base_link -> its frame, FLU, metres/radians). Leave `mount` out
when the sensor's own driver publishes that transform.

`odometry:` says where the pose comes from: cuVSLAM on one RealSense's IR pair, or an external
nav_msgs/Odometry topic whose publisher also gives the odom -> base_link transform.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional

TYPES = ("realsense", "depth", "lidar")
MAX_DEPTH = 4                     # nvblox: params_.num_cameras <= kMaxNumCameras (4)
RS_KEYS = ("serial", "depth_profile", "color_profile", "enable_depth", "enable_color",
           "enable_infra1", "enable_infra2", "emitter_enabled")
RS_DEFAULTS = {"serial": "", "depth_profile": "1280x720x30", "color_profile": "1280x720x30",
               "enable_depth": True, "enable_color": True, "enable_infra1": True, "enable_infra2": True,
               "emitter_enabled": 1}


class ConfigError(ValueError):
    pass


def rs_ns(name: str) -> str:
    """The topic namespace of a RealSense: same layout as flight_recorder's launch (/camera/camera)."""
    return f"/{name}/{name}"


def sensors(cfg: dict) -> List[dict]:
    """The validated sensor list. An old-style config (one `camera:` block and a `mount:`) still works."""
    if "sensors" in cfg:
        raw = cfg["sensors"]
    elif "camera" in cfg:
        raw = [dict(cfg["camera"], name="camera", type="realsense", mount=cfg.get("mount"))]
    else:
        raise ConfigError("config has no `sensors:` list")
    if not isinstance(raw, list) or not raw:
        raise ConfigError("`sensors:` must be a non-empty list")
    out, names = [], set()
    for i, s in enumerate(raw):
        if not isinstance(s, dict):
            raise ConfigError(f"sensor {i} is not a mapping")
        name, kind = str(s.get("name", "")), s.get("type")
        if not name.isidentifier():
            raise ConfigError(f"sensor {i}: name {name!r} must be a plain identifier (it becomes topic and frame names)")
        if name in names:
            raise ConfigError(f"sensor name {name!r} used twice")
        names.add(name)
        if kind not in TYPES:
            raise ConfigError(f"sensor {name}: type must be one of {', '.join(TYPES)}")
        s = dict(s)
        s.setdefault("map", True)
        if kind == "realsense":
            for k, v in RS_DEFAULTS.items():
                s.setdefault(k, v)
            s["frame"] = f"{name}_link"
            if s["map"] and not s["enable_depth"]:
                raise ConfigError(f"sensor {name}: map is on but enable_depth is off")
        elif kind == "depth":
            for k in ("image", "camera_info"):
                if not s.get(k):
                    raise ConfigError(f"sensor {name}: a depth sensor needs `{k}` (topic)")
        else:
            if not s.get("points"):
                raise ConfigError(f"sensor {name}: a lidar needs `points` (PointCloud2 topic)")
            for k in ("width", "height"):
                if int(s.get(k, 0)) <= 0:
                    raise ConfigError(f"sensor {name}: a lidar needs `{k}` (points per ring / rings)")
            if not s.get("vertical_fov_deg") and not ("below_deg" in s and "above_deg" in s):
                raise ConfigError(f"sensor {name}: a lidar needs vertical_fov_deg, or below_deg and above_deg")
        if s.get("mount") is not None:
            m = s["mount"]
            if len(m.get("xyz", [])) != 3 or len(m.get("rpy", [])) != 3:
                raise ConfigError(f"sensor {name}: mount needs xyz and rpy, three numbers each")
            if kind != "realsense" and not s.get("frame"):
                raise ConfigError(f"sensor {name}: a mount needs `frame` (the frame the driver stamps its data with)")
        out.append(s)
    mapped_depth = [s for s in out if s["map"] and s["type"] in ("realsense", "depth")]
    if len(mapped_depth) > MAX_DEPTH:
        raise ConfigError(f"{len(mapped_depth)} depth sensors feed the map; nvblox takes at most {MAX_DEPTH}")
    if len([s for s in out if s["map"] and s["type"] == "lidar"]) > 1:
        raise ConfigError("more than one lidar feeds the map; nvblox takes one (merge the clouds first)")
    if not [s for s in out if s["map"]]:
        raise ConfigError("no sensor feeds the map (map: true)")
    return out


def odometry(cfg: dict, sens: List[dict]) -> dict:
    o = dict(cfg.get("odometry") or {"source": "cuvslam"})
    src = o.get("source", "cuvslam")
    if src == "cuvslam":
        rs = [s for s in sens if s["type"] == "realsense"]
        name = o.get("stereo") or (rs[0]["name"] if rs else None)
        cam = next((s for s in rs if s["name"] == name), None)
        if cam is None:
            raise ConfigError("odometry cuvslam needs a RealSense sensor for its IR pair (odometry.stereo)")
        if not (cam["enable_infra1"] and cam["enable_infra2"]):
            raise ConfigError(f"odometry cuvslam: sensor {name} needs enable_infra1 and enable_infra2")
        return {"source": "cuvslam", "stereo": name, "topic": "/visual_slam/tracking/odometry"}
    if src == "external":
        if not o.get("topic"):
            raise ConfigError("odometry external needs `topic` (nav_msgs/Odometry)")
        return {"source": "external", "topic": o["topic"]}
    raise ConfigError("odometry.source must be cuvslam or external")


def recorder_camera(cfg: dict, sens: List[dict]) -> Optional[dict]:
    """The RealSense flight_recorder attaches to, as the `profile` it checks; None if there is none.
    The recorder records fixed topics under /camera/camera (its launch file), so this is the
    RealSense named `camera`. Without one the live map holds no `profile` and the recorder does
    not attach (with a RealSense of another name the recorder cannot open it either: stop the map)."""
    cam = next((s for s in sens if s["type"] == "realsense" and s["name"] == "camera"), None)
    if cam is None:
        return None
    prof = {k: cam[k] for k in RS_KEYS}
    prof["name"], prof["namespace"] = cam["name"], rs_ns(cam["name"])
    return prof


def realsense_params(s: dict) -> dict:
    p = {"camera_name": s["name"],
         "depth_module.depth_profile": s["depth_profile"], "rgb_camera.color_profile": s["color_profile"],
         # IR follows depth: the driver's own IR default (848x480) next to a 1280x720 depth makes the
         # D436 fail its depth stream ("Depth stream start failure"); the D415 tolerated it.
         "depth_module.infra_profile": s["depth_profile"],
         "enable_accel": False, "enable_gyro": False,   # the D436's IMU: off until cuVSLAM uses it
         "enable_depth": bool(s["enable_depth"]), "enable_color": bool(s["enable_color"]),
         "enable_infra1": bool(s["enable_infra1"]), "enable_infra2": bool(s["enable_infra2"]),
         "depth_module.emitter_enabled": int(s["emitter_enabled"]),
         "align_depth.enable": False, "publish_tf": True}
    if s.get("serial"):
        p["serial_no"] = str(s["serial"])
    return p


def nvblox_inputs(sens: List[dict]) -> dict:
    """nvblox parameters and remappings for the mapped sensors."""
    params: Dict[str, object] = {"use_depth": False, "use_lidar": False, "num_cameras": 0, "use_color": False}
    remaps: List[tuple] = []
    i = 0
    for s in sens:
        if not s["map"]:
            continue
        if s["type"] == "realsense":
            ns = rs_ns(s["name"])
            img, info = f"{ns}/depth/image_rect_raw", f"{ns}/depth/camera_info"
        elif s["type"] == "depth":
            img, info = s["image"], s["camera_info"]
        else:
            params["use_lidar"] = True
            params["lidar_width"], params["lidar_height"] = int(s["width"]), int(s["height"])
            if s.get("vertical_fov_deg"):
                params["lidar_vertical_fov_rad"] = math.radians(float(s["vertical_fov_deg"]))
                params["use_non_equal_vertical_fov_lidar_params"] = False
            else:
                params["use_non_equal_vertical_fov_lidar_params"] = True
                params["min_angle_below_zero_elevation_rad"] = math.radians(float(s["below_deg"]))
                params["max_angle_above_zero_elevation_rad"] = math.radians(float(s["above_deg"]))
            if s.get("min_range_m") is not None:
                params["lidar_min_valid_range_m"] = float(s["min_range_m"])
            remaps.append(("pointcloud", s["points"]))
            continue
        remaps += [(f"camera_{i}/depth/image", img), (f"camera_{i}/depth/camera_info", info)]
        i += 1
    params["num_cameras"] = i
    params["use_depth"] = i > 0
    return {"params": params, "remaps": remaps}


def cuvslam_remaps(name: str) -> List[tuple]:
    ns = rs_ns(name)
    return [("visual_slam/image_0", f"{ns}/infra1/image_rect_raw"),
            ("visual_slam/camera_info_0", f"{ns}/infra1/camera_info"),
            ("visual_slam/image_1", f"{ns}/infra2/image_rect_raw"),
            ("visual_slam/camera_info_1", f"{ns}/infra2/camera_info")]


def mounts(sens: List[dict]) -> List[dict]:
    """Static transforms base_link -> sensor frame, for sensors with a `mount`."""
    out = []
    for s in sens:
        m = s.get("mount")
        if m is None:
            continue
        out.append({"name": f"mount_{s['name']}", "child": s["frame"], "xyz": [float(v) for v in m["xyz"]],
                    "rpy": [float(v) for v in m["rpy"]], "measured": bool(m.get("measured", False))})
    return out


def unmeasured(sens: List[dict]) -> List[str]:
    """Mapped sensors whose position on the drone is not measured yet."""
    return [s["name"] for s in sens if s["map"] and s.get("mount") is not None
            and not s["mount"].get("measured", False)]


def plan(cfg: dict) -> dict:
    """Everything the launch file needs, as plain data."""
    sens = sensors(cfg)
    odo = odometry(cfg, sens)
    return {"sensors": sens, "odometry": odo, "realsense": [s for s in sens if s["type"] == "realsense"],
            "nvblox": nvblox_inputs(sens), "mounts": mounts(sens),
            "cuvslam_remaps": cuvslam_remaps(odo["stereo"]) if odo["source"] == "cuvslam" else None,
            "recorder_camera": recorder_camera(cfg, sens), "unmeasured": unmeasured(sens)}
