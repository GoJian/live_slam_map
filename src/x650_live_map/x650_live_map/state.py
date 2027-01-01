"""Live map state: rates, ages and the JSON state file. No ROS imports, so it is unit-tested alone.

The state file is the interface to everything outside ROS (flight_console, the autonomy):
they read it; they never import rclpy (docs/CONVENTIONS.md). Format "aeromosaix.live_map/1":

    {"schema", "time", "ok", "problems": [..], "mount_measured",
     "camera": {"depth": {"hz", "age_s"}, "color": .., "infra1": .., "infra2": ..},
     "vslam": {"state", "hz", "age_s", "pose": {"x", "y", "z", "yaw_deg"} | null, "track_ms"},
     "map": {"hz", "age_s"}, "thermal": {"max_c", "zone"},
     "container", "profile": {depth_profile, color_profile, enable_*, serial, emitter_enabled, ...},
     "sensors": {name: {"type", "hz", "age_s"}},          (added by ADR 0002)
     "keeper": {"age_s"},                                 (added by ADR 0002; map.json's age)
     "environment": {"class": "indoor"|"outdoor"|null, "up", "side", "ceiling_m", "points",
                     "source": "lidar", "age_s"} | null}  (additive, 2027-01-01; environment.py)

"camera" is the RealSense named `camera` (the recorder's).

flight_recorder reads "container" and "profile" to attach its recorder to this camera.
"""
from __future__ import annotations

import json
import math
import os
import struct
import tempfile
from collections import deque
from pathlib import Path
from typing import Dict, Iterable, Optional

SCHEMA = "aeromosaix.live_map/1"
VO_STATES = {0: "unknown", 1: "tracking", 2: "failed"}
STREAMS = ("depth", "color", "infra1", "infra2")


class Rate:
    """Arrival rate over a sliding window, and the age of the last arrival (monotonic seconds)."""

    def __init__(self, window_s: float = 2.0):
        self.window_s = window_s
        self.times: deque = deque()

    def tick(self, now: float) -> None:
        self.times.append(now)
        self._trim(now)

    def _trim(self, now: float) -> None:
        while self.times and now - self.times[0] > self.window_s:
            self.times.popleft()

    def hz(self, now: float) -> float:
        self._trim(now)
        if len(self.times) < 2:
            return 0.0
        span = self.times[-1] - self.times[0]
        return (len(self.times) - 1) / span if span > 0 else 0.0

    def age(self, now: float) -> Optional[float]:
        return None if not self.times else now - self.times[-1]


def yaw_deg(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.degrees(math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz)))


def header_stamp(cdr: bytes) -> Optional[float]:
    """Header stamp of a serialized message whose first field is std_msgs/Header (CDR, 4-byte
    encapsulation). Lets the bridge watch big messages without deserializing them."""
    if len(cdr) < 12:
        return None
    endian = "<" if cdr[1] & 1 else ">"
    sec, nsec = struct.unpack_from(endian + "iI", cdr, 4)
    return sec + nsec * 1e-9


def max_temperature(root: str = "/sys/class/thermal") -> Optional[dict]:
    best = None
    for zone in Path(root).glob("thermal_zone*"):
        try:
            t = int((zone / "temp").read_text().strip()) / 1000.0
            name = (zone / "type").read_text().strip()
        except (OSError, ValueError):
            continue
        if t > -40 and (best is None or t > best["max_c"]):
            best = {"max_c": round(t, 1), "zone": name}
    return best


def _r(x: Optional[float], nd: int = 2) -> Optional[float]:
    return None if x is None else round(x, nd)


def build(now: float, wall: float, camera: Dict[str, Rate], vslam: Rate, vo_state: Optional[int],
          pose: Optional[dict], track_ms: Optional[float], map_rate: Rate, *,
          stale_s: float, mount_measured: bool, enabled: Iterable[str] = STREAMS,
          thermal: Optional[dict] = None, container: Optional[str] = None,
          profile: Optional[dict] = None, sensors: Optional[Dict[str, tuple]] = None,
          unmeasured: Iterable[str] = (), keeper_age: Optional[float] = None,
          keeper_on: bool = False, environment: Optional[dict] = None) -> dict:
    """The state dictionary written to the state file."""
    problems = []
    cam = {}
    for s in enabled:
        r = camera[s]
        age = r.age(now)
        cam[s] = {"hz": _r(r.hz(now), 1), "age_s": _r(age)}
        if age is None or age > stale_s:
            problems.append(f"camera {s} stream down")
    v_age = vslam.age(now)
    if v_age is None or v_age > stale_s:
        state = "down"
    else:
        state = VO_STATES.get(vo_state, "unknown") if vo_state is not None else "unknown"
    if state != "tracking":
        problems.append(f"visual odometry {state}")
    m_age = map_rate.age(now)
    if m_age is None or m_age > max(stale_s, 2.5):   # nvblox publishes its slice at about 5 Hz
        problems.append("map not updating")
    sens = {}
    for name, (kind, r) in (sensors or {}).items():
        age = r.age(now)
        sens[name] = {"type": kind, "hz": _r(r.hz(now), 1), "age_s": _r(age)}
        if (age is None or age > stale_s) and not (kind == "realsense" and name == "camera"):
            problems.append(f"sensor {name} down")       # `camera` is reported per stream above
    if keeper_on and (keeper_age is None or keeper_age > 5.0):
        problems.append("map keeper not running")
    unmeasured = list(unmeasured)
    if not mount_measured and not unmeasured:
        unmeasured = ["camera"]
    if unmeasured:
        problems.append(f"mount not measured: {', '.join(unmeasured)} (the map's up and the hazard "
                        f"directions assume the sensor sits level, facing forward)")
    return {
        "schema": SCHEMA, "time": round(wall, 3),
        "ok": not [p for p in problems if not p.startswith("mount not measured")],
        "problems": problems, "mount_measured": not unmeasured,
        "camera": cam,
        "vslam": {"state": state, "hz": _r(vslam.hz(now), 1), "age_s": _r(v_age),
                  "pose": pose if state == "tracking" else None, "track_ms": _r(track_ms)},
        "map": {"hz": _r(map_rate.hz(now), 1), "age_s": _r(m_age)},
        "thermal": thermal, "container": container, "profile": profile,
        "sensors": sens, "keeper": {"age_s": _r(keeper_age)} if keeper_on else None,
        "environment": environment,
    }


def write_atomic(path: Path, state: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=path.parent, prefix=".state.")
    try:
        with os.fdopen(fd, "w") as f:
            json.dump(state, f, separators=(",", ":"))
        os.chmod(tmp, 0o644)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def read(path: Path, now_wall: float, max_age_s: float = 3.0) -> Optional[dict]:
    """The state if the file exists and is fresh (for readers; the recorder has its own copy)."""
    try:
        st = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None
    if st.get("schema") != SCHEMA or now_wall - float(st.get("time", 0)) > max_age_s:
        return None
    return st
