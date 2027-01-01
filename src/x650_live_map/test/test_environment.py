import numpy as np

from x650_live_map import environment as E


def scan(planes, max_r=40.0):
    """Mid-360-like rays (1 deg steps, -7..52 deg) hitting planes given as (normal, offset): n.p = d."""
    az, el = np.meshgrid(np.radians(np.arange(0, 360, 1.0)), np.radians(np.arange(-7, 52, 1.0)))
    d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1).reshape(-1, 3)
    best = np.full(len(d), np.inf)
    for n, off in planes:
        n = np.asarray(n, float)
        dn = d @ n
        with np.errstate(divide="ignore", invalid="ignore"):
            t = off / dn
        best = np.where((t > 0) & (t < best), t, best)
    hit = best < max_r
    return d[hit] * best[hit, None]


GROUND = ([0, 0, -1], 1.0)                      # the floor 1 m below the lidar


def room(w=5.0, l=6.0, ceiling=1.6):
    return [GROUND, ([0, 0, 1], ceiling), ([1, 0, 0], l / 2), ([-1, 0, 0], l / 2), ([0, 1, 0], w / 2), ([0, -1, 0], w / 2)]


def test_a_room_is_indoor_with_its_ceiling():
    m = E.measure(scan(room()))
    assert E.classify(m) == "indoor" and abs(m["ceiling_m"] - 1.6) < 0.02 and m["up"] > 0.9 and m["side"] > 0.95


def test_an_open_field_is_outdoor():
    m = E.measure(scan([GROUND]))
    assert E.classify(m) == "outdoor" and m["up"] == 0 and m["ceiling_m"] is None


def test_a_carport_is_uncertain():
    m = E.measure(scan([GROUND, ([0, 0, 1], 2.0)]))
    # a roof but no walls: up covered, sides open within 15 m -> neither
    assert m["up"] > 0.6 and m["side"] < 0.7 and E.classify(m) is None


def test_a_new_class_must_hold_before_it_is_reported():
    env = E.Environment(hold_s=5.0)
    inside, outside = scan(room()), scan([GROUND])
    for t in range(0, 8):
        r = env.update(inside, float(t))
    assert r["class"] == "indoor"
    for t in range(8, 12):
        r = env.update(outside, float(t))
    assert r["class"] == "indoor"                  # 4 s outside: not yet
    r = env.update(outside, 13.0)
    assert r["class"] == "outdoor"
    assert env.report(30.0)["class"] is None       # no cloud for a while: unknown
