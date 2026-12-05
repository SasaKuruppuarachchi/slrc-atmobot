"""Rough-terrain test course for the TRACKED bot (single source of truth for both simulators).

World frame: metres, Z up, origin at the arena centre. Used by
  * sim/tracked/scene_tracked.py   (Isaac Sim 6 / PhysX: USD prims)
  * sim/tracked/terrain_sil.py     (CPU terrain SIL: heightmap, numbers only)
  * sim/tracked/contact_check.py   (interpenetration check of recorded Isaac frames)

The robot starts in the west, facing east (+X), and meets in order: two speed bumps, a 15 deg ramp with a plateau,
a rubble field, then a crate wall that forces the sonar scan; the arena walls and more crates keep it busy after.
"""
from __future__ import annotations

import math
import random

ARENA = (-2.0, -1.4, 2.0, 1.4)          # x0, y0, x1, y1 inside the walls
WALL_H, WALL_T = 0.25, 0.03
START = (-1.6, -0.15, 0.0)               # x, y, yaw

# half-cylinder speed bumps lying across the course: (x, radius, y0, y1): 20 and 26 mm (above the track's
# 19.5 mm axle height: the track has to climb them with its belt, see sim/tracked/README.md)
BUMPS = [(-1.20, 0.020, -0.70, 0.55), (-0.98, 0.026, -0.70, 0.55)]

# ramp: up over x0..x1 (15 deg), plateau x1..x2, down over x2..x3, across y0..y1
RAMP = dict(x=(-0.65, -0.35, -0.05, 0.25), y=(-0.40, 0.35), h=0.30 * math.tan(math.radians(15)))

# rubble field (static rocks as rotated boxes): region and a fixed seed. Rock heights 6-16 mm are scaled to the
# Pololu-track robot (2026 redesign): 19.5 mm track nose, 11-13 mm under the side panels / motor clamps / belly
# (the first rebuild with 17 mm clearance used 8-26 mm rocks and high-centres on them now: see sim/tracked/README.md)
RUBBLE = dict(x=(0.45, 1.10), y=(-0.55, 0.45), n=70, seed=2016, size=(0.014, 0.040), height=(0.006, 0.016))

# crates (obstacles the sonar must see): (cx, cy, sx, sy, h, yaw_deg)
CRATES = [(1.55, -0.10, 0.22, 0.70, 0.20, 0.0), (0.95, 0.95, 0.24, 0.24, 0.16, 20.0),
          (-0.55, 0.95, 0.16, 0.45, 0.20, 0.0), (-1.05, -1.00, 0.32, 0.22, 0.18, 0.0),
          (0.35, -1.00, 0.22, 0.22, 0.20, 35.0), (1.65, 1.05, 0.22, 0.22, 0.18, 0.0)]


def rocks():
    """List of (cx, cy, sx, sy, h, yaw_rad); deterministic."""
    r = random.Random(RUBBLE["seed"])
    out = []
    x0, x1 = RUBBLE["x"]
    y0, y1 = RUBBLE["y"]
    for _ in range(RUBBLE["n"]):
        s = r.uniform(*RUBBLE["size"])
        out.append((r.uniform(x0, x1), r.uniform(y0, y1), s, s * r.uniform(0.6, 1.4),
                    r.uniform(*RUBBLE["height"]), r.uniform(0, math.pi)))
    return out


def ramp_height(x, y):
    xs, (y0, y1), h = RAMP["x"], RAMP["y"], RAMP["h"]
    if not (y0 <= y <= y1) or not (xs[0] <= x <= xs[3]):
        return 0.0
    if x < xs[1]:
        return h * (x - xs[0]) / (xs[1] - xs[0])
    if x <= xs[2]:
        return h
    return h * (xs[3] - x) / (xs[3] - xs[2])
