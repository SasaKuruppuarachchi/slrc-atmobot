"""Interpenetration checks for the TRACKED bot sim (numpy; run with Isaac's python or any python with numpy).

  python sim/tracked/contact_check.py --cover            colliders enclose every CAD vertex (chassis + gripper)
  python sim/tracked/contact_check.py LOG.npz [--tol 2]  per recorded frame: deepest penetration of any visual
                                                         vertex of the robot into the terrain (ground, bumps, ramp,
                                                         every rock at its logged pose, crates, walls)

The robot visuals are the decimated CAD link STLs (cad/tracked_bot/stl, robot frame, mm): chassis, both track bands,
sprockets/idlers, and the gripper (arm + fingers) turned to the stow angle, i.e. exactly what the video shows. The
LOG.npz is written by run_tracked.py --record (t, robot base pose per frame, rock poses per frame). A frame fails
when a vertex is deeper than --tol mm inside a terrain solid (PhysX keeps contacts a fraction of a mm apart; the
track band is a polygonal loop around 7 contact cylinders, see scene_tracked.py).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import terrain_spec as T  # noqa: E402

CAD = os.path.join(REPO, "cad", "tracked_bot")
MAN = json.load(open(os.path.join(CAD, "manifest.json")))


def read_stl_pts(path):
    data = open(path, "rb").read()
    n = struct.unpack_from("<I", data, 80)[0]
    a = np.frombuffer(data, dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("x", "<u2")]), count=n, offset=84)
    return np.unique(a["v"].reshape(-1, 3).astype(float), axis=0)


def rot_y(deg):
    """Rotation about -Y by deg (the arm's +phi raises the arm), as a matrix acting on robot-frame vectors."""
    p = math.radians(deg)
    c, s = math.cos(p), math.sin(p)
    # x' = x c - z s ; z' = x s + z c   (about the pivot, in the x-z plane)
    return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])


def stow_deg():
    return MAN["joints"]["arm"]["poses_deg"]["stow"]


def robot_points(step=1):
    """Visual vertices in the robot frame (mm), gripper at stow: {link: (N,3)}."""
    piv = np.array(MAN["joints"]["arm"]["origin_mm"], float)
    R = rot_y(stow_deg())
    out = {}
    for link, info in MAN["links"].items():
        p = read_stl_pts(os.path.join(CAD, info["stl"]))[::step]
        if link in ("arm", "finger_l", "finger_r"):
            p = (p - piv) @ R.T + piv
        out[link] = p
    return out


# ------------------------------------------------------------------ colliders (robot frame, mm)
def _inside_prism(P, c, tol):
    k = {"x": 0, "y": 1}[c["axis"]]
    a0, a1 = c["range"]
    ok = (P[:, k] >= a0 - tol) & (P[:, k] <= a1 + tol)
    uv = P[:, [1, 2]] if k == 0 else P[:, [0, 2]]
    poly = np.array(c["poly"], float)
    area = 0.0
    for i in range(len(poly)):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % len(poly)]
        area += x0 * y1 - x1 * y0
    sgn = 1.0 if area > 0 else -1.0
    for i in range(len(poly)):
        p0, p1 = poly[i], poly[(i + 1) % len(poly)]
        e = p1 - p0
        L = math.hypot(*e)
        d = sgn * (e[0] * (uv[:, 1] - p0[1]) - e[1] * (uv[:, 0] - p0[0])) / L   # >0 inside
        ok &= d >= -tol
    return ok


def _inside_box(P, c, tol, R=None, origin=None):
    Q = P if R is None else (P - origin) @ R + origin   # back to the arm frame at phi = 0
    cen, size = np.array(c["center"], float), np.array(c["size"], float)
    return np.all(np.abs(Q - cen) <= size / 2 + tol, axis=1)


def covered(P, tol=0.6):
    """Which robot-frame points lie inside the chassis or (stowed) gripper colliders."""
    ok = np.zeros(len(P), bool)
    for c in MAN["sim_hints"]["chassis_colliders_mm"]:
        ok |= _inside_prism(P, c, tol) if c["kind"] == "prism" else _inside_box(P, c, tol)
    piv = np.array(MAN["joints"]["arm"]["origin_mm"], float)
    R = rot_y(stow_deg())
    for c in MAN["sim_hints"]["gripper_colliders_arm_frame_mm"]:
        # arm frame (a, y, n) == robot frame offsets from the pivot at phi = 0
        cc = dict(c, center=list(np.array(c["center"]) + piv))
        ok |= _inside_box(P, cc, tol, R=R, origin=piv)
    return ok


def cover_report():
    pts = robot_points()
    bad_total = 0
    for link, P in pts.items():
        if link.startswith(("track", "sprocket", "idler")):
            continue          # tracks + sprockets: the 7 contact cylinders per side (checked below)
        ok = covered(P, tol=2.0)
        bad = P[~ok]
        bad_total += len(bad)
        print(f"{link:10s} {len(P):6d} vertices, {len(bad)} more than 2 mm outside every collider",
              "" if not len(bad) else f"e.g. {np.round(bad[:5], 1).tolist()}")
    tr = MAN["track"]
    for t in ("l", "r"):
        P = np.vstack([pts[f"track_{t}"], pts[f"sprocket_{t}"], pts[f"idler_{t}"]])
        xs = np.linspace(tr["drive_x_mm"][t], tr["idler_x_mm"][t], 7)
        d = np.min(np.hypot(P[:, None, 0] - xs[None, :], P[:, None, 2] - tr["axle_z_mm"]), axis=1)
        out = d - tr["outer_radius_mm"]
        print(f"track_{t} + sprockets: {len(P)} vertices, max {out.max():.2f} mm outside the 7 contact cylinders "
              f"(sagitta between cylinders)")
    return bad_total


# ------------------------------------------------------------------ terrain (world, metres -> mm)
def terrain_static():
    """Static solids as lists of (kind, params) in mm."""
    S = []
    for bx, r, y0, y1 in T.BUMPS:
        S.append(("cyl_y", (bx * 1e3, 0.0, r * 1e3, y0 * 1e3, y1 * 1e3)))
    xs, (ry0, ry1), h = T.RAMP["x"], T.RAMP["y"], T.RAMP["h"]
    S.append(("ramp", ([v * 1e3 for v in xs], ry0 * 1e3, ry1 * 1e3, h * 1e3)))
    for (cx, cy, sx, sy, hh, yawd) in T.CRATES:
        S.append(("obox", (cx * 1e3, cy * 1e3, hh * 500.0, sx * 1e3, sy * 1e3, hh * 1e3, math.radians(yawd))))
    x0, y0, x1, y1 = [v * 1e3 for v in T.ARENA]
    S.append(("outside", (x0, y0, x1, y1)))
    return S


def depth_cyl_y(W, cx, cz, r, y0, y1):
    d = r - np.hypot(W[:, 0] - cx, W[:, 2] - cz)
    m = (W[:, 1] >= y0) & (W[:, 1] <= y1) & (W[:, 2] >= 0)
    return np.where(m, d, -1e9)


def depth_ramp(W, xs, y0, y1, h):
    x, y, z = W[:, 0], W[:, 1], W[:, 2]
    top = np.interp(x, xs, [0.0, h, h, 0.0], left=0.0, right=0.0)
    d = np.minimum(top - z, np.minimum(y - y0, y1 - y))
    m = (x > xs[0]) & (x < xs[3])
    return np.where(m, d, -1e9)


def depth_obox(W, cx, cy, cz, sx, sy, sz, yaw, R=None):
    """Penetration depth into an oriented box (centre c, sizes s); R: 3x3 world->box rotation or None (yaw only)."""
    Q = W - np.array([cx, cy, cz])
    if R is None:
        c, s = math.cos(yaw), math.sin(yaw)
        R = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
    Q = Q @ R.T
    h = np.array([sx, sy, sz]) / 2
    return np.min(h - np.abs(Q), axis=1)


def quat_to_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def frame_depths(W, rocks, rock_size, static):
    """Deepest penetration (mm) of world points W (mm) into the ground and every terrain solid; returns (depth, what)."""
    best, what = float(-W[:, 2].max() * 0 + (-W[:, 2]).max()), "ground"
    for kind, p in static:
        if kind == "cyl_y":
            d = depth_cyl_y(W, *p).max()
        elif kind == "ramp":
            d = depth_ramp(W, *p).max()
        elif kind == "obox":
            d = depth_obox(W, *p).max()
        else:
            x0, y0, x1, y1 = p
            d = max((x0 - W[:, 0]).max(), (W[:, 0] - x1).max(), (y0 - W[:, 1]).max(), (W[:, 1] - y1).max())
        if d > best:
            best, what = d, kind
    cen = W.mean(axis=0)
    for i, (pos, q) in enumerate(rocks):
        if np.hypot(*(pos[:2] - cen[:2])) > 250:
            continue
        R = quat_to_R(q).T          # world -> rock
        sx, sy, sz = rock_size[i]
        d = depth_obox(W, pos[0], pos[1], pos[2], sx, sy, sz, 0.0, R=R).max()
        if d > best:
            best, what = d, f"rock{i}"
    return best, what


def check_log(path, tol, step=2):
    L = np.load(path)
    pts = robot_points(step)
    P = np.vstack(list(pts.values()))
    static = terrain_static()
    rock_size = np.array([(sx * 1e3, sy * 1e3, h * 1e3) for (_, _, sx, sy, h, _) in T.rocks()])
    worst, bad = [], 0
    for k in range(len(L["t"])):
        R = quat_to_R(L["base_q"][k])
        W = P @ R.T + L["base_p"][k] * 1e3
        rocks = [(L["rock_p"][k][i] * 1e3, L["rock_q"][k][i]) for i in range(len(rock_size))]
        d, what = frame_depths(W, rocks, rock_size, static)
        worst.append((d, what, float(L["t"][k])))
        bad += d > tol
    worst_sorted = sorted(worst, reverse=True)[:8]
    res = dict(frames=len(worst), tol_mm=tol, frames_over_tol=int(bad),
               max_depth_mm=round(worst_sorted[0][0], 2), worst=[(round(d, 2), w, round(t, 2)) for d, w, t in worst_sorted],
               depth_p99_mm=round(float(np.percentile([w[0] for w in worst], 99)), 2))
    print(json.dumps(res))
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("log", nargs="?")
    ap.add_argument("--cover", action="store_true")
    ap.add_argument("--tol", type=float, default=2.0)
    a = ap.parse_args()
    if a.cover:
        sys.exit(1 if cover_report() else 0)
    r = check_log(a.log, a.tol)
    sys.exit(1 if r["frames_over_tol"] else 0)
