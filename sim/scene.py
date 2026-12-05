"""Builds the SLRC 2016 arena and both robots as plain USD + UsdPhysics.

Run inside Isaac Sim's python (needs pxr). Geometry comes from arena_spec.py
and docs/SPEC.md; robot visuals use the CAD STL exports in cad/ when present.
"""
from __future__ import annotations

import json
import math
import os

from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, PhysxSchema

import arena_spec as A
import usdkit as K

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
ASSETS = os.path.join(HERE, "assets")

CARDBOARD = (0.55, 0.40, 0.25)
CAMO = (0.33, 0.36, 0.22)
CAMO2 = (0.50, 0.47, 0.32)


# ======================================================================= floor
def floor_texture(path=None, ppm=400):
    """Render the arena floor (from arena_spec) to a PNG; cached per version of arena_spec.py (the file's hash is
    in the name, so a changed layout can never be rendered with a stale floor)."""
    if path is None:
        import hashlib
        with open(A.__file__, "rb") as f:
            h = hashlib.sha1(f.read()).hexdigest()[:10]
        path = os.path.join(ASSETS, f"floor_{h}.png")
    if os.path.exists(path):
        return path
    import numpy as np
    import cv2

    os.makedirs(os.path.dirname(path), exist_ok=True)
    x0, y0, x1, y1 = A.FLOOR
    w, h = int((x1 - x0) * ppm), int((y1 - y0) * ppm)
    lut = {k: np.array(v) for k, v in A.COLORS.items()}
    lut["pit"] = lut["black"]
    img = np.zeros((h, w, 3), np.float32)
    for r in range(h):
        y = y1 - (r + 0.5) / ppm
        for c in range(w):
            img[r, c] = lut[A.floor_label(x0 + (c + 0.5) / ppm, y, "covered")]
    srgb = np.where(img <= 0.0031308, img * 12.92, 1.055 * np.power(img, 1 / 2.4) - 0.055)
    cv2.imwrite(path, (np.clip(srgb, 0, 1)[:, :, ::-1] * 255).astype(np.uint8))
    return path


def _floor_quads_excluding(rect, hole):
    """Split rect into up to 4 rects around a hole rect."""
    x0, y0, x1, y1 = rect
    hx0, hy0, hx1, hy1 = hole
    return [r for r in [(x0, y0, x1, hy0), (x0, hy1, x1, y1), (x0, hy0, hx0, hy1), (hx1, hy0, x1, hy1)]
            if r[2] - r[0] > 1e-6 and r[3] - r[1] > 1e-6]


def build_arena(stage, visual_quality=True):
    K.xform(stage, "/World/Arena")
    fx0, fy0, fx1, fy1 = A.FLOOR
    tex = floor_texture()
    floor_mat = K.material(stage, "Floor", (1, 1, 1), roughness=0.9, texture=tex)
    pit = A.pit_rect()
    floor_phys = K.physics_material(stage, "FloorPM", 0.9, 0.8)

    # visual top surface (textured) with the pit cut out
    pts, faces, uvs = [], [], []
    for (a, b, c, d) in _floor_quads_excluding(A.FLOOR, pit):
        base = len(pts)
        for (x, y) in ((a, b), (c, b), (c, d), (a, d)):
            pts.append((x, y, 0.0))
            uvs.append(((x - fx0) / (fx1 - fx0), (y - fy0) / (fy1 - fy0)))
        faces += [(base, base + 1, base + 2), (base, base + 2, base + 3)]
    K.mesh(stage, "/World/Arena/FloorTop", pts, faces, mat=floor_mat, uvs=uvs)

    # colliders: slab around the pit + pit walls/bottom
    t = 0.15   # the arena is a raised platform: slabs reach below the pit floor
    for k, (a, b, c, d) in enumerate(_floor_quads_excluding(A.FLOOR, pit)):
        p = K.box(stage, f"/World/Arena/Slab{k}", ((c - a), (d - b), t), (((a + c) / 2), (b + d) / 2, -t / 2),
                  visible=False)
        K.bind_physics_material(p, floor_phys)
    px0, py0, px1, py1 = pit
    D = A.PIT_DEPTH
    dark = K.material(stage, "PitDark", (0.01, 0.01, 0.01), roughness=0.9)
    wt = 0.01
    K.box(stage, "/World/Arena/PitBottom", (px1 - px0 + 2 * wt, py1 - py0 + 2 * wt, wt),
          ((px0 + px1) / 2, (py0 + py1) / 2, -D - wt / 2), mat=dark)
    K.box(stage, "/World/Arena/PitW", (wt, py1 - py0, D), (px0 - wt / 2, (py0 + py1) / 2, -D / 2), mat=dark)
    K.box(stage, "/World/Arena/PitE", (wt, py1 - py0, D), (px1 + wt / 2, (py0 + py1) / 2, -D / 2), mat=dark)
    K.box(stage, "/World/Arena/PitS", (px1 - px0 + 2 * wt, wt, D), ((px0 + px1) / 2, py0 - wt / 2, -D / 2), mat=dark)
    K.box(stage, "/World/Arena/PitN", (px1 - px0 + 2 * wt, wt, D), ((px0 + px1) / 2, py1 + wt / 2, -D / 2), mat=dark)

    # pit cover used during the dry run (toggle with set_pit_cover)
    cov = K.box(stage, "/World/Arena/PitCover", (px1 - px0 - 0.002, py1 - py0 - 0.002, 0.01),
                ((px0 + px1) / 2, (py0 + py1) / 2, -0.005), mat=K.material(stage, "CoverBlack", (0.02, 0.02, 0.02)))
    K.box(stage, "/World/Arena/PitCoverLineX", (px1 - px0 - 0.002, A.LINE_W, 0.001),
          ((px0 + px1) / 2, (py0 + py1) / 2, 0.0003), collide=False, mat=K.material(stage, "White", (0.9, 0.9, 0.9)))
    K.box(stage, "/World/Arena/PitCoverLineY", (A.LINE_W, py1 - py0 - 0.002, 0.001),
          ((px0 + px1) / 2, (py0 + py1) / 2, 0.0003), collide=False, mat=K.material(stage, "White", (0.9, 0.9, 0.9)))

    # low wooden border lip around the arena (keeps robots on the board)
    lip = K.material(stage, "Lip", (0.62, 0.45, 0.25), roughness=0.7)
    bh, bt = 0.03, 0.015
    K.box(stage, "/World/Arena/BorderW", (bt, fy1 - fy0 + 2 * bt, bh), (fx0 - bt / 2, (fy0 + fy1) / 2, bh / 2), mat=lip)
    K.box(stage, "/World/Arena/BorderE", (bt, fy1 - fy0 + 2 * bt, bh), (fx1 + bt / 2, (fy0 + fy1) / 2, bh / 2), mat=lip)
    K.box(stage, "/World/Arena/BorderS", (fx1 - fx0, bt, bh), ((fx0 + fx1) / 2, fy0 - bt / 2, bh / 2), mat=lip)
    K.box(stage, "/World/Arena/BorderN", (fx1 - fx0, bt, bh), ((fx0 + fx1) / 2, fy1 + bt / 2, bh / 2), mat=lip)

    # hall carpet around the arena
    carpet = K.material(stage, "Carpet", (0.28, 0.05, 0.06), roughness=0.95)
    K.box(stage, "/World/Arena/Carpet", (14, 14, 0.01), ((fx0 + fx1) / 2, (fy0 + fy1) / 2, -0.155), mat=carpet)
    # platform skirt (visual, perimeter only so the pit stays dark and deep)
    sk = K.material(stage, "Skirt", (0.08, 0.08, 0.10))
    sh_, st_ = 0.148, 0.01
    for nm, size, pos in (("SkirtW", (st_, fy1 - fy0 + 0.05, sh_), (fx0 - 0.02, (fy0 + fy1) / 2, -0.076)),
                          ("SkirtE", (st_, fy1 - fy0 + 0.05, sh_), (fx1 + 0.02, (fy0 + fy1) / 2, -0.076)),
                          ("SkirtS", (fx1 - fx0 + 0.05, st_, sh_), ((fx0 + fx1) / 2, fy0 - 0.02, -0.076)),
                          ("SkirtN", (fx1 - fx0 + 0.05, st_, sh_), ((fx0 + fx1) / 2, fy1 + 0.02, -0.076))):
        K.box(stage, f"/World/Arena/{nm}", size, pos, collide=False, mat=sk)

    card = K.material(stage, "Cardboard", CARDBOARD, roughness=0.85)
    wood = K.material(stage, "Wood", (0.62, 0.45, 0.25), roughness=0.7)

    # wall + pole
    px, py, pd, ph = A.POLE
    K.cylinder(stage, "/World/Arena/Pole", pd / 2, ph, (px, py, ph / 2), mat=wood, collide=False)  # swivel axis of the gate
    f0, f1 = A.LANE_FENCE
    K.box(stage, "/World/Arena/LaneFence", (f1 - f0, A.WALL_T, A.WALL_H), ((f0 + f1) / 2, A.GATE_HINGE[1], A.WALL_H / 2), mat=card)
    # cone (visual cone + box collider)
    cx, cy, cd, ch = A.CONE
    K.cone(stage, "/World/Arena/Cone", cd / 2, ch, (cx, cy, ch / 2), mat=K.material(stage, "ConeBlack", (0.03, 0.03, 0.03)))
    K.box(stage, "/World/Arena/ConeCol", (cd * 0.7, cd * 0.7, ch), (cx, cy, ch / 2), visible=False)

    # ramp: triangular hump across the lane
    r = A.RAMP
    xa, xb = r["x"]
    ya, yb = r["y"]
    ym = (ya + yb) / 2
    rp = [(xa, ya, 0), (xb, ya, 0), (xa, ym, r["h"]), (xb, ym, r["h"]), (xa, yb, 0), (xb, yb, 0)]
    rf = [(0, 1, 3), (0, 3, 2), (2, 3, 5), (2, 5, 4), (0, 2, 4), (1, 5, 3), (0, 4, 5), (0, 5, 1)]
    K.mesh(stage, "/World/Arena/Ramp", rp, rf, mat=card, collide=True, approx="convexHull")

    # target box (2016 video): ~0.375 m cube standing on the board, round hole in the SOUTH face over column 7
    T = A.TARGET
    tx0, tx1 = T["x"]
    ty0, ty1 = T["y"]
    H, wt = T["h"], T["wall_t"]
    K.box(stage, "/World/Arena/Target/East", (wt, ty1 - ty0, H), (tx1 - wt / 2, (ty0 + ty1) / 2, H / 2), mat=card)
    K.box(stage, "/World/Arena/Target/West", (wt, ty1 - ty0, H), (tx0 + wt / 2, (ty0 + ty1) / 2, H / 2), mat=card)
    K.box(stage, "/World/Arena/Target/North", (tx1 - tx0, wt, H), ((tx0 + tx1) / 2, ty1 - wt / 2, H / 2), mat=card)
    K.box(stage, "/World/Arena/Target/Top", (tx1 - tx0, ty1 - ty0, wt), ((tx0 + tx1) / 2, (ty0 + ty1) / 2, H - wt / 2), mat=card)
    # plate built in local YZ (x = thickness); rotated -90 deg about Z: local y (width) -> world +x,
    # local x (thickness) -> world -y, so it spans y = ty0 .. ty0 + wt
    pts, faces = _plate_with_hole(tx1 - tx0, H, T["hole_d"] / 2, T["hole_x"] - tx0, T["hole_z"], wt)
    K.mesh(stage, "/World/Arena/Target/South", pts, faces, pos=(tx0, ty0 + wt, 0),
           quat=K.quat_axis_angle((0, 0, 1), -90), mat=card, collide=True, approx="none")
    # dark interior floor marker so the hole reads as a hole
    K.box(stage, "/World/Arena/Target/Inside", (tx1 - tx0 - 2 * wt, ty1 - ty0 - 2 * wt, 0.002),
          ((tx0 + tx1) / 2, (ty0 + ty1) / 2, 0.002), collide=False, mat=K.material(stage, "Inside", (0.05, 0.04, 0.03)))

    # lights
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
    dome.CreateIntensityAttr(150)
    dome.CreateColorAttr(Gf.Vec3f(1.0, 0.97, 0.92))
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Key")
    sun.CreateIntensityAttr(700)
    sun.CreateAngleAttr(2.0)
    K.set_pose(sun.GetPrim(), (0, 0, 5), quat=K.quat_axis_angle((1, 0.3, 0), -35))
    for k, (x, y) in enumerate([(0.2, 0.6), (1.9, 0.6), (0.2, 2.5), (1.9, 2.5)]):
        rl = UsdLux.RectLight.Define(stage, f"/World/Lights/Ceiling{k}")
        rl.CreateIntensityAttr(2500)
        rl.CreateWidthAttr(0.8)
        rl.CreateHeightAttr(0.8)
        K.set_pose(rl.GetPrim(), (x, y, 3.2))


def _plate_with_hole(width, height, r, hy, hz, t, n=48):
    """Extruded plate in local YZ (x = thickness 0..t), with a circular hole."""
    ring_out, ring_in = [], []
    for k in range(n):
        a = 2 * math.pi * k / n
        ring_in.append((hy + r * math.cos(a), hz + r * math.sin(a)))
        # project onto rectangle boundary along the same angle
        dx, dy = math.cos(a), math.sin(a)
        s = min([v for v in [
            (width - hy) / dx if dx > 1e-9 else None, (0 - hy) / dx if dx < -1e-9 else None,
            (height - hz) / dy if dy > 1e-9 else None, (0 - hz) / dy if dy < -1e-9 else None] if v is not None])
        ring_out.append((hy + s * dx, hz + s * dy))
    pts, faces = [], []
    for x in (0.0, t):
        for (y, z) in ring_out:
            pts.append((x, y, z))
        for (y, z) in ring_in:
            pts.append((x, y, z))
    # corners for exact rectangle (add 4 corner fans)
    O0, I0, O1, I1 = 0, n, 2 * n, 3 * n
    for k in range(n):
        k2 = (k + 1) % n
        faces += [(O0 + k, O0 + k2, I0 + k2), (O0 + k, I0 + k2, I0 + k)]
        faces += [(O1 + k, I1 + k2, O1 + k2), (O1 + k, I1 + k, I1 + k2)]
        faces += [(I0 + k, I0 + k2, I1 + k2), (I0 + k, I1 + k2, I1 + k)]
        faces += [(O0 + k, O1 + k2, O0 + k2), (O0 + k, O1 + k, O1 + k2)]
    # fill the 4 rectangle corners that the angular projection skips
    corners = [(0, 0), (width, 0), (width, height), (0, height)]
    for (cy, cz) in corners:
        # nearest two ring_out points around the corner
        ang = math.atan2(cz - hz, cy - hy) % (2 * math.pi)
        k = int(ang / (2 * math.pi / n)) % n
        k2 = (k + 1) % n
        for x, base in ((0.0, O0), (t, O1)):
            ci = len(pts)
            pts.append((x, cy, cz))
            faces.append((base + k, ci, base + k2) if x == 0.0 else (base + k, base + k2, ci))
    return pts, faces


# gate hinge drive (stiffness N*m/deg, damping N*m*s/deg): latched = light detent the AUTO bot can push past;
# released = spring that swings the panel fully open
GATE_LATCHED = (0.02, 0.004)
GATE_RELEASED = (0.006, 0.004)


def set_gate(stage, released: bool):
    from pxr import UsdPhysics as P
    d = P.DriveAPI(stage.GetPrimAtPath("/World/GateHinge"), "angular")
    k, c = GATE_RELEASED if released else GATE_LATCHED
    d.GetTargetPositionAttr().Set(A.GATE_OPEN_DEG if released else 0.0)
    d.GetStiffnessAttr().Set(k)
    d.GetDampingAttr().Set(c)


def build_marks(stage, stickers, jedi):
    """Judges' marks (clone stickers + Jedi zone) as thin decals; hidden until set_marks_visible()."""
    K.xform(stage, "/World/Marks")
    blk = K.material(stage, "StickerBlack", (0.015, 0.015, 0.015), roughness=0.9)
    wht = K.material(stage, "StickerWhite", (0.9, 0.9, 0.9), roughness=0.9)
    q = A.STICKER_SQ
    for n, (i, j) in enumerate(stickers):
        x, y = A.junction_xy(i, j)
        K.box(stage, f"/World/Marks/Sticker{n}", (5 * q, 5 * q, 0.0006), (x, y, 0.0003), collide=False, mat=blk)
        for k, (dx, dy) in enumerate(((q, 0), (-q, 0), (0, q), (0, -q))):
            K.box(stage, f"/World/Marks/Sticker{n}_sq{k}", (q, q, 0.0008), (x + dx, y + dy, 0.0004), collide=False, mat=wht)
    if jedi is not None:
        x, y = A.junction_xy(*jedi)
        K.box(stage, "/World/Marks/Jedi", (A.JEDI_SIZE, A.JEDI_SIZE, 0.0008), (x, y, 0.0004), collide=False, mat=wht)
    set_marks_visible(stage, False)


def set_marks_visible(stage, visible: bool):
    img = UsdGeom.Imageable(stage.GetPrimAtPath("/World/Marks"))
    img.MakeVisible() if visible else img.MakeInvisible()


def set_pit_cover(stage, covered: bool):
    for p in ("/World/Arena/PitCover", "/World/Arena/PitCoverLineX", "/World/Arena/PitCoverLineY"):
        prim = stage.GetPrimAtPath(p)
        img = UsdGeom.Imageable(prim)
        img.MakeVisible() if covered else img.MakeInvisible()
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr().Set(covered)


# ======================================================================= objects
def build_objects(stage, box_junction=A.BOX_DEFAULT):
    obj_phys = K.physics_material(stage, "CardPM", 0.6, 0.5)
    white = K.material(stage, "White", (0.9, 0.9, 0.9), roughness=0.6)
    black = K.material(stage, "Black", (0.02, 0.02, 0.02), roughness=0.6)
    s = A.BOX_SIZE
    bx, by = A.junction_xy(*box_junction)
    K.xform(stage, "/World/Box", (bx, by, s / 2))
    K.box(stage, "/World/Box/Body", (s, s, s), mat=white)
    K.box(stage, "/World/Box/TopBlack", (s - 0.002, s - 0.002, 0.001), (0, 0, s / 2 + 0.0005), mat=black, collide=False)
    K.box(stage, "/World/Box/TopX", (s - 0.002, A.LINE_W, 0.0012), (0, 0, s / 2 + 0.0008), mat=white, collide=False)
    K.box(stage, "/World/Box/TopY", (A.LINE_W, s - 0.002, 0.0012), (0, 0, s / 2 + 0.0008), mat=white, collide=False)
    K.rigid(stage.GetPrimAtPath("/World/Box"), mass=A.BOX_MASS)
    K.bind_physics_material(stage.GetPrimAtPath("/World/Box"), obj_phys)

    # clone block B (plain white) on its sticker in front of the target hole
    cx, cy = A.junction_xy(*A.CLONE_B)
    K.xform(stage, "/World/Box2", (cx, cy, s / 2))
    K.box(stage, "/World/Box2/Body", (s, s, s), mat=white)
    K.rigid(stage.GetPrimAtPath("/World/Box2"), mass=A.BOX_MASS)
    K.bind_physics_material(stage.GetPrimAtPath("/World/Box2"), obj_phys)

    # hinged GATE across the manual lane (revolute joint to the world at the pole, spring latch)
    hx, hy = A.GATE_HINGE
    L = A.GATE_LEN
    gate = K.xform(stage, "/World/GatePanel", (hx, hy, 0.0))
    card = K.material(stage, "Cardboard", CARDBOARD, roughness=0.85)
    K.box(stage, "/World/GatePanel/Body", (L, A.GATE_T, A.GATE_H), (0, 0, 0.005 + A.GATE_H / 2), mat=card)
    gp = gate.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(gp)
    m = UsdPhysics.MassAPI.Apply(gp)
    m.CreateMassAttr(A.GATE_MASS)
    m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0.1))
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(0.002, A.GATE_MASS * L * L / 12, A.GATE_MASS * L * L / 12))
    j = UsdPhysics.RevoluteJoint.Define(stage, "/World/GateHinge")
    j.CreateBody1Rel().SetTargets(["/World/GatePanel"])
    j.CreateAxisAttr("Z")
    j.CreateLocalPos0Attr(Gf.Vec3f(hx, hy, 0.0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateLowerLimitAttr(-5.0)
    j.CreateUpperLimitAttr(95.0)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    d.CreateTypeAttr("force")
    d.CreateTargetPositionAttr(0.0)
    d.CreateStiffnessAttr(GATE_LATCHED[0])
    d.CreateDampingAttr(GATE_LATCHED[1])
    d.CreateMaxForceAttr(5.0)

    ball_pm = K.physics_material(stage, "BallPM", 0.4, 0.3, restitution=0.75)
    orange = K.material(stage, "Ball", (0.98, 0.95, 0.9), roughness=0.3)
    K.xform(stage, "/World/Ball", (-0.6, 3.6, 0.03))
    K.sphere(stage, "/World/Ball/Geom", A.BALL_D / 2, mat=orange)
    bp = K.rigid(stage.GetPrimAtPath("/World/Ball"), mass=A.BALL_MASS)
    PhysxSchema.PhysxRigidBodyAPI.Apply(bp).CreateEnableCCDAttr(True)
    K.bind_physics_material(bp, ball_pm)


# ======================================================================= robots
AUTO = dict(
    # buildable rebuild (cad/auto_bot/manifest.json): axle 20 mm further forward under the chassis, so the decks,
    # casters, skid, sonar and shoulder sit 20 mm further back in the robot frame; the QTR line stays at 85
    wheel_r=0.033, track=0.150, wheel_w=0.026, deck=(-0.100, 0.080), deck_w=0.130,
    caster=(-0.085, 0.0127), skid=(0.060, 0.0125), pivot=(0.050, 0.085), arm_L=0.180, head_split=0.170,
    qtr_x=0.085, qtr_pitch=0.009525, us=(0.085, 0.040), mass=1.089, vmax=1.00,
    m_chassis=0.843, com_chassis=(-0.0265, -0.0033, 0.0488), m_wheel=0.037, m_arm=0.134,
    com_arm=(0.0807, 0.0002, 0.0003),   # relative to the shoulder pivot
    # DC gearmotor at the tyre, same model and numbers as sim/sil2d/world.py: F = F_stall*duty - b*v - F_c,
    # F_c = F_stall*deadband/255 (the 20-count dead band), b = (F_stall - F_c)/vmax (back-EMF: 1.00 m/s at 255)
    f_stall=4.7, deadband=20,
)
AUTO["f_c"] = AUTO["f_stall"] * AUTO["deadband"] / 255.0
AUTO["b_emf"] = (AUTO["f_stall"] - AUTO["f_c"]) / AUTO["vmax"]
MANUAL = dict(
    wheel_r=0.0425, wheelbase=0.160, track=0.200, wheel_w=0.035, deck=(-0.130, 0.130), deck_w=0.170,
    pivot=(0.130, 0.100), claw_L=0.120, head_split=0.184, muzzle=(0.060, 0.180), pitch=12.0, mass=2.243, vmax=0.55,
    # buildable rebuild (cad/manual_bot/manifest.json, masses from the CAD volumes + datasheets)
    m_chassis=1.7635, com_chassis=(-0.0022, -0.0030, 0.0754), m_wheel=0.0587, m_claw=0.1892,
    com_claw=(0.0479, 0.0001, 0.0032),   # relative to the lift pivot
)


def _inertia_box(m, sx, sy, sz):
    return (m * (sy * sy + sz * sz) / 12, m * (sx * sx + sz * sz) / 12, m * (sx * sx + sy * sy) / 12)


def _link(stage, path, pos, mass, size):
    x = K.xform(stage, path, pos)
    p = x.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(p)
    m = UsdPhysics.MassAPI.Apply(p)
    m.CreateMassAttr(mass)
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(*_inertia_box(mass, *size)))
    m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))
    return p


# camo-olive decks like the 2016 robots (CAD manifest colours are neutral khaki)
CAD_COLOR_OVERRIDE = {("manual_bot", "chassis"): (0.26, 0.30, 0.16), ("manual_bot", "claw_arm"): (0.36, 0.38, 0.22)}


def _load_cad(stage, robot, link, parent_path, link_origin, split=None):
    """Attach CAD STL visual for a link if available. link_origin: link frame origin in robot frame (m).

    split = (x_mm, other_parent_path, other_origin): triangles whose centroid lies beyond x_mm (robot frame)
    go to another link (used to put the gripper crossbar of the CAD arm on the head link)."""
    man = os.path.join(REPO, "cad", robot, "manifest.json")
    if not os.path.exists(man):
        return False
    with open(man) as f:
        mf = json.load(f)
    info = mf.get("links", {}).get(link)
    if not info:
        return False
    stl = os.path.join(REPO, "cad", robot, info["stl"])
    if not os.path.exists(stl):
        return False
    # colour-split meshes (visual_parts) if the CAD provides them, else the single link mesh
    vp = info.get("visual_parts")
    if vp:
        sources = [(os.path.join(REPO, "cad", robot, v["stl"]), tuple(v.get("color", (0.5, 0.5, 0.5))), v.get("opacity"), g)
                   for g, v in vp.items()]
    else:
        sources = [(stl, tuple(CAD_COLOR_OVERRIDE.get((robot, link), info.get("color", (0.5, 0.5, 0.5)))), None, "")]
    for (src, col, opac, grp) in sources:
        if not os.path.exists(src):
            continue
        mat = K.material(stage, f"{robot}_{link}_{grp}" if grp else f"{robot}_{link}", col, roughness=0.5,
                         opacity=opac)
        pts, faces = K.read_stl(src)
        groups = [(parent_path, link_origin, faces)]
        if split:
            xs, other, other_origin = split
            a_ = [f for f in faces if sum(pts[i][0] for i in f) / 3 <= xs]
            b_ = [f for f in faces if sum(pts[i][0] for i in f) / 3 > xs]
            groups = [(parent_path, link_origin, a_), (other, other_origin, b_)]
        for k, (pp, org, fs) in enumerate(groups):
            if not fs:
                continue
            used = sorted({i for f in fs for i in f})
            remap = {i: n for n, i in enumerate(used)}
            P_ = [(pts[i][0] * 0.001 - org[0], pts[i][1] * 0.001 - org[1], pts[i][2] * 0.001 - org[2]) for i in used]
            F_ = [tuple(remap[i] for i in f) for f in fs]
            nm = ("/CAD" if k == 0 else "/CAD_" + link) + (("_" + grp) if grp else "")
            K.mesh(stage, pp + nm, P_, F_, mat=mat)
    hub = os.path.join(REPO, "cad", robot, "stl", f"{link}_hub.stl")
    if os.path.exists(hub):
        hcol = (0.1, 0.45, 1.0) if robot == "auto_bot" else (0.85, 0.08, 0.08)
        K.stl_mesh(stage, parent_path + "/CAD_hub", hub, scale=0.001, offset=link_origin,
                   mat=K.material(stage, f"{robot}_hub", hcol, roughness=0.4))
    return True


def build_auto_bot(stage, root="/World/AutoBot", pose=(0, 0, 0), use_cad=True):
    P = AUTO
    x, y, yaw = pose
    K.xform(stage, root, (x, y, 0.0005), math.degrees(yaw))
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath(root))
    PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(root)).CreateEnabledSelfCollisionsAttr(False)
    camo = K.material(stage, "AutoCamo", CAMO, roughness=0.5)
    camo2 = K.material(stage, "AutoCamo2", CAMO2, roughness=0.5)
    blue = K.material(stage, "AutoGlow", (0.1, 0.5, 1.0), emissive=(0.2, 0.7, 2.5))
    tyre = K.material(stage, "Tyre", (0.03, 0.03, 0.03), roughness=0.9)
    slick = K.physics_material(stage, "Slick", 0.0, 0.0, combine="min")
    grip = K.physics_material(stage, "Rubber", 0.6, 0.55, combine="min")

    d0, d1 = P["deck"]
    ch = _link(stage, root + "/chassis", (0, 0, 0), P["m_chassis"], (0.18, 0.13, 0.05))
    UsdPhysics.MassAPI(ch).CreateCenterOfMassAttr(Gf.Vec3f(*P["com_chassis"]))   # battery at the rear
    K.box(stage, root + "/chassis/col", (d1 - d0, P["deck_w"], 0.043), ((d0 + d1) / 2, 0, 0.0415), visible=False)
    for k, cy in enumerate((0.045, -0.045)):   # two rear ball casters at the corners (2016 build photos)
        cs = K.sphere(stage, root + f"/chassis/caster{k}", P["caster"][1], (P["caster"][0], cy, P["caster"][1]), visible=False)
        K.bind_physics_material(cs, slick)
    # PTFE skid under the QTR bracket: stops the bot nosing over when the arm/payload is forward
    sk = K.sphere(stage, root + "/chassis/front_skid", 0.010, (P["skid"][0], 0, P["skid"][1]), visible=False)  # Ø20: only touches when pitched forward
    K.bind_physics_material(sk, slick)
    cad = use_cad and _load_cad(stage, "auto_bot", "chassis", root + "/chassis", (0, 0, 0))
    if not cad:
        K.box(stage, root + "/chassis/deck_lo", (d1 - d0, P["deck_w"], 0.003), ((d0 + d1) / 2, 0, 0.0215), mat=camo, collide=False)
        K.box(stage, root + "/chassis/deck_hi", (d1 - d0, P["deck_w"], 0.003), ((d0 + d1) / 2, 0, 0.0615), mat=camo2, collide=False)
        K.box(stage, root + "/chassis/mega", (0.10, 0.053, 0.012), (-0.02, 0, 0.069), mat=K.material(stage, "PCB", (0.0, 0.25, 0.45)), collide=False)
        K.box(stage, root + "/chassis/batt", (0.07, 0.035, 0.018), (-0.02, 0, 0.032), mat=K.material(stage, "Batt", (0.15, 0.15, 0.15)), collide=False)
        K.box(stage, root + "/chassis/qtr", (0.013, 0.075, 0.003), (P["qtr_x"], 0, 0.006), mat=K.material(stage, "PCB2", (0.05, 0.3, 0.05)), collide=False)
        K.box(stage, root + "/chassis/us", (0.005, 0.045, 0.020), (P["us"][0] - 0.0025, 0, P["us"][1]), mat=K.material(stage, "PCB3", (0.0, 0.25, 0.6)), collide=False)
        for s in (-1, 1):
            K.cylinder(stage, root + f"/chassis/us_t{'l' if s > 0 else 'r'}", 0.008, 0.012, (P["us"][0] + 0.004, s * 0.013, P["us"][1]),
                       axis="X", mat=K.material(stage, "Steel", (0.7, 0.7, 0.72), metallic=0.8, roughness=0.3))
        K.box(stage, root + "/chassis/servo", (0.04, 0.02, 0.038), (P["pivot"][0] - 0.01, 0.0, 0.082), mat=K.material(stage, "ServoBlk", (0.05, 0.05, 0.05)), collide=False)
    K.box(stage, root + "/chassis/glow", (d1 - d0 + 0.004, P["deck_w"] + 0.004, 0.002), ((d0 + d1) / 2, 0, 0.018), mat=blue, collide=False)

    for side, sy in (("l", 1), ("r", -1)):
        wp = (0, sy * P["track"] / 2, P["wheel_r"])
        w = _link(stage, root + f"/wheel_{side}", wp, P["m_wheel"], (0.066, 0.026, 0.066))
        c = K.sphere(stage, root + f"/wheel_{side}/col", P["wheel_r"], visible=False)
        K.bind_physics_material(c, grip)
        if not (use_cad and _load_cad(stage, "auto_bot", f"wheel_{side}", root + f"/wheel_{side}", wp)):
            K.cylinder(stage, root + f"/wheel_{side}/tyre", P["wheel_r"], P["wheel_w"], axis="Y", mat=tyre)
            K.cylinder(stage, root + f"/wheel_{side}/hub", P["wheel_r"] * 0.55, P["wheel_w"] + 0.002, axis="Y", mat=blue)
        # wheel drive = the DC gearmotor: velocity drive with damping b*r^2 (back-EMF; USD angular damping is per
        # degree) and the stall torque as force limit; runtime.AutoBotRT sets the no-load target from the PWM
        K.revolute(stage, root + f"/joints/wheel_{side}", root + "/chassis", root + f"/wheel_{side}", wp, axis="Y",
                   drive=dict(stiffness=0.0, damping=P["b_emf"] * P["wheel_r"] ** 2 * math.pi / 180.0,
                              max_force=P["f_stall"] * P["wheel_r"]))

    pv = (P["pivot"][0], 0, P["pivot"][1])
    arm = _link(stage, root + "/arm", pv, P["m_arm"], (0.18, 0.03, 0.02))
    UsdPhysics.MassAPI(arm).CreateCenterOfMassAttr(Gf.Vec3f(*P["com_arm"]))
    head_o = (pv[0] + P["arm_L"], 0, pv[2])
    if not (use_cad and _load_cad(stage, "auto_bot", "arm", root + "/arm", pv,
                                  split=(1000 * P["head_split"], root + "/head", head_o))):
        L = P["arm_L"]
        for sy in (-1, 1):
            K.box(stage, root + f"/arm/beam{sy+1}", (L - 0.02, 0.004, 0.02), ((L - 0.02) / 2, sy * 0.022, 0), mat=camo, collide=False)
        K.box(stage, root + "/arm/head", (0.03, 0.16, 0.012), (L - 0.035, 0, 0.012), mat=camo2, collide=False)
    K.revolute(stage, root + "/joints/shoulder", root + "/chassis", root + "/arm", pv, axis="Y",
               drive=dict(stiffness=40.0, damping=2.0, max_force=8.0, target_pos=-90.0), lower=-98, upper=15)  # = -phi: CAD hard stops -15 / +98
    # gripper head on its own link behind the "wrist" joint: held at 0 (rigid, as in the CAD) unless runtime.LEVEL_HEAD
    _head(stage, root, "arm", "head", (pv[0] + P["arm_L"], 0, pv[2]), P["arm_L"], 0.070, (0.08, 0.004, 0.04),
          camo2, "auto_bot", "finger", use_cad)
    return root


def _head(stage, root, arm, head, head_origin, L, half_gap, pad, mat, robot, finger_prefix, use_cad):
    h = _link(stage, root + f"/{head}", head_origin, 0.03, (0.03, 0.15, 0.03))
    if not use_cad:
        K.box(stage, root + f"/{head}/plate", (0.02, 2 * half_gap + 0.02, 0.008), (-0.012, 0, 0.022), mat=mat, collide=False)
    for side, sy in (("l", 1), ("r", -1)):
        fp = root + f"/{head}/finger_{side}"
        K.xform(stage, fp, (0, sy * half_gap, 0))
        if not (use_cad and _load_cad(stage, robot, f"{finger_prefix}_{side}", fp,
                                      (head_origin[0], sy * half_gap, head_origin[2]))):
            K.box(stage, fp + "/pad", pad, (0, sy * pad[1] / 2, 0), mat=mat, collide=False)
    K.revolute(stage, root + f"/joints/wrist", root + f"/{arm}", root + f"/{head}", (L, 0, 0), axis="Y",
               drive=dict(stiffness=20.0, damping=0.5, max_force=6.0, target_pos=0.0), lower=-120, upper=120)  # rigid head (runtime.LEVEL_HEAD)


def build_manual_bot(stage, root="/World/ManualBot", pose=(0, 0, 0), use_cad=True):
    P = MANUAL
    x, y, yaw = pose
    K.xform(stage, root, (x, y, 0.0005), math.degrees(yaw))
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath(root))
    PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(root)).CreateEnabledSelfCollisionsAttr(False)
    camo = K.material(stage, "ManCamo", CAMO, roughness=0.5)
    camo2 = K.material(stage, "ManCamo2", CAMO2, roughness=0.5)
    green = K.material(stage, "ManGlow", (0.2, 1.0, 0.3), emissive=(0.4, 2.5, 0.5))
    tyre = K.material(stage, "Tyre", (0.03, 0.03, 0.03), roughness=0.9)
    red = K.material(stage, "Hub", (0.8, 0.05, 0.05), roughness=0.4)
    grip = K.physics_material(stage, "Rubber", 0.6, 0.55, combine="min")

    d0, d1 = P["deck"]
    ch = _link(stage, root + "/chassis", (0, 0, 0), P["m_chassis"], (0.26, 0.17, 0.08))
    UsdPhysics.MassAPI(ch).CreateCenterOfMassAttr(Gf.Vec3f(*P["com_chassis"]))
    K.box(stage, root + "/chassis/col", (d1 - d0, P["deck_w"], 0.06), (0, 0, 0.07), visible=False)
    if not (use_cad and _load_cad(stage, "manual_bot", "chassis", root + "/chassis", (0, 0, 0))):
        K.box(stage, root + "/chassis/deck_lo", (d1 - d0, P["deck_w"], 0.003), (0, 0, 0.0415), mat=camo, collide=False)
        K.box(stage, root + "/chassis/deck_hi", (d1 - d0, P["deck_w"], 0.003), (0, 0, 0.0965), mat=camo2, collide=False)
        for sx in (-1, 1):
            for sy in (-1, 1):
                K.box(stage, root + f"/chassis/motor{sx+1}{sy+1}", (0.025, 0.06, 0.025), (sx * 0.08, sy * 0.05, 0.055),
                      mat=K.material(stage, "Steel", (0.7, 0.7, 0.72), metallic=0.8, roughness=0.3), collide=False)
        K.box(stage, root + "/chassis/batt", (0.10, 0.035, 0.025), (-0.06, 0, 0.11), mat=K.material(stage, "Batt", (0.15, 0.15, 0.15)), collide=False)
        K.box(stage, root + "/chassis/mega", (0.10, 0.053, 0.012), (-0.05, 0.0, 0.07), mat=K.material(stage, "PCB", (0.0, 0.25, 0.45)), collide=False)
        mz, mx, pit = P["muzzle"][1], P["muzzle"][0], math.radians(P["pitch"])
        Lb = 0.15
        cxb = mx - Lb / 2 * math.cos(pit)
        czb = mz - Lb / 2 * math.sin(pit)
        K.cylinder(stage, root + "/chassis/barrel", 0.025, Lb, (cxb, 0, czb), axis="X",
                   quat=K.quat_axis_angle((0, 1, 0), -P["pitch"]), mat=camo2)
        K.box(stage, root + "/chassis/flywheel", (0.05, 0.08, 0.05), (cxb - 0.06, 0, czb - 0.01), mat=camo, collide=False)
    K.box(stage, root + "/chassis/glow", (d1 - d0 + 0.004, P["deck_w"] + 0.004, 0.002), (0, 0, 0.038), mat=green, collide=False)

    for name, sx, sy in (("fl", 1, 1), ("fr", 1, -1), ("rl", -1, 1), ("rr", -1, -1)):
        wp = (sx * P["wheelbase"] / 2, sy * P["track"] / 2, P["wheel_r"])
        _link(stage, root + f"/wheel_{name}", wp, P["m_wheel"], (0.085, 0.035, 0.085))
        c = K.sphere(stage, root + f"/wheel_{name}/col", P["wheel_r"], visible=False)
        K.bind_physics_material(c, grip)
        if not (use_cad and _load_cad(stage, "manual_bot", f"wheel_{name}", root + f"/wheel_{name}", wp)):
            K.cylinder(stage, root + f"/wheel_{name}/tyre", P["wheel_r"], P["wheel_w"], axis="Y", mat=tyre)
            K.cylinder(stage, root + f"/wheel_{name}/hub", P["wheel_r"] * 0.5, P["wheel_w"] + 0.002, axis="Y", mat=red)
        K.revolute(stage, root + f"/joints/wheel_{name}", root + "/chassis", root + f"/wheel_{name}", wp, axis="Y",
                   drive=dict(stiffness=0.0, damping=1e4, max_force=12.0))

    pv = (P["pivot"][0], 0, P["pivot"][1])
    arm = _link(stage, root + "/claw", pv, P["m_claw"], (0.12, 0.05, 0.02))
    UsdPhysics.MassAPI(arm).CreateCenterOfMassAttr(Gf.Vec3f(*P["com_claw"]))
    head_o = (pv[0] + P["claw_L"], 0, pv[2])
    if not (use_cad and _load_cad(stage, "manual_bot", "claw_arm", root + "/claw", pv,
                                  split=(1000 * P["head_split"], root + "/head", head_o))):
        L = P["claw_L"]
        for sy in (-1, 1):
            K.box(stage, root + f"/claw/beam{sy+1}", (L - 0.02, 0.005, 0.025), ((L - 0.02) / 2, sy * 0.03, 0), mat=camo, collide=False)
        K.box(stage, root + "/claw/head", (0.025, 0.17, 0.015), (L - 0.04, 0, 0.015), mat=camo2, collide=False)
    K.revolute(stage, root + "/joints/lift", root + "/chassis", root + "/claw", pv, axis="Y",
               drive=dict(stiffness=60.0, damping=3.0, max_force=12.0, target_pos=-30.0), lower=-38, upper=33)  # = -psi: CAD hard stops psi -33 / +38
    _head(stage, root, "claw", "head", (pv[0] + P["claw_L"], 0, pv[2]), P["claw_L"], 0.075, (0.07, 0.004, 0.05),
          camo2, "manual_bot", "claw_finger", use_cad)
    return root


def setup_physics(stage, dt=1 / 120):
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    px.CreateTimeStepsPerSecondAttr(int(round(1 / dt)))
    px.CreateEnableCCDAttr(True)
    px.CreateEnableGPUDynamicsAttr(False)
    px.CreateBroadphaseTypeAttr("MBP")
    px.CreateSolverTypeAttr("PGS")   # TGS made 4-wheel skid-steer turns drift ~10 cm per half turn
    return scene


def build_all(stage, box_junction=A.BOX_DEFAULT, use_cad=True):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    K.xform(stage, "/World")
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    setup_physics(stage)
    build_arena(stage)
    build_objects(stage, box_junction)
    build_marks(stage, [box_junction, A.CLONE_B], A.JEDI)
    ax, ay = A.AUTO_START
    build_auto_bot(stage, pose=(ax, ay - 0.02, A.AUTO_START_HEADING), use_cad=use_cad)
    mx, my = A.MANUAL_START
    build_manual_bot(stage, pose=(mx, my, A.MANUAL_START_HEADING), use_cad=use_cad)
