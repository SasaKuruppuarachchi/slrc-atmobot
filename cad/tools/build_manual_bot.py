"""Generate everything the MANUAL bot (2026 buildable revision) CAD is built from (pure python 3, no deps).

usage: python3 cad/tools/build_manual_bot.py OUT_DIR [REPO_CAD_DIR]
  OUT_DIR/manual_build_<n>.json  SolidCraft batches (run each with the MCP `batch {path}` tool, in order, in an empty
                                 design)
  OUT_DIR/manual_export.json     save + per-link / per-colour / printed-part STL + STEP exports into OUT_DIR/manual_bot
  OUT_DIR/manual_pose_<p>.json   interference poses (move the claw / fingers / feeder, inspect, move back)
  OUT_DIR/manual_bodies.json     body -> link, colour group; expected plate volumes; printed parts; purchased masses
  REPO_CAD_DIR (default cad/manual_bot) receives fab/dxf/*.dxf and fab/fasteners.json

Geometry: manual_geom.py. Every laser-cut part and every gear/rack is inserted into its SolidCraft sketch from the
SAME DXF text that is written for the laser cutter. Bodies are named <link>_<part>; links: chassis, wheel_fl/fr/rl/rr,
claw_arm, claw_finger_l, claw_finger_r. The launcher is modelled in its own frame (manual_geom docstring) at the
world origin and moved into place at the end of its stage.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import manual_geom as G  # noqa: E402
import fablib  # noqa: E402

OUT = sys.argv[1] if len(sys.argv) > 1 else "."
CAD = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(HERE), "manual_bot")
SC_DIR = os.path.join(OUT, "manual_bot")

GROUPS = {   # 0-255
    "acrylic": [200, 222, 232], "petg": [235, 110, 35], "tyre": [20, 20, 20], "steel": [150, 152, 158],
    "metal": [192, 194, 198], "brass": [181, 145, 66], "black": [24, 24, 26], "pcb_blue": [25, 75, 180],
    "pcb_green": [20, 110, 60], "red": [190, 28, 30], "white": [240, 240, 236], "battery": [40, 60, 120],
    "nylon": [225, 222, 205], "tube": [214, 232, 240], "ball": [250, 250, 245],
}
bodies = {}        # body -> (link, group)
expect = {}        # body -> expected volume (laser-cut plates)
stages, cur = [], []
fasteners = []     # dicts: kind, size, head, where
PURCHASED_MASS = {}   # body -> grams (datasheet masses)
LAUNCHER = []      # bodies built in the launcher frame (moved into place at the end of the launcher stage)


def stage():
    global cur
    if cur:
        stages.append(cur)
    cur = []


def add(link, group, name, mass=None):
    assert name not in bodies, name
    bodies[name] = (link, group)
    if mass is not None:
        PURCHASED_MASS[name] = mass
    if IN_LAUNCHER[0]:
        LAUNCHER.append(name)


IN_LAUNCHER = [False]


# ------------------------------------------------------------------ primitives (world frame; launcher frame while IN_LAUNCHER)
def ext(e):
    x0, x1, y0, y1, z0, z1 = e
    return [round(x1 - x0, 4), round(y1 - y0, 4), round(z1 - z0, 4)], [round((x0 + x1) / 2, 4), round((y0 + y1) / 2, 4),
                                                                        round((z0 + z1) / 2, 4)]


def box(link, group, name, e, mass=None):
    size, c = ext(e)
    cur.append({"command": "solid.box", "params": {"length": size[0], "width": size[1], "height": size[2], "center": c,
                                                   "operation": "new", "name": name, "body_name": name}})
    add(link, group, name, mass)
    return name


def box_op(target, e, op, feat):
    size, c = ext(e)
    cur.append({"command": "solid.box", "params": {"length": size[0], "width": size[1], "height": size[2], "center": c,
                                                   "operation": op, "targets": [target], "name": feat}})


def cyl(link, group, name, r, base, h, axis, mass=None):
    cur.append({"command": "solid.cylinder", "params": {"diameter": round(2 * r, 4), "height": round(h, 4),
                                                        "base": [round(v, 4) for v in base], "axis": axis,
                                                        "operation": "new", "name": name, "body_name": name}})
    add(link, group, name, mass)
    return name


def cyl_op(target, r, base, h, axis, op, feat):
    cur.append({"command": "solid.cylinder", "params": {"diameter": round(2 * r, 4), "height": round(h, 4),
                                                        "base": [round(v, 4) for v in base], "axis": axis,
                                                        "operation": op, "targets": [target], "name": feat}})


def acyl(link, group, name, r, axis, c, a0, a1, mass=None):
    """New cylinder along axis 'X'/'Y'/'Z' through point c (other two coords), spanning a0..a1 on that axis."""
    k = "XYZ".index(axis)
    base = list(c)
    base[k] = a0
    return cyl(link, group, name, r, base, a1 - a0, axis, mass)


def acyl_op(target, r, axis, c, a0, a1, op, feat):
    k = "XYZ".index(axis)
    base = list(c)
    base[k] = a0
    cyl_op(target, r, base, a1 - a0, axis, op, feat)


def ring(link, group, name, r_out, r_in, axis, c, a0, a1, mass=None):
    acyl(link, group, name, r_out, axis, c, a0, a1, mass)
    acyl_op(name, r_in, axis, c, a0 - 0.5, a1 + 0.5, "cut", name + "_bore")
    return name


PLANE = {   # sketch frame whose normal is +axis: (x_dir, y_dir)
    "X": ((0, 1, 0), (0, 0, 1)), "Y": ((0, 0, 1), (1, 0, 0)), "Z": ((1, 0, 0), (0, 1, 0)),
}


def profile(link, group, name, pts2, axis, a0, depth, holes=(), mass=None):
    """Extrude a closed polyline given in the world coordinates of the plane normal to `axis`
    (X: (y, z); Y: (x, z); Z: (x, y)) from a0 along +axis by depth."""
    xd, yd = PLANE[axis]
    if axis == "Y":
        uv = [(p[1], p[0]) for p in pts2]          # (x, z) -> (u = z, v = x)
        hl = [((c[1], c[0]), r) for c, r in holes]
    else:
        uv, hl = list(pts2), list(holes)
    org = [0.0, 0.0, 0.0]
    org["XYZ".index(axis)] = a0
    sk = name + "_sk"
    cur.extend([{"command": "sketch.create", "params": {"plane": {"origin": org, "x_dir": list(xd), "y_dir": list(yd)},
                                                          "name": sk}},
                {"command": "sketch.insert_dxf", "params": {"text": fablib.profile_dxf(uv, hl), "fixed": True}},
                {"command": "sketch.finish", "params": {}},
                {"command": "solid.extrude", "params": {"sketch": sk, "distance": depth, "operation": "new",
                                                        "name": name + "_ext", "body_name": name}}])
    add(link, group, name, mass)
    return name


def annulus_cut(target, axis, c, r_in, r_out, a0, a1, feat):
    """Cut a ring r_in..r_out about an axis through c, from a0 to a1 along the axis."""
    xd, yd = PLANE[axis]
    org = list(c)
    org["XYZ".index(axis)] = a0
    sk = feat + "_sk"
    cur.extend([{"command": "sketch.create", "params": {"plane": {"origin": org, "x_dir": list(xd), "y_dir": list(yd)},
                                                          "name": sk}},
                {"command": "sketch.circle.center", "params": {"center": [0, 0], "radius": r_out}},
                {"command": "sketch.circle.center", "params": {"center": [0, 0], "radius": r_in}},
                {"command": "sketch.dimension", "params": {"entities": ["c1"], "type": "radius", "value": str(r_out)}},
                {"command": "sketch.dimension", "params": {"entities": ["c2"], "type": "radius", "value": str(r_in)}},
                {"command": "sketch.finish", "params": {}},
                {"command": "solid.extrude", "params": {"sketch": sk, "distance": a1 - a0, "operation": "cut",
                                                        "targets": [target], "name": feat}}])


def sphere(link, group, name, r, c, mass=None):
    cur.append({"command": "solid.sphere", "params": {"diameter": 2 * r, "center": list(c), "operation": "new",
                                                      "name": name, "body_name": name}})
    add(link, group, name, mass)


def torus(link, group, name, R, r, c, axis, mass=None):
    cur.append({"command": "solid.torus", "params": {"major": R, "minor": r, "center": list(c), "operation": "new",
                                                     "name": name, "body_name": name}})
    if axis == "Y":
        cur.append({"command": "solid.move", "params": {"bodies": [name], "axis": [1, 0, 0], "angle": "90 deg",
                                                        "origin": list(c), "name": name + "_rot"}})
    elif axis == "X":
        cur.append({"command": "solid.move", "params": {"bodies": [name], "axis": [0, 1, 0], "angle": "90 deg",
                                                        "origin": list(c), "name": name + "_rot"}})
    add(link, group, name, mass)


def move(names, feat, axis=None, deg=None, origin=None, translate=None, copy=False, new_names=None, link=None,
         groups=None):
    p = {"bodies": names, "name": feat}
    if axis is not None:
        p.update(axis=list(axis), angle=f"{deg} deg", origin=list(origin))
    if translate is not None:
        p["translate"] = list(translate)
    if copy:
        p["copy"] = True
        p["body_names"] = new_names
        for n, nn in zip(names, new_names):
            add(link or bodies[n][0], (groups or {}).get(n, bodies[n][1]), nn, PURCHASED_MASS.get(n))
    cur.append({"command": "solid.move", "params": p})


# ------------------------------------------------------------------ fasteners (CAD bodies + count)
HEAD = {"socket": (5.5, 3.0), "button": (5.7, 1.65), "csk": (6.0, 1.7), "set": (0, 0), "pan": (5.6, 1.8), "hex": (9.2, 3.5)}
N_F = [0]


THREADED = []     # [screw body, part body]: the screw threads / self-taps into that part (intended overlap)


def screw(size, length, head, p, axis, where, link="chassis", into=()):
    """Screw with its head underside at p, shank along axis ('+X', '-Z', ...); `into`: bodies it threads into."""
    N_F[0] += 1
    sgn = -1 if axis.startswith("-") else 1
    ax = axis[-1]
    k = "XYZ".index(ax)
    name = f"{link}_screw_{N_F[0]}"
    d = {"M3": 3.0, "M2": 2.0, "M5": 5.0}[size]
    hd, hh = HEAD[head]
    if size == "M2":
        hd, hh = (3.8, 1.3) if head != "set" else (0, 0)
    if size == "M5":
        hd, hh = 9.2, 3.5           # hex head 8 AF
    base = list(p)
    if sgn < 0:
        base[k] -= length
    cyl(link, "steel", name, d / 2, base, length, ax)
    if hh:
        hb = list(p)
        if sgn > 0:
            hb[k] -= hh
        cyl_op(name, hd / 2, hb, hh, ax, "join", name + "_head")
    fasteners.append(dict(kind="screw", size=f"{size}x{length}", head=head, where=where))
    for t in into:
        THREADED.append([name, t])
    return name


def nut(size, p, axis, where, link="chassis", kind="hex"):
    """Nut centred at p (axis 'X'/'Y'/'Z')."""
    N_F[0] += 1
    name = f"{link}_nut_{N_F[0]}"
    ax = axis[-1]
    k = "XYZ".index(ax)
    t = {"M3": 2.4, "M2": 1.6, "M5": 5.0 if kind == "nyloc" else 4.0}[size]
    r = {"M3": 2.75, "M2": 2.0, "M5": 4.0}[size]
    base = list(p)
    base[k] -= t / 2
    cyl(link, "steel", name, r, base, t, ax)
    fasteners.append(dict(kind="nut", size=size + (" nyloc" if kind == "nyloc" else ""), head="", where=where))
    return name


def washer(size, p, axis, where, link="chassis"):
    N_F[0] += 1
    name = f"{link}_washer_{N_F[0]}"
    ax = axis[-1]
    k = "XYZ".index(ax)
    ro, ri, t = {"M3": (3.5, 1.6, 0.5), "M5": (5.0, 2.65, 1.0)}[size]
    base = list(p)
    base[k] -= t / 2
    cyl(link, "steel", name, ro, base, t, ax)
    cyl_op(name, ri, [b - (t if i == k else 0) for i, b in enumerate(base)], 3 * t, ax, "cut", name + "_bore")
    fasteners.append(dict(kind="washer", size=size, head="", where=where))
    return name


def hardware(kind, size, qty, where):
    for _ in range(qty):
        fasteners.append(dict(kind=kind, size=size, head="", where=where))


C = "chassis"
AZ = G.AX_Z
PX, PZ = G.PX, G.PZ

# ================================================================== 1. laser-cut plates (from the DXFs)
PLATES = {p.name: p for p in G.plates()}
dxf_dir = os.path.join(CAD, "fab", "dxf")
os.makedirs(dxf_dir, exist_ok=True)
for name, pl in PLATES.items():
    x0, y0, x1, y1 = pl.bbox()
    with open(os.path.join(dxf_dir, f"{name}.dxf"), "w") as f:
        f.write(fablib.dxf_text(pl, offset=(-x0 + 5, -y0 + 12),
                                label=f"{name} x{pl.qty} | 4 mm clear acrylic | nominal, see fab/README.md"))
for (pname, inst, link, origin, xd, yd) in G.placements():
    pl = PLATES[pname]
    body = f"{link}_{pname}" + (f"_{inst}" if inst else "")
    sk = body + "_sk"
    cur += [{"command": "sketch.create", "params": {"plane": {"origin": list(origin), "x_dir": list(xd),
                                                              "y_dir": list(yd)}, "name": sk}},
            {"command": "sketch.insert_dxf", "params": {"text": fablib.dxf_text(pl), "fixed": True}},
            {"command": "sketch.finish", "params": {}},
            {"command": "solid.extrude", "params": {"sketch": sk, "distance": G.T, "operation": "new",
                                                    "name": body + "_ext", "body_name": body}}]
    add(link, "acrylic", body)
    expect[body] = round(pl.area() * G.T, 1)
stage()

# ================================================================== 2. drive: 25GA-370 motors, split clamps (front-left built, 3 copies)
M = G.MOTOR
XW, YS = G.WHEELS["fl"][0], 1
MB = "chassis_motor_fl"
acyl(C, "metal", MB + "_gearbox", M["gear_d"] / 2, "Y", (XW, 0, AZ), G.GEAR_Y0, G.GEARFACE_Y, mass=40.0)
for dz in (M["hole_pitch"] / 2, -M["hole_pitch"] / 2):
    acyl_op(MB + "_gearbox", 1.25, "Y", (XW, 0, AZ + dz), G.GEARFACE_Y - 4, G.GEARFACE_Y + 1, "cut", f"gb_hole{dz}")
ring(C, "metal", MB + "_boss", M["boss_d"] / 2, G.WHEEL_BORE_R, "Y", (XW, 0, AZ), G.GEARFACE_Y, G.GEARFACE_Y + M["boss_l"], mass=0.0)
acyl(C, "steel", MB + "_can", M["can_d"] / 2, "Y", (XW, 0, AZ), G.CAN_Y0, G.GEAR_Y0, mass=45.0)
acyl(C, "black", MB + "_endcap", 10.5, "Y", (XW, 0, AZ), G.END_Y0, G.CAN_Y0, mass=5.0)
for dx in (6.0, -6.0):
    box(C, "brass", f"{MB}_term{'a' if dx > 0 else 'b'}", (XW + dx - 1.0, XW + dx + 1.0, G.END_Y0 - 3.0, G.END_Y0,
                                                            AZ - 2.5, AZ + 2.5), mass=0.0)
MOTOR_BODIES = [MB + s for s in ("_gearbox", "_boss", "_can", "_endcap", "_terma", "_termb")]
# clamp cap (above the deck) and cradle (below), PETG
mc, mk, mf = G.MC_DECK, G.MC_CLAMP, G.MC_FACE
CAP, CRA = "chassis_motor_cap_fl", "chassis_motor_cradle_fl"
box(C, "petg", CAP, (XW - mc["hw"], XW + mc["hw"], mc["y0"], mc["y1"], G.LZ1, G.MC_TOP))
box_op(CAP, (XW - mk["hw"], XW + mk["hw"], mk["y0"] - 0.01, mk["y1"], G.MC_SPLIT[1], G.MC_TOP), "join", "cap_clamp")
box_op(CAP, (XW - mf["hw"], XW + mf["hw"], mf["y0"] - 0.01, mf["y1"], G.MC_SPLIT[1], AZ + 14.0), "join", "cap_face")
box(C, "petg", CRA, (XW - mc["hw"], XW + mc["hw"], mc["y0"], mc["y1"], G.MC_BOT, G.LZ0))
box_op(CRA, (XW - mk["hw"], XW + mk["hw"], mk["y0"] - 0.01, mk["y1"], G.MC_BOT, G.MC_SPLIT[0]), "join", "cra_clamp")
box_op(CRA, (XW - mf["hw"], XW + mf["hw"], mf["y0"] - 0.01, mf["y1"], AZ - 14.0, G.MC_SPLIT[0]), "join", "cra_face")
for B in (CAP, CRA):
    acyl_op(B, G.CAN_BORE_R, "Y", (XW, 0, AZ), mc["y0"] - 1, mk["y0"], "cut", B + "_canbore")
    acyl_op(B, G.GEAR_BORE_R, "Y", (XW, 0, AZ), mk["y0"] - 0.01, mk["y1"], "cut", B + "_gearbore")
    acyl_op(B, 4.0, "Y", (XW, 0, AZ), mf["y0"] - 1, mf["y1"] + 1, "cut", B + "_bosshole")
for dz, B in ((M["hole_pitch"] / 2, CAP), (-M["hole_pitch"] / 2, CRA)):
    acyl_op(B, 1.7, "Y", (XW, 0, AZ + dz), mf["y0"] - 1, mf["y1"] + 1, "cut", B + "_facehole")
    acyl_op(B, 3.2, "Y", (XW, 0, AZ + dz), mf["y1"] - 1.8, mf["y1"] + 1, "cut", B + "_facecb")
    screw("M3", 5, "button", (XW, mf["y1"] - 1.8, AZ + dz), "-Y", "25GA-370 gearbox face to motor clamp (2 per motor)",
          into=[MB + "_gearbox"])
bolts = [(XW + dx, yy) for dx, yy in G.MC_BOLTS_DECK] + [(XW + dx, yy) for dx, yy in G.MC_BOLTS_CLAMP]
for k, (bx, by) in enumerate(bolts):
    for B in (CAP, CRA):
        acyl_op(B, 1.7, "Z", (bx, by, 0), G.MC_BOT - 1, G.MC_TOP + 1, "cut", f"{B}_bolt{k}")
    acyl_op(CRA, 3.2, "Z", (bx, by, 0), G.MC_BOT - 1, G.MC_BOT + 2.6, "cut", f"{CRA}_trap{k}")
    screw("M3", 30, "socket", (bx, by, G.MC_TOP), "-Z", "motor clamp cap + deck + cradle (nut trapped in the cradle)")
    nut("M3", (bx, by, G.MC_BOT + 1.2), "Z", "motor clamp (trapped in the cradle)")
FL_SET = MOTOR_BODIES + [CAP, CRA] + [b for b in list(bodies) if b.startswith("chassis_screw_") or
                                       b.startswith("chassis_nut_")]
n_f = len([f for f in fasteners])
for tag, kw in (("rl", dict(translate=(-2 * XW, 0, 0))), ("rr", dict(axis=(0, 0, 1), deg=180, origin=(0, 0, 0)))):
    new = [b.replace("_fl", "_" + tag) if "_fl" in b else f"{b}_{tag}" for b in FL_SET]
    move(FL_SET, f"copy_motor_{tag}", copy=True, new_names=new, **kw)
    if tag == "rl":
        RL_SET = new
fasteners += [dict(f) for f in fasteners[:n_f]] * 3        # 4 motors
new = [b.replace("_rl", "_fr") if "_rl" in b else b[:-3] + "_fr" for b in RL_SET]
move(RL_SET, "copy_motor_fr", axis=(0, 0, 1), deg=180, origin=(0, 0, 0), copy=True, new_names=new)
for s_, t_ in list(THREADED):
    for tag in ("rl", "rr", "fr"):
        THREADED.append([f"{s_}_{tag}", t_.replace("_fl", "_" + tag)])
stage()

# --- wheel (front-left; 3 copies)
W = "wheel_fl"
B = W + "_wheel"
acyl(W, "petg", B, G.RIM_LAND_R, "Y", (XW, 0, AZ), G.W_Y0, G.W_Y1)
acyl_op(B, G.RIM_IN_R, "Y", (XW, 0, AZ), G.W_Y0 - 1, G.WEB_Y0, "cut", "wh_cup")
nh, rh, rr = G.WEB_HOLES
for k in range(nh):
    a = math.radians(30 + 360 * k / nh)
    acyl_op(B, rr, "Y", (XW + rh * math.cos(a), 0, AZ + rh * math.sin(a)), G.WEB_Y0 - 1, G.W_Y1 + 1, "cut", f"wh_web{k}")
acyl_op(B, G.HUB_R, "Y", (XW, 0, AZ), G.HUB_Y0, G.WEB_Y0 + 0.5, "join", "wh_hub")
for k, yc in enumerate(G.GROOVES_Y):
    annulus_cut(B, "Y", (XW, 0, AZ), G.GROOVE_R, G.RIM_LAND_R + 1, yc - G.GROOVE_W / 2, yc + G.GROOVE_W / 2,
                f"wh_groove{k}")
acyl_op(B, G.WHEEL_BORE_R, "Y", (XW, 0, AZ), G.HUB_Y0 - 1, G.WHEEL_BORE_Y1, "cut", "wh_bore")
box_op(B, (XW - 2.5, XW + 2.5, G.HUB_Y0, G.WHEEL_BORE_Y1, AZ + G.WHEEL_BORE_FLAT, AZ + 2.6), "join", "wh_dflat")
acyl_op(B, 1.6, "Z", (XW, G.GRUB_Y, 0), AZ + G.WHEEL_BORE_FLAT - 0.2, AZ + G.HUB_R + 1, "cut", "wh_grub")
box_op(B, (XW - 2.9, XW + 2.9, G.HUB_Y0 - 1, G.GRUB_Y + 2.9, AZ + 3.4, AZ + 6.0), "cut", "wh_nuttrap")
acyl_op(B, 1.75, "Z", (XW, G.GRUB_Y, 0), AZ + G.RIM_IN_R - 1, AZ + G.RIM_LAND_R + 1, "cut", "wh_access")
for k, yc in enumerate(G.GROOVES_Y):
    torus(W, "tyre", f"{W}_oring{k}", G.WHEEL_R - G.O_RING_WHEEL["cs"] / 2, G.O_RING_WHEEL["cs"] / 2, (XW, yc, AZ), "Y",
          mass=4.0)
acyl(W, "steel", W + "_shaft", M["shaft_d"] / 2, "Y", (XW, 0, AZ), G.SHAFT_Y[0], G.SHAFT_Y[1])
box_op(W + "_shaft", (XW - 3, XW + 3, G.SHAFT_Y[0] - 1, G.SHAFT_Y[1] + 1, AZ + M["shaft_d"] / 2 - M["shaft_flat"],
                      AZ + 3), "cut", "shaft_flat")
acyl(W, "steel", W + "_grub", 1.5, "Z", (XW, G.GRUB_Y, 0), AZ + 1.55, AZ + 7.55)
acyl(W, "steel", W + "_nut", 2.75, "Z", (XW, G.GRUB_Y, 0), AZ + 3.5, AZ + 5.9)
WSET = [B, W + "_shaft", W + "_grub", W + "_nut"] + [f"{W}_oring{k}" for k in range(len(G.GROOVES_Y))]
move(WSET, "copy_wheel_rl", translate=(-2 * XW, 0, 0), copy=True, link="wheel_rl",
     new_names=[n.replace("wheel_fl", "wheel_rl") for n in WSET])
move(WSET, "copy_wheel_rr", axis=(0, 0, 1), deg=180, origin=(0, 0, 0), copy=True, link="wheel_rr",
     new_names=[n.replace("wheel_fl", "wheel_rr") for n in WSET])
RLW = [n.replace("wheel_fl", "wheel_rl") for n in WSET]
move(RLW, "copy_wheel_fr", axis=(0, 0, 1), deg=180, origin=(0, 0, 0), copy=True, link="wheel_fr",
     new_names=[n.replace("wheel_rl", "wheel_fr") for n in RLW])
for _ in range(4):
    fasteners.append(dict(kind="screw", size="M3x6", head="set", where="wheel grub screw on the D flat"))
    fasteners.append(dict(kind="nut", size="M3", head="", where="wheel grub screw captive nut"))
hardware("o_ring", G.O_RING_WHEEL["name"], 4 * len(G.GROOVES_Y), "wheel tyres (5 per wheel)")
stage()

# ================================================================== 3. structure: columns, T-slot screws (cheeks, side walls, launcher plates)
for k, (qx, qy) in enumerate(G.COLUMNS):
    nm = f"chassis_column_{'l' if qy > 0 else 'r'}"
    ring(C, "petg", nm, G.COLUMN_R, 1.7, "Z", (qx, qy, 0), G.LZ1, G.UZ0)
    screw("M3", 60, "socket", (qx, qy, G.UZ1), "-Z", "rear column through-bolt")
    nut("M3", (qx, qy, G.LZ0 - 1.2), "Z", "rear column through-bolt")
for side in (1, -1):
    yc = G.cheek_yc(side)
    for f in G.CHEEK_BOTTOM:
        if f[0] == "tslot":
            screw("M3", 12, "button", (f[1], yc, G.LZ0), "+Z", "cheek to lower deck (T-slot, from below)")
            nut("M3", (f[1], yc, G.LZ1 + G.TS_NUT), "Z", "cheek to lower deck (T-slot)")
    for f in G.CHEEK_TOPF:
        if f[0] == "tslot":
            screw("M3", 12, "button", (f[1], yc, G.UZ1), "-Z", "cheek to upper deck (T-slot)")
            nut("M3", (f[1], yc, G.UZ0 - G.TS_NUT), "Z", "cheek to upper deck (T-slot)")
    ys = side * (G.SIDE_WALL_Y[0] + G.SIDE_WALL_Y[1]) / 2
    for f in G.SIDE_FEATS:
        if f[0] == "tslot":
            screw("M3", 12, "button", (f[1], ys, G.LZ0), "+Z", "side wall to lower deck (T-slot, from below)")
            nut("M3", (f[1], ys, G.LZ1 + G.TS_NUT), "Z", "side wall to lower deck (T-slot)")
            screw("M3", 12, "button", (f[1], ys, G.UZ1), "-Z", "side wall to upper deck (T-slot)")
            nut("M3", (f[1], ys, G.UZ0 - G.TS_NUT), "Z", "side wall to upper deck (T-slot)")
    yl = side * (G.LPLATE_Y[0] + G.LPLATE_Y[1]) / 2
    for f in G.LPLATE_BOTTOM:
        if f[0] == "tslot":
            screw("M3", 12, "button", (f[1], yl, G.UZ0), "+Z", "launcher plate to upper deck (T-slot, from below)")
            nut("M3", (f[1], yl, G.UZ1 + G.TS_NUT), "Z", "launcher plate to upper deck (T-slot)")
stage()

# ================================================================== 4. lower deck electronics: battery, L298N x 2, fuse
lx, ly, lz = G.LIPO["size"]
bx0, bz0 = G.BATTERY["x0"], G.BATTERY["z0"]
box(C, "black", "chassis_battery_foam", (bx0 + 5, bx0 + lx - 5, -ly / 2 + 2, ly / 2 - 2, G.LZ1, bz0))
box(C, "battery", "chassis_lipo_3s", (bx0, bx0 + lx, -ly / 2, ly / 2, bz0, bz0 + lz), mass=G.LIPO["mass"])
box(C, "red", "chassis_lipo_xt60", (bx0 + lx, bx0 + lx + 16, -4, 4, bz0 + 8, bz0 + 16), mass=0.0)
s0, s1 = G.STRAP_X
sx0, sx1 = s0 + 1.0, s1 - 1.0
ST = "chassis_strap"
box(C, "black", ST, (sx0, sx1, -20.0, 20.0, bz0 + lz, bz0 + lz + 1.0), mass=4.0)
for s in (1, -1):
    box_op(ST, (sx0, sx1, min(s * 19.4, s * 20.4), max(s * 19.4, s * 20.4), G.LZ0 - 1.0, bz0 + lz + 1.0), "join",
           f"strap_side{s}")
box_op(ST, (sx0, sx1, -20.4, 20.4, G.LZ0 - 1.0, G.LZ0), "join", "strap_bottom")
hardware("strap", "hook-and-loop strap 20 mm x 300 mm", 1, "battery")
hardware("tape", "double-sided foam tape (battery pad, XL4015, D4184 module, SR560, HC-05)", 1, "modules")
for k, (cx, cy) in enumerate(G.L298N_C):
    nm = "chassis_l298n_" + ("l" if cy > 0 else "r")
    zb = G.LZ1 + G.L298N_SPACER
    bw = G.L298N["board"][0] / 2
    s = 1 if cy > 0 else -1
    box(C, "red", nm, (cx - bw, cx + bw, cy - bw, cy + bw, zb, zb + 1.6), mass=G.L298N["mass"])
    # heatsink on the inner half, motor terminal blocks on the x edges, power block on the outer edge (all clear of
    # the 4 corner screws)
    box(C, "black", nm + "_heatsink", (cx - 11.0, cx + 11.0, min(cy - s * 19.0, cy - s * 4.0),
                                       max(cy - s * 19.0, cy - s * 4.0), zb + 1.6, zb + 26.6), mass=0.0)
    for sx_ in (-1, 1):
        xa, xb = sorted((cx + sx_ * 13.0, cx + sx_ * 21.0))
        box(C, "pcb_blue", f"{nm}_term{'a' if sx_ > 0 else 'b'}", (xa, xb, cy - 7.5, cy + 7.5, zb + 1.6, zb + 11.6),
            mass=0.0)
    box(C, "pcb_blue", nm + "_termp", (cx - 7.5, cx + 7.5, min(cy + s * 13.0, cy + s * 21.0),
                                       max(cy + s * 13.0, cy + s * 21.0), zb + 1.6, zb + 11.6), mass=0.0)
    h = G.L298N["hole"] / 2
    for sx in (1, -1):
        for sy in (1, -1):
            hx, hy = cx + sx * h, cy + sy * h
            acyl_op(nm, 1.6, "Z", (hx, hy, 0), zb - 1, zb + 3, "cut", f"{nm}_hole{sx}{sy}")
            ring(C, "nylon", f"{nm}_spacer{sx}{sy}".replace("-", "m"), G.SPACER_OD / 2, 1.7, "Z", (hx, hy, 0),
                 G.LZ1, zb)
            screw("M3", 12, "button", (hx, hy, G.LZ0), "+Z", "L298N module (3 mm nylon spacer OD 7, from below)")
            nut("M3", (hx, hy, zb + 1.6 + 1.2), "Z", "L298N module")
hardware("spacer", "M3 nylon spacer 3 mm (OD 7)", 8, "L298N modules")
fx0, fy0, fx1, fy1 = G.FUSE_XY
box(C, "black", "chassis_fuse_holder", (fx0, fx1 - 10, fy0, fy1, G.LZ1, G.LZ1 + 9), mass=8.0)
box(C, "red", "chassis_fuse_blade", (fx0 + 10, fx0 + 20, fy0 + 2, fy1 - 2, G.LZ1 + 9, G.LZ1 + 14), mass=0.0)
box(C, "red", "chassis_xt60_pair", (fx1 - 9, fx1 + 7, fy0 + 1, fy1 - 1, G.LZ1, G.LZ1 + 8), mass=6.0)
stage()

# ================================================================== 5. upper deck: Mega + HC-05, D4184 + SR560, XL4015, rocker
zt = G.UZ1
zm = zt + G.MEGA_STANDOFF
mx0, my0 = G.MEGA_X0, G.MEGA_Y0


def MXY(bx0_, bx1_, by0_, by1_):
    return (mx0 + bx0_, mx0 + bx1_, my0 + by0_, my0 + by1_)


box(C, "pcb_blue", "chassis_mega", MXY(0, 101.6, 0, 53.3) + (zm, zm + 1.6), mass=37.0)
box(C, "metal", "chassis_mega_usb", MXY(-6.35, 9.65, 38.1 - 6, 38.1 + 6) + (zm + 1.6, zm + 12.5), mass=0.0)
box(C, "black", "chassis_mega_jack", MXY(-1.8, 10.5, 7.6 - 4.5, 7.6 + 4.5) + (zm + 1.6, zm + 12.5), mass=0.0)
box(C, "black", "chassis_mega_hdr_a", MXY(27, 86, 51.5 - 1.25, 51.5 + 1.25) + (zm + 1.6, zm + 10.1), mass=0.0)
box(C, "black", "chassis_mega_hdr_b", MXY(27, 92, 2.5 - 1.25, 2.5 + 1.25) + (zm + 1.6, zm + 10.1), mass=0.0)
box(C, "black", "chassis_mega_hdr_c", MXY(94, 99, 6, 49) + (zm + 1.6, zm + 10.1), mass=0.0)
box(C, "black", "chassis_mega_mcu", MXY(60, 74, 19, 33) + (zm + 1.6, zm + 2.8), mass=0.0)
for k, (hx, hy) in enumerate(G.mega_holes()):
    ring(C, "brass", f"chassis_mega_standoff{k}", 2.75, 1.5, "Z", (hx, hy, 0), zt, zm)
    acyl_op("chassis_mega", 1.6, "Z", (hx, hy, 0), zm - 1, zm + 3, "cut", f"mega_hole{k}")
    screw("M3", 6, "button", (hx, hy, G.UZ0), "+Z", "Mega standoff (below the upper deck)")
    screw("M3", 6, "button", (hx, hy, zm + 1.6), "-Z", "Mega to standoff")
hardware("standoff", "M3 x 6 mm F-F brass hex standoff", 4, "Arduino Mega")
hx_, hy_ = G.HC05_XY
hl, hw, ht = G.HC05["board"]
box(C, "white", "chassis_hc05_tape", (hx_ + 3, hx_ + hl - 3, hy_ + 2, hy_ + hw - 2, zt, zt + 1.0))
box(C, "pcb_blue", "chassis_hc05", (hx_, hx_ + hl, hy_, hy_ + hw, zt + 1.0, zt + 1.0 + ht), mass=G.HC05["mass"])
box(C, "black", "chassis_hc05_module", (hx_ + 8, hx_ + hl - 2, hy_ + 1.5, hy_ + hw - 1.5, zt + 2.6, zt + 4.8), mass=0.0)
box(C, "black", "chassis_hc05_header", (hx_, hx_ + 2.5, hy_ + 0.5, hy_ + hw - 0.5, zt + 2.6, zt + 11.1), mass=0.0)
ox, oy = G.MOSFET_XY
ol, ow, ot = G.MOSFET["board"]
box(C, "white", "chassis_mosfet_tape", (ox + 3, ox + ol - 3, oy + 2, oy + ow - 2, zt, zt + 1.0))
box(C, "pcb_blue", "chassis_mosfet", (ox, ox + ol, oy, oy + ow, zt + 1.0, zt + 1.0 + ot), mass=G.MOSFET["mass"])
box(C, "black", "chassis_mosfet_fet", (ox + 14, ox + 20.5, oy + 5, oy + 11, zt + 2.6, zt + 4.9), mass=0.0)   # D4184 TO-252
for k, xx in enumerate((ox + 1.0, ox + ol - 9.0)):          # screw terminals at both ends (power in / motor out)
    box(C, "pcb_blue", f"chassis_mosfet_term{k}", (xx, xx + 8.0, oy + 1.0, oy + ow - 1.0, zt + 2.6, zt + 12.0), mass=0.0)
dx_, dy_ = G.DIODE_XY
acyl(C, "black", "chassis_flyback_diode", G.DIODE["d"] / 2, "X", (0, dy_, zt + G.DIODE["d"] / 2 + 1.0), dx_,
     dx_ + G.DIODE["l"], mass=G.DIODE["mass"])
box(C, "white", "chassis_diode_tape", (dx_ + 1.0, dx_ + G.DIODE["l"] - 1.0, dy_ - 2.0, dy_ + 2.0, zt, zt + 1.0))
# XL4015 5 A buck on the upper deck: room for the 65 x 37 board (the compact 51.6 x 26.3 one fits inside it)
bx, by = G.BUCK_XY
bl, bw_, bt = G.XL4015["board"]
zb = zt + 1.0
box(C, "white", "chassis_buck_tape", (bx + 8, bx + bl - 8, by + 6, by + bw_ - 6, zt, zb))
box(C, "pcb_blue", "chassis_xl4015", (bx, bx + bl, by, by + bw_, zb, zb + bt), mass=G.XL4015["mass"])
box(C, "black", "chassis_xl4015_inductor", (bx + 24, bx + 44, by + 9, by + 29, zb + bt, zb + bt + 12), mass=0.0)
box(C, "metal", "chassis_xl4015_heatsink", (bx + 4, bx + 20, by + 10, by + 30, zb + bt, zb + bt + 17), mass=0.0)
for k, xx in enumerate((bx + 51.0, bx + 59.0)):
    acyl(C, "black", f"chassis_xl4015_cap{k}", 3.9, "Z", (xx, by + 18.5, 0), zb + bt, zb + bt + 13.0, mass=0.0)
for k, xx in enumerate((bx + 26.0, bx + 34.0)):
    box(C, "pcb_blue", f"chassis_xl4015_pot{k}", (xx, xx + 6.0, by + 1.5, by + 6.5, zb + bt, zb + bt + 6.0), mass=0.0)
sx, sy = G.SWITCH_XY
cw, ch = G.SWITCH["cutout"]
bz = G.SWITCH["bezel"]
box(C, "black", "chassis_switch_bezel", (sx + cw / 2 - bz[0] / 2, sx + cw / 2 + bz[0] / 2, sy + ch / 2 - bz[1] / 2,
                                         sy + ch / 2 + bz[1] / 2, zt, zt + bz[2]), mass=G.SWITCH["mass"])
box(C, "red", "chassis_switch_rocker", (sx + 3, sx + cw - 3, sy + 3, sy + ch - 3, zt + bz[2], zt + bz[2] + 5), mass=0.0)
box(C, "black", "chassis_switch_body", (sx + 1, sx + cw - 1, sy + 1, sy + ch - 1, zt - G.SWITCH["body"][2], zt), mass=0.0)
stage()

# ================================================================== 6. claw lift: MG996R direct drive, 625ZZ on a stationary M5 bolt
mg = G.MG996R
A = "claw_arm"
lx0, lx1 = G.LIFT_CASE_X
ly0, ly1 = G.LIFT_CASE_Y
hz = mg["case"][1] / 2
box(C, "black", "chassis_lift_servo", (lx0, lx1, ly0, ly1, PZ - hz, PZ + hz), mass=mg["mass"])
lxc = (lx0 + lx1) / 2
fy0, fy1 = G.LIFT_FLANGE_Y
box_op("chassis_lift_servo", (lxc - mg["flange_l"] / 2, lxc + mg["flange_l"] / 2, fy0, fy1, PZ - hz, PZ + hz), "join",
       "lift_flange")
acyl(C, "black", "chassis_lift_servo_boss", mg["boss_d"] / 2, "Y", (PX, 0, PZ), ly1, ly1 + mg["boss_h"], mass=0.0)
acyl(C, "metal", "chassis_lift_servo_spline", mg["spline_d"] / 2, "Y", (PX, 0, PZ), ly1 + mg["boss_h"],
     G.LIFT_SPLINE_TOP_Y, mass=0.0)
for (qx, qz) in G.lift_flange_holes():
    cyl_op("chassis_lift_servo", 2.2, (qx, fy0 - 1, qz), mg["flange_t"] + 2, "Y", "cut", f"liftflange{qx:.0f}{qz:.0f}")
    screw("M3", 12, "button", (qx, fy0, qz), "+Y", "lift MG996R flange to right cheek")
    nut("M3", (qx, G.CHEEK_R_Y[1] + 1.2, qz), "Y", "lift MG996R flange to right cheek")
# aluminium disc horn on the arm (turns with it)
ring(A, "metal", "claw_arm_lift_horn_hub", 4.5, 3.0, "Y", (PX, 0, PZ), G.LIFT_SPLINE_TOP_Y - 2.5, G.HORN_Y[0])
ring(A, "metal", "claw_arm_lift_horn", mg["horn_d"] / 2, 1.6, "Y", (PX, 0, PZ), G.HORN_Y[0], G.HORN_Y[1],
     mass=mg["horn_mass"])
for k, (qx, qz) in enumerate(G.horn_holes()):
    acyl_op("claw_arm_lift_horn", 1.5, "Y", (qx, 0, qz), G.HORN_Y[0] - 1, G.HORN_Y[1] + 1, "cut", f"lhorn_hole{k}")
    screw("M3", 6, "button", (qx, -G.ARM_PLATE_Y[0], qz), "-Y", "right arm plate to lift horn (tapped M3)", link=A,
          into=["claw_arm_lift_horn"])
screw("M3", 8, "pan", (PX, G.HORN_Y[1], PZ), "-Y", "lift MG996R horn screw (supplied)", link=A,
      into=["chassis_lift_servo_spline", "chassis_lift_servo_boss"])
# printed left hub with the 625ZZ, stationary M5 bolt (head inside the arm), sleeve to the left cheek
HB = "claw_arm_hub_l"
h0, h1 = G.HUB_L_Y
acyl(A, "petg", HB, G.HUB_R, "Y", (PX, 0, PZ), h0, h1)
acyl_op(HB, G.BEARING["od"] / 2, "Y", (PX, 0, PZ), G.BEARING_Y[0], h1 + 1, "cut", "hub_bearing")
acyl_op(HB, 6.0, "Y", (PX, 0, PZ), h0 - 1, G.BEARING_Y[0] + 0.01, "cut", "hub_lip")
for a in G.HUB_SCREWS:
    q = G.polar(a)
    acyl_op(HB, G.INSERT_HOLE / 2, "Y", (q[0], 0, q[1]), h0 - 1, h0 + 5, "cut", f"hub_insert{a:.0f}")
    screw("M3", 8, "button", (q[0], G.ARM_PLATE_Y[0], q[1]), "+Y", "left arm plate to hub (heat-set insert)", link=A)
hardware("insert", "M3x4 heat-set (OD 4.2)", 2, "left arm hub")
qs = G.polar(90.0)
acyl_op(HB, 1.7, "Y", (qs[0], 0, qs[1]), h0 - 1, h1 + 1, "cut", "hub_pin_hole")
ring(A, "steel", "claw_arm_bearing", G.BEARING["od"] / 2, G.BEARING["id"] / 2, "Y", (PX, 0, PZ), G.BEARING_Y[0],
     G.BEARING_Y[1], mass=G.BEARING["mass"])
screw("M3", 16, "button", (qs[0], G.ARM_PLATE_Y[0], qs[1]), "+Y", "stop pin bolt (self-taps into the printed sleeve)",
      link=A, into=["claw_arm_stop_sleeve"])
ss = G.STOP_SLEEVE
ring(A, "petg", "claw_arm_stop_sleeve", ss["r"], ss["bore"], "Y", (qs[0], 0, qs[1]), h1, h1 + ss["l"])
washer("M5", (PX, G.BEARING_Y[0] - 0.5, PZ), "Y", "M5 pivot bolt (on the 625ZZ inner race)")
screw("M5", 25, "hex", (PX, G.BEARING_Y[0] - 1.0, PZ), "+Y", "claw pivot M5 x 25 DIN 931 (head inside the arm, "
                                                            "625ZZ on the plain shank)")
ring(C, "petg", "chassis_pivot_sleeve", 3.5, 2.6, "Y", (PX, 0, PZ), G.SLEEVE_Y[0], G.SLEEVE_Y[1])
washer("M5", (PX, G.CHEEK_L_Y[1] + 0.5, PZ), "Y", "M5 pivot bolt")
nut("M5", (PX, G.CHEEK_L_Y[1] + 3.5, PZ), "Y", "M5 pivot bolt", kind="nyloc")
# arm spacer between the plates (ties them near the pivot)
SPC = "claw_arm_spacer"
box(A, "petg", SPC, (G.SPACER_X[0], G.SPACER_X[1], -G.ARM_PLATE_Y[0], G.ARM_PLATE_Y[0], PZ - G.ARM_BAR, PZ + G.ARM_BAR))
for k, (qx, qz) in enumerate(G.SPACER_BOLTS):
    acyl_op(SPC, 1.7, "Y", (qx, 0, qz), -G.ARM_PLATE_Y[0] - 1, G.ARM_PLATE_Y[0] + 1, "cut", f"spacer_bolt{k}")
    screw("M3", 45, "socket", (qx, -G.ARM_PLATE_Y[1], qz), "+Y", "arm spacer through-bolt", link=A)
    nut("M3", (qx, G.ARM_PLATE_Y[1] + 1.2, qz), "Y", "arm spacer through-bolt", link=A)
stage()

# ================================================================== 7. claw head: MG996R, pinion, rods, end blocks
HD = "claw_arm_head"
hx0, hx1 = G.HEAD_X0, G.HEAD_X1
hz0, hz1 = G.HEAD_Z
bp1 = hx0 + G.HEAD_STRIP_T
tz0, tz1 = G.TUBE_Z
box(A, "petg", HD, (hx0, bp1, -G.HEAD_STRIP, G.HEAD_STRIP, G.STRIP_Z[0], G.STRIP_Z[1]))
box_op(HD, (bp1 - 0.5, G.WINDOW_BOX_X0 + 0.5, -G.HEAD_STRIP, G.HEAD_STRIP, tz0, tz1), "join", "head_tube")
box_op(HD, (G.WINDOW_BOX_X0, hx1, -G.CHEEK_IN - 0.5, G.CHEEK_IN + 0.5, tz0, tz1), "join", "head_window_box")
for s in (1, -1):
    box_op(HD, (G.CARRIAGE_X[0], hx1, min(s * G.CHEEK_IN, s * G.CENTRE_HALF), max(s * G.CHEEK_IN, s * G.CENTRE_HALF),
                hz0, hz1), "join", f"head_cheek{s}")
    box_op(HD, (G.LUG_X0, hx0 + 0.5, min(s * G.LUG_Y[0], s * G.LUG_Y[1]), max(s * G.LUG_Y[0], s * G.LUG_Y[1]),
                PZ - G.ARM_BAR, PZ + G.ARM_BAR), "join", f"head_lug{s}")
cz0, cz1 = G.CLAW_CASE_Z
cx0, cx1 = G.CLAW_CASE_X
chy = mg["case"][1] / 2
box_op(HD, (hx0 - 1, cx1 + 0.3, -chy - 0.3, chy + 0.3, cz0 - 0.3, cz1 + 0.3), "cut", "head_servo_window")
acyl_op(HD, 13.0, "X", (0, 0, PZ), cx1 - 0.5, G.RACK_WINDOW[0] + 0.05, "cut", "head_pinion_cavity")
rw = G.RACK_WINDOW
box_op(HD, (rw[0], rw[1], -G.CENTRE_HALF - 1, G.CENTRE_HALF + 1, rw[2], rw[3]), "cut", "head_rack_window")
acyl_op(HD, 3.5, "X", (0, 0, PZ), rw[1] - 0.5, hx1 + 1, "cut", "head_access")
zc = (cz0 + cz1) / 2
flange_holes = [(sy_ * mg["hole_dz"] / 2, zc + sz_ * mg["hole_dx"] / 2) for sy_ in (1, -1) for sz_ in (1, -1)]
for k, (qy, qz) in enumerate(flange_holes):
    acyl_op(HD, G.INSERT_HOLE / 2, "X", (0, qy, qz), hx0 - 0.5, hx0 + 5.5, "cut", f"head_strip_insert{k}")
hardware("insert", "M3x4 heat-set (OD 4.2)", 4, "claw head servo strip")
for s in (1, -1):
    for zr in G.ROD_Z:
        acyl_op(HD, 1.95, "Y", (G.ROD_X, 0, zr), min(s * (G.CHEEK_IN - 0.5), s * (G.CENTRE_HALF + 0.5)),
                max(s * (G.CHEEK_IN - 0.5), s * (G.CENTRE_HALF + 0.5)), "cut", f"head_rod_c{s}{zr}")
    for xx in G.LUG_SCREWS_X:
        acyl_op(HD, G.INSERT_HOLE / 2, "Y", (xx, 0, PZ), min(s * 12.0, s * (G.LUG_Y[1] + 0.5)),
                max(s * 12.0, s * (G.LUG_Y[1] + 0.5)), "cut", f"head_lug_insert{s}{xx}")
        screw("M3", 8, "button", (xx, s * G.ARM_PLATE_Y[1], PZ), "-Y" if s > 0 else "+Y",
              "arm plate to claw head (heat-set insert)", link=A)
hardware("insert", "M3x4 heat-set (OD 4.2)", 4, "claw head lugs")
for s in (1, -1):
    EB = f"claw_arm_rod_end_{'l' if s > 0 else 'r'}"
    e0, e1 = G.END_BLOCK
    box(A, "petg", EB, (G.END_X[0], G.END_X[1], min(s * e0, s * e1), max(s * e0, s * e1), hz0, hz1))
    for zr in G.ROD_Z:
        acyl_op(EB, 1.95, "Y", (G.ROD_X, 0, zr), min(s * (e0 - 0.5), s * (e1 + 0.5)), max(s * (e0 - 0.5), s * (e1 + 0.5)),
                "cut", f"{EB}_hole{zr}")
        acyl(A, "steel", f"claw_arm_rod_{'l' if s > 0 else 'r'}{int(zr)}", G.ROD_D / 2, "Y", (G.ROD_X, 0, zr),
             min(s * G.CHEEK_IN, s * e1), max(s * G.CHEEK_IN, s * e1))
hardware("rod", f"dia 4 x {G.END_BLOCK[1] - G.CHEEK_IN:.0f} mm steel rod (h6 linear shaft or silver steel)", 4,
         "claw finger guides")
# claw MG996R (shaft along +x at (y 0, z 100)), flange on the back of the servo strip
CS = "claw_arm_claw_servo"
box(A, "black", CS, (cx0, cx1, -chy, chy, cz0, cz1), mass=mg["mass"])
fx0_, fx1_ = G.CLAW_FLANGE_X
box_op(CS, (fx0_, fx1_, -chy, chy, zc - mg["flange_l"] / 2, zc + mg["flange_l"] / 2), "join", "claw_servo_flange")
for k, (qy, qz) in enumerate(flange_holes):
    acyl_op(CS, 2.2, "X", (0, qy, qz), fx0_ - 1, fx1_ + 1, "cut", f"claw_servo_hole{k}")
    screw("M3", 8, "button", (fx0_, qy, qz), "+X", "claw MG996R flange to servo strip (heat-set insert)", link=A)
acyl(A, "black", CS + "_boss", mg["boss_d"] / 2, "X", (0, 0, PZ), cx1, cx1 + mg["boss_h"], mass=0.0)
acyl(A, "metal", CS + "_spline", mg["spline_d"] / 2, "X", (0, 0, PZ), cx1 + mg["boss_h"], G.CLAW_SPLINE_TOP_X, mass=0.0)
ring(A, "metal", "claw_arm_claw_horn_hub", 4.5, 3.0, "X", (0, 0, PZ), G.CLAW_SPLINE_TOP_X - 2.5, G.CLAW_HORN_X[0])
ring(A, "metal", "claw_arm_claw_horn", mg["horn_d"] / 2, 1.6, "X", (0, 0, PZ), G.CLAW_HORN_X[0], G.CLAW_HORN_X[1],
     mass=mg["horn_mass"])
# pinion (20 T) + boss, 4 x M3 countersunk into the tapped horn, horn screw through the centre
PN = "claw_arm_pinion"
profile(A, "petg", PN, G.pinion_profile(), "X", G.PIN_X0, G.PIN_X1 - G.PIN_X0)
pb0, pb1, pbr = G.PIN_BOSS
acyl_op(PN, pbr, "X", (0, 0, PZ), pb0, pb1 + 0.1, "join", "pinion_boss")
acyl_op(PN, 1.7, "X", (0, 0, PZ), pb0 - 1, G.PIN_X1 + 1, "cut", "pinion_centre")
acyl_op(PN, 3.2, "X", (0, 0, PZ), G.PIN_X1 - 5.0, G.PIN_X1 + 1, "cut", "pinion_cbore")
PINSET = [PN]
for k in range(4):
    a = math.radians(45 + 90 * k)
    qy, qz = 7.0 * math.cos(a), PZ + 7.0 * math.sin(a)
    acyl_op(PN, 1.7, "X", (0, qy, qz), pb0 - 1, pb1 + 1, "cut", f"pinion_hole{k}")
    acyl_op(PN, 3.1, "X", (0, qy, qz), pb1 - 1.7, pb1 + 0.5, "cut", f"pinion_csk{k}")
    acyl_op("claw_arm_claw_horn", 1.5, "X", (0, qy, qz), G.CLAW_HORN_X[0] - 1, G.CLAW_HORN_X[1] + 1, "cut",
            f"chorn_hole{k}")
    PINSET.append(screw("M3", 8, "csk", (pb1 - 1.7, qy, qz), "-X", "pinion boss to claw horn (countersunk, tapped horn)",
                        link=A, into=["claw_arm_claw_horn"]))
PINSET.append(screw("M3", 16, "pan", (G.PIN_X1 - 5.0, 0, PZ), "-X", "claw MG996R horn screw through the pinion",
                    link=A, into=[CS + "_spline", CS + "_boss"]))
PINSET += ["claw_arm_claw_horn", "claw_arm_claw_horn_hub", CS + "_spline"]
stage()

# ================================================================== 8. fingers (carriage + pad, rack), right = 180 deg copy about x
FL = "claw_finger_l"
hg = G.SPEC["home_gap"] / 2
ci, co = hg - G.CARRIAGE_IN, hg + G.CARRIAGE_OUT
FB_ = "claw_finger_l_finger"
box(FL, "petg", FB_, (G.CARRIAGE_X[0], G.CARRIAGE_X[1], ci, co, hz0, hz1))
box_op(FB_, (G.CARRIAGE_X[1] - 0.5, G.PAD_X[1], hg, hg + G.SPEC["pad"][2], G.PAD_Z[0], G.PAD_Z[1]), "join", "finger_pad")
for zr in G.ROD_Z:
    acyl_op(FB_, 2.15, "Y", (G.ROD_X, 0, zr), ci - 1, co + 1, "cut", f"finger_bore{zr}")
rz = G.rack_pitch_z(1)
box_op(FB_, (G.RACK_X[0] - 0.15, G.CARRIAGE_X[1] + 1, ci - 1, ci + G.RACK_POCKET, rz - G.RACK_ADDENDUM - 0.15,
             rz + 1.25 + 5.0 + 0.15), "cut", "finger_rack_pocket")
pin_y = ci + G.RACK_POCKET / 2
pin_x = (G.RACK_X[0] + G.RACK_X[1]) / 2
acyl_op(FB_, 1.1, "Z", (pin_x, pin_y, 0), rz, hz1 + 1, "cut", "finger_pin_hole")
acyl_op(FB_, 0.8, "Z", (pin_x, pin_y, 0), rz - 7, rz, "cut", "finger_pin_pilot")
RK = "claw_finger_l_rack"
profile(FL, "petg", RK, G.rack_profile_left(), "X", G.RACK_X[0], G.RACK_X[1] - G.RACK_X[0])
acyl_op(RK, 1.1, "Z", (pin_x, pin_y, 0), rz - 2, rz + 8, "cut", "rack_pin_hole")
screw("M2", 20, "pan", (pin_x, pin_y, hz1), "-Z", "rack pin through carriage (self-tap)", link=FL, into=[FB_])
fl_bodies = [b for b, (l, g) in bodies.items() if l == FL]
move(fl_bodies, "copy_finger_r", axis=(1, 0, 0), deg=180, origin=(0, 0, PZ), copy=True, link="claw_finger_r",
     new_names=[n.replace("claw_finger_l", "claw_finger_r") for n in fl_bodies])
for f in list(fasteners):
    if f["where"].startswith("rack pin"):
        fasteners.append(dict(f))
        break
for s_, t_ in list(THREADED):
    if s_.startswith("claw_finger_l"):
        THREADED.append([s_.replace("claw_finger_l", "claw_finger_r"), t_.replace("claw_finger_l", "claw_finger_r")])
stage()

# ================================================================== 9. launcher (built in the launcher frame at the origin, then moved)
IN_LAUNCHER[0] = True
BR = "chassis_breech"
su0, su1 = G.SPINE_U
box(C, "petg", BR, (su0, su1, -G.SPINE_HW, G.SPINE_HW, G.SPINE_W[0], G.SPINE_W[1]))
box_op(BR, (su0, su1, -G.FLANGE_HW, G.FLANGE_HW, G.FLANGE_W[0], G.FLANGE_W[1]), "join", "br_flange")
acyl_op(BR, G.SOCKET_R[1], "X", (0, 0, 0), G.FRONT_CYL_U[0] - 0.5, G.FRONT_CYL_U[1], "join", "br_front")
acyl_op(BR, G.SOCKET_R[1], "Z", (G.HOPPER_U, 0, 0), G.SPINE_W[1] - 0.5, G.HOPPER_SOCKET_W[1], "join", "br_hopper_socket")
pu0, pu1 = G.POD["u"]
py0, py1 = G.POD["y"]
for s in (1, -1):
    box_op(BR, (pu0, pu1, min(s * G.BRIDGE["y"][0], s * (G.BRIDGE["y"][1] + 0.5)),
                max(s * G.BRIDGE["y"][0], s * (G.BRIDGE["y"][1] + 0.5)), G.BRIDGE["w"][0], G.BRIDGE["w"][1]),
           "join", f"br_bridge{s}")
    box_op(BR, (pu0, pu1, min(s * py0, s * py1), max(s * py0, s * py1), G.POD["w"][0], G.POD["w"][1]), "join",
           f"br_pod{s}")
sh, sb = G.SHELF, G.SERVO_BRACKET
box_op(BR, (sh["u"][0], sh["u"][1], sh["y"][1], sh["y"][0] + 0.5, sh["w"][0], sh["w"][1]), "join", "br_shelf")
box_op(BR, (sb["u"][0], sb["u"][1], sb["y"][0], sb["y"][1], sb["w"][0], sb["w"][1]), "join", "br_servo_bracket")
box_op(BR, (G.CHAMBER_U[0], G.CHAMBER_U[1], -G.CHAMBER_HW, G.CHAMBER_HW, G.CHAMBER_W[0], G.CHAMBER_W[1]), "cut",
       "br_chamber")
acyl_op(BR, G.BORE_R, "X", (0, 0, 0), G.CHAMBER_U[1] - 1, G.SOCKET_U[0] + 0.01, "cut", "br_bore")
acyl_op(BR, G.SOCKET_R[0], "X", (0, 0, 0), G.SOCKET_U[0], G.SOCKET_U[1] + 1, "cut", "br_socket")
acyl_op(BR, G.BORE_R, "Z", (G.HOPPER_U, 0, 0), G.CHAMBER_W[1] - 1, G.HOPPER_SOCKET_W[1] + 1, "cut", "br_hopper_outlet")
acyl_op(BR, G.SOCKET_R[0], "Z", (G.HOPPER_U, 0, 0), G.HOPPER_SOCKET_W[0], G.HOPPER_SOCKET_W[1] + 1, "cut",
        "br_hopper_seat")
ws = G.WHEEL_SLOT
for s in (1, -1):
    box_op(BR, (ws["u"][0], ws["u"][1], min(s * ws["y_in"], s * 61.0), max(s * ws["y_in"], s * 61.0), ws["w"][0],
                ws["w"][1]), "cut", f"br_wheel_slot{s}")
kw_, (ku0, ku1) = G.KEEL_SLOT
box_op(BR, (ku0, ku1, -kw_, kw_, G.FLANGE_W[0] - 1, G.CHAMBER_W[0] + 0.1), "cut", "br_keel_slot")
wu0, wu1, ww0, ww1 = G.WALL_WINDOW
box_op(BR, (wu0, wu1, -G.SPINE_HW - 0.5, -G.CHAMBER_HW + 0.5, ww0, ww1), "cut", "br_pin_window")
for s in (1, -1):
    box_op(BR, (G.NIP_U - G.POD_POCKET[0] / 2, G.NIP_U + G.POD_POCKET[0] / 2, s * G.FW_Y - G.POD_POCKET[1] / 2,
                s * G.FW_Y + G.POD_POCKET[1] / 2, G.POD["w"][0] - 1, G.POD_LIP_W), "cut", f"br_pod_pocket{s}")
    acyl_op(BR, 3.5, "Z", (G.NIP_U, s * G.FW_Y, 0), G.POD_LIP_W - 0.5, G.POD["w"][1] + 0.5, "cut", f"br_pod_boss{s}")
    for du, dy in ((12.0, 10.0), (-12.0, -10.0)):
        acyl_op(BR, 0.8, "Z", (G.NIP_U + du, s * G.FW_Y + dy, 0), G.POD["w"][0] - 1, G.POD["w"][0] + 8, "cut",
                f"br_pod_pilot{s}{du}")
fcu = G.FEED_CASE_U
fw0, fw1 = G.FEED_SHAFT[1] - G.SG90["case"][1] / 2, G.FEED_SHAFT[1] + G.SG90["case"][1] / 2
box_op(BR, (fcu[0] - 0.3, fcu[1] + 0.3, sb["y"][0] - 1, sb["y"][1] + 1, fw0 - 0.3, fw1 + 0.3), "cut", "br_servo_window")
fuc = (fcu[0] + fcu[1]) / 2
feed_holes = [(fuc - G.SG90["hole_dx"] / 2, G.FEED_SHAFT[1]), (fuc + G.SG90["hole_dx"] / 2, G.FEED_SHAFT[1])]
for k, (qu, qw) in enumerate(feed_holes):
    acyl_op(BR, 0.8, "Y", (qu, 0, qw), sb["y"][0] - 1, sb["y"][1] + 0.5, "cut", f"br_sg90_pilot{k}")
for s in (1, -1):
    yl = s * (G.LPLATE_Y[0] + G.LPLATE_Y[1]) / 2
    for f in G.LPLATE_TOP:
        uu = G.lplate_top_u(f[1])
        if f[0] == "tab":
            box_op(BR, (uu - f[2] / 2 - 0.1, uu + f[2] / 2 + 0.1, yl - G.SLOT_W / 2, yl + G.SLOT_W / 2,
                        G.FLANGE_W[0] - 1, G.FLANGE_W[1] + 0.01), "cut", f"br_tab_slot{s}{f[1]}")
        else:
            acyl_op(BR, 1.7, "Z", (uu, yl, 0), G.FLANGE_W[0] - 1, G.FLANGE_W[1] + 1, "cut", f"br_tslot_hole{s}")
            acyl_op(BR, 3.3, "Z", (uu, yl, 0), G.FLANGE_W[1], G.FLANGE_W[1] + 2.5, "cut", f"br_tslot_head{s}")
            screw("M3", 12, "button", (uu, yl, G.FLANGE_W[1]), "-Z", "breech flange to launcher plate (T-slot)")
            nut("M3", (uu, yl, G.FLANGE_W[0] - G.TS_NUT), "Z", "breech flange to launcher plate (T-slot)")
# barrel + hopper tubes (purchased clear acrylic tube 50 / 44)
tube_r = (G.TUBE["od"] / 2, G.TUBE["id"] / 2)
ring(C, "tube", "chassis_barrel", tube_r[0], tube_r[1], "X", (0, 0, 0), G.TUBE_U[0], G.TUBE_U[1])
ring(C, "tube", "chassis_hopper", tube_r[0], tube_r[1], "Z", (G.HOPPER_U, 0, 0), G.HOPPER_W[0], G.HOPPER_W[1])
hardware("glue", "2-part epoxy / CA (barrel + hopper tubes in their printed sockets)", 1, "launcher tubes")
# flywheels (PETG + 2 O-rings each) on 130 motors in the pods, pod caps
for s in (1, -1):
    t = "l" if s > 0 else "r"
    c_ = (G.NIP_U, s * G.FW_Y, 0)
    FW = f"chassis_flywheel_{t}"
    acyl(C, "petg", FW, G.FW_LAND_R, "Z", c_, G.FW_RIM_W[0], G.FW_RIM_W[1])
    annulus_cut(FW, "Z", c_, G.FW_HUB["r"], G.FW_WEB["r_in"], G.FW_RIM_W[0] - 0.5, -G.FW_WEB["t"] / 2, f"{FW}_pocket_a")
    annulus_cut(FW, "Z", c_, G.FW_HUB["r"], G.FW_WEB["r_in"], G.FW_WEB["t"] / 2, G.FW_RIM_W[1] + 0.5, f"{FW}_pocket_b")
    acyl_op(FW, G.FW_HUB["r"], "Z", c_, G.FW_HUB["w0"], G.FW_RIM_W[0] + 0.1, "join", f"{FW}_hub")
    for k, wc in enumerate(G.FW_GROOVES_W):
        annulus_cut(FW, "Z", c_, G.FW_GROOVE_R, G.FW_LAND_R + 1, wc - 1.9, wc + 1.9, f"{FW}_groove{k}")
    acyl_op(FW, G.FW_HUB["bore_r"], "Z", c_, G.FW_HUB["w0"] - 0.5, 1.0, "cut", f"{FW}_bore")
    for k, wc in enumerate(G.FW_GROOVES_W):
        torus(C, "tyre", f"{FW}_oring{k}", G.FW_R - G.O_RING_FLY["cs"] / 2, G.O_RING_FLY["cs"] / 2,
              (G.NIP_U, s * G.FW_Y, wc), "Z", mass=1.2)
    m1 = G.M130
    MC = f"chassis_fly_motor_{t}"
    acyl(C, "metal", MC, m1["can_w"] / 2, "Z", c_, G.POD_LIP_W - m1["can_l"], G.POD_LIP_W, mass=m1["mass"])
    box_op(MC, (G.NIP_U - 11, G.NIP_U + 11, s * G.FW_Y + m1["can_t"] / 2, s * G.FW_Y + 11, G.POD_LIP_W - m1["can_l"] - 1,
                G.POD_LIP_W + 1), "cut", f"{MC}_flat_a")
    box_op(MC, (G.NIP_U - 11, G.NIP_U + 11, s * G.FW_Y - 11, s * G.FW_Y - m1["can_t"] / 2, G.POD_LIP_W - m1["can_l"] - 1,
                G.POD_LIP_W + 1), "cut", f"{MC}_flat_b")
    acyl(C, "metal", MC + "_boss", m1["boss_d"] / 2, "Z", c_, G.POD_LIP_W, G.POD_LIP_W + m1["boss_l"], mass=0.0)
    acyl(C, "steel", MC + "_shaft", m1["shaft_d"] / 2, "Z", c_, G.POD_LIP_W + m1["boss_l"],
         G.POD_LIP_W + m1["boss_l"] + m1["shaft_l"], mass=0.0)
    acyl(C, "black", MC + "_endbell", 3.0, "Z", c_, G.POD_LIP_W - m1["can_l"] - m1["end_l"], G.POD_LIP_W - m1["can_l"],
         mass=0.0)
    for dy in (-5.0, 5.0):
        box(C, "brass", f"{MC}_term{'a' if dy > 0 else 'b'}", (G.NIP_U - 1.5, G.NIP_U + 1.5, s * G.FW_Y + dy - 0.4,
                                                               s * G.FW_Y + dy + 0.4, G.POD_LIP_W - m1["can_l"] - 3.5,
                                                               G.POD_LIP_W - m1["can_l"]), mass=0.0)
    PC = f"chassis_pod_cap_{t}"
    box(C, "petg", PC, (pu0, pu1, min(s * py0, s * py1), max(s * py0, s * py1), G.POD_CAP_W[0], G.POD_CAP_W[1]))
    box_op(PC, (G.NIP_U - 7, G.NIP_U + 7, s * G.FW_Y - 7, s * G.FW_Y + 7, G.POD_CAP_W[0] - 1, G.POD_CAP_W[1] + 1), "cut",
           f"{PC}_slot")
    for du, dy in ((12.0, 10.0), (-12.0, -10.0)):
        acyl_op(PC, 1.2, "Z", (G.NIP_U + du, s * G.FW_Y + dy, 0), G.POD_CAP_W[0] - 1, G.POD_CAP_W[1] + 1, "cut",
                f"{PC}_hole{du}")
        screw("M2", 8, "pan", (G.NIP_U + du, s * G.FW_Y + dy, G.POD_CAP_W[0]), "+Z", "pod cap to breech (self-tap)",
              into=[BR])
# slider (pusher + gate) and the SG90 scotch-yoke drive
SL = "chassis_feed_slider"
fr = G.FACE_REST
sd = G.SLIDER
box(C, "petg", SL, (fr - sd["len"], fr, -sd["hw"], sd["hw"], sd["w"][0], sd["w"][1]))
box_op(SL, (fr - sd["len"], fr, -sd["keel_hw"], sd["keel_hw"], sd["keel_w"][0], sd["keel_w"][1] + 0.01), "join",
       "slider_keel")
pu = fr - sd["pin_from_face"]
box_op(SL, (pu - 1.2, pu + 1.2, -sd["hw"] - 0.5, -sd["hw"] + 4.0, G.PIN_SLOT_W[0], G.PIN_SLOT_W[1]), "cut",
       "slider_pin_slot")
FEEDSET_T = [SL]
sg = G.SG90
us, ws_ = G.FEED_SHAFT
cy0, cy1 = G.FEED_CASE_Y
SG = "chassis_feed_servo"
box(C, "black", SG, (fcu[0], fcu[1], cy0, cy1, fw0, fw1), mass=sg["mass"])
ffy0, ffy1 = G.FEED_FLANGE_Y
box_op(SG, (fuc - sg["flange_l"] / 2, fuc + sg["flange_l"] / 2, ffy0, ffy1, fw0, fw1), "join", "sg90_flange")
for k, (qu, qw) in enumerate(feed_holes):
    acyl_op(SG, 1.1, "Y", (qu, 0, qw), ffy0 - 1, ffy1 + 1, "cut", f"sg90_hole{k}")
    screw("M2", 8, "pan", (qu, ffy0, qw), "+Y", "SG90 to breech servo bracket (self-tap, supplied)", into=[BR])
acyl(C, "black", SG + "_boss", sg["boss_d"] / 2 - 0.4, "Y", (us, 0, ws_), cy1, cy1 + sg["boss_h"], mass=0.0)
acyl(C, "metal", SG + "_spline", sg["spline_d"] / 2, "Y", (us, 0, ws_), cy1 + sg["boss_h"], G.FEED_SPLINE_TOP_Y, mass=0.0)
HN = "chassis_feed_horn"
hy0, hy1 = G.FEED_HORN_Y
phi = math.radians(G.horn_phi(G.FEED_REST))
tipx, tipz = us + 17.0 * math.cos(phi), ws_ + 17.0 * math.sin(phi)
nrm = (-math.sin(phi) * 2.5, math.cos(phi) * 2.5)
arm_pts = [(us + nrm[0] * 1.4, ws_ + nrm[1] * 1.4), (us - nrm[0] * 1.4, ws_ - nrm[1] * 1.4),
           (tipx - nrm[0], tipz - nrm[1]), (tipx + nrm[0], tipz + nrm[1])]
profile(C, "white", HN, arm_pts, "Y", hy0, hy1 - hy0)
acyl_op(HN, 3.5, "Y", (us, 0, ws_), G.FEED_SPLINE_TOP_Y - 0.5, hy1, "join", "feed_horn_hub")
acyl_op(HN, sg["spline_d"] / 2, "Y", (us, 0, ws_), G.FEED_SPLINE_TOP_Y - 1.0, G.FEED_SPLINE_TOP_Y, "cut", "feed_horn_spline")
acyl_op(HN, 1.0, "Y", (us, 0, ws_), G.FEED_SPLINE_TOP_Y - 0.01, hy1 + 0.5, "cut", "feed_horn_screw")
pin_u, pin_w = us + G.HORN_PIN_R * math.cos(phi), ws_ + G.HORN_PIN_R * math.sin(phi)
pin = screw("M2", 18, "pan", (pin_u, hy0, pin_w), "+Y", "feeder pin (M2 shank in the slider slot, self-taps into the "
                                                        "horn hole)", into=[HN])
hscrew = screw("M2", 4, "pan", (us, hy1, ws_), "-Y", "SG90 horn screw (supplied)", into=[SG + "_spline"])
FEEDSET_R = [HN, pin, SG + "_spline", hscrew]
# ping-pong balls: one in the chamber against the slider face, two in the hopper
rb = G.SPEC["ball_d"] / 2
sphere(C, "ball", "chassis_ball_1", rb, (fr + rb + 0.1, 0, -0.3), mass=G.SPEC["ball_mass_g"])
sphere(C, "ball", "chassis_ball_2", rb, (G.HOPPER_U, 0, 40.5), mass=G.SPEC["ball_mass_g"])
sphere(C, "ball", "chassis_ball_3", rb, (G.HOPPER_U, 0, 81.0), mass=G.SPEC["ball_mass_g"])
IN_LAUNCHER[0] = False
LAUNCH_MOVE = [
    {"command": "solid.move", "params": {"bodies": list(LAUNCHER), "axis": [0, -1, 0], "angle": f"{G.SPEC['pitch_deg']} deg",
                                         "origin": [0, 0, 0], "name": "launcher_pitch"}},
    {"command": "solid.move", "params": {"bodies": list(LAUNCHER), "translate": [G.MUZZLE[0], 0, G.MUZZLE[1]],
                                         "name": "launcher_place"}}]
cur += LAUNCH_MOVE
stage()

# ================================================================== 10. appearance + export plan
by_group = {}
for name, (link, group) in bodies.items():
    by_group.setdefault(group, []).append(name)
CLEAR = {"acrylic": 0.35, "tube": 0.35}     # see-through perspex and tubes (as the manifest's visual_parts)
stages.append([{"command": "appearance.assign", "params": {"bodies": names, "color": GROUPS[g],
                                                           **({"opacity": CLEAR[g]} if g in CLEAR else {})}}
               for g, names in by_group.items()])

links = {}
for name, (link, group) in bodies.items():
    links.setdefault(link, {}).setdefault(group, []).append(name)
PRINTED = {   # print-list part -> body (first instance), qty
    "wheel": ("wheel_fl_wheel", 4), "motor_cap": ("chassis_motor_cap_fl", 4),
    "motor_cradle": ("chassis_motor_cradle_fl", 4), "rear_column": ("chassis_column_l", 2),
    "pivot_sleeve": ("chassis_pivot_sleeve", 1), "arm_hub": ("claw_arm_hub_l", 1), "arm_spacer": ("claw_arm_spacer", 1),
    "claw_head": ("claw_arm_head", 1), "rod_end_block": ("claw_arm_rod_end_l", 2), "pinion": ("claw_arm_pinion", 1),
    "finger": ("claw_finger_l_finger", 2), "rack": ("claw_finger_l_rack", 2), "breech": ("chassis_breech", 1),
    "feed_slider": ("chassis_feed_slider", 1), "stop_sleeve": ("claw_arm_stop_sleeve", 1), "flywheel": ("chassis_flywheel_l", 2), "pod_cap": ("chassis_pod_cap_l", 2),
}
exp = [{"command": "save", "params": {"path": f"{SC_DIR}/manual_bot.sc"}}]
for link, groups in links.items():
    allb = [n for g in groups.values() for n in g]
    exp.append({"command": "export", "params": {"path": f"{SC_DIR}/stl/{link}.stl", "bodies": allb}})
    exp.append({"command": "export", "params": {"path": f"{SC_DIR}/step/{link}.step", "bodies": allb}})
    if len(groups) > 1:
        for g, b in groups.items():
            exp.append({"command": "export", "params": {"path": f"{SC_DIR}/parts/{link}__{g}.stl", "bodies": b}})
for part, (b, q) in PRINTED.items():
    exp.append({"command": "export", "params": {"path": f"{SC_DIR}/print_raw/{part}.stl", "bodies": [b]}})
    exp.append({"command": "export", "params": {"path": f"{SC_DIR}/print_raw/{part}.step", "bodies": [b]}})
exp.append({"command": "export", "params": {"path": f"{SC_DIR}/step/manual_bot.step"}})

# interference poses (do NOT save after these)
CLAW_BODIES = [b for b, (l, g) in bodies.items() if l in ("claw_arm", "claw_finger_l", "claw_finger_r")]
POSES = {"home": (0.0, G.SPEC["home_gap"], False)}
for psi in G.LIFT_HARD:
    for gap in G.GAP_HARD:
        POSES[f"psi{psi:+.0f}_gap{gap:.0f}"] = (psi, gap, False)
POSES["feed_push"] = (0.0, G.SPEC["home_gap"], True)
feed_axis_origin = list(G.L2W(us, 0, ws_))
du = G.STROKE
feed_tr = [round(du * G.C12, 5), 0.0, round(du * G.S12, 5)]
# pushed: ball 2 rests on the slider top edge (u -134.2, w 21.5) at the front of the hopper: local (+1.8, +1.0)
BALL_UP = [round(1.8 * G.C12 - 1.0 * G.S12, 5), 0.0, round(1.8 * G.S12 + 1.0 * G.C12, 5)]
for pname, (psi, gap, push) in POSES.items():
    q = (G.SPEC["home_gap"] - gap) / 2       # +q closes: finger_l moves -y
    fl_ = [b for b, (l, g) in bodies.items() if l == "claw_finger_l"]
    fr_ = [b for b, (l, g) in bodies.items() if l == "claw_finger_r"]
    piv = (PX, 0, PZ)
    fwd, back = [], []
    if q:
        fwd += [{"command": "solid.move", "params": {"bodies": fl_, "translate": [0, -q, 0], "name": f"pose_{pname}_fl"}},
                {"command": "solid.move", "params": {"bodies": fr_, "translate": [0, q, 0], "name": f"pose_{pname}_fr"}},
                {"command": "solid.move", "params": {"bodies": PINSET, "axis": [1, 0, 0],
                                                     "angle": f"{math.degrees(q / G.R_PINION)} deg",
                                                     "origin": [0, 0, PZ], "name": f"pose_{pname}_pinion"}}]
        back = [{"command": "solid.move", "params": {"bodies": PINSET, "axis": [1, 0, 0],
                                                     "angle": f"{-math.degrees(q / G.R_PINION)} deg",
                                                     "origin": [0, 0, PZ], "name": f"unpose_{pname}_pinion"}},
                {"command": "solid.move", "params": {"bodies": fl_, "translate": [0, q, 0], "name": f"unpose_{pname}_fl"}},
                {"command": "solid.move", "params": {"bodies": fr_, "translate": [0, -q, 0], "name": f"unpose_{pname}_fr"}}]
    if psi:
        fwd.append({"command": "solid.move", "params": {"bodies": CLAW_BODIES, "axis": [0, -1, 0], "angle": f"{psi} deg",
                                                        "origin": list(piv), "name": f"pose_{pname}_lift"}})
        back.insert(0, {"command": "solid.move", "params": {"bodies": CLAW_BODIES, "axis": [0, -1, 0],
                                                            "angle": f"{-psi} deg", "origin": list(piv),
                                                            "name": f"unpose_{pname}_lift"}})
    if push:
        ang = G.horn_phi(G.FEED_REST) - G.horn_phi(G.FEED_PUSH)     # 90: phi decreases = right-handed about +y
        fwd += [{"command": "solid.move", "params": {"bodies": FEEDSET_T + ["chassis_ball_1"], "translate": feed_tr,
                                                     "name": "pose_feed_slider"}},
                {"command": "solid.move", "params": {"bodies": ["chassis_ball_2", "chassis_ball_3"],
                                                     "translate": BALL_UP, "name": "pose_feed_balls"}},
                {"command": "solid.move", "params": {"bodies": FEEDSET_R, "axis": [0, 1, 0], "angle": f"{ang} deg",
                                                     "origin": feed_axis_origin, "name": "pose_feed_horn"}}]
        back = [{"command": "solid.move", "params": {"bodies": FEEDSET_R, "axis": [0, 1, 0], "angle": f"{-ang} deg",
                                                     "origin": feed_axis_origin, "name": "unpose_feed_horn"}},
                {"command": "solid.move", "params": {"bodies": FEEDSET_T + ["chassis_ball_1"],
                                                     "translate": [-v for v in feed_tr], "name": "unpose_feed_slider"}},
                {"command": "solid.move", "params": {"bodies": ["chassis_ball_2", "chassis_ball_3"],
                                                     "translate": [-v for v in BALL_UP], "name": "unpose_feed_balls"}}]
    cmds = fwd + [{"command": "inspect.interference", "params": {"budget_s": 600}}] + back
    json.dump({"commands": cmds}, open(os.path.join(OUT, f"manual_pose_{pname}.json"), "w"))

os.makedirs(OUT, exist_ok=True)
for i, st in enumerate(stages):
    json.dump({"commands": st}, open(os.path.join(OUT, f"manual_build_{i + 1}.json"), "w"))
json.dump({"commands": exp}, open(os.path.join(OUT, "manual_export.json"), "w"))
json.dump({"groups": {g: [round(c / 255, 3) for c in v] for g, v in GROUPS.items()},
           "bodies": {n: {"link": l, "group": g} for n, (l, g) in bodies.items()},
           "links": {l: {g: b for g, b in gs.items()} for l, gs in links.items()},
           "expect_volume": expect, "printed": {k: {"body": v[0], "qty": v[1]} for k, v in PRINTED.items()},
           "purchased_mass_g": PURCHASED_MASS, "launcher_bodies": LAUNCHER,
           "feed": {"translate": FEEDSET_T, "rotate": FEEDSET_R}, "pinion_set": PINSET},
          open(os.path.join(OUT, "manual_bodies.json"), "w"), indent=1)

# fastener / hardware counts (from the CAD)
count = {}
for f in fasteners:
    key = (f["kind"], f["size"], f.get("head", ""))
    count.setdefault(key, {"qty": 0, "where": set()})
    count[key]["qty"] += 1
    count[key]["where"].add(f["where"])
rows = [dict(kind=k[0], size=k[1], head=k[2], qty=v["qty"], where=sorted(v["where"])) for k, v in sorted(count.items())]
os.makedirs(os.path.join(CAD, "fab"), exist_ok=True)
json.dump({"note": "counted by cad/tools/build_manual_bot.py from the CAD fasteners (buy ~20 % spare M3 screws/nuts)",
           "items": rows, "threaded_into": THREADED}, open(os.path.join(CAD, "fab", "fasteners.json"), "w"), indent=1)
# all stages in one batch (the reply is large: the MCP client saves it to a file)
json.dump({"commands": [c_ for st in stages for c_ in st]}, open(os.path.join(OUT, "manual_build_all.json"), "w"))
print(len(stages), "stages;", len(bodies), "bodies;", sum(len(s) for s in stages), "steps;",
      "plates:", {k: round(v.area() * G.T) for k, v in PLATES.items()})
for r in rows:
    print(f"  {r['qty']:3d} x {r['kind']:9s} {r['size']:44s} {r['head']}")
