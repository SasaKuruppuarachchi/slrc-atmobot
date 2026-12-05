"""Generate everything the AUTO bot (ATMoBOT, 2026 buildable revision) CAD is built from (pure python 3, no deps).

usage: python3 cad/tools/build_auto_bot.py OUT_DIR [REPO_CAD_DIR]
  OUT_DIR/auto_build_<n>.json   SolidCraft batches (run each with the MCP `batch {path}` tool, in order, in an empty
                                design)
  OUT_DIR/auto_export.json      save + per-link / per-colour / printed-part STL + STEP exports into OUT_DIR/auto_bot
  OUT_DIR/auto_bodies.json      body -> link, colour group; expected plate volumes; printed parts; purchased masses
  REPO_CAD_DIR (default cad/auto_bot) receives fab/dxf/*.dxf and fab/fasteners.json

Geometry: auto_geom.py (numbers, plate outlines, gear/rack profiles). Every laser-cut part and every gear/rack is
inserted into its SolidCraft sketch from the SAME DXF text that is written for the laser cutter, so the CAD and the
cut files cannot disagree. Bodies are named <link>_<part>; links: chassis, wheel_l, wheel_r, arm, finger_l, finger_r.
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import auto_geom as G  # noqa: E402
import fablib  # noqa: E402

OUT = sys.argv[1] if len(sys.argv) > 1 else "."
CAD = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(HERE), "auto_bot")
SC_DIR = os.path.join(OUT, "auto_bot")

GROUPS = {   # 0-255
    "acrylic": [200, 222, 232], "petg": [235, 110, 35], "tyre": [20, 20, 20], "steel": [150, 152, 158],
    "metal": [192, 194, 198], "brass": [181, 145, 66], "black": [24, 24, 26], "pcb_blue": [25, 75, 180],
    "pcb_green": [20, 110, 60], "red": [190, 28, 30], "shield": [30, 120, 75], "white": [240, 240, 236],
    "battery": [40, 60, 120], "nylon": [225, 222, 205],
}
bodies = {}        # body -> (link, group)
expect = {}        # body -> expected volume (laser-cut plates)
stages, cur = [], []
fasteners = []     # dicts: kind, size, head, where
PURCHASED_MASS = {}   # body -> grams (datasheet masses; the postprocess uses these instead of volume x density)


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


# ------------------------------------------------------------------ primitives (world frame)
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


def to_uv(axis, p):
    """World point -> sketch (u, v) for PLANE[axis] (the third coordinate is the plane offset)."""
    x, y, z = p
    return {"X": (y, z), "Y": (z, x), "Z": (x, y)}[axis]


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
GEARSET = []     # bodies that turn with the MG996R output (for the interference poses)


def screw(size, length, head, p, axis, where, link="chassis"):
    """Screw with its head underside at p, shank along axis ('+X', '-Z', ...)."""
    N_F[0] += 1
    sgn = -1 if axis.startswith("-") else 1
    ax = axis[-1]
    k = "XYZ".index(ax)
    name = f"{link}_screw_{N_F[0]}"
    d = {"M3": 3.0, "M2": 2.0, "M1.6": 1.6, "M5": 5.0}[size]
    hd, hh = HEAD[head]
    if size == "M2":
        hd, hh = (3.8, 1.3) if head != "set" else (0, 0)
    if size == "M1.6":
        hd, hh = 3.0, 1.0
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
    return name


def nut(size, p, axis, where, link="chassis", kind="hex"):
    """Nut centred at p (axis 'X'/'Y'/'Z')."""
    N_F[0] += 1
    name = f"{link}_nut_{N_F[0]}"
    ax = axis[-1]
    k = "XYZ".index(ax)
    t = {"M3": 2.4, "M2": 1.6, "M5": 5.0 if kind == "nyloc" else 4.0}[size]
    r = {"M3": 2.75, "M2": 2.0, "M5": 4.0}[size]     # across flats / 2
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


def mirror_y(p):
    return (p[0], -p[1], p[2])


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

# ================================================================== 2. drive: N20 motors, motor mounts, wheels
C = "chassis"
AZ = G.AX_Z
n20 = G.N20
gy0 = G.GEARFACE_Y - n20["gear_l"]           # 59
cy0 = gy0 - n20["can_l"]                     # 44
# --- left motor (the right one is a 180 deg copy about Z)
box(C, "metal", "chassis_motor_l_gearbox", (-5, 5, gy0, G.GEARFACE_Y, AZ - 6, AZ + 6), mass=6.0)
ring(C, "metal", "chassis_motor_l_boss", n20["boss_d"] / 2, 1.5, "Y", (0, 0, AZ), G.GEARFACE_Y, G.GEARFACE_Y + 0.5)
acyl(C, "metal", "chassis_motor_l_can", 6.0, "Y", (0, 0, AZ), cy0, gy0, mass=5.0)
box_op("chassis_motor_l_can", (5.0, 7.0, cy0 - 1, gy0 + 1, AZ - 7, AZ + 7), "cut", "n20_flat_a")
box_op("chassis_motor_l_can", (-7.0, -5.0, cy0 - 1, gy0 + 1, AZ - 7, AZ + 7), "cut", "n20_flat_b")
eb_w, eb_h, eb_t = n20["enc_board"]
eb_y1 = cy0 - n20["enc_gap"]                        # board front face 5 mm behind the can
acyl(C, "black", "chassis_motor_l_magnet", 3.0, "Y", (0, 0, AZ), eb_y1 + 1.0, cy0 - 1.0)
box(C, "pcb_green", "chassis_motor_l_encoder", (-eb_w / 2, eb_w / 2 - n20["enc_conn"][0], eb_y1 - eb_t, eb_y1,
                                                 AZ - eb_h / 2, AZ + eb_h / 2), mass=2.0)
box(C, "white", "chassis_motor_l_conn", (eb_w / 2 - n20["enc_conn"][0], eb_w / 2, eb_y1 - n20["enc_conn"][2], eb_y1,
                                         AZ - n20["enc_conn"][1] / 2, AZ + n20["enc_conn"][1] / 2))   # side 6-pin, plug along +x
# --- motor mount (PETG): block + flanges, pocket, shaft + M1.6 holes, 2 insert holes
MM = "chassis_motor_mount_l"
f0, f1 = G.MOUNT_FRONT
box(C, "petg", MM, (-G.MOUNT_HW, G.MOUNT_HW, G.MOUNT_Y0, f1, G.LZ1, G.MOUNT_TOP))
fl = G.MOUNT_FLANGE
box_op(MM, (-fl[0], fl[0], fl[1], fl[2], G.LZ1, fl[3]), "join", "mm_flange")
box_op(MM, (-G.POCKET[0] / 2, G.POCKET[0] / 2, G.MOUNT_Y0 - 1, f0, AZ - G.POCKET[1] / 2, AZ + G.POCKET[1] / 2),
       "cut", "mm_pocket")
acyl_op(MM, 2.5, "Y", (0, 0, AZ), f0 - 1, f1 + 1, "cut", "mm_shaft_hole")
for dz in (-n20["hole_pitch"] / 2, n20["hole_pitch"] / 2):
    acyl_op(MM, 0.9, "Y", (0, 0, AZ + dz), f0 - 1, f1 + 1, "cut", f"mm_m16_{dz}")
    acyl_op(MM, 1.7, "Y", (0, 0, AZ + dz), f1 - 1.2, f1 + 1, "cut", f"mm_m16cb_{dz}")
for k, (mx, my) in enumerate(G.MOUNT_SCREWS):
    acyl_op(MM, G.INSERT_HOLE / 2, "Z", (mx, my, 0), G.LZ1 - 1, fl[3] + 1, "cut", f"mm_insert{k}")
    screw("M3", 8, "button", (mx, my, G.LZ0), "+Z", "motor mount to lower deck (heat-set insert)")
    screw("M3", 8, "button", (mx, -my, G.LZ0), "+Z", "motor mount to lower deck (heat-set insert)")
hardware("insert", "M3x4 heat-set (OD 4.2)", 4, "motor mounts")
for dz in (-n20["hole_pitch"] / 2, n20["hole_pitch"] / 2):
    for s in (1, -1):
        screw("M1.6", 4, "pan", (0, s * (f1 - 1.2), AZ + dz), "-Y" if s > 0 else "+Y", "N20 gearbox face to motor mount")
move(["chassis_motor_l_gearbox", "chassis_motor_l_boss", "chassis_motor_l_can", "chassis_motor_l_magnet",
      "chassis_motor_l_encoder", "chassis_motor_l_conn", MM], "copy_motor_r", axis=(0, 0, 1), deg=180,
     origin=(0, 0, 0), copy=True,
     new_names=["chassis_motor_r_gearbox", "chassis_motor_r_boss", "chassis_motor_r_can", "chassis_motor_r_magnet",
                "chassis_motor_r_encoder", "chassis_motor_r_conn", "chassis_motor_mount_r"])
stage()

# --- wheel (left; the right wheel is a 180 deg copy about Z)
for s in (1, -1):
    W = "wheel_" + ("l" if s > 0 else "r")
    if s < 0:
        names = ["wheel_l_wheel", "wheel_l_shaft", "wheel_l_grub", "wheel_l_nut"] + [f"wheel_l_oring{k}" for k in range(4)]
        move(names, "copy_wheel_r", axis=(0, 0, 1), deg=180, origin=(0, 0, 0), copy=True, link="wheel_r",
             new_names=[n.replace("wheel_l", "wheel_r") for n in names])
        continue
    B = "wheel_l_wheel"
    acyl(W, "petg", B, G.RIM_LAND_R, "Y", (0, 0, AZ), G.W_Y0, G.W_Y1)
    acyl_op(B, G.CUP_R, "Y", (0, 0, AZ), G.W_Y0 - 1, G.WEB_Y0, "cut", "wh_cup")
    acyl_op(B, G.HUB_R, "Y", (0, 0, AZ), G.HUB_Y0, G.WEB_Y0 + 0.5, "join", "wh_hub")
    for k, yc in enumerate(G.GROOVES_Y):
        annulus_cut(B, "Y", (0, 0, AZ), G.GROOVE_R, G.RIM_LAND_R + 1, yc - G.GROOVE_W / 2, yc + G.GROOVE_W / 2,
                    f"wh_groove{k}")
    acyl_op(B, G.BORE_R, "Y", (0, 0, AZ), G.HUB_Y0 - 1, G.BORE_Y1, "cut", "wh_bore")
    box_op(B, (-2, 2, G.HUB_Y0, G.BORE_Y1, AZ + G.BORE_FLAT, AZ + 2.5), "join", "wh_dflat")
    acyl_op(B, 1.6, "Z", (0, G.GRUB_Y, 0), AZ + G.BORE_FLAT - 0.2, AZ + G.HUB_R + 1, "cut", "wh_grub")
    box_op(B, (-2.9, 2.9, G.HUB_Y0 - 1, G.GRUB_Y + 2.9, AZ + 3.3, AZ + 5.9), "cut", "wh_nuttrap")
    acyl_op(B, 1.75, "Z", (0, G.GRUB_Y, 0), AZ + G.CUP_R - 1, AZ + G.RIM_LAND_R + 1, "cut", "wh_access")
    for k, yc in enumerate(G.GROOVES_Y):
        torus(W, "tyre", f"wheel_l_oring{k}", G.WHEEL_R - G.O_RING["cs"] / 2, G.O_RING["cs"] / 2, (0, yc, AZ), "Y",
              mass=2.0)
    acyl(W, "steel", "wheel_l_shaft", 1.5, "Y", (0, 0, AZ), G.SHAFT_Y[0], G.SHAFT_Y[1])
    box_op("wheel_l_shaft", (-2, 2, G.SHAFT_Y[0] - 1, G.SHAFT_Y[1] + 1, AZ + 1.0, AZ + 2), "cut", "shaft_flat")
    acyl(W, "steel", "wheel_l_grub", 1.5, "Z", (0, G.GRUB_Y, 0), AZ + G.BORE_FLAT, AZ + G.BORE_FLAT + 6)
    acyl(W, "steel", "wheel_l_nut", 2.75, "Z", (0, G.GRUB_Y, 0), AZ + 3.4, AZ + 5.8)
    fasteners.append(dict(kind="screw", size="M3x6", head="set", where="wheel grub screw on the D flat"))
    fasteners.append(dict(kind="nut", size="M3", head="", where="wheel grub screw captive nut"))
fasteners.append(dict(kind="screw", size="M3x6", head="set", where="wheel grub screw on the D flat"))
fasteners.append(dict(kind="nut", size="M3", head="", where="wheel grub screw captive nut"))
hardware("o_ring", G.O_RING["name"], 8, "wheel tyres (4 per wheel)")
stage()

# ================================================================== 3. casters, battery, columns, front bracket, skid
cx, cyy = G.CX, G.CY
CP = "chassis_caster_cup_l"
acyl(C, "petg", CP, G.CUP_PLATE_R, "Z", (cx, cyy, 0), G.CUP_PLATE[0], G.CUP_PLATE[1])
acyl_op(CP, G.CUP_RING[1], "Z", (cx, cyy, 0), G.LZ1, G.CUP_PLATE[0] + 0.5, "join", "cup_ring")
for k, (a, r) in enumerate(G.CUP_EARS):
    ex, ey = cx + r * math.cos(math.radians(a)), cyy + r * math.sin(math.radians(a))
    acyl_op(CP, 4.5, "Z", (ex, ey, 0), G.LZ1, G.CUP_PLATE[1], "join", f"cup_ear{k}")
acyl_op(CP, G.CUP_RING[0], "Z", (cx, cyy, 0), G.LZ1 - 1, G.CUP_PLATE[0], "cut", "cup_inside")
box_op(CP, (cx - 30, G.CUP_CLIP_X, cyy - 30, cyy + 30, G.LZ1 - 1, G.CUP_PLATE[1] + 1), "cut", "cup_clip")
for k, (a, r) in enumerate(G.CUP_EARS):
    ex, ey = cx + r * math.cos(math.radians(a)), cyy + r * math.sin(math.radians(a))
    acyl_op(CP, G.INSERT_HOLE / 2, "Z", (ex, ey, 0), G.LZ1 - 1, G.CUP_PLATE[1] + 1, "cut", f"cup_insert{k}")
for k in range(3):
    a = math.radians(120 * k)
    hx, hy = cx + 7 * math.cos(a), cyy + 7 * math.sin(a)
    acyl_op(CP, G.INSERT_HOLE / 2, "Z", (hx, hy, 0), G.CUP_PLATE[0] - 1, G.CUP_PLATE[1] + 1, "cut", f"cup_hole{k}")
# caster (Pololu #2692 datum): base, cover, ball
acyl(C, "black", "chassis_caster_l_base", G.CASTER["base_d"] / 2, "Z", (cx, cyy, 0),
     G.CASTER_MOUNT_Z - G.CASTER["base_h"], G.CASTER_MOUNT_Z, mass=9.0)
acyl_op("chassis_caster_l_base", 15.5, "Z", (cx, cyy, 0), G.CASTER_MOUNT_Z - G.CASTER["base_h"] - 1,
        G.CASTER_MOUNT_Z - 2.5, "cut", "caster_base_inside")
for k in range(3):
    a = math.radians(120 * k)
    acyl_op("chassis_caster_l_base", G.CASTER["hole_d"] / 2, "Z", (cx + 7 * math.cos(a), cyy + 7 * math.sin(a), 0),
            G.CASTER_MOUNT_Z - 3, G.CASTER_MOUNT_Z + 1, "cut", f"caster_base_hole{k}")
acyl(C, "black", "chassis_caster_l_cover", 15.25, "Z", (cx, cyy, 0), 9.0, G.CASTER_MOUNT_Z - G.CASTER["base_h"])
acyl_op("chassis_caster_l_cover", 12.9, "Z", (cx, cyy, 0), 8.0, 21.0, "cut", "cover_bore")
sphere(C, "white", "chassis_caster_l_ball", G.CASTER["ball_d"] / 2, (cx, cyy, G.CASTER["ball_d"] / 2), mass=9.5)
cast_l = [CP, "chassis_caster_l_base", "chassis_caster_l_cover", "chassis_caster_l_ball"]
for k in range(3):
    a = math.radians(120 * k)
    hx, hy = cx + 7 * math.cos(a), cyy + 7 * math.sin(a)
    for s in (1, -1):
        screw("M3", 6, "button", (hx, s * hy, G.CASTER_MOUNT_Z - 2.5), "+Z",
              "caster to caster cup (from inside the caster base into heat-set inserts)")
for k, (a, r) in enumerate(G.CUP_EARS):
    ex, ey = cx + r * math.cos(math.radians(a)), cyy + r * math.sin(math.radians(a))
    for s in (1, -1):
        screw("M3", 8, "button", (ex, s * ey, G.LZ0), "+Z", "caster cup to lower deck (heat-set insert)")
hardware("insert", "M3x4 heat-set (OD 4.2)", 10, "caster cups (2 ears + 3 caster screws each)")
move(cast_l, "copy_caster_r", translate=(0, -2 * cyy, 0), copy=True,
     new_names=["chassis_caster_cup_r", "chassis_caster_r_base", "chassis_caster_r_cover", "chassis_caster_r_ball"])
# battery across the rear, on both caster cups; strap
lx, ly, lz = G.LIPO["size"]
bx0, bz0 = G.BATTERY["x0"], G.BATTERY["z0"]
box(C, "battery", "chassis_lipo_3s", (bx0, bx0 + lx, -ly / 2, ly / 2, bz0, bz0 + lz), mass=G.LIPO["mass"])
box(C, "red", "chassis_lipo_lead", (bx0 + lx, bx0 + lx + 14, 35, 41, bz0 + 8, bz0 + 16))   # XT60 on its lead
sx0, sx1, _ = G.STRAP_SLOT
box(C, "black", "chassis_strap", (G.DX0 - 1.2, sx0 + 1.5, -10, 10, bz0 - 1.0, bz0), mass=4.0)
box_op("chassis_strap", (sx0 + 0.5, sx0 + 1.5, -10, 10, bz0 - 1.0, G.UZ1 + 1.0), "join", "strap_front")
box_op("chassis_strap", (G.DX0 - 1.2, sx0 + 1.5, -10, 10, G.UZ1, G.UZ1 + 1.0), "join", "strap_top")
box_op("chassis_strap", (G.DX0 - 1.2, G.DX0 - 0.2, -10, 10, bz0 - 1.0, G.UZ1 + 1.0), "join", "strap_back")
hardware("strap", "hook-and-loop strap 20 mm x 300 mm", 1, "battery")
# rear columns (PETG) with through-bolts
for k, (qx, qy) in enumerate(G.COLUMNS):
    nm = f"chassis_column_{'l' if qy > 0 else 'r'}"
    ring(C, "petg", nm, G.COLUMN_R, 1.7, "Z", (qx, qy, 0), G.LZ1, G.UZ0)
    screw("M3", 50, "socket", (qx, qy, G.UZ1), "-Z", "rear column through-bolt")
    nut("M3", (qx, qy, G.LZ0 - 1.2), "Z", "rear column through-bolt")
# front bracket (PETG) under the lower deck: QTR-8RC on 2 legs, skid dome, slot for the front plate tongue
FB = "chassis_front_bracket"
b = G.BRACKET
box(C, "petg", FB, (b["x0"], b["x1"], -b["y"], b["y"], b["z0"], b["z1"]))
for s in (1, -1):
    acyl_op(FB, 3.0, "Z", (G.QTR_HOLE_X, s * G.QTR["hole_dy"], 0), G.QTR_Z[1], b["z0"] + 0.5, "join", f"fb_leg{s}")
    acyl_op(FB, 0.8, "Z", (G.QTR_HOLE_X, s * G.QTR["hole_dy"], 0), G.QTR_Z[1] - 1, b["z0"] + 3, "cut", f"fb_pilot{s}")
box_op(FB, (G.FRONT_X[0] - 0.5, G.FRONT_X[1] + 0.5, -b["y"] - 1, G.TONGUE[1] + 0.5, b["z0"] - 1, b["z1"] + 1), "cut",
       "fb_tongue_slot")
for k, (qx, qy) in enumerate(b["screws"]):
    acyl_op(FB, G.INSERT_HOLE / 2, "Z", (qx, qy, 0), b["z1"] - 5, b["z1"] + 1, "cut", f"fb_insert{k}")
    screw("M3", 8, "button", (qx, qy, G.LZ1), "-Z", "front bracket to lower deck (heat-set insert)")
acyl_op(FB, 1.7, "Z", (G.SKID_C[0], 0, 0), b["z0"] - 1, b["z1"] + 1, "cut", "fb_skid_hole")
fx_ = (G.FRONT_X[0] + G.FRONT_X[1]) / 2
pockets = [(fx_, f[1]) for f in G.front_plate_feats()[0] if f[0] == "tslot"]
pockets += G.buck_holes()
for k, (px_, py_) in enumerate(q for q in pockets if b["x0"] < q[0] < b["x1"] and abs(q[1]) < b["y"]):
    acyl_op(FB, 3.4, "Z", (px_, py_, 0), b["z1"] - 3.0, b["z1"] + 1, "cut", f"fb_pocket{k}")
ch_ = b["channel"]
box_op(FB, (ch_[0], ch_[1], ch_[2], ch_[3], b["z0"] - 1, ch_[4]), "cut", "fb_cable_channel")   # QTR cable to the deck window
sp_ = b["sharp_pocket"]
box_op(FB, (sp_[0], sp_[1], sp_[2], sp_[3], sp_[4], b["z1"] + 1), "cut", "fb_sharp_pocket")
bu = G.BUMPER
box_op(FB, (bu["x0"], bu["x1"], -bu["y"], bu["y"], bu["z0"], b["z0"] + 0.5), "join", "fb_bumper")
hardware("insert", "M3x4 heat-set (OD 4.2)", len(b["screws"]), "front bracket")
SK = "chassis_skid"
sphere(C, "petg", SK, G.SPEC["skid_d"] / 2, G.SKID_C)
box_op(SK, (G.SKID_C[0] - 12, G.SKID_C[0] + 12, -12, 12, G.SKID_TOP, G.SKID_TOP + 12), "cut", "skid_trim")
acyl_op(SK, G.INSERT_HOLE / 2, "Z", (G.SKID_C[0], 0, 0), G.SKID_TOP - 4.5, G.SKID_TOP + 1, "cut", "skid_insert")
_deck_over_skid = not (G.SKID_C[0] >= G.FRONT_NOTCH[0] and G.FRONT_NOTCH[1] <= 0.0 <= G.FRONT_NOTCH[2])
if _deck_over_skid:
    screw("M3", 14, "button", (G.SKID_C[0], 0, G.LZ1), "-Z", "skid dome through deck + bracket (heat-set insert)")
else:     # under the lower-deck front notch: from the bracket top
    screw("M3", 10, "button", (G.SKID_C[0], 0, G.LZ0), "-Z", "skid dome through the bracket (heat-set insert)")
hardware("insert", "M3x4 heat-set (OD 4.2)", 1, "skid dome")
# QTR-8RC
qx0, qx1 = G.QTR_BOARD_X
box(C, "red", "chassis_qtr_board", (qx0, qx1, -37.5, 37.5, G.QTR_Z[0], G.QTR_Z[1]), mass=G.QTR["mass"])
for s_ in (1, -1):
    acyl_op("chassis_qtr_board", G.QTR["hole_d"] / 2, "Z", (G.QTR_HOLE_X, s_ * G.QTR["hole_dy"], 0), G.QTR_Z[0] - 1, G.QTR_Z[1] + 1,
            "cut", f"qtr_hole{s_}")
sx_, sy_, sz_ = G.QTR["sensor"]
for k in range(8):
    yk = (k - 3.5) * G.SPEC["qtr_pitch"]
    box(C, "black", f"chassis_qtr_sensor_{k}", (G.SPEC["qtr_x"] - sx_ / 2, G.SPEC["qtr_x"] + sx_ / 2, yk - sy_ / 2,
                                                yk + sy_ / 2, G.SPEC["qtr_face_z"], G.QTR_Z[0]))
box(C, "black", "chassis_qtr_header", (qx0 + 0.5, qx0 + 3.0, -14, 14, G.QTR_Z[1], G.QTR_Z[1] + 2.5))   # right-angle
for s in (1, -1):
    screw("M2", 8, "pan", (G.QTR_HOLE_X, s * G.QTR["hole_dy"], G.QTR_Z[0]), "+Z", "QTR-8RC to bracket legs (self-tap)")
stage()

# ================================================================== 4. front plate sensors, side walls' screws, bucks
# HC-SR04 on 4 x 5 mm spacers in front of the plate
ux0 = G.US_BOARD_X
bw, bh, bt = G.HCSR04["board"]
box(C, "pcb_blue", "chassis_us_board", (ux0, ux0 + bt, -bw / 2, bw / 2, G.SPEC["us_z"] - bh / 2, G.SPEC["us_z"] + bh / 2),
    mass=G.HCSR04["mass"])
for k, sy in enumerate((1, -1)):
    acyl(C, "metal", f"chassis_us_can{k}", G.HCSR04["can_d"] / 2, "X", (0, sy * G.SPEC["us_tx_y"], G.SPEC["us_z"]),
         ux0 + bt, G.SPEC["us_face_x"])
box(C, "metal", "chassis_us_xtal", (ux0 - 3.5, ux0, -5.5, 5.5, G.SPEC["us_z"] + 4, G.SPEC["us_z"] + 8))
box(C, "black", "chassis_us_header", (ux0, ux0 + 2.5, -5.1, 5.1, G.SPEC["us_z"] - bh / 2 - 5.5, G.SPEC["us_z"] - bh / 2))
hy, hz = G.HCSR04["holes"][0]
for su in (1, -1):
    for sv in (1, -1):
        y_, z_ = su * hy, G.SPEC["us_z"] + sv * hz
        acyl_op("chassis_us_board", G.HCSR04["hole_d"] / 2, "X", (0, y_, z_), ux0 - 1, ux0 + bt + 1, "cut", f"us_hole{su}{sv}")
        ring(C, "nylon", f"chassis_us_spacer_{'l' if su > 0 else 'r'}{'t' if sv > 0 else 'b'}", 2.0, 1.1, "X", (0, y_, z_),
             G.FRONT_X[1], ux0)
        screw("M2", 16, "pan", (ux0 + bt, y_, z_), "-X", "HC-SR04 to front plate (5 mm spacer)")
        nut("M2", (G.FRONT_X[0] - 0.8, y_, z_), "X", "HC-SR04 to front plate")
hardware("spacer", "M2 nylon spacer 5 mm (OD 4)", 4, "HC-SR04")
# Sharp GP2Y0A41SK0F: flange at the back, 2 x M3 on 5 mm spacers
sb, sf = G.SHARP["body"], G.SHARP["flange"]
shy, shz = G.SHARP_Y, G.SHARP_Z
box(C, "black", "chassis_sharp_body", (G.SPEC["sharp_face_x"] - sb[0], G.SPEC["sharp_face_x"], shy - sb[1] / 2,
                                       shy + sb[1] / 2, shz - sb[2] / 2, shz + sb[2] / 2), mass=G.SHARP["mass"])
fr_ = sf[2] / 2                                     # flange 44.5 long with rounded ends (r = half its height)
fx0_ = G.SPEC["sharp_face_x"] - sb[0]
box_op("chassis_sharp_body", (fx0_, fx0_ + sf[0], shy - sf[1] / 2 + fr_, shy + sf[1] / 2 - fr_, shz - fr_, shz + fr_), "join",
       "sharp_flange")
for e_ in (-1, 1):
    acyl_op("chassis_sharp_body", fr_, "X", (0, shy + e_ * (sf[1] / 2 - fr_), shz), fx0_, fx0_ + sf[0], "join",
            f"sharp_flange_end{e_}")
for q in G.SHARP_HOLES:
    cyl_op("chassis_sharp_body", 1.6, (G.SPEC["sharp_face_x"] - sb[0] - 1, q[0], q[1]), sf[0] + 2, "X", "cut",
           f"sharp_hole{q[0]}")
for k, q in enumerate(G.SHARP_HOLES):
    ring(C, "nylon", f"chassis_sharp_spacer{k}", 3.5, 1.7, "X", (0, q[0], q[1]), G.FRONT_X[1], ux0)
    screw("M3", 16, "button", (ux0 + sf[0], q[0], q[1]), "-X", "Sharp to front plate (5 mm spacer)")
    nut("M3", (G.FRONT_X[0] - 1.2, q[0], q[1]), "X", "Sharp to front plate")
hardware("spacer", "M3 nylon spacer 5 mm (OD 7)", 2, "Sharp GP2Y0A41SK0F")
# LM2596 bucks on 3 mm spacers (5 V logic left, 6 V servos right)
for k, (bxc, byc) in enumerate(G.BUCKS):
    nm = "chassis_buck_" + ("5v" if byc > 0 else "6v")
    zb = G.LZ1 + 3.0
    bc = (bxc, byc)

    def BX(u0, u1, v0, v1, z0, z1):       # board-frame box -> world extents
        (xa, ya), (xb, yb) = G.buck_xy(bc, u0, v0), G.buck_xy(bc, u1, v1)
        return (min(xa, xb), max(xa, xb), min(ya, yb), max(ya, yb), z0, z1)
    box(C, "pcb_blue", nm, BX(-21.5, 21.5, -10.5, 10.5, zb, zb + 1.6), mass=G.LM2596["mass"])
    box(C, "black", nm + "_inductor", BX(-8, 4, -6, 6, zb + 1.6, zb + 8.6))
    cx_, cy_ = G.buck_xy(bc, -14, 4)
    acyl(C, "black", nm + "_cap", 4.0, "Z", (cx_, cy_, 0), zb + 1.6, zb + 11.6)
    box(C, "pcb_blue", nm + "_trim", BX(9, 13.5, -8, -3, zb + 1.6, zb + 11.6))
    for sx, (px, py) in zip((1, -1), [G.buck_xy(bc, s_ * G.LM2596["holes"][0], s_ * G.LM2596["holes"][1])
                                      for s_ in (1, -1)]):
        acyl_op(nm, 1.6, "Z", (px, py, 0), zb - 1, zb + 3, "cut", f"{nm}_hole{sx}")
        ring(C, "nylon", f"{nm}_spacer{sx}", 3.5, 1.7, "Z", (px, py, 0), G.LZ1, zb)
        screw("M3", 10, "button", (px, py, G.LZ0), "+Z", "LM2596 module (3 mm spacer, from below)")
        nut("M3", (px, py, zb + 1.6 + 1.2), "Z", "LM2596 module")
hardware("spacer", "M3 nylon spacer 3 mm (OD 7)", 4, "LM2596 modules")
stage()

# ================================================================== 5. top deck: Mega + shield, TB6612, switch, joint screws
zt = G.UZ1
zm = zt + G.MEGA_STANDOFF
mx1, my0 = G.MEGA_X1, G.MEGA_Y0
box(C, "pcb_blue", "chassis_mega", (mx1 - 53.3, mx1, my0, my0 + 101.6, zm, zm + 1.6), mass=37.0)
box(C, "metal", "chassis_mega_usb", (mx1 - 38.1 - 6, mx1 - 38.1 + 6, my0 - 6.35, my0 + 9.65, zm + 1.6, zm + 12.5))
box(C, "black", "chassis_mega_jack", (mx1 - 7.6 - 4.5, mx1 - 7.6 + 4.5, my0 - 1.8, my0 + 10.5, zm + 1.6, zm + 12.5))
box(C, "black", "chassis_mega_hdr_a", (mx1 - 51.5 - 1.25, mx1 - 51.5 + 1.25, my0 + 27, my0 + 86, zm + 1.6, zm + 10.1))
box(C, "black", "chassis_mega_hdr_b", (mx1 - 2.5 - 1.25, mx1 - 2.5 + 1.25, my0 + 27, my0 + 92, zm + 1.6, zm + 10.1))
box(C, "black", "chassis_mega_hdr_c", (mx1 - 49, mx1 - 6, my0 + 94, my0 + 99, zm + 1.6, zm + 10.1))
box(C, "black", "chassis_mega_mcu", (mx1 - 33, mx1 - 19, my0 + 60, my0 + 74, zm + 1.6, zm + 2.8))
zs = zm + 1.6 + 11.0           # shield on the stacking headers, clear of the USB-B socket
box(C, "shield", "chassis_shield", (mx1 - 53.3, mx1, my0 + 2, my0 + 101.6, zs, zs + 1.6), mass=20.0)
acyl(C, "black", "chassis_shield_buzzer", 6.0, "Z", (mx1 - 15, my0 + 80, 0), zs + 1.6, zs + 11.1)
box(C, "black", "chassis_shield_hdr_1", (mx1 - 45, mx1 - 40, my0 + 20, my0 + 50, zs + 1.6, zs + 10.1))
box(C, "black", "chassis_shield_hdr_2", (mx1 - 30, mx1 - 25, my0 + 30, my0 + 60, zs + 1.6, zs + 10.1))
for k, (hx, hy) in enumerate(G.mega_holes()):
    ring(C, "brass", f"chassis_mega_standoff{k}", 2.75, 1.5, "Z", (hx, hy, 0), zt, zm)
    acyl_op("chassis_mega", 1.6, "Z", (hx, hy, 0), zm - 1, zm + 3, "cut", f"mega_hole{k}")
    screw("M3", 6, "button", (hx, hy, G.UZ0), "+Z", "Mega standoff (below the top deck)")
    screw("M3", 6, "button", (hx, hy, zm + 1.6), "-Z", "Mega to standoff")
hardware("standoff", "M3 x 6 mm F-F brass hex standoff", 4, "Arduino Mega")
# TB6612FNG breakout on foam tape
tx0, tx1, ty0, ty1 = G.TB_XY
box(C, "white", "chassis_tb_tape", (tx0, tx1, ty0, ty1, zt, zt + 1.0))
box(C, "red", "chassis_tb6612", (tx0, tx1, ty0, ty1, zt + 1.0, zt + 2.6), mass=G.TB6612["mass"])
box(C, "black", "chassis_tb6612_chip", (tx0 + 4, tx1 - 4, ty0 + 6, ty1 - 6, zt + 2.6, zt + 3.6))
for k, xx in enumerate((tx0 + 1.27, tx1 - 1.27)):
    box(C, "black", f"chassis_tb6612_hdr{k}", (xx - 1.27, xx + 1.27, ty0 + 0.0, ty1 - 0.0, zt + 2.6, zt + 11.1))
hardware("tape", "double-sided foam tape 20 x 20 mm", 1, "TB6612FNG breakout")
# rocker switch (KCD1 13 x 19.2 cut-out)
swx, swy = G.SWITCH
cw, ch = G.KCD1["cutout"]
box(C, "black", "chassis_switch_bezel", (swx - 1, swx + cw + 1, swy - 0.9, swy + ch + 0.9, zt, zt + 2), mass=3.0)
box(C, "red", "chassis_switch_rocker", (swx + 2, swx + cw - 2, swy + 2, swy + ch - 2, zt + 2, zt + 5))
box(C, "black", "chassis_switch_body", (swx + 0.2, swx + cw - 0.2, swy + 0.1, swy + ch - 0.1, zt - 18, zt))
# plate T-slot joints (screw + nut in each T-slot)
bottom, top = G.front_plate_feats()
fx = (G.FRONT_X[0] + G.FRONT_X[1]) / 2
for f in bottom:
    if f[0] == "tslot":
        screw("M3", 12, "button", (fx, f[1], G.LZ0), "+Z", "front plate to lower deck (T-slot, from below)")
        nut("M3", (fx, f[1], G.LZ1 + G.TS_NUT), "Z", "front plate to lower deck (T-slot)")
for f in top:
    if f[0] == "tslot":
        screw("M3", 12, "button", (fx, f[1], G.UZ1), "-Z", "front plate to upper deck (T-slot)")
        nut("M3", (fx, f[1], G.UZ0 - G.TS_NUT), "Z", "front plate to upper deck (T-slot)")
for s in (1, -1):
    yc = s * (G.SIDE_WALL_Y[0] + G.SIDE_WALL_Y[1]) / 2
    for f in G.SIDE_FEATS:
        if f[0] == "tslot":
            screw("M3", 12, "button", (f[1], yc, G.LZ0), "+Z", "side wall to lower deck (T-slot, from below)")
            nut("M3", (f[1], yc, G.LZ1 + G.TS_NUT), "Z", "side wall to lower deck (T-slot)")
            screw("M3", 12, "button", (f[1], yc, G.UZ1), "-Z", "side wall to upper deck (T-slot)")
            nut("M3", (f[1], yc, G.UZ0 - G.TS_NUT), "Z", "side wall to upper deck (T-slot)")
for feats, ys in ((G.SH_L_FEATS, G.SH_L_Y), (G.SH_R_FEATS, G.SH_R_Y)):
    yc = (ys[0] + ys[1]) / 2
    for f in feats:
        if f[0] == "tslot":
            screw("M3", 12, "button", (f[1], yc, G.UZ0), "+Z", "shoulder plate to upper deck (T-slot, from below)")
            nut("M3", (f[1], yc, G.UZ1 + G.TS_NUT), "Z", "shoulder plate to upper deck (T-slot)")
stage()

# ================================================================== 6. shoulder: MG996R, gear, axle, bearings, sleeves
mg = G.MG996R
sx0, sx1 = G.SERVO_CASE_X
sy0, sy1 = G.SERVO_CASE_Y
hz = mg["case"][1] / 2
sgx = G.SERVO_GEAR["centre"][0]
box(C, "black", "chassis_mg996r", (sx0, sx1, sy0, sy1, G.PZ - hz, G.PZ + hz), mass=mg["mass"])
xc = (sx0 + sx1) / 2
fy0 = sy0 + mg["flange_z0"]
box_op("chassis_mg996r", (xc - mg["flange_l"] / 2, xc + mg["flange_l"] / 2, fy0, fy0 + mg["flange_t"],
                          G.PZ - hz, G.PZ + hz), "join", "mg996r_flange")
acyl(C, "black", "chassis_mg996r_boss", mg["boss_d"] / 2, "Y", (sgx, 0, G.PZ), sy1, sy1 + 3.4)
acyl(C, "metal", "chassis_mg996r_spline", mg["spline_d"] / 2, "Y", (sgx, 0, G.PZ), sy1 + 3.4, sy0 + mg["top"])
for sxx in (1, -1):
    for szz in (1, -1):
        p = (xc + sxx * mg["hole_dx"] / 2, fy0, G.PZ + szz * mg["hole_dz"] / 2)
        cyl_op("chassis_mg996r", 2.2, (p[0], fy0 - 1, p[2]), mg["flange_t"] + 2, "Y", "cut", f"mgflange{sxx}{szz}")
        screw("M3", 12, "button", p, "+Y", "MG996R flange to right shoulder plate")
        nut("M3", (p[0], G.SH_R_Y[1] + 1.2, p[2]), "Y", "MG996R flange to right shoulder plate")
# metal disc horn + PETG gear (24 T) with a 2 mm boss; 4 x M3 into the horn
ring(C, "metal", "chassis_horn_hub", 4.5, 3.0, "Y", (sgx, 0, G.PZ), sy0 + mg["top"] - 2.5, G.HORN_Y[0])
ring(C, "metal", "chassis_horn", mg["horn_d"] / 2, 3.25, "Y", (sgx, 0, G.PZ), G.HORN_Y[0], G.HORN_Y[1])
GR = "chassis_servo_gear"
profile(C, "petg", GR, G.servo_gear_profile(), "Y", G.GEAR_Y[0], G.GEAR_Y[1] - G.GEAR_Y[0])
acyl_op(GR, 9.5, "Y", (sgx, 0, G.PZ), G.GEAR_BOSS_Y[0], G.GEAR_BOSS_Y[1] + 0.5, "join", "gear_boss")
acyl_op(GR, 3.25, "Y", (sgx, 0, G.PZ), G.GEAR_BOSS_Y[0] - 1, G.GEAR_Y[1] + 1, "cut", "gear_centre")
for k in range(4):
    a = math.radians(45 + 90 * k)
    hx, hz_ = sgx + 7 * math.cos(a), G.PZ + 7 * math.sin(a)
    acyl_op(GR, 1.7, "Y", (hx, 0, hz_), G.GEAR_BOSS_Y[0] - 1, G.GEAR_Y[1] + 1, "cut", f"gear_hole{k}")
    acyl_op("chassis_horn", 1.5, "Y", (hx, 0, hz_), G.HORN_Y[0] - 1, G.HORN_Y[1] + 1, "cut", f"horn_hole{k}")
    GEARSET.append(screw("M3", 12, "button", (hx, G.GEAR_Y[1], hz_), "-Y",
                         "servo gear to MG996R metal disc horn (tapped M3)"))
GEARSET.append(screw("M3", 8, "pan", (sgx, G.HORN_Y[1], G.PZ), "-Y", "MG996R horn screw (supplied)"))
GEARSET += ["chassis_servo_gear", "chassis_horn", "chassis_horn_hub", "chassis_mg996r_spline"]
# M5 axle (stationary) clamped to both shoulder plates, 2 sleeves to the 625ZZ inner races
washer("M5", (G.PX, G.SH_R_Y[0] - 0.5, G.PZ), "Y", "M5 axle")
screw("M5", 75, "hex", (G.PX, G.SH_R_Y[0] - 1.0, G.PZ), "+Y", "shoulder axle M5 x 75 DIN 931 (bearings on the plain shank)")
washer("M5", (G.PX, G.SH_L_Y[1] + 0.5, G.PZ), "Y", "M5 axle")
nut("M5", (G.PX, G.SH_L_Y[1] + 3.5, G.PZ), "Y", "M5 axle", kind="nyloc")
ring(C, "petg", "chassis_sleeve_r", 3.5, 2.6, "Y", (G.PX, 0, G.PZ), G.SH_R_Y[1], G.BEARING_Y[0][0])
ring(C, "petg", "chassis_sleeve_l", 3.5, 2.6, "Y", (G.PX, 0, G.PZ), G.BEARING_Y[1][1], G.SH_L_Y[0])
stage()

# ================================================================== 7. arm: hub + sector, bearings, drive bolts, stop pin
A = "arm"
HB = "arm_hub"
profile(A, "petg", HB, G.sector_profile(), "Y", G.GEAR_Y[0], G.GEAR_Y[1] - G.GEAR_Y[0])
acyl_op(HB, G.HUB_R, "Y", (G.PX, 0, G.PZ), G.HUB_Y[0] - 0.5, G.HUB_Y[1], "join", "hub_body")
acyl_op(HB, 3.0, "Y", (G.PX, 0, G.PZ), G.GEAR_Y[0] - 1, G.HUB_Y[1] + 1, "cut", "hub_bore")
for k, (y0, y1) in enumerate(G.BEARING_Y):
    acyl_op(HB, G.BEARING["od"] / 2, "Y", (G.PX, 0, G.PZ), y0 - (1 if k == 0 else 0), y1 + (1 if k == 1 else 0), "cut",
            f"hub_bearing{k}")
    ring(A, "steel", f"arm_bearing{k}", G.BEARING["od"] / 2, G.BEARING["id"] / 2, "Y", (G.PX, 0, G.PZ), y0, y1, mass=4.5)
for dz in (G.DRIVE_R, -G.DRIVE_R):
    acyl_op(HB, 1.7, "Y", (G.PX, 0, G.PZ + dz), G.GEAR_Y[0] - 1, G.HUB_Y[1] + 1, "cut", f"hub_drive{dz}")
# drive bolts: top one carries the stop pin (round M3 F-F standoff dia 5 in the shoulder-plate slot)
ay0, ay1 = G.ARM_PLATE_Y
screw("M3", 50, "socket", (G.PX, -ay1, G.PZ + G.DRIVE_R), "+Y", "arm drive bolt + hard-stop pin", link=A)
nut("M3", (G.PX, ay1 + 1.2, G.PZ + G.DRIVE_R), "Y", "arm drive bolt", link=A)
ring(A, "petg", "arm_stop_sleeve", 2.5, 1.3, "Y", (G.PX, 0, G.PZ + G.DRIVE_R), ay1 + 2.4, ay1 + 8.4)   # bore 2.6 printed
screw("M3", 45, "socket", (G.PX, -ay1, G.PZ - G.DRIVE_R), "+Y", "arm drive bolt", link=A)
nut("M3", (G.PX, ay1 + 1.2, G.PZ - G.DRIVE_R), "Y", "arm drive bolt", link=A)
stage()

# ================================================================== 8. gripper head, MG90S, pinion, rods
HD = "arm_head"
hx0, hx1 = G.HEAD_X0, G.HEAD_X1
hz0, hz1 = G.HEAD_Z
bp1 = hx0 + 4.0
tz0, tz1 = G.TUBE_Z
box(A, "petg", HD, (hx0, bp1, -G.HEAD_STRIP, G.HEAD_STRIP, hz0, hz1))                       # servo mounting strip
box_op(HD, (bp1 - 0.5, G.WINDOW_BOX_X0 + 0.5, -G.HEAD_STRIP, G.HEAD_STRIP, tz0, tz1), "join", "head_tube")
box_op(HD, (G.WINDOW_BOX_X0, hx1, -G.CHEEK_IN - 0.5, G.CHEEK_IN + 0.5, tz0, tz1), "join", "head_window_box")
for s in (1, -1):
    box_op(HD, (G.CARRIAGE_X[0], hx1, min(s * G.CHEEK_IN, s * G.CENTRE_HALF), max(s * G.CHEEK_IN, s * G.CENTRE_HALF),
                hz0, hz1), "join", f"head_cheek{s}")
    box_op(HD, (G.LUG_X0, hx0 + 0.5, min(s * G.LUG_Y[0], s * G.LUG_Y[1]), max(s * G.LUG_Y[0], s * G.LUG_Y[1]),
                hz0, G.PZ + G.ARM_BAR), "join", f"head_lug{s}")
m9 = G.MG90S
m9x0 = G.MG90S_BOTTOM_X
case_z0 = G.PZ - m9["shaft_from_end"]
case_z1 = case_z0 + m9["case"][0]
box_op(HD, (hx0 - 1, m9x0 + m9["case"][2], -m9["case"][1] / 2 - 0.3, m9["case"][1] / 2 + 0.3, case_z0 - 0.3,
            case_z1 + 0.3), "cut", "head_servo_window")
zc9 = (case_z0 + case_z1) / 2
for dz in (-m9["hole_dx"] / 2, m9["hole_dx"] / 2):
    acyl_op(HD, 0.8, "X", (0, 0, zc9 + dz), hx0 - 1, 198.0 + G.S, "cut", f"head_servo_pilot{dz}")
acyl_op(HD, 10.5, "X", (0, 0, G.PZ), bp1 - 0.6, G.RACK_WINDOW[0] + 0.05, "cut", "head_pinion_cavity")
rw = G.RACK_WINDOW
box_op(HD, (rw[0], rw[1], -G.CENTRE_HALF - 1, G.CENTRE_HALF + 1, rw[2], rw[3]), "cut", "head_rack_window")
acyl_op(HD, 3.0, "X", (0, 0, G.PZ), rw[1] - 0.5, hx1 + 1, "cut", "head_access")
for s in (1, -1):
    for zr in G.ROD_Z:
        acyl_op(HD, 1.95, "Y", (G.ROD_X, 0, zr), min(s * (G.CHEEK_IN - 0.5), s * (G.CENTRE_HALF + 0.5)),
                max(s * (G.CHEEK_IN - 0.5), s * (G.CENTRE_HALF + 0.5)), "cut", f"head_rod_c{s}{zr}")
    for xx in G.LUG_SCREWS_X:
        acyl_op(HD, G.INSERT_HOLE / 2, "Y", (xx, 0, G.PZ), min(s * 12.0, s * (G.LUG_Y[1] + 0.5)),
                max(s * 12.0, s * (G.LUG_Y[1] + 0.5)), "cut", f"head_lug_insert{s}{xx}")
        screw("M3", 8, "button", (xx, s * ay1, G.PZ), "-Y" if s > 0 else "+Y", "arm plate to gripper head (insert)",
              link=A)
hardware("insert", "M3x4 heat-set (OD 4.2)", 4, "gripper head lugs")
# rod end blocks (PETG, pressed + glued on the rod ends: opening stop at gap 152)
for s in (1, -1):
    EB = f"arm_rod_end_{'l' if s > 0 else 'r'}"
    e0, e1 = G.END_BLOCK
    box(A, "petg", EB, (G.END_X[0], G.END_X[1], min(s * e0, s * e1), max(s * e0, s * e1), hz0, hz1))
    for zr in G.ROD_Z:
        acyl_op(EB, 1.95, "Y", (G.ROD_X, 0, zr), min(s * (e0 - 0.5), s * (e1 + 0.5)), max(s * (e0 - 0.5), s * (e1 + 0.5)),
                "cut", f"{EB}_hole{zr}")
    for zr in G.ROD_Z:
        acyl(A, "steel", f"arm_rod_{'l' if s > 0 else 'r'}{int(zr)}", G.ROD_D / 2, "Y", (G.ROD_X, 0, zr),
             min(s * G.CHEEK_IN, s * e1), max(s * G.CHEEK_IN, s * e1))
hardware("rod", f"dia 4 x {G.END_BLOCK[1] - G.CHEEK_IN:.0f} mm steel rod (h6 linear shaft or silver steel)", 4,
         "gripper guides")
# MG90S
box(A, "black", "arm_mg90s", (m9x0, m9x0 + m9["case"][2], -m9["case"][1] / 2, m9["case"][1] / 2, case_z0, case_z1),
    mass=m9["mass"])
box_op("arm_mg90s", (m9x0 + m9["flange_z0"], m9x0 + m9["flange_z0"] + m9["flange_t"],
                    -m9["case"][1] / 2, m9["case"][1] / 2, zc9 - m9["flange_l"] / 2, zc9 + m9["flange_l"] / 2),
       "join", "mg90s_flange")
for dz in (-m9["hole_dx"] / 2, m9["hole_dx"] / 2):
    acyl_op("arm_mg90s", 1.1, "X", (0, 0, zc9 + dz), m9x0 + m9["flange_z0"] - 1, m9x0 + m9["flange_z0"] + 4, "cut",
            f"mg90s_hole{dz}")
acyl(A, "black", "arm_mg90s_boss", m9["boss_d"] / 2 - 0.4, "X", (0, 0, G.PZ), m9x0 + m9["case"][2],
     m9x0 + m9["case"][2] + m9["boss_h"])
acyl(A, "metal", "arm_mg90s_spline", m9["spline_d"] / 2, "X", (0, 0, G.PZ), m9x0 + m9["case"][2] + m9["boss_h"],
     m9x0 + m9["top"])
for dz in (-m9["hole_dx"] / 2, m9["hole_dx"] / 2):
    screw("M2", 8, "pan", (m9x0 + m9["flange_z0"], 0, zc9 + dz), "+X", "MG90S to gripper head (self-tap, supplied)",
          link=A)
# pinion (16 T) + trimmed horn hub in its pocket + horn screw
PN = "arm_pinion"
profile(A, "petg", PN, G.pinion_profile(), "X", G.PIN_X0, G.PIN_X1 - G.PIN_X0)
acyl_op(PN, 9.5, "X", (0, 0, G.PZ), 198.5 + G.S, G.PIN_X0 + 0.1, "join", "pinion_hub")
acyl_op(PN, 3.7, "X", (0, 0, G.PZ), 198.0 + G.S, 202.5 + G.S, "cut", "pinion_horn_pocket")
box_op(PN, (198.0 + G.S, 202.5 + G.S, -2.2, 2.2, G.PZ, G.PZ + 8.0), "cut", "pinion_horn_arm")
acyl_op(PN, 1.2, "X", (0, 0, G.PZ), 198.0 + G.S, G.PIN_X1 + 1, "cut", "pinion_screw")
acyl_op(PN, 2.25, "X", (0, 0, G.PZ), G.PIN_X1 - 2.0, G.PIN_X1 + 1, "cut", "pinion_cbore")
ring(A, "white", "arm_horn_stub", 3.5, 2.4, "X", (0, 0, G.PZ), 198.4 + G.S, 202.4 + G.S)
box(A, "white", "arm_horn_stub_arm", (198.6 + G.S, 200.2 + G.S, -2.0, 2.0, G.PZ + 3.5, G.PZ + 7.5))
PINSET = [screw("M2", 8, "pan", (G.PIN_X1 - 2.0, 0, G.PZ), "-X", "MG90S horn screw through the pinion (supplied)",
                link=A), "arm_pinion", "arm_horn_stub", "arm_horn_stub_arm", "arm_mg90s_spline"]
stage()

# ================================================================== 9. fingers (carriage + pad, rack), right = 180 deg copy
FL = "finger_l"
hg = G.SPEC["home_gap"] / 2
ci, co = hg - G.CARRIAGE_IN, hg + G.CARRIAGE_OUT
FB_ = "finger_l_finger"
box(FL, "petg", FB_, (G.CARRIAGE_X[0], G.CARRIAGE_X[1], ci, co, hz0, hz1))
box_op(FB_, (G.CARRIAGE_X[1] - 0.5, G.PAD_X[1], hg, hg + G.SPEC["pad"][2], G.PAD_Z[0], G.PAD_Z[1]), "join", "finger_pad")
for zr in G.ROD_Z:
    acyl_op(FB_, 2.15, "Y", (G.ROD_X, 0, zr), ci - 1, co + 1, "cut", f"finger_bore{zr}")
rz = G.rack_pitch_z(1)
box_op(FB_, (G.RACK_X[0] - 0.15, G.CARRIAGE_X[1] + 1, ci - 1, ci + G.RACK_POCKET, rz - G.RACK_ADDENDUM - 0.15,
             rz + 1.25 + 4.0 + 0.15), "cut", "finger_rack_pocket")
pin_y = ci + G.RACK_POCKET / 2
acyl_op(FB_, 1.1, "Z", ((G.RACK_X[0] + G.RACK_X[1]) / 2, pin_y, 0), rz, hz1 + 1, "cut", "finger_pin_hole")
acyl_op(FB_, 0.8, "Z", ((G.RACK_X[0] + G.RACK_X[1]) / 2, pin_y, 0), rz - 7, rz, "cut", "finger_pin_pilot")
RK = "finger_l_rack"
profile(FL, "petg", RK, G.rack_profile_left(), "X", G.RACK_X[0], G.RACK_X[1] - G.RACK_X[0])
acyl_op(RK, 1.1, "Z", ((G.RACK_X[0] + G.RACK_X[1]) / 2, pin_y, 0), rz - 2, rz + 6, "cut", "rack_pin_hole")
screw("M2", 20, "pan", ((G.RACK_X[0] + G.RACK_X[1]) / 2, pin_y, hz1), "-Z", "rack pin through carriage (self-tap)",
      link=FL)
fl_bodies = [b for b, (l, g) in bodies.items() if l == FL]
move(fl_bodies, "copy_finger_r", axis=(1, 0, 0), deg=180, origin=(0, 0, G.PZ), copy=True, link="finger_r",
     new_names=[n.replace("finger_l", "finger_r") for n in fl_bodies])
for f in list(fasteners):
    if f["where"].startswith("rack pin"):
        fasteners.append(dict(f))
        break
stage()

# ================================================================== 10. appearance + export plan
by_group = {}
for name, (link, group) in bodies.items():
    by_group.setdefault(group, []).append(name)
stages.append([{"command": "appearance.assign", "params": {"bodies": names, "color": GROUPS[g]}}
               for g, names in by_group.items()])

links = {}
for name, (link, group) in bodies.items():
    links.setdefault(link, {}).setdefault(group, []).append(name)
PRINTED = {   # print-list part -> body (left/first instance), qty
    "wheel": ("wheel_l_wheel", 2), "motor_mount": ("chassis_motor_mount_l", 2),
    "caster_cup": ("chassis_caster_cup_l", 2), "front_bracket": ("chassis_front_bracket", 1),
    "skid_dome": ("chassis_skid", 1), "rear_column": ("chassis_column_l", 2), "servo_gear": ("chassis_servo_gear", 1),
    "arm_hub_sector": ("arm_hub", 1), "sleeve_r": ("chassis_sleeve_r", 1), "sleeve_l": ("chassis_sleeve_l", 1),
    "gripper_head": ("arm_head", 1), "rod_end_block": ("arm_rod_end_l", 2), "pinion": ("arm_pinion", 1),
    "stop_sleeve": ("arm_stop_sleeve", 1), "finger": ("finger_l_finger", 2),
    "rack": ("finger_l_rack", 2),
}
exp = [{"command": "save", "params": {"path": f"{SC_DIR}/auto_bot.sc"}}]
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
exp.append({"command": "export", "params": {"path": f"{SC_DIR}/step/auto_bot.step"}})

# interference poses: fingers to a rack stop, arm to a hard stop, inspect, and back (do NOT save after these)
ARM_BODIES = [b for b, (l, g) in bodies.items() if l in ("arm", "finger_l", "finger_r")]
POSES = {"home": (0.0, G.SPEC["home_gap"])}
for phi in G.ARM_HARD:
    for gap in G.GAP_HARD:
        POSES[f"arm{phi:+.0f}_gap{gap:.0f}"] = (phi, gap)
for pname, (phi, gap) in POSES.items():
    q = (G.SPEC["home_gap"] - gap) / 2       # +q closes: finger_l moves -y
    fl_ = [b for b, (l, g) in bodies.items() if l == "finger_l"]
    fr_ = [b for b, (l, g) in bodies.items() if l == "finger_r"]
    piv = (G.PX, 0, G.PZ)
    fwd, back = [], []
    if q:
        fwd += [{"command": "solid.move", "params": {"bodies": fl_, "translate": [0, -q, 0], "name": f"pose_{pname}_fl"}},
                {"command": "solid.move", "params": {"bodies": fr_, "translate": [0, q, 0], "name": f"pose_{pname}_fr"}}]
        back = [{"command": "solid.move", "params": {"bodies": fl_, "translate": [0, q, 0], "name": f"unpose_{pname}_fl"}},
                {"command": "solid.move", "params": {"bodies": fr_, "translate": [0, -q, 0], "name": f"unpose_{pname}_fr"}}]
    if q:     # the pinion turns q / r_pinion rad about +X while the left rack moves -q
        a = math.degrees(q / G.R_PINION)
        fwd.append({"command": "solid.move", "params": {"bodies": PINSET, "axis": [1, 0, 0], "angle": f"{a} deg",
                                                        "origin": [0, 0, G.PZ], "name": f"pose_{pname}_pinion"}})
        back.insert(0, {"command": "solid.move", "params": {"bodies": PINSET, "axis": [1, 0, 0], "angle": f"{-a} deg",
                                                            "origin": [0, 0, G.PZ], "name": f"unpose_{pname}_pinion"}})
    if phi:     # the servo gear turns -phi * R_ARM / R_SERVO about the same axis sense (external mesh)
        sa = -phi * G.R_ARM / G.R_SERVO
        sc = (G.SERVO_GEAR["centre"][0], 0, G.PZ)
        fwd.append({"command": "solid.move", "params": {"bodies": GEARSET, "axis": [0, -1, 0], "angle": f"{sa} deg",
                                                        "origin": list(sc), "name": f"pose_{pname}_gear"}})
        back.insert(0, {"command": "solid.move", "params": {"bodies": GEARSET, "axis": [0, -1, 0], "angle": f"{-sa} deg",
                                                            "origin": list(sc), "name": f"unpose_{pname}_gear"}})
        fwd.append({"command": "solid.move", "params": {"bodies": ARM_BODIES, "axis": [0, -1, 0], "angle": f"{phi} deg",
                                                        "origin": list(piv), "name": f"pose_{pname}_arm"}})
        back.insert(0, {"command": "solid.move", "params": {"bodies": ARM_BODIES, "axis": [0, -1, 0],
                                                            "angle": f"{-phi} deg", "origin": list(piv),
                                                            "name": f"unpose_{pname}_arm"}})
    cmds = fwd + [{"command": "inspect.interference", "params": {"budget_s": 300}},
                  {"command": "document.inspect", "params": {"measure": False, "sketches": False}}] + back
    json.dump({"commands": cmds}, open(os.path.join(OUT, f"auto_pose_{pname}.json"), "w"))

os.makedirs(OUT, exist_ok=True)
for i, st in enumerate(stages):
    json.dump({"commands": st}, open(os.path.join(OUT, f"auto_build_{i + 1}.json"), "w"))
json.dump({"commands": exp}, open(os.path.join(OUT, "auto_export.json"), "w"))
json.dump({"groups": {g: [round(c / 255, 3) for c in v] for g, v in GROUPS.items()},
           "bodies": {n: {"link": l, "group": g} for n, (l, g) in bodies.items()},
           "links": {l: {g: b for g, b in gs.items()} for l, gs in links.items()},
           "expect_volume": expect, "printed": {k: {"body": v[0], "qty": v[1]} for k, v in PRINTED.items()},
           "purchased_mass_g": PURCHASED_MASS},
          open(os.path.join(OUT, "auto_bodies.json"), "w"), indent=1)

# fastener / hardware counts (from the CAD)
count = {}
for f in fasteners:
    key = (f["kind"], f["size"], f.get("head", ""))
    count.setdefault(key, {"qty": 0, "where": set()})
    count[key]["qty"] += 1
    count[key]["where"].add(f["where"])
rows = [dict(kind=k[0], size=k[1], head=k[2], qty=v["qty"], where=sorted(v["where"])) for k, v in sorted(count.items())]
os.makedirs(os.path.join(CAD, "fab"), exist_ok=True)
json.dump({"note": "counted by cad/tools/build_auto_bot.py from the CAD fasteners (buy ~20 % spare M3 screws/nuts)",
           "items": rows}, open(os.path.join(CAD, "fab", "fasteners.json"), "w"), indent=1)
print(len(stages), "stages;", len(bodies), "bodies;", sum(len(s) for s in stages), "steps;",
      "plates:", {k: round(v.area() * G.T) for k, v in PLATES.items()})
for r in rows:
    print(f"  {r['qty']:3d} x {r['kind']:9s} {r['size']:44s} {r['head']}")
