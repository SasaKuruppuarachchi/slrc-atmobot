"""Generate everything the TRACKED bot CAD is built from (pure python 3, no deps).

usage: python3 cad/tools/build_tracked_bot.py OUT_DIR [REPO_CAD_DIR]
  OUT_DIR/tracked_build_<n>.json   SolidCraft batches (run each with the MCP `batch {path}` tool, in order, in an
                                   empty design)
  OUT_DIR/tracked_export.json      save + per-link / per-colour / per-part STL + STEP exports into OUT_DIR/tracked_bot
  OUT_DIR/tracked_pose_<name>.json gripper at its hard stops: move, inspect.interference, move back (do not save);
                                    tracked_pose_usb_access.json: plug probes behind the Mega's USB-B / barrel jack
  OUT_DIR/tracked_bodies.json      body -> link, colour group, expected volumes, purchased masses
  REPO_CAD_DIR (default cad/tracked_bot) receives fab/dxf/*.dxf and fab/fasteners.json

Geometry: tracked_geom.py. Every laser-cut part is inserted into its sketch from the SAME DXF that is written
for the laser cutter, so the CAD and the cut files cannot disagree. The LEFT track unit (track, drive sprocket at
the rear, idler at the front, N20 motor + clamp, shoulder bolt) is built and copied 180 deg about Z for the right.
The gripper is built at the home pose (arm level, phi = 0; gap 58 mm).
"""
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fablib  # noqa: E402
import tracked_geom as G  # noqa: E402

OUT = sys.argv[1] if len(sys.argv) > 1 else "."
CAD = sys.argv[2] if len(sys.argv) > 2 else os.path.join(os.path.dirname(HERE), "tracked_bot")
SC_DIR = os.path.join(OUT, "tracked_bot")

GROUPS = {   # 0-255
    "acrylic": [214, 226, 232], "petg": [250, 140, 30], "white": [245, 245, 240], "metal": [192, 194, 198],
    "black": [22, 22, 24], "steel": [150, 152, 158], "brass": [181, 145, 66], "pcb_blue": [25, 75, 180],
    "pcb_green": [20, 110, 60], "red": [190, 28, 30], "blue": [30, 110, 200], "purple": [90, 50, 150],
    "battery": [40, 60, 120], "nylon": [225, 222, 205],
}
ACRYLIC_OPACITY = 0.62   # frosted / milky clear perspex: reads as a solid panel, parts behind show faintly
bodies = {}        # body -> (link, group)
expect = {}        # body -> expected volume (laser-cut plates)
stages, cur = [], []
fasteners = []     # dicts: kind, size, head, where
PURCHASED_MASS = {}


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


def move(names, feat, axis=None, deg=None, origin=None, translate=None, copy=False, new_names=None, link=None):
    p = {"bodies": names, "name": feat}
    if axis is not None:
        p.update(axis=list(axis), angle=f"{deg} deg", origin=list(origin))
    if translate is not None:
        p["translate"] = list(translate)
    if copy:
        p["copy"] = True
        p["body_names"] = new_names
        for n, nn in zip(names, new_names):
            add(link(n) if callable(link) else (link or bodies[n][0]), bodies[n][1], nn, PURCHASED_MASS.get(n))
    cur.append({"command": "solid.move", "params": p})


# ------------------------------------------------------------------ fasteners (CAD bodies + count)
HEAD = {"socket": (5.5, 3.0), "button": (5.7, 1.65), "set": (0, 0), "pan": (5.6, 1.8)}
N_F = [0]


def screw(size, length, head, p, axis, where, link="chassis"):
    """Screw with its head underside at p, shank along axis ('+X', '-Z', ...)."""
    N_F[0] += 1
    sgn = -1 if axis.startswith("-") else 1
    ax = axis[-1]
    k = "XYZ".index(ax)
    name = f"{link}_screw_{N_F[0]}"
    d = {"M3": 3.0, "M2": 2.0}[size]
    hd, hh = HEAD[head]
    if size == "M2" and head != "set":
        hd, hh = 3.8, 1.3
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


def nut(size, p, axis, where, link="chassis"):
    N_F[0] += 1
    name = f"{link}_nut_{N_F[0]}"
    ax = axis[-1]
    k = "XYZ".index(ax)
    t = {"M3": 2.4, "M2": 1.6}[size]
    r = {"M3": 2.75, "M2": 2.0}[size]
    base = list(p)
    base[k] -= t / 2
    cyl(link, "steel", name, r, base, t, ax)
    fasteners.append(dict(kind="nut", size=size, head="", where=where))
    return name


def washer(size, p, axis, where, link="chassis"):
    N_F[0] += 1
    name = f"{link}_washer_{N_F[0]}"
    ax = axis[-1]
    k = "XYZ".index(ax)
    ro, ri, t = 3.5, 1.6, 0.5
    base = list(p)
    base[k] -= t / 2
    cyl(link, "steel", name, ro, base, t, ax)
    cyl_op(name, ri, [b - (t if i == k else 0) for i, b in enumerate(base)], 3 * t, ax, "cut", name + "_bore")
    fasteners.append(dict(kind="washer", size=size, head="", where=where))
    return name


def hardware(kind, size, qty, where):
    for _ in range(qty):
        fasteners.append(dict(kind=kind, size=size, head="", where=where))


# ================================================================== 1. laser-cut plates (from the DXFs)
PLATES = {p.name: p for p in G.plates()}
dxf_dir = os.path.join(CAD, "fab", "dxf")
os.makedirs(dxf_dir, exist_ok=True)
for f in os.listdir(dxf_dir):
    if f.endswith(".dxf") and f != "tracked_bot_cut_sheet.dxf" and f[:-4] not in PLATES:
        os.remove(os.path.join(dxf_dir, f))          # parts of the previous design
for name, pl in PLATES.items():
    x0, y0, x1, y1 = pl.bbox()
    with open(os.path.join(dxf_dir, f"{name}.dxf"), "w") as f:
        f.write(G.dxf_text(pl, offset=(-x0 + 5, -y0 + 12),
                           label=f"{name} x{pl.qty} | 4 mm clear acrylic | nominal, see fab/README.md"))

for (pname, inst, origin, xd, yd) in G.placements():
    pl = PLATES[pname]
    body = f"chassis_{pname}" + (f"_{inst}" if inst else "")
    sk = body + "_sk"
    cur += [{"command": "sketch.create", "params": {"plane": {"origin": list(origin), "x_dir": list(xd),
                                                              "y_dir": list(yd)}, "name": sk}},
            {"command": "sketch.insert_dxf", "params": {"text": G.dxf_text(pl), "fixed": True}},
            {"command": "sketch.finish", "params": {}},
            {"command": "solid.extrude", "params": {"sketch": sk, "distance": G.T, "operation": "new",
                                                    "name": body + "_ext", "body_name": body}}]
    add("chassis", "acrylic", body)
    expect[body] = round(pl.area() * G.T, 1)
# the arc slot (a polyline loop) is not taken as a hole by the plate extrude in this SolidCraft version: cut it
slot = G.arc_slot_points((G.PX, G.PZ), G.STOP_R, G.STOP_ANG + G.ARM_HARD[0], G.STOP_ANG + G.ARM_HARD[1], 3.4)
cur += [{"command": "sketch.create", "params": {"plane": {"origin": [0, G.WALL_Y + G.T, 0], "x_dir": [1, 0, 0],
                                                          "y_dir": [0, 0, 1]}, "name": "wall_l_stop_slot_sk"}},
        {"command": "sketch.insert_dxf", "params": {"text": fablib.profile_dxf(slot), "fixed": True}},
        {"command": "sketch.finish", "params": {}},
        {"command": "solid.extrude", "params": {"sketch": "wall_l_stop_slot_sk", "distance": G.T + 1, "operation": "cut",
                                                "targets": ["chassis_wall_l"], "name": "wall_l_stop_slot"}}]
stage()

# ================================================================== 2. LEFT track unit (copied to the right)
C = "chassis"
LEFT = []           # bodies to copy
f_left0 = len(fasteners)
XD, XI, ZA = -G.X_AX, G.X_AX, G.Z_AX           # left: drive sprocket at the rear, idler at the front
# --- track (silicone, white): stadium band, y 47.5..62.5
trk = G.track_plate()
cur += [{"command": "sketch.create", "params": {"plane": {"origin": [0, G.Y_TRK[1], 0], "x_dir": [1, 0, 0],
                                                          "y_dir": [0, 0, 1]}, "name": "track_l_band_sk"}},
        {"command": "sketch.insert_dxf", "params": {"text": G.dxf_text(trk), "fixed": True}},
        {"command": "sketch.finish", "params": {}},
        {"command": "solid.extrude", "params": {"sketch": "track_l_band_sk", "distance": G.POLOLU["track_w"],
                                                "operation": "new", "name": "track_l_band_ext",
                                                "body_name": "track_l_band"}}]
add("track_l", "white", "track_l_band")
expect["track_l_band"] = round(trk.area() * G.POLOLU["track_w"], 1)
LEFT.append("track_l_band")


def sprocket_teeth(body, x, y0, y1, tag):
    for k in range(G.POLOLU["teeth"]):
        a = 2 * math.pi * (k + 0.5) / G.POLOLU["teeth"]
        acyl_op(body, 1.6, "Y", (x + 15.7 * math.cos(a), 0, ZA + 15.7 * math.sin(a)), y0, y1, "join", f"{tag}_t{k}")


# --- drive sprocket (Pololu, white ABS, press fit on the 3 mm D shaft) + the motor shaft (turns with it)
SP = "sprocket_l_sprocket"
acyl("sprocket_l", "white", SP, 15.3, "Y", (XD, 0, ZA), 51.0, G.Y_DRV[1], mass=4.0)
sprocket_teeth(SP, XD, 51.0, G.Y_DRV[1], "spl")
acyl_op(SP, G.POLOLU["drive_ring_d"] / 2, "Y", (XD, 0, ZA), G.Y_DRV[0], 51.0 + 0.2, "join", "spl_lip")
acyl_op(SP, 1.55, "Y", (XD, 0, ZA), G.Y_DRV[0] - 1, G.Y_DRV[1] + 1, "cut", "spl_bore")
acyl("sprocket_l", "steel", "sprocket_l_shaft", 1.5, "Y", (XD, 0, ZA), G.Y_GEARFACE, G.Y_GEARFACE + G.N20["shaft_l"])
LEFT += [SP, "sprocket_l_shaft"]
# --- idler sprocket (Pololu, white) on the shoulder bolt
ID = "idler_l_sprocket"
acyl("idler_l", "white", ID, 15.3, "Y", (XI, 0, ZA), 51.0, 59.0, mass=4.0)
sprocket_teeth(ID, XI, 51.0, 59.0, "idl")
acyl_op(ID, G.R_TIP, "Y", (XI, 0, ZA), G.Y_IDL[0], 51.2, "join", "idl_lip_in")
acyl_op(ID, G.R_TIP, "Y", (XI, 0, ZA), 58.8, G.Y_IDL[1], "join", "idl_lip_out")
acyl_op(ID, G.POLOLU["idler_bore"] / 2 + 0.05, "Y", (XI, 0, ZA), G.Y_IDL[0] - 1, G.Y_IDL[1] + 1, "cut", "idl_bore")
acyl_op(ID, 3.6, "Y", (XI, 0, ZA), G.Y_IDL[0] + G.POLOLU["idler_bore_l"], G.Y_IDL[1] + 1, "cut", "idl_cbore")
LEFT.append(ID)
# --- shoulder bolt (Pololu, M3 thread 12 mm version), nylon spacer, washer, nut
SB = "chassis_shoulder_bolt_l"
acyl(C, "steel", SB, 1.5, "Y", (XI, 0, ZA), G.Y_SHOULDER[0] - 12.0, G.Y_SHOULDER[0])
acyl_op(SB, G.POLOLU["shoulder_d"] / 2, "Y", (XI, 0, ZA), G.Y_SHOULDER[0], G.Y_SHOULDER[1], "join", "sb_shoulder")
acyl_op(SB, G.POLOLU["bolt_head_d"] / 2, "Y", (XI, 0, ZA), G.Y_BOLT_HEAD[0], G.Y_BOLT_HEAD[1], "join", "sb_head")
fasteners.append(dict(kind="shoulder bolt", size="M3 shoulder bolt (Pololu, with the track set), 12 mm thread",
                      head="", where="idler axle"))
ring(C, "nylon", "chassis_idler_spacer_l", 3.0, 1.6, "Y", (XI, 0, ZA), *G.Y_SPACER)
hardware("spacer", "M3 nylon spacer 3 mm (ID 3.2, OD 6)", 1, "idler offset (panel to shoulder)")
LEFT += [SB, "chassis_idler_spacer_l"]
LEFT.append(washer("M3", (XI, G.SP_IN - 0.25, ZA), "Y", "idler shoulder bolt (Pololu washer)"))
LEFT.append(nut("M3", (XI, G.SP_IN - 0.5 - 1.2, ZA), "Y", "idler shoulder bolt (Pololu nut)"))
# --- N20 motor (Olimex MG-12V-1:100-DE): gearbox through the panel window, can + encoder inside
n20 = G.N20
gy0, gy1 = G.Y_GEAR
cy0 = G.Y_CAN[0]
box(C, "metal", "chassis_motor_l_gearbox", (XD - 5, XD + 5, gy0, gy1, ZA - 6, ZA + 6), mass=6.0)
ring(C, "metal", "chassis_motor_l_boss", n20["boss_d"] / 2, 1.6, "Y", (XD, 0, ZA), gy1, gy1 + 0.5)
acyl(C, "metal", "chassis_motor_l_can", 6.0, "Y", (XD, 0, ZA), cy0, gy0, mass=5.0)
box_op("chassis_motor_l_can", (XD + 5.0, XD + 7.0, cy0 - 1, gy0 + 1, ZA - 7, ZA + 7), "cut", "n20_flat_a")
box_op("chassis_motor_l_can", (XD - 7.0, XD - 5.0, cy0 - 1, gy0 + 1, ZA - 7, ZA + 7), "cut", "n20_flat_b")
eb_w, eb_h, eb_t = n20["enc_board"]
acyl(C, "black", "chassis_motor_l_magnet", 3.0, "Y", (XD, 0, ZA), G.Y_ENC + 1.0, cy0 - 1.0)
box(C, "pcb_green", "chassis_motor_l_encoder", (XD - eb_w / 2, XD + eb_w / 2 - n20["enc_conn"][0], G.Y_ENC - eb_t,
                                                 G.Y_ENC, ZA - eb_h / 2, ZA + eb_h / 2), mass=1.0)
box(C, "white", "chassis_motor_l_conn", (XD + eb_w / 2 - n20["enc_conn"][0], XD + eb_w / 2, G.Y_ENC - n20["enc_conn"][2],
                                         G.Y_ENC, ZA - n20["enc_conn"][1] / 2, ZA + n20["enc_conn"][1] / 2))
LEFT += ["chassis_motor_l_gearbox", "chassis_motor_l_boss", "chassis_motor_l_can", "chassis_motor_l_magnet",
         "chassis_motor_l_encoder", "chassis_motor_l_conn"]
# --- printed clamp: cradle (screwed to the panel) + cap (squeezes the 10 x 12 gearbox/can section)
CR, CP = "chassis_clamp_cradle_l", "chassis_clamp_cap_l"
cx0, cx1 = XD - G.CLAMP_X, XD + G.CLAMP_X
y0c, y1c = G.CLAMP_Y
z0c, z1c = G.CLAMP_Z
box(C, "petg", CR, (cx0, cx1, y0c, y1c, z0c, ZA))
box_op(CR, (XD - 5.2, XD + 5.2, y0c - 1, y1c + 1, ZA - 6.1, ZA + 1), "cut", "cr_pocket")
box(C, "petg", CP, (cx0, cx1, y0c, y1c, ZA, z1c))
box_op(CP, (XD - 5.2, XD + 5.2, y0c - 1, y1c + 1, ZA - 1, ZA + 6.0), "cut", "cp_pocket")
for k, (dx, z) in enumerate(G.CLAMP_PANEL_SCREWS):
    acyl_op(CR, G.INSERT_HOLE / 2, "Y", (XD + dx, 0, z), y1c - 6.0, y1c + 0.5, "cut", f"cr_pins{k}")
    LEFT.append(screw("M3", 10, "button", (XD + dx, G.SP_OUT, z), "-Y", "motor clamp to side panel (heat-set insert)"))
for k, (dx, y) in enumerate(G.CLAMP_CAP_SCREWS):
    acyl_op(CR, G.INSERT_HOLE / 2, "Z", (XD + dx, y, 0), ZA - 6.0, ZA + 0.5, "cut", f"cr_cins{k}")
    acyl_op(CP, 1.7, "Z", (XD + dx, y, 0), ZA - 0.5, z1c + 0.5, "cut", f"cp_hole{k}")
    LEFT.append(screw("M3", 12, "button", (XD + dx, y, z1c), "-Z", "motor clamp cap to cradle (heat-set insert)"))
hardware("insert", "M3x4 heat-set (OD 4.2)", 4, "motor clamp")
LEFT += [CR, CP]
f_left1 = len(fasteners)
# --- the right unit = the left one turned 180 deg about Z
right_names = [n.replace("_l_", "_r_").replace("track_l", "track_r").replace("sprocket_l", "sprocket_r")
               .replace("idler_l", "idler_r") if ("_l_" in n or n.startswith(("track_l", "sprocket_l", "idler_l")))
               or n.endswith("_l") else n + "_r" for n in LEFT]
right_names = [n[:-2] + "_r" if n.endswith("_l") else n for n in right_names]
assert len(set(right_names)) == len(right_names) and not set(right_names) & set(LEFT)


def right_link(n):
    lk = bodies[n][0]
    return {"track_l": "track_r", "sprocket_l": "sprocket_r", "idler_l": "idler_r"}.get(lk, lk)


move(LEFT, "copy_track_unit_r", axis=(0, 0, 1), deg=180, origin=(0, 0, 0), copy=True, new_names=right_names,
     link=right_link)
expect["track_r_band"] = expect["track_l_band"]
for f in fasteners[f_left0:f_left1]:
    fasteners.append(dict(f))
stage()

# ================================================================== 3. electronics
zd = G.DECK_Z + G.T
bw, bl, bh = G.BATTERY["size"]
bx, by = G.BATTERY["center"]
box(C, "battery", "chassis_lipo_3s", (bx - bw / 2, bx + bw / 2, by - bl / 2, by + bl / 2, G.BATT_Z0, G.BATT_Z0 + bh),
    mass=G.BATTERY["mass"])
box(C, "black", "chassis_lipo_velcro", (bx - 15, bx + 15, -25, 25, G.BELLY_Z + G.T, G.BATT_Z0))
hardware("strap", "hook-and-loop tape 25 mm x 60 mm (adhesive)", 1, "battery to belly plate")
tx, ty = G.TB6612["center"]
tw = G.TB6612["board"][0]
zb = G.BELLY_Z + G.T
box(C, "black", "chassis_tb6612_tape", (tx - 9, tx + 9, ty - 9, ty + 9, zb, zb + 1.0))
box(C, "purple", "chassis_tb6612", (tx - tw / 2, tx + tw / 2, ty - tw / 2, ty + tw / 2, zb + 1.0, zb + 2.6),
    mass=G.TB6612["mass"])
for s in (1, -1):
    box(C, "black", f"chassis_tb6612_hdr{s}", (tx - 10.0, tx + 10.0, ty + s * 7.6 - 1.25, ty + s * 7.6 + 1.25,
                                                zb + 2.6, zb + 11.1))
hardware("tape", "double-sided foam tape 20 x 20 mm", 1, "TB6612FNG")
for key, (ux, uy) in G.BUCKS.items():
    L_, W_ = G.LM2596["board"][:2]
    box(C, "black", f"chassis_buck_{key}_tape", (ux - 15, ux + 15, uy - 8, uy + 8, zd, zd + 1.0))
    box(C, "pcb_blue", f"chassis_buck_{key}", (ux - L_ / 2, ux + L_ / 2, uy - W_ / 2, uy + W_ / 2, zd + 1.0, zd + 2.6),
        mass=G.LM2596["mass"])
    box(C, "black", f"chassis_buck_{key}_ind", (ux - 14, ux - 2, uy - 6, uy + 6, zd + 2.6, zd + 9.6))
    acyl(C, "black", f"chassis_buck_{key}_cap", 4.0, "Z", (ux + 8, uy + 4.5, 0), zd + 2.6, zd + 12.6)
    box(C, "blue", f"chassis_buck_{key}_trim", (ux + 14, ux + 18.5, uy - 9.5, uy - 0.0, zd + 2.6, zd + 12.6))
hardware("tape", "double-sided foam tape 20 x 30 mm", 2, "LM2596 bucks")
mx, my = G.MPU_C
box(C, "black", "chassis_imu_tape", (mx - 8, mx + 8, my - 6, my + 6, zd, zd + 1.0))
box(C, "purple", "chassis_imu", (mx - 10.5, mx + 10.5, my - 8, my + 8, zd + 1.0, zd + 2.6), mass=2.0)
box(C, "black", "chassis_imu_chip", (mx - 2, mx + 2, my - 2, my + 2, zd + 2.6, zd + 3.5))
hx, hy = G.HC05_C
box(C, "black", "chassis_hc05_tape", (hx - 12, hx + 12, hy - 6, hy + 6, zd, zd + 1.0))
box(C, "pcb_blue", "chassis_hc05", (hx - 18.5, hx + 18.5, hy - 8, hy + 8, zd + 1.0, zd + 5.0), mass=4.0)
hardware("tape", "double-sided foam tape 15 x 20 mm", 2, "MPU-6050, HC-05")
# Arduino Mega 2560 low on the deck between the walls (USB + barrel jack at the open rear)
mx0, my0 = G.MEGA_ORIGIN
zt = G.TOP_Z + G.T
zp = zd + G.MEGA_STANDOFF
box(C, "pcb_blue", "chassis_mega", (mx0, mx0 + G.MEGA_L, my0, my0 + G.MEGA_W, zp, zp + 1.6), mass=37.0)
box(C, "metal", "chassis_mega_usb", (mx0 - 6, mx0 + 10, my0 + 32.1, my0 + 44.1, zp + 1.6, zp + 12.6))
box(C, "black", "chassis_mega_jack", (mx0 - 6, mx0 + 8, my0 + 3.1, my0 + 12.1, zp + 1.6, zp + 12.6))
box(C, "black", "chassis_mega_hdr_a", (mx0 + 28, mx0 + 86, my0 + 50.25, my0 + 52.75, zp + 1.6, zp + 10.1))
box(C, "black", "chassis_mega_hdr_b", (mx0 + 27, mx0 + 83, my0 + 0.55, my0 + 3.05, zp + 1.6, zp + 10.1))
box(C, "black", "chassis_mega_hdr_c", (mx0 + 93.5, mx0 + 98.5, my0 + 6, my0 + 48, zp + 1.6, zp + 10.1))
box(C, "black", "chassis_mega_mcu", (mx0 + 63, mx0 + 77, my0 + 19, my0 + 33, zp + 1.6, zp + 2.8))
for k, (hx_, hy_) in enumerate(G.mega_holes()):
    cyl(C, "brass", f"chassis_mega_standoff{k}", 2.75, (hx_, hy_, zd), G.MEGA_STANDOFF, "Z")
    screw("M3", 6, "button", (hx_, hy_, G.DECK_Z), "+Z", "Mega standoff (from below the deck)")
    screw("M3", 6, "button", (hx_, hy_, zp + 1.6), "-Z", "Mega to standoff")
hardware("standoff", "M3 x 10 mm F-F brass/nylon hex standoff", 4, "Mega")
# HC-SR04 behind the sonar mast, transducers through the mast
xb = G.MAST_X - 1.6
sz = G.SONAR_Z
box(C, "pcb_blue", "chassis_sonar_pcb", (xb, G.MAST_X, -22.5, 22.5, sz - 10, sz + 10), mass=G.HCSR04["mass"])
for k, yy in enumerate((-G.HCSR04["tx_dy"], G.HCSR04["tx_dy"])):
    acyl(C, "metal", f"chassis_sonar_can{k}", 8.0, "X", (0, yy, sz), G.MAST_X, G.MAST_X + G.HCSR04["can_l"])
box(C, "white", "chassis_sonar_header", (xb - 7.5, xb, -5.0, 5.0, sz - 10, sz - 7.5))
(hy2, hz2), _ = G.HCSR04["hole"]
for yy, dz in ((-hy2, -hz2), (hy2, hz2)):
    screw("M2", 10, "pan", (G.MAST_X + G.T, yy, sz + dz), "-X", "HC-SR04 to sonar mast (2 diagonal holes)")
    nut("M2", (xb - 0.8, yy, sz + dz), "X", "HC-SR04 to sonar mast")
# roof UI parts: built in the roof frame (x = slope, y = -u, z = normal) at the roof origin, then tilted
qx, qz = G.ROOF_Q0
ui = []


def roof_box(name, group, u, v, size, w0, w1):
    box(C, group, name, (qx + v - size[1] / 2, qx + v + size[1] / 2, -u - size[0] / 2, -u + size[0] / 2, qz + w0, qz + w1))
    ui.append(name)


def roof_cyl(name, group, u, v, r, w0, w1):
    cyl(C, group, name, r, (qx + v, -u, qz + w0), w1 - w0, "Z")
    ui.append(name)


roof_box("chassis_switch", "black", 0, 22, (15, 21), G.T, G.T + 3)
roof_box("chassis_switch_body", "black", 0, 22, (12.6, 19), -18, 0)
roof_box("chassis_switch_rocker", "red", 0, 22 - 3, (9, 7), G.T + 3, G.T + 6)
roof_cyl("chassis_button", "black", -16, 22, 7.5, G.T, G.T + 3)
roof_cyl("chassis_button_cap", "red", -16, 22, 4.5, G.T + 3, G.T + 6)
roof_cyl("chassis_button_body", "black", -16, 22, 5.9, -14, 0)
roof_cyl("chassis_led", "red", -16, 8, 2.5, G.T, G.T + 6)
roof_cyl("chassis_buzzer", "black", 18, 22, 6.0, -5, G.T + 5)
move(ui, "TiltRoofUI", axis=(0, 1, 0), deg=-G.ROOF_ANG, origin=(qx, 0, qz))
stage()

# ================================================================== 4. plate joint fasteners (T-slots)
for s in (1, -1):    # side panels <-> deck (from the deck top)
    for x in (-48.0, 48.0):
        yy = s * (G.SP_IN + G.T / 2)
        screw("M3", 12, "button", (x, yy, zd), "-Z", "deck to side panel (T-slot)")
        nut("M3", (x, yy, G.DECK_Z - G.TS_NUT), "Z", "deck to side panel (T-slot)")
for s in (1, -1):    # belly <-> side panels (from below)
    yy = s * (G.SP_IN + G.T / 2)
    screw("M3", 12, "button", (0.0, yy, G.BELLY_Z), "+Z", "belly plate to side panel (T-slot, from below)")
    nut("M3", (0.0, yy, G.BELLY_Z + G.T + G.TS_NUT), "Z", "belly plate to side panel (T-slot)")
for s in (1, -1):    # walls <-> deck (from below the deck)
    for x in G.WALL_TSLOTS:
        yw = s * (G.WALL_Y + G.T / 2)
        screw("M3", 12, "button", (x, yw, G.DECK_Z), "+Z", "deck to wall (T-slot, from below)")
        nut("M3", (x, yw, zd + G.TS_NUT), "Z", "deck to wall (T-slot)")
for s in (1, -1):    # mast bridge <-> walls (through the walls)
    for x in G.TOP_TSLOTS:
        screw("M3", 12, "button", (x, s * (G.WALL_Y + G.T), G.TOP_Z + G.T / 2), "-Y" if s > 0 else "+Y",
              "wall to mast bridge (T-slot)")
        nut("M3", (x, s * (G.WALL_Y - G.TS_NUT), G.TOP_Z + G.T / 2), "Y", "wall to mast bridge (T-slot)")
tilt = []
for s in (1, -1):    # roof <-> walls: down through the roof into the wall's roof-edge T-slot (built untilted)
    yy = s * (G.WALL_Y + G.T / 2)
    tilt.append(screw("M3", 12, "button", (qx + G.ROOF_LEN - 24.0, yy, qz + G.T), "-Z", "roof bridge to wall (T-slot)"))
    tilt.append(nut("M3", (qx + G.ROOF_LEN - 24.0, yy, qz - G.TS_NUT), "Z", "roof bridge to wall (T-slot)"))
move(tilt, "TiltRoofScrews", axis=(0, 1, 0), deg=-G.ROOF_ANG, origin=(qx, 0, qz))
for y in G.MAST_TSLOTS:     # sonar mast <-> mast bridge (from below)
    screw("M3", 12, "button", (G.MAST_X + G.T / 2, y, G.TOP_Z), "+Z", "mast bridge to sonar mast (T-slot, from below)")
    nut("M3", (G.MAST_X + G.T / 2, y, zt + G.TS_NUT), "Z", "mast bridge to sonar mast (T-slot)")
# rear anti-tip tail: one printed PETG arm on each wall's outer face, 2 x M3 through the wall, nuts inside
for s, t in ((1, "l"), (-1, "r")):
    profile(C, "petg", f"chassis_tail_{t}", G.tail_outline(), "Y", G.TAIL_Y[0] if s > 0 else -G.TAIL_Y[1],
            G.TAIL_Y[1] - G.TAIL_Y[0], holes=[(h, G.M3_CLR / 2) for h in G.TAIL_HOLES])
    for hx, hz in G.TAIL_HOLES:
        screw("M3", 12, "button", (hx, s * G.TAIL_Y[1], hz), "-Y" if s > 0 else "+Y", "tail arm to wall (nut inside)")
        nut("M3", (hx, s * (G.WALL_Y - 1.2), hz), "Y", "tail arm to wall")
stage()

# ================================================================== 5. shoulder: MG90S, servo gear, axle
mg = G.MG90S
sx0, sx1 = G.SERVO_CASE_X
yb = G.SERVO_BOTTOM_Y
PX, PZ = G.PX, G.PZ
box(C, "black", "chassis_mg90s", (sx0, sx1, yb, yb + mg["case"][2], PZ - mg["case"][1] / 2, PZ + mg["case"][1] / 2),
    mass=mg["mass"])
xc = (sx0 + sx1) / 2
fy0 = yb + mg["flange_z0"]
box_op("chassis_mg90s", (xc - mg["flange_l"] / 2, xc + mg["flange_l"] / 2, fy0, fy0 + mg["flange_t"],
                         PZ - mg["case"][1] / 2, PZ + mg["case"][1] / 2), "join", "mg90s_flange")
GEARSET = []
acyl(C, "black", "chassis_mg90s_boss", mg["boss_d"] / 2 - 0.4, "Y", (G.SERVO_X, 0, PZ), yb + mg["case"][2],
     yb + mg["case"][2] + mg["boss_h"])
GEARSET.append(acyl(C, "metal", "chassis_mg90s_spline", mg["spline_d"] / 2, "Y", (G.SERVO_X, 0, PZ),
                    yb + mg["case"][2] + mg["boss_h"], yb + mg["top"]))
for dx in (-mg["hole_dx"] / 2, mg["hole_dx"] / 2):
    acyl_op("chassis_mg90s", 1.1, "Y", (xc + dx, 0, PZ), fy0 - 1, fy0 + mg["flange_t"] + 1, "cut", f"mg90s_hole{dx}")
    screw("M2", 8, "pan", (xc + dx, fy0, PZ), "+Y", "MG90S flange to the right wall")
    nut("M2", (xc + dx, -G.SH_Y[0] + 0.8, PZ), "Y", "MG90S flange to the right wall")
# servo gear (16 T, PETG) with the MG90S single-arm horn (trimmed to r 6) in its pocket + horn screw
g0, g1 = G.GEAR_Y
hub_top = yb + mg["case"][2] + mg["boss_h"]          # -11.4
SG = "chassis_servo_gear"
profile(C, "petg", SG, G.servo_gear_profile(), "Y", g0, g1 - g0)
acyl_op(SG, 3.7, "Y", (G.SERVO_X, 0, PZ), g0 - 1, g0 + 4.5, "cut", "sg_horn_pocket")
box_op(SG, (G.SERVO_X - 2.2, G.SERVO_X + 2.2, g0 - 1, g0 + 2.2, PZ, PZ + 6.2), "cut", "sg_horn_slot")
acyl_op(SG, 1.2, "Y", (G.SERVO_X, 0, PZ), g0 - 1, g1 + 1, "cut", "sg_screw")
acyl_op(SG, 2.25, "Y", (G.SERVO_X, 0, PZ), g1 - 1.5, g1 + 1, "cut", "sg_cbore")
GEARSET += [SG, ring(C, "white", "chassis_mg90s_horn", 3.5, 2.4, "Y", (G.SERVO_X, 0, PZ), hub_top + 0.1, g0 + 4.4),
            box(C, "white", "chassis_mg90s_horn_arm", (G.SERVO_X - 2.0, G.SERVO_X + 2.0, g0 + 0.2, g0 + 2.0,
                                                       PZ + 3.5, PZ + 5.8))]
GEARSET.append(screw("M2", 4, "pan", (G.SERVO_X, g1 - 1.5, PZ), "-Y", "MG90S horn screw through the servo gear (supplied)"))
# axle: M3 threaded rod through both walls + 2 x 623ZZ, washers inside the walls, nyloc nuts outside
AXL = G.SH_Y[1] + 2.4 + 1.6
acyl(C, "steel", "chassis_arm_axle", 1.5, "Y", (PX, 0, PZ), -AXL, AXL)
fasteners.append(dict(kind="threaded rod", size=f"M3 stainless threaded rod, cut to {2 * AXL:.0f} mm", head="",
                      where="arm axle (through both walls + 2 x 623ZZ)"))
washer("M3", (PX, G.HUB_Y + 0.25, PZ), "Y", "arm hub spacer (left)")
washer("M3", (PX, -G.HUB_Y - 0.25, PZ), "Y", "arm hub spacer (right)")
nut("M3", (PX, G.SH_Y[1] + 1.2, PZ), "Y", "arm axle (nyloc nut)")
nut("M3", (PX, -G.SH_Y[1] - 1.2, PZ), "Y", "arm axle (nyloc nut)")
stage()

# ================================================================== 6. arm (one PETG print: hub + sector + rails + head housing)
A = "arm"
AB = "arm_arm"
def ax(a):            # arm frame -> world x at phi = 0
    return PX + a


def nz(n):
    return PZ + n


profile(A, "petg", AB, G.sector_profile(), "Y", G.SECTOR_Y[0], G.SECTOR_Y[1] - G.SECTOR_Y[0])
acyl_op(AB, G.HUB_R, "Y", (PX, 0, PZ), -G.HUB_Y, G.HUB_Y, "join", "arm_hub")
acyl_op(AB, G.STOP_DISC["r"], "Y", (PX, 0, PZ), *G.STOP_DISC["y"], "join", "arm_disc")
box_op(AB, (ax(-3.0), ax(10.0), -G.RAIL_Y, G.RAIL_Y, nz(-G.RAIL_N[1]), nz(G.RAIL_N[1])), "join", "arm_web")
for s in (1, -1):
    n0, n1 = sorted((s * G.RAIL_N[0], s * G.RAIL_N[1]))
    box_op(AB, (ax(0.0), ax(G.RAIL_A[1]), -G.RAIL_Y, G.RAIL_Y, nz(n0), nz(n1)), "join", f"arm_rail{s}")
ha0, ha1 = G.HEAD_A
box_op(AB, (ax(ha0), ax(ha1), -G.HEAD_Y, G.HEAD_Y, nz(-G.HEAD_N), nz(G.HEAD_N)), "join", "arm_housing")
# hub bores: 623ZZ seats at both ends, clearance between
for k, s in enumerate((1, -1)):
    y0_, y1_ = sorted((s * (G.HUB_Y - G.BEARING["w"]), s * (G.HUB_Y + 1)))
    acyl_op(AB, G.BEARING["od"] / 2, "Y", (PX, 0, PZ), y0_, y1_, "cut", f"arm_bearing_seat{k}")
    ring(A, "steel", f"arm_bearing{k}", G.BEARING["od"] / 2, G.BEARING["id"] / 2, "Y", (PX, 0, PZ),
         *sorted((s * (G.HUB_Y - G.BEARING["w"]), s * G.HUB_Y)), mass=2.0)
acyl_op(AB, 2.2, "Y", (PX, 0, PZ), -G.HUB_Y - 1, G.HUB_Y + 1, "cut", "arm_bore")
# hard-stop pin: M3 grub in a heat-set insert in the disc, runs in the left plate's arc slot
spx = PX + G.STOP_R * math.cos(math.radians(G.STOP_ANG))
spz = PZ + G.STOP_R * math.sin(math.radians(G.STOP_ANG))
acyl_op(AB, G.INSERT_HOLE / 2, "Y", (spx, 0, spz), G.STOP_DISC["y"][0] + 0.5, G.HUB_Y + 0.5, "cut", "arm_stop_insert")
screw("M3", 10, "set", (spx, G.STOP_DISC["y"][0] + 0.5, spz), "+Y", "arm hard-stop pin (grub screw in a heat-set insert)", link=A)
hardware("insert", "M3x4 heat-set (OD 4.2)", 1, "arm hard-stop pin")
# head housing cuts: SG90 window, boss, pinion cavity, rack channels, lug grooves, screw pilots
cy_0, cy_1 = G.SG_CASE_Y
box_op(AB, (ax(ha0 - 1), ax(G.SG_A0 + G.SG90["case"][2] + 0.3), cy_0 - 0.3, cy_1 + 0.3, nz(-6.4), nz(6.4)), "cut",
       "head_servo_window")
acyl_op(AB, G.SG90["boss_d"] / 2 + 0.4, "X", (0, 0, PZ), ax(G.SG_A0 + G.SG90["case"][2] - 0.5), ax(G.RACK_A[0]),
        "cut", "head_boss")
acyl_op(AB, G.R_PINION + 1.0 + 0.6, "X", (0, 0, PZ), ax(G.PIN_A[0] - 0.3), ax(ha1 + 0.1), "cut", "head_pinion_cavity")
for s in (1, -1):
    n0, n1 = sorted((s * (G.RACK_N - 1.2), s * (G.RACK_N + 1.25 + G.RACK_BODY + 0.2)))
    box_op(AB, (ax(G.RACK_A[0] - 0.2), ax(ha1 + 0.1), -G.HEAD_Y - 1, G.HEAD_Y + 1, nz(n0), nz(n1)), "cut",
           f"head_rack_channel{s}")
    g0_, g1_ = G.GROOVE_Y if s > 0 else (-G.GROOVE_Y[1], -G.GROOVE_Y[0])
    m0, m1 = sorted((s * (G.RACK_N + 1.25 + G.RACK_BODY + 0.1), s * (G.RACK_N + 1.25 + G.RACK_BODY + G.LUG["h"] + 0.2)))
    box_op(AB, (ax(G.RACK_A[0] + 0.8), ax(G.RACK_A[1] - 0.8), g0_, g1_, nz(m0), nz(m1)), "cut", f"head_lug_groove{s}")
sg_hy = (cy_0 + cy_1) / 2
for yy in (sg_hy - G.SG90["hole_dx"] / 2, sg_hy + G.SG90["hole_dx"] / 2):
    acyl_op(AB, 0.8, "X", (0, yy, PZ), ax(ha0 - 0.5), ax(ha0 + 6.0), "cut", f"head_sg_pilot{yy:.0f}")
for yy in (-15.0, 15.0):
    acyl_op(AB, 0.8, "X", (0, yy, PZ), ax(ha1 - 6.0), ax(ha1 + 0.5), "cut", f"head_cover_pilot{yy:.0f}")
# SG90 (gripper servo): shaft along +a at (y 0, n 0), long side along +y
sg = G.SG90
box(A, "black", "arm_sg90", (ax(G.SG_A0), ax(G.SG_A0 + sg["case"][2]), cy_0, cy_1, nz(-sg["case"][1] / 2),
                             nz(sg["case"][1] / 2)), mass=sg["mass"])
fa0, fa1 = G.SG_FLANGE_A
box_op("arm_sg90", (ax(fa0), ax(fa1), sg_hy - sg["flange_l"] / 2, sg_hy + sg["flange_l"] / 2, nz(-sg["case"][1] / 2),
                    nz(sg["case"][1] / 2)), "join", "sg90_flange")
for yy in (sg_hy - sg["hole_dx"] / 2, sg_hy + sg["hole_dx"] / 2):
    acyl_op("arm_sg90", 1.1, "X", (0, yy, PZ), ax(fa0 - 1), ax(fa1 + 1), "cut", f"sg90_hole{yy:.0f}")
    screw("M2", 8, "pan", (ax(fa0), yy, PZ), "+X", "SG90 flange to gripper head (self-tap, supplied)", link=A)
boss_a = G.SG_A0 + sg["case"][2]
acyl(A, "black", "arm_sg90_boss", sg["boss_d"] / 2 - 0.4, "X", (0, 0, PZ), ax(boss_a), ax(boss_a + sg["boss_h"]))
PINSET = [acyl(A, "metal", "arm_sg90_spline", sg["spline_d"] / 2, "X", (0, 0, PZ), ax(boss_a + sg["boss_h"]),
               ax(G.SG_A0 + sg["top"]))]
# pinion (16 T) with the trimmed SG90 horn in its back pocket
p0, p1 = G.PIN_A
PN = "arm_pinion"
profile(A, "petg", PN, G.pinion_profile(), "X", ax(p0), p1 - p0)
acyl_op(PN, 3.7, "X", (0, 0, PZ), ax(p0 - 0.5), ax(p0 + 4.2), "cut", "pin_horn_pocket")
box_op(PN, (ax(p0 - 0.5), ax(p0 + 2.2), -2.2, 2.2, nz(0), nz(6.2)), "cut", "pin_horn_slot")
acyl_op(PN, 1.2, "X", (0, 0, PZ), ax(p0 - 1), ax(p1 + 1), "cut", "pin_screw")
acyl_op(PN, 2.25, "X", (0, 0, PZ), ax(p1 - 1.5), ax(p1 + 1), "cut", "pin_cbore")
PINSET += [PN, ring(A, "white", "arm_sg90_horn", 3.5, 2.4, "X", (0, 0, PZ), ax(boss_a + sg["boss_h"] + 0.1),
                    ax(p0 + 4.1)),
           box(A, "white", "arm_sg90_horn_arm", (ax(p0 + 0.2), ax(p0 + 2.0), -2.0, 2.0, nz(3.5), nz(5.8)))]
PINSET.append(screw("M2", 4, "pan", (ax(p1 - 1.5), 0, PZ), "-X", "SG90 horn screw through the pinion (supplied)", link=A))
# head cover (separate print)
c0, c1 = G.COVER_A
HC = "arm_head_cover"
box(A, "petg", HC, (ax(c0), ax(c1), -G.HEAD_Y, G.HEAD_Y, nz(-G.HEAD_N), nz(G.HEAD_N)))
acyl_op(HC, 3.0, "X", (0, 0, PZ), ax(c0 - 1), ax(c1 + 1), "cut", "cover_access")
for yy in (-15.0, 15.0):
    acyl_op(HC, 1.2, "X", (0, yy, PZ), ax(c0 - 1), ax(c1 + 1), "cut", f"cover_hole{yy:.0f}")
    screw("M2", 8, "pan", (ax(c1), yy, PZ), "-X", "head cover to gripper head (self-tap)", link=A)
stage()

# ================================================================== 7. fingers: rack + finger (carriage + pad) per side
hg = G.GAP_HOME / 2
FINGER = {}
for tag, s in (("l", 1), ("r", -1)):
    FL = f"finger_{tag}"
    RK = f"{FL}_rack"
    if s > 0:
        profile(FL, "petg", RK, G.rack_profile(), "X", ax(G.RACK_A[0]), G.RACK_A[1] - G.RACK_A[0])
        ly0, ly1 = G.lug_y(G.GAP_HOME)
        lz = G.RACK_N + 1.25 + G.RACK_BODY
        box_op(RK, (ax(G.RACK_A[0] + 1.0), ax(G.RACK_A[1] - 1.0), ly0, ly1, nz(lz - 0.5), nz(lz + G.LUG["h"])), "join",
               "rack_lug")
    else:   # the right rack is the left one turned 180 deg about the arm axis
        move(["finger_l_rack"], "copy_rack_r", axis=(1, 0, 0), deg=180, origin=(0, 0, PZ), copy=True,
             new_names=[RK], link=lambda n: "finger_r")
    FB = f"{FL}_finger"
    cn0, cn1 = G.CARRIAGE_N[tag]
    ca0, ca1 = G.CARRIAGE_A
    yi, yo = sorted((s * hg, s * (hg + G.CARRIAGE_T)))
    box(FL, "petg", FB, (ax(ca0), ax(ca1), yi, yo, nz(cn0), nz(cn1)))
    pa0, pa1 = G.PAD["a"]
    pn0, pn1 = G.PAD["n"]
    yp0, yp1 = sorted((s * hg, s * (hg + G.PAD["t"])))
    box_op(FB, (ax(pa0), ax(pa1), yp0, yp1, nz(pn0), nz(pn1 + 0.5)), "join", f"{FB}_pad")
    rn0, rn1 = sorted((s * (G.RACK_N - 1.2), s * (G.RACK_N + 1.25 + G.RACK_BODY + 0.2)))
    ry0, ry1 = sorted((s * (hg - 1.0), s * (hg + G.RACK_IN_CARRIAGE + 0.2)))
    box_op(FB, (ax(G.RACK_A[0] - 0.2), ax(G.RACK_A[1] + 0.2), ry0, ry1, nz(rn0), nz(rn1)), "cut", f"{FB}_pocket")
    py = s * (hg + G.RACK_PIN)
    acyl_op(FB, 1.1, "Z", (ax(G.A_G), py, 0), nz(cn1 - 10), nz(cn1 + 1), "cut", f"{FB}_pin")
    screw("M2", 8, "pan", (ax(G.A_G), py, nz(cn1)), "-Z", "rack to finger carriage (self-tap)", link=FL)
    FINGER[tag] = [b for b, (l, g) in bodies.items() if l == FL]
acyl_op("finger_l_rack", 0.8, "Z", (ax(G.A_G), hg + G.RACK_PIN, 0), nz(G.RACK_N - 2), nz(G.RACK_N + 6), "cut", "rack_l_pilot")
acyl_op("finger_r_rack", 0.8, "Z", (ax(G.A_G), -(hg + G.RACK_PIN), 0), nz(-G.RACK_N - 6), nz(-G.RACK_N + 2), "cut",
        "rack_r_pilot")
stage()

# ================================================================== 8. appearance + export plan
by_group = {}
for name, (link, group) in bodies.items():
    by_group.setdefault(group, []).append(name)
stages.append([{"command": "appearance.assign", "params": dict({"bodies": names, "color": GROUPS[g]},
                                                               **({"opacity": ACRYLIC_OPACITY} if g == "acrylic" else {}))}
               for g, names in by_group.items()])

links = {}
for name, (link, group) in bodies.items():
    links.setdefault(link, {}).setdefault(group, []).append(name)
PRINTED = {   # print-list part -> (body, qty)
    "motor_cradle": ("chassis_clamp_cradle_l", 2), "motor_cap": ("chassis_clamp_cap_l", 2),
    "servo_gear": ("chassis_servo_gear", 1), "arm": ("arm_arm", 1), "head_cover": ("arm_head_cover", 1),
    "pinion": ("arm_pinion", 1), "rack": ("finger_l_rack", 2), "finger_l": ("finger_l_finger", 1),
    "finger_r": ("finger_r_finger", 1), "tail_arm": ("chassis_tail_l", 2),
}
exp = [{"command": "save", "params": {"path": f"{SC_DIR}/tracked_bot.sc"}}]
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
exp.append({"command": "export", "params": {"path": f"{SC_DIR}/step/tracked_bot.step"}})

# interference poses: arm to its hard stops x fingers to theirs (+ grip/carry with the fingers open)
ARM_BODIES = [b for b, (l, g) in bodies.items() if l in ("arm", "finger_l", "finger_r")]
# pose checks: every moving body against every chassis body except the chassis fasteners (checked at home)
POSE_BODIES = ARM_BODIES + [b for b, (l, g) in bodies.items() if l not in ("arm", "finger_l", "finger_r")
                            and not re.search(r"_(screw|nut|washer)_\d+(_r)?$", b)]
POSES = {}
for phi in G.ARM_HARD:
    for gap in G.GAP_HARD:
        POSES[f"arm{phi:+.0f}_gap{gap:.0f}"] = (phi, gap)
POSES["grip_gap74"] = (G.GRIP_POSES["grip"], G.GAP_HARD[1])
for pname, (phi, gap) in POSES.items():
    q = (gap - G.GAP_HOME) / 2        # +q opens: finger_l moves +y
    fwd, back = [], []
    if q:
        fwd += [{"command": "solid.move", "params": {"bodies": FINGER["l"], "translate": [0, q, 0],
                                                     "name": f"pose_{pname}_fl"}},
                {"command": "solid.move", "params": {"bodies": FINGER["r"], "translate": [0, -q, 0],
                                                     "name": f"pose_{pname}_fr"}}]
        back = [{"command": "solid.move", "params": {"bodies": FINGER["l"], "translate": [0, -q, 0],
                                                     "name": f"unpose_{pname}_fl"}},
                {"command": "solid.move", "params": {"bodies": FINGER["r"], "translate": [0, q, 0],
                                                     "name": f"unpose_{pname}_fr"}}]
        # the upper (left) rack moves +y when the pinion turns about -X (its teeth at the top move +y)
        a = math.degrees(q / G.R_PINION)
        fwd.append({"command": "solid.move", "params": {"bodies": PINSET, "axis": [-1, 0, 0], "angle": f"{a} deg",
                                                        "origin": [0, 0, PZ], "name": f"pose_{pname}_pinion"}})
        back.insert(0, {"command": "solid.move", "params": {"bodies": PINSET, "axis": [-1, 0, 0], "angle": f"{-a} deg",
                                                            "origin": [0, 0, PZ], "name": f"unpose_{pname}_pinion"}})
    if phi:
        sa = -phi * G.R_ARM / G.R_SERVO
        fwd.append({"command": "solid.move", "params": {"bodies": GEARSET, "axis": [0, -1, 0], "angle": f"{sa} deg",
                                                        "origin": [G.SERVO_X, 0, PZ], "name": f"pose_{pname}_gear"}})
        back.insert(0, {"command": "solid.move", "params": {"bodies": GEARSET, "axis": [0, -1, 0], "angle": f"{-sa} deg",
                                                            "origin": [G.SERVO_X, 0, PZ], "name": f"unpose_{pname}_gear"}})
        fwd.append({"command": "solid.move", "params": {"bodies": ARM_BODIES, "axis": [0, -1, 0], "angle": f"{phi} deg",
                                                        "origin": [PX, 0, PZ], "name": f"pose_{pname}_arm"}})
        back.insert(0, {"command": "solid.move", "params": {"bodies": ARM_BODIES, "axis": [0, -1, 0],
                                                            "angle": f"{-phi} deg", "origin": [PX, 0, PZ],
                                                            "name": f"unpose_{pname}_arm"}})
    cmds = fwd + [{"command": "inspect.interference", "params": {"budget_s": 300, "bodies": POSE_BODIES}}] + back
    json.dump({"commands": cmds}, open(os.path.join(OUT, f"tracked_pose_{pname}.json"), "w"))

# USB / barrel-jack access: plug-sized probes from 0.2 mm behind each jack to x -160 (out past the robot's rear),
# against every body; then removed again (2 x undo)
_ux0, _ux1 = -160.0, mx0 - 6 - 0.2
probes = [("probe_usb_plug", 18.0, 16.0, my0 + 38.1), ("probe_jack_plug", 12.0, 12.0, my0 + 7.6)]
cmds = [{"command": "solid.box", "params": {"length": _ux1 - _ux0, "width": w, "height": h,
                                             "center": [(_ux0 + _ux1) / 2, yc, zp + 7.1], "operation": "new",
                                             "name": n, "body_name": n}} for n, w, h, yc in probes]
cmds += [{"command": "inspect.interference", "params": {"budget_s": 600}}] + [{"command": "undo", "params": {}}] * 2
json.dump({"commands": cmds}, open(os.path.join(OUT, "tracked_pose_usb_access.json"), "w"))

os.makedirs(OUT, exist_ok=True)
for f in os.listdir(OUT):
    if f.startswith("tracked_build_") and f.endswith(".json"):
        os.remove(os.path.join(OUT, f))
for i, st in enumerate(stages):
    json.dump({"commands": st}, open(os.path.join(OUT, f"tracked_build_{i + 1}.json"), "w"))
json.dump({"commands": exp}, open(os.path.join(OUT, "tracked_export.json"), "w"))
json.dump({"groups": {g: [round(c / 255, 3) for c in v] for g, v in GROUPS.items()},
           "bodies": {n: {"link": l, "group": g} for n, (l, g) in bodies.items()},
           "links": {l: {g: b for g, b in gs.items()} for l, gs in links.items()},
           "expect_volume": expect, "printed": {k: {"body": v[0], "qty": v[1]} for k, v in PRINTED.items()},
           "purchased_mass_g": PURCHASED_MASS, "acrylic_opacity": ACRYLIC_OPACITY, "poses": POSES, "pinset": PINSET, "gearset": GEARSET},
          open(os.path.join(OUT, "tracked_bodies.json"), "w"), indent=1)

# fastener / hardware counts (from the CAD)
count = {}
for f in fasteners:
    key = (f["kind"], f["size"], f.get("head", ""))
    count.setdefault(key, {"qty": 0, "where": set()})
    count[key]["qty"] += 1
    count[key]["where"].add(f["where"])
rows = [dict(kind=k[0], size=k[1], head=k[2], qty=v["qty"], where=sorted(v["where"])) for k, v in sorted(count.items())]
os.makedirs(os.path.join(CAD, "fab"), exist_ok=True)
json.dump({"note": "counted by cad/tools/build_tracked_bot.py from the CAD fasteners (buy ~20 % spare M3 screws/nuts)",
           "items": rows}, open(os.path.join(CAD, "fab", "fasteners.json"), "w"), indent=1)
print(len(stages), "stages;", len(bodies), "bodies;", sum(len(s) for s in stages), "steps;",
      "plates:", {k: round(v.area() * G.T) for k, v in PLATES.items()})
for r in rows:
    print(f"  {r['qty']:3d} x {r['kind']:13s} {r['size']:44s} {r['head']}")
