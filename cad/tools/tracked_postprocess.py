"""Post-process the TRACKED bot CAD exports (pure python 3, no deps).

usage: python3 cad/tools/tracked_postprocess.py RAW_DIR BODIES_JSON
  RAW_DIR      = the SolidCraft export folder (tracked_bot/ with stl/, parts/, print_raw/)
  BODIES_JSON  = tracked_bodies.json written by build_tracked_bot.py

Writes into cad/tracked_bot/:
  fab/print/<part>.stl      print-ready STLs (part on the bed in its print orientation, mm)
  fab/print_list.json       qty, volume, filament, time, settings per printed part
  manifest.json             links, joints + limits, colours, visual_parts, masses, CoM (+ with the gripper payload),
                            sensors, sim hints
  tracked_bot.glb           light preview (decimated meshes, metres, Y up, acrylic translucent)
The link STLs (stl/, stl/parts/) are decimated beforehand with process_stl.py (see cad/tracked_bot/README.md).
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fablib  # noqa: E402
import tracked_geom as G  # noqa: E402
from decimate import bbox, decimate, read_stl, signed_volume, write_stl  # noqa: E402

RAW = sys.argv[1]
BODIES = json.load(open(sys.argv[2]))
OUT = os.path.join(os.path.dirname(HERE), "tracked_bot")
PETG = 1.27   # g/cm3

# ------------------------------------------------------------------ print-ready STLs (proper rotations only)
XD = -G.X_AX
yc_clamp = sum(G.CLAMP_Y) / 2
PRINT = {
    # part: (transform of an assembled point, settings)
    "motor_cradle": (lambda p: (p[0] - XD, p[1] - yc_clamp, p[2] - G.CLAMP_Z[0]),
                     "flat bottom down, pocket up, no supports; 4 perimeters, 40 % gyroid; 4 x M3 heat-set inserts"),
    "motor_cap": (lambda p: (p[0] - XD, -(p[1] - yc_clamp), G.CLAMP_Z[1] - p[2]),
                  "top face down, pocket up, no supports; 4 perimeters, 40 % gyroid"),
    "servo_gear": (lambda p: (p[0] - G.SERVO_X, p[2] - G.PZ, -p[1] + G.GEAR_Y[1]),
                   "screw counterbore face down, horn pocket up; 0.12 mm layers, 100 % infill (gear teeth)"),
    "arm": (lambda p: (p[0] - G.PX, p[2] - G.PZ, -p[1] + G.HUB_Y),
            "stop-disc end down (hub axis vertical), tree supports under the head housing only; 0.16 mm layers, "
            "4 perimeters, 40 % gyroid; heat-set insert for the stop pin; ream the 623ZZ seats to a press fit"),
    "head_cover": (lambda p: (p[2] - G.PZ, p[1], G.PX + G.COVER_A[1] - p[0]), "flat, no supports, 100 % infill"),
    "pinion": (lambda p: (p[2] - G.PZ, p[1], G.PX + G.PIN_A[1] - p[0]),
               "screw counterbore face down, horn pocket up; 0.12 mm layers, 100 % infill"),
    "rack": (lambda p: (p[1], p[2] - G.PZ, p[0] - G.PX - G.RACK_A[0]),
             "on its side (teeth profile up), no supports; 0.12 mm layers, 100 % infill; print 2"),
    "finger_l": (lambda p: (p[0] - G.PX, -(p[2] - G.PZ), p[1] - G.GAP_HOME / 2),
                 "pad face down, no supports; 4 perimeters, 40 % gyroid; glue 1 mm rubber to the pad"),
    "finger_r": (lambda p: (p[0] - G.PX, p[2] - G.PZ, -p[1] - G.GAP_HOME / 2),
                 "pad face down, no supports; 4 perimeters, 40 % gyroid; glue 1 mm rubber to the pad"),
    "tail_arm": (lambda p: (p[0], -p[2], p[1] - G.TAIL_Y[0]),
                 "flat, wall side down, no supports; 4 perimeters, 60 % gyroid; print 2 (identical: the right arm "
                 "is the left one flipped)"),
}
os.makedirs(os.path.join(OUT, "fab", "print"), exist_ok=True)
for f in os.listdir(os.path.join(OUT, "fab", "print")):
    if f.endswith(".stl"):
        os.remove(os.path.join(OUT, "fab", "print", f))
print_rows = []
for part, (tf, note) in PRINT.items():
    qty = BODIES["printed"][part]["qty"]
    tris = read_stl(os.path.join(RAW, "print_raw", f"{part}.stl"))
    moved = [tuple(tf(v) for v in t) for t in tris]
    zmin = min(v[2] for t in moved for v in t)
    moved = [tuple((v[0], v[1], v[2] - zmin) for v in t) for t in moved]
    assert signed_volume(moved) > 0, part      # proper rotations keep the winding
    d = decimate(moved, 0.005)
    write_stl(os.path.join(OUT, "fab", "print", f"{part}.stl"), d, f"tracked_bot {part} print-ready mm".encode())
    vol = signed_volume(d) / 1000.0   # cm3
    mn, mx = bbox(d)
    solid = "100 %" in note
    grams = vol * PETG * (1.0 if solid else 0.6)
    print_rows.append(dict(part=part, qty=qty, volume_cm3=round(vol, 2), grams_each=round(grams, 1),
                           minutes_each=round(max(10.0, grams / 10.0 * 60.0)),
                           size_mm=[round(mx[k] - mn[k], 1) for k in range(3)], settings=note))
    print(f"print {part:13s} x{qty} {vol:6.2f} cm3 ~{grams:5.1f} g  bbox {[round(mx[k]-mn[k],1) for k in range(3)]}")
json.dump({"material": "PETG", "density_g_cm3": PETG,
           "note": "grams = volume x density x 0.6 (walls + 40 % infill) or x 1.0 for 100 % infill parts; "
                   "minutes ~ 10 g/h on a 0.4 mm nozzle (estimate)",
           "total_g": round(sum(r["grams_each"] * r["qty"] for r in print_rows), 1),
           "total_min": round(sum(r["minutes_each"] * r["qty"] for r in print_rows)),
           "parts": print_rows},
          open(os.path.join(OUT, "fab", "print_list.json"), "w"), indent=1)

# ------------------------------------------------------------------ masses
groups = BODIES["groups"]
links = BODIES["links"]
# material groups: mass = volume x density from the CAD; component groups (servo / board / battery envelopes) are
# replaced by the itemised datasheet masses below at their CAD positions
DENS = {"acrylic": 1.19, "petg": PETG * 0.6, "steel": 7.8, "nylon": 1.15, "brass": 8.4 * 0.45, "white": 1.05}
COMPONENT_GROUPS = {"metal", "black", "pcb_blue", "pcb_green", "purple", "blue", "battery", "red"}
MPX = (G.SERVO_CASE_X[0] + G.SERVO_CASE_X[1]) / 2
ITEMS = {   # link: [(name, grams, (x, y, z) mm)]
    "chassis": [
        ("N20 gearmotor + encoder (left, rear)", 12.0, (-G.X_AX, 33.0, G.Z_AX)),
        ("N20 gearmotor + encoder (right, front)", 12.0, (G.X_AX, -33.0, G.Z_AX)),
        ("3S 1200 mAh LiPo", G.BATTERY["mass"], (G.BATTERY["center"][0], 0.0, G.BATT_Z0 + 12.0)),
        ("TB6612FNG breakout", 3.0, (G.TB6612["center"][0], 0.0, 22.0)),
        ("LM2596 logic 5 V", 12.0, (G.BUCKS["logic"][0], G.BUCKS["logic"][1], 52.0)),
        ("LM2596 servo 6 V", 12.0, (G.BUCKS["servo"][0], G.BUCKS["servo"][1], 52.0)),
        ("MPU-6050 GY-521", 2.0, (G.MPU_C[0], G.MPU_C[1], 49.0)),
        ("HC-05", 4.0, (G.HC05_C[0], G.HC05_C[1], 50.0)),
        ("Arduino Mega 2560", 37.0, (G.MEGA_ORIGIN[0] + G.MEGA_L / 2, G.MEGA_ORIGIN[1] + G.MEGA_W / 2,
                                      G.DECK_Z + G.T + G.MEGA_STANDOFF + 3.0)),
        ("HC-SR04", G.HCSR04["mass"], (G.MAST_X, 0.0, G.SONAR_Z)),
        ("MG90S shoulder servo", G.MG90S["mass"], (MPX, G.SERVO_BOTTOM_Y + 11.4, G.PZ)),
        ("switch, button, LED, buzzer", 12.0, (-42.0, 0.0, 118.0)),
        ("wiring, connectors, XT60, tape (estimate)", 30.0, (0.0, 0.0, 60.0)),
    ],
    "arm": [("SG90 gripper servo", G.SG90["mass"],
             (G.PX + G.SG_A0 + G.SG90["case"][2] / 2, (G.SG_CASE_Y[0] + G.SG_CASE_Y[1]) / 2, G.PZ))],
}


def mesh_mass(path, dens):
    return fablib.mesh_mass(path, dens, read_stl, signed_volume)


man_links = {}
for link, gs in links.items():
    entry = {"stl": f"stl/{link}.stl", "step": f"step/{link}.step"}
    main_group = max(gs, key=lambda g: len(gs[g]))
    entry["color"] = groups[main_group]
    mass, lc, vp, items = 0.0, [0.0, 0.0, 0.0], {}, []
    for g in gs:
        p = os.path.join(OUT, "stl", "parts", f"{link}__{g}.stl") if len(gs) > 1 else os.path.join(OUT, "stl", f"{link}.stl")
        if len(gs) > 1:
            vp[g] = {"stl": f"stl/parts/{link}__{g}.stl", "color": groups[g]}
            if g == "acrylic":
                vp[g]["opacity"] = BODIES.get("acrylic_opacity", 0.62)   # frosted perspex
        if g in COMPONENT_GROUPS and link in ITEMS:
            continue
        dens = DENS.get(g, 1.2)
        if link.startswith("track"):
            dens = 1.1           # silicone
        m, com = mesh_mass(p, dens)
        mass += m
        for k in range(3):
            lc[k] += m * com[k]
    for name, m, pos in ITEMS.get(link, []):
        items.append({"item": name, "g": m, "pos_mm": list(pos)})
        mass += m
        for k in range(3):
            lc[k] += m * pos[k]
    lc = [v / mass for v in lc]
    if vp:
        entry["visual_parts"] = vp
    if items:
        entry["itemised_components"] = items
    entry["mass_kg_estimate"] = round(mass / 1000.0, 4)
    entry["com_mm"] = [round(v, 1) for v in lc]
    man_links[link] = entry


def rot_arm(p, phi):
    """Point of the arm frame (built at phi = 0) rotated to phi about the pivot (+phi raises the arm)."""
    a, n = p[0] - G.PX, p[2] - G.PZ
    x, z = G.arm_to_world(a, n, phi)
    return (x, p[1], z)


def total_com(phi=0.0, gap=G.GAP_HOME, payload=False):
    m_tot, c = 0.0, [0.0, 0.0, 0.0]
    for link, e in man_links.items():
        m = e["mass_kg_estimate"] * 1000.0
        p = list(e["com_mm"])
        if link in ("finger_l", "finger_r"):
            p[1] += (gap - G.GAP_HOME) / 2 * (1 if link == "finger_l" else -1)
        if link in ("arm", "finger_l", "finger_r"):
            p = rot_arm(p, phi)
        m_tot += m
        for k in range(3):
            c[k] += m * p[k]
    if payload:
        m = G.PAYLOAD["mass"]
        x, z = G.arm_to_world(G.A_G, G.N_G, phi)
        m_tot += m
        c[0] += m * x
        c[2] += m * z
    return m_tot, [v / m_tot for v in c]


def tip_margins(com):
    """Static tip-over angles (deg) about the support edges: track contact x +-X_AX (where the tracks leave the
    ground), y +-Y_TRK outer edge (side tipping); backward_on_tail: about the rear tail skid, which catches the
    robot at TAIL_LIMIT_DEG nose-up."""
    x, y, z = com
    return {"forward": round(math.degrees(math.atan2(G.X_AX - x, z)), 1),
            "backward": round(math.degrees(math.atan2(G.X_AX + x, z)), 1),
            # backward past the track edge the robot lands on the tail skid at TAIL_LIMIT_DEG; it only goes over
            # when the CoM passes above the skid
            "backward_on_tail": round(math.degrees(math.atan2(x - G.TAIL_SKID_X, z - G.TAIL_SKID_Z)), 1),
            "sideways": round(math.degrees(math.atan2(G.Y_TRK[1] - abs(y), z)), 1)}


# ------------------------------------------------------------------ sim colliders (convex pieces enclosing the CAD)
def _box(name, x0, x1, y0, y1, z0, z1):
    return {"name": name, "kind": "box", "center": [round((x0 + x1) / 2, 2), round((y0 + y1) / 2, 2),
                                                    round((z0 + z1) / 2, 2)],
            "size": [round(x1 - x0, 2), round(y1 - y0, 2), round(z1 - z0, 2)]}


def _prism(name, axis, a0, a1, poly):
    """Convex polygon in the plane normal to axis ('y': (x, z), 'x': (y, z)) extruded a0..a1 along axis."""
    return {"name": name, "kind": "prism", "axis": axis, "range": [a0, a1],
            "poly": [[round(u, 2), round(v, 2)] for u, v in poly]}


def chassis_colliders():
    T, out = G.T, []
    sp = [(-G.SIDE_X, 22.0), (-G.SIDE_X + 5.0, 11.0), (G.SIDE_X - 5.0, 11.0), (G.SIDE_X, 22.0), (G.SIDE_X, G.DECK_Z),
          (-G.SIDE_X, G.DECK_Z)]
    q0 = G.ROOF_Q0
    ra = math.radians(G.ROOF_ANG)
    q1 = (q0[0] + G.ROOF_LEN * math.cos(ra), q0[1] + G.ROOF_LEN * math.sin(ra))
    nrm = (-math.sin(ra), math.cos(ra))
    up = T + 6.0          # roof plate + the switch / button caps above it
    zb = G.DECK_Z + T
    for s, t in ((1, "l"), (-1, "r")):
        out.append(_prism(f"side_panel_{t}", "y", *sorted((s * G.SP_IN, s * G.SP_OUT)), sp))
        out.append(_prism(f"wall_{t}_low", "y", *sorted((s * G.WALL_Y, s * (G.WALL_Y + T))),
                          [(q0[0], zb), (G.WALL_X1, zb), (G.WALL_X1, 70.0), (56.0, G.WALL_TOP), (q0[0], G.WALL_TOP)]))
        out.append(_prism(f"wall_{t}_high", "y", *sorted((s * G.WALL_Y, s * (G.WALL_Y + T))),
                          [(q0[0], G.WALL_TOP), (-14.0, G.WALL_TOP), q1, q0]))
        xm = -s * G.X_AX       # left motor at the rear, right at the front
        out.append(_box(f"motor_clamp_{t}", xm - G.CLAMP_X - 0.5, xm + G.CLAMP_X + 0.5,
                        *sorted((s * (G.MOTOR_INNER_Y - 0.5), s * (G.Y_DRV[0] - 0.3))), G.CLAMP_Z[0], G.CLAMP_Z[1] + 2.0))
        xi = -xm               # idler shoulder bolt: nut inside the panel to the head in the idler
        out.append(_box(f"idler_bolt_{t}", xi - 3.5, xi + 3.5, *sorted((s * (G.SP_IN - 5.5), s * G.Y_BOLT_HEAD[1])),
                        G.Z_AX - 3.5, G.Z_AX + 3.5))
    tx = G.TB6612["center"][0]
    out.append(_box("tb6612", tx - 10.5, tx + 10.5, -10.5, 10.5, G.BELLY_Z + T, G.BELLY_Z + T + 11.5))
    out.append(_box("belly", -G.BELLY_X, G.BELLY_X, -G.BELLY_Y, G.BELLY_Y, G.BELLY_Z, G.BELLY_Z + T))
    out.append(_box("deck", -G.DECK_X, G.DECK_X, -G.DECK_Y, G.DECK_Y, G.DECK_Z, zb))
    dn = 19.0             # switch / button bodies under the roof
    out.append(_prism("roof_bridge", "y", -(G.WALL_Y + T + 2.0), G.WALL_Y + T + 2.0,
                      [(q0[0] - dn * nrm[0], q0[1] - dn * nrm[1]), (q1[0] - dn * nrm[0], q1[1] - dn * nrm[1]),
                       (q1[0] + up * nrm[0], q1[1] + up * nrm[1]), (q0[0] + up * nrm[0], q0[1] + up * nrm[1])]))
    out.append(_box("mast_bridge", G.TOP_X0, G.TOP_X1, -G.WALL_Y, G.WALL_Y, G.TOP_Z, G.TOP_Z + T))
    H = G.MAST_HALF
    z0 = G.TOP_Z + T
    out.append(_prism("sonar_mast", "x", G.MAST_X, G.MAST_X + T,
                      [(-H, z0), (H, z0), (H, G.MAST_TOP - 8), (H - 8, G.MAST_TOP), (-H + 8, G.MAST_TOP),
                       (-H, G.MAST_TOP - 8)]))
    out.append(_box("sonar", G.MAST_X - 9.5, G.MAST_X + G.T + G.HCSR04["can_l"], -22.5, 22.5, G.SONAR_Z - 10,
                    G.SONAR_Z + 10))
    mx0, my0 = G.MEGA_ORIGIN
    zp = zb + G.MEGA_STANDOFF
    out.append(_box("mega", mx0 - 6.0, mx0 + G.MEGA_L, my0, my0 + G.MEGA_W, zb, zp + 12.6))
    L_, W_ = G.LM2596["board"][:2]
    for k, (ux, uy) in G.BUCKS.items():
        out.append(_box(f"buck_{k}", ux - L_ / 2, ux + L_ / 2 + 0.5, uy - W_ / 2, uy + W_ / 2, zb, zb + 12.6))
    hx, hy = G.HC05_C
    out.append(_box("hc05", hx - 18.5, hx + 18.5, hy - 8, hy + 8, zb, zb + 5.0))
    mx, my = G.MPU_C
    out.append(_box("imu", mx - 10.5, mx + 10.5, my - 8, my + 8, zb, zb + 3.5))
    sx0, sx1 = G.SERVO_CASE_X
    xc = (sx0 + sx1) / 2
    out.append(_box("mg90s", xc - G.MG90S["flange_l"] / 2, xc + G.MG90S["flange_l"] / 2, G.SERVO_BOTTOM_Y - 2.0,
                    -G.WALL_Y, G.PZ - G.MG90S["case"][1] / 2, G.PZ + G.MG90S["case"][1] / 2))
    out.append(_box("shoulder_gear", G.SERVO_X - 9.5, G.SERVO_X + 9.5, G.GEAR_Y[0] - 1.0, G.GEAR_Y[1] + 0.2, G.PZ - 9.5,
                    G.PZ + 9.5))
    out.append(_box("arm_axle_nuts", G.PX - 3.0, G.PX + 3.0, -(G.WALL_Y + T + 4.0), G.WALL_Y + T + 4.0, G.PZ - 3.0,
                    G.PZ + 3.0))
    mount, strut = G.tail_polys()
    for s, t in ((1, "l"), (-1, "r")):          # rear anti-tip tail arms (+ the M3 heads / nuts on the mount)
        y0, y1 = sorted((s * G.TAIL_Y[0], s * G.TAIL_Y[1]))
        out.append(_prism(f"tail_{t}_mount", "y", *sorted((s * (G.WALL_Y - 2.6), s * (G.TAIL_Y[1] + 2.0))), mount))
        out.append(_prism(f"tail_{t}_strut", "y", y0, y1, strut))
    return out


def gripper_colliders():
    """Arm + fingers at the home gap, arm frame (a, y, n) in mm."""
    hg = G.GAP_HOME / 2
    b = [_box("hub", -G.HUB_R, G.HUB_R, -G.HUB_Y, G.HUB_Y, -G.HUB_R, G.HUB_R),
         _box("stop_disc", -13.5, 13.5, G.STOP_DISC["y"][0], G.STOP_DISC["y"][1], -13.5, 13.5),
         _box("sector", -13.0, 13.0, G.SECTOR_Y[0], G.SECTOR_Y[1], -13.0, 13.0),
         _box("rails", -3.0, G.RAIL_A[1], -G.RAIL_Y, G.RAIL_Y, -G.RAIL_N[1], G.RAIL_N[1]),
         _box("head", G.HEAD_A[0], G.COVER_A[1] + 1.5, -G.HEAD_Y, G.HEAD_Y, -G.HEAD_N, G.HEAD_N),
         _box("sg90_case", G.SG_A0 - 0.3, G.SG_A0 + G.SG90["top"], G.SG_CASE_Y[0] - 0.3, G.SG_CASE_Y[1] + 0.3, -6.4, 6.4),
         _box("sg90_flange", G.SG_FLANGE_A[0] - 0.3, G.SG_FLANGE_A[1] + 1.6,
              (G.SG_CASE_Y[0] + G.SG_CASE_Y[1]) / 2 - G.SG90["flange_l"] / 2 - 0.3,
              (G.SG_CASE_Y[0] + G.SG_CASE_Y[1]) / 2 + G.SG90["flange_l"] / 2 + 0.3, -6.4, 6.4)]
    for s, t in ((1, "l"), (-1, "r")):
        cn0, cn1 = G.CARRIAGE_N[t]
        b.append(_box(f"carriage_{t}", G.CARRIAGE_A[0], G.CARRIAGE_A[1], *sorted((s * hg, s * (hg + G.CARRIAGE_T))),
                      cn0, cn1 + (1.5 if s > 0 else 0.0)))
        rn = sorted((s * (G.RACK_N - 1.3), s * (G.RACK_N + 1.25 + G.RACK_BODY + G.LUG["h"] + 0.2)))
        b.append(_box(f"rack_{t}", G.RACK_A[0] - 0.3, G.RACK_A[1] + 0.3,
                      *sorted((s * G.rack_inner_y(G.GAP_HOME), s * (hg + G.RACK_IN_CARRIAGE))), *rn))
        b.append(_box(f"pad_{t}", G.PAD["a"][0], G.PAD["a"][1], *sorted((s * hg, s * (hg + G.PAD["t"]))),
                      G.PAD["n"][0], G.PAD["n"][1] + 0.5))
    return b


m0, com0 = total_com()
balance = {}
for name, (phi, gap, pay) in {"home (arm level, gap 58)": (0.0, G.GAP_HOME, False),
                              "grip on the ground, holding the payload": (G.GRIP_POSES["grip"], 46.0, True),
                              "carry (arm +28 deg), holding the payload": (G.GRIP_POSES["carry"], 46.0, True),
                              "stow (arm +32 deg), empty": (G.GRIP_POSES["stow"], G.GAP_HOME, False),
                              "arm at the lower hard stop, payload": (G.ARM_HARD[0], 46.0, True)}.items():
    m, c = total_com(phi, gap, pay)
    balance[name] = {"phi_deg": phi, "gap_mm": gap, "mass_kg": round(m / 1000.0, 3), "com_mm": [round(v, 1) for v in c],
                     "com_inside_contact_patch": abs(c[0]) < G.X_AX and abs(c[1]) < G.Y_TRK[1],
                     "static_tip_angle_deg": tip_margins(c)}
    print(f"{name:45s} m {m / 1000:.3f} kg  CoM {[round(v, 1) for v in c]}  tip {tip_margins(c)}")

# ------------------------------------------------------------------ joints
joints = {}
for s, tag in ((1, "l"), (-1, "r")):
    yc = s * G.YC
    xs = -s * G.X_AX            # left drive sprocket at the rear, right one at the front
    for name, x in (("sprocket", xs), ("idler", -xs)):
        joints[f"{name}_{tag}"] = {"type": "revolute", "parent": "chassis", "child": f"{name}_{tag}", "axis": [0, 1, 0],
                                   "origin_mm": [round(x, 3), round(yc, 3), G.Z_AX], "driven": name == "sprocket",
                                   "continuous": True,
                                   "note": "+q about +Y = the track's top run moves backward = robot forward"}
    joints[f"track_{tag}"] = {"type": "fixed", "parent": "chassis", "child": f"track_{tag}",
                              "note": "silicone track band is visual; see sim_hints for the contact model"}
num = G.shoulder_numbers()
joints["arm"] = {"type": "revolute", "parent": "chassis", "child": "arm", "axis": [0, -1, 0],
                 "origin_mm": [G.PX, 0.0, G.PZ], "q_unit": "deg (arm elevation, 0 = level, + up)",
                 "limit_soft_deg": list(G.ARM_SOFT), "limit_hard_deg": list(G.ARM_HARD),
                 "poses_deg": {"home": G.ARM_HOME, **G.GRIP_POSES},
                 "drive": {"servo": "MG90S (chassis, right wall)", "servo_gear_teeth": G.SERVO_GEAR_Z,
                           "sector_teeth": G.SECTOR_Z, "module": G.GEAR_M,
                           "servo_deg_per_q": num["servo_deg_per_arm_deg"]},
                 "hard_stop": "M3 grub pin in the hub disc runs in an arc slot (r 9.5) of the left wall"}
for tag, s in (("l", 1), ("r", -1)):
    joints[f"finger_{tag}"] = {"type": "prismatic", "parent": "arm", "child": f"finger_{tag}", "axis": [0, s, 0],
                               "origin_mm": [G.PX, 0.0, G.PZ], "q_unit": "mm of finger travel from the home gap",
                               "mimic": None if tag == "l" else {"joint": "finger_l", "multiplier": 1.0},
                               "gap_mm": "gap = 58 + 2 q (joint frame = arm frame)",
                               "limit_soft_q_mm": [(G.GAP_SOFT[0] - G.GAP_HOME) / 2, (G.GAP_SOFT[1] - G.GAP_HOME) / 2],
                               "limit_hard_q_mm": [(G.GAP_HARD[0] - G.GAP_HOME) / 2, (G.GAP_HARD[1] - G.GAP_HOME) / 2]}
joints["finger_l"]["drive"] = {"servo": "SG90 (arm)", "pinion_teeth": G.PINION_Z, "module": G.GEAR_M,
                               "servo_deg_per_gap_mm": num["servo_deg_per_gap_mm"],
                               "hard_stops": "closing: carriages on the head side walls (gap 41); opening: rack lugs "
                                             "at the groove ends in the head (gap 74)"}

manifest = {
    "robot": "TRACKED (2016 rough-terrain mini tracked robot, rebuilt 2026: Pololu 30T tracks, staggered coaxial "
             "N20 drives, front gripper)",
    "units": "mm",
    "frame": "robot frame: origin on the ground midway between the two tracks, +X forward, +Y left, +Z up",
    "mesh_convention": "every STL is in the robot frame at the build pose (arm level, gap 58); in a URDF/USD give "
                       "each child link a visual origin of -(joint origin_mm)",
    "links": man_links,
    "joints": joints,
    "mass_kg_total_estimate": round(m0 / 1000.0, 3),
    "com_mm_estimate": [round(v, 1) for v in com0],
    "balance": balance,
    "payload": {"object": f"{G.PAYLOAD['cube']:.0f} mm cube", "mass_g": G.PAYLOAD["mass"],
                "grip_centre_arm_frame_mm": [G.A_G, G.N_G],
                "note": "gripped on two side faces, pads 30 x 30; centre at z 25 when resting on the ground"},
    "anti_tip_tail": {"note": "2 printed arms on the walls' outer faces, round skid behind the tracks: touches the "
                               "ground at limit_deg nose-up (the track's own back tip angle is ~43 deg; a climb over a "
                               "26 mm bump needs ~18 deg; the firmware aborts at 30 deg)",
                      "limit_deg": G.TAIL_LIMIT_DEG, "skid_center_mm": [G.TAIL_SKID_X, round(G.TAIL_SKID_Z, 2)],
                      "skid_radius_mm": G.TAIL_SKID_R, "y_mm": list(G.TAIL_Y)},
    "track": {
        "set": "Pololu 30T Track Set - White (#3035): 2 silicone tracks, 2 drive + 2 idler sprockets (dia 35)",
        "centre_distance_mm": G.C_DIST, "axle_z_mm": G.Z_AX, "outer_radius_mm": G.R_OUT,
        "pitch_radius_mm": round(G.R_PITCH, 3), "track_width_mm": G.POLOLU["track_w"],
        "track_centre_y_mm": G.YC, "track_y_mm": list(G.Y_TRK),
        "drive_x_mm": {"l": -G.X_AX, "r": G.X_AX}, "idler_x_mm": {"l": G.X_AX, "r": -G.X_AX},
        "mm_per_sprocket_rev": round(G.MM_PER_REV, 2),
        "mm_per_sprocket_rev_note": "estimate: 12 teeth x 9.44 mm pitch inferred from 30 links on 85 mm",
        "approach_height_mm": G.Z_AX,
        "ground_clearance_mm": {"belly_plate": G.BELLY_Z, "motor_clamps": G.CLAMP_Z[0], "side_panels": 11.0,
                                "motors": G.Z_AX - G.N20["gear_h"] / 2},
        "motor": "Olimex MG-12V-1:100-DE (N20, 12 V, 100:1, 7 PPR hall encoder, 3 mm D shaft) coaxial with the "
                 "drive sprocket: left track driven at the rear, right track at the front",
    },
    "sensors": {
        "sonar_hcsr04": {"origin_mm": [G.MAST_X + 11.9, 0.0, G.SONAR_Z], "dir": [1, 0, 0],
                         "transducers_y_mm": [-G.HCSR04["tx_dy"], G.HCSR04["tx_dy"]], "fov_deg": 30,
                         "range_mm": [20, 4000]},
        "imu_mpu6050": {"origin_mm": [G.MPU_C[0], G.MPU_C[1], G.DECK_Z + G.T + 2.6],
                        "axes": "X forward, Y left, Z up (GY-521 arrows)"},
    },
    "sim_hints": {
        "contact": "per side the lower run of the track loop (stadium, outer radius 19.5 about the two axles at x "
                   "+-42.5, z 19.5): 7 driven spheres/cylinders of radius 19.5 at x = -42.5 .. +42.5 approximate "
                   "it; all share the track's motor model (see sim/tracked/README.md)",
        "colliders": "chassis_colliders_mm: convex boxes / prisms that enclose every chassis part (plates, motors + "
                     "clamps, wing boards, Mega, MG90S, sonar); gripper_colliders_arm_frame_mm: arm + fingers (gap 58) "
                     "in the arm frame (a along the arm, y, n normal), rotate by the arm angle about the pivot",
        "chassis_colliders_mm": chassis_colliders(),
        "gripper_colliders_arm_frame_mm": gripper_colliders(),
    },
    "fab": {"dxf": "fab/dxf/*.dxf (4 mm clear cast acrylic)", "print": "fab/print/*.stl (PETG)",
            "fasteners": "fab/fasteners.json (counted from the CAD)", "print_list": "fab/print_list.json",
            "interference": "interference.json"},
}
json.dump(manifest, open(os.path.join(OUT, "manifest.json"), "w"), indent=1)
print("manifest: total %.3f kg, CoM %s" % (m0 / 1000.0, [round(v, 1) for v in com0]))

# ------------------------------------------------------------------ light GLB preview (metres, Y up)
meshes = []
for link, entry in man_links.items():
    if "visual_parts" in entry:
        for g, vp in entry["visual_parts"].items():
            meshes.append((f"{link}__{g}", os.path.join(OUT, vp["stl"]), vp["color"], vp.get("opacity", 1.0)))
    else:
        meshes.append((link, os.path.join(OUT, entry["stl"]), entry["color"], 1.0))
glb = fablib.write_glb(meshes, os.path.join(OUT, "tracked_bot.glb"), "slrc2016-avengers tracked_postprocess.py", read_stl)
print("glb: %d meshes, %.1f MB" % (len(meshes), len(glb) / 1e6))
