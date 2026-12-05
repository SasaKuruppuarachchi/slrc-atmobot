"""Post-process the MANUAL bot CAD exports (pure python 3, no deps).

usage: python3 cad/tools/manual_postprocess.py RAW_DIR BODIES_JSON BODY_PROPS_JSON
  RAW_DIR          the SolidCraft export folder (manual_bot/ with print_raw/)
  BODIES_JSON      manual_bodies.json written by build_manual_bot.py
  BODY_PROPS_JSON  per-body volume + centre of mass: the reply of SolidCraft `inspect_design {measure: true,
                   sketches: false, timeline: false}` saved to a file (raw or MCP-wrapped JSON)

Writes into cad/manual_bot/:
  fab/print/<part>.stl, fab/print_list.json   print-ready PETG parts (on the bed, print orientation, mm)
  manifest.json                               links, joints, colours, visual_parts, masses / COM, launcher, sim hints
  manual_bot.glb                              light preview (decimated meshes, metres, Y up, acrylic see-through)
The link STLs (stl/, stl/parts/) are decimated beforehand with process_stl.py (see cad/manual_bot/README.md).
(cad/tools/write_manifests.py writes only the arena manifest now.)
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import manual_geom as G  # noqa: E402
import fablib  # noqa: E402
from decimate import bbox, decimate, read_stl, signed_volume, write_stl  # noqa: E402

RAW = sys.argv[1]
BODIES = json.load(open(sys.argv[2]))
_bp = json.load(open(sys.argv[3]))
if isinstance(_bp, list):
    _bp = json.loads(_bp[0]["text"])
if "bodies" in _bp:
    _bp = {b["name"]: {"volume_mm3": b["volume_mm3"], "com": b["center_of_mass"]} for b in _bp["bodies"]}
PROPS = _bp
OUT = os.path.join(os.path.dirname(HERE), "manual_bot")
PETG = G.PETG_DENSITY
AZ, PX, PZ = G.AX_Z, G.PX, G.PZ

# ------------------------------------------------------------------ print-ready STLs


def local(f):
    """Launcher parts: robot frame -> launcher frame (u, y, w), then f."""
    return lambda p: f(G.W2L(*p))


PRINT = {
    # part: (transform (proper rotation + translation; then dropped on the bed), settings, infill factor)
    "wheel": (lambda p: (p[0] - G.WB2, p[2] - AZ, G.W_Y1 - p[1]),
              "outer face (web) on the bed, cup opening up: no supports. 0.2 mm layers, 4 perimeters, 30 % gyroid. "
              "The radial M3 grub hole and the rim access hole print horizontal (dia 3.2 / 3.5, fine without support); "
              "the M3 nut slides into the trap from the hub face. 5 O-ring grooves: print the groove test ring first",
              0.6),
    "motor_cap": (lambda p: (p[0] - G.WB2, -(p[1] - 65.0), G.MC_TOP - p[2]),
                  "top face (z 58) on the bed, half-bore opening up: no supports. 4 perimeters, 40 %; the face-plate "
                  "counterbore prints as an overhang of 1.8 mm (fine)", 0.75),
    "motor_cradle": (lambda p: (p[0] - G.WB2, p[1] - 65.0, p[2] - G.MC_BOT),
                     "bottom face (z 27) on the bed, half-bore opening up: no supports. 4 perimeters, 40 %; the 6 hex "
                     "nut traps are on the bed side (bridged by the bolt holes)", 0.75),
    "rear_column": (lambda p: (p[0] - G.COLUMNS[0][0], p[1] - G.COLUMNS[0][1], p[2] - G.LZ1),
                    "standing, 100 % infill (print both together)", 1.0),
    "pivot_sleeve": (lambda p: (p[0] - PX, -(p[2] - PZ), p[1] - G.SLEEVE_Y[0]), "standing, 100 % infill", 1.0),
    "arm_hub": (lambda p: (p[0] - PX, -(p[2] - PZ), p[1] - G.HUB_L_Y[0]),
                "arm-plate face (y 21) on the bed, 625ZZ pocket opening up: no supports. 0.15 mm layers, 5 perimeters, "
                "60 %; 2 heat-set inserts; seat 16.0 nominal: print the test ring first", 0.85),
    "stop_sleeve": (lambda p: (p[0] - G.polar(90.0)[0], -(p[2] - G.polar(90.0)[1]), p[1] - G.HUB_L_Y[1]),
                    "standing, 100 % infill; dia 5.0 outside (it is the lift hard-stop pin in the left cheek's arc "
                    "slot: check with calipers), 2.6 bore: the M3 x 16 self-taps into it", 1.0),
    "arm_spacer": (lambda p: (p[0] - G.SPACER_X[0], p[1], p[2] - (PZ - G.ARM_BAR)),
                   "flat (z face down), 100 % infill; 2 x dia 3.4 through-holes", 1.0),
    "claw_head": (lambda p: (-p[1], p[2] - G.HEAD_Z[0], G.HEAD_X1 - p[0]),
                  "front face (x 216) on the bed, lugs and servo strip up: the servo window and the pinion cavity are "
                  "vertical; the rack window is a horizontal tunnel (6.6 mm) bridged 77 mm - slow bridging, fan 100 %. "
                  "0.2 mm, 4 perimeters, 30 %; 8 heat-set inserts (strip 4, lugs 4)", 0.6),
    "rod_end_block": (lambda p: (p[0] - G.END_X[0], p[2] - G.HEAD_Z[0], G.END_BLOCK[1] - p[1]),
                      "outer face on the bed, 100 %; dia 3.9 holes: press onto the rod ends + a drop of CA", 1.0),
    "pinion": (lambda p: (-p[1], p[2] - PZ, G.PIN_X1 - p[0]),
               "gear face (x 213) on the bed, boss up: no supports. 0.15 mm layers, 100 %; the 4 countersinks face "
               "up (print as drawn)", 1.0),
    "finger": (lambda p: (p[0] - G.CARRIAGE_X[0], p[2] - G.HEAD_Z[0],
                          (G.SPEC["home_gap"] / 2 + G.CARRIAGE_OUT) - p[1]),
               "pad outer face on the bed (carriage up, rod bores vertical = good bushings): no supports. 0.2 mm, "
               "4 perimeters, 25 %; ream the dia 4.3 bores with a 4.2 drill if tight", 0.6),
    "rack": (lambda p: (-p[1], p[2] - G.rack_pitch_z(1), G.RACK_X[1] - p[0]),
             "front face (x 213) on the bed: teeth are vertical prisms, no supports. 0.15 mm layers, 100 %", 1.0),
    "breech": (local(lambda q: (q[1], q[2], q[0] - G.SPINE_U[0])),
               "rear face (u -188) on the bed, barrel socket up: chamber, bore, sockets and motor pods print as "
               "vertical walls. The hopper outlet (dia 44) and the flywheel slots are horizontal openings: tree "
               "supports only under the hopper-socket ring, the slots bridge 6.6 / 13 mm. 0.2 mm, 4 perimeters, 30 %",
               0.6),
    "feed_slider": (local(lambda q: (q[0], q[2], -q[1] + G.SLIDER["hw"])),
                    "+y side face on the bed (pin slot side up): no supports; 3 perimeters, 15 % (light: it is a "
                    "30 x 30 x 41.5 block); sand the face that pushes the ball and the keel", 0.4),
    "flywheel": (local(lambda q: (q[0], -q[1], -q[2])),
                 "rim face (w +5) on the bed, hub up: no supports. 0.15 mm, 100 % (balance!); dia 1.9 bore: press on "
                 "the dia 2 motor shaft", 1.0),
    "pod_cap": (local(lambda q: (q[0], q[1], q[2])), "flat, 100 %", 1.0),
}
os.makedirs(os.path.join(OUT, "fab", "print"), exist_ok=True)
for f in os.listdir(os.path.join(OUT, "fab", "print")):
    os.remove(os.path.join(OUT, "fab", "print", f))
print_rows = []
for part, (tf, note, fill) in PRINT.items():
    qty = BODIES["printed"][part]["qty"]
    tris = read_stl(os.path.join(RAW, "print_raw", f"{part}.stl"))
    moved = [tuple(tf(v) for v in t) for t in tris]
    mn0, _ = bbox(moved)
    moved = [tuple((v[0] - mn0[0], v[1] - mn0[1], v[2] - mn0[2]) for v in t) for t in moved]
    if signed_volume(moved) < 0:
        raise SystemExit(f"{part}: print transform is a mirror")
    d = decimate(moved, 0.005)
    write_stl(os.path.join(OUT, "fab", "print", f"{part}.stl"), d, f"manual_bot {part} print-ready mm".encode())
    vol = signed_volume(d) / 1000.0
    mn, mx = bbox(d)
    grams = vol * PETG * fill
    print_rows.append(dict(part=part, qty=qty, volume_cm3=round(vol, 2), grams_each=round(grams, 1),
                           minutes_each=round(max(8.0, grams / 12.0 * 60.0)),
                           size_mm=[round(mx[k] - mn[k], 1) for k in range(3)], settings=note,
                           stl=f"fab/print/{part}.stl"))
    print(f"print {part:15s} x{qty} {vol:6.2f} cm3 ~{grams:5.1f} g  bbox {[round(mx[k] - mn[k], 1) for k in range(3)]}")
tot_g = sum(r["grams_each"] * r["qty"] for r in print_rows)
tot_min = sum(r["minutes_each"] * r["qty"] for r in print_rows)
json.dump({"material": "PETG", "density_g_cm3": PETG, "nozzle_mm": 0.4, "rate_g_per_h": 12,
           "total_g": round(tot_g), "total_h": round(tot_min / 60, 1), "parts": print_rows},
          open(os.path.join(OUT, "fab", "print_list.json"), "w"), indent=1)
print(f"print total ~{tot_g:.0f} g, ~{tot_min / 60:.1f} h")

# ------------------------------------------------------------------ masses (per body)
DENS = {"acrylic": 1.19, "petg": PETG * 0.6, "tyre": 1.3, "steel": 7.85, "metal": 2.7 * 0.6, "brass": 8.4,
        "black": 1.2, "pcb_blue": 1.85, "pcb_green": 1.85, "red": 1.85, "white": 1.2, "battery": 2.0,
        "nylon": 1.14, "tube": G.TUBE["density"], "ball": 0.1}
PM = BODIES["purchased_mass_g"]
link_mass, link_mom = {}, {}
for name, info in BODIES["bodies"].items():
    link, grp = info["link"], info["group"]
    pr = PROPS[name]
    m = PM.get(name, pr["volume_mm3"] / 1000.0 * DENS[grp])
    link_mass[link] = link_mass.get(link, 0.0) + m
    acc = link_mom.setdefault(link, [0.0, 0.0, 0.0])
    for k in range(3):
        acc[k] += m * pr["com"][k]
WIRING = (60.0, (-10.0, 0.0, 75.0))        # wires, connectors, heat-shrink, tape: not modelled
link_mass["chassis"] += WIRING[0]
for k in range(3):
    link_mom["chassis"][k] += WIRING[0] * WIRING[1][k]
link_com = {l: [link_mom[l][k] / link_mass[l] for k in range(3)] for l in link_mass}
total = sum(link_mass.values())
CLAW_LINKS = ("claw_arm", "claw_finger_l", "claw_finger_r")
CUBE = (G.CUBE_MASS, [PX + G.CUBE_IN_CLAW_A, 0.0, PZ])   # 120 mm clone cube against the head front, centre a = 145


def robot_com(psi_deg, cube=False):
    """Whole-robot (mass g, COM mm) with the claw (+fingers, + the cube) turned to psi."""
    a = math.radians(psi_deg)
    items = [(m, link_com[l], l) for l, m in link_mass.items()]
    if cube:
        items.append((CUBE[0], CUBE[1], "claw_arm"))
    mom, M = [0.0, 0.0, 0.0], 0.0
    for m, c, l in items:
        c = list(c)
        if l in CLAW_LINKS:
            dx, dz = c[0] - PX, c[2] - PZ
            c = [PX + dx * math.cos(a) - dz * math.sin(a), c[1], PZ + dx * math.sin(a) + dz * math.cos(a)]
        M += m
        for k in range(3):
            mom[k] += m * c[k]
    return round(M), [round(v / M, 1) for v in mom]


POSES = {"home_psi0": 0.0, "pick_psi-25": G.SPEC["psi_pick"], "carry_psi30": G.SPEC["psi_carry"]}
com_table = {}
for name, psi in POSES.items():
    for cube in (False, True):
        m, c = robot_com(psi, cube)
        margin = min(G.WB2 - c[0], c[0] + G.WB2, G.TR2 - abs(c[1]))
        com_table[name + ("_with_cube" if cube else "")] = {"mass_g": m, "com_mm": c,
                                                           "support_margin_mm": round(margin, 1)}
print("mass by link (g):", {l: round(m, 1) for l, m in link_mass.items()}, "total %.0f g" % total)
for k, v in com_table.items():
    print(f"  COM {k:24s} {v}")

# ------------------------------------------------------------------ manifest
groups = BODIES["groups"]
links = BODIES["links"]
MAIN_COLOR = {"chassis": "acrylic", "claw_arm": "petg", "claw_finger_l": "petg", "claw_finger_r": "petg"}
man_links = {}
for link, gs in links.items():
    entry = {"stl": f"stl/{link}.stl", "step": f"step/{link}.step", "color": groups[MAIN_COLOR.get(link, "tyre")]}
    vp = {}
    for g in gs:
        vp[g] = {"stl": f"stl/parts/{link}__{g}.stl", "color": groups[g]}
        if g in ("acrylic", "tube"):
            vp[g]["opacity"] = 0.35
    entry["visual_parts"] = vp
    entry["mass_kg_estimate"] = round(link_mass[link] / 1000.0, 4)
    entry["com_mm"] = [round(v, 1) for v in link_com[link]]
    man_links[link] = entry
man_links["chassis"]["note"] = ("includes the launcher (breech, tubes, flywheels + 130 motors, SG90 feeder), both decks, "
                                "4 drive motors in their clamps, electronics, 3 ping-pong balls and a 60 g wiring "
                                "allowance at (-10, 0, 75); acrylic and tubes are clear (render the visual_parts)")
pivot = [PX, 0.0, PZ]
grip = [G.GRIP_C[0], 0.0, PZ]
zero = [0.0, 0.0, 0.0]


def sub(a, b):
    return [round(x - y, 4) for x, y in zip(a, b)]


def joint(parent, child, jtype, origin, axis, parent_origin, **extra):
    j = {"parent": parent, "child": child, "type": jtype, "origin_mm": origin, "axis": axis,
         "origin_in_parent_mm": sub(origin, parent_origin)}
    j.update(extra)
    return j


hg = G.SPEC["home_gap"]
q_hard = [(hg - G.GAP_HARD[1]) / 2, (hg - G.GAP_HARD[0]) / 2]
q_soft = [(hg - G.GAP_SOFT[1]) / 2, (hg - G.GAP_SOFT[0]) / 2]
joints = {}
for w, (x, y) in G.WHEELS.items():
    joints[f"wheel_{w}_joint"] = joint("chassis", "wheel_" + w, "revolute", [x, y, AZ], [0, 1, 0], zero,
                                       note="continuous; +q rolls the robot forward (+X)", wheel_radius_mm=G.WHEEL_R)
joints["claw_lift"] = joint("chassis", "claw_arm", "revolute", pivot, [0, -1, 0], zero, home_deg=0.0,
                            limit_deg=list(G.LIFT_HARD), soft_limit_deg=list(G.LIFT_SOFT),
                            note="q = psi (elevation from +X). MG996R direct drive (horn bolted to the right arm "
                                 "plate, + = up), 625ZZ on a stationary M5 bolt in the left cheek. Hard stops (pin in "
                                 "the left cheek's arc slot) -33 / +38, firmware soft range -30..35 (joints_manual.h). "
                                 "Presets PICK=-25, CARRY=30; grip centre = pivot + 120*(cos psi, 0, sin psi). Below "
                                 "psi ~ -30 the pad tips reach the floor")
joints["claw_finger_l_joint"] = joint("claw_arm", "claw_finger_l", "prismatic", grip, [0, -1, 0], pivot,
                                      home_gap_mm=hg, limit_mm=q_hard, soft_limit_mm=q_soft,
                                      note="q = (150 - gap)/2 mm; rack end stops at gap 157 (q=-3.5) and 103 "
                                           "(q=23.5), firmware gap 105..155; OPEN 150 -> q=0, CLOSED 116 -> q=17")
joints["claw_finger_r_joint"] = joint("claw_arm", "claw_finger_r", "prismatic", grip, [0, 1, 0], pivot,
                                      home_gap_mm=hg, limit_mm=q_hard, soft_limit_mm=q_soft,
                                      mimic={"joint": "claw_finger_l_joint", "multiplier": 1.0, "offset": 0.0},
                                      note="q = (150 - gap)/2 mm")
bp = G.ball_path()
d = [round(G.C12, 6), 0.0, round(G.S12, 6)]
W = lambda u, y, w: [round(v, 2) for v in G.L2W(u, y, w)]   # noqa: E731
launcher = {
    "muzzle_center": [G.MUZZLE[0], 0.0, G.MUZZLE[1]], "direction": d, "pitch_deg": G.SPEC["pitch_deg"],
    "bore_diameter": G.TUBE["id"], "breech_bore_diameter": 2 * G.BORE_R, "outer_diameter": G.TUBE["od"],
    "length": G.SPEC["barrel_len"], "breech_center": W(G.BARREL_U[0], 0, 0),
    "tube": G.TUBE["name"] + f", {G.TUBE_U[1] - G.TUBE_U[0]:.0f} long (u -86..0), or {G.TUBE['alt']}; the printed "
                             "breech carries the bore from u -150 to -86",
    "ball": {"diameter": G.SPEC["ball_d"], "mass_g": G.SPEC["ball_mass_g"],
             "rest_center": W(bp["ball_rest_u"], 0, -0.3), "hopper_capacity": 3},
    "flywheels": {"diameter": 2 * G.FW_R, "squeeze_mm": round(bp["squeeze_mm"], 2),
                  "axes_mm": [{"point": W(G.NIP_U, s * G.FW_Y, 0), "direction": [round(-G.S12, 6), 0.0, round(G.C12, 6)]}
                              for s in (1, -1)],
                  "nip_center": W(G.NIP_U, 0, 0),
                  "motors": "2 x 130-size DC (2 x 8 shaft) on a D4184 logic-level MOSFET module (PWM capped to ~6 V average) with an external SR560 flyback diode across the motors; opposite polarity so both throw forward",
                  "tyres": "2 x O-ring " + G.O_RING_FLY["name"] + " per flywheel"},
    "hopper": {"axis_point": W(G.HOPPER_U, 0, G.HOPPER_W[0]), "axis_direction": [round(-G.S12, 6), 0.0, round(G.C12, 6)],
               "tube_length": G.HOPPER_W[1] - G.HOPPER_W[0], "top_center": W(G.HOPPER_U, 0, G.HOPPER_W[1])},
    "feeder": {"servo": "SG90", "joint": "servo degrees (joints_manual.h FEED)", "rest_deg": G.FEED_REST,
               "push_deg": G.FEED_PUSH, "mechanism": "scotch yoke: pin in the horn at r 14 drives a slider along the "
               "barrel axis; its flat top closes the hopper outlet while pushed (one ball per push)",
               "stroke_mm": round(G.STROKE, 2), "ball_travel_u_mm": [bp["ball_rest_u"], round(bp["ball_push_u"], 1)],
               "tyre_contact_u_mm": round(bp["contact_u"], 1)},
    "note": "spawn the ball at the muzzle centre (or inside the bore) with velocity along direction; muzzle speed set by "
            "the flywheel PWM (SPEC: 0..255 <-> 0..10 m/s)",
}
manifest = {
    "robot": "MANUAL (SLRC 2016 Avengers, 4WD skid steer), 2026 buildable revision: 4 mm perspex + PETG",
    "units": "mm",
    "frame": "robot frame per docs/SPEC.md s.2: origin = chassis centre on the ground, +X forward, +Y left, +Z up",
    "home_pose": {"claw_psi_deg": 0.0, "claw_gap_mm": hg, "feeder_deg": G.FEED_REST},
    "mesh_convention": "every STL is in the robot frame at the home pose (no per-link offset); in a URDF set each child "
                       "link's visual/collision origin to -(joint origin_mm). Render EITHER the link stl OR all of its "
                       "visual_parts (they sum to the link stl)",
    "links": man_links,
    "joints": joints,
    "mass_kg_total_estimate": round(total / 1000.0, 3),
    "com_mm_estimate": com_table,
    "launcher_mm": launcher,
    "mechanisms": {
        "claw_lift": {"servo": "MG996R", "drive": "direct: aluminium disc horn bolted (4 x M3) to the right arm plate on "
                      "the pivot axis", "second_support": "625ZZ in the printed left hub on a stationary M5 x 25 DIN 931 "
                      "(clamped to the left cheek)", "servo_deg_per_psi_deg": 1.0},
        "claw": {"servo": "MG996R", "pinion": "PETG, module 1, 20 T, pitch radius 10", "racks": "2 x PETG racks (pitch "
                 "lines z 110 / 90) pinned in the finger carriages; 4 x dia 4 steel guide rods",
                 "servo_deg_per_gap_mm": round(-90.0 / (math.pi * G.R_PINION), 4)},
        "firmware": "firmware/manual_bot/src/joints_manual.h (CLAW_R_PINION 10, LIFT -30..35, CLAW 105..155, "
                    "FEED rest 20 / push 110)",
    },
    "drive": {"motor": "4 x 25GA-370 12 V 300 rpm gearmotor, coaxial with the axles, split PETG clamps + 2 x M3 into "
                       "the gearbox face", "gearbox_face_y_mm": G.GEARFACE_Y,
              "wheel": "printed PETG wheel (rim 35 wide, y 82.5..117.5) with 5 x " + G.O_RING_WHEEL["name"] +
                       " O-ring tyres; 4 mm D bore + M3 grub; the motor clamp nests inside the wheel",
              "shaft_overhang_mm": "wheel load enters the shaft 3..10 mm from the gearbox face (tread centre y 100 is "
                                   "inboard of the face at y 101); hub engages 6.8 mm of the shortest (9.8) shaft"},
    "sim_hints": {
        "wheels": "cylinders r 42.5 x 35 at (+-80, +-100, 42.5) (O-ring tread 31 wide)",
        "chassis_collider_boxes_mm": [
            {"center": [0.0, 0.0, 69.5], "size": [260.0, 170.0, 59.0], "note": "both decks and everything between "
                                                                                 "(z 40..99)"},
            {"center": [0.0, 0.0, 33.5], "size": [208.0, 30.0, 13.0], "note": "belly: battery strap / lower deck"},
            {"center": [-72.0, 0.0, 128.0], "size": [116.0, 112.0, 58.0], "note": "breech block + flywheel pods + SG90 "
                                                                                    "(x -130..-14, z 99..157)"},
            {"center": [18.0, 0.0, 171.0], "size": [97.0, 50.0, 50.0], "note": "barrel tube (approx.; it is pitched "
                                                                               "12 deg)"},
            {"center": [-83.0, 0.0, 216.0], "size": [66.0, 50.0, 89.0], "note": "hopper tube"},
            {"center": [140.0, -48.0, 100.0], "size": [41.0, 37.0, 20.0], "note": "lift MG996R (x 120..161, "
                                                                                    "y -66..-29)"},
        ],
        "claw_collider_boxes_mm_home": [
            {"center": [150.0, 0.0, 100.0], "size": [72.0, 42.0, 32.0], "note": "arm plates + hub (x 114..186)"},
            {"center": [200.0, 0.0, 105.0], "size": [32.0, 177.0, 67.0], "note": "claw head + rod end blocks "
                                                                                   "(x 183..216, |y| <= 88.5)"},
        ],
        "finger_pads": "box 70 x 4 x 50 per finger (x 215..285, z 75..125), inner faces at y +-gap/2",
        "cube_in_claw": "the 120 mm cube sits against the head front (x 215): its centre is 145 mm from the pivot "
                        "along the arm, not at the 120 mm grip centre",
    },
    "fab": {"dxf": "fab/dxf/*.dxf (4 mm clear cast acrylic)", "cut_sheet": "fab/dxf/manual_bot_cut_sheet.dxf",
            "print": "fab/print/*.stl (PETG)", "print_list": "fab/print_list.json",
            "fasteners": "fab/fasteners.json (counted from the CAD)", "interference": "interference.json"},
    "native": "manual_bot.sc (SolidCraft 0.44.1)",
    "step_assembly": "step/manual_bot.step",
    "glb_preview": "manual_bot.glb (decimated, metres, Y up, acrylic see-through)",
}
json.dump(manifest, open(os.path.join(OUT, "manifest.json"), "w"), indent=2)
open(os.path.join(OUT, "manifest.json"), "a").write("\n")
print("manifest: total %.3f kg" % (total / 1000.0))

# ------------------------------------------------------------------ light GLB preview
meshes = []
for link, entry in man_links.items():
    for g, vp in entry["visual_parts"].items():
        meshes.append((f"{link}__{g}", os.path.join(OUT, vp["stl"]), vp["color"], vp.get("opacity", 1.0)))
glb = fablib.write_glb(meshes, os.path.join(OUT, "manual_bot.glb"), "slrc2016-avengers manual_postprocess.py", read_stl)
print("glb: %d meshes, %.1f MB" % (len(meshes), len(glb) / 1e6))
