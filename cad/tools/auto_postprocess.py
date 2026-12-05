"""Post-process the AUTO bot CAD exports (pure python 3, no deps).

usage: python3 cad/tools/auto_postprocess.py RAW_DIR BODIES_JSON BODY_PROPS_JSON
  RAW_DIR          the SolidCraft export folder (auto_bot/ with print_raw/)
  BODIES_JSON      auto_bodies.json written by build_auto_bot.py
  BODY_PROPS_JSON  per-body volume + centre of mass: the reply of SolidCraft `inspect_design {measure: true,
                   sketches: false, timeline: false}` saved to a file (raw or MCP-wrapped JSON)

Writes into cad/auto_bot/:
  fab/print/<part>.stl, fab/print_list.json   print-ready PETG parts (on the bed, print orientation, mm)
  manifest.json                               links, joints, colours, visual_parts, masses / COM, sensors, sim hints
  auto_bot.glb                                light preview (decimated meshes, metres, Y up, acrylic see-through)
The link STLs (stl/, stl/parts/) are decimated beforehand with process_stl.py (see cad/auto_bot/README.md).
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import auto_geom as G  # noqa: E402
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
OUT = os.path.join(os.path.dirname(HERE), "auto_bot")
PETG = G.PETG_DENSITY

# ------------------------------------------------------------------ print-ready STLs
AZ, PX, PZ = G.AX_Z, G.PX, G.PZ


def rot_x_down(face_y, cx, cz):        # axis along +Y, the face at y = face_y on the bed (that face down)
    return lambda p: (p[0] - cx, p[2] - cz, face_y - p[1])


def flip_z(top_z, cx, cy):             # turned over about X: the face at z = top_z on the bed
    return lambda p: (p[0] - cx, -(p[1] - cy), top_z - p[2])


PRINT = {
    # part: (transform, settings, infill factor for the filament estimate)
    "wheel": (rot_x_down(G.W_Y1, 0.0, AZ),
              "outer face (web) on the bed, cup opening up: no supports. 0.2 mm layers, 4 perimeters, 30 % gyroid. "
              "The radial M3 grub hole and the rim access hole print horizontal (dia 3.2 / 3.5, fine without support); "
              "the M3 nut slides into the trap from the hub face", 0.6),
    "motor_mount": (lambda p: (p[0], p[1] - 57.0, p[2] - G.LZ1),
                    "deck face down; the N20 pocket is a 10.4 mm bridge: no supports. 4 perimeters, 40 %; "
                    "pocket drawn +0.4 on the 10 x 12 datum: test-fit the gearbox first", 0.75),
    "caster_cup": (flip_z(G.CUP_PLATE[1], G.CX, G.CY),
                   "top plate on the bed (ring and ears up): no supports. 4 perimeters, 40 %; 5 heat-set inserts", 0.75),
    "front_bracket": (flip_z(G.LZ0, 76.0, 0.0),
                      "deck face on the bed, QTR legs and bumper up; support from the bed only under the Sharp pocket (35 x 20 mm, "
                      "4 mm tall: the pocket ceiling and the bumper segment in front of it). 3 perimeters, 30 %; 3 heat-set "
                      "inserts", 0.6),
    "skid_dome": (flip_z(G.SKID_TOP, G.SKID_C[0], 0.0),
                  "flat face on the bed, dome up; 100 % infill (wear part; POM/PTFE optional)", 1.0),
    "rear_column": (lambda p: (p[0] - G.COLUMNS[0][0], p[1] - G.COLUMNS[0][1], p[2] - G.LZ1),
                    "standing, 100 % infill (print both together)", 1.0),
    "servo_gear": ((lambda p: (p[0] - G.SERVO_GEAR["centre"][0], p[2] - PZ, G.GEAR_Y[1] - p[1])),
                   "tooth face (y -9) on the bed, boss up: no supports. 0.15 mm layers, 100 % infill, 0.4 nozzle; "
                   "module 1 involute, 0.06 thinned for backlash", 1.0),
    "arm_hub_sector": ((lambda p: (p[0] - PX, -(p[2] - PZ), p[1] - G.GEAR_Y[0])),
                       "sector face (y -17) on the bed, hub up: no supports. 0.15 mm layers, 5 perimeters, 60 %; "
                       "625ZZ seats 16.0 nominal: test ring first", 0.85),
    "sleeve_r": ((lambda p: (p[0] - PX, -(p[2] - PZ), p[1] - G.SH_R_Y[1])), "standing, 100 % infill", 1.0),
    "sleeve_l": ((lambda p: (p[0] - PX, -(p[2] - PZ), p[1] - G.BEARING_Y[1][1])), "standing, 100 % infill", 1.0),
    "gripper_head": ((lambda p: (-p[1], p[2] - G.HEAD_Z[0], G.HEAD_X1 - p[0])),
                     "front face (x 213) on the bed, lugs up: the pinion cavity and servo window are vertical; the "
                     "rack window is a horizontal tunnel whose ceiling (the rack backing face) bridges 27 mm - slow "
                     "bridging, fan 100 %. 0.2 mm, 4 perimeters, 30 %; 4 heat-set inserts in the lugs", 0.6),
    "rod_end_block": ((lambda p: (p[0] - G.END_X[0], p[2] - G.HEAD_Z[0], G.END_BLOCK[1] - p[1])),
                      "outer face on the bed, 100 %; dia 3.9 holes: press onto the rod ends + a drop of CA", 1.0),
    "stop_sleeve": ((lambda p: (p[0] - PX, -(p[2] - PZ - G.DRIVE_R), p[1] - G.ARM_PLATE_Y[1] - 2.4)),
                    "standing, 100 %; dia 5 x 6, bore printed 2.6: screw it onto the upper M3 drive bolt against the "
                    "nut (it self-threads and locks); it runs in the left shoulder plate's arc slot = the hard stops", 1.0),
    "pinion": ((lambda p: (-p[1], p[2] - PZ, G.PIN_X1 - p[0])),
               "gear face (x 210) on the bed, hub up: no supports. 0.15 mm layers, 100 %", 1.0),
    "finger": ((lambda p: (p[0] - G.CARRIAGE_X[0], p[2] - G.HEAD_Z[0], (G.SPEC["home_gap"] / 2 + G.CARRIAGE_OUT) - p[1])),
               "pad outer face on the bed (carriage up, rod bores vertical = good bushings): no supports. 0.2 mm, "
               "4 perimeters, 25 %; ream the dia 4.3 bores with a 4.2 drill if tight", 0.6),
    "rack": ((lambda p: (-p[1], p[2] - G.rack_pitch_z(1), G.RACK_X[1] - p[0])),
             "front face (x 210) on the bed: teeth are vertical prisms, no supports. 0.15 mm layers, 100 %", 1.0),
}
os.makedirs(os.path.join(OUT, "fab", "print"), exist_ok=True)
for f in os.listdir(os.path.join(OUT, "fab", "print")):
    os.remove(os.path.join(OUT, "fab", "print", f))
print_rows = []
for part, (tf, note, fill) in PRINT.items():
    qty = BODIES["printed"][part]["qty"]
    tris = read_stl(os.path.join(RAW, "print_raw", f"{part}.stl"))
    moved = [tuple(tf(v) for v in t) for t in tris]
    zmin = min(v[2] for t in moved for v in t)
    moved = [tuple((v[0], v[1], v[2] - zmin) for v in t) for t in moved]
    if signed_volume(moved) < 0:
        raise SystemExit(f"{part}: print transform is a mirror")
    d = decimate(moved, 0.005)
    write_stl(os.path.join(OUT, "fab", "print", f"{part}.stl"), d, f"auto_bot {part} print-ready mm".encode())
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
        "black": 1.2, "pcb_blue": 1.85, "pcb_green": 1.85, "red": 1.85, "shield": 1.85, "white": 1.2,
        "battery": 2.0, "nylon": 1.14}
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
WIRING = (35.0, (-10.0, 0.0, 45.0))        # wires, connectors, heat-shrink, tape: not modelled
link_mass["chassis"] += WIRING[0]
for k in range(3):
    link_mom["chassis"][k] += WIRING[0] * WIRING[1][k]
link_com = {l: [link_mom[l][k] / link_mass[l] for k in range(3)] for l in link_mass}
total = sum(link_mass.values())


BOX_MASS_G = 80.0                          # sim/arena_spec.py BOX_MASS (clone block, 120 mm cube)


def robot_com(phi_deg, block=False):
    """Whole-robot COM with the arm (+fingers) turned to phi; block=True adds the clone block at the grip centre."""
    a = math.radians(phi_deg)
    mom = [0.0, 0.0, 0.0]
    if block:
        gc = (PX + G.SPEC["arm_L"] * math.cos(a), 0.0, PZ + G.SPEC["arm_L"] * math.sin(a))
        for k in range(3):
            mom[k] += BOX_MASS_G * gc[k]
    for l, m in link_mass.items():
        c = list(link_com[l])
        if l in ("arm", "finger_l", "finger_r"):
            dx, dz = c[0] - PX, c[2] - PZ
            c = [PX + dx * math.cos(a) - dz * math.sin(a), c[1], PZ + dx * math.sin(a) + dz * math.cos(a)]
        for k in range(3):
            mom[k] += m * c[k]
    return [round(v / (total + (BOX_MASS_G if block else 0.0)), 1) for v in mom]


print("mass by link (g):", {l: round(m, 1) for l, m in link_mass.items()}, "total %.0f g" % total)
print("COM home", robot_com(0), "STOW", robot_com(90), "CARRY", robot_com(60), "GRIP", robot_com(-8),
      "CARRY+block", robot_com(60, True), "GRIP+block", robot_com(-8, True), "home+block", robot_com(0, True),
      "75+block", robot_com(75, True), "STOW+block", robot_com(90, True), "CARRY85", robot_com(85),
      "CARRY85+block", robot_com(85, True))

# ------------------------------------------------------------------ manifest
groups = BODIES["groups"]
links = BODIES["links"]
MAIN_COLOR = {"chassis": "acrylic", "wheel_l": "tyre", "wheel_r": "tyre", "arm": "petg", "finger_l": "petg",
              "finger_r": "petg"}
man_links = {}
for link, gs in links.items():
    entry = {"stl": f"stl/{link}.stl", "step": f"step/{link}.step", "color": groups[MAIN_COLOR[link]]}
    vp = {}
    for g in gs:
        vp[g] = {"stl": f"stl/parts/{link}__{g}.stl", "color": groups[g]}
        if g == "acrylic":
            vp[g]["opacity"] = 0.35
    entry["visual_parts"] = vp
    entry["mass_kg_estimate"] = round(link_mass[link] / 1000.0, 4)
    entry["com_mm"] = [round(v, 1) for v in link_com[link]]
    man_links[link] = entry
man_links["chassis"]["note"] = ("includes a 35 g wiring allowance at (-10, 0, 45); acrylic is clear perspex (render "
                                "the visual_parts, opacity 0.35)")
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


def box_mm(x0, x1, y0, y1, z0, z1, note):
    return {"center": [round((x0 + x1) / 2, 1), round((y0 + y1) / 2, 1), round((z0 + z1) / 2, 1)],
            "size": [round(x1 - x0, 1), round(y1 - y0, 1), round(z1 - z0, 1)], "note": note}


q_hard = [(G.SPEC["home_gap"] - G.GAP_HARD[1]) / 2, (G.SPEC["home_gap"] - G.GAP_HARD[0]) / 2]
q_soft = [(G.SPEC["home_gap"] - G.GAP_SOFT[1]) / 2, (G.SPEC["home_gap"] - G.GAP_SOFT[0]) / 2]
joints = {
    "wheel_l_joint": joint("chassis", "wheel_l", "revolute", [0.0, G.TRACK_Y, AZ], [0, 1, 0], zero,
                           note="continuous; +q rolls the robot forward (+X)", wheel_radius_mm=G.WHEEL_R),
    "wheel_r_joint": joint("chassis", "wheel_r", "revolute", [0.0, -G.TRACK_Y, AZ], [0, 1, 0], zero,
                           note="continuous; +q rolls the robot forward (+X)", wheel_radius_mm=G.WHEEL_R),
    "shoulder": joint("chassis", "arm", "revolute", pivot, [0, -1, 0], zero, home_deg=0.0,
                      limit_deg=list(G.ARM_HARD), soft_limit_deg=list(G.ARM_SOFT),
                      note="q = phi (elevation from +X). Hard stops (slot in the left shoulder plate) -15 / +98, "
                           "firmware soft range -12..95 (joints_auto.h). Presets GRIP=-8, CARRY=60, DROP=40, STOW=90; "
                           "grip centre = pivot + 180*(cos phi, 0, sin phi)"),
    "finger_l_joint": joint("arm", "finger_l", "prismatic", grip, [0, -1, 0], pivot, home_gap_mm=G.SPEC["home_gap"],
                            limit_mm=q_hard, soft_limit_mm=q_soft,
                            note="q = (140 - gap)/2 mm; rack end stops at gap 152 (q=-6) and 104 (q=18), firmware "
                                 "gap 105..150; OPEN 140 -> q=0, CLOSED 117 -> q=11.5"),
    "finger_r_joint": joint("arm", "finger_r", "prismatic", grip, [0, 1, 0], pivot, home_gap_mm=G.SPEC["home_gap"],
                            limit_mm=q_hard, soft_limit_mm=q_soft,
                            mimic={"joint": "finger_l_joint", "multiplier": 1.0, "offset": 0.0},
                            note="q = (140 - gap)/2 mm"),
}
qtr_y = [round((k - 3.5) * G.SPEC["qtr_pitch"], 4) for k in range(8)]
manifest = {
    "robot": "AUTO / ATMoBOT (SLRC 2016 Avengers, 2WD grid follower), 2026 buildable revision: 4 mm perspex + PETG",
    "units": "mm",
    "frame": "robot frame per docs/SPEC.md s.1: origin on the ground midway between the drive-wheel contact points, "
             "+X forward, +Y left, +Z up",
    "home_pose": {"shoulder_phi_deg": 0.0, "gripper_gap_mm": G.SPEC["home_gap"]},
    "mesh_convention": "every STL is in the robot frame at the home pose (no per-link offset); in a URDF set each child "
                       "link's visual/collision origin to -(joint origin_mm). Render EITHER the link stl OR all of its "
                       "visual_parts (they sum to the link stl)",
    "links": man_links,
    "joints": joints,
    "mass_kg_total_estimate": round(total / 1000.0, 3),
    "com_mm_estimate": {"home": robot_com(0), "stow_phi90": robot_com(90), "carry_phi60": robot_com(60),
                        "grip_phi-8": robot_com(-8), "carry_phi60_with_block": robot_com(60, True),
                        "drop_phi40_with_block": robot_com(40, True), "home_with_block": robot_com(0, True),
                        "phi75_with_block": robot_com(75, True), "stow_phi90_with_block": robot_com(90, True),
                        "carry_phi85": robot_com(85), "carry_phi85_with_block": robot_com(85, True),
                        "note": "block = 80 g clone block (sim/arena_spec.py BOX_MASS) at the grip centre; the robot "
                                "rests on the casters while COM x < 0 (axle at x 0), on the front skid if x > 0"},
    "sensors_mm": {
        "qtr8rc": {"sensor_face_z": G.SPEC["qtr_face_z"], "x": G.SPEC["qtr_x"], "pitch_y": G.SPEC["qtr_pitch"],
                   "y_index0_rightmost": qtr_y[0], "y_index7_leftmost": qtr_y[7],
                   "board_x": list(G.QTR_BOARD_X), "board_z": list(G.QTR_Z)},
        "hc_sr04": {"front_face_x": G.SPEC["us_face_x"], "z": G.SPEC["us_z"],
                    "y_transducers": [G.SPEC["us_tx_y"], -G.SPEC["us_tx_y"]], "facing": [1, 0, 0]},
        "sharp_gp2y0a41": {"front_face_x": G.SPEC["sharp_face_x"], "beam_origin": [G.SPEC["sharp_face_x"], G.SHARP_Y,
                                                                                   G.SHARP_Z],
                           "body_size": list(G.SHARP["body"]), "facing": [1, 0, 0], "range_mm": [40, 300],
                           "note": "under the right HC-SR04 transducer (y -27.5) so the HC-SR04 header pins and plug "
                                   "clear it"},
        "caster_balls": [{"center": [G.CX, G.CY, 12.7], "radius": 12.7}, {"center": [G.CX, -G.CY, 12.7], "radius": 12.7}],
        "caster_note": "Pololu #2692 ball casters (1 inch POM ball, 29 mm tall) in printed cups at the rear corners",
        "front_skid": {"center": list(G.SKID_C), "radius": 10.0, "lowest_point": [G.SKID_C[0], 0.0, G.SPEC["skid_low_z"]],
                       "tipped_clearance_mm": {"qtr_faces": round(G.tipped_clearance(G.SPEC["qtr_x"] + G.QTR["sensor"][0] / 2,
                                                                                     G.SPEC["qtr_face_z"]), 2),
                                               "bumper": round(G.tipped_clearance(G.BUMPER["x1"], G.BUMPER["z0"]), 2)},
                       "shape": "sphere r 10 centred z 12.5, trimmed flat at z 13 (bracket underside)",
                       "material": "PETG (POM/PTFE optional)"},
    },
    "mechanisms": {
        "shoulder": {"servo": "MG996R", "servo_shaft_mm": [G.SERVO_GEAR["centre"][0], 0.0, PZ],
                     "servo_gear": "PETG, module 1, 24 T, pitch radius 12", "arm_sector": "PETG, 36 T equivalent, "
                     "pitch radius 18", "ratio_servo_deg_per_arm_deg": -G.R_ARM / G.R_SERVO,
                     "bearings": "2 x 625ZZ in the arm hub on a stationary M5 x 75 axle (DIN 931, plain shank)"},
        "gripper": {"servo": "MG90S", "pinion": "PETG, module 1, 16 T, pitch radius 8", "racks": "2 x PETG racks on "
                    "the finger carriages, guided by 4 x dia 4 steel rods", "servo_deg_per_gap_mm":
                    round(-90.0 / (math.pi * G.R_PINION), 4)},
        "firmware": "firmware/auto_bot/src/joints_auto.h (SHOULDER_R_SERVO 12, SHOULDER_R_ARM 18, GRIP_R_PINION 8)",
    },
    "drive": {"motor": "2 x N20 12 V micro metal gearmotor with magnetic hall encoder (placeholder 100:1, 7 PPR)",
              "gearbox_face_y_mm": G.GEARFACE_Y, "motor_body_y_mm": [G.GEARFACE_Y - 33.0, G.GEARFACE_Y],
              "wheel": "printed PETG cup wheel, 4 x O-rings 57 x 3.5 (tread y 63.5..86.5), rim 26 wide"},
    "sim_hints": {
        "wheels": "cylinders r 33 x 26 at (0, +-75, 33) (the O-ring tread is 23 wide)",
        "casters": f"two spheres r 12.7 at ({G.CX:g}, +-{G.CY:g}, 12.7), frictionless",
        "front_skid": f"sphere r 10 at ({G.SKID_C[0]:g}, 0, {G.SKID_C[2]:g}), lowest point z {G.SPEC['skid_low_z']:g}",
        "chassis_collider_boxes_mm": [box_mm(G.DX0, G.DX1, -G.DY, G.DY, G.LZ0, G.UZ1, "both decks and everything between"),
                                      box_mm(min(G.SH_R_X[0], G.SERVO_CASE_X[0] - 6.9), G.SH_R_X[1], G.SERVO_CASE_Y[0],
                                             G.SH_L_Y[1], G.UZ1, G.SH_TOP, "shoulder plates + MG996R on the top deck"),
                                      box_mm(G.MEGA_X1 - 53.3, G.MEGA_X1, G.MEGA_Y0 - 6.4, G.MEGA_Y0 + 101.6, G.UZ1,
                                             G.UZ1 + 6 + 1.6 + 11 + 1.6 + 9.5, "Arduino Mega + shield (+ buzzer)"),
                                      box_mm(G.FRONT_X[1], G.SPEC["us_face_x"], G.SHARP_Y - 14.75, 22.5,
                                             G.SHARP_Z - 6.5, G.SPEC["us_z"] + 10, "HC-SR04 + Sharp ahead of the front plate"),
                                      box_mm(70.5, G.BUMPER["x1"], -G.BUMPER["y"], G.BUMPER["y"], G.SPEC["qtr_face_z"],
                                             G.LZ0, "front bracket + QTR-8RC + bumper: bumper face x 91, z 7..20 "
                                             "(7..16 at y -48.5..-5.5), QTR sensor faces z 5 at x 83..87")],
        "envelope_mm_home": {"x": [-102.0, 270.0], "chassis_x": [-102.0, G.BUMPER["x1"]], "y": [-88.0, 88.0],
                             "z": [0.0, 109.3]},
        "arm_collider_boxes_mm_home": [box_mm(PX - G.ARM_END_R, G.HEAD_X0, -21.0, 21.0, PZ - 19.0, PZ + 19.0,
                                              "arm plates + hub/sector"),
                                       box_mm(G.HEAD_X0, G.HEAD_X1, -G.HEAD_HALF, G.HEAD_HALF, G.HEAD_Z[0], G.HEAD_Z[1],
                                              "gripper head + rod end blocks")],
        "finger_collider_boxes_mm_home": [box_mm(G.PAD_X[0], G.PAD_X[1], 70.0, 74.0, G.PAD_Z[0], G.PAD_Z[1],
                                                 "finger_l pad (finger_r mirrored in y)")],
    },
    "fab": {"dxf": "fab/dxf/*.dxf (4 mm clear cast acrylic)", "cut_sheet": "fab/dxf/auto_bot_cut_sheet.dxf",
            "print": "fab/print/*.stl (PETG)", "print_list": "fab/print_list.json",
            "fasteners": "fab/fasteners.json (counted from the CAD)", "interference": "interference.json"},
    "native": "auto_bot.sc (SolidCraft 0.44.1)",
    "step_assembly": "step/auto_bot.step",
    "glb_preview": "auto_bot.glb (decimated, metres, Y up, acrylic see-through)",
}
json.dump(manifest, open(os.path.join(OUT, "manifest.json"), "w"), indent=2)
open(os.path.join(OUT, "manifest.json"), "a").write("\n")
print("manifest: total %.3f kg" % (total / 1000.0))

# ------------------------------------------------------------------ light GLB preview
meshes = []
for link, entry in man_links.items():
    for g, vp in entry["visual_parts"].items():
        meshes.append((f"{link}__{g}", os.path.join(OUT, vp["stl"]), vp["color"], vp.get("opacity", 1.0)))
glb = fablib.write_glb(meshes, os.path.join(OUT, "auto_bot.glb"), "slrc2016-avengers auto_postprocess.py", read_stl)
print("glb: %d meshes, %.1f MB" % (len(meshes), len(glb) / 1e6))
