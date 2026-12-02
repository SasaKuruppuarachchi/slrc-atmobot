"""Generate the SolidCraft batch files that build the AUTO bot (2016 build-photo revision).

usage: python3 build_auto_bot.py OUT_DIR
  writes OUT_DIR/auto_build_<n>.json (run each with the SolidCraft MCP `batch {path}` tool, in order,
  in an empty design), OUT_DIR/auto_export.json (save + all exports into OUT_DIR/auto_bot/...) and
  OUT_DIR/auto_bodies.json (body -> link, colour group).

Every SPEC interface (docs/SPEC.md s.1) is kept: wheels Ø66x26 at (0, ±75, 33); decks 180x130x3 at
z 20 / 60 spanning x -80..100; QTR sensor line x 85, face z 5; HC-SR04 face x 105, centre z 40,
transducers y ±13; shoulder pivot (70, 85); grip centre 180 ahead; pads 80x40x4, gap 140 at home.
All bodies are named <link>_<part>; the colour group of each body is in auto_bodies.json.
"""
import json
import os
import sys

OUT = sys.argv[1] if len(sys.argv) > 1 else "."
SC_DIR = os.path.join(OUT, "auto_bot")

GROUPS = {  # colour groups (0-255 for SolidCraft; manifest uses 0-1)
    "carbon": [23, 23, 26], "brass": [181, 145, 66], "blue": [30, 110, 200], "pcb_blue": [25, 75, 180],
    "alu": [192, 194, 198], "red": [190, 28, 30], "black": [16, 16, 16], "orange": [205, 120, 40],
    "white": [235, 235, 235], "acrylic": [205, 225, 235], "tyre": [12, 12, 12],
}
bodies = {}          # name -> (link, group)
stages = []
cur = []


def stage():
    global cur
    if cur:
        stages.append(cur)
    cur = []


def add(link, group, name):
    bodies[name] = (link, group)


def box(link, group, part, size, center, feat=None):
    name = f"{link}_{part}"
    cur.append({"command": "solid.box", "params": {"length": size[0], "width": size[1], "height": size[2],
                                                   "center": center, "name": feat or name, "body_name": name}})
    add(link, group, name)
    return name


def cyl(link, group, part, d, h, base, axis="Z", feat=None):
    name = f"{link}_{part}"
    cur.append({"command": "solid.cylinder", "params": {"diameter": d, "height": h, "base": base, "axis": axis,
                                                        "operation": "new", "name": feat or name, "body_name": name}})
    add(link, group, name)
    return name


def cut_box(target, size, center, feat):
    cur.append({"command": "solid.box", "params": {"length": size[0], "width": size[1], "height": size[2],
                                                   "center": center, "operation": "cut",
                                                   "targets": target if isinstance(target, list) else [target],
                                                   "name": feat}})


def cut_cyl(target, d, h, base, feat, axis="Z"):
    cur.append({"command": "solid.cylinder", "params": {"diameter": d, "height": h, "base": base, "axis": axis,
                                                        "operation": "cut",
                                                        "targets": target if isinstance(target, list) else [target],
                                                        "name": feat}})


def ring_y(link, group, part, d_out, d_in, y0, length, x=0.0, z=33.0):
    """Annulus about an axis parallel to Y through (x, z), from y0 to y0+length."""
    name = f"{link}_{part}"
    sk = f"{name}_sk"
    cur.extend([
        {"command": "sketch.create", "params": {"plane": "XZ", "offset": str(y0), "name": sk}},
        {"command": "sketch.circle.center", "params": {"center": [x, -z], "radius": d_out / 2}},
        {"command": "sketch.circle.center", "params": {"center": [x, -z], "radius": d_in / 2}},
        {"command": "sketch.dimension", "params": {"entities": ["c1"], "type": "diameter", "value": str(d_out)}},
        {"command": "sketch.dimension", "params": {"entities": ["c2"], "type": "diameter", "value": str(d_in)}},
        {"command": "sketch.dimension", "params": {"entities": ["origin", "c1.center"], "type": "horizontal",
                                                   "value": str(abs(x))}},
        {"command": "sketch.dimension", "params": {"entities": ["origin", "c1.center"], "type": "vertical",
                                                   "value": str(abs(z))}},
        {"command": "sketch.finish", "params": {}},
        {"command": "solid.extrude", "params": {"sketch": sk, "distance": length, "operation": "new",
                                                "name": name, "body_name": name}},
    ])
    add(link, group, name)
    return name


def ring_z(link, group, part, d_out, d_in, z0, h, x, y):
    name = f"{link}_{part}"
    sk = f"{name}_sk"
    cur.extend([
        {"command": "sketch.create", "params": {"plane": "XY", "offset": str(z0), "name": sk}},
        {"command": "sketch.circle.center", "params": {"center": [x, y], "radius": d_out / 2}},
        {"command": "sketch.circle.center", "params": {"center": [x, y], "radius": d_in / 2}},
        {"command": "sketch.dimension", "params": {"entities": ["c1"], "type": "diameter", "value": str(d_out)}},
        {"command": "sketch.dimension", "params": {"entities": ["c2"], "type": "diameter", "value": str(d_in)}},
        {"command": "sketch.dimension", "params": {"entities": ["origin", "c1.center"], "type": "horizontal",
                                                   "value": str(abs(x))}},
        {"command": "sketch.dimension", "params": {"entities": ["origin", "c1.center"], "type": "vertical",
                                                   "value": str(abs(y))}},
        {"command": "sketch.finish", "params": {}},
        {"command": "solid.extrude", "params": {"sketch": sk, "distance": h, "operation": "new",
                                                "name": name, "body_name": name}},
    ])
    add(link, group, name)
    return name


def rotated_copies(link, group, src, angles_deg, origin, axis, prefix):
    for k, a in enumerate(angles_deg, start=1):
        name = f"{link}_{prefix}{k}"
        cur.append({"command": "solid.move", "params": {"bodies": [src], "axis": axis, "angle": f"{a} deg",
                                                        "origin": origin, "copy": True, "name": name,
                                                        "body_name": name}})
        add(link, group, name)


# ---------------------------------------------------------------- stage 1: decks, standoffs, drive
C = "chassis"
box(C, "carbon", "deck_lower", [180, 130, 3], [10, 0, 21.5], "DeckLower")
box(C, "carbon", "deck_upper", [180, 130, 3], [10, 0, 61.5], "DeckUpper")
for s, sy in (("L", 1), ("R", -1)):
    cut_box([f"{C}_deck_lower", f"{C}_deck_upper"], [74, 10, 50], [0, 64 * sy, 40], f"WheelNotch{s}")
    cut_box(f"{C}_deck_lower", [54, 4.5, 10], [0, 48.75 * sy, 21.5], f"BracketSlot{s}")
cut_box(f"{C}_deck_lower", [34, 121, 10], [0, 0, 21.5], "MotorSlot")          # |x|<=17, |y|<=60.5
# the slot splits the lower deck into front and rear plates (bridged by the bracket feet underneath)
cur.append({"command": "body.rename", "params": {"body": f"{C}_deck_lower (1)", "name": f"{C}_deck_lower_2"}})
add(C, "carbon", f"{C}_deck_lower_2")
LOWER = [f"{C}_deck_lower", f"{C}_deck_lower_2"]
cut_box(LOWER, [10.5, 42, 10], [95.25, 0, 21.5], "SharpNotch")                 # x 90..100.5, |y|<=21
for s, sy in (("L", 1), ("R", -1)):
    cut_cyl(LOWER, 27, 5, [-65, 45 * sy, 19], f"CasterHole{s}")
for k, (x, y) in enumerate(((-76, 61), (-76, -61), (92, 55), (92, -55))):
    cyl(C, "brass", f"standoff_{k + 1}", 5.5, 37, [x, y, 23])
for s, sy in (("l", 1), ("r", -1)):
    y_gb, y_can = (22, 1.5) if sy > 0 else (-47.5, -22)
    cyl(C, "alu", f"gearbox_{s}", 37, 25.5, [0, y_gb, 33], "Y")
    cyl(C, "alu", f"motor_{s}", 35, 20.5, [0, y_can, 33], "Y")
    box(C, "blue", f"bracket_{s}_plate", [52, 2.5, 40], [0, 48.75 * sy, 32])
    box(C, "blue", f"bracket_{s}_foot", [60, 22.5, 2.5], [0, 36.25 * sy, 18.75])
    cut_box(f"{C}_bracket_{s}_foot", [29, 30, 10], [0, 36.25 * sy, 18.75], f"BracketFootCut{s.upper()}")
    # the cut-out leaves two tabs (one each side of the motor)
    cur.append({"command": "body.rename", "params": {"body": f"{C}_bracket_{s}_foot (1)",
                                                     "name": f"{C}_bracket_{s}_foot_2"}})
    add(C, "blue", f"{C}_bracket_{s}_foot_2")
stage()

# ---------------------------------------------------------------- stage 2: wheels
for s, sy in (("l", 1), ("r", -1)):
    W = f"wheel_{s}"
    ring_y(W, "tyre", "tyre", 66, 52, 62 if sy > 0 else -88, 26)
    cyl(W, "alu", "hub", 52, 22, [0, 64 if sy > 0 else -86, 33], "Y")
    cyl(W, "alu", "boss", 30, 3, [0, 86 if sy > 0 else -89, 33], "Y")
    cyl(W, "alu", "coupling_flange", 32, 3, [0, 59 if sy > 0 else -62, 33], "Y")
    cyl(W, "alu", "coupling_hub", 16, 8.5, [0, 50.5 if sy > 0 else -59, 33], "Y")
stage()

# ---------------------------------------------------------------- stage 3: casters, skid, QTR, sensors
for s, sy in (("l", 1), ("r", -1)):
    y = 45 * sy
    cur.append({"command": "solid.sphere", "params": {"diameter": 25.4, "center": [-65, y, 12.7],
                                                      "operation": "new", "name": f"CasterBall{s.upper()}",
                                                      "body_name": f"{C}_caster_ball_{s}"}})
    add(C, "alu", f"{C}_caster_ball_{s}")
    ring_z(C, "black", f"caster_housing_{s}", 34, 24.4, 12, 8, -65, y)
    cyl(C, "black", f"caster_cap_{s}", 30, 3.5, [-65, y, 23])
cyl(C, "black", "skid_plate", 24, 2, [70, 0, 13])
box(C, "black", "skid_post", [10, 16, 5], [70, 0, 17.5])
cur.append({"command": "solid.sphere", "params": {"diameter": 20, "center": [70, 0, 13], "operation": "new",
                                                  "name": "SkidDome", "body_name": f"{C}_skid"}})
add(C, "white", f"{C}_skid")
cut_box(f"{C}_skid", [30, 30, 20], [70, 0, 23], "SkidDomeTrim")
box(C, "red", "qtr_board", [13, 75, 1.6], [88, 0, 7.8])
for k in range(8):
    box(C, "black", f"qtr_sensor_{k}", [3.6, 2.9, 2], [85, (k - 3.5) * 9.525, 6])
box(C, "black", "qtr_bracket", [13, 60, 2], [88, 0, 9.6])
box(C, "black", "qtr_post_l", [6, 6, 9.4], [85, 25, 15.3])
box(C, "black", "qtr_post_r", [6, 6, 9.4], [85, -25, 15.3])
box(C, "carbon", "us_mount", [3, 50, 30], [89.9, 0, 45])                  # hangs from the top deck
box(C, "pcb_blue", "us_board", [1.6, 45, 20], [92.2, 0, 40])
cyl(C, "alu", "us_tx", 16, 12, [93, 13, 40], "X")
cyl(C, "alu", "us_rx", 16, 12, [93, -13, 40], "X")
box(C, "black", "sharp_body", [13.5, 29.5, 13], [98.25, 0, 23.5])
box(C, "black", "sharp_ears", [1.6, 40, 7], [96.8, 0, 23.5])
box(C, "alu", "sharp_bracket_l", [8, 4, 5], [96, 22, 25.5])
box(C, "alu", "sharp_bracket_r", [8, 4, 5], [96, -22, 25.5])
stage()

# ---------------------------------------------------------------- stage 4: electronics
box(C, "red", "lipo_3s", [34, 105, 24], [-44, 0, 39])
box(C, "black", "lipo_pad", [18, 90, 4], [-38, 0, 25])
for s, sy in (("l", 1), ("r", -1)):
    yc = 15.5 * sy
    box(C, "pcb_blue", f"buck_{s}", [43, 21, 1.6], [51.5, yc, 23.8])
    box(C, "black", f"buck_{s}_inductor", [12, 12, 7], [40, yc, 28.1])
    cyl(C, "black", f"buck_{s}_cap", 8, 10, [56, yc + 4 * sy, 24.6])
    box(C, "pcb_blue", f"buck_{s}_trim", [9.5, 4.5, 10], [66, yc - 6 * sy, 29.6])
box(C, "black", "switch", [19, 13, 20], [49.5, 41.5, 33])
box(C, "pcb_blue", "mega", [101.6, 53.3, 1.6], [-21.2, -31.35, 63.8])
box(C, "alu", "mega_usb", [16, 12, 11], [-70, -44, 70.1])
box(C, "black", "mega_jack", [14, 9, 11], [-69, -15.5, 70.1])
box(C, "black", "mega_hdr_a", [80, 2.5, 11.4], [-22, -55.95, 70.3])
box(C, "black", "mega_hdr_b", [80, 2.5, 11.4], [-22, -6.95, 70.3])
box(C, "orange", "shield", [99.6, 53.3, 1.6], [-20.2, -31.35, 76.8])
cyl(C, "black", "shield_buzzer", 12, 9.5, [15, -45, 77.6])
box(C, "black", "shield_hdr_1", [20, 2.5, 8.5], [-20, -20, 81.85])
box(C, "black", "shield_hdr_2", [2.5, 20, 8.5], [0, -40, 81.85])
box(C, "red", "l298n_pcb", [43, 43, 1.6], [-54.5, 26.5, 66.8])
for k, (x, y) in enumerate(((-73, 8), (-36, 8), (-73, 45), (-36, 45))):
    cyl(C, "brass", f"l298n_spacer_{k}", 3.5, 3, [x, y, 63])
box(C, "black", "l298n_heatsink_back", [23, 2, 25], [-48.5, 44, 80.1])
for k in range(6):
    box(C, "black", f"l298n_fin_{k}", [1.5, 13, 25], [-59.25 + k * 4.3, 36.5, 80.1])
box(C, "pcb_blue", "l298n_term_1", [8, 10, 10], [-72, 13, 72.6])
box(C, "pcb_blue", "l298n_term_2", [8, 10, 10], [-72, 38, 72.6])
box(C, "pcb_blue", "l298n_term_3", [10, 8, 10], [-45, 9, 72.6])
stage()

# ---------------------------------------------------------------- stage 5: shoulder drive + arm + fingers
box(C, "black", "servo_mount", [30, 30, 12.15], [50, 0, 69.075])
box(C, "black", "shoulder_servo", [40.7, 42.9, 19.7], [50.35, 0, 85])     # shaft at (40, 85)
box(C, "black", "shoulder_servo_flange", [54.5, 2.5, 19.7], [50.35, 11, 85])
cyl(C, "alu", "servo_gear", 21, 2.55, [40, 21.45, 85], "Y")
box(C, "alu", "servo_gear_t0", [3.5, 2.55, 2.4], [40 + 11.75, 22.725, 85])
cur.append({"command": "solid.move", "params": {"bodies": [f"{C}_servo_gear_t0"], "axis": [0, -1, 0],
                                                "angle": "11.25 deg", "origin": [40, 0, 85], "name": "ServoGearPhase"}})
add(C, "alu", f"{C}_servo_gear_t0")
rotated_copies(C, "alu", f"{C}_servo_gear_t0", [22.5 * k for k in range(1, 16)], [40, 0, 85], [0, -1, 0],
               "servo_gear_t")
A = "arm"
cyl(A, "alu", "sector", 33, 2.55, [70, 21.45, 85], "Y")
cut_box(f"{A}_sector", [40, 10, 60], [91.6, 22.7, 85], "SectorTrim")             # keeps x < 71.6
box(A, "alu", "sector_t0", [3.5, 2.55, 2.4], [70 - 17.75, 22.725, 85])            # tooth at alpha = 180
add(A, "alu", f"{A}_sector_t0")
rotated_copies(A, "alu", f"{A}_sector_t0", [a - 180 for a in (90, 105, 120, 135, 150, 165, 195)],
               [70, 0, 85], [0, -1, 0], "sector_t")
cyl(A, "alu", "idler_pin", 8, 2.55, [70, -24, 85], "Y")
box(A, "carbon", "plate_l", [62, 3, 20], [89, 25.5, 85])
box(A, "carbon", "plate_r", [62, 3, 20], [89, -25.5, 85])
box(A, "acrylic", "acrylic_l", [56, 3, 24], [90, 28.5, 85])
box(A, "acrylic", "acrylic_r", [56, 3, 24], [90, -28.5, 85])
box(A, "carbon", "cross", [3, 60, 20], [121.5, 0, 85])
box(A, "carbon", "beam", [77, 20, 10], [161.5, 0, 85])
box(A, "carbon", "gripper_palm", [8, 176, 40], [204, 0, 85])
box(A, "black", "gripper_servo", [22.8, 12.2, 22.7], [181.4, 0, 101.35])
for s, sy in (("l", 1), ("r", -1)):
    F = f"finger_{s}"
    box(F, "carbon", "pad", [80, 4, 40], [250, 72 * sy, 85])
    box(F, "carbon", "tab", [4, 18, 40], [210, 79 * sy, 85])
stage()

# ---------------------------------------------------------------- appearance + export plan
colour = []
by_group = {}
for name, (link, group) in bodies.items():
    by_group.setdefault(group, []).append(name)
for g, names in by_group.items():
    colour.append({"command": "appearance.assign", "params": {"bodies": names, "color": GROUPS[g]}})
stages.append(colour)

links = {}
for name, (link, group) in bodies.items():
    links.setdefault(link, {}).setdefault(group, []).append(name)
exp = [{"command": "save", "params": {"path": f"{SC_DIR}/auto_bot.sc"}}]
for link, groups in links.items():
    allb = [n for g in groups.values() for n in g]
    exp.append({"command": "export", "params": {"path": f"{SC_DIR}/stl/{link}.stl", "bodies": allb}})
    exp.append({"command": "export", "params": {"path": f"{SC_DIR}/step/{link}.step", "bodies": allb}})
    if len(groups) > 1:
        for g, b in groups.items():
            exp.append({"command": "export", "params": {"path": f"{SC_DIR}/parts/{link}__{g}.stl", "bodies": b}})
exp.append({"command": "export", "params": {"path": f"{SC_DIR}/step/auto_bot.step"}})
exp.append({"command": "export", "params": {"path": f"{SC_DIR}/auto_bot.glb"}})

os.makedirs(OUT, exist_ok=True)
for i, st in enumerate(stages):
    json.dump({"commands": st}, open(os.path.join(OUT, f"auto_build_{i + 1}.json"), "w"))
json.dump({"commands": exp}, open(os.path.join(OUT, "auto_export.json"), "w"))
json.dump({"groups": {g: [round(c / 255, 3) for c in v] for g, v in GROUPS.items()},
           "bodies": {n: {"link": l, "group": g} for n, (l, g) in bodies.items()},
           "links": {l: {g: b for g, b in gs.items()} for l, gs in links.items()}},
          open(os.path.join(OUT, "auto_bodies.json"), "w"), indent=1)
print(len(stages), "build stages,", len(bodies), "bodies,", sum(len(s) for s in stages), "steps;",
      {l: sorted(g) for l, g in links.items()})
