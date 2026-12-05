"""Check the MANUAL bot fabrication outputs against manual_geom.py and the firmware (pure python 3, no deps).

usage: python3 cad/tools/verify_manual.py      (exit code 1 on any failure)
The SPEC interfaces (wheels, decks, pivot, claw length, pads, muzzle) are checked from the meshes by verify_cad.py;
this script checks fabrication, mechanisms (claw, lift stops, feeder / ball path), the firmware joint numbers,
interference, mass and centre of mass.
"""
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import manual_geom as G  # noqa: E402
from decimate import bbox, read_stl, signed_volume  # noqa: E402

REPO = os.path.dirname(os.path.dirname(HERE))
D = os.path.join(REPO, "cad", "manual_bot")
fails = []


def check(name, ok, detail=""):
    print(("PASS " if ok else "FAIL ") + name + (f"  ({detail})" if detail else ""))
    if not ok:
        fails.append(name)


man = json.load(open(os.path.join(D, "manifest.json")))
# ---------------------------------------------------------------- links, colour parts
for link in ("chassis", "wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr", "claw_arm", "claw_finger_l", "claw_finger_r"):
    check(f"manifest link {link}", link in man["links"])
for link, info in man["links"].items():
    vol_main = signed_volume(read_stl(os.path.join(D, info["stl"])))
    vol_parts = sum(signed_volume(read_stl(os.path.join(D, v["stl"]))) for v in info["visual_parts"].values())
    check(f"{link}: visual_parts sum to the link STL", abs(vol_parts - vol_main) / vol_main < 0.005,
          f"{vol_parts:.0f} vs {vol_main:.0f} mm3")
    check(f"{link}: STEP exists", os.path.exists(os.path.join(D, info["step"])))
check("acrylic colour part is see-through", man["links"]["chassis"]["visual_parts"]["acrylic"].get("opacity", 1) < 1)
# ---------------------------------------------------------------- laser-cut plates = DXF area x 4 mm
plates = {p.name: p for p in G.plates()}
dxf_vol = sum(p.area() * G.T * p.qty for p in plates.values())
cad_vol = sum(signed_volume(read_stl(os.path.join(D, "stl", "parts", f))) for f in
              ("chassis__acrylic.stl", "claw_arm__acrylic.stl"))
check("acrylic: CAD volume = DXF area x 4 mm", abs(cad_vol - dxf_vol) / dxf_vol < 0.002,
      f"{cad_vol:.0f} vs {dxf_vol:.0f} mm3 ({(cad_vol - dxf_vol) / dxf_vol * 100:+.3f} %)")
check("sheet thickness 4 mm", G.T == 4.0)
for name in plates:
    check(f"dxf {name}", os.path.exists(os.path.join(D, "fab", "dxf", f"{name}.dxf")))
check("nested cut sheet DXF", os.path.exists(os.path.join(D, "fab", "dxf", "manual_bot_cut_sheet.dxf")))
cut = json.load(open(os.path.join(D, "fab", "cut_list.json")))
check("cut sheet fits a 600 x 300 sheet", cut["sheet_mm"][0] <= 600 and cut["sheet_mm"][1] <= 300, str(cut["sheet_mm"]))
check("cut list has every plate", sorted(r["part"] for r in cut["plates"]) == sorted(plates))
# ---------------------------------------------------------------- printed parts
pl = json.load(open(os.path.join(D, "fab", "print_list.json")))
for row in pl["parts"]:
    t = read_stl(os.path.join(D, row["stl"]))
    mn, mx = bbox(t)
    size = [mx[k] - mn[k] for k in range(3)]
    check(f"print {row['part']} on the bed, fits 220 x 220 x 250", abs(mn[2]) < 1e-3 and max(size[:2]) <= 220 and
          size[2] <= 250 and signed_volume(t) > 0, f"size {[round(s, 1) for s in size]}, x{row['qty']}")
check("print list total", pl["total_g"] > 0, f"~{pl['total_g']} g PETG, ~{pl['total_h']} h")
# ---------------------------------------------------------------- fasteners counted from the CAD
fj = json.load(open(os.path.join(D, "fab", "fasteners.json")))
fast = fj["items"]
n = sum(i["qty"] for i in fast if i["kind"] == "screw")
check("fastener list counted from the CAD", n > 80, f"{n} screws, {sum(i['qty'] for i in fast if i['kind'] == 'nut')} "
      f"nuts, {sum(i['qty'] for i in fast if i['kind'] == 'insert')} heat-set inserts")
check("threaded / self-tapping pairs recorded", len(fj.get("threaded_into", [])) > 20)
# ---------------------------------------------------------------- claw + lift mechanisms
mc = G.mesh_check()
check("claw: rack pitch lines = pinion axis +- r", mc["rack_pitch_z"] == (G.PZ + G.R_PINION, G.PZ - G.R_PINION))
check("claw servo travel <= 180 deg", mc["grip_servo_travel_deg"] <= 180, f"{mc['grip_servo_travel_deg']:.1f} deg")
check("rack addendum below the 20 T interference limit", G.RACK_ADDENDUM < G.R_PINION * math.sin(math.radians(20)) ** 2)
check("hard stops beyond the soft limits", G.LIFT_HARD[0] < G.LIFT_SOFT[0] and G.LIFT_HARD[1] > G.LIFT_SOFT[1] and
      G.GAP_HARD[0] < G.GAP_SOFT[0] and G.GAP_HARD[1] > G.GAP_SOFT[1])
s = G.STOP_SLOT
check("lift stop slot ends = stop pin angle + hard stops", abs(s["a0"] - 90 - G.LIFT_HARD[0]) < 1e-9 and
      abs(s["a1"] - 90 - G.LIFT_HARD[1]) < 1e-9, f"slot {s['a0']}..{s['a1']} deg at r {s['r']}")
check("rack stops: carriage meets the head cheeks at gap 103, the rod end blocks at 157",
      abs(G.GAP_HARD[0] / 2 - G.CARRIAGE_IN - G.CENTRE_HALF) < 1e-9 and
      abs(G.GAP_HARD[1] / 2 + G.CARRIAGE_OUT - G.END_BLOCK[0]) < 1e-9)
y_in_closed = G.SPEC["home_gap"] / 2 - G.CARRIAGE_IN - G.RACK_LEN - (G.SPEC["home_gap"] - G.GAP_HARD[0]) / 2
check("closed: rack end clears the other carriage", -y_in_closed < G.CENTRE_HALF, f"rack end y {y_in_closed:.1f}")
y_in_open = G.SPEC["home_gap"] / 2 - G.CARRIAGE_IN - G.RACK_LEN + (G.GAP_HARD[1] - G.SPEC["home_gap"]) / 2
check("open: rack still engaged past the pinion (>= 2.5 teeth)", y_in_open <= -2.5 * math.pi * G.GEAR_M,
      f"rack end y {y_in_open:.1f}")
check("lift servo horn on the pivot axis (direct drive)", G.LIFT_CASE_X[0] + G.MG996R["shaft_from_end"] == G.PX)
# static lift torque at CARRY with the cube (claw links + cube), vs MG996R stall ~0.94 N m at 4.8 V
cl = [(man["links"][l]["mass_kg_estimate"], man["links"][l]["com_mm"]) for l in ("claw_arm", "claw_finger_l",
                                                                                    "claw_finger_r")]
cl.append((G.CUBE_MASS / 1000.0, [G.PX + G.CUBE_IN_CLAW_A, 0, G.PZ]))
tq = max(sum(m * 9.81 * ((c[0] - G.PX) * math.cos(math.radians(p)) - (c[2] - G.PZ) * math.sin(math.radians(p))) / 1000
             for m, c in cl) for p in (G.SPEC["psi_pick"], 0.0, G.SPEC["psi_carry"]))
check("lift: static torque with the cube <= 40 % of MG996R stall (0.94 N m)", tq <= 0.4 * 0.94, f"{tq:.3f} N m")
# ---------------------------------------------------------------- launcher: ball path, feeder, gate
bp = G.ball_path()
check("ball at rest clears the flywheel tyres (>= 5 mm)", bp["rest_clear_mm"] >= 5, f"{bp['rest_clear_mm']:.1f} mm")
check("push carries the ball >= 5 mm past first tyre contact", bp["push_past_contact_mm"] >= 5,
      f"{bp['push_past_contact_mm']:.1f} mm")
check("hopper outlet fully open at rest (>= 42 for a dia 40 ball)", bp["hopper_gap_rest"] >= 42,
      f"{bp['hopper_gap_rest']:.1f} mm")
check("gate: opening while pushed < 30 (next ball held on the slider)", bp["hopper_gap_push"] < 30,
      f"{bp['hopper_gap_push']:.1f} mm")
check("flywheel squeeze 3..4 mm", 3.0 <= bp["squeeze_mm"] <= 4.0, f"{bp['squeeze_mm']:.2f} mm")
check("breech bore and tube bore >= 41 mm", 2 * G.BORE_R >= 41 and G.TUBE["id"] >= 41,
      f"breech {2 * G.BORE_R:.0f}, tube {G.TUBE['id']:.0f}")
check("barrel = breech bore u -150..-86 + tube u -86..0 = 150", G.TUBE_U[1] - G.BARREL_U[0] == G.SPEC["barrel_len"]
      and G.TUBE_U[0] == G.SOCKET_U[0])
check("feeder stroke = scotch yoke r 14 x 2 sin 45", abs(G.STROKE - 2 * G.HORN_PIN_R * math.sin(math.radians(45))) < 1e-9,
      f"{G.STROKE:.2f} mm")
# ---------------------------------------------------------------- sourced-part datums (hardware/SOURCING.md)
eng = G.SHAFT_Y[1] - G.HUB_Y0
check("wheel hub engages the shortest 25GA-370 shaft (9.8) >= 6 mm", G.MOTOR["shaft_l"] == 9.8 and eng >= 6.0,
      f"{eng:.1f} mm")
check("wheel grub (dia 3) fully on the 9.8 mm shaft", G.HUB_Y0 <= G.GRUB_Y - 1.5 and G.GRUB_Y + 1.5 <= G.SHAFT_Y[1],
      f"grub y {G.GRUB_Y - 1.5:.1f}..{G.GRUB_Y + 1.5:.1f}, shaft to {G.SHAFT_Y[1]:.1f}")
check("wheel bore takes the longest shaft (11.5)", G.WHEEL_BORE_Y1 >= G.GEARFACE_Y + G.MOTOR["shaft_l_max"])
fw_eng = (G.POD_LIP_W + G.M130["boss_l"] + G.M130["shaft_l"]) - G.FW_HUB["w0"]
check("flywheel hub engages the 2 x 8 mm 130 shaft >= 5 mm", G.M130["shaft_l"] == 8.0 and fw_eng >= 5.0,
      f"{fw_eng:.1f} mm")
st = (2 * G.GROOVE_R) / G.O_RING_WHEEL["id"] - 1
sf = (2 * G.FW_GROOVE_R) / G.O_RING_FLY["id"] - 1
check("O-ring stretch 1..5 % (wheel 76 x 3.5, flywheel 42 x 3.5)", 0.01 <= st <= 0.05 and 0.01 <= sf <= 0.05,
      f"wheel {st * 100:.1f} %, flywheel {sf * 100:.1f} %")
check("tyre outer diameter = SPEC 85 with the 3.5 cross-section", abs(2 * (G.GROOVE_R + G.O_RING_WHEEL["cs"]) - 85.0) < 1e-9)
check("uPVC alternative bore (45.5) clears the ball", G.TUBE["alt_id"] >= G.SPEC["ball_d"] + 3)
check("MG996R horn seats take dia 20..25 (claw head cavity r 13, lift plate end r 16)",
      G.MG996R["horn_d_max"] / 2 + 0.5 <= 13.0 and G.MG996R["horn_d_max"] / 2 < G.ARM_END_R)
check("rocker cut-out 32 x 25 for a KCD4 >= 15 A", tuple(G.SWITCH["cutout"]) == (32.0, 25.0))
check("XL4015: room for the 65 x 37 board", tuple(G.XL4015["board"][:2]) == (65.0, 37.0))
check("stop sleeve dia 5 = arc slot width - 0.4 (stops -33 / +38 exact)",
      abs(2 * G.STOP_SLEEVE["r"] - (G.STOP_SLOT["w"] - 0.4)) < 1e-9)
L = man["launcher_mm"]
check("manifest launcher muzzle / pitch", L["muzzle_center"] == [60.0, 0.0, 180.0] and L["pitch_deg"] == 12.0)
# ---------------------------------------------------------------- manifest joints
j = man["joints"]
check("manifest claw_lift hard / soft limits", j["claw_lift"]["limit_deg"] == list(G.LIFT_HARD) and
      j["claw_lift"]["soft_limit_deg"] == list(G.LIFT_SOFT))
check("manifest finger limits (q = (150 - gap)/2)", j["claw_finger_l_joint"]["limit_mm"] == [-3.5, 23.5] and
      j["claw_finger_l_joint"]["soft_limit_mm"] == [-2.5, 22.5])
# ---------------------------------------------------------------- firmware joints_manual.h
h = open(os.path.join(REPO, "firmware", "manual_bot", "src", "joints_manual.h")).read()


def spec(name):
    m = re.search(name + r"\s*=\s*\{\s*(-?[\d.]+)f,\s*(-?[\d.]+)f,\s*(-?[\d.]+)f", h)
    return tuple(float(m.group(k)) for k in (1, 2, 3))


check("joints_manual.h CLAW_R_PINION = CAD", float(re.search(r"CLAW_R_PINION\s*=\s*([\d.]+)f", h).group(1)) == G.R_PINION)
check("joints_manual.h LIFT soft range = CAD", spec("LIFT")[:2] == G.LIFT_SOFT, str(spec("LIFT")[:2]))
check("joints_manual.h CLAW soft range = CAD", spec("CLAW")[:2] == G.GAP_SOFT, str(spec("CLAW")[:2]))
fr = re.search(r"FEED_REST\s*=\s*([\d.]+)f,\s*FEED_PUSH\s*=\s*([\d.]+)f", h)
check("joints_manual.h FEED_REST / FEED_PUSH = CAD", (float(fr.group(1)), float(fr.group(2))) ==
      (G.FEED_REST, G.FEED_PUSH), f"{fr.group(1)} / {fr.group(2)}")
fe = spec("FEED")
check("FEED soft range covers rest and push", fe[0] <= G.FEED_REST and fe[1] >= G.FEED_PUSH, str(fe[:2]))
# ---------------------------------------------------------------- interference (SolidCraft, see manual_interference.py)
itf = json.load(open(os.path.join(D, "interference.json")))
for pose in ("home", "psi-33_gap103", "psi-33_gap157", "psi+38_gap103", "psi+38_gap157", "feed_push"):
    r = itf["poses"].get(pose)
    check(f"interference {pose}: no residual overlap", r is not None and not r["residual"] and not r["unchecked"],
          f"{r['pairs']} pairs, all intended" if r else "missing")
# ---------------------------------------------------------------- mass / centre of mass
mass = man["mass_kg_total_estimate"]
com = man["com_mm_estimate"]
check("mass estimate plausible", 1.6 < mass < 2.6, f"{mass} kg (SPEC ~1.9)")
for k, v in com.items():
    check(f"COM {k} inside the wheel base with >= 30 mm margin", v["support_margin_mm"] >= 30,
          f"{v['com_mm']}, margin {v['support_margin_mm']} mm")
print(f"\n{len(fails)} failure(s)")
sys.exit(1 if fails else 0)
