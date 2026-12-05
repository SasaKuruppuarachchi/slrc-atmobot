"""Check the AUTO bot fabrication outputs against auto_geom.py and the firmware (pure python 3, no deps).

usage: python3 cad/tools/verify_auto.py      (exit code 1 on any failure)
The SPEC interfaces (wheels, casters, skid, QTR, HC-SR04, Sharp, decks, pivot, arm length, pads) are checked from the
meshes by verify_cad.py; this script checks fabrication, mechanisms and the firmware joint numbers.
"""
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import auto_geom as G  # noqa: E402
from decimate import bbox, read_stl, signed_volume  # noqa: E402

REPO = os.path.dirname(os.path.dirname(HERE))
D = os.path.join(REPO, "cad", "auto_bot")
fails = []


def check(name, ok, detail=""):
    print(("PASS " if ok else "FAIL ") + name + (f"  ({detail})" if detail else ""))
    if not ok:
        fails.append(name)


man = json.load(open(os.path.join(D, "manifest.json")))
# ---------------------------------------------------------------- links, colour parts
for link in ("chassis", "wheel_l", "wheel_r", "arm", "finger_l", "finger_r"):
    check(f"manifest link {link}", link in man["links"])
for link, info in man["links"].items():
    p = os.path.join(D, info["stl"])
    vol_main = signed_volume(read_stl(p))
    vol_parts = sum(signed_volume(read_stl(os.path.join(D, v["stl"]))) for v in info["visual_parts"].values())
    check(f"{link}: visual_parts sum to the link STL", abs(vol_parts - vol_main) / vol_main < 0.005,
          f"{vol_parts:.0f} vs {vol_main:.0f} mm3")
    check(f"{link}: STEP exists", os.path.exists(os.path.join(D, info["step"])))
check("acrylic colour part is see-through", man["links"]["chassis"]["visual_parts"]["acrylic"].get("opacity", 1) < 1)
# ---------------------------------------------------------------- laser-cut plates = DXF area x 4 mm
plates = {p.name: p for p in G.plates()}
dxf_vol = sum(p.area() * G.T * p.qty for p in plates.values())
cad_vol = sum(signed_volume(read_stl(os.path.join(D, "stl", "parts", f))) for f in
              ("chassis__acrylic.stl", "arm__acrylic.stl"))
check("acrylic: CAD volume = DXF area x 4 mm", abs(cad_vol - dxf_vol) / dxf_vol < 0.002,
      f"{cad_vol:.0f} vs {dxf_vol:.0f} mm3 ({(cad_vol - dxf_vol) / dxf_vol * 100:+.3f} %)")
check("sheet thickness 4 mm", G.T == 4.0)
for name in plates:
    check(f"dxf {name}", os.path.exists(os.path.join(D, "fab", "dxf", f"{name}.dxf")))
check("nested cut sheet DXF", os.path.exists(os.path.join(D, "fab", "dxf", "auto_bot_cut_sheet.dxf")))
cut = json.load(open(os.path.join(D, "fab", "cut_list.json")))
check("cut sheet fits a 400 x 300 sheet", cut["sheet_mm"][0] <= 400 and cut["sheet_mm"][1] <= 300, str(cut["sheet_mm"]))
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
fast = json.load(open(os.path.join(D, "fab", "fasteners.json")))["items"]
n = sum(i["qty"] for i in fast if i["kind"] == "screw")
check("fastener list counted from the CAD", n > 50, f"{n} screws, {sum(i['qty'] for i in fast if i['kind'] == 'nut')} nuts, "
      f"{sum(i['qty'] for i in fast if i['kind'] == 'insert')} heat-set inserts")
# ---------------------------------------------------------------- mechanisms
mc = G.mesh_check()
check("shoulder: centre distance = r_servo + r_arm", abs(mc["shoulder_centre_distance"] - (mc["r_servo"] + mc["r_arm"]))
      < 1e-9, f"{mc['shoulder_centre_distance']} = {mc['r_servo']} + {mc['r_arm']}")
check("gripper: rack pitch lines = pinion axis +- r", mc["rack_pitch_z"] == (G.PZ + G.R_PINION, G.PZ - G.R_PINION))
check("shoulder servo travel <= 180 deg", mc["arm_servo_travel_deg"] <= 180, f"{mc['arm_servo_travel_deg']:.1f} deg")
check("gripper servo travel <= 180 deg", mc["grip_servo_travel_deg"] <= 180, f"{mc['grip_servo_travel_deg']:.1f} deg")
check("rack addendum below the 16 T interference limit", G.RACK_ADDENDUM < G.R_PINION * math.sin(math.radians(20)) ** 2)
check("hard stops beyond the soft limits", G.ARM_HARD[0] < G.ARM_SOFT[0] and G.ARM_HARD[1] > G.ARM_SOFT[1] and
      G.GAP_HARD[0] < G.GAP_SOFT[0] and G.GAP_HARD[1] > G.GAP_SOFT[1])
s = G.STOP_SLOT
check("stop slot ends = drive bolt angle + hard stops", abs(s["a0"] - 90 - G.ARM_HARD[0]) < 1e-9 and
      abs(s["a1"] - 90 - G.ARM_HARD[1]) < 1e-9, f"slot {s['a0']}..{s['a1']} deg at r {s['r']}")
check("rack stops: carriage meets the cheeks at gap 104, end blocks at 152",
      abs(G.GAP_HARD[0] / 2 - G.CARRIAGE_IN - G.CENTRE_HALF) < 1e-9 and
      abs(G.GAP_HARD[1] / 2 + G.CARRIAGE_OUT - G.END_BLOCK[0]) < 1e-9)
j = man["joints"]
check("manifest shoulder hard / soft limits", j["shoulder"]["limit_deg"] == list(G.ARM_HARD) and
      j["shoulder"]["soft_limit_deg"] == list(G.ARM_SOFT))
check("manifest finger limits (q = (140 - gap)/2)", j["finger_l_joint"]["limit_mm"] == [-6.0, 18.0])
# ---------------------------------------------------------------- firmware joints_auto.h
h = open(os.path.join(REPO, "firmware", "auto_bot", "src", "joints_auto.h")).read()


def num(pat):
    return float(re.search(pat, h).group(1))


check("joints_auto.h SHOULDER_R_SERVO = CAD", num(r"SHOULDER_R_SERVO\s*=\s*([\d.]+)f") == G.R_SERVO)
check("joints_auto.h SHOULDER_R_ARM = CAD", num(r"SHOULDER_R_ARM\s*=\s*([\d.]+)f") == G.R_ARM)
check("joints_auto.h GRIP_R_PINION = CAD", num(r"GRIP_R_PINION\s*=\s*([\d.]+)f") == G.R_PINION)
arm = re.search(r"ARM\s*=\s*\{\s*(-?[\d.]+)f,\s*(-?[\d.]+)f", h)
grip = re.search(r"GRIP\s*=\s*\{\s*(-?[\d.]+)f,\s*(-?[\d.]+)f", h)
check("joints_auto.h ARM soft range = CAD", (float(arm.group(1)), float(arm.group(2))) == G.ARM_SOFT,
      f"{arm.group(1)}..{arm.group(2)}")
check("joints_auto.h GRIP soft range = CAD", (float(grip.group(1)), float(grip.group(2))) == G.GAP_SOFT,
      f"{grip.group(1)}..{grip.group(2)}")
# ---------------------------------------------------------------- interference (SolidCraft, see auto_interference.py)
itf = json.load(open(os.path.join(D, "interference.json")))
for pose in ("home", "arm-15_gap104", "arm-15_gap152", "arm+98_gap104", "arm+98_gap152"):
    r = itf["poses"].get(pose)
    check(f"interference {pose}: no residual overlap", r is not None and not r["residual"] and not r["unchecked"],
          f"{r['pairs']} pairs, all intended" if r else "missing")
# ---------------------------------------------------------------- mass / centre of mass (reported)
mass = man["mass_kg_total_estimate"]
com = man["com_mm_estimate"]
check("mass estimate plausible", 0.7 < mass < 1.3, f"{mass} kg (SPEC 0.85), COM home {com['home']}, STOW {com['stow_phi90']}")
check("rests on the casters with the arm stowed (COM x < -10)", com["stow_phi90"][0] < -10.0, f"STOW {com['stow_phi90']}")
check("rests on the casters at CARRY 85 without a block (COM x < -5)", com["carry_phi85"][0] < -5.0,
      f"CARRY 85 {com['carry_phi85']}")
check("rests on the casters at CARRY 85 with the 80 g clone block (COM x < -3)", com["carry_phi85_with_block"][0] < -3.0,
      f"CARRY 85 + block {com['carry_phi85_with_block']}")
print(f"INFO  COM with the arm out (x > 0 = leans on the front skid): home {com['home']}, GRIP -8 {com['grip_phi-8']}, "
      f"phi 60 {com['carry_phi60']}, phi 60 + block {com['carry_phi60_with_block']}, DROP 40 + block "
      f"{com['drop_phi40_with_block']}, STOW + block {com['stow_phi90_with_block']}")
qf = G.tipped_clearance(G.SPEC["qtr_x"] + G.QTR["sensor"][0] / 2, G.SPEC["qtr_face_z"])
bf = G.tipped_clearance(G.BUMPER["x1"], G.BUMPER["z0"])
check(f"tipped onto the skid (x {G.SKID_C[0]:g}, z {G.SPEC['skid_low_z']:g}): QTR faces clear the floor by >= 1.0 mm",
      qf >= G.QTR_TIP_MIN, f"{qf:.2f} mm")
check("tipped onto the skid: bumper clears the floor (>= 1.0 mm)", bf >= 1.0, f"{bf:.2f} mm")
check("skid behind the bumper and clear of the QTR board", G.SKID_C[0] + 10.0 < G.QTR_BOARD_X[0] - 2.0,
      f"dome x {G.SKID_C[0] - 10:g}..{G.SKID_C[0] + 10:g}, QTR board from x {G.QTR_BOARD_X[0]:g}")
check("side walls clear the tyres (>= 3 mm in x)", G.SIDE_WALL_X[0] - G.WHEEL_R >= 3.0, f"{G.SIDE_WALL_X[0] - G.WHEEL_R:.1f} mm")
print(f"\n{len(fails)} failure(s)")
sys.exit(1 if fails else 0)
