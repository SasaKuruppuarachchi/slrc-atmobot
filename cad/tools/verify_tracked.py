"""Check the TRACKED bot CAD exports against tracked_geom.py and the firmware (pure python 3, no deps).

usage: python3 cad/tools/verify_tracked.py      (exit code 1 on any failure)
"""
import json
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import tracked_geom as G  # noqa: E402
from decimate import bbox, read_stl, signed_volume  # noqa: E402

D = os.path.join(os.path.dirname(HERE), "tracked_bot")
fails = []


def check(name, ok, detail=""):
    print(("PASS " if ok else "FAIL ") + name + (f"  ({detail})" if detail else ""))
    if not ok:
        fails.append(name)


man = json.load(open(os.path.join(D, "manifest.json")))
for link, info in man["links"].items():
    p = os.path.join(D, info["stl"])
    check(f"{link}: STL exists", os.path.exists(p))
    if "visual_parts" in info:
        vol_main = signed_volume(read_stl(p))
        vol_parts = sum(signed_volume(read_stl(os.path.join(D, v["stl"]))) for v in info["visual_parts"].values())
        check(f"{link}: colour parts sum to the link volume", abs(vol_parts - vol_main) / vol_main < 0.01,
              f"{vol_parts:.0f} vs {vol_main:.0f} mm3")
    check(f"{link}: STEP exists", os.path.exists(os.path.join(D, info["step"])))
# tracks: on the ground, 15 wide at the track centre, under the deck, 85 mm centres
for t, s in (("l", 1), ("r", -1)):
    mn, mx = bbox(read_stl(os.path.join(D, "stl", f"track_{t}.stl")))
    check(f"track_{t}: on the ground", abs(mn[2]) < 0.05, f"z min {mn[2]:.3f}")
    check(f"track_{t}: 39 tall, clears the deck", abs(mx[2] - G.POLOLU["track_h"]) < 0.1 and mx[2] < G.DECK_Z - 2,
          f"z max {mx[2]:.2f}")
    check(f"track_{t}: 15 wide on y {s * G.YC}", abs(abs((mn[1] + mx[1]) / 2) - G.YC) < 0.05
          and abs((mx[1] - mn[1]) - 15) < 0.1)
    check(f"track_{t}: length 124 (Pololu: 123 at 85 mm)", abs((mx[0] - mn[0]) - (G.C_DIST + 2 * G.R_OUT)) < 0.2,
          f"{mx[0] - mn[0]:.1f}")
    # sprockets centred on their joints, inside the track loop
    for name in ("sprocket", "idler"):
        j = man["joints"][f"{name}_{t}"]
        stl = man["links"][f"{name}_{t}"].get("visual_parts", {}).get("white", {}).get("stl",
                                                                                        man["links"][f"{name}_{t}"]["stl"])
        a, b = bbox(read_stl(os.path.join(D, stl)))
        cx, cz = (a[0] + b[0]) / 2, (a[2] + b[2]) / 2
        check(f"{name}_{t}: centred on its joint", abs(cx - j["origin_mm"][0]) < 0.15 and abs(cz - j["origin_mm"][2]) < 0.15,
              f"({cx:.2f}, {cz:.2f}) vs {j['origin_mm']}")
        check(f"{name}_{t}: inside the track band (dia <= 35)", (b[2] - a[2]) <= G.POLOLU["sprocket_d"] + 0.01,
              f"{b[2] - a[2]:.2f}")
check("staggered drive: left at the rear, right at the front",
      man["joints"]["sprocket_l"]["origin_mm"][0] < 0 < man["joints"]["sprocket_r"]["origin_mm"][0])
check("motor shaft fills the 8.5 mm sprocket bore", G.Y_GEARFACE + G.N20["shaft_l"] - G.Y_DRV[0] >= G.POLOLU["drive_bore_l"],
      f"{G.Y_GEARFACE + G.N20['shaft_l'] - G.Y_DRV[0]:.1f} mm in the sprocket")
check("motors pass each other (staggered, no overlap in x)", G.CLAMP_X < G.X_AX - G.CLAMP_X)
thread = G.Y_SHOULDER[0] - (G.SP_IN - 0.5 - 2.4)
check("idler bolt thread (12 mm) reaches through spacer + panel + washer + nut", thread <= 12.0, f"{thread:.1f} mm")
# laser-cut parts in the CAD = DXF outlines x 4 mm
plates = {p.name: p for p in G.plates()}
dxf_vol = sum(p.area() * G.T * p.qty for p in plates.values())
cad_vol = signed_volume(read_stl(os.path.join(D, "stl", "parts", "chassis__acrylic.stl")))
check("acrylic: CAD volume = DXF area x 4 mm", abs(cad_vol - dxf_vol) / dxf_vol < 0.002, f"{cad_vol:.0f} vs {dxf_vol:.0f}")
for name in plates:
    check(f"dxf {name}", os.path.exists(os.path.join(D, "fab", "dxf", f"{name}.dxf")))
check("cut sheet", os.path.exists(os.path.join(D, "fab", "dxf", "tracked_bot_cut_sheet.dxf")))
# battery bay
bay = (G.PANEL_STEP_X * 2, 2 * G.SP_IN, G.DECK_Z - (G.BELLY_Z + G.T))
check("battery bay takes 75 x 36 x 24 (+1 mm pad)", G.BATTERY["size"][1] <= bay[1] and G.BATTERY["size"][2] + 1 <= bay[2],
      f"bay {bay[1]:.0f} (y) x {bay[2]:.0f} (z), battery {G.BATTERY['size']}")
# Arduino Mega low on the deck between the walls, USB + barrel jack reachable from the open rear
mx0, my0 = G.MEGA_ORIGIN
check("Mega on the deck between the walls", my0 > -G.WALL_Y and my0 + G.MEGA_W < G.WALL_Y and mx0 >= -G.DECK_X - 1.0,
      f"y {my0:.1f}..{my0 + G.MEGA_W:.1f} inside |y| < {G.WALL_Y}, board z {G.DECK_Z + G.T + G.MEGA_STANDOFF:.0f}")
mega = [i for i in man["links"]["chassis"]["itemised_components"] if i["item"].startswith("Arduino Mega")][0]
check("Mega CoM below the gripper pivot", mega["pos_mm"][2] < G.PZ, f"z {mega['pos_mm'][2]:.0f} vs pivot {G.PZ:.0f}")
check("no top plate: only the mast bridge ties the wall tops", "top_plate" not in plates and "mast_bridge" in plates)
# gripper: joints, limits, gear ratio, servo travel, firmware constants
arm = man["joints"]["arm"]
check("arm joint at the pivot", arm["origin_mm"] == [G.PX, 0.0, G.PZ])
check("arm soft limits inside the hard stops", G.ARM_HARD[0] < G.ARM_SOFT[0] < G.ARM_SOFT[1] < G.ARM_HARD[1])
check("gap soft limits inside the hard stops", G.GAP_HARD[0] < G.GAP_SOFT[0] < G.GAP_SOFT[1] < G.GAP_HARD[1])
num = G.shoulder_numbers()
check("arm servo travel within 180 deg", num["arm_servo_travel_deg"] < 170, f"{num['arm_servo_travel_deg']:.0f} deg")
check("gripper servo travel within 180 deg", num["grip_servo_travel_deg"] < 170, f"{num['grip_servo_travel_deg']:.0f} deg")
check("gear pair centre distance = r_servo + r_arm", abs(num["centre_distance"] - (G.R_SERVO + G.R_ARM)) < 1e-9)
check("grip pose puts the payload centre at z 25", abs(G.arm_to_world(G.A_G, G.N_G, G.GRIP_POSES["grip"])[1] - 25) < 0.3)
check("grip pose within the soft limits", G.ARM_SOFT[0] <= G.GRIP_POSES["grip"] <= G.ARM_SOFT[1])
check("payload fits the gap range", G.GAP_SOFT[0] < G.PAYLOAD["cube"] < G.GAP_SOFT[1])
check("rack stays engaged at the widest gap (>= 1 pitch past the pinion)", G.rack_inner_y(G.GAP_HARD[1]) < -math.pi * G.GEAR_M,
      f"rack inner end y {G.rack_inner_y(G.GAP_HARD[1]):.1f}")
check("rack never protrudes past the head at the narrowest gap", G.rack_inner_y(G.GAP_HARD[0]) >= -G.HEAD_Y - 1e-9)
jh = open(os.path.join(REPO, "firmware", "tracked_bot", "src", "joints_tracked.h")).read()


def fw(name):
    m = re.search(rf"{name}\s*=\s*([-0-9.]+)f", jh)
    return float(m.group(1)) if m else None


check("joints_tracked.h: shoulder gear radii = CAD", fw("SHOULDER_R_SERVO") == G.R_SERVO and fw("SHOULDER_R_ARM") == G.R_ARM)
check("joints_tracked.h: pinion radius = CAD", fw("GRIP_R_PINION") == G.R_PINION)
m = re.search(r"ServoJointSpec ARM = \{([-0-9.]+)f, ([-0-9.]+)f, ([-0-9.]+)f", jh)
check("joints_tracked.h: arm soft limits = CAD", m and (float(m.group(1)), float(m.group(2))) == G.ARM_SOFT)
m = re.search(r"ServoJointSpec GRIP = \{([-0-9.]+)f, ([-0-9.]+)f, ([-0-9.]+)f", jh)
check("joints_tracked.h: gap soft limits + home = CAD", m and (float(m.group(1)), float(m.group(2)), float(m.group(3)))
      == (G.GAP_SOFT[0], G.GAP_SOFT[1], G.GAP_HOME))
cfg = open(os.path.join(REPO, "firmware", "tracked_bot", "src", "tracked_config.h")).read()
mm = re.search(r"MM_PER_REV\s*=\s*([0-9.]+)f", cfg)
check("tracked_config.h MM_PER_REV = CAD", mm and abs(float(mm.group(1)) - G.MM_PER_REV) < 0.1,
      mm.group(1) if mm else "missing")
# rear anti-tip tail: catches the robot after a 26 mm bump climb needs it (~18 deg) and before the firmware aborts
pm = re.search(r"PITCH_MAX\s*=\s*([0-9.]+)f", cfg)
climb = math.degrees(math.asin(26.0 / (2 * G.X_AX)))
check("tail limit between the 26 mm bump climb pitch and the firmware PITCH_MAX",
      pm and climb + 3 < G.TAIL_LIMIT_DEG < float(pm.group(1)) - 3,
      f"climb {climb:.1f} deg < tail {G.TAIL_LIMIT_DEG} < PITCH_MAX {pm.group(1) if pm else '?'}")
check("tail skid clears the ground by >= 18 mm when level (rubble 6-16 mm)",
      G.TAIL_SKID_Z - G.TAIL_SKID_R >= 18.0, f"{G.TAIL_SKID_Z - G.TAIL_SKID_R:.1f} mm")
check("tail arms inboard of the tracks and outboard of the walls", G.TAIL_Y[0] >= G.WALL_Y + G.T
      and G.TAIL_Y[1] < G.Y_TRK[0] - 3, f"y {G.TAIL_Y}")
# balance (CoM) with the payload
for name, b in man["balance"].items():
    check(f"CoM inside the contact patch: {name}", b["com_inside_contact_patch"] and
          min(b["static_tip_angle_deg"].values()) > 25, f"CoM {b['com_mm']}, tip {b['static_tip_angle_deg']}")
mass = man["mass_kg_total_estimate"]
check("mass in the 0.6-0.8 kg design band", 0.6 < mass < 0.8, f"{mass} kg")
# interference report
itf = json.load(open(os.path.join(D, "interference.json")))["poses"]
check("interference: home + 5 gripper extremes + USB/jack access checked", len(itf) >= 7 and "usb_access" in itf,
      ", ".join(itf))
for pose, r in itf.items():
    check(f"interference {pose}: no residual overlap", not r["residual"] and not r["unchecked"],
          f"{r['pairs']} pairs, {r['intended']} intended")
# print-ready parts sit on the bed
for f in sorted(os.listdir(os.path.join(D, "fab", "print"))):
    mn, mx = bbox(read_stl(os.path.join(D, "fab", "print", f)))
    check(f"print {f} on the bed, fits 200 x 200", abs(mn[2]) < 1e-3 and max(mx[0] - mn[0], mx[1] - mn[1]) < 200,
          f"size {[round(mx[k] - mn[k], 1) for k in range(3)]}")
fast = json.load(open(os.path.join(D, "fab", "fasteners.json")))["items"]
n = sum(i["qty"] for i in fast if i["kind"] == "screw")
check("fastener list counted from the CAD", n > 40, f"{n} screws")
print(f"\n{len(fails)} failure(s)")
sys.exit(1 if fails else 0)
