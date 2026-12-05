"""Check the exported STLs in cad/ against docs/SPEC.md (pure python, no deps).

usage: python3 verify_cad.py      (exit code 1 if any check fails)
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from decimate import read_stl  # noqa: E402

CAD = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
fails = []


def verts(path):
    return list({v for t in read_stl(path) for v in t})


def bb(vs):
    return [min(v[k] for v in vs) for k in range(3)], [max(v[k] for v in vs) for k in range(3)]


def check(name, got, want, tol):
    ok = abs(got - want) <= tol
    print(f"  [{'ok' if ok else 'FAIL'}] {name}: {got:.3f} (spec {want}, tol {tol})")
    if not ok:
        fails.append(name)


def closed(path):
    ec = {}
    for t in read_stl(path):
        for i in range(3):
            e = tuple(sorted((t[i], t[(i + 1) % 3])))
            ec[e] = ec.get(e, 0) + 1
    return all(c % 2 == 0 for c in ec.values())


def wheel(path, cx, cy, cz, r, width):
    vs = verts(path)
    rim = [v for v in vs if math.hypot(v[0] - cx, v[2] - cz) > r - 1]
    ys = [v[1] for v in rim]
    check(os.path.basename(path) + " radius", max(math.hypot(v[0] - cx, v[2] - cz) for v in vs), r, 0.05)
    check(os.path.basename(path) + " bottom z", min(v[2] for v in vs), 0.0, 0.05)
    check(os.path.basename(path) + " tread centre y", (min(ys) + max(ys)) / 2, cy, 0.01)
    check(os.path.basename(path) + " tread width", max(ys) - min(ys), width, 0.01)


def robot_common(d):
    m = json.load(open(os.path.join(d, "manifest.json")))
    for link, info in m["links"].items():
        files = [info["stl"]] + [a["stl"] for a in info.get("visual_accents", [])] + \
            [v["stl"] for v in info.get("visual_parts", {}).values()]
        for f in files:
            p = os.path.join(d, f)
            size = os.path.getsize(p)
            ok = size < 5 * 1024 * 1024 and closed(p)
            print(f"  [{'ok' if ok else 'FAIL'}] {f}: {size / 1024:.1f} KB, closed={closed(p)}")
            if not ok:
                fails.append(f)
    for link, info in m["links"].items():
        parts = info.get("visual_parts", {})
        if parts:
            from decimate import signed_volume
            v_main = signed_volume(read_stl(os.path.join(d, info["stl"])))
            v_parts = sum(signed_volume(read_stl(os.path.join(d, v["stl"]))) for v in parts.values())
            check(f"{link} visual_parts volume = main stl volume", v_parts / v_main, 1.0, 0.005)
    return m


print("AUTO")
d = os.path.join(CAD, "auto_bot")
m = robot_common(d)
# wheels: O-ring tread radius 33 touching z=0 at (0, +-75, 33); printed rim 26 wide (y 62..88)
for side, cy in (("l", 75.0), ("r", -75.0)):
    vs = verts(os.path.join(d, f"stl/parts/wheel_{side}__tyre.stl"))
    check(f"wheel_{side} tyre radius", max(math.hypot(v[0], v[2] - 33) for v in vs), 33.0, 0.05)
    check(f"wheel_{side} bottom z", min(v[2] for v in vs), 0.0, 0.05)
    tread = [v for v in vs if math.hypot(v[0], v[2] - 33) > 32.5]
    check(f"wheel_{side} tread centre y", (min(v[1] for v in tread) + max(v[1] for v in tread)) / 2, cy, 0.05)
    rim = verts(os.path.join(d, f"stl/parts/wheel_{side}__petg.stl"))
    check(f"wheel_{side} rim width (SPEC 26)", max(v[1] for v in rim) - min(v[1] for v in rim), 26.0, 0.01)
    check(f"wheel_{side} rim centre y", (max(v[1] for v in rim) + min(v[1] for v in rim)) / 2, cy, 0.01)
ch = verts(os.path.join(d, "stl/chassis.stl"))
# two rear 1" (25.4 mm) ball casters at (-85, +-45), balls touching the floor (white POM balls)
white = verts(os.path.join(d, "stl/parts/chassis__white.stl"))
for CB in ((-85.0, 45.0, 12.7), (-85.0, -45.0, 12.7)):
    caster = [v for v in white if abs(v[0] - CB[0]) < 14 and abs(v[1] - CB[1]) < 14]
    tag = f"caster y={CB[1]:+.0f}"
    check(f"{tag} ball bottom z", min(v[2] for v in caster), 0.0, 0.05)
    check(f"{tag} ball radius (dia 25.4/2)", max(math.dist(v, CB) for v in caster), 12.7, 0.02)
    check(f"{tag} ball centre x", (min(v[0] for v in caster) + max(v[0] for v in caster)) / 2, CB[0], 0.05)
    check(f"{tag} ball centre y", (min(v[1] for v in caster) + max(v[1] for v in caster)) / 2, CB[1], 0.05)
# front skid: dia 20 dome (centre z 12.5, trimmed at z 13), lowest point z=2.5 at x=+60, y=0
SK = (60.0, 0.0, 12.5)
skid = [v for v in ch if abs(v[0] - SK[0]) < 11 and abs(v[1]) < 11 and v[2] < 12.99]
low = min(skid, key=lambda v: v[2])
check("skid lowest point z", low[2], 2.5, 0.05)
check("skid lowest point x", low[0], 60.0, 0.5)
check("skid dome radius (dia 20/2)", max(math.dist(v, SK) for v in skid), 10.0, 0.02)
qtr = [v for v in ch if 83 <= v[0] <= 87 and v[2] < 6.6 and abs(v[1]) < 36]
check("QTR sensor face z", min(v[2] for v in qtr), 5.0, 0.001)
check("QTR sensor centre x", (min(v[0] for v in qtr) + max(v[0] for v in qtr)) / 2, 85.0, 0.001)
check("QTR outer sensor centre y", (max(v[1] for v in qtr) - min(v[1] for v in qtr)) / 2 - 2.9 / 2, 33.3375, 0.001)
us = [v for v in ch if v[0] > 80 and v[2] > 31]
check("HC-SR04 front face x", max(v[0] for v in us), 85.0, 0.001)
bump = [v for v in verts(os.path.join(d, "stl/parts/chassis__petg.stl")) if v[0] > 86]
check("bumper front face x (ahead of the QTR board)", max(v[0] for v in bump), 91.0, 0.001)
check("bumper bottom z", min(v[2] for v in bump), 7.0, 0.001)
check("QTR board front edge behind the bumper", float(max(v[0] for v in ch if v[2] < 8.4 and abs(v[1]) < 37.6 and v[0] < 90) < 89.0), 1.0, 0)
check("HC-SR04 centre z", (min(v[2] for v in us) + max(v[2] for v in us)) / 2, 40.0, 0.01)
check("HC-SR04 transducer y", (max(v[1] for v in us) - min(v[1] for v in us)) / 2 - 8, 13.0, 0.05)
sharp = [v for v in verts(os.path.join(d, "stl/parts/chassis__black.stl")) if v[0] > 80 and 15 < v[2] < 31 and abs(v[1] + 27.5) < 16]
check("Sharp GP2Y0A41 face x", max(v[0] for v in sharp), 85.0, 0.001)
check("Sharp centre z", (min(v[2] for v in sharp) + max(v[2] for v in sharp)) / 2, 23.0, 0.01)
check("Sharp centre y", (min(v[1] for v in sharp) + max(v[1] for v in sharp)) / 2, -27.5, 0.01)
check("Sharp below the HC-SR04 transducers (gap > 0)", float(min(v[2] for v in us) - max(v[2] for v in sharp) > 0.5), 1.0, 0)
acr = verts(os.path.join(d, "stl/parts/chassis__acrylic.stl"))
low_d = [v for v in acr if v[0] < -95 and abs(v[1]) < 27 and v[2] < 30]
check("lower deck bottom z", min(v[2] for v in low_d), 20.0, 0.001)
check("lower deck thickness (4 mm perspex)", max(v[2] for v in low_d) - min(v[2] for v in low_d), 4.0, 0.001)
up_d = [v for v in acr if v[0] < -95 and 55 < v[2] < 70]
check("upper deck bottom z", min(v[2] for v in up_d), 60.0, 0.001)
check("upper deck thickness (4 mm perspex)", max(v[2] for v in up_d) - min(v[2] for v in up_d), 4.0, 0.001)
decks = [v for v in acr if (19.9 < v[2] < 24.1 or 59.9 < v[2] < 64.1)]
check("deck rear edge x", min(v[0] for v in decks), -100.0, 0.001)
check("deck front edge x", max(v[0] for v in decks), 80.0, 0.001)
check("deck half width y", max(abs(v[1]) for v in decks), 65.0, 0.001)
brg = [v for v in verts(os.path.join(d, "stl/parts/arm__steel.stl")) if 12 <= abs(v[1]) <= 17 and
       math.hypot(v[0] - 50, v[2] - 85) > 7.9 and v[0] < 70]
check("shoulder pivot x (625ZZ outer race centre)", (min(v[0] for v in brg) + max(v[0] for v in brg)) / 2, 50.0, 0.02)
check("shoulder pivot z (625ZZ outer race centre)", (min(v[2] for v in brg) + max(v[2] for v in brg)) / 2, 85.0, 0.02)
sector = [v for v in verts(os.path.join(d, "stl/parts/arm__petg.stl")) if -17.01 <= v[1] <= -8.99 and v[0] < 80]
check("arm gear sector tip radius about the pivot (18 + 1)", max(math.hypot(v[0] - 50, v[2] - 85) for v in sector),
      19.0, 0.05)
gear = [v for v in verts(os.path.join(d, "stl/parts/chassis__petg.stl")) if -17.01 <= v[1] <= -8.99 and 0 < v[0] < 40
        and 60 < v[2] < 110]
gcx = (min(v[0] for v in gear) + max(v[0] for v in gear)) / 2
check("servo spur gear centre x (MG996R shaft)", gcx, 20.0, 0.05)
check("servo gear tip radius (12 + 1)", (max(v[0] for v in gear) - min(v[0] for v in gear)) / 2, 13.0, 0.05)
check("gear centre distance = 12 + 18 pitch radii", 50.0 - gcx, 30.0, 0.05)
fl, fr = verts(os.path.join(d, "stl/finger_l.stl")), verts(os.path.join(d, "stl/finger_r.stl"))
padl = [v for v in fl if v[0] >= 190.49]
padr = [v for v in fr if v[0] >= 190.49]
check("gripper pad gap (home)", min(v[1] for v in padl) - max(v[1] for v in padr), 140.0, 0.001)
face = [v for v in fl if abs(v[1] - min(u[1] for u in padl)) < 0.01 and v[0] >= 189.9]   # inner gripping face
gx = (min(v[0] for v in face) + max(v[0] for v in face)) / 2
gz = (min(v[2] for v in face) + max(v[2] for v in face)) / 2
check("arm length pivot->grip centre", math.hypot(gx - 50, gz - 85), 180.0, 0.05)
check("grip centre x at home", gx, 230.0, 0.05)
check("pad length (gripping face)", max(v[0] for v in face) - min(v[0] for v in face), 80.0, 0.001)
check("pad height", max(v[2] for v in padl) - min(v[2] for v in padl), 40.0, 0.001)
check("pad thickness", max(v[1] for v in padl) - min(v[1] for v in padl), 4.0, 0.001)
j = m["joints"]
check("manifest shoulder x", j["shoulder"]["origin_mm"][0], 50, 0)
check("manifest shoulder z", j["shoulder"]["origin_mm"][2], 85, 0)
check("manifest wheel_l centre y", j["wheel_l_joint"]["origin_mm"][1], 75, 0)
check("manifest wheel_r centre y", j["wheel_r_joint"]["origin_mm"][1], -75, 0)
check("manifest axle z", j["wheel_l_joint"]["origin_mm"][2], 33, 0)
print("  (fabrication, mechanism and firmware checks of the AUTO bot: python3 cad/tools/verify_auto.py)")

print("MANUAL")
d = os.path.join(CAD, "manual_bot")
m = robot_common(d)
# wheels: O-ring tread radius 42.5 touching z=0 at (+-80, +-100, 42.5); printed rim 35 wide (y 82.5..117.5)
for w, (x, y) in {"fl": (80, 100), "fr": (80, -100), "rl": (-80, 100), "rr": (-80, -100)}.items():
    vs = verts(os.path.join(d, f"stl/parts/wheel_{w}__tyre.stl"))
    check(f"wheel_{w} tyre radius", max(math.hypot(v[0] - x, v[2] - 42.5) for v in vs), 42.5, 0.05)
    check(f"wheel_{w} bottom z", min(v[2] for v in vs), 0.0, 0.05)
    tread = [v for v in vs if math.hypot(v[0] - x, v[2] - 42.5) > 42.0]
    check(f"wheel_{w} tread centre y", (min(v[1] for v in tread) + max(v[1] for v in tread)) / 2, y, 0.05)
    rim = verts(os.path.join(d, f"stl/parts/wheel_{w}__petg.stl"))
    check(f"wheel_{w} rim width (SPEC 35)", max(v[1] for v in rim) - min(v[1] for v in rim), 35.0, 0.01)
    check(f"wheel_{w} rim centre y", (max(v[1] for v in rim) + min(v[1] for v in rim)) / 2, y, 0.01)
    check(f"wheel_{w} rim centre x", (max(v[0] for v in rim) + min(v[0] for v in rim)) / 2, x, 0.05)
acr = verts(os.path.join(d, "stl/parts/chassis__acrylic.stl"))
lower = [v for v in acr if 39.9 < v[2] < 44.1 and abs(v[1]) <= 85.001]
check("lower deck bottom z", min(v[2] for v in lower), 40.0, 0.001)
check("lower deck thickness (4 mm perspex)", max(v[2] for v in lower if v[0] < -125) - 40.0, 4.0, 0.001)
check("lower deck front x", max(v[0] for v in lower), 130.0, 0.001)
check("lower deck rear x", min(v[0] for v in lower), -130.0, 0.001)
check("lower deck half width y", max(abs(v[1]) for v in lower), 85.0, 0.001)
upper = [v for v in acr if 94.9 < v[2] < 99.1 and v[0] < -125]
check("upper deck bottom z", min(v[2] for v in upper), 95.0, 0.001)
check("upper deck thickness (4 mm perspex)", max(v[2] for v in upper) - min(v[2] for v in upper), 4.0, 0.001)
updeck = [v for v in acr if 94.9 < v[2] < 99.1 and abs(v[1]) > 70]
check("upper deck front x", max(v[0] for v in updeck), 130.0, 0.001)
check("upper deck half width y", max(abs(v[1]) for v in updeck), 85.0, 0.001)
a = math.radians(12)
dvec = (math.cos(a), 0, math.sin(a))
M = (60.0, 0.0, 180.0)
tube = verts(os.path.join(d, "stl/parts/chassis__tube.stl"))
face = [v for v in tube if abs(sum((v[k] - M[k]) * dvec[k] for k in range(3))) < 0.01 and math.dist(v, M) < 30]
check("muzzle centre x", (min(v[0] for v in face) + max(v[0] for v in face)) / 2, 60.0, 0.05)
check("muzzle centre z", (min(v[2] for v in face) + max(v[2] for v in face)) / 2, 180.0, 0.05)
check("muzzle outer radius (dia 50)", max(math.dist(v, M) for v in face), 25.0, 0.05)
check("barrel bore radius at the muzzle (>= 20.5 for the dia 40 ball)", float(min(math.dist(v, M) for v in face) >= 20.5),
      1.0, 0)
Bp = (60.0 - 86.0 * dvec[0], 0.0, 180.0 - 86.0 * dvec[2])          # rear end of the 86 mm barrel tube
rear = [v for v in tube if abs(sum((v[k] - Bp[k]) * dvec[k] for k in range(3))) < 0.01 and math.dist(v, Bp) < 30]
rc = ((min(v[0] for v in rear) + max(v[0] for v in rear)) / 2, (min(v[2] for v in rear) + max(v[2] for v in rear)) / 2)
check("barrel pitch (deg, tube axis)", math.degrees(math.atan2(180.0 - rc[1], 60.0 - rc[0])), 12.0, 0.05)
brg = [v for v in verts(os.path.join(d, "stl/parts/claw_arm__steel.stl")) if 21.99 <= v[1] <= 27.01 and
       7.9 < math.hypot(v[0] - 130, v[2] - 100) < 8.1]
check("claw pivot x (625ZZ outer race centre)", (min(v[0] for v in brg) + max(v[0] for v in brg)) / 2, 130.0, 0.02)
check("claw pivot z (625ZZ outer race centre)", (min(v[2] for v in brg) + max(v[2] for v in brg)) / 2, 100.0, 0.02)
fl, fr = verts(os.path.join(d, "stl/claw_finger_l.stl")), verts(os.path.join(d, "stl/claw_finger_r.stl"))
padl = [v for v in fl if v[0] >= 215.49]
padr = [v for v in fr if v[0] >= 215.49]
check("claw pad gap (home)", min(v[1] for v in padl) - max(v[1] for v in padr), 150.0, 0.001)
face = [v for v in fl if abs(v[1] - min(u[1] for u in padl)) < 0.01 and v[0] >= 214.4]   # inner gripping face
gx = (min(v[0] for v in face) + max(v[0] for v in face)) / 2
gz = (min(v[2] for v in face) + max(v[2] for v in face)) / 2
check("claw length pivot->grip centre", math.hypot(gx - 130, gz - 100), 120.0, 0.05)
check("claw pad length (gripping face)", max(v[0] for v in face) - 215.0, 70.0, 0.001)
check("claw pad height", max(v[2] for v in padl) - min(v[2] for v in padl), 50.0, 0.001)
check("claw pad thickness", max(v[1] for v in padl) - min(v[1] for v in padl), 4.0, 0.001)
j = m["joints"]
check("manifest claw_lift x", j["claw_lift"]["origin_mm"][0], 130, 0)
check("manifest claw_lift z", j["claw_lift"]["origin_mm"][2], 100, 0)
for w, (x, y) in {"fl": (80, 100), "fr": (80, -100), "rl": (-80, 100), "rr": (-80, -100)}.items():
    o = j[f"wheel_{w}_joint"]["origin_mm"]
    check(f"manifest wheel_{w} centre", math.dist(o, (x, y, 42.5)), 0.0, 0)
print("  (fabrication, mechanism, firmware, interference and COM checks of the MANUAL bot: "
      "python3 cad/tools/verify_manual.py)")

print("ARENA")
d = os.path.join(CAD, "arena")
am = json.load(open(os.path.join(d, "manifest.json")))
for gone in ("wall.stl", "wall_pole.stl", "pole.stl", "box.stl"):
    ok = not os.path.exists(os.path.join(d, "stl", gone))
    print(f"  [{'ok' if ok else 'FAIL'}] removed prop stl/{gone} absent")
    if not ok:
        fails.append("stale " + gone)
files = {n: i["stl"] for n, i in am["props"].items()}
files.update({"clone_sticker_base": "stl/clone_sticker_base.stl", "clone_sticker_squares": "stl/clone_sticker_squares.stl"})
BB = {}
for name, rel in files.items():
    p = os.path.join(d, rel)
    lo, hi = bb(verts(p))
    BB[name] = (lo, hi)
    ok = os.path.getsize(p) < 5 * 1024 * 1024 and closed(p)
    print(f"  [{'ok' if ok else 'FAIL'}] {name:22s} bbox {[round(x, 2) for x in lo]} .. {[round(x, 2) for x in hi]}  "
          f"{os.path.getsize(p) / 1024:.1f} KB closed={closed(p)}")
    if not ok:
        fails.append(rel)
    check(f"{name} bottom z", lo[2], 5.0 if name == "gate" else 0.0, 0.001)
    check(f"{name} centred x", (lo[0] + hi[0]) / 2, 0.0, 0.05)
    check(f"{name} centred y", (lo[1] + hi[1]) / 2, 0.0, 0.05)


def size(name):
    lo, hi = BB[name]
    return [hi[k] - lo[k] for k in range(3)]


for name, want in (("clone_a", (120, 120, 120)), ("clone_b", (120, 120, 120)), ("lane_fence", (310, 10, 120)),
                   ("gate_pole", (20, 20, 500)), ("jedi_zone", (90, 90, 0.6)), ("clone_sticker", (150, 150, 0.6)),
                   ("clone_sticker_squares", (90, 90, 0.6)), ("target", (340, 340, 340))):
    for k, ax in enumerate("xyz"):
        check(f"{name} size {ax}", size(name)[k], want[k], 0.05)
check("gate panel length x", size("gate")[0], 660.0, 0.001)
check("gate panel height", size("gate")[2], 120.0, 0.001)
gv = verts(os.path.join(d, "stl/gate.stl"))
panel = [v for v in gv if abs(v[0]) > 20]
check("gate panel thickness y", max(v[1] for v in panel) - min(v[1] for v in panel), 12.0, 0.001)
bore = [v for v in gv if math.hypot(v[0], v[1]) < 12]
check("gate bore radius (Ø21/2)", min(math.hypot(v[0], v[1]) for v in bore), 10.5, 0.02)
check("gate pole fits bore (clearance > 0)", float(10.5 - size("gate_pole")[0] / 2 > 0.2), 1.0, 0)
sq = verts(os.path.join(d, "stl/clone_sticker_squares.stl"))
for cx, cy in ((30, 0), (-30, 0), (0, 30), (0, -30)):
    s4 = [v for v in sq if abs(v[0] - cx) <= 15.001 and abs(v[1] - cy) <= 15.001]
    check(f"sticker white square at ({cx},{cy}) size", max(v[0] for v in s4) - min(v[0] for v in s4), 30.0, 0.001)
lane = am["props"]["lane_fence"]["world_origin_mm"]
check("lane fence world x-min (-800)", lane[0] - size("lane_fence")[0] / 2, -800.0, 0.05)
check("lane fence world x-max (-490)", lane[0] + size("lane_fence")[0] / 2, -490.0, 0.05)
g = am["props"]["gate"]["world_origin_mm"]
check("gate world west tip x (-480)", g[0] - 330, -480.0, 0.001)
# TARGET (arena_spec.py TARGET: x 1955..2295, y 1030..1370, h 340, hole Ø220 in the SOUTH face at hole_x 2100, z 200)
T = am["props"]["target"]
check("manifest target world origin x (centre of x 1955..2295)", T["world_origin_mm"][0], 2125.0, 0)
check("manifest target world origin y (centre of y 1030..1370)", T["world_origin_mm"][1], 1200.0, 0)
HX, HY, HZ = T["hole"]["center_local"]                       # (-25, -170, 200): -Y (south) face
check("manifest target hole world x (hole_x)", T["world_origin_mm"][0] + HX, 2100.0, 0)
check("manifest target hole world y (south face)", T["world_origin_mm"][1] + HY, 1030.0, 0)
check("target south face local y", BB["target"][0][1], HY, 0.05)
wall = T["wall_t"]
tv = verts(os.path.join(d, "stl/target.stl"))
hole = [v for v in tv if v[1] < HY + wall + 0.1 and 109 < math.hypot(v[0] - HX, v[2] - HZ) < 110.5]
check("target hole radius", max(math.hypot(v[0] - HX, v[2] - HZ) for v in hole), 110.0, 0.05)
check("target hole centre x", (min(v[0] for v in hole) + max(v[0] for v in hole)) / 2, HX, 0.05)
check("target hole centre z", (min(v[2] for v in hole) + max(v[2] for v in hole)) / 2, HZ, 0.05)
check("target hole through the south wall (y span = wall)", max(v[1] for v in hole) - min(v[1] for v in hole), wall, 0.01)
other = [v for v in tv if v[1] > HY + wall + 0.1 and 109 < math.hypot(v[0] - HX, v[2] - HZ) < 110.5
         and abs(v[1]) < 170 - wall - 0.1]
check("no hole anywhere else (vertices on the hole circle off the south wall)", float(len(other)), 0.0, 0)
inner = 170 - wall
check("target open bottom: no faces at z=0 inside", float(sum(1 for t in read_stl(os.path.join(d, "stl/target.stl"))
      if all(abs(v[2]) < 1e-6 for v in t) and all(abs(v[0]) < inner - 1 and abs(v[1]) < inner - 1 for v in t))), 0.0, 0)
cb = am["props"]["clone_b"]["world_origin_mm"]
check("clone_b world origin = CLONE_B (7,3)", math.dist(cb[:2], (2100.0, 900.0)), 0.0, 0)
check("clone_b in front of the hole (x = hole_x)", cb[0], T["world_origin_mm"][0] + HX, 0)
check("clone_b north face clear of the target south face (gap > 0)",
      float(T["world_origin_mm"][1] + HY - (cb[1] + size("clone_b")[1] / 2) > 0), 1.0, 0)
jz = am["props"]["jedi_zone"]["world_origin_mm"]
check("jedi_zone world origin = JEDI (5,3)", math.dist(jz[:2], (1500.0, 900.0)), 0.0, 0)
st = am["props"]["clone_sticker"]["world_origins_mm"]
check("stickers under clone A and clone B", float(sorted(map(tuple, st)) == sorted([tuple(am["props"]["clone_a"]["world_origin_mm"]),
                                                                                       tuple(cb)])), 1.0, 0)

print("\nFAILED: " + ", ".join(fails) if fails else "\nALL CHECKS PASSED")
sys.exit(1 if fails else 0)
