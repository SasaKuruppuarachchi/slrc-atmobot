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
wheel(os.path.join(d, "stl/wheel_l.stl"), 0, 75, 33, 33, 26)
wheel(os.path.join(d, "stl/wheel_r.stl"), 0, -75, 33, 33, 26)
ch = verts(os.path.join(d, "stl/chassis.stl"))
# two rear 1" (25.4 mm) ball casters at (-65, ±45), balls touching the floor (build-photo revision)
for CB in ((-65.0, 45.0, 12.7), (-65.0, -45.0, 12.7)):
    caster = [v for v in ch if abs(v[0] - CB[0]) < 14 and abs(v[1] - CB[1]) < 14 and v[2] < 11.9]
    tag = f"caster y={CB[1]:+.0f}"
    check(f"{tag} ball bottom z", min(v[2] for v in caster), 0.0, 0.05)
    check(f"{tag} ball radius (Ø25.4/2)", max(math.dist(v, CB) for v in caster), 12.7, 0.02)
    check(f"{tag} ball centre x", (min(v[0] for v in caster) + max(v[0] for v in caster)) / 2, CB[0], 0.05)
    check(f"{tag} ball centre y", (min(v[1] for v in caster) + max(v[1] for v in caster)) / 2, CB[1], 0.05)
centre = [v for v in ch if abs(v[0] + 65) < 12 and abs(v[1]) < 12 and v[2] < 15]
check("no centre caster any more (vertices near (-65,0) below z 15)", float(len(centre)), 0.0, 0)
# front PTFE skid: Ø20 half-dome, lowest point z=3 at x=+70, y=0
SK = (70.0, 0.0, 13.0)
skid = [v for v in ch if abs(v[0] - SK[0]) < 11 and abs(v[1]) < 11 and v[2] < 12.99]
low = min(skid, key=lambda v: v[2])
check("skid lowest point z", low[2], 3.0, 0.05)
check("skid lowest point x", low[0], 70.0, 0.5)
check("skid dome radius (Ø20/2)", max(math.dist(v, SK) for v in skid), 10.0, 0.02)
qtrb = [v for v in ch if v[0] > 78 and 6.99 < v[2] < 10.61 and 12 < abs(v[1]) < 38]  # |y|>12 skips the dome
check("skid clear of QTR board (gap > 0)", float(min(v[0] for v in qtrb) - max(v[0] for v in skid) > 0.5), 1.0, 0)
qtr = [v for v in ch if 83 <= v[0] <= 87 and v[2] < 7.5]
check("QTR sensor face z", min(v[2] for v in qtr), 5.0, 0.001)
check("QTR sensor centre x", (min(v[0] for v in qtr) + max(v[0] for v in qtr)) / 2, 85.0, 0.001)
check("QTR outer sensor centre y", (max(v[1] for v in qtr) - min(v[1] for v in qtr)) / 2 - 2.9 / 2, 33.3375, 0.001)
check("HC-SR04 front face x", max(v[0] for v in ch), 105.0, 0.001)
us = [v for v in ch if v[0] > 100 and v[2] > 31]          # the Sharp sensor sits below z 30
check("HC-SR04 centre z", (min(v[2] for v in us) + max(v[2] for v in us)) / 2, 40.0, 0.01)
check("HC-SR04 transducer y", (max(v[1] for v in us) - min(v[1] for v in us)) / 2 - 8, 13.0, 0.05)
lower = [v for v in ch if 63 < abs(v[1]) <= 65.001 and 19.9 < v[2] < 23.1 and v[0] < -75]
check("lower deck bottom z", min(v[2] for v in lower), 20.0, 0.001)
check("deck rear edge x", min(v[0] for v in ch if (19.9 < v[2] < 23.1 or 59.9 < v[2] < 63.1) and 63 < abs(v[1]) <= 65.001),
      -80.0, 0.001)
check("deck front edge x", max(v[0] for v in ch if (19.9 < v[2] < 23.1 or 59.9 < v[2] < 63.1) and 63 < abs(v[1]) <= 65.001),
      100.0, 0.001)
check("upper deck bottom z", min(v[2] for v in ch if 59.9 < v[2] < 63.1 and abs(v[1]) > 64.9), 60.0, 0.001)
arm = verts(os.path.join(d, "stl/arm.stl"))
pin = [v for v in arm if -21.5 < v[1] < -21.4 and v[0] < 80]   # inner face of the idler pin (coaxial with the pivot)
check("shoulder pivot x (idler pin centre)", (min(v[0] for v in pin) + max(v[0] for v in pin)) / 2, 70.0, 0.01)
check("shoulder pivot z (idler pin centre)", (min(v[2] for v in pin) + max(v[2] for v in pin)) / 2, 85.0, 0.01)
sector = [v for v in arm if 21.4 < v[1] < 21.5 and v[0] < 80]   # inner face of the gear sector + teeth
check("arm gear sector tip radius about pivot", max(math.hypot(v[0] - 70, v[2] - 85) for v in sector), 19.54, 0.05)
gear = [v for v in ch if 23.95 < v[1] < 24.05 and 25 < v[0] < 55 and 70 < v[2] < 100]  # gear outer face
check("servo spur gear centre x", (min(v[0] for v in gear) + max(v[0] for v in gear)) / 2, 40.0, 0.3)
check("gear centre distance = 12 + 18 pitch radii", 70.0 - (min(v[0] for v in gear) + max(v[0] for v in gear)) / 2,
      30.0, 0.3)
sharp = [v for v in ch if v[0] > 91 and v[2] < 30.5 and abs(v[1]) < 15 and v[2] > 16]
check("Sharp GP2Y0A41 face x", max(v[0] for v in sharp), 105.0, 0.001)
check("Sharp centre z", (min(v[2] for v in sharp) + max(v[2] for v in sharp)) / 2, 23.5, 0.01)
check("Sharp below HC-SR04 transducers (gap > 0)", float(min(v[2] for v in us) - max(v[2] for v in sharp) > 0.5), 1.0, 0)
fl, fr = verts(os.path.join(d, "stl/finger_l.stl")), verts(os.path.join(d, "stl/finger_r.stl"))
padl = [v for v in fl if v[0] >= 209.99 and v[1] <= 74.001]
check("gripper pad gap (home)", min(v[1] for v in padl) - max(v[1] for v in fr if v[0] >= 209.99 and v[1] >= -74.001), 140.0, 0.001)
gx = (min(v[0] for v in padl) + max(v[0] for v in padl)) / 2
gz = (min(v[2] for v in padl) + max(v[2] for v in padl)) / 2
check("arm length pivot->grip centre", math.hypot(gx - 70, gz - 85), 180.0, 0.01)
check("pad length", max(v[0] for v in padl) - min(v[0] for v in padl), 80.0, 0.001)
check("pad height", max(v[2] for v in padl) - min(v[2] for v in padl), 40.0, 0.001)
j = m["joints"]
check("manifest shoulder x", j["shoulder"]["origin_mm"][0], 70, 0)
check("manifest shoulder z", j["shoulder"]["origin_mm"][2], 85, 0)

print("MANUAL")
d = os.path.join(CAD, "manual_bot")
m = robot_common(d)
for w, (x, y) in {"fl": (80, 100), "fr": (80, -100), "rl": (-80, 100), "rr": (-80, -100)}.items():
    wheel(os.path.join(d, f"stl/wheel_{w}.stl"), x, y, 42.5, 42.5, 35)
ch = verts(os.path.join(d, "stl/chassis.stl"))
lower = [v for v in ch if abs(v[1]) <= 85.001 and 39.9 < v[2] < 43.1 and v[0] > 100]
check("lower deck bottom z", min(v[2] for v in lower), 40.0, 0.001)
check("lower deck front x", max(v[0] for v in lower), 130.0, 0.001)
upper = [v for v in ch if 60 < abs(v[1]) <= 85.001 and 94.9 < v[2] < 98.1 and v[0] < -125]
check("upper deck bottom z", min(v[2] for v in upper), 95.0, 0.001)
a = math.radians(12)
dvec = (math.cos(a), 0, math.sin(a))
M = (60.0, 0.0, 180.0)
face = [v for v in ch if abs(sum((v[k] - M[k]) * dvec[k] for k in range(3))) < 0.01 and math.dist(v, M) < 30]
check("muzzle centre x", (min(v[0] for v in face) + max(v[0] for v in face)) / 2, 60.0, 0.05)
check("muzzle centre z", (min(v[2] for v in face) + max(v[2] for v in face)) / 2, 180.0, 0.05)
check("muzzle outer radius", max(math.dist(v, M) for v in face), 25.0, 0.05)
arm = verts(os.path.join(d, "stl/claw_arm.stl"))
horn = [v for v in arm if 21.4 < v[1] < 24.05 and v[0] < 143]
check("claw pivot x (horn centre)", (min(v[0] for v in horn) + max(v[0] for v in horn)) / 2, 130.0, 0.01)
check("claw pivot z (horn centre)", (min(v[2] for v in horn) + max(v[2] for v in horn)) / 2, 100.0, 0.01)
fl, fr = verts(os.path.join(d, "stl/claw_finger_l.stl")), verts(os.path.join(d, "stl/claw_finger_r.stl"))
padl = [v for v in fl if v[0] >= 214.99 and v[1] <= 79.001]
check("claw pad gap (home)", min(v[1] for v in padl) - max(v[1] for v in fr if v[0] >= 214.99 and v[1] >= -79.001), 150.0, 0.001)
gx = (min(v[0] for v in padl) + max(v[0] for v in padl)) / 2
gz = (min(v[2] for v in padl) + max(v[2] for v in padl)) / 2
check("claw length pivot->grip centre", math.hypot(gx - 130, gz - 100), 120.0, 0.01)
check("claw pad length", max(v[0] for v in padl) - min(v[0] for v in padl), 70.0, 0.001)
check("claw pad height", max(v[2] for v in padl) - min(v[2] for v in padl), 50.0, 0.001)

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
