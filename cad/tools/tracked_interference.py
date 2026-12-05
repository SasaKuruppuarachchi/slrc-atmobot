"""Classify SolidCraft interference results of the TRACKED bot (pure python 3, no deps).

usage: python3 cad/tools/tracked_interference.py REPLY.json POSE[,POSE...]
  REPLY.json = the reply of a `batch` that ran `inspect.interference` once per pose (raw JSON, or the MCP text
  wrapper [{"type","text"}]); the n-th inspect.interference result is named by the n-th POSE. build_tracked_bot.py
  writes tracked_pose_<name>.json batches (arm / fingers to their hard stops, inspect, move back); the regenerate
  recipe in cad/tracked_bot/README.md runs `home` (all bodies) followed by every pose (moving bodies vs chassis)
and `usb_access` (two plug-sized probe boxes behind the Mega's USB-B and barrel jack, against every body).
Writes cad/tracked_bot/interference.json: per pose the intended contacts (threads, self-tapping screws into their
pilot holes, screws through PCB holes that are not modelled) and the residual overlaps; prints the residuals.
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "tracked_bot", "interference.json")
FAST = re.compile(r"_(screw|nut|washer)_\d+(_r)?$|_shoulder_bolt_[lr]$|_arm_axle$")
# a fastener may overlap these parts by design
THREAD_INTO = [(r"chassis_mega$|chassis_sonar_pcb$", "screw through a PCB mounting hole (holes not modelled)"),
               (r"standoff", "screw threads into the Mega standoff"),
               (r"chassis_mg90s_spline$|arm_sg90_spline$", "horn screw into the servo spline"),
               (r"^arm_arm$", "M2 self-tapping screws (SG90 flange, head cover) into their pilot holes"),
               (r"finger_[lr]_rack$", "M2 self-tapping rack pin into the rack's pilot hole")]
PART_PAIRS = []


def load_all(path):
    d = json.load(open(path))
    if isinstance(d, list):
        d = json.loads(d[0]["text"])
    res = d.get("results", [d])
    out = []
    for r in res:
        if isinstance(r, dict) and "interferences" in r:
            out.append(r)
        elif isinstance(r, dict) and "interferences" in r.get("result", {}):
            out.append(r["result"])
    return out


def classify(r):
    intended, residual = [], []
    for it in r["interferences"]:
        a, b = it["a"], it["b"]
        v = round(it.get("volume_mm3", 0.0), 3)
        row = dict(a=a, b=b, volume_mm3=v, center=[round(x, 1) for x in it.get("center", [])])
        fa, fb = bool(FAST.search(a)), bool(FAST.search(b))
        why = None
        if fa and fb:
            why = "screw in its nut / washer / other fastener"
        elif fa or fb:
            other = b if fa else a
            for pat, w in THREAD_INTO:
                if re.search(pat, other):
                    why = w
                    break
        if why:
            row["why"] = why
            intended.append(row)
        else:
            residual.append(row)
    return intended, residual


def main():
    results = load_all(sys.argv[1])
    poses = sys.argv[2].split(",")
    assert len(results) == len(poses), (len(results), poses)
    report = {"note": "SolidCraft inspect.interference on the assembled TRACKED bot: 'home' = all bodies at the build "
                      "pose (arm level, gap 58); the arm/gap poses = arm and fingers at their hard stops, moving "
                      "bodies against every chassis body; usb_access = plug-sized probes (USB-B 18 x 16, barrel 12 x 12) "
                      "from the Mega's jacks out behind the robot against every body; 'intended' = threads and self-tapping screws in pilot holes; "
                      "'residual' = real overlaps (must be empty)", "poses": {}}
    for pose, r in zip(poses, results):
        intended, residual = classify(r)
        report["poses"][pose] = {"bodies_checked": r.get("checked"), "pairs": r.get("count"),
                                 "unchecked": len(r.get("unchecked") or []), "intended": len(intended),
                                 "residual": residual,
                                 "intended_by_reason": {w: sum(1 for i in intended if i["why"] == w)
                                                        for w in sorted({i["why"] for i in intended})}}
        print(f"{pose}: {r.get('checked')} bodies, {r.get('count')} overlapping pairs, {len(intended)} intended, "
              f"{len(residual)} residual, {len(r.get('unchecked') or [])} unchecked")
        for row in residual:
            print("   RESIDUAL", row)
    json.dump(report, open(OUT, "w"), indent=1)


if __name__ == "__main__":
    main()
