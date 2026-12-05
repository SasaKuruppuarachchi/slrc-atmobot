"""Classify SolidCraft interference results of the AUTO bot (pure python 3, no deps).

usage: python3 cad/tools/auto_interference.py POSE=RESULT.json [POSE=RESULT.json ...]
  RESULT.json = the reply of `inspect.interference` (raw JSON, or the MCP text wrapper [{"type","text"}]) run on the
  assembled design at that pose (see cad/auto_bot/README.md -> Regenerate: build_auto_bot.py also writes
  auto_pose_<name>.json batches that move the arm / fingers to the extremes and back).
Writes cad/auto_bot/interference.json: per pose the intended contacts (threads, press fits, self-tapping screws into
their pilot holes) and the residual overlaps; prints the residuals.
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "auto_bot", "interference.json")
FAST = re.compile(r"_(screw|nut|washer)_\d+$")
# a fastener may overlap these parts by design (thread into the part / self-tapping into a pilot / tapped horn)
THREAD_INTO = [(r"M1\.6", r"motor_[lr]_gearbox", "M1.6 screws thread into the N20 gearbox face"),
               (None, r"chassis_mg996r", "horn screw into the MG996R spline"),
               (None, r"chassis_horn$", "gear screws into the tapped metal disc horn"),
               (None, r"arm_mg90s", "horn screw into the MG90S spline"),
               (None, r"chassis_front_bracket", "M2 self-tapping screws (QTR) into the bracket legs"),
               (None, r"arm_head", "MG90S self-tapping screws into the gripper head"),
               (None, r"finger_[lr]_finger", "M2 self-tapping rack pin into the carriage"),
               (None, r"standoff|stop_pin|stop_sleeve", "screw threads into a standoff / the printed stop sleeve"),
               (None, r"chassis_skid", "screw into the skid's heat-set insert")]
PART_PAIRS = [(r"arm_head|arm_rod_end", r"arm_rod_[lr]", "dia 4 rods pressed into dia 3.9 holes (cheeks, end blocks)"),
              (r"wheel_[lr]_grub", r"wheel_[lr]_nut", "grub screw in its captive nut")]


def load(path):
    d = json.load(open(path))
    if isinstance(d, list):
        d = json.loads(d[0]["text"])
    if "results" in d:      # a batch reply: take the inspect.interference step
        for r in d["results"]:
            if isinstance(r, dict) and "interferences" in r:
                return r
            if isinstance(r, dict) and "interferences" in r.get("result", {}):
                return r["result"]
        raise SystemExit("no inspect.interference result in " + path)
    return d.get("result", d)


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
            for _, pat, w in THREAD_INTO:
                if re.search(pat, other):
                    why = w
                    break
        else:
            for pa, pb, w in PART_PAIRS:
                if (re.search(pa, a) and re.search(pb, b)) or (re.search(pa, b) and re.search(pb, a)):
                    why = w
                    break
        if why:
            row["why"] = why
            intended.append(row)
        else:
            residual.append(row)
    return intended, residual


def main():
    report = {"note": "SolidCraft inspect.interference on the assembled AUTO bot; 'intended' = threads, press fits and "
                      "self-tapping screws in pilot holes; 'residual' = real overlaps (should be empty)", "poses": {}}
    for arg in sys.argv[1:]:
        pose, path = arg.split("=", 1)
        r = load(path)
        intended, residual = classify(r)
        report["poses"][pose] = {"bodies_checked": r.get("checked"), "pairs": r.get("count"),
                                 "unchecked": len(r.get("unchecked") or []), "intended": len(intended),
                                 "residual": residual,
                                 "intended_by_reason": {w: sum(1 for i in intended if i["why"] == w)
                                                        for w in sorted({i["why"] for i in intended})}}
        print(f"{pose}: {r.get('checked')} bodies, {r.get('count')} overlapping pairs, {len(intended)} intended, "
              f"{len(residual)} residual")
        for row in residual:
            print("   RESIDUAL", row)
    json.dump(report, open(OUT, "w"), indent=1)


if __name__ == "__main__":
    main()
