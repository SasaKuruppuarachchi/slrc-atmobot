"""Classify SolidCraft interference results of the MANUAL bot (pure python 3, no deps).

usage: python3 cad/tools/manual_interference.py POSE=RESULT.json [POSE=RESULT.json ...]
  RESULT.json = the reply of the manual_pose_<pose>.json batch (raw JSON, or the MCP text wrapper [{"type","text"}]):
  build_manual_bot.py writes one batch per pose; each moves the claw / fingers / feeder to the pose, runs
  `inspect.interference` on the assembled design and moves everything back (see cad/manual_bot/README.md -> Regenerate).
Writes cad/manual_bot/interference.json: per pose the intended contacts (threads, press fits, self-tapping screws into
their pilot holes, the ball squeezed by the flywheel tyres) and the residual overlaps; prints the residuals.
"""
import json
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(os.path.dirname(HERE), "manual_bot", "interference.json")
FAST = re.compile(r"_(screw|nut|washer)_\d+(_(fl|fr|rl|rr))?$")
# wording of the intended screw-into-part overlaps; a pair is only intended if build_manual_bot.py recorded it in
# fab/fasteners.json -> threaded_into (screw body, part body)
THREAD_INTO = [(r"motor_(fl|fr|rl|rr)_gearbox", "M3 face screws into the tapped 25GA-370 gearbox face"),
               (r"(lift|claw)_servo(_boss|_spline)?$", "horn screw into the MG996R spline"),
               (r"feed_servo_spline$", "horn screw into the SG90 spline"),
               (r"feed_horn$", "feeder pin self-taps into the SG90 horn hole"),
               (r"chassis_breech$", "M2 self-tapping screws into their pilots (pod caps, SG90 bracket)"),
               (r"claw_finger_[lr]_finger$", "M2 self-tapping rack pin into the carriage"),
               (r"standoff|stop_pin|stop_sleeve", "screw threads into a standoff / self-taps into the printed stop sleeve"),
               (r"claw_arm_lift_horn$|claw_arm_claw_horn$", "screws into the tapped aluminium horn")]
PART_PAIRS = [(r"claw_arm_head$|claw_arm_rod_end_[lr]$", r"claw_arm_rod_[lr]\d+$",
               "dia 4 rods pressed into dia 3.9 holes (head cheeks, rod end blocks)"),
              (r"wheel_\w+_grub$", r"wheel_\w+_nut$", "grub screw in its captive nut"),
              (r"chassis_flywheel_[lr]$", r"chassis_fly_motor_[lr]_shaft$", "flywheel hub pressed on the dia 2 shaft"),
              (r"chassis_ball_1$", r"chassis_flywheel_[lr]_oring\d$", "ball squeezed by the flywheel O-ring tyres")]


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


FASTENERS = os.path.join(os.path.dirname(HERE), "manual_bot", "fab", "fasteners.json")
THREADED = {tuple(p) for p in json.load(open(FASTENERS)).get("threaded_into", [])} if os.path.exists(FASTENERS) else set()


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
            scr, other = (a, b) if fa else (b, a)
            if (scr, other) in THREADED:       # exact pairs recorded by build_manual_bot.py (fab/fasteners.json)
                why = "screw threads / self-taps into this part"
                for pat, w in THREAD_INTO:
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
    report = {"note": "SolidCraft inspect.interference on the assembled MANUAL bot; 'intended' = threads, press fits, "
                      "self-tapping screws in pilot holes and the ball squeezed by the flywheels; 'residual' = real "
                      "overlaps (should be empty)", "poses": {}}
    if os.path.exists(OUT):
        report["poses"] = json.load(open(OUT)).get("poses", {})
    for arg in sys.argv[1:]:
        pose, path = arg.split("=", 1)
        r = load(path)
        intended, residual = classify(r)
        report["poses"][pose] = {"bodies_checked": r.get("checked"), "pairs": r.get("count"),
                                 "unchecked": [dict(a=u["a"], b=u["b"], reason=u.get("reason", ""))
                                               for u in (r.get("unchecked") or [])],
                                 "intended": len(intended), "residual": residual,
                                 "intended_by_reason": {w: sum(1 for i in intended if i["why"] == w)
                                                        for w in sorted({i["why"] for i in intended})}}
        print(f"{pose}: {r.get('checked')} bodies, {r.get('count')} overlapping pairs, {len(intended)} intended, "
              f"{len(residual)} residual, {len(r.get('unchecked') or [])} unchecked")
        for row in residual:
            print("   RESIDUAL", row)
    json.dump(report, open(OUT, "w"), indent=1)


if __name__ == "__main__":
    main()
