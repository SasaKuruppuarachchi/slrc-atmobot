"""Demo video, stills and poster of the TRACKED bot from a recorded Isaac PhysX run (no ffmpeg: GStreamer openh264enc).

    flock -o /tmp/isaac.lock ~/isaacsim/python.sh sim/tracked/run_tracked.py --seconds 75 --record sim/out/tracked_rec
    ~/isaacsim/python.sh sim/tracked/make_tracked_video.py sim/out/tracked_rec

Steps (aborts before writing anything if step 1 fails):
  1. contact_check.check_log(REC/poses.npz): every recorded frame, every visual vertex of the robot (chassis, track
     bands, sprockets, gripper) against the ground, bumps, ramp, crates, walls and each stone at its logged pose;
     a frame deeper than --tol mm fails the whole run. Result -> REC/contact.json
  2. media/tracked_demo.mp4   : title card, chase view + firmware HUD (REC/frames.jsonl), x2 after --fast-after s,
                                result card
  3. media/tracked_isaac.mp4  : the raw Isaac chase view at x1 with a short title card
  4. docs/img/sim_tracked_{bumps,ramp,rubble,scan}.png (raw view), REC/hud_<still>.png (the same moments with the
     HUD) and REC/poster.png (HUD frame on the ramp). REC/contact.json is reused if newer than REC/poses.npz.
"""
from __future__ import annotations

import argparse
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path.insert(0, HERE)
import contact_check as CC  # noqa: E402
import hud_tracked as HUD  # noqa: E402
import terrain_spec as T  # noqa: E402

FPS = 30
TITLE = "TRACKED bot  |  firmware core in the loop  |  Isaac Sim PhysX"


def small_card(lines, size, frames, writer):
    w, h = size
    img = np.zeros((h, w, 3), np.uint8)
    img[:] = HUD.BG
    cv2.rectangle(img, (0, 0), (w, 8), HUD.ACC, -1)
    y = 250
    for k, (s, sc) in enumerate(lines):
        th = 2 if k == 0 else 1
        (tw, _), _ = cv2.getTextSize(s, HUD.FONT, sc, th)
        cv2.putText(img, s, ((w - tw) // 2, y), HUD.FONT, sc, HUD.ACC if k == 0 else HUD.WHITE, th, cv2.LINE_AA)
        y += int(46 * sc) + 22
    for _ in range(frames):
        writer.write(img)


def still_key(info, taken):
    x, p, r = info["x"], info["pitch"], info["roll"]
    conds = (("bumps", abs(x - T.BUMPS[1][0]) < 0.04 and p > 3),
             ("ramp", T.RAMP["x"][0] + 0.05 < x < T.RAMP["x"][1] and p > 8),
             ("rubble", T.RUBBLE["x"][0] + 0.3 < x < T.RUBBLE["x"][1] - 0.1
                        and T.RUBBLE["y"][0] < info["y"] < T.RUBBLE["y"][1]),
             ("scan", info["state"] == "SCAN_RIGHT"))
    for key, c in conds:
        if c and key not in taken:
            return key
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("rec")
    ap.add_argument("--tol", type=float, default=2.0, help="max allowed penetration of a visual vertex (mm)")
    ap.add_argument("--fast-after", type=float, default=32.0)
    ap.add_argument("--demo", default=os.path.join(REPO, "media", "tracked_demo.mp4"))
    ap.add_argument("--isaac", default=os.path.join(REPO, "media", "tracked_isaac.mp4"))
    ap.add_argument("--stills", default=os.path.join(REPO, "docs", "img"))
    ap.add_argument("--kbps", type=int, default=2200)
    a = ap.parse_args()

    poses, cj = os.path.join(a.rec, "poses.npz"), os.path.join(a.rec, "contact.json")
    if os.path.exists(cj) and os.path.getmtime(cj) > os.path.getmtime(poses) and json.load(open(cj))["tol_mm"] == a.tol:
        chk = json.load(open(cj))           # this recording was already checked (the check takes ~10 min)
        print("contact check (cached):", json.dumps(chk))
    else:
        chk = CC.check_log(poses, a.tol)
        json.dump(chk, open(cj, "w"), indent=1)
    if chk["frames_over_tol"]:
        sys.exit(f"ABORT: {chk['frames_over_tol']} frames penetrate deeper than {a.tol} mm, worst {chk['worst'][:3]}")

    infos = [json.loads(s) for s in open(os.path.join(a.rec, "frames.jsonl"))]
    res = json.load(open(os.path.join(a.rec, "result.json")))["result"]
    cap = cv2.VideoCapture(os.path.join(a.rec, "raw.avi"))
    demo_avi = os.path.splitext(a.demo)[0] + ".tmp.avi"
    isaac_avi = os.path.splitext(a.isaac)[0] + ".tmp.avi"
    wd = cv2.VideoWriter(demo_avi, cv2.VideoWriter_fourcc(*"MJPG"), FPS, (HUD.W, HUD.H))
    wi = cv2.VideoWriter(isaac_avi, cv2.VideoWriter_fourcc(*"MJPG"), FPS, (HUD.VIEW_W, HUD.H))
    HUD.card([("Rough-terrain mini tracked robot (2016), rebuilt", 0.95),
              ("Laser-cut 4 mm perspex, Pololu 30T tracks, staggered N20 drives", 0.62),
              ("Front gripper (MG90S arm + SG90 rack-and-pinion fingers), stowed", 0.62),
              ("Arduino Mega on the deck: the SAME firmware core runs in this simulation", 0.62),
              ("Per-track encoder speed PI, IMU heading hold, sonar scan,", 0.62),
              ("stall and tilt recovery, battery monitor", 0.62),
              ("", 0.5),
              ("Isaac Sim PhysX: colliders on every plate, track module, gripper link,", 0.5),
              ("stone, bump and ramp; loose stones are dynamic", 0.5)], int(FPS * 5), wd)
    small_card([("TRACKED bot - Isaac Sim PhysX run", 0.9), ("raw chase camera, real time", 0.6),
                ("firmware core in the loop, contact-checked frames", 0.6)], (HUD.VIEW_W, HUD.H), int(FPS * 2.5), wi)
    mp = HUD.Map()
    taken, poster, event = {}, None, ""
    prev_state = None
    n = 0
    for k, info in enumerate(infos):
        ok, view = cap.read()
        if not ok:
            break
        wi.write(view)
        st = info["state"]
        if st != prev_state and st in ("SCAN_LEFT", "BACKUP", "TILT_RECOVER"):
            event = f"{info['t']:5.1f} s  {st}"
        prev_state = st
        rng = info["range_mm"]
        mimg = mp.draw(info["x"], info["y"], info["hdg"], rng / 1000.0 if rng > 0 else None)
        speed = 1 if info["t"] < a.fast_after else 2
        key = still_key(info, taken)
        if key:
            taken[key] = round(info["t"], 2)
            cv2.imwrite(os.path.join(a.stills, f"sim_tracked_{key}.png"), view)
        skip = speed == 2 and k % 2
        if skip and not key:
            continue
        frame = HUD.panel(view, dict(info, speed=speed, event=event), mimg, title=TITLE)
        if key:
            cv2.imwrite(os.path.join(a.rec, f"hud_{key}.png"), frame)
        if key == "ramp":
            poster = frame
        if skip:
            continue
        wd.write(frame)
        n += 1
    HUD.card([("Result (Isaac Sim PhysX)", 0.95),
              (f"{res['seconds']} s autonomous, {res['path_m']} m driven", 0.6),
              (f"max pitch {res['max_pitch']:.1f} deg, roll {res['max_roll']:.1f} deg", 0.6),
              (f"sonar scans {res['scans']}, back-offs {res['backups']}, stalls {res['stalls']}", 0.6),
              (f"contact check: {chk['frames']} frames, max penetration {chk['max_depth_mm']} mm", 0.6),
              ("", 0.5),
              ("Repo: cad/tracked_bot  firmware/tracked_bot  sim/tracked  hardware/", 0.55)], int(FPS * 5), wd)
    wd.release()
    wi.release()
    if poster is None:
        poster = frame
    cv2.imwrite(os.path.join(a.rec, "poster.png"), poster)
    HUD.to_mp4(demo_avi, a.demo, a.kbps)
    HUD.to_mp4(isaac_avi, a.isaac, a.kbps)
    out = dict(stills=taken, demo_frames=n, contact=chk)
    json.dump(out, open(os.path.join(a.rec, "video.json"), "w"), indent=1)
    print("STILLS", taken, "missing", [k for k in ("bumps", "ramp", "rubble", "scan") if k not in taken])
    for p in (a.demo, a.isaac):
        print("wrote", p, os.path.getsize(p) // 1024, "KB")


if __name__ == "__main__":
    main()
