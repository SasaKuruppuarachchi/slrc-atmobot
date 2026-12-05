"""Cut the raw Isaac Sim recording into the demo video.

    ~/isaacsim/python.sh sim/make_demo.py media/demo_master.webm sim/out/mission_full.json media/demo.mp4 [kbps]

* title + task cards
* dry run (already x6 in the master) sped up x2 more
* main run at x2, except real-time windows around the key events in the mission log
* results card
Output: 1600x720 @ 20 fps (the HUD canvas: sensor sidebar | 3-D view | chase cam + map). A .mp4 name gives H.264 (GStreamer openh264enc, default 3000 kbps);
a .webm name gives VP9 straight from OpenCV.
"""
import json
import os
import subprocess
import sys

import cv2
import numpy as np

src, log_path, out = sys.argv[1], sys.argv[2], sys.argv[3]
KBPS = int(sys.argv[4]) if len(sys.argv) > 4 else 3000
W, H, FPS = 1600, 720, 20
S = H / 540.0                    # card layout was designed at 960 x 540
SRC_FPS = 30
DRY_TL = 6                       # dry-run time-lapse factor used by run_mission.py
KEY_WORDS = ("grasp", "release", "REFEREE", "launch", "PUSH_GATE", "DROP_BOX", "PLACE_JEDI", "approach check",
             "GRAB_BOX", "GRAB_CLONE2", "WAIT_PICKUP")
WIN = (2.0, 3.5)                 # seconds of real-time video before/after each key event

log = json.load(open(log_path))
ev = log["events"]
phases = {p["name"]: p["t"] for p in log["phases"]}
t_dry_end = phases.get("SETUP", 0.0)


def frame_of(t):
    """Master video frame index for sim time t (see run_mission.render_frame)."""
    if t <= t_dry_end:
        return int(t * SRC_FPS / DRY_TL)
    return int(t_dry_end * SRC_FPS / DRY_TL + (t - t_dry_end) * SRC_FPS)


key_frames = []
for e in ev:
    if e["t"] >= t_dry_end and any(k in e["msg"] for k in KEY_WORDS):
        key_frames.append((frame_of(e["t"] - WIN[0]), frame_of(e["t"] + WIN[1])))

FONT = cv2.FONT_HERSHEY_DUPLEX
MP4 = out.lower().endswith(".mp4")
tmp = out + ".tmp.avi" if MP4 else out
if MP4:   # near-lossless intermediate, H.264 encode below
    wr = cv2.VideoWriter(tmp, cv2.VideoWriter_fourcc(*"MJPG"), FPS, (W, H))
    wr.set(cv2.VIDEOWRITER_PROP_QUALITY, 97)
else:
    wr = cv2.VideoWriter(tmp, cv2.VideoWriter_fourcc(*"VP90"), FPS, (W, H))


def card(lines, secs, accent=(0, 200, 255)):
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = (28, 22, 18)
    cv2.rectangle(img, (0, 0), (W, int(8 * S)), accent, -1)
    y = int(90 * S)
    for k, (txt, sc) in enumerate(lines):
        sc *= S
        col = accent if k == 0 else (235, 235, 235)
        th = 2 if k == 0 else 1
        (tw, _), _ = cv2.getTextSize(txt, FONT, sc, th)
        cv2.putText(img, txt, ((W - tw) // 2 if k == 0 else int(70 * S), y), FONT, sc, col, th, cv2.LINE_AA)
        y += int(46 * sc) + int(14 * S)
    for _ in range(int(secs * FPS)):
        wr.write(img)


card([("SLRC 2016 'Avengers' - winning run, rebuilt", 1.0),
      ("University category, Sri Lanka Robotics Challenge 2016", 0.7),
      ("", 0.5),
      ("- 2 robots modelled in SolidCraft CAD (STEP / STL)", 0.62),
      ("- Arduino Mega firmware, rebuilt from scratch", 0.62),
      ("- the SAME firmware cores run in Isaac Sim (software-in-the-loop)", 0.62),
      ("- DC-motor wheel physics; ATMoBOT: line PD + per-wheel encoder speed PI", 0.62),
      ("- manual bot driven by a ground-truth pilot over its Bluetooth protocol", 0.62)], 5.0)
card([("The task", 1.0),
      ("0. Dry run: ATMoBOT maps the grid, the clone stickers and the Jedi zone", 0.6),
      ("1. Judges put the clone blocks on their stickers, close the gate", 0.6),
      ("2. ATMoBOT (red start) drives to clone A's sticker, sets it down beside the grid", 0.6),
      ("3. ATMoBOT pushes the GATE open (only it may push it) and checks it by sonar", 0.6),
      ("4. MANUAL leaves through the gate, drops clone A INTO THE PIT", 0.6),
      ("5. ATMoBOT crosses the pit, takes clone B to the JEDI ZONE", 0.6),
      ("6. MANUAL shoots the ball into the target hole", 0.6)], 8.0)

cap = cv2.VideoCapture(src)
n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
dry_frames = frame_of(t_dry_end)
idx = 0
acc = 0.0
while True:
    ok, f = cap.read()
    if not ok:
        break
    if idx < dry_frames:
        speed = 2.0
    else:
        speed = 1.0 if any(a <= idx <= b for a, b in key_frames) else 2.0
    # resample SRC_FPS -> FPS with the chosen speed
    acc += FPS / SRC_FPS / speed
    while acc >= 1.0:
        g = f if f.shape[1] == W else cv2.resize(f, (W, H), interpolation=cv2.INTER_AREA)
        if speed > 1:   # bottom of the HUD side column
            cv2.putText(g, f"playback x{int(speed * (DRY_TL if idx < dry_frames else 1))}", (W - 310, H - 12), FONT,
                        0.6, (0, 220, 255), 2, cv2.LINE_AA)
        wr.write(g)
        acc -= 1.0
    idx += 1

r = log.get("result", {})
card([("Result", 1.0),
      (f"Ball in the target: {'YES' if r.get('scored') else 'no'}    main run: {r.get('main_run_time_s', '?')} s sim time", 0.66),
      (f"Gate opened by: {r.get('gate_opened_by')}   pit filled: {r.get('pit_filled')}   fouls: {r.get('fouls')}", 0.66),
      (f"Clone B on the Jedi zone: {r.get('clone_b_on_jedi')}", 0.66),
      ("", 0.5),
      ("Repo: cad/  hardware/  firmware/  sim/  docs/", 0.62),
      ("2016 original: Team run video (not included); rebuilt 2026 with Claude Code", 0.55)], 6.0)
wr.release()
if MP4:
    subprocess.run(["gst-launch-1.0", "-q", "filesrc", f"location={tmp}", "!", "avidemux", "!", "jpegdec", "!",
                    "videoconvert", "!", "video/x-raw,format=I420", "!", "openh264enc", f"bitrate={KBPS * 1000}",
                    "rate-control=bitrate", "complexity=high", "!", "h264parse", "!", "mp4mux", "faststart=true",
                    "!", "filesink", f"location={out}"], check=True)
    os.remove(tmp)
print("wrote", out)
