"""Isaac Sim 6 software-in-the-loop run of the TRACKED bot on the rough-terrain course.

    flock -o /tmp/isaac.lock ~/isaacsim/python.sh sim/tracked/run_tracked.py --seconds 75 --record sim/out/tracked_rec
    ~/isaacsim/python.sh sim/tracked/make_tracked_video.py sim/out/tracked_rec     # check + HUD + H.264
    ~/isaacsim/python.sh sim/tracked/run_tracked.py --gui

The firmware core (firmware/tracked_bot/src, compiled for the host) runs at 60 Hz against PhysX:
  sensors   HC-SR04 = 3 PhysX raycasts (+-7.5 deg) from the transducers (manifest sensors.sonar_hcsr04), tilting
            with the chassis; MPU-6050 = chassis pitch/roll + yaw rate (finite difference) with noise; encoders =
            sprocket joint angle x track radius -> 24.7 counts per mm of track (2800 counts per 113.3 mm sprocket
            revolution: N20 7 PPR x 100:1, 4x)
  actuators each track's PWM -> DC-motor no-load speed target for its drive sprocket (velocity drive: damping =
            back-EMF, force limit = stall force); the other 6 wheels follow through the belt's mimic joints
Collisions: scene_tracked.py (chassis, gripper, track modules, loose stones, every terrain object).
Writes sim/out/tracked_isaac.json (events, trail, result); with --record DIR also DIR/raw.avi (MJPG, chase camera,
30 fps), DIR/frames.jsonl (firmware state per video frame, for the HUD) and DIR/poses.npz (robot and stone poses
per video frame, for contact_check.py).
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
sys.path.insert(0, SIM)
sys.path.insert(0, HERE)

ap = argparse.ArgumentParser()
ap.add_argument("--seconds", type=float, default=90.0)
ap.add_argument("--record", default="")
ap.add_argument("--gui", action="store_true")
ap.add_argument("--no-cad", action="store_true")
ap.add_argument("--track-mu", type=float, default=None, help="track static friction (default scene_tracked.BELT_MU)")
ap.add_argument("--log", default=os.path.join(SIM, "out", "tracked_isaac.json"))
args = ap.parse_args()

import simapp  # noqa: E402

app = simapp.boot(headless=not args.gui, width=960, height=720)

import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402

import scene_tracked as ST  # noqa: E402
import terrain_spec as T  # noqa: E402
import tracked_cores as TC  # noqa: E402

DT = 1.0 / 60.0
ROOT = "/World/TrackedBot"
rng_noise = random.Random(7)

TC.build()
core = TC.TrackedCore()
stage = simapp.new_stage()
if args.track_mu is not None:
    ST.BELT_MU = args.track_mu
ST.build_all(stage, use_cad=not args.no_cad)
cams = {}
VIEW = (960, 720)
if args.record:
    import cv2
    cams["chase"] = simapp.Camera(stage, "/World/Cams/Chase", (-2.2, -0.8, 0.6), (-1.6, -0.15, 0.05), focal=18,
                                  res=VIEW)
for _ in range(10):
    app.update()
tl = omni.timeline.get_timeline_interface()
tl.play()
app.update()

from isaacsim.core.experimental.prims import Articulation, RigidPrim  # noqa: E402
import omni.physics.core  # noqa: E402

art = Articulation(ROOT)
ROCK_PATHS = [f"{ST.ROCK_ROOT}{k}" for k in range(len(T.rocks()))]
stones = RigidPrim(ROCK_PATHS)
names = [n for s in (1, -1) for n, _, _ in ST.wheel_layout(s)]
idx = art.get_dof_indices(names).numpy()
left_n = len(ST.wheel_layout(1))
sq = omni.physics.core.get_physics_scene_query_interface()
COUNTS_PER_M = 2800.0 / 0.11333
SONAR_SKIP = 0.008                                   # m


def quat_rpy(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def rot(q, v):
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return R @ np.asarray(v, float)


def sonar(p, q):
    o = np.asarray(p) + rot(q, [v / 1000.0 for v in ST.MAN["sensors"]["sonar_hcsr04"]["origin_mm"]])
    best = -1.0
    for da in (-0.13, 0.0, 0.13):
        d = rot(q, (math.cos(da), math.sin(da), 0.0))
        d = d / np.linalg.norm(d)
        # start the ray SONAR_SKIP ahead of the transducers: they sit inside the sonar's own collider box
        ret, hit = sq.raycast_closest(tuple(o + d * SONAR_SKIP), tuple(d), 4.0, False)
        dist = (hit.distance + SONAR_SKIP) * 1000 if ret else -1.0
        if ret and dist >= 20 and (best < 0 or dist < best):
            best = dist
    return best


def motor_targets(pwm):
    duty = max(-1.0, min(1.0, pwm / 255.0)) * ST.F_STALL
    f = max(0.0, abs(duty) - ST.F_C)
    return math.copysign(f / ST.B_EMF, duty) if f > 0 else 0.0   # no-load belt speed (m/s)


t_sim, enc, yaw_prev, yaw_unwrapped = 0.0, [0.0, 0.0], None, 0.0
events, trail = [], []
state_prev = None
writer = None
frame_k = 0
rec = dict(t=[], base_p=[], base_q=[], rock_p=[], rock_q=[])
hud_f = None
cam_hdg = None
if args.record:
    os.makedirs(args.record, exist_ok=True)
    writer = cv2.VideoWriter(os.path.join(args.record, "raw.avi"), cv2.VideoWriter_fourcc(*"MJPG"), 30, VIEW)
    hud_f = open(os.path.join(args.record, "frames.jsonl"), "w")
core.send("A")
t0 = time.time()
while t_sim < args.seconds and app.is_running():
    p, q = art.get_world_poses()
    p, q = p.numpy()[0], q.numpy()[0]
    roll, pitch, yaw = quat_rpy(q)
    if yaw_prev is None:
        yaw_prev = yaw
    dyaw = (yaw - yaw_prev + math.pi) % (2 * math.pi) - math.pi
    yaw_prev = yaw
    jv = art.get_dof_velocities(dof_indices=idx).numpy()[0]
    enc[0] += jv[0] * ST.R_OUT * DT * COUNTS_PER_M          # sprocket_l is the first left joint
    enc[1] += jv[left_n] * ST.R_OUT * DT * COUNTS_PER_M     # sprocket_r is the first right joint
    rng = sonar(p, q)
    out = core.step(t_sim * 1000.0, (enc[0], enc[1]), rng,
                    math.degrees(-pitch) + rng_noise.gauss(0, 0.3),       # ZYX pitch is nose-down positive
                    math.degrees(roll) + rng_noise.gauss(0, 0.3),
                    math.degrees(dyaw / DT) + rng_noise.gauss(0, 0.5), 11800, 1, 0)
    vl, vr = motor_targets(out.pwm_l), motor_targets(out.pwm_r)
    tgt = np.array([[vl / ST.R_OUT] * left_n + [vr / ST.R_OUT] * (len(names) - left_n)])
    art.set_dof_velocity_targets(tgt, dof_indices=idx)
    st = core.state_name()
    if st != state_prev:
        events.append({"t": round(t_sim, 2), "state": st, "x": round(float(p[0]), 3), "y": round(float(p[1]), 3)})
        state_prev = st
    trail.append([round(t_sim, 2), round(float(p[0]), 3), round(float(p[1]), 3), round(float(p[2]), 4),
                  round(math.degrees(-pitch), 1), round(math.degrees(roll), 1)])
    app.update()
    t_sim += DT
    if writer is not None and frame_k % 2 == 0:
        p, q = art.get_world_poses()               # state after this physics step (what the next render shows)
        p, q = p.numpy()[0], q.numpy()[0]
        fwd = rot(q, (1, 0, 0))
        hdg = math.atan2(fwd[1], fwd[0])
        cam_hdg = hdg if cam_hdg is None else cam_hdg + 0.08 * ((hdg - cam_hdg + math.pi) % (2 * math.pi) - math.pi)
        ch = cam_hdg
        eye = (p[0] - 0.55 * math.cos(ch) + 0.25 * math.sin(ch), p[1] - 0.55 * math.sin(ch) - 0.25 * math.cos(ch),
               p[2] + 0.30)
        cams["chase"].set(eye, (p[0], p[1], p[2] + 0.05))
        img = cams["chase"].grab()
        if img is not None:
            writer.write(cv2.resize(img, VIEW))
            d = core.debug()
            hud_f.write(json.dumps(dict(t=round(t_sim, 4), state=st, range_mm=round(rng, 1), pitch=round(math.degrees(-pitch), 2),
                                        roll=round(math.degrees(roll), 2), v=(round(d.v_l, 1), round(d.v_r, 1)),
                                        ref=(round(out.v_ref_l, 1), round(out.v_ref_r, 1)), pwm=(out.pwm_l, out.pwm_r),
                                        vbat=11800, scans=d.scans, backups=d.backups, x=float(p[0]), y=float(p[1]),
                                        hdg=hdg)) + "\n")
            sp, sq_ = stones.get_world_poses()
            rec["t"].append(t_sim)
            rec["base_p"].append(np.asarray(p, float))
            rec["base_q"].append(np.asarray(q, float))
            rec["rock_p"].append(sp.numpy().astype(float))
            rec["rock_q"].append(sq_.numpy().astype(float))
    frame_k += 1

d = core.debug()
result = dict(seconds=round(t_sim, 1), wall_s=round(time.time() - t0, 1), scans=d.scans, backups=d.backups,
              stalls=d.stalls, tilt_events=d.tilt_events, final=[round(float(v), 3) for v in p],
              max_pitch=max(abs(r[4]) for r in trail), max_roll=max(abs(r[5]) for r in trail),
              path_m=round(sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(trail, trail[1:])), 2))
os.makedirs(os.path.dirname(os.path.abspath(args.log)), exist_ok=True)
json.dump({"result": result, "events": events, "trail": trail[::6], "log": core.log[-200:]}, open(args.log, "w"))
print("RESULT", json.dumps(result), flush=True)
print("WHEEL_JV (rad/s, sprocket first; the belt mimic keeps them equal)", [round(float(v), 2) for v in jv], flush=True)
if writer is not None:
    writer.release()
    hud_f.close()
    np.savez_compressed(os.path.join(args.record, "poses.npz"), **{k: np.asarray(v) for k, v in rec.items()})
    json.dump({"result": result, "events": events}, open(os.path.join(args.record, "result.json"), "w"))
tl.stop()
app.close()
