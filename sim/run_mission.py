"""SLRC 2016 'Avengers' full mission in Isaac Sim (software-in-the-loop).

    ~/isaacsim/python.sh sim/run_mission.py --box 2,6 --record media/demo_raw.mp4

Phases
  0. DRY RUN   : pit covered, gate open, the judges' marks already on the floor (clone stickers + Jedi patch),
                 no blocks. The auto-bot (ATMoBOT) firmware explores the grid (DFS) and maps the marks.
  1. SETUP     : 'judges' remove the pit cover, place clones A/B on their stickers, close the gate.
Clone positions: random like the judges' choice (--seed), or fixed with --box / --clone-b.
  2. MAIN RUN  : auto-bot core (line sensors + ultrasonic from physics) and manual bot (firmware core fed by the
                 ground-truth pilot over the Bluetooth protocol) run concurrently until the ball is scored.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

ap = argparse.ArgumentParser()
ap.add_argument("--box", default="", help="clone A junction i,j (default: random)")
ap.add_argument("--clone-b", default="", help="clone B junction i,j (default: random)")
ap.add_argument("--seed", type=int, default=-1, help="judges' random choice (-1: from the clock)")
ap.add_argument("--record", default="")
ap.add_argument("--gui", action="store_true")
ap.add_argument("--no-cad", action="store_true")
ap.add_argument("--skip-dry", action="store_true", help="use the arena's ground-truth map instead of a dry run")
ap.add_argument("--dry-speedup", type=int, default=6)
ap.add_argument("--max-time", type=float, default=600.0)
ap.add_argument("--closeups", default="", help="directory: also record close-up clips of the gate push and the shot")
ap.add_argument("--motor-scale", default="1.0,0.95", help="AUTO left,right motor strength (real motors differ)")
ap.add_argument("--res", default="1280x720")
ap.add_argument("--log", default=os.path.join(HERE, "out", "mission_log.json"))
args, _ = ap.parse_known_args()

import simapp

W, H = map(int, args.res.split("x"))
app = simapp.boot(headless=not args.gui, width=W, height=H)

import numpy as np
import omni.timeline
from isaacsim.core.simulation_manager import SimulationManager

import arena_spec as A
import cores
import runtime as R
import scene
from gt_pilot import BtLink, GTPilot, Perception

DT = 1.0 / 60.0
DEBUG_AUTO = [x for x in os.environ.get('DEBUG_AUTO', '').split(',') if x]
import random
seed = args.seed if args.seed >= 0 else int(time.time()) % 100000
rng = random.Random(seed)
rand_a, rand_b = A.random_clones(rng)
box_ij = tuple(int(v) for v in args.box.split(",")) if args.box else rand_a
A.CLONE_B = tuple(int(v) for v in args.clone_b.split(",")) if args.clone_b else rand_b
print(f"judges' choice (seed {seed}): clone A {box_ij}, clone B {A.CLONE_B}, Jedi {A.JEDI}", flush=True)

# ----------------------------------------------------------------------------- build
cores.build()
stage = simapp.new_stage()
scene.build_all(stage, box_junction=box_ij, use_cad=not args.no_cad)
cams = {}
rec = None
if args.record:
    import cv2
    import hud
    cams["main"] = simapp.Camera(stage, "/World/Cams/Main", (1.05, -2.25, 1.95), (1.0, 0.80, 0.0), focal=14, res=(W, H))
    cams["chase"] = simapp.Camera(stage, "/World/Cams/Chase", (0, 0, 1), (0, 1, 0), focal=16, res=(W // 3, H // 3))
    rec = hud.Recorder(args.record, hud.CANVAS, fps=30)
# close-up clips (portfolio / docs): a 960x540 camera aimed at the gate while ATMoBOT pushes it, then behind the
# manual bot for the shot; frames are written only inside those windows (30 fps, main run time)
CLOSE_GATE = ((0.62, 0.62, 0.62), (-0.22, 1.42, 0.02))
CLOSE_SHOT = ((1.60, -1.05, 0.55), (2.10, 0.55, 0.12))
close_wr, close_t = {}, {}
if args.closeups:
    import cv2
    os.makedirs(args.closeups, exist_ok=True)
    cams["close"] = simapp.Camera(stage, "/World/Cams/Close", *CLOSE_GATE, focal=16, res=(960, 540))
for _ in range(10):
    app.update()

tl = omni.timeline.get_timeline_interface()


def closeup_frame(state, man_phase):
    """Write a close-up frame when the gate push or the shot is on (every 2nd physics step = 30 fps)."""
    if "close" not in cams or frame_cu[0] % 2:
        frame_cu[0] += 1
        return
    frame_cu[0] += 1
    t_go = close_t.get("gate_open")
    key = None
    if state == "PUSH_GATE" or (t_go is not None and t_sim < t_go + 4.0):
        key = "gate"
    elif any(w in man_phase for w in ("aim north", "spin flywheel", "BALL IN")) or close_t.get("scored", 1e9) + 3.0 > t_sim > close_t.get("scored", 1e9):
        key = "shot"
    if key is None:
        return
    cams["close"].set(*(CLOSE_GATE if key == "gate" else CLOSE_SHOT))
    img = cams["close"].grab()
    if img is None:
        return
    if key not in close_wr:
        close_wr[key] = cv2.VideoWriter(os.path.join(args.closeups, f"{key}.avi"), cv2.VideoWriter_fourcc(*"MJPG"), 30,
                                        (960, 540))
        close_t[key + "_t0"] = round(t_sim - t_main, 2)
    close_wr[key].write(img)


frame_cu = [0]
tl.play()
app.update()

world = R.World(stage)
auto = R.AutoBotRT(stage, world)
auto.motor_scale = tuple(float(v) for v in args.motor_scale.split(","))
man = R.ManualBotRT(stage, world)
auto_core = cores.AutoCore()
man_core = cores.ManualCore()
pilot = GTPilot(clone_a=box_ij)
link = BtLink()

log = {"events": [], "phases": [], "box": box_ij, "clone_b": A.CLONE_B, "jedi": A.JEDI, "seed": seed}
t_sim = 0.0
frame = 0


def event(msg):
    log["events"].append({"t": round(t_sim, 2), "msg": msg})
    print(f"[{t_sim:7.2f}s] {msg}", flush=True)


def park(prim, xyz, yaw=0.0):
    prim.set_world_poses(positions=np.array([xyz]), orientations=np.array([[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]]))
    prim.set_velocities(linear_velocities=np.zeros((1, 3)), angular_velocities=np.zeros((1, 3)))


def reset_robot(rt, xy, yaw):
    rt.art.set_world_poses(positions=np.array([[xy[0], xy[1], 0.0005]]),
                           orientations=np.array([[math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]]))
    rt.art.set_velocities(np.zeros((1, 3)), np.zeros((1, 3)))
    rt.art.set_dof_velocities(np.zeros((1, rt.art.num_dofs)))
    rt.v = [0.0, 0.0]


def chase_view(phase):
    """Pick which robot the PiP camera follows."""
    if phase in ("DRY RUN",):
        return auto
    st = auto_core.state_name()
    if pilot.phase.startswith(("climb", "approach", "grip", "turn south", "through", "line up", "box released",
                               "spin", "BALL")):
        return man
    return auto


def render_frame(phase, timelapse=1):
    global frame
    if rec is None:
        return
    frame += 1
    every = 2 * timelapse
    if frame % every:
        return
    rt = chase_view(phase)
    p, yaw = rt.pose()
    back = 0.55 if rt is auto else 0.75
    eye = (p[0] - back * math.cos(yaw) + 0.25 * math.sin(yaw), p[1] - back * math.sin(yaw) - 0.25 * math.cos(yaw), 0.42)
    tgt = (p[0] + 0.25 * math.cos(yaw), p[1] + 0.25 * math.sin(yaw), 0.05)
    cams["chase"].set(eye, tgt)
    main = cams["main"].grab()
    pip = cams["chase"].grab()
    if main is None:
        return
    a_p, a_yaw = auto.pose()
    m_p, m_yaw = man.pose()
    dd_, pn_ = auto_core.debug()
    mp_ = list(auto_core.get_map())
    rec.write(main, pip, dict(
        t=t_sim, phase=phase, timelapse=timelapse,
        auto_state=auto_core.state_name(), auto_node=(auto_core.out.node_i, auto_core.out.node_j),
        manual_phase=pilot.phase, events=log["events"][-5:],
        auto_pose=(a_p[0], a_p[1], a_yaw), man_pose=(m_p[0], m_p[1], m_yaw),
        line=list(auto_core.inp.line), us=auto_core.inp.us_mm,
        box=world.pose_of(world.box)[0][:3].tolist(), box2=world.pose_of(world.box2)[0][:3].tolist(),
        gate=world.gate_ends(), marks=A.MARKS,
        ball=world.pose_of(world.ball)[0][:3].tolist(), map=mp_, chase="AUTO" if rt is auto else "MANUAL",
        # ATMoBOT sidebar: raw inputs and outputs of the firmware core
        prim=pn_, heading=auto_core.out.heading, pwm_l=auto_core.out.pwm_l, pwm_r=auto_core.out.pwm_r,
        enc_l=auto_core.inp.enc_l, enc_r=auto_core.inp.enc_r, odo=dd_.odo_mm, yaw=dd_.yaw_deg,
        v_ref_l=dd_.v_ref_l, v_ref_r=dd_.v_ref_r, v_enc_l=dd_.v_enc_l, v_enc_r=dd_.v_enc_r,
        pi_l=dd_.pi_l, pi_r=dd_.pi_r, spd_loop=dd_.spd_loop,
        arm=auto_core.out.arm_deg, grip=auto_core.out.grip_mm, path=auto_core.get_path(),
        map_marks=([(k % 8, k // 8) for k in range(80) if mp_[k] & 0x20],
                   [(k % 8, k // 8) for k in range(80) if mp_[k] & 0x40])))


def step_auto(mode, button=0):
    line, us = auto.sense()
    o = auto_core.step(t_sim * 1000.0, line, us, (auto.enc[0], auto.enc[1]), button, mode)
    if DEBUG_AUTO and auto_core.state_name() in DEBUG_AUTO:
        p_, y_ = auto.pose()
        dd, pn = auto_core.debug()
        print(f"  dbg {t_sim:6.2f} {auto_core.state_name():12s} pose=({p_[0]:.3f},{p_[1]:.3f},{p_[2]:.3f},{math.degrees(y_):6.1f})"
              f" line={line} us={us:.0f} pwm=({o.pwm_l},{o.pwm_r}) odo={dd.odo_mm:.0f} fix={dd.node_fix_mm:.0f} {pn} ph={dd.seg_phase} enc={dd.enc_used} node=({o.node_i},{o.node_j})", flush=True)
    auto.actuate(o.pwm_l, o.pwm_r, o.arm_deg, o.grip_mm, DT)
    while auto.events:
        event("AUTO " + auto.events.pop(0))
    return o


def physics_step():
    global t_sim
    app.update()
    t_sim += DT
    world.refresh()


dry_map_edges = None
state_prev = None


def truth_map():
    """Arena ground-truth map in the firmware's EEPROM format (byte j*8+i; bit0 N, 1 E, 2 S, 3 W, 4 visited)."""
    out = bytearray(A.NX * A.NY)
    for i in range(A.NX):
        for j in range(A.NY):
            b = 0x10
            for bit, (di, dj) in enumerate(((0, 1), (1, 0), (0, -1), (-1, 0))):
                if A.segment_exists((i, j), (i + di, j + dj)):
                    b |= 1 << bit
            if (i, j) in A.MARKS["stickers"]:
                b |= 0x20
            if A.MARKS["jedi"] == (i, j):
                b |= 0x40
            out[j * A.NX + i] = b
    return bytes(out)

# ----------------------------------------------------------------------------- phase 0: dry run
park(world.box, (3.3, -0.3, 0.06))
park(world.box2, (3.3, 0.2, 0.06))
A.set_marks([box_ij, A.CLONE_B], A.JEDI)      # the judges' marks are on the floor for the dry run
scene.set_marks_visible(stage, True)
scene.set_pit_cover(stage, True)
world.pit_covered = True
world.open_gate()
world.refresh()
if not args.skip_dry:
    log["phases"].append({"t": 0.0, "name": "DRY RUN"})
    event("DRY RUN: ATMoBOT explores the grid (pit covered, gate open, judges' marks on the floor)")
    btn = 3
    while t_sim < args.max_time:
        o = step_auto(1, 1 if btn > 0 else 0)
        btn -= 1
        s = auto_core.state_name()
        if s != state_prev:
            event(f"AUTO state {s} @ node ({o.node_i},{o.node_j})")
            state_prev = s
        physics_step()
        render_frame("DRY RUN", timelapse=args.dry_speedup)
        if s in ("DRY_DONE", "MAP_DONE", "DONE", "FINISHED") and t_sim > 2.0:
            break
    m = auto_core.get_map()
    dry_map_edges = list(m)
    log["dry_run_map_bytes"] = m.hex()
    event(f"dry run finished, map exported ({len(m)} bytes)")

# ----------------------------------------------------------------------------- phase 1: judges' setup
log["phases"].append({"t": t_sim, "name": "SETUP"})
event(f"SETUP: pit cover off; judges place clone A on {box_ij} and clone B on {A.CLONE_B}, close the gate")
scene.set_pit_cover(stage, False)
world.pit_covered = False
bx, by = A.junction_xy(*box_ij)
park(world.box, (bx, by, A.BOX_SIZE / 2 + 0.001))
cbx, cby = A.junction_xy(*A.CLONE_B)
park(world.box2, (cbx, cby, A.BOX_SIZE / 2 + 0.001))
world.reset_gate()
reset_robot(auto, (A.AUTO_START[0], A.AUTO_START[1] - 0.02), A.AUTO_START_HEADING)
reset_robot(man, A.MANUAL_START, A.MANUAL_START_HEADING)
saved_map = auto_core.get_map()
auto_core = cores.AutoCore()       # power cycle; map comes back from EEPROM
if args.skip_dry:
    saved_map = truth_map()
if saved_map:
    auto_core.set_map(saved_map)
for _ in range(30):
    step_auto(0, 0)
    physics_step()
    render_frame("SETUP")

# ----------------------------------------------------------------------------- phase 2: main run
log["phases"].append({"t": t_sim, "name": "MAIN RUN"})
t_main = t_sim
event("MAIN RUN: start!")
state_prev = None
btn = 3
def _tilt_deg(q):
    """angle between the block's up axis and world up (quaternion w, x, y, z)"""
    w, x, y, z = (float(v) for v in np.asarray(q).ravel()[:4])
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))


pit_filled_logged = gate_cleared_logged = jedi_logged = scored = False
gate_opened_by = None
fouls = 0
foul_on = False
man_last = []
while t_sim - t_main < args.max_time:
    o = step_auto(0, 1 if btn > 0 else 0)
    btn -= 1
    s = auto_core.state_name()
    if s != state_prev:
        event(f"AUTO state {s} @ node ({o.node_i},{o.node_j})")
        state_prev = s
    # ---- manual bot: GT pilot -> Bluetooth lines -> firmware core -> motors
    mp, myaw = man.pose()
    bp, bq = world.pose_of(world.box)
    bv = world.box.get_velocities()[0].numpy()[0]
    gp, _ = world.pose_of(world.box2)
    ap_, _ = auto.pose()
    pc = Perception(t=t_sim, x=mp[0], y=mp[1], yaw=myaw, box=(bp[0], bp[1], bp[2], float(np.linalg.norm(bv))),
                    box2=(gp[0], gp[1], gp[2]), gate_angle=world.gate_angle(), auto_xy=(ap_[0], ap_[1]), auto_state=s, holding=man.grasp.held,
                    ball_loaded=man.ball_loaded, ball_scored=scored, log=[])
    if int(round((t_sim - t_main) / DT)) % max(1, int(round(0.2 / DT))) == 0:   # 5 Hz pose trace (figures)
        log.setdefault("traj", []).append([round(t_sim - t_main, 2), round(float(ap_[0]), 3), round(float(ap_[1]), 3),
                                           round(float(mp[0]), 3), round(float(mp[1]), 3), s, pilot.phase,
                                           round(float(bp[0]), 3), round(float(bp[1]), 3), round(float(bp[2]), 3),
                                           round(_tilt_deg(bq), 1)])
    lines = pilot.step(pc)
    for msg in pc.log:
        event(msg)
    for ln in link.filter(lines, t_sim):
        man_core.send(ln)
    mo = man_core.step(t_sim * 1000.0)
    man.actuate(mo.pwm_l, mo.pwm_r, mo.lift_deg, mo.claw_mm, mo.fly_pwm, mo.feed, DT)
    while man.events:
        event("MANUAL " + man.events.pop(0))
    if pilot.reload_request:
        pilot.reload_request = False
        man.reload()
    physics_step()
    render_frame("MAIN RUN")
    closeup_frame(s, pilot.phase)
    # ---- referee
    if not pit_filled_logged and world.box_in_pit():
        pit_filled_logged = True
        event("REFEREE: box is in the pit - the grid is connected")
    d_man = R.footprint_dist_to_gate(world, (mp[0], mp[1], myaw), 0.155, 0.125)
    d_auto = R.footprint_dist_to_gate(world, (ap_[0], ap_[1], auto.pose()[1]), 0.10, 0.11)
    if world.update_gate_latch():
        gate_opened_by = "AUTO" if d_auto < d_man else "MANUAL"
        event(f"REFEREE: gate pushed past the latch by the {gate_opened_by} bot - it swings open")
        if gate_opened_by != "AUTO":
            fouls += 1
    if not gate_cleared_logged and world.gate_angle() > 80.0:
        gate_cleared_logged = True
        close_t["gate_open"] = t_sim
        event("REFEREE: gate fully open - the manual bot may leave its pocket")
    touching = d_man < 0.004
    if touching and not foul_on:
        fouls += 1
        event("REFEREE: FOUL - manual bot touched the gate (only the auto bot may push it)")
    foul_on = touching
    jx, jy = A.junction_xy(*A.JEDI)
    if not jedi_logged and math.hypot(gp[0] - jx, gp[1] - jy) < 0.03 and gp[2] < 0.07:
        jedi_logged = True
        event("REFEREE: clone B placed on the Jedi zone - the target is clear")
    if not scored and R.ball_in_target(world):
        scored = True
        close_t["scored"] = t_sim
        event("REFEREE: BALL IN THE TARGET!")
    if scored and pilot.done:
        for _ in range(90):
            physics_step()
            render_frame("MAIN RUN")
            closeup_frame(s, pilot.phase)
        break

log["result"] = {"scored": scored, "main_run_time_s": round(t_sim - t_main, 2), "fouls": fouls,
                 "bt_peak_bytes_per_s": round(link.peak), "bt_budget_bytes_per_s": link.budget,
                 "pit_filled": pit_filled_logged, "gate_opened_by": gate_opened_by, "gate_open": gate_cleared_logged,
                 "clone_b_on_jedi": jedi_logged}
event(f"RESULT {log['result']}")
os.makedirs(os.path.dirname(args.log), exist_ok=True)
with open(args.log, "w") as f:
    json.dump(log, f, indent=1)
if rec is not None:
    rec.close()
for w_ in close_wr.values():
    w_.release()
tl.stop()
app.close()
