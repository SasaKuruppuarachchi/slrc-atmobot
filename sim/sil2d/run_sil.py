#!/usr/bin/env python3
"""2-D software-in-the-loop tests of the AUTO bot core (firmware/build/libauto_core.so).

  python3 sim/sil2d/run_sil.py                 # dry run + main run for all 12 box positions
  python3 sim/sil2d/run_sil.py --box 2,6       # one main run (uses the dry-run map)
  python3 sim/sil2d/run_sil.py --variants      # + robustness variants (no encoders = feed-forward only,
                                               #   wheel/motor mismatch, dragging wheel, mass, noise, motor dead
                                               #   band, fused HC-SR04 + Sharp range sensor)

(a) dry run with the pit covered and the judges' marks on the floor (clone stickers for clone A and
    clone B, Jedi patch; no blocks yet): the exported map must equal the arena's real segments reachable
    from the start junction, with sticker bits on exactly the two sticker junctions and the Jedi bit on
    the Jedi junction. Also once on the plain grid (no marks).
(b) main run per BOX_ZONE position of clone A, with the map of that position's dry run (pit open; the manual-bot stand-in collects clone A 4 s after the handover
    and fills the pit 20 s after the pickup and the gate opening): mission completes, clone A handed over the closed gate (lands
    north of it, y > 1.41 m), collected, then in the pit, lane gate opened by AUTO after the pickup (only contact = PUSH_GATE), clone B on the floor within 30 mm of the Jedi
    junction, robot parked clear of the line of fire (column 7 south of the target, +- 0.10 m), no other collisions, no wheel in the open pit,
    time limit.
Plots: sim/sil2d/out/*.svg, summary: sim/sil2d/out/results.json
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
import arena_spec as A  # noqa: E402
import fwcores as cores  # noqa: E402
import svgplot  # noqa: E402
import world as W  # noqa: E402
from world import World, rects_overlap  # noqa: E402

OUT = os.path.join(HERE, "out")
TERMINAL = {"DONE", "DRY_DONE", "ERROR", "ABORTED"}
MAIN_TIME_LIMIT = 300.0       # s, whole mission incl. waiting for the pit to be filled
FIRE_CORRIDOR = (A.hole_center()[0] - 0.10, A.GRID_BOARD[1], A.hole_center()[0] + 0.10, A.TARGET["y"][0])  # ball path +- 0.10 m
JEDI_TOL = 0.030


def run_auto(lib, world, mode, map_bytes=None, t_max=900.0, button_at=0.3, us_period=0.03, trace=None):
    lib.auto_init()
    if map_bytes is not None:
        cores.set_map(lib, map_bytes)
    inp, out, dbg = cores.AutoInputs(), cores.AutoOutputs(), cores.AutoDebug()
    samples, transitions = [], []
    last = None
    us = -1.0
    t_us = -1.0
    k = 0
    t_end = None
    while world.t < t_max:
        inp.t_ms = int(round(world.t * 1000))
        q = world.qtr()
        for i in range(8):
            inp.line[i] = q[i]
        if world.t - t_us >= us_period - 1e-9:
            us = world.ultrasonic_mm()
            t_us = world.t
        inp.us_mm = us
        inp.enc_l, inp.enc_r = world.encoder_ticks()
        inp.button = 1 if button_at <= world.t < button_at + 0.05 else 0
        inp.start_mode = mode
        lib.auto_step(inp, out)
        name = lib.auto_state_name(out.state).decode()
        if name != last:
            lib.auto_get_debug(dbg)
            transitions.append((round(world.t, 2), name, (out.node_i, out.node_j), out.heading))
            last = name
        if world.t > button_at + 0.1 and name in TERMINAL:
            t_end = world.t
            break
        world.robot_state = name
        if trace is not None:
            lib.auto_get_debug(dbg)
            trace(world, out, dbg, name)
        world.step(out.pwm_l, out.pwm_r, out.arm_deg, out.grip_mm)
        if k % 5 == 0:
            samples.append((world.x, world.y, name))
        k += 1
    samples.append((world.x, world.y, last))
    lib.auto_get_debug(dbg)
    return dict(state=last, t_end=t_end, samples=samples, transitions=transitions,
                node=(out.node_i, out.node_j), heading=out.heading,
                debug=dict(err=dbg.err_code, pit_tries=dbg.pit_tries, enc_used=dbg.enc_used,
                           box_found=dbg.box_found, clone2_found=dbg.clone2_found,
                           clone_a_node=dbg.clone_a_node, clone_a_sticker=dbg.clone_a_sticker,
                           clone_b_sticker=dbg.clone_b_sticker, jedi_node=dbg.jedi_node))


def reachable_segments(start=A.AUTO_START_JUNCTION):
    seen, stack = {start}, [start]
    while stack:
        n = stack.pop()
        for m in A.neighbours(n):
            if m not in seen:
                seen.add(m)
                stack.append(m)
    return {(a, b) for a, b in A.all_segments() if a in seen}


def map_marks(m):
    st = sorted((k % A.NX, k // A.NX) for k in range(A.NX * A.NY) if m[k] & 0x20)
    jd = sorted((k % A.NX, k // A.NX) for k in range(A.NX * A.NY) if m[k] & 0x40)
    return st, jd


def dry_run(lib, tag="dry_run", box=None, **wkw):
    # the judges' marks are on the floor during the dry run (stickers + Jedi patch); the blocks come later
    if box is not None:
        A.set_marks([box, A.CLONE_B], A.JEDI)
    else:
        A.set_marks()
    exp_st = sorted([tuple(box), tuple(A.CLONE_B)]) if box is not None else []
    exp_jd = [tuple(A.JEDI)] if box is not None else []
    w = World(pit_state="covered", with_box=False, with_gate=False, **wkw)
    t0 = time.time()
    r = run_auto(lib, w, mode=1)
    wall = time.time() - t0
    m = cores.get_map(lib)
    got = cores.map_segments(m)
    exp = reachable_segments()
    missing, extra = sorted(exp - got), sorted(got - exp)
    st, jd = map_marks(m)
    marks_ok = st == exp_st and jd == exp_jd
    A.set_marks()
    home_err = ((w.x - A.AUTO_START[0]) ** 2 + (w.y - A.AUTO_START[1]) ** 2) ** 0.5
    ok = (r["state"] == "DRY_DONE" and not missing and not extra and marks_ok and not w.collisions and home_err < 0.05)
    res = dict(name=tag, ok=ok, state=r["state"], t=r["t_end"], segments=len(got), expected=len(exp),
               stickers=st, jedi=jd, marks_ok=marks_ok,
               missing=missing, extra=extra, collisions=w.collisions, home_err_mm=round(home_err * 1000, 1),
               wall_s=round(wall, 1), enc_used=r["debug"]["enc_used"])
    lines = [f"state {r['state']}  t={r['t_end'] and round(r['t_end'], 1)} s  segments {len(got)}/{len(exp)}  "
             f"missing {len(missing)} extra {len(extra)}  back on start square: {res['home_err_mm']} mm",
             "map: " + ("EQUAL to the arena's reachable segments" if not missing and not extra else "MISMATCH")
             + f"   stickers {st}  Jedi {jd}  " + ("(correct)" if marks_ok else f"(expected {exp_st} / {exp_jd})")]
    if box is not None:
        A.set_marks([box, A.CLONE_B], A.JEDI)   # draw them
    try:
        svgplot.trajectory_svg(os.path.join(OUT, f"{tag}.svg"), r["samples"], f"DRY RUN ({tag}) - {'PASS' if ok else 'FAIL'}",
                               lines, pit_state="covered")
    finally:
        A.set_marks()
    return res, m


def main_run(lib, map_bytes, box, tag=None, fill_delay=20.0, **wkw):
    tag = tag or f"main_box_{box[0]}_{box[1]}"
    A.set_marks([box, A.CLONE_B], A.JEDI)
    w = World(box=box, pit_state="open", fill_delay=fill_delay, **wkw)
    t0 = time.time()
    try:
        r = run_auto(lib, w, mode=0, map_bytes=map_bytes, t_max=MAIN_TIME_LIMIT + 60)
    finally:
        A.set_marks()
    wall = time.time() - t0
    g = w.gate
    gate_ok = (g.open and abs(g.ang - A.GATE_OPEN_DEG) < 1.0 and bool(g.contacts)
               and all(st == "PUSH_GATE" for _, st in g.contacts))
    jx, jy = A.junction_xy(*A.JEDI)
    cb = w.clone_b
    jedi_err = ((cb.x - jx) ** 2 + (cb.y - jy) ** 2) ** 0.5
    jedi_ok = cb.state == "floor" and jedi_err <= JEDI_TOL
    robot_clear = not w.body_hits(FIRE_CORRIDOR)
    clone_a_ok = w.box.state == "pit"
    # set down beside the grid (fully outside the board's west edge), north of the gate, and collected
    handover_ok = (w.handover_xy is not None and w.handover_xy[0] + A.BOX_SIZE / 2 < A.GRID_BOARD[0]
                   and w.handover_xy[1] > A.GATE_HINGE[1] + 0.2 and w.t_pickup is not None)
    gate_after = g.t_open is not None and w.t_lane is not None and g.t_open > w.t_pickup if w.t_pickup else False
    t_end = r["t_end"]
    timely = t_end is not None and t_end <= MAIN_TIME_LIMIT
    exp_node = box[1] * 8 + box[0]
    ok = (r["state"] == "DONE" and gate_ok and handover_ok and gate_after and jedi_ok and robot_clear and clone_a_ok and not w.collisions
          and not w.fell_in_pit and timely and r["debug"]["clone_a_node"] == exp_node
          and r["debug"]["clone_a_sticker"] == exp_node)
    res = dict(name=tag, box=box, ok=ok, state=r["state"], t=t_end and round(t_end, 1),
               t_handover=w.t_lane and round(w.t_lane, 1), handover_xy=w.handover_xy, handover_ok=handover_ok,
               t_pickup=w.t_pickup and round(w.t_pickup, 1), gate_after_pickup=gate_after, t_gate_open=g.t_open and round(g.t_open, 1),
               t_pit_filled=w.t_filled and round(w.t_filled, 1), pit_tries=r["debug"]["pit_tries"],
               gate_ok=gate_ok, gate_angle=round(g.ang, 1), gate_contact_states=sorted({st for _, st in g.contacts}),
               gate_first_contact=g.contacts[0][0] if g.contacts else None,
               clone_a_state=w.box.state, clone_a_node_reported=r["debug"]["clone_a_node"],
               clone_b_xy=(round(cb.x, 3), round(cb.y, 3)), clone_b_state=cb.state,
               jedi_err_mm=round(jedi_err * 1000, 1), jedi_ok=jedi_ok, robot_clear=robot_clear,
               collisions=w.collisions, fell_in_pit=w.fell_in_pit, err=r["debug"]["err"],
               grabs=[e for e in w.events if e["what"] in ("grab", "grab_miss")],
               final_pose=(round(w.x, 3), round(w.y, 3)), wall_s=round(wall, 1), enc_used=r["debug"]["enc_used"])
    lines = [f"state {r['state']}  mission {res['t']} s  handover {res['t_handover']} s at {w.handover_xy}  "
             f"gate open {res['t_gate_open']} s  pit filled {res['t_pit_filled']} s  probes {res['pit_tries']}",
             f"clone B {res['clone_b_xy']} on Jedi: {jedi_err * 1000:.1f} mm  robot clear of the line of fire: {robot_clear}  "
             f"collisions: {w.collisions or 'none'}  grabs: " +
             ", ".join(f"{e['obj']} {e['err_mm']}mm" for e in res["grabs"] if e["what"] == "grab")]
    A.set_marks([box, A.CLONE_B], A.JEDI)   # draw the marks
    try:
        svgplot.trajectory_svg(os.path.join(OUT, f"{tag}.svg"), r["samples"],
                               f"MAIN RUN clone A at {box} - {'PASS' if ok else 'FAIL'}", lines,
                               pit_state="filled" if w.t_filled else "open", box=box, gate=g,
                               box_final=cb.rect())
    finally:
        A.set_marks()
    res["transitions"] = r["transitions"]
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--box", help="single box position i,j")
    ap.add_argument("--variants", action="store_true", help="also run robustness variants")
    ap.add_argument("--no-build", action="store_true")
    ap.add_argument("-v", action="store_true", help="print state transitions")
    a = ap.parse_args()
    if not a.no_build:
        cores.build()
    lib = cores.load_auto()
    os.makedirs(OUT, exist_ok=True)
    results = dict(dry=[], main=[])

    def report_dry(dres):
        print(f"[{'PASS' if dres['ok'] else 'FAIL'}] {dres['name']}: {dres['state']} t={dres['t'] and round(dres['t'], 1)} s "
              f"segments {dres['segments']}/{dres['expected']} missing={dres['missing']} extra={dres['extra']} "
              f"stickers={dres['stickers']} jedi={dres['jedi']} "
              f"home_err={dres['home_err_mm']} mm collisions={dres['collisions']} ({dres['wall_s']} s wall)")

    dres, _ = dry_run(lib, tag="dry_run_plain")   # no marks on the floor
    results["dry"].append(dres)
    report_dry(dres)

    boxes = [tuple(int(v) for v in a.box.split(","))] if a.box else A.BOX_ZONE
    for b in boxes:
        dres, mbytes = dry_run(lib, tag=f"dry_run_box_{b[0]}_{b[1]}", box=b)
        results["dry"].append(dres)
        report_dry(dres)
        with open(os.path.join(OUT, f"dry_run_map_{b[0]}_{b[1]}.bin"), "wb") as f:
            f.write(mbytes)
        r = main_run(lib, mbytes, b)
        results["main"].append(r)
        print(f"[{'PASS' if r['ok'] else 'FAIL'}] clone A {b}: {r['state']} t={r['t']} s (handover "
              f"{r['t_handover']} s at {r['handover_xy']}, gate open {r['t_gate_open']} s, pit filled {r['t_pit_filled']} s, "
              f"probes {r['pit_tries']}) gate_ok={r['gate_ok']} jedi_err={r['jedi_err_mm']} mm "
              f"robot_clear={r['robot_clear']} collisions={r['collisions']} err={r['err']} ({r['wall_s']} s wall)")
        if a.v or not r["ok"]:
            for tr in r["transitions"]:
                print("     ", tr)

    if not a.box:   # the judges may also put clone B anywhere on the line of fire
        for cb in A.CLONE_B_ZONE:
            if tuple(cb) == tuple(A.CLONE_B):
                continue
            saved, A.CLONE_B = A.CLONE_B, tuple(cb)
            try:
                b = (2, 6)
                dres, mbytes = dry_run(lib, tag=f"dry_run_cloneB_{cb[0]}_{cb[1]}", box=b)
                results["dry"].append(dres)
                report_dry(dres)
                r = main_run(lib, mbytes, b, tag=f"main_cloneB_{cb[0]}_{cb[1]}")
                results["main"].append(r)
                print(f"[{'PASS' if r['ok'] else 'FAIL'}] clone A {b}, clone B {cb}: {r['state']} t={r['t']} s "
                      f"gate_ok={r['gate_ok']} jedi_err={r['jedi_err_mm']} mm robot_clear={r['robot_clear']} "
                      f"collisions={r['collisions']} err={r['err']}")
                if a.v or not r["ok"]:
                    for tr in r["transitions"]:
                        print("     ", tr)
            finally:
                A.CLONE_B = saved

    if a.variants:
        DRAG = round(W.F_STALL / 12.0, 2)                   # 8 % of the stall force (1 N on the old 12 N drive)
        HEAVY = round(1.4 * W.M_ROBOT, 2)                   # +40 % mass
        DB_HI = int(round(1.5 * W.PWM_DEADBAND))            # model dead band 50 % too low
        DB_FF = W.PWM_DEADBAND + 2                          # +2 counts, open loop
        variants = [
            # nominal = the 2016 bot: hall encoders -> per-wheel speed PI + encoder odometry. Without encoders
            # (HAL ENC_TICKS_PER_WHEEL_REV = 0) the core runs the feed-forward alone and dead-reckons on its model.
            ("ff_only", dict(encoders=False), dict(encoders=False)),
            ("mismatch", dict(wheel_scale=(0.96, 1.03)), dict(wheel_scale=(0.96, 1.03))),
            # motor-to-motor spread / a tired motor and a rubbing wheel: open loop these fail on the start stub
            ("weak_motor", dict(wheel_scale=(1.0, 0.85)), dict(wheel_scale=(1.0, 0.85))),
            # disturbances scale with the motor model (were tuned on the 12 N GB37 drive: 1 N rub, 1.4 kg on 1.0 kg)
            ("drag", dict(wheel_drag=(DRAG, 0.0)), dict(wheel_drag=(DRAG, 0.0))),
            ("heavy", dict(mass=HEAVY), dict(mass=HEAVY)),
            ("noise", dict(noise=1.0, wheel_scale=(0.97, 1.02)), dict(noise=1.0, wheel_scale=(0.97, 1.02))),
            # real motors stall higher than the core's PWM_MIN compensation assumes: closed loop a 50 %
            # error is harmless; on the feed-forward alone +2 counts is the limit
            ("deadband", dict(deadband=DB_HI), dict(deadband=DB_HI)),
            ("deadband_ff", dict(deadband=DB_FF, encoders=False), dict(deadband=DB_FF, encoders=False)),
            # HAL range fusion: Sharp GP2Y0A41SK0F below 250 mm (never < 40 mm), HC-SR04 beyond
            ("sharp", dict(range_sensor="fused", noise=1.0), dict(range_sensor="fused", noise=1.0)),
        ]
        results["variants"] = []
        for tag, dkw, mkw in variants:
            vres = dict(tag=tag, dry_ok=True, main=[])
            for b in ([boxes[0]] if a.box else [(1, 6), (2, 7), (3, 8), (1, 8)]):
                d, mb = dry_run(lib, tag=f"dry_run_{tag}_box_{b[0]}_{b[1]}", box=b, **dkw)
                vres["dry_ok"] = vres["dry_ok"] and d["ok"]
                print(f"[{'PASS' if d['ok'] else 'FAIL'}] variant {tag} dry run {b}: t={d['t'] and round(d['t'], 1)} "
                      f"missing={d['missing']} extra={d['extra']} stickers={d['stickers']} jedi={d['jedi']} "
                      f"home_err={d['home_err_mm']} collisions={d['collisions']}")
                r = main_run(lib, mb, b, tag=f"main_{tag}_box_{b[0]}_{b[1]}", **mkw)
                vres["main"].append(dict(box=b, ok=r["ok"], t=r["t"], collisions=r["collisions"], err=r["err"]))
                print(f"[{'PASS' if r['ok'] else 'FAIL'}] variant {tag} box {b}: {r['state']} t={r['t']} "
                      f"gate_ok={r['gate_ok']} jedi_err={r['jedi_err_mm']} collisions={r['collisions']} grabs={[(g['obj'], g['err_mm']) for g in r['grabs'] if g['what'] == 'grab']}")
                if not r["ok"]:
                    for tr in r["transitions"]:
                        print("     ", tr)
            results["variants"].append(vres)

    for r in results["main"]:
        r.pop("transitions", None)
    with open(os.path.join(OUT, "results.json"), "w") as f:
        json.dump(results, f, indent=1, default=str)
    n_ok = sum(r["ok"] for r in results["main"]) + sum(r["ok"] for r in results["dry"])
    n = len(results["main"]) + len(results["dry"])
    for v in results.get("variants", []):
        n_ok += v["dry_ok"] + sum(m["ok"] for m in v["main"])
        n += 1 + len(v["main"])
    print(f"SUMMARY: {n_ok}/{n} passed")
    return 0 if n_ok == n else 1


if __name__ == "__main__":
    sys.exit(main())
