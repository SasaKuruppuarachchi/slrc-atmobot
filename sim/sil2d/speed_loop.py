#!/usr/bin/env python3
"""Per-wheel speed loop of the AUTO core in the 2-D SIL: PI on the encoders vs the feed-forward alone.

  python3 sim/sil2d/speed_loop.py     -> sim/sil2d/out/speed_loop.svg, speed_loop.json, table on stdout

Runs the dry run + main run (clone A on (2,6)) with the DC-motor plant of world.py under several conditions,
once closed loop (hall encoders, the 2016 build) and once with the feed-forward alone (HAL without encoders).
Reports how closely the TRUE wheel speeds follow the core's reference (the first-order response of the
commanded speed) while driving, the speed while shoving the latched gate, and the mission result.
"""
from __future__ import annotations

import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
import fwcores as cores  # noqa: E402
import run_sil as R  # noqa: E402
from world import World  # noqa: E402

OUT = os.path.join(HERE, "out")
BOX = (2, 6)
CASES = [("nominal motors", {}), ("right motor 15 % weaker", dict(wheel_scale=(1.0, 0.85))),
         ("left wheel drags (1 N)", dict(wheel_drag=(1.0, 0.0))), ("robot 40 % heavier", dict(mass=1.4))]


def run(lib, closed, **kw):
    _, mb = R.dry_run(lib, tag="speed_loop_dry", box=BOX, encoders=closed, **kw)
    w = World(box=BOX, pit_state="open", encoders=closed, **kw)
    rows = []

    def tr(world, out, dbg, name):
        rows.append((world.t, name, dbg.v_ref_l, dbg.v_ref_r, world.vl * 1000, world.vr * 1000,
                     dbg.pi_l, dbg.pi_r, world.gate_load))
    r = R.run_auto(lib, w, 0, mb, t_max=R.MAIN_TIME_LIMIT + 60, trace=tr)
    return r, rows


def metrics(r, rows):
    # steady driving: reference above 30 mm/s and not accelerating hard (|ref - ref 50 ms ago| < 5 mm/s)
    err = []
    for k in range(5, len(rows)):
        for c in (0, 1):
            ref, ref0 = rows[k][2 + c], rows[k - 5][2 + c]
            if abs(ref) > 30 and abs(ref - ref0) < 5:
                err.append(abs(rows[k][4 + c] - ref) / abs(ref) * 100)
    err.sort()
    push = [x for x in rows if x[1] == "PUSH_GATE" and x[8]]
    return dict(state=r["state"], t=r["t_end"] and round(r["t_end"], 1),
                err_median_pct=round(err[len(err) // 2], 1) if err else None,
                err_p95_pct=round(err[int(len(err) * 0.95)], 1) if err else None,
                gate_push_s=round(len(push) * 0.01, 2),
                gate_push_mm_s=round(sum(0.5 * (x[4] + x[5]) for x in push) / len(push)) if push else None,
                pi_max=max([max(abs(x[6]), abs(x[7])) for x in rows] or [0]))


# ------------------------------------------------------------------------------------------- SVG
BLUE, ORANGE, INK, INK2, GRID = "#257de0", "#f47230", "#191919", "#666666", "#e6e6e6"


def panel(x0, y0, w, h, title, series, t_range, v_range, note=""):
    t0, t1 = t_range
    v0, v1 = v_range

    def X(t):
        return x0 + (t - t0) / (t1 - t0) * w

    def Y(v):
        return y0 + h - (v - v0) / (v1 - v0) * h
    s = [f'<text x="{x0}" y="{y0 - 14}" font-size="14" font-weight="600" fill="{INK}">{title}</text>']
    for v in range(int(v0), int(v1) + 1, 50):
        s.append(f'<line x1="{x0}" x2="{x0 + w}" y1="{Y(v):.1f}" y2="{Y(v):.1f}" stroke="{GRID}" stroke-width="1"/>')
        s.append(f'<text x="{x0 - 8}" y="{Y(v) + 4:.1f}" font-size="11" fill="{INK2}" text-anchor="end">{v}</text>')
    for t in range(int(t0), int(t1) + 1):
        s.append(f'<text x="{X(t):.1f}" y="{y0 + h + 16}" font-size="11" fill="{INK2}" text-anchor="middle">{t}</text>')
    s.append(f'<line x1="{x0}" x2="{x0 + w}" y1="{y0 + h}" y2="{y0 + h}" stroke="{INK2}" stroke-width="1"/>')
    s.append(f'<text x="{x0 + w / 2}" y="{y0 + h + 34}" font-size="11" fill="{INK2}" text-anchor="middle">time (s){note}</text>')
    s.append(f'<text x="{x0 - 40}" y="{y0 + h / 2}" font-size="11" fill="{INK2}" text-anchor="middle" '
             f'transform="rotate(-90 {x0 - 40} {y0 + h / 2})">wheel speed (mm/s)</text>')
    for pts, col, dash, label in series:
        pts = [(t, v) for t, v in pts if t0 <= t <= t1]
        if not pts:
            continue
        d = " ".join(f"{X(t):.1f},{Y(max(v0, min(v1, v))):.1f}" for t, v in pts[::2])
        da = 'stroke-dasharray="5 4"' if dash else ""
        s.append(f'<polyline points="{d}" fill="none" stroke="{col}" stroke-width="2" {da} stroke-linejoin="round"/>')
    return "\n".join(s)


def legend(x, y):
    out, dx = [], 0
    for col, dash, label in ((INK2, True, "reference (first-order response of the command)"),
                             (BLUE, False, "PI + feed-forward (encoders)"), (ORANGE, False, "feed-forward only")):
        da = 'stroke-dasharray="5 4"' if dash else ""
        out.append(f'<line x1="{x + dx}" x2="{x + dx + 22}" y1="{y}" y2="{y}" stroke="{col}" stroke-width="2" {da}/>')
        out.append(f'<text x="{x + dx + 28}" y="{y + 4}" font-size="12" fill="{INK}">{label}</text>')
        dx += 28 + 7 * len(label) + 24
    return "\n".join(out)


def main():
    cores.build()
    lib = cores.load_auto()
    os.makedirs(OUT, exist_ok=True)
    table, traces = [], {}
    for name, kw in CASES:
        for closed in (True, False):
            r, rows = run(lib, closed, **kw)
            m = metrics(r, rows)
            m.update(case=name, loop="PI + feed-forward" if closed else "feed-forward only")
            table.append(m)
            traces[(name, closed)] = rows
            print(f"{name:26s} {m['loop']:18s} {m['state']:6s} t={m['t']}  |v - ref| median {m['err_median_pct']} % "
                  f"p95 {m['err_p95_pct']} %  gate push {m['gate_push_s']} s at {m['gate_push_mm_s']} mm/s  max PI {m['pi_max']}")
    try:
        os.remove(os.path.join(OUT, "speed_loop_dry.svg"))   # dry-run plot of the last case: not needed
    except OSError:
        pass
    with open(os.path.join(OUT, "speed_loop.json"), "w") as f:
        json.dump(table, f, indent=1)

    # panel A: shoving the latched gate (nominal motors), mean of both wheels, t = 0 at first contact
    def push_series(rows):
        tc = next(x[0] for x in rows if x[1] == "PUSH_GATE" and x[8])
        return ([(x[0] - tc, 0.5 * (x[4] + x[5])) for x in rows], [(x[0] - tc, 0.5 * (x[2] + x[3])) for x in rows])
    pa, ra = push_series(traces[("nominal motors", True)])
    pb, _ = push_series(traces[("nominal motors", False)])
    # panel B: leaving the start with a 15 % weaker right motor, right wheel
    rp = traces[("right motor 15 % weaker", True)]
    rf = traces[("right motor 15 % weaker", False)]
    t_btn = 0.3
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="980" height="380" viewBox="0 0 980 380" '
           'font-family="Helvetica, Arial, sans-serif">', '<rect width="980" height="380" fill="#ffffff"/>',
           legend(80, 28),
           panel(80, 80, 360, 220, "Shoving the latched gate (both wheels, mean)",
                 [(ra, INK2, True, "reference"), (pa, BLUE, False, "PI"), (pb, ORANGE, False, "feed-forward")],
                 (-1, 3), (0, 200), " from first contact"),
           panel(560, 80, 360, 220, "Right motor 15 % weaker: right wheel",
                 [([(x[0] - t_btn, x[3]) for x in rp], INK2, True, "reference"),
                  ([(x[0] - t_btn, x[5]) for x in rp], BLUE, False, "PI"),
                  ([(x[0] - t_btn, x[5]) for x in rf], ORANGE, False, "feed-forward")],
                 (0, 3), (0, 250), " from the start button"),
           f'<text x="80" y="356" font-size="11" fill="{INK2}">2-D SIL, DC-motor plant (sim/sil2d/world.py). Feed-forward '
           'alone crawls at ~17 mm/s against the latch and, with the weak motor, loses the line on the start stub (ERROR).</text>',
           f'<text x="80" y="372" font-size="11" fill="{INK2}">The PI spike when the latch releases is the integral '
           'unwinding (~15 mm of extra travel).</text>',
           '</svg>']
    with open(os.path.join(OUT, "speed_loop.svg"), "w") as f:
        f.write("\n".join(svg))
    print("wrote", os.path.join(OUT, "speed_loop.svg"))


if __name__ == "__main__":
    main()
