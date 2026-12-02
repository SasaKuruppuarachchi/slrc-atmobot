"""Minimal SVG trajectory plots of the arena (no third-party dependencies)."""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
import arena_spec as A  # noqa: E402

S = 220.0  # px per metre
PAD = 10.0
X0, Y0, X1, Y1 = A.FLOOR

# state-group colours for the trajectory
GROUP_COL = {
    "start": "#ffffff", "dry": "#00e0ff", "row": "#9be564", "sweep": "#ffd23f", "box": "#ff8c42",
    "gate+pit": "#f15bb5", "cloneB>jedi": "#c77dff", "end": "#ffffff", "other": "#bbbbbb",
}


def state_group(name: str) -> str:
    if name.startswith("DRY"):
        return "dry"
    if name in ("LEAVE_START",):
        return "start"
    if name in ("GOTO_CLONE_A", "ARM_DOWN"):
        return "row"
    if name == "CLONE_A_APPROACH":
        return "sweep"
    if name in ("GRAB_BOX", "TO_WALL", "WALL_CREEP", "DROP_BOX"):
        return "box"
    if name.startswith("PIT") or "GATE" in name:
        return "gate+pit"
    if "CLONE2" in name or "JEDI" in name:
        return "cloneB>jedi"
    if name in ("DONE",):
        return "end"
    return "other"


def px(x):
    return PAD + (x - X0) * S


def py(y):
    return PAD + (Y1 - y) * S


def rect(r, fill, stroke="none", sw=1.0, extra=""):
    x0, y0, x1, y1 = r
    return (f'<rect x="{px(x0):.1f}" y="{py(y1):.1f}" width="{(x1 - x0) * S:.1f}" '
            f'height="{(y1 - y0) * S:.1f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" {extra}/>')


def arena_svg(pit_state="open", box=None, gate=None, box_final=None):
    W = (X1 - X0) * S + 2 * PAD
    H = (Y1 - Y0) * S + 2 * PAD + 100
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W:.0f}" height="{H:.0f}" '
         f'viewBox="0 0 {W:.0f} {H:.0f}" font-family="sans-serif" font-size="11">',
         f'<rect width="{W:.0f}" height="{H:.0f}" fill="#20232a"/>',
         rect(A.FLOOR, "#1a1fa6"), rect(A.GRID_BOARD, "#050505")]
    hw = A.LINE_W / 2
    for (a, b) in A.all_segments():
        (xa, ya), (xb, yb) = A.junction_xy(*a), A.junction_xy(*b)
        r = (min(xa, xb) - hw, min(ya, yb) - hw, max(xa, xb) + hw, max(ya, yb) + hw)
        o.append(rect(r, "#8c8c8c"))
    for (a, b) in A.MISSING_SEGMENTS:
        (xa, ya), (xb, yb) = A.junction_xy(*a), A.junction_xy(*b)
        o.append(f'<line x1="{px(xa):.1f}" y1="{py(ya):.1f}" x2="{px(xb):.1f}" y2="{py(yb):.1f}" '
                 f'stroke="#d33" stroke-width="1.5" stroke-dasharray="4 4" opacity="0.8"/>')
    sx, sy = A.junction_xy(*A.AUTO_START_JUNCTION)
    s = A.AUTO_START_SIZE / 2
    o.append(rect((A.AUTO_START[0] - s, A.AUTO_START[1] - s, A.AUTO_START[0] + s, A.AUTO_START[1] + s), "#cc0d0d"))
    o.append(rect((sx - hw, sy, sx + hw, A.AUTO_START[1]), "#8c8c8c"))
    s = A.MANUAL_START_SIZE / 2
    o.append(rect((A.MANUAL_START[0] - s, A.MANUAL_START[1] - s, A.MANUAL_START[0] + s, A.MANUAL_START[1] + s), "#f2bf0d"))
    s = A.SHOOT_ZONE_SIZE / 2
    o.append(rect((A.SHOOT_ZONE[0] - s, A.SHOOT_ZONE[1] - s, A.SHOOT_ZONE[0] + s, A.SHOOT_ZONE[1] + s), "none", "#f2bf0d", 3))
    o.append(rect(A.pit_rect(), {"open": "#000000", "covered": "#555555", "filled": "#777777"}[pit_state],
                  "#f15bb5", 2))
    T = A.TARGET
    o.append(rect((T["x"][0], T["y"][0], T["x"][1], T["y"][1]), "#8b6b3d", "#ccc", 1))
    (lx0, ly0), (lx1, ly1) = A.line_of_fire()[0]
    o.append(f'<line x1="{px(lx0):.1f}" y1="{py(ly0):.1f}" x2="{px(lx1):.1f}" y2="{py(ly1):.1f}" '
             f'stroke="#ff4d4d" stroke-width="1" stroke-dasharray="2 3"/>')
    for (i, j) in A.BOX_ZONE:
        x, y = A.junction_xy(i, j)
        o.append(f'<circle cx="{px(x):.1f}" cy="{py(y):.1f}" r="5" fill="none" stroke="#ffd23f" stroke-width="1"/>')
    if box is not None:
        x, y = A.junction_xy(*box)
        o.append(rect((x - 0.06, y - 0.06, x + 0.06, y + 0.06), "none", "#ffffff", 1.5, 'stroke-dasharray="3 2"'))
    # judges' marks: clone stickers and Jedi patch
    for (si, sj) in A.MARKS["stickers"]:
        x, y = A.junction_xy(si, sj)
        q = A.STICKER_SQ
        o.append(rect((x - 2.5 * q, y - 2.5 * q, x + 2.5 * q, y + 2.5 * q), "#050505"))
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            cx, cy = x + dx * q, y + dy * q
            o.append(rect((cx - q / 2, cy - q / 2, cx + q / 2, cy + q / 2), "#d0d0d0"))
    if A.MARKS["jedi"] is not None:
        x, y = A.junction_xy(*A.MARKS["jedi"])
        h = A.JEDI_SIZE / 2
        o.append(rect((x - h, y - h, x + h, y + h), "#e6e6e6", "#4caf50", 2))
    cx, cy = A.junction_xy(*A.CLONE_B)
    o.append(rect((cx - 0.06, cy - 0.06, cx + 0.06, cy + 0.06), "none", "#c77dff", 1.5, 'stroke-dasharray="3 2"'))
    # lane fence + gate: closed (dashed) and final position, pivot dot
    hx, hy = A.GATE_HINGE
    h = A.GATE_LEN / 2
    o.append(f'<line x1="{px(A.LANE_FENCE[0]):.1f}" y1="{py(hy):.1f}" x2="{px(A.LANE_FENCE[1]):.1f}" y2="{py(hy):.1f}" '
             f'stroke="#a0522d" stroke-width="3"/>')
    o.append(f'<line x1="{px(hx - h):.1f}" y1="{py(hy):.1f}" x2="{px(hx + h):.1f}" y2="{py(hy):.1f}" '
             f'stroke="#c77dff" stroke-width="2" stroke-dasharray="4 3"/>')
    if gate is not None:
        (ax, ay), (bx, by) = gate.ends()
        o.append(f'<line x1="{px(ax):.1f}" y1="{py(ay):.1f}" x2="{px(bx):.1f}" y2="{py(by):.1f}" '
                 f'stroke="#c77dff" stroke-width="4"/>')
    o.append(f'<circle cx="{px(hx):.1f}" cy="{py(hy):.1f}" r="4" fill="#c77dff"/>')
    if box_final is not None:
        o.append(rect(box_final, "#ffffff", "#ff8c42", 1.5))
    return o, W, H


def trajectory_svg(path, samples, title, lines=(), events=(), pit_state="open", box=None,
                   gate=None, box_final=None):
    """samples: list of (x, y, state_name)."""
    o, W, H = arena_svg(pit_state, box, gate, box_final)
    # polyline per contiguous state group
    cur, pts = None, []

    def flush():
        if len(pts) > 1:
            d = " ".join(f"{px(x):.1f},{py(y):.1f}" for x, y in pts)
            o.append(f'<polyline points="{d}" fill="none" stroke="{GROUP_COL[cur]}" stroke-width="2.6" '
                     f'stroke-linejoin="round" opacity="0.9"/>')

    for x, y, st in samples:
        g = state_group(st)
        if g != cur:
            if pts:
                last = pts[-1]
                flush()
                pts = [last]
            cur = g
        pts.append((x, y))
    flush()
    for ev in events:
        if "x" in ev and "y" in ev:
            o.append(f'<circle cx="{px(ev["x"]):.1f}" cy="{py(ev["y"]):.1f}" r="4" fill="#fff" stroke="#000"/>')
    if samples:
        x, y, _ = samples[-1]
        o.append(f'<circle cx="{px(x):.1f}" cy="{py(y):.1f}" r="6" fill="none" stroke="#fff" stroke-width="2"/>')
    ty = (Y1 - Y0) * S + 2 * PAD + 14
    o.append(f'<text x="{PAD}" y="{ty:.0f}" fill="#fff" font-size="13" font-weight="bold">{title}</text>')
    for k, line in enumerate(lines):
        o.append(f'<text x="{PAD}" y="{ty + 15 * (k + 1):.0f}" fill="#ddd">{line}</text>')
    lx = W - 150
    for k, (g, col) in enumerate(GROUP_COL.items()):
        if g in ("end", "other"):
            continue
        yy = ty - 4 + 12 * k
        o.append(f'<line x1="{lx}" y1="{yy}" x2="{lx + 20}" y2="{yy}" stroke="{col}" stroke-width="3"/>')
        o.append(f'<text x="{lx + 25}" y="{yy + 4}" fill="#ddd" font-size="10">{g}</text>')
    o.append("</svg>")
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
        f.write("\n".join(o))
