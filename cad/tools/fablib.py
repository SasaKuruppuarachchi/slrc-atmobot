"""Shared fabrication toolkit for the laser-cut / 3-D printed robots (pure python 3, no deps).

Used by the TRACKED bot (tracked_geom.py, tracked_fab.py, tracked_postprocess.py) and the AUTO bot
(auto_geom.py, build_auto_bot.py, auto_postprocess.py):
  * Plate + outline helpers (tab-and-slot edges, M3 T-slots, fillets, slots) and the DXF writer
  * cut-sheet nesting (DXF + SVG + cut list rows)
  * involute spur gear / rack profiles (module m, 20 deg, backlash) as closed polylines
  * mesh helpers: mass + centre of mass of a closed STL, light GLB writer

Every function here reproduces the code that the TRACKED bot was generated with, byte for byte (its outputs
are checked by verify_tracked.py and were diffed after the refactor).
"""
from __future__ import annotations

import json
import math
import os
import struct

M3_AXLE = 3.2           # M3 axle / close-fit hole (T-slot stem)
NUT_W, NUT_T = 5.8, 2.6  # M3 nut pocket in a T-slot (nut 5.5 AF x 2.4)


# ================================================================================================ 2-D toolkit
class Plate:
    """A flat laser-cut part in its own (u, v) frame: one outer loop + inner loops + circles.

    Loops are lists of segments: ('L', (x0,y0), (x1,y1)) or ('A', centre, r, a0_deg, a1_deg) with arcs CCW."""

    def __init__(self, name, qty, note=""):
        self.name, self.qty, self.note = name, qty, note
        self.outer = []
        self.inner = []      # list of loops
        self.circles = []    # (centre, r)

    # --- area (for the CAD volume check)
    def area(self):
        def loop_area(loop):
            pts = []
            for s in loop:
                if s[0] == "L":
                    pts.append(s[1])
                else:
                    c, r, a0, a1 = s[1], s[2], s[3], s[4]
                    if a1 < a0:
                        a1 += 360
                    n = max(4, int((a1 - a0) / 2))
                    for k in range(n):
                        a = math.radians(a0 + (a1 - a0) * k / n)
                        pts.append((c[0] + r * math.cos(a), c[1] + r * math.sin(a)))
            s_ = 0.0
            for i in range(len(pts)):
                x0, y0 = pts[i]
                x1, y1 = pts[(i + 1) % len(pts)]
                s_ += x0 * y1 - x1 * y0
            return abs(s_) / 2
        a = loop_area(self.outer) - sum(loop_area(l) for l in self.inner)
        a -= sum(math.pi * r * r for _, r in self.circles)
        return a

    def bbox(self):
        xs, ys = [], []
        for s in self.outer:
            if s[0] == "L":
                xs += [s[1][0], s[2][0]]
                ys += [s[1][1], s[2][1]]
            else:
                c, r = s[1], s[2]
                xs += [c[0] - r, c[0] + r]
                ys += [c[1] - r, c[1] + r]
        return min(xs), min(ys), max(xs), max(ys)

    def segments(self):
        for loop in [self.outer] + self.inner:
            for s in loop:
                yield s

    def n_cut_mm(self):
        L = 0.0
        for s in self.segments():
            if s[0] == "L":
                L += math.dist(s[1], s[2])
            else:
                a0, a1 = s[3], s[4]
                if a1 < a0:
                    a1 += 360
                L += math.radians(a1 - a0) * s[2]
        L += sum(2 * math.pi * r for _, r in self.circles)
        return L


def polyline_loop(pts, fillets=None):
    """Closed CCW polygon -> loop of segments; fillets = {vertex index: radius} (convex corners only)."""
    fillets = fillets or {}
    n = len(pts)
    ends = []   # per vertex: (in_point, out_point, arc or None)
    for i, p in enumerate(pts):
        r = fillets.get(i)
        if not r:
            ends.append((p, p, None))
            continue
        a, b = pts[i - 1], pts[(i + 1) % n]
        d1 = _unit((a[0] - p[0], a[1] - p[1]))
        d2 = _unit((b[0] - p[0], b[1] - p[1]))
        cosang = max(-1.0, min(1.0, d1[0] * d2[0] + d1[1] * d2[1]))
        half = math.acos(cosang) / 2
        t = r / math.tan(half)
        t1 = (p[0] + d1[0] * t, p[1] + d1[1] * t)
        t2 = (p[0] + d2[0] * t, p[1] + d2[1] * t)
        bis = _unit((d1[0] + d2[0], d1[1] + d2[1]))
        c = (p[0] + bis[0] * r / math.sin(half), p[1] + bis[1] * r / math.sin(half))
        a0 = math.degrees(math.atan2(t1[1] - c[1], t1[0] - c[0]))
        a1 = math.degrees(math.atan2(t2[1] - c[1], t2[0] - c[0]))
        ends.append((t1, t2, ("A", c, r, a0 % 360, a1 % 360)))
    loop = []
    for i in range(n):
        _, out_p, _ = ends[i]
        in_next, _, arc_next = ends[(i + 1) % n]
        if math.dist(out_p, in_next) > 1e-9:
            loop.append(("L", out_p, in_next))
        if arc_next:
            loop.append(arc_next)
    return loop


def _unit(v):
    l = math.hypot(*v)
    return (v[0] / l, v[1] / l)


def rect_loop(u0, v0, u1, v1):
    return polyline_loop([(u0, v0), (u1, v0), (u1, v1), (u0, v1)])


def obround_loop(c0, c1, w):
    """Slot between centres c0, c1 (horizontal), width w."""
    r = w / 2
    (x0, y), (x1, _) = c0, c1
    return [("L", (x0, y - r), (x1, y - r)), ("A", (x1, y), r, 270.0, 90.0),
            ("L", (x1, y + r), (x0, y + r)), ("A", (x0, y), r, 90.0, 270.0)]


def obround_v_loop(c0, c1, w):
    """Slot between centres c0 (bottom), c1 (top) on a vertical line, width w."""
    r = w / 2
    (x, y0), (_, y1) = c0, c1
    return [("L", (x + r, y0), (x + r, y1)), ("A", (x, y1), r, 0.0, 180.0),
            ("L", (x - r, y1), (x - r, y0)), ("A", (x, y0), r, 180.0, 360.0)]


def arc_slot_points(c, r, a0, a1, w, n=48):
    """Curved slot as a closed polyline: centreline = arc of radius r about c from a0 to a1 (deg, CCW), width w,
    round ends. Returned counter-clockwise."""
    h = w / 2
    P = lambda cc, rr, a: (cc[0] + rr * math.cos(math.radians(a)), cc[1] + rr * math.sin(math.radians(a)))
    pts = [P(c, r + h, a0 + (a1 - a0) * k / n) for k in range(n + 1)]
    e1 = P(c, r, a1)
    pts += [P(e1, h, a1 + 180 * k / 12) for k in range(1, 12)]
    pts += [P(c, r - h, a1 - (a1 - a0) * k / n) for k in range(n + 1)]
    e0 = P(c, r, a0)
    pts += [P(e0, h, a0 + 180 + 180 * k / 12) for k in range(1, 12)]
    return pts


def poly_from_points(pts):
    """Closed polyline (any orientation) -> loop of LINE segments."""
    n = len(pts)
    return [("L", pts[i], pts[(i + 1) % n]) for i in range(n) if math.dist(pts[i], pts[(i + 1) % n]) > 1e-9]


class Edge:
    """Walk one straight edge of a CCW outline from p0 to p1, inserting features.

    Feature kinds (s = distance from p0 along the edge): ('tab', s, width, height) bumps outwards;
    ('tslot', s, depth, nut_centre_depth) cuts an M3 T-slot inwards; ('notch', s, width, depth) cuts inwards."""

    def __init__(self, p0, p1, feats=()):
        self.p0, self.p1, self.feats = p0, p1, sorted(feats, key=lambda f: f[1])

    def points(self):
        d = _unit((self.p1[0] - self.p0[0], self.p1[1] - self.p0[1]))
        n = (d[1], -d[0])          # outward normal of a CCW loop

        def P(s, h):
            return (self.p0[0] + d[0] * s + n[0] * h, self.p0[1] + d[1] * s + n[1] * h)
        out = [self.p0]
        for f in self.feats:
            kind, s = f[0], f[1]
            if kind == "tab":
                w, h = f[2], f[3]
                out += [P(s - w / 2, 0), P(s - w / 2, h), P(s + w / 2, h), P(s + w / 2, 0)]
            elif kind == "notch":
                w, dep = f[2], f[3]
                out += [P(s - w / 2, 0), P(s - w / 2, -dep), P(s + w / 2, -dep), P(s + w / 2, 0)]
            elif kind == "tslot":
                dep, nc = f[2], f[3]
                a, b, h = M3_AXLE / 2, M3_AXLE / 2, NUT_W / 2
                d0, d1 = nc - NUT_T / 2, nc + NUT_T / 2
                out += [P(s - a, 0), P(s - a, -d0), P(s - h, -d0), P(s - h, -d1), P(s - a, -d1), P(s - a, -dep),
                        P(s + b, -dep), P(s + b, -d1), P(s + h, -d1), P(s + h, -d0), P(s + b, -d0), P(s + b, 0)]
        return out   # p1 is the next edge's p0


def outline(edges, corner_r=None):
    """edges: list of Edge in CCW order; corner_r: {edge index: radius at that edge's start corner}."""
    pts, fil = [], {}
    for k, e in enumerate(edges):
        if corner_r and k in corner_r:
            fil[len(pts)] = corner_r[k]
        pts += e.points()
    # drop consecutive duplicates
    clean = []
    for p in pts:
        if not clean or math.dist(clean[-1], p) > 1e-9:
            clean.append(p)
    if math.dist(clean[0], clean[-1]) < 1e-9:
        clean.pop()
    return polyline_loop(clean, fil)


# ================================================================================================ DXF
def dxf_text(plate, layer="CUT", offset=(0.0, 0.0), label=None):
    """ASCII DXF (R12 entities LINE/ARC/CIRCLE, units mm)."""
    ox, oy = offset
    o = ["0", "SECTION", "2", "HEADER", "9", "$INSUNITS", "70", "4", "9", "$MEASUREMENT", "70", "1",
         "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES"]

    def f(v):
        return f"{v:.4f}"
    for s in plate.segments():
        if s[0] == "L":
            (x0, y0), (x1, y1) = s[1], s[2]
            o += ["0", "LINE", "8", layer, "10", f(x0 + ox), "20", f(y0 + oy), "30", "0",
                  "11", f(x1 + ox), "21", f(y1 + oy), "31", "0"]
        else:
            c, r, a0, a1 = s[1], s[2], s[3], s[4]
            o += ["0", "ARC", "8", layer, "10", f(c[0] + ox), "20", f(c[1] + oy), "30", "0", "40", f(r),
                  "50", f(a0), "51", f(a1)]
    for c, r in plate.circles:
        o += ["0", "CIRCLE", "8", layer, "10", f(c[0] + ox), "20", f(c[1] + oy), "30", "0", "40", f(r)]
    if label:
        x0, y0, x1, y1 = plate.bbox()
        o += ["0", "TEXT", "8", "INFO", "10", f(x0 + ox), "20", f(y0 + oy - 8), "30", "0", "40", "4", "1", label]
    o += ["0", "ENDSEC", "0", "EOF"]
    return "\n".join(o) + "\n"


def profile_dxf(pts, holes=()):
    """DXF of a closed polyline (gear, rack, any polygon) + circles [(centre, r)], for sketch.insert_dxf."""
    p = Plate("profile", 1)
    p.outer = poly_from_points(pts)
    p.circles = list(holes)
    return dxf_text(p)


# ================================================================================================ cut sheet
def rotated(plate):
    """The plate turned 90 deg (u, v) -> (-v, u) when that packs better."""
    q = Plate(plate.name, plate.qty, plate.note)

    def R(p):
        return (-p[1], p[0])

    def seg(s):
        if s[0] == "L":
            return ("L", R(s[1]), R(s[2]))
        return ("A", R(s[1]), s[2], (s[3] + 90) % 360, (s[4] + 90) % 360)
    q.outer = [seg(s) for s in plate.outer]
    q.inner = [[seg(s) for s in l] for l in plate.inner]
    q.circles = [(R(c), r) for c, r in plate.circles]
    return q


def cut_sheet(plates, out_dir, dxf_name, sheet_w=400.0, gap=4.0, label_min=60, material="4 mm clear cast acrylic (PMMA)",
              font=15):
    """Nest every plate x its quantity in shelf rows on a sheet `sheet_w` wide; write
    out_dir/dxf/<dxf_name>, out_dir/cut_sheet.svg, out_dir/cut_list.json. Returns the cut-list dict."""
    pieces = []
    for p in plates:
        x0, y0, x1, y1 = p.bbox()
        if (y1 - y0) > (x1 - x0):
            p = rotated(p)
        for k in range(p.qty):
            pieces.append(p)
    pieces.sort(key=lambda p: -(p.bbox()[3] - p.bbox()[1]))
    placed = []
    x = y = gap
    row_h = 0.0
    for p in pieces:
        x0, y0, x1, y1 = p.bbox()
        w, h = x1 - x0, y1 - y0
        if x + w + gap > sheet_w:
            x = gap
            y += row_h + gap
            row_h = 0.0
        placed.append((p, x - x0, y - y0))
        x += w + gap
        row_h = max(row_h, h)
    sheet_h = y + row_h + gap
    # DXF
    ents = []
    for p, ox, oy in placed:
        t = dxf_text(p, offset=(ox, oy))
        body = t.split("ENTITIES\n", 1)[1].rsplit("0\nENDSEC", 1)[0]
        ents.append(body)
    SHEET_W = sheet_w
    frame = [((0, 0), (SHEET_W, 0)), ((SHEET_W, 0), (SHEET_W, sheet_h)), ((SHEET_W, sheet_h), (0, sheet_h)),
             ((0, sheet_h), (0, 0))]
    fr = "".join(f"0\nLINE\n8\nSHEET\n10\n{a[0]}\n20\n{a[1]}\n30\n0\n11\n{b[0]}\n21\n{b[1]}\n31\n0\n" for a, b in frame)
    dxf = ("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n" + "".join(ents) + fr +
           "0\nENDSEC\n0\nEOF\n")
    os.makedirs(os.path.join(out_dir, "dxf"), exist_ok=True)
    open(os.path.join(out_dir, "dxf", dxf_name), "w").write(dxf)
    # SVG (y down)
    sc = 2.0
    W, H = SHEET_W * sc, sheet_h * sc
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W:.0f} {H:.0f}" width="{W:.0f}" height="{H:.0f}">',
           f'<rect width="{W:.0f}" height="{H:.0f}" fill="#eef6f9" stroke="#7aa" stroke-width="2"/>']

    def P(pt, ox, oy):
        return ((pt[0] + ox) * sc, H - (pt[1] + oy) * sc)

    for p, ox, oy in placed:
        d = []
        for loop in [p.outer] + p.inner:
            first = True
            for s in loop:
                if s[0] == "L":
                    a, b = P(s[1], ox, oy), P(s[2], ox, oy)
                    d.append(("M" if first else "L") + f"{a[0]:.2f},{a[1]:.2f} L{b[0]:.2f},{b[1]:.2f}")
                else:
                    c, r, a0, a1 = s[1], s[2], s[3], s[4]
                    sa = P((c[0] + r * math.cos(math.radians(a0)), c[1] + r * math.sin(math.radians(a0))), ox, oy)
                    ea = P((c[0] + r * math.cos(math.radians(a1)), c[1] + r * math.sin(math.radians(a1))), ox, oy)
                    sweep = (a1 - a0) % 360
                    d.append(("M" if first else "L") + f"{sa[0]:.2f},{sa[1]:.2f} A{r * sc:.2f},{r * sc:.2f} 0 "
                             f"{1 if sweep > 180 else 0} 0 {ea[0]:.2f},{ea[1]:.2f}")
                first = False
            d.append("Z")
        svg.append(f'<path d="{" ".join(d)}" fill="#cfe6ef" fill-rule="evenodd" stroke="#c0392b" stroke-width="1.2"/>')
        for c, r in p.circles:
            q = P(c, ox, oy)
            svg.append(f'<circle cx="{q[0]:.2f}" cy="{q[1]:.2f}" r="{r * sc:.2f}" fill="#eef6f9" stroke="#c0392b" '
                       f'stroke-width="1.2"/>')
        x0, y0, x1, y1 = p.bbox()
        lab = P(((x0 + x1) / 2, (y0 + y1) / 2), ox, oy)
        if x1 - x0 < label_min:
            continue
        svg.append(f'<text x="{lab[0]:.1f}" y="{lab[1]:.1f}" font-family="Helvetica,Arial" font-size="{font}" '
                   f'text-anchor="middle" fill="#245">{p.name.replace("_", " ")}</text>')
    svg.append("</svg>")
    open(os.path.join(out_dir, "cut_sheet.svg"), "w").write("\n".join(svg) + "\n")
    rows = []
    for p in plates:
        x0, y0, x1, y1 = p.bbox()
        rows.append(dict(part=p.name, qty=p.qty, size_mm=[round(x1 - x0, 1), round(y1 - y0, 1)],
                         area_cm2=round(p.area() / 100, 1), cut_length_mm=round(p.n_cut_mm()), holes=len(p.circles),
                         note=p.note, dxf=f"fab/dxf/{p.name}.dxf"))
    info = dict(material=material, sheet_mm=[SHEET_W, round(sheet_h, 1)],
                total_cut_mm=round(sum(r["cut_length_mm"] * r["qty"] for r in rows)),
                total_area_cm2=round(sum(r["area_cm2"] * r["qty"] for r in rows), 1), plates=rows)
    json.dump(info, open(os.path.join(out_dir, "cut_list.json"), "w"), indent=1)
    print("sheet %.0f x %.0f mm, %d pieces, cut %.1f m" % (SHEET_W, sheet_h, len(placed), info["total_cut_mm"] / 1000))
    return info


# ================================================================================================ gears
def inv(a):
    return math.tan(a) - a


def gear_points(z, m=1.0, pa_deg=20.0, backlash=0.12, centre=(0.0, 0.0), phase_deg=0.0, n_flank=8,
                addendum=1.0, dedendum=1.25, keep=None):
    """Closed outline of an external involute spur gear (counter-clockwise), tooth 0 centred at phase_deg.

    backlash: the tooth is thinned by backlash/2 at the pitch circle (two such gears in mesh -> `backlash` total).
    keep(angle_deg) -> bool: only teeth whose centre angle passes are cut; elsewhere the outline follows the
    root circle (used for gear sectors). Below the base circle the flank continues radially down to the root."""
    rp = m * z / 2
    a = math.radians(pa_deg)
    rb = rp * math.cos(a)
    ra = rp + addendum * m
    rf = rp - dedendum * m
    s = math.pi * m / 2 - backlash / 2
    half_p = s / (2 * rp)
    step = 2 * math.pi / z

    def theta(r):          # half-angle of the tooth at radius r (from the tooth centre line)
        if r <= rb:
            return half_p + inv(a)
        return half_p + inv(a) - inv(math.acos(rb / r))
    r0 = max(rb, rf)
    radii = [r0 + (ra - r0) * k / n_flank for k in range(n_flank + 1)]
    pts = []
    cx, cy = centre
    for k in range(z):
        ac = math.radians(phase_deg) + k * step
        if keep is not None and not keep(math.degrees(ac) % 360):
            # root arc across this tooth pitch
            for j in range(4):
                t = ac - step / 2 + step * j / 4
                pts.append((cx + rf * math.cos(t), cy + rf * math.sin(t)))
            continue
        # root land before the tooth (from the previous gap centre)
        t0 = ac - step / 2
        t1 = ac - theta(r0)
        for j in range(3):
            t = t0 + (t1 - t0) * j / 3
            pts.append((cx + rf * math.cos(t), cy + rf * math.sin(t)))
        if rf < rb:
            pts.append((cx + rf * math.cos(t1), cy + rf * math.sin(t1)))
        for r in radii:                                   # right flank (clockwise side), going out
            t = ac - theta(r)
            pts.append((cx + r * math.cos(t), cy + r * math.sin(t)))
        for j in range(1, 3):                             # tip land
            t = ac - theta(ra) + 2 * theta(ra) * j / 3
            pts.append((cx + ra * math.cos(t), cy + ra * math.sin(t)))
        for r in reversed(radii):                         # left flank, going in
            t = ac + theta(r)
            pts.append((cx + r * math.cos(t), cy + r * math.sin(t)))
        if rf < rb:
            t = ac + theta(r0)
            pts.append((cx + rf * math.cos(t), cy + rf * math.sin(t)))
        t2 = ac + theta(r0)
        for j in range(1, 3):
            t = t2 + (ac + step / 2 - t2) * j / 3
            pts.append((cx + rf * math.cos(t), cy + rf * math.sin(t)))
    clean = []
    for p in pts:
        if not clean or math.dist(clean[-1], p) > 1e-4:
            clean.append(p)
    if math.dist(clean[0], clean[-1]) < 1e-4:
        clean.pop()
    return clean


def rack_points(x0, x1, pitch_y, teeth_dir, body, m=1.0, pa_deg=20.0, backlash=0.12, gap_at=0.0, addendum=1.0,
                dedendum=1.25):
    """Closed outline of a straight rack along x from x0 to x1 (counter-clockwise).

    pitch_y: pitch line; teeth_dir = +1 (teeth point +y) or -1; body: distance from the root line to the back.
    A tooth GAP is centred at x = gap_at (+ k*pi*m); teeth are thinned by backlash/2 at the pitch line."""
    p = math.pi * m
    s = p / 2 - backlash / 2
    ta = math.tan(math.radians(pa_deg))
    tip = pitch_y + teeth_dir * addendum * m
    root = pitch_y - teeth_dir * dedendum * m
    back = root - teeth_dir * body
    # tooth k centred at gap_at + p/2 + k p
    kmin = math.floor((x0 - gap_at - p / 2) / p) - 1
    kmax = math.ceil((x1 - gap_at - p / 2) / p) + 1
    prof = []
    for k in range(kmin, kmax + 1):
        c = gap_at + p / 2 + k * p
        hw_tip = s / 2 - addendum * m * ta
        hw_root = s / 2 + dedendum * m * ta
        prof += [(c - hw_root, root), (c - hw_tip, tip), (c + hw_tip, tip), (c + hw_root, root)]
    # clip the tooth line to [x0, x1]

    def y_at(x):
        for i in range(len(prof) - 1):
            (xa, ya), (xb, yb) = prof[i], prof[i + 1]
            if xa <= x <= xb:
                return ya if xb == xa else ya + (yb - ya) * (x - xa) / (xb - xa)
        return root
    top = [(x0, y_at(x0))] + [q for q in prof if x0 < q[0] < x1] + [(x1, y_at(x1))]
    pts = [(x0, back), (x1, back)] + list(reversed(top)) if teeth_dir < 0 else [(x0, back), (x1, back)] + list(reversed(top))
    # orientation: make it counter-clockwise
    area = sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1] for i in range(len(pts)))
    if area < 0:
        pts.reverse()
    return pts


def polygon_area(pts):
    return abs(sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1]
                   for i in range(len(pts)))) / 2


# ================================================================================================ meshes
def mesh_mass(path, dens, read_stl, signed_volume):
    """(mass g, centre of mass mm) of a closed STL with density `dens` g/cm3."""
    t = read_stl(path)
    v = abs(signed_volume(t)) / 1e3
    cx = cy = cz = 0.0
    vt = 0.0
    for a, b, cc in t:
        dv = (a[0] * (b[1] * cc[2] - b[2] * cc[1]) - a[1] * (b[0] * cc[2] - b[2] * cc[0]) +
              a[2] * (b[0] * cc[1] - b[1] * cc[0])) / 6.0
        vt += dv
        cx += dv * (a[0] + b[0] + cc[0]) / 4
        cy += dv * (a[1] + b[1] + cc[1]) / 4
        cz += dv * (a[2] + b[2] + cc[2]) / 4
    com = (cx / vt, cy / vt, cz / vt) if vt else (0, 0, 0)
    return v * dens, com


def write_glb(meshes, path, generator, read_stl):
    """meshes: [(name, stl_path, rgb 0-1, alpha)] -> light GLB (metres, Y up; alpha < 1 -> BLEND). Returns bytes."""
    bin_parts, buffer_views, accessors, gl_meshes, nodes, materials = [], [], [], [], [], []
    offset = 0
    for name, path_, col, alpha in meshes:
        t = read_stl(path_)
        idx, verts, faces = {}, [], []
        for tri in t:
            f = []
            for v in tri:
                p = (v[0] / 1000.0, v[2] / 1000.0, -v[1] / 1000.0)   # Z up -> Y up
                k = (round(p[0], 6), round(p[1], 6), round(p[2], 6))
                if k not in idx:
                    idx[k] = len(verts)
                    verts.append(k)
                f.append(idx[k])
            faces.append(f)
        vb = b"".join(struct.pack("<3f", *v) for v in verts)
        ib = b"".join(struct.pack("<3I", *f) for f in faces)
        mn = [min(v[k] for v in verts) for k in range(3)]
        mx = [max(v[k] for v in verts) for k in range(3)]
        for data, target in ((vb, 34962), (ib, 34963)):
            pad = (-len(data)) % 4
            buffer_views.append({"buffer": 0, "byteOffset": offset, "byteLength": len(data), "target": target})
            bin_parts.append(data + b"\0" * pad)
            offset += len(data) + pad
        accessors.append({"bufferView": len(buffer_views) - 2, "componentType": 5126, "count": len(verts),
                          "type": "VEC3", "min": mn, "max": mx})
        accessors.append({"bufferView": len(buffer_views) - 1, "componentType": 5125, "count": 3 * len(faces),
                          "type": "SCALAR"})
        mat = {"name": name, "pbrMetallicRoughness": {"baseColorFactor": list(col) + [alpha], "metallicFactor": 0.1,
                                                      "roughnessFactor": 0.6}, "doubleSided": True}
        if alpha < 1:
            mat["alphaMode"] = "BLEND"
        materials.append(mat)
        gl_meshes.append({"name": name, "primitives": [{"attributes": {"POSITION": len(accessors) - 2},
                                                        "indices": len(accessors) - 1,
                                                        "material": len(materials) - 1}]})
        nodes.append({"name": name, "mesh": len(gl_meshes) - 1})
    blob = b"".join(bin_parts)
    gltf = {"asset": {"version": "2.0", "generator": generator}, "scene": 0,
            "scenes": [{"nodes": list(range(len(nodes)))}], "nodes": nodes, "meshes": gl_meshes,
            "materials": materials, "accessors": accessors, "bufferViews": buffer_views,
            "buffers": [{"byteLength": len(blob)}]}
    js = json.dumps(gltf).encode()
    js += b" " * ((-len(js)) % 4)
    glb = struct.pack("<3I", 0x46546C67, 2, 12 + 8 + len(js) + 8 + len(blob))
    glb += struct.pack("<2I", len(js), 0x4E4F534A) + js + struct.pack("<2I", len(blob), 0x004E4942) + blob
    open(path, "wb").write(glb)
    return glb
