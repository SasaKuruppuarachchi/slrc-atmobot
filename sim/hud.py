"""Video recorder with HUD (broadcast layout, nothing drawn over the 3-D view).

    +-----------+--------------------------------+-----------+
    | ATMoBOT   |                                | chase cam |
    | live      |   main camera, 960 x 540       | minimap + |
    | measure-  |                                | planned   |
    | ments     +--------------------------------+ path      |
    |           |   states / events strip        | clock     |
    +-----------+--------------------------------+-----------+
                         1600 x 720
"""
from __future__ import annotations

import math
import os

import cv2
import numpy as np

import arena_spec as A

FONT = cv2.FONT_HERSHEY_SIMPLEX
AUTO_C = (255, 170, 40)    # BGR (blue-ish glow)
MAN_C = (80, 230, 80)
PATH_C = (60, 60, 255)     # planned path (red-pink)
BG = (28, 22, 18)
DIM = (150, 150, 150)
CANVAS = (1600, 720)
SIDE_W = 320
MAIN = (960, 540)
AUTO_NAME = "ATMoBOT"

# firmware constants shown on the gauges (firmware/auto_bot/src/auto_config.h)
TH_WHITE = 500
US_MARKS = ((83, "grip"), (150, "pickup"), (200, "gate"), (230, "drop"), (300, "pit"))
US_MAX = 400
ARM_GRIP, ARM_STOW = -8, 90
GRIP_OPEN, GRIP_CLOSED = 140, 117
HEAD = "NESW"


def _txt(img, s, org, scale=0.5, color=(255, 255, 255), th=1):
    cv2.putText(img, s, org, FONT, scale, (0, 0, 0), th + 2, cv2.LINE_AA)
    cv2.putText(img, s, org, FONT, scale, color, th, cv2.LINE_AA)


def qtr_pattern(v):
    """Same classification as the firmware's analyse_line()/seg_step() (auto_core.cpp)."""
    w = [x < TH_WHITE for x in v]
    n = sum(w)
    if (w[0] or w[1]) and (w[6] or w[7]) and not w[3] and not w[4]:
        return "STICKER signature", (255, 0, 255)
    if (w[4] and w[5] and w[6] and w[7]) or (w[0] and w[1] and w[2] and w[3]) or n >= 6:
        return "wide: crossing / Jedi patch", (0, 220, 255)
    if n == 0:
        return "no line", (120, 120, 255)
    return "line", (255, 255, 255)


class Recorder:
    def __init__(self, path, size=CANVAS, fps=30):
        self.path, self.size, self.fps = path, tuple(size), fps
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        ext = os.path.splitext(path)[1].lower()
        cc = "VP90" if ext == ".webm" else "mp4v"
        self.w = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*cc), fps, self.size)
        self.n = 0
        self.stills = {}

    # ------------------------------------------------------------------------------------------ layout
    def compose(self, main, pip, s):
        W, H = self.size
        mw, mh = MAIN
        x_main = SIDE_W
        img = np.full((H, W, 3), BG, np.uint8)
        img[:mh, x_main:x_main + mw] = cv2.resize(main, (mw, mh), interpolation=cv2.INTER_AREA)
        for x in (x_main - 1, x_main + mw):
            cv2.line(img, (x, 0), (x, H), (70, 70, 70), 1)
        cv2.line(img, (x_main, mh), (x_main + mw, mh), (70, 70, 70), 1)
        self._sensors(img, 0, s)
        self._right(img, x_main + mw + 10, W - (x_main + mw) - 20, pip, s)
        self._strip(img, x_main + 14, mh, s)
        return img

    def write(self, main, pip, s):
        img = self.compose(main, pip, s)
        self.w.write(img)
        self.n += 1
        return img

    # ------------------------------------------------------------------------------------------ left: sensors
    def _sensors(self, img, x0, s):
        X = x0 + 14
        y = 26
        _txt(img, f"{AUTO_NAME}  live measurements", (X, y), 0.58, AUTO_C, 1)
        y += 24
        _txt(img, f"state {s['auto_state']}", (X, y), 0.47)
        _txt(img, f"prim {s.get('prim', '')}", (X + 200, y), 0.42, DIM)
        y += 20
        hd = s.get("heading", 0)
        _txt(img, f"node {tuple(s['auto_node'])} facing {HEAD[hd % 4]}", (X, y), 0.45, DIM)

        # ---- QTR-8 reflectance array
        y += 26
        _txt(img, "QTR-8 reflectance (0 white .. 1000 black)", (X, y), 0.42, DIM)
        y += 8
        bh, bw, gap = 70, 26, 10
        top = y
        for k, v in enumerate(reversed(s["line"])):   # leftmost sensor first
            bx = X + 6 + k * (bw + gap)
            cv2.rectangle(img, (bx, top), (bx + bw, top + bh), (70, 70, 70), 1)
            hgt = int(bh * (1000 - min(1000, max(0, v))) / 1000)    # bar = whiteness
            col = (255, 255, 255) if v < TH_WHITE else (110, 110, 110)
            cv2.rectangle(img, (bx + 1, top + bh - hgt), (bx + bw - 1, top + bh - 1), col, -1)
            _txt(img, f"{int(v)}", (bx - 2, top + bh + 14), 0.32, DIM)
        ty = top + bh - int(bh * (1000 - TH_WHITE) / 1000)
        cv2.line(img, (X, ty), (X + 8 * (bw + gap), ty), (0, 165, 255), 1)
        _txt(img, "thr", (X + 8 * (bw + gap) - 4, ty + 4), 0.32, (0, 165, 255))
        y = top + bh + 34
        pat, pc = qtr_pattern(s["line"])
        _txt(img, f"pattern: {pat}", (X, y), 0.48, pc, 1)
        # line position (weighted, as in the firmware PD)
        y += 22
        v = s["line"]
        sw = swy = 0.0
        for k in range(8):
            wt = 700.0 - v[k]
            if wt > 0:
                sw += wt
                swy += wt * (k - 3.5) * 9.525
        cx0, cx1 = X + 6, X + 8 * (bw + gap) - 4
        cv2.line(img, (cx0, y), (cx1, y), (90, 90, 90), 2)
        cv2.line(img, ((cx0 + cx1) // 2, y - 6), ((cx0 + cx1) // 2, y + 6), (90, 90, 90), 1)
        if sw > 300:
            pos = swy / sw           # + = line to the left
            px = int((cx0 + cx1) / 2 - pos / 35.0 * (cx1 - cx0) / 2)
            cv2.circle(img, (px, y), 6, (255, 255, 255), -1)
            _txt(img, f"{pos:+5.1f} mm", (X + 210, y + 22), 0.42, (255, 255, 255))
        _txt(img, "line position (PD input):", (X, y + 22), 0.42, DIM)

        # ---- range sensor
        y += 50
        us = s["us"]
        _txt(img, "forward range (HC-SR04 + Sharp)", (X, y), 0.42, DIM)
        y += 26
        gx0, gx1 = X + 4, X + 284
        cv2.rectangle(img, (gx0, y - 10), (gx1, y + 4), (60, 60, 60), -1)
        for mm, lab in US_MARKS:
            mx = gx0 + int((gx1 - gx0) * mm / US_MAX)
            cv2.line(img, (mx, y - 14), (mx, y + 8), (0, 165, 255), 1)
            _txt(img, lab, (mx - 12, y + 22 + (12 if lab in ("pickup", "drop") else 0)), 0.30, (0, 165, 255))
        if 0 < us:
            ux = gx0 + int((gx1 - gx0) * min(us, US_MAX) / US_MAX)
            cv2.rectangle(img, (gx0, y - 10), (ux, y + 4), AUTO_C, -1)
        y += 52
        _txt(img, f"{us:5.0f} mm" if us > 0 else " no echo", (X, y), 0.62, AUTO_C, 2)

        # ---- wheels: per-wheel speed PI (feed-forward + PI on the encoder speed)
        y += 28
        loop = s.get("spd_loop", 0)
        _txt(img, "wheel speed PI, mm/s (bar: encoder, |: ref)" if loop else "wheels: feed-forward only (no encoders)",
             (X, y), 0.42, DIM)
        VS = 400.0   # mm/s full scale
        for k, nm in enumerate(("l", "r")):
            pwm, enc = s.get("pwm_" + nm, 0), s.get("enc_" + nm, 0)
            vr, ve, pi = s.get("v_ref_" + nm, 0.0), s.get("v_enc_" + nm, 0.0), s.get("pi_" + nm, 0)
            yy = y + 20 + k * 38
            _txt(img, nm.upper(), (X, yy + 4), 0.45)
            c0, c1 = X + 18, X + 158
            cm = (c0 + c1) // 2
            cv2.rectangle(img, (c0, yy - 7), (c1, yy + 5), (60, 60, 60), -1)
            px = cm + int((c1 - cm) * max(-VS, min(VS, ve)) / VS)
            cv2.rectangle(img, (min(cm, px), yy - 7), (max(cm, px), yy + 5), (80, 200, 255), -1)
            rx = cm + int((c1 - cm) * max(-VS, min(VS, vr)) / VS)
            cv2.line(img, (rx, yy - 10), (rx, yy + 8), (255, 255, 255), 2)
            cv2.line(img, (cm, yy - 9), (cm, yy + 7), (120, 120, 120), 1)
            _txt(img, f"ref {vr:+4.0f} enc {ve:+4.0f}", (c1 + 8, yy + 4), 0.38)
            _txt(img, f"PWM {pwm:+4d} = FF {pwm - pi:+4d} + PI {pi:+3d}    ticks {int(enc):7d}", (c0, yy + 20), 0.34, DIM)
        y += 102
        _txt(img, f"odometry {s.get('odo', 0) / 1000:7.2f} m   yaw {s.get('yaw', 0):7.1f} deg", (X, y), 0.42)

        # ---- arm + gripper
        y += 24
        _txt(img, "arm / gripper", (X, y), 0.42, DIM)
        arm = s.get("arm", ARM_STOW)
        grip = s.get("grip", GRIP_CLOSED)
        cx, cy, r = X + 40, y + 52, 34
        cv2.ellipse(img, (cx, cy), (r, r), 0, -90, 8, (70, 70, 70), 1)     # -8 .. 90 deg
        a = math.radians(arm)
        cv2.line(img, (cx, cy), (cx + int(r * math.cos(a)), cy - int(r * math.sin(a))), AUTO_C, 3)
        cv2.circle(img, (cx, cy), 3, (220, 220, 220), -1)
        _txt(img, f"arm {arm:+4d} deg", (X + 90, y + 34), 0.45)
        frac = (grip - GRIP_CLOSED) / float(GRIP_OPEN - GRIP_CLOSED)
        state = "open" if frac > 0.6 else ("closed" if frac < 0.2 else "moving")
        _txt(img, f"gripper {grip:3d} mm ({state})", (X + 90, y + 58), 0.45)

        # ---- marks in the firmware map
        y += 104
        st, jd = s.get("map_marks", ([], []))
        _txt(img, "marks in its map (dry run):", (X, y), 0.42, DIM)
        _txt(img, "stickers " + (" ".join(f"({i},{j})" for i, j in st) if st else "-"), (X, y + 20), 0.45,
             (255, 0, 255))
        _txt(img, "Jedi " + (" ".join(f"({i},{j})" for i, j in jd) if jd else "-"), (X, y + 40), 0.45)

    # ------------------------------------------------------------------------------------------ right column
    def _right(self, img, cx0, cw, pip, s):
        W, H = self.size
        y = 10
        if pip is not None:
            ph = cw * pip.shape[0] // pip.shape[1]
            img[y:y + ph, cx0:cx0 + cw] = cv2.resize(pip, (cw, ph), interpolation=cv2.INTER_AREA)
            name = AUTO_NAME if s["chase"] == "AUTO" else "MANUAL BOT"
            cv2.rectangle(img, (cx0 - 1, y - 1), (cx0 + cw, y + ph), AUTO_C if s["chase"] == "AUTO" else MAN_C, 2)
            _txt(img, f"chase cam: {name}", (cx0 + 6, y + ph - 8), 0.45)
            y += ph + 10
        fx0, fy0, fx1, fy1 = A.FLOOR
        mm = self._minimap(s, scale=cw / (fx1 - fx0))
        mh, mw = mm.shape[:2]
        img[y:y + mh, cx0:cx0 + mw] = mm
        y += mh + 24
        _txt(img, "SLRC 2016 'Avengers'", (cx0, y), 0.6, (255, 255, 255), 1)
        _txt(img, f"{s['phase']}", (cx0, y + 32), 0.64, (0, 220, 255), 2)
        _txt(img, f"t = {s['t']:6.1f} s", (cx0, y + 62), 0.64, (0, 220, 255), 2)
        if s.get("timelapse", 1) > 1:
            _txt(img, f"x{s['timelapse']} time-lapse", (cx0 + 160, y + 62), 0.45, (0, 220, 255))
        ly = min(H - 34, y + 90)
        items = ((AUTO_C, AUTO_NAME, 6, 74), (MAN_C, "MANUAL", 6, 64), ((255, 255, 255), "A", 4, 22),
                 ((200, 200, 255), "B", 4, 22), ((0, 165, 255), "ball", 3, 40))
        x = cx0
        for col, lab, r, wdt in items:
            cv2.circle(img, (x + 6, ly - 5), r, col, -1)
            _txt(img, lab, (x + 16, ly), 0.42, col)
            x += 16 + wdt
        cv2.line(img, (cx0, ly + 16), (cx0 + 24, ly + 16), PATH_C, 3)
        _txt(img, f"{AUTO_NAME} planned path (firmware)", (cx0 + 32, ly + 21), 0.42, PATH_C)

    # ------------------------------------------------------------------------------------------ strip
    def _strip(self, img, x0, y0, s):
        ty = y0 + 28
        _txt(img, f"{AUTO_NAME}   state: {s['auto_state']}   node {tuple(s['auto_node'])}", (x0, ty), 0.58, AUTO_C, 1)
        _txt(img, f"MANUAL {s['manual_phase']}"[:84], (x0, ty + 30), 0.58, MAN_C, 1)
        _txt(img, "(manual bot = ground-truth pilot -> Bluetooth protocol -> firmware core)", (x0, ty + 52), 0.4, DIM)
        for k, e in enumerate(s["events"][-3:]):
            _txt(img, f"[{e['t']:6.1f}] {e['msg'][:100]}", (x0, ty + 80 + k * 22), 0.48, (230, 230, 230))

    # ------------------------------------------------------------------------------------------ minimap
    def _minimap(self, s, scale=80.0):
        x0, y0, x1, y1 = A.FLOOR
        w, h = int(round((x1 - x0) * scale)), int(round((y1 - y0) * scale))
        m = np.full((h, w, 3), (110, 40, 30), np.uint8)

        def P(x, y):
            return int((x - x0) * scale), int((y1 - y) * scale)
        gx0, gy0, gx1, gy1 = A.GRID_BOARD
        cv2.rectangle(m, P(gx0, gy1), P(gx1, gy0), (20, 20, 20), -1)
        for a, b in A.all_segments():
            cv2.line(m, P(*A.junction_xy(*a)), P(*A.junction_xy(*b)), (90, 90, 90), 1)
        mp = s.get("map")
        if mp:   # map known to the auto-bot firmware (live during the dry run)
            for i in range(A.NX):
                for j in range(A.NY):
                    b = mp[j * A.NX + i]
                    if b & 0x10:
                        cv2.circle(m, P(*A.junction_xy(i, j)), 2, (255, 220, 120), -1)
                    for bit, (di, dj) in ((0, (0, 1)), (1, (1, 0))):
                        if b & (1 << bit):
                            cv2.line(m, P(*A.junction_xy(i, j)), P(*A.junction_xy(i + di, j + dj)), (255, 220, 120), 2)
        px0, py0, px1, py1 = A.pit_rect()
        cv2.rectangle(m, P(px0, py1), P(px1, py0), (0, 0, 255), 1)
        T = A.TARGET
        cv2.rectangle(m, P(T["x"][0], T["y"][1]), P(T["x"][1], T["y"][0]), (60, 120, 170), -1)
        for a_, b_ in A.line_of_fire():
            cv2.line(m, P(*a_), P(*b_), (0, 200, 255), 1, cv2.LINE_AA)
        (hx, hy), (tx, ty) = s["gate"]
        cv2.line(m, P(hx, hy), P(tx, ty), (60, 160, 230), 3)
        cv2.circle(m, P(*A.GATE_HINGE), 3, (40, 90, 140), -1)
        f0, f1 = A.LANE_FENCE
        cv2.line(m, P(f0, A.GATE_HINGE[1]), P(f1, A.GATE_HINGE[1]), (60, 120, 170), 2)
        marks = s.get("marks") or {}
        q = A.STICKER_SQ
        for (i, j) in marks.get("stickers", ()):
            x, y = A.junction_xy(i, j)
            cv2.rectangle(m, P(x - 2.5 * q, y + 2.5 * q), P(x + 2.5 * q, y - 2.5 * q), (0, 0, 0), -1)
            for dx, dy in ((q, 0), (-q, 0), (0, q), (0, -q)):
                cv2.circle(m, P(x + dx, y + dy), 1, (255, 255, 255), -1)
        if marks.get("jedi") is not None:
            x, y = A.junction_xy(*marks["jedi"])
            cv2.rectangle(m, P(x - 0.05, y + 0.05), P(x + 0.05, y - 0.05), (255, 255, 255), 1)
            cv2.putText(m, "JEDI", P(x - 0.09, y - 0.08), FONT, 0.3, (255, 255, 255), 1, cv2.LINE_AA)
        # marks the firmware found in the dry run (map bits 5/6)
        st, jd = s.get("map_marks", ([], []))
        for (i, j) in st:
            x, y = A.junction_xy(i, j)
            cv2.rectangle(m, P(x - 0.09, y + 0.09), P(x + 0.09, y - 0.09), (255, 0, 255), 2)
        for (i, j) in jd:
            x, y = A.junction_xy(i, j)
            cv2.rectangle(m, P(x - 0.09, y + 0.09), P(x + 0.09, y - 0.09), (255, 255, 255), 2)
        # planned path (firmware nav)
        path = s.get("path") or []
        if len(path) >= 2:
            pts = np.array([P(*A.junction_xy(i, j)) for i, j in path], np.int32)
            cv2.polylines(m, [pts], False, PATH_C, 3, cv2.LINE_AA)
            cv2.circle(m, tuple(pts[-1]), 6, PATH_C, 2)
        bx, by, bz = s["box"]
        cv2.circle(m, P(bx, by), 4, (255, 255, 255), -1)
        b2x, b2y, _ = s["box2"]
        cv2.circle(m, P(b2x, b2y), 4, (200, 200, 255), -1)
        balx, baly, balz = s["ball"]
        if y0 < baly < y1 and x0 < balx < x1:
            cv2.circle(m, P(balx, baly), 3, (0, 165, 255), -1)
        for (x, y, yaw), c in ((s["auto_pose"], AUTO_C), (s["man_pose"], MAN_C)):
            cv2.circle(m, P(x, y), 6, c, -1)
            cv2.line(m, P(x, y), P(x + 0.12 * math.cos(yaw), y + 0.12 * math.sin(yaw)), c, 2)
        cv2.rectangle(m, (0, 0), (w - 1, h - 1), (200, 200, 200), 1)
        return m

    def close(self):
        self.w.release()
