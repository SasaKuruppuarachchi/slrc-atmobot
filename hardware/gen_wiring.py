#!/usr/bin/env python3
"""Generate the wiring diagrams and pin tables of both robots (pure Python, no dependencies).

  python3 hardware/gen_wiring.py
    -> hardware/auto_bot_wiring.svg, hardware/manual_bot_wiring.svg, hardware/PINOUT.md

The netlists below are the single source of truth for the drawings and PINOUT.md. The script also
parses the `PIN_*` constants of firmware/*/*.ino and fails if they disagree with the netlists.
"""
from __future__ import annotations

import os
import re
import sys
from html import escape

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)

# ----------------------------------------------------------------------------------------------
# wire colours (name -> svg colour). Names are what goes into the tables.
# ----------------------------------------------------------------------------------------------
COL = {
    "red": "#e53935", "black": "#1b1b1b", "brown": "#7b4a1e", "orange": "#fb8c00", "yellow": "#fdd835",
    "green": "#43a047", "blue": "#1e88e5", "purple": "#8e24aa", "grey": "#9e9e9e", "white": "#ffffff",
    "pink": "#f06292", "cyan": "#00acc1", "maroon": "#8b0000", "violet": "#5e35b1",
}
RAIL = {  # rail name -> (wire colour name, stroke width, description)
    "VBAT": ("maroon", 4.0, "switched + fused battery (16 AWG silicone, red)"),
    "+5V": ("red", 3.0, "5 V from the buck (22 AWG red)"),
    "+6V": ("violet", 3.0, "6 V servo rail (2nd buck, 20 AWG)"),
    "GND": ("black", 3.0, "common ground (black)"),
}
RAILS_DEFAULT = ("VBAT", "+5V", "GND")
PITCH = 18
HEAD = 36


# ----------------------------------------------------------------------------------------------
# tiny SVG layer
# ----------------------------------------------------------------------------------------------
class Svg:
    def __init__(self, w, h):
        self.w, self.h = w, h
        self.bg, self.wires, self.fg = [], [], []

    def text(self, x, y, s, size=11, anchor="start", weight="normal", fill="#222", layer=None, family=None):
        fam = f' font-family="{family}"' if family else ""
        (layer if layer is not None else self.fg).append(
            f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" text-anchor="{anchor}" font-weight="{weight}" '
            f'fill="{fill}"{fam}>{escape(s)}</text>')

    def rect(self, x, y, w, h, fill, stroke="#444", sw=1.2, rx=6, layer=None):
        (layer if layer is not None else self.bg).append(
            f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" rx="{rx}" fill="{fill}" '
            f'stroke="{stroke}" stroke-width="{sw}"/>')

    def wire(self, pts, colour, width=2.4):
        d = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
        c = COL[colour]
        self.wires.append(f'<polyline points="{d}" fill="none" stroke="#2b2b2b" stroke-width="{width + 1.8:.1f}" '
                          f'stroke-linejoin="round" stroke-linecap="round"/>')
        self.wires.append(f'<polyline points="{d}" fill="none" stroke="{c}" stroke-width="{width:.1f}" '
                          f'stroke-linejoin="round" stroke-linecap="round"/>')

    def dot(self, x, y, colour, r=3.5):
        self.fg.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r}" fill="{COL[colour]}" stroke="#2b2b2b" stroke-width="1"/>')

    def flag(self, x, y, rail, direction):
        """Rail tag at the end of a stub; direction -1 = pointing left, +1 = right, 2 = down."""
        colour, width, _ = RAIL[rail]
        fill = COL[colour]
        tc = "#fff"
        if direction == 2:
            self.wire([(x, y), (x, y + 14)], colour, 2.2)
            w = 8 + 6.5 * len(rail)
            self.fg.append(f'<path d="M{x - w / 2:.1f},{y + 14:.1f} h{w:.1f} v10 l{-w / 2:.1f},7 l{-w / 2:.1f},-7 z" '
                           f'fill="{fill}" stroke="#2b2b2b" stroke-width="1"/>')
            self.text(x, y + 23, rail, 8.5, "middle", "bold", tc)
            return
        sx = x + 14 * direction
        self.wire([(x, y), (sx, y)], colour, 2.2)
        w = 10 + 6.5 * len(rail)
        if direction > 0:
            self.fg.append(f'<path d="M{sx:.1f},{y:.1f} l6,-7 h{w:.1f} v14 h{-w:.1f} z" fill="{fill}" stroke="#2b2b2b" stroke-width="1"/>')
            self.text(sx + 6 + w / 2, y + 3.5, rail, 8.5, "middle", "bold", tc)
        else:
            self.fg.append(f'<path d="M{sx:.1f},{y:.1f} l-6,-7 h{-w:.1f} v14 h{w:.1f} z" fill="{fill}" stroke="#2b2b2b" stroke-width="1"/>')
            self.text(sx - 6 - w / 2, y + 3.5, rail, 8.5, "middle", "bold", tc)

    def save(self, path, title):
        out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}" height="{self.h}" '
               f'viewBox="0 0 {self.w} {self.h}" font-family="Helvetica, Arial, sans-serif">',
               f'<title>{escape(title)}</title>',
               f'<rect width="{self.w}" height="{self.h}" fill="#fbfbf8"/>']
        out += self.bg + self.wires + self.fg + ["</svg>"]
        with open(path, "w") as f:
            f.write("\n".join(out) + "\n")


class Box:
    """Component with pins on its left/right (signal) and bottom/top (power) sides."""

    def __init__(self, key, title, sub, x, y, w, left=(), right=(), top=(), fill="#e8eef9", h=None):
        self.key, self.title, self.sub, self.x, self.y, self.w = key, title, sub, x, y, w
        self.left, self.right, self.top = list(left), list(right), list(top)
        self.fill = fill
        n = max(len(self.left), len(self.right), 1)
        self.h = h or HEAD + n * PITCH + 4
        self.pins = {}
        for k, p in enumerate(self.left):
            if p:
                self.pins[("L", p)] = (x, y + HEAD + k * PITCH + PITCH / 2)
        for k, p in enumerate(self.right):
            if p:
                self.pins[("R", p)] = (x + w, y + HEAD + k * PITCH + PITCH / 2)
        for k, p in enumerate(self.top):
            step = w / (len(self.top) + 1)
            self.pins[("T", p)] = (x + step * (k + 1), y)

    def pin(self, name):
        for side in ("L", "R", "T"):
            if (side, name) in self.pins:
                return self.pins[(side, name)], side
        raise KeyError(f"{self.key}: no pin {name}")

    def draw(self, svg: Svg):
        svg.rect(self.x, self.y, self.w, self.h, self.fill)
        svg.text(self.x + self.w / 2, self.y + 15, self.title, 12, "middle", "bold")
        if self.sub:
            svg.text(self.x + self.w / 2, self.y + 28, self.sub, 9, "middle", fill="#555")
        for (side, p), (px, py) in self.pins.items():
            if side == "L":
                svg.text(px + 6, py + 3.5, p, 10)
            elif side == "R":
                svg.text(px - 6, py + 3.5, p, 10, "end")
            elif side == "T":
                svg.text(px, py + 13, p, 9, "middle")
            svg.fg.append(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="2.6" fill="#fff" stroke="#333" stroke-width="1"/>')


def route(svg, a, b, colour, lane=None, width=2.4):
    (ax, ay), sa = a
    (bx, by), sb = b
    if lane is None or abs(ay - by) < 0.5:
        if abs(ay - by) < 0.5:
            svg.wire([(ax, ay), (bx, by)], colour, width)
            return
        lane = (ax + bx) / 2
    svg.wire([(ax, ay), (lane, ay), (lane, by), (bx, by)], colour, width)


# ----------------------------------------------------------------------------------------------
# .ino parsing / Mega pin names
# ----------------------------------------------------------------------------------------------
def ino_pins(path):
    pins = {}
    src = open(path).read()
    for m in re.finditer(r"\b(PIN_[A-Z0-9_]+)\s*=\s*(A?\d+)", src):
        pins[m.group(1)] = m.group(2)
    return pins


def mega_name(v):
    return v if str(v).startswith("A") else f"D{v}"


# ----------------------------------------------------------------------------------------------
# generic two-panel robot sheet
# ----------------------------------------------------------------------------------------------
def build_sheet(spec):
    """spec: dict with boxes, mega, nets (signal), local (component-component), flags, power."""
    W, H = spec["size"]
    svg = Svg(W, H)
    svg.text(30, 34, spec["title"], 22, weight="bold")
    svg.text(30, 54, spec["subtitle"], 12, fill="#444")
    boxes = {b.key: b for b in spec["boxes"]}

    # ---- Mega with pins aligned to their partners ----
    mx, mw = spec["mega_x"], 210
    left_nets = [n for n in spec["nets"] if n["side"] == "L"]
    right_nets = [n for n in spec["nets"] if n["side"] == "R"]
    ys = []
    for n in spec["nets"]:
        (px, py), _ = boxes[n["comp"]].pin(n["pin"])
        n["y"] = py
        ys.append(py)
    top, bot = min(ys) - 60, max(ys) + 40
    mega = Box("mega", "Arduino Mega 2560", spec["mega_sub"], mx, top, mw, h=bot - top + 60, fill="#dfeee0")
    for n in left_nets:
        mega.pins[("L", n["mega"])] = (mx, n["y"])
    for n in right_nets:
        mega.pins[("R", n["mega"])] = (mx + mw, n["y"])
    mega_power = spec["mega_power"]
    step = mw / (len(mega_power) + 1)
    for k, (p, rail) in enumerate(mega_power):
        mega.pins[("B", p)] = (mx + step * (k + 1), bot + 60)
    mega.draw(svg)
    for (side, p), (px, py) in mega.pins.items():
        if side == "B":
            svg.text(px, py - 6, p, 10, "middle")
    for k, (p, rail) in enumerate(mega_power):
        px, py = mega.pins[("B", p)]
        svg.flag(px, py, rail, 2)
    for b in spec["boxes"]:
        b.draw(svg)

    # ---- signal nets Mega <-> peripherals (straight) ----
    for n in spec["nets"]:
        a = boxes[n["comp"]].pin(n["pin"])
        m = ((mx, n["y"]) if n["side"] == "L" else (mx + mw, n["y"]), n["side"])
        route(svg, a, m, n["colour"])
        # function label on the wire
        (px, py), _ = a
        lx = (px + m[0][0]) / 2
        svg.text(lx, py - 3, n.get("label", ""), 8, "middle", fill="#555")
    # ---- local nets (component <-> component, routed in lanes) ----
    for ln in spec["local"]:
        a = boxes[ln["a"][0]].pin(ln["a"][1])
        b = boxes[ln["b"][0]].pin(ln["b"][1])
        route(svg, a, b, ln["colour"], ln.get("lane"))
    # ---- rail flags on component pins ----
    for comp, pin, rail in spec["flags"]:
        (px, py), side = boxes[comp].pin(pin)
        svg.flag(px, py, rail, -1 if side == "L" else (1 if side == "R" else 2))

    # ---- power distribution panel ----
    draw_power(svg, spec["power"], spec["power_y"], W)
    # ---- notes ----
    ny = spec["notes_y"]
    svg.text(30, ny, "Notes", 13, weight="bold")
    for k, line in enumerate(spec["notes"]):
        svg.text(30, ny + 17 * (k + 1), line, 11, fill="#333")
    # colour legend
    lx, ly = W - 330, ny
    svg.text(lx, ly, "Wire colours", 13, weight="bold")
    for k, (name, desc) in enumerate(spec["legend"]):
        yy = ly + 17 * (k + 1)
        svg.wire([(lx, yy - 4), (lx + 30, yy - 4)], name, 3)
        svg.text(lx + 40, yy, f"{name}: {desc}", 10.5, fill="#333")
    return svg


def draw_power(svg, P, y0, W):
    svg.text(30, y0 - 18, "Power distribution (every rail tap shown)", 15, weight="bold")
    svg.rect(20, y0 - 34, W - 40, P["height"], "none", "#999", 1, 10, layer=svg.bg)
    x_end = W - 60
    # source chain (top row)
    bx, by = 40, y0 + 4
    xs = []
    for k, (t, s) in enumerate(P["chain"]):
        w = 130
        x = bx + k * (w + 40)
        svg.rect(x, by, w, 46, "#fff3e0")
        svg.text(x + w / 2, by + 19, t, 11, "middle", "bold")
        svg.text(x + w / 2, by + 34, s, 9, "middle", fill="#555")
        xs.append((x, w))
    for k in range(len(xs) - 1):
        x, w = xs[k]
        svg.wire([(x + w, by + 23), (xs[k + 1][0], by + 23)], "maroon", 4)
    names = P.get("rails_used", RAILS_DEFAULT)
    rails = {r: y0 + 86 + 28 * k for k, r in enumerate(names)}
    gx = xs[0][0] + 24                          # battery minus drop = left end of the GND rail
    rail_x0 = {r: (gx if r == "GND" else gx + 40) for r in names}
    svg.wire([(gx, by + 46), (gx, rails["GND"])], "black", 3)
    svg.text(gx + 4, by + 60, "BAT-", 9)
    svg.text(xs[0][0] + xs[0][1] - 30, by + 60, "BAT+", 9)
    nx, nw = xs[-1]
    svg.wire([(nx + nw / 2, by + 46), (nx + nw / 2, rails["VBAT"])], "maroon", 4)
    svg.dot(nx + nw / 2, rails["VBAT"], "maroon", 4)
    for r, yy in rails.items():
        colour, width, desc = RAIL[r]
        svg.wire([(rail_x0[r], yy), (x_end, yy)], colour, width)
        svg.text(x_end + 6, yy + 4, r, 11, weight="bold")
        svg.text(x_end - 6, yy - 5, desc, 9, "end", fill="#555")
    # consumers (bottom row), taps go straight up to their rail
    cx = rail_x0["VBAT"] + 10
    cy = rails["GND"] + 36
    for title, sub, taps in P["consumers"]:
        w = max(60, 26 * len(taps) + 14, 6.0 * len(title) + 10)
        svg.rect(cx, cy, w, 46, "#eef3fb")
        svg.text(cx + w / 2, cy + 29, title, 10, "middle", "bold")
        svg.text(cx + w / 2, cy + 41, sub, 8, "middle", fill="#555")
        step = w / (len(taps) + 1)
        for k, (pin, rail) in enumerate(taps):
            px = cx + step * (k + 1)
            colour, width, _ = RAIL[rail]
            svg.wire([(px, rails[rail]), (px, cy)], colour, min(width, 3.0))
            svg.dot(px, rails[rail], colour, 3.2)
            svg.text(px, cy + 12, pin, 8, "middle")
        cx += w + 8
    if cx > W - 20:
        print(f"warning: power consumers overflow the sheet ({cx:.0f} > {W - 20})")


# ----------------------------------------------------------------------------------------------
# AUTO bot
# ----------------------------------------------------------------------------------------------
def auto_spec():
    """AUTO bot, buildable rebuild (cad/auto_bot): TB6612FNG driver, 2 x N20 12 V gearmotors with magnetic hall
    encoders (coaxial, 150 mm track), 3S LiPo, two LM2596 bucks (5 V logic / 6 V servos), HC-SR04 + Sharp
    GP2Y0A41SK0F, Mega shield. The 2016 robot used an L298N and GB37Y3530 motors on the same Mega pins."""
    L, M, R = 40, 300, 1080
    mot_l = Box("motL", "Left motor + encoder", "N20 12 V, magnetic hall encoder", L, 100, 210,
                right=["M1", "M2", "GND", "VCC", "C1 (A)", "C2 (B)"], fill="#f3e5f5")
    mot_r = Box("motR", "Right motor + encoder", "N20 12 V, magnetic hall encoder", L, 280, 210,
                right=["M1", "M2", "GND", "VCC", "C1 (A)", "C2 (B)"], fill="#f3e5f5")
    drv = Box("drv", "TB6612FNG breakout", "dual 1.2 A H-bridge, VM <= 13.5 V", M + 60, 470, 200,
              left=["AO1", "AO2", "BO1", "BO2", "VM", "VCC", "GND"],
              right=["PWMA", "AIN1", "AIN2", "BIN1", "BIN2", "PWMB", "STBY"], fill="#fde0dc")
    qtr = Box("qtr", "QTR-8RC array", "shield header QTR; sensor 1 = right", R, 100, 200,
              left=["VCC", "GND", "LEDON", "1", "2", "3", "4", "5", "6", "7", "8"], fill="#fff8e1")
    us = Box("us", "HC-SR04", "front, under the top deck", R, 350, 200, left=["VCC", "TRIG", "ECHO", "GND"],
             fill="#fff8e1")
    sharp = Box("sharp", "Sharp GP2Y0A41SK0F", "IR 4-30 cm, below the HC-SR04", R, 474, 200,
                left=["VO", "VCC", "GND"], fill="#fff8e1")
    arm = Box("arm", "Arm servo MG996R", "shoulder, phi (6 V rail)", R, 580, 200, left=["SIG", "V+", "GND"],
              fill="#e0f7fa")
    grip = Box("grip", "Gripper servo MG90S", "pad gap (6 V rail)", R, 686, 200, left=["SIG", "V+", "GND"],
               fill="#e0f7fa")
    bt = Box("bt", "HC-05 Bluetooth", "shield header, 9600 8N1", R, 792, 200,
             left=["TXD", "RXD (1k/2k)", "VCC", "GND"], fill="#fff8e1")
    buz = Box("buz", "Buzzer (shield)", "active 5 V, NPN driver", R, 916, 200, left=["IN", "GND"], fill="#f1f8e9")
    btn = Box("btn", "Start button", "momentary, NO", R, 1004, 200, left=["1", "2"], fill="#f1f8e9")
    mode = Box("mode", "Mode switch", "closed = DRY RUN", R, 1092, 200, left=["COM", "NO"], fill="#f1f8e9")
    led = Box("led", "Status LED (shield)", "5 mm + 330 R", R, 1180, 200, left=["A (330R)", "K"], fill="#f1f8e9")
    div = Box("div", "VBAT divider", "20k (top) / 10k (bottom)", R, 1268, 200, left=["MID", "TOP", "BOT"],
              fill="#f1f8e9")
    boxes = [mot_l, mot_r, drv, qtr, us, sharp, arm, grip, bt, buz, btn, mode, led, div]

    def n(mega, const, comp, pin, colour, side, label=""):
        return dict(mega=mega, const=const, comp=comp, pin=pin, colour=colour, side=side, label=label)

    nets = [
        n("D2", "PIN_ENC_LA", "motL", "C1 (A)", "yellow", "L", "enc L A (INT)"),
        n("D24", "PIN_ENC_LB", "motL", "C2 (B)", "white", "L", "enc L B"),
        n("D3", "PIN_ENC_RA", "motR", "C1 (A)", "yellow", "L", "enc R A (INT)"),
        n("D25", "PIN_ENC_RB", "motR", "C2 (B)", "white", "L", "enc R B"),
        n("D9", "PIN_ENA", "drv", "PWMA", "yellow", "L", "PWM left (Timer2)"),
        n("D30", "PIN_IN1", "drv", "AIN1", "green", "L"),
        n("D31", "PIN_IN2", "drv", "AIN2", "blue", "L"),
        n("D32", "PIN_IN3", "drv", "BIN1", "green", "L"),
        n("D33", "PIN_IN4", "drv", "BIN2", "blue", "L"),
        n("D10", "PIN_ENB", "drv", "PWMB", "yellow", "L", "PWM right (Timer2)"),
        n("D34", "PIN_STBY", "drv", "STBY", "pink", "L", "HIGH = run"),
        n("D47", "PIN_QTR_LEDON", "qtr", "LEDON", "pink", "R", "emitters on"),
    ]
    for k in range(8):
        nets.append(n(f"A{8 + k}", None, "qtr", str(k + 1), "purple", "R", f"PK{k} line[{k}]"))
    nets += [
        n("D23", "PIN_US_TRIG", "us", "TRIG", "cyan", "R", "trigger"),
        n("D19", "PIN_US_ECHO", "us", "ECHO", "green", "R", "echo (INT)"),
        n("A1", "PIN_SHARP", "sharp", "VO", "grey", "R", "IR range 0.4-3 V"),
        n("D11", "PIN_ARM", "arm", "SIG", "orange", "R", "servo PWM"),
        n("D12", "PIN_GRIP", "grip", "SIG", "orange", "R", "servo PWM"),
        n("D15", None, "bt", "TXD", "green", "R", "RX3 <- TXD"),
        n("D14", None, "bt", "RXD (1k/2k)", "yellow", "R", "TX3 -> RXD 3.3 V"),
        n("D29", "PIN_BUZZER", "buz", "IN", "cyan", "R", "HIGH = beep"),
        n("D26", "PIN_BUTTON", "btn", "1", "blue", "R", "pull-up, low = pressed"),
        n("D27", "PIN_MODE", "mode", "COM", "blue", "R", "pull-up, low = dry run"),
        n("D28", "PIN_LED_EXT", "led", "A (330R)", "green", "R", "status"),
        n("A0", "PIN_VBAT", "div", "MID", "brown", "R", "VBAT / 3"),
    ]
    local = [
        dict(a=("drv", "AO1"), b=("motL", "M1"), colour="red", lane=310),
        dict(a=("drv", "AO2"), b=("motL", "M2"), colour="black", lane=322),
        dict(a=("drv", "BO1"), b=("motR", "M1"), colour="red", lane=334),
        dict(a=("drv", "BO2"), b=("motR", "M2"), colour="black", lane=346),
    ]
    flags = [("motL", "GND", "GND"), ("motL", "VCC", "+5V"), ("motR", "GND", "GND"), ("motR", "VCC", "+5V"),
             ("drv", "VM", "VBAT"), ("drv", "VCC", "+5V"), ("drv", "GND", "GND"),
             ("qtr", "VCC", "+5V"), ("qtr", "GND", "GND"), ("us", "VCC", "+5V"), ("us", "GND", "GND"),
             ("sharp", "VCC", "+5V"), ("sharp", "GND", "GND"),
             ("arm", "V+", "+6V"), ("arm", "GND", "GND"), ("grip", "V+", "+6V"), ("grip", "GND", "GND"),
             ("bt", "VCC", "+5V"), ("bt", "GND", "GND"), ("buz", "GND", "GND"),
             ("btn", "2", "GND"), ("mode", "NO", "GND"), ("led", "K", "GND"), ("div", "TOP", "VBAT"),
             ("div", "BOT", "GND")]
    power = dict(
        height=300, rail_x=640, rails_used=("VBAT", "+5V", "+6V", "GND"),
        chain=[("3S LiPo 11.1 V", "2200 mAh 25C, XT60"), ("Main switch", "SPST rocker 10 A"),
               ("Blade fuse 7.5 A", "inline holder"), ("VBAT node", "shield screw terminal")],
        cons_x=40,
        consumers=[
            ("LM2596 #1 5.0V", "logic buck", [("IN+", "VBAT"), ("IN-", "GND"), ("OUT+", "+5V"), ("OUT-", "GND")]),
            ("LM2596 #2 6.0V", "servo buck", [("IN+", "VBAT"), ("IN-", "GND"), ("OUT+", "+6V"), ("OUT-", "GND")]),
            ("TB6612FNG", "VM, VCC, GND", [("VM", "VBAT"), ("VCC", "+5V"), ("GND", "GND")]),
            ("Mega 2560", "5V pin (no VIN)", [("5V", "+5V"), ("GND", "GND")]),
            ("Arm MG996R", "red/brown", [("V+", "+6V"), ("GND", "GND")]),
            ("Grip MG90S", "red/brown", [("V+", "+6V"), ("GND", "GND")]),
            ("C1 1000uF/10V", "servo header", [("+", "+6V"), ("-", "GND")]),
            ("QTR-8RC", "VCC/GND", [("VCC", "+5V"), ("GND", "GND")]),
            ("HC-SR04", "VCC/GND", [("VCC", "+5V"), ("GND", "GND")]),
            ("Sharp IR", "+10uF at sensor", [("VCC", "+5V"), ("GND", "GND")]),
            ("Enc L", "hall VCC/GND", [("VCC", "+5V"), ("GND", "GND")]),
            ("Enc R", "hall VCC/GND", [("VCC", "+5V"), ("GND", "GND")]),
            ("HC-05", "VCC/GND", [("VCC", "+5V"), ("GND", "GND")]),
            ("Divider", "20k/10k", [("TOP", "VBAT"), ("BOT", "GND")]),
            ("Shield UI", "buzzer/LED/btn", [("+5V", "+5V"), ("GND", "GND")]),
        ])
    notes = [
        "1. Custom 'HyperMECH [Auto]' shield on the Mega: headers QTR, Sharp, servos (arm + gripper), motors L/R, Bluetooth,",
        "   plus buzzer, reset button and LED. One common ground: battery -, both LM2596 IN-/OUT-, TB6612 GND, Mega GND, servos.",
        "2. LM2596 #1 (set to 5.0 V) feeds the Mega 5V pin (regulator bypassed), sensors, encoders and HC-05. Never also feed",
        "   VIN/barrel jack; for USB logging with the battery on, use a USB cable with its 5V wire cut (no back-feed into the PC).",
        "3. LM2596 #2 (set to 6.0 V BEFORE plugging the servos) feeds only MG996R + MG90S; 1000 uF at the servo header.",
        "4. TB6612FNG: VM = VBAT (3S, 12.6 V full: inside the 13.5 V rating, never use 4S), VCC = +5V logic, 10-47 uF at VM.",
        "   PWMA/PWMB on D9/D10 = Timer2 (the Servo library owns Timer5 -> no PWM on 44/45/46). STBY D34 HIGH = run.",
        "   Brake = AIN1 = AIN2 = HIGH. MOSFET bridge: ~0.5 V drop instead of the L298N's ~2 V. Firmware: DRIVER_TB6612.",
        "5. QTR sensor 1 is on the robot's RIGHT (-Y) so A8 = line[0]; the 8 outputs use one port (PORTK) for RC timing.",
        "6. HC-SR04 ECHO on an external-interrupt pin (D19, INT4): non-blocking ranging every 30 ms. Sharp GP2Y0A41SK0F on A1:",
        "   10 uF across VCC/GND at the sensor (current spikes); the HAL uses it below 250 mm, the HC-SR04 beyond.",
        "7. N20 magnetic encoders (Olimex MG-12V-1:100-DE, 6-pin M1, GND, C1, C2, VCC, M2 on the silkscreen - its datasheet",
        "   table swaps GND/VCC: follow the board): A on INT pins D2/D3, B on D24/D25;"
        "   both edges of A are counted. Swap C1/C2 (or flip ENC_L_SIGN / ENC_R_SIGN) if the bench 'k' check reports WRONG SIGN.",
        "8. Active buzzer only (tone() would take Timer2 = the motor PWM). HC-05 on Serial3: TX3 -> 1k -> RXD, RXD -> 2k -> GND.",
        "9. Hold the start button while switching on to calibrate the line sensors on the start square (stored in EEPROM).",
    ]
    legend = [("maroon", "VBAT 11.1 V switched/fused"), ("red", "+5 V logic / motor M+"), ("violet", "+6 V servo rail"),
              ("black", "GND / motor M-"), ("yellow", "PWMA/PWMB, encoder A, TX3"),
              ("green", "AIN1/BIN1, echo, LED, RX3"), ("blue", "AIN2/BIN2, button, switch"), ("white", "encoder B"),
              ("purple", "QTR outputs"), ("pink", "QTR LEDON, driver STBY"), ("cyan", "US trigger, buzzer"),
              ("grey", "Sharp analog out"), ("orange", "servo signal"), ("brown", "battery sense")]
    return dict(size=(1560, 2075), title="AUTO bot wiring - Arduino Mega 2560 + HyperMECH [Auto] shield",
                subtitle="SLRC 2016 'Avengers' | buildable rebuild (cad/auto_bot) | firmware/auto_bot/auto_bot.ino "
                         "| pins match hardware/PINOUT.md",
                boxes=boxes, mega_x=640, mega_sub="ATmega2560 @ 16 MHz", nets=nets, local=local, flags=flags,
                mega_power=[("5V", "+5V"), ("GND", "GND"), ("GND ", "GND")], power=power, power_y=1500,
                notes_y=1810, notes=notes, legend=legend)


# ----------------------------------------------------------------------------------------------
# MANUAL bot
# ----------------------------------------------------------------------------------------------
def manual_spec():
    L, M, R, RR = 40, 290, 1010, 1260
    mfl = Box("mfl", "Front-left motor", "25GA-370 12 V 300 rpm", L, 100, 180, right=["M+", "M-"], fill="#f3e5f5")
    mrl = Box("mrl", "Rear-left motor", "25GA-370 12 V 300 rpm", L, 190, 180, right=["M+", "M-"], fill="#f3e5f5")
    mfr = Box("mfr", "Front-right motor", "25GA-370 12 V 300 rpm", L, 450, 180, right=["M+", "M-"], fill="#f3e5f5")
    mrr = Box("mrr", "Rear-right motor", "25GA-370 12 V 300 rpm", L, 540, 180, right=["M+", "M-"], fill="#f3e5f5")
    l1 = Box("l1", "L298N #1 (left)", "ENA/ENB jumpers removed", M, 100, 180,
             left=["OUT1", "OUT2", "OUT3", "OUT4"],
             right=["ENA", "IN1", "IN2", "ENB", "IN3", "IN4", "+12V", "GND", "+5V (n.c.)"])
    l2 = Box("l2", "L298N #2 (right)", "ENA/ENB jumpers removed", M, 450, 180,
             left=["OUT1", "OUT2", "OUT3", "OUT4"],
             right=["ENA", "IN1", "IN2", "ENB", "IN3", "IN4", "+12V", "GND", "+5V (n.c.)"])
    bt = Box("bt", "HC-05 Bluetooth", "9600 8N1, slave", R, 100, 190, left=["TXD", "RXD (1k/2k)", "VCC", "GND"],
             fill="#fff8e1")
    lift = Box("lift", "Lift servo MG996R", "claw arm psi", R, 214, 190, left=["SIG", "V+", "GND"], fill="#e0f7fa")
    claw = Box("claw", "Claw servo MG996R", "finger gap", R, 306, 190, left=["SIG", "V+", "GND"], fill="#e0f7fa")
    feed = Box("feed", "Feeder servo SG90", "ball pusher", R, 398, 190, left=["SIG", "V+", "GND"], fill="#e0f7fa")
    fet = Box("fet", "Logic-level MOSFET switch", "D4184 module (or IRLZ44N); 220R gate, 10k G-S", R, 490, 190,
              left=["GATE (220R)", "SOURCE"], right=["DRAIN"], fill="#fde0dc")
    fly = Box("fly", "Flywheel motors x2", "130 size, parallel, SR560 across", RR, 490, 160,
              left=["M- (both)", "M+ (both)"], fill="#f3e5f5")
    div = Box("div", "VBAT divider", "33k (top) / 10k (bottom)", R, 580, 190, left=["MID", "TOP", "BOT"], fill="#f1f8e9")
    boxes = [mfl, mrl, mfr, mrr, l1, l2, bt, lift, claw, feed, fet, fly, div]

    def n(mega, const, comp, pin, colour, side, label=""):
        return dict(mega=mega, const=const, comp=comp, pin=pin, colour=colour, side=side, label=label)

    nets = [
        n("D4", "PIN_FL_EN", "l1", "ENA", "yellow", "L", "PWM front-left"),
        n("D22", "PIN_FL_IN1", "l1", "IN1", "green", "L"),
        n("D23", "PIN_FL_IN2", "l1", "IN2", "blue", "L"),
        n("D5", "PIN_RL_EN", "l1", "ENB", "yellow", "L", "PWM rear-left"),
        n("D24", "PIN_RL_IN1", "l1", "IN3", "green", "L"),
        n("D25", "PIN_RL_IN2", "l1", "IN4", "blue", "L"),
        n("D6", "PIN_FR_EN", "l2", "ENA", "yellow", "L", "PWM front-right"),
        n("D26", "PIN_FR_IN1", "l2", "IN1", "green", "L"),
        n("D27", "PIN_FR_IN2", "l2", "IN2", "blue", "L"),
        n("D7", "PIN_RR_EN", "l2", "ENB", "yellow", "L", "PWM rear-right"),
        n("D28", "PIN_RR_IN1", "l2", "IN3", "green", "L"),
        n("D29", "PIN_RR_IN2", "l2", "IN4", "blue", "L"),
        n("D19", None, "bt", "TXD", "green", "R", "RX1 <- TXD"),
        n("D18", None, "bt", "RXD (1k/2k)", "yellow", "R", "TX1 -> RXD 3.3 V"),
        n("D9", "PIN_LIFT", "lift", "SIG", "orange", "R", "servo PWM"),
        n("D10", "PIN_CLAW", "claw", "SIG", "orange", "R", "servo PWM"),
        n("D11", "PIN_FEED", "feed", "SIG", "orange", "R", "servo PWM"),
        n("D8", "PIN_FLY", "fet", "GATE (220R)", "white", "R", "flywheel PWM"),
        n("A0", "PIN_VBAT", "div", "MID", "brown", "R", "VBAT / 4.3"),
    ]
    local = [
        dict(a=("l1", "OUT1"), b=("mfl", "M+"), colour="red", lane=240),
        dict(a=("l1", "OUT2"), b=("mfl", "M-"), colour="black", lane=252),
        dict(a=("l1", "OUT3"), b=("mrl", "M+"), colour="red", lane=264),
        dict(a=("l1", "OUT4"), b=("mrl", "M-"), colour="black", lane=276),
        dict(a=("l2", "OUT1"), b=("mfr", "M+"), colour="red", lane=240),
        dict(a=("l2", "OUT2"), b=("mfr", "M-"), colour="black", lane=252),
        dict(a=("l2", "OUT3"), b=("mrr", "M+"), colour="red", lane=264),
        dict(a=("l2", "OUT4"), b=("mrr", "M-"), colour="black", lane=276),
        dict(a=("fet", "DRAIN"), b=("fly", "M- (both)"), colour="black"),
    ]
    flags = [("l1", "+12V", "VBAT"), ("l1", "GND", "GND"), ("l2", "+12V", "VBAT"), ("l2", "GND", "GND"),
             ("bt", "VCC", "+5V"), ("bt", "GND", "GND"), ("lift", "V+", "+5V"), ("lift", "GND", "GND"),
             ("claw", "V+", "+5V"), ("claw", "GND", "GND"), ("feed", "V+", "+5V"), ("feed", "GND", "GND"),
             ("fet", "SOURCE", "GND"), ("fly", "M+ (both)", "VBAT"), ("div", "TOP", "VBAT"), ("div", "BOT", "GND")]
    power = dict(
        height=290, rail_x=640,
        rails={"VBAT": 870, "+5V": 900, "GND": 930},
        chain=[("3S LiPo 11.1 V", "2200 mAh 25C, XT60"), ("Main switch", "SPST rocker 15 A"),
               ("Blade fuse 10 A", "inline holder"), ("VBAT node", "WAGO / solder bus")],
        cons_x=40,
        consumers=[
            ("Buck 5V 5A", "XL4015 class", [("IN+", "VBAT"), ("IN-", "GND"), ("OUT+", "+5V"), ("OUT-", "GND")]),
            ("L298N #1", "+12V, GND", [("+12V", "VBAT"), ("GND", "GND")]),
            ("L298N #2", "+12V, GND", [("+12V", "VBAT"), ("GND", "GND")]),
            ("Flywheels", "M+ / FET source", [("M+", "VBAT"), ("S", "GND")]),
            ("Mega 2560", "5V pin (no VIN)", [("5V", "+5V"), ("GND", "GND")]),
            ("Lift MG996R", "", [("V+", "+5V"), ("GND", "GND")]),
            ("Claw MG996R", "", [("V+", "+5V"), ("GND", "GND")]),
            ("Feed SG90", "", [("V+", "+5V"), ("GND", "GND")]),
            ("C1 1000uF/10V", "servo rail", [("+", "+5V"), ("-", "GND")]),
            ("HC-05", "VCC 3.6-6 V", [("VCC", "+5V"), ("GND", "GND")]),
            ("Divider", "33k/10k", [("TOP", "VBAT"), ("BOT", "GND")]),
        ])
    notes = [
        "1. One common ground: battery -, both L298N GND, buck OUT-, Mega GND, MOSFET source, servos, HC-05 (star at the buck).",
        "2. L298N 5V-EN jumpers stay ON (on-board 78M05 powers its logic from +12V); their +5V terminals are NOT connected.",
        "3. Remove the ENA/ENB jumpers: each enable is driven by its own Mega PWM pin, both motors of a side get the same command.",
        "4. HC-05 RXD is 3.3 V logic: TX1 -> 1k -> RXD, RXD -> 2k -> GND. TXD -> RX1 directly.",
        "5. Flywheels: both 130 motors in parallel between VBAT and the MOSFET drain, SR560 Schottky across them (cathode to VBAT):",
        "   the D4184 module has no flyback diode. Logic-level FET (D4184 / IRLZ44N; IRF540N only half-on at 5 V), 10k G-S pull-down.",
        "   3-6 V 130 motors on 11.1 V: the HAL scales the flywheel command to FLY_PWM_MAX = 130 (~6 V average).",
        "6. The buck feeds the Mega through its 5V pin (regulator bypassed); 1000 uF on the servo rail for the two MG996R.",
    ]
    legend = [("maroon", "VBAT 11.1 V switched/fused"), ("red", "+5 V / motor +"), ("black", "GND / motor -"),
              ("yellow", "PWM enables, TX1"), ("green", "IN1/IN3, RX1"), ("blue", "IN2/IN4"),
              ("orange", "servo signal"), ("white", "MOSFET gate"), ("brown", "battery sense")]
    return dict(size=(1450, 1290), title="MANUAL bot wiring - Arduino Mega 2560",
                subtitle="SLRC 2016 'Avengers' | firmware/manual_bot/manual_bot.ino | pins match hardware/PINOUT.md",
                boxes=boxes, mega_x=630, mega_sub="ATmega2560 @ 16 MHz", nets=nets, local=local, flags=flags,
                mega_power=[("5V", "+5V"), ("GND", "GND"), ("GND ", "GND")], power=power, power_y=830,
                notes_y=1125, notes=notes, legend=legend)


# ----------------------------------------------------------------------------------------------
# consistency check against the sketches + PINOUT.md
# ----------------------------------------------------------------------------------------------
def check_ino(spec, ino_path):
    pins = ino_pins(ino_path)
    errors = []
    used = set()
    for n in spec["nets"]:
        if n["const"] is None:
            continue
        used.add(n["const"])
        if n["const"] not in pins:
            errors.append(f"{n['const']} missing in {ino_path}")
        elif mega_name(pins[n["const"]]) != n["mega"]:
            errors.append(f"{n['const']}: sketch {mega_name(pins[n['const']])} != diagram {n['mega']}")
    for c in pins:
        if c not in used and c not in ("PIN_LED",):
            errors.append(f"{c} ({pins[c]}) in sketch but not in the diagram")
    return errors, pins


def pinout_rows(spec):
    rows = []
    comps = {b.key: b for b in spec["boxes"]}

    def key(n):
        m = n["mega"]
        return (0 if m.startswith("D") else 1, int(m[1:]))

    for n in sorted(spec["nets"], key=key):
        b = comps[n["comp"]]
        rows.append((n["mega"], n["const"] or "-", f"{b.title}: {n['pin']}", n["colour"], n.get("label", "")))
    return rows


def write_pinout(auto, manual, path):
    out = ["# Pin tables", "",
           "Generated by `hardware/gen_wiring.py` from the same netlists as the SVG diagrams; the script",
           "fails if a `PIN_*` constant in `firmware/*/*.ino` disagrees. Re-run it after changing a pin.", ""]
    for name, spec, extra in (
            ("AUTO bot (firmware/auto_bot/auto_bot.ino)", auto,
             [("D13", "PIN_LED", "on-board LED (mirrors the status LED)", "-", ""),
              ("A8..A15", "PORTK", "QTR-8RC sensors 1..8 read as one port (RC timing)", "purple", ""),
              ("D14/D15", "Serial3", "HC-05 at 9600 baud: mirrors the USB log, same commands (m, e, r)", "-", "")]),
            ("MANUAL bot (firmware/manual_bot/manual_bot.ino)", manual,
             [("D13", "PIN_LED", "on-board LED: heartbeat when the watchdog holds, solid while driven", "-", ""),
              ("D18/D19", "Serial1", "HC-05 at 9600 baud (USB Serial at 115200 accepts the same commands)", "-", "")])):
        out += [f"## {name}", "", "| Mega pin | Sketch constant | Connected to | Wire colour | Function |",
                "|---|---|---|---|---|"]
        for r in pinout_rows(spec):
            out.append(f"| {r[0]} | `{r[1]}` | {r[2]} | {r[3]} | {r[4]} |")
        for r in extra:
            out.append(f"| {r[0]} | `{r[1]}` | {r[2]} | {r[3]} | {r[4]} |")
        out += ["", "Power pins:", ""]
        for title, sub, taps in spec["power"]["consumers"]:
            out.append(f"* **{title}**" + (f" ({sub})" if sub else "") + ": " +
                       ", ".join(f"{p} -> {r}" for p, r in taps))
        used = spec["power"].get("rails_used", RAILS_DEFAULT)
        out += ["", "Rails: " + "; ".join(f"**{r}** = {RAIL[r][2]}" for r in used), ""]
        merged = []
        for line in spec["notes"]:
            if line.startswith(" ") and merged:
                merged[-1] += " " + line.strip()
            else:
                merged.append(line.strip())
        out += ["Notes:", ""] + merged + [""]
    out += ["## Servo / actuator calibration constants (in the sketches)", "",
            "| Robot | Actuator | Mapping |", "|---|---|---|",
            "| AUTO | arm MG996R (D11) | servo deg = 45 + phi (GRIP -8 -> 37, CARRY 60 -> 105, DROP 40 -> 85, STOW 90 -> 135) |",
            "| AUTO | gripper MG90S (D12) | servo deg = 30 + 1.5 x (140 - gap mm) (OPEN 140 -> 30, CLOSED 110 -> 75) |",
            "| MANUAL | lift MG996R (D9) | servo deg = 60 + psi (PICK -25 -> 35, CARRY 30 -> 90) |",
            "| MANUAL | claw MG996R (D10) | servo deg = 20 + 1.25 x (150 - gap mm) (OPEN 150 -> 20, CLOSED 110 -> 70) |",
            "| MANUAL | feeder SG90 (D11) | rest 20 deg, push 110 deg (core: 200 ms push, 250 ms retract) |",
            "| MANUAL | flywheels (D8) | analogWrite(fly_pwm), 0..255 <-> 0..10 m/s muzzle speed (SPEC) |", ""]
    with open(path, "w") as f:
        f.write("\n".join(out))


def main():
    ok = True
    specs = [(auto_spec(), "auto_bot_wiring.svg", os.path.join(REPO, "firmware", "auto_bot", "auto_bot.ino")),
             (manual_spec(), "manual_bot_wiring.svg", os.path.join(REPO, "firmware", "manual_bot", "manual_bot.ino"))]
    for spec, svg_name, ino in specs:
        errs, _ = check_ino(spec, ino)
        for e in errs:
            print("PIN MISMATCH:", e)
            ok = False
        svg = build_sheet(spec)
        svg.save(os.path.join(HERE, svg_name), spec["title"])
        print("wrote", os.path.join(HERE, svg_name))
    write_pinout(specs[0][0], specs[1][0], os.path.join(HERE, "PINOUT.md"))
    print("wrote", os.path.join(HERE, "PINOUT.md"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
