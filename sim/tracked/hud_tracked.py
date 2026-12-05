"""HUD, cards and H.264 encoding shared by the TRACKED bot simulators (needs numpy + cv2: Isaac Sim's python).

Canvas 1280 x 720: 3-D view 960 x 720 on the left, a 320-px column on the right with the firmware's live state
(state, sonar, tilt, track speeds / PWM, battery, counters) above a top-down map of the course with the trail.
"""
from __future__ import annotations

import math
import os
import subprocess

import cv2
import numpy as np

import terrain_spec as T

W, H = 1280, 720
VIEW_W = 960
COL = VIEW_W
FONT = cv2.FONT_HERSHEY_DUPLEX
BG = (30, 26, 22)
ACC = (0, 200, 255)
WHITE = (235, 235, 235)
GREY = (150, 150, 150)
STATE_COL = {"IDLE": GREY, "CRUISE": (90, 220, 90), "SCAN_LEFT": (0, 200, 255), "SCAN_RIGHT": (0, 200, 255),
             "TURN": (255, 190, 60), "BACKUP": (60, 120, 255), "TILT_RECOVER": (60, 60, 255),
             "TILT_FAULT": (40, 40, 220), "LOW_BATT": (40, 40, 220), "MANUAL": WHITE}


def _txt(img, s, x, y, sc=0.5, col=WHITE, th=1):
    cv2.putText(img, s, (int(x), int(y)), FONT, sc, col, th, cv2.LINE_AA)


def _bar(img, x, y, w, h, frac, col, centre=False):
    cv2.rectangle(img, (x, y), (x + w, y + h), (70, 66, 60), -1)
    frac = max(-1.0, min(1.0, frac))
    if centre:
        m = x + w // 2
        x1 = int(m + frac * w / 2)
        cv2.rectangle(img, (min(m, x1), y), (max(m, x1), y + h), col, -1)
        cv2.line(img, (m, y - 2), (m, y + h + 2), GREY, 1)
    else:
        cv2.rectangle(img, (x, y), (x + int(frac * w), y + h), col, -1)


class Map:
    """Top-down course map with obstacles and the robot trail."""

    def __init__(self, w=300, h=210):
        self.w, self.h = w, h
        x0, y0, x1, y1 = T.ARENA
        self.s = min((w - 10) / (x1 - x0), (h - 10) / (y1 - y0))
        self.base = np.full((h, w, 3), (52, 48, 44), np.uint8)
        self._draw_static()
        self.trail = []

    def px(self, x, y):
        x0, y0, x1, y1 = T.ARENA
        cx, cy = self.w / 2, self.h / 2
        return int(cx + (x - (x0 + x1) / 2) * self.s), int(cy - (y - (y0 + y1) / 2) * self.s)

    def _poly(self, cx, cy, sx, sy, yaw, col):
        c, s = math.cos(yaw), math.sin(yaw)
        pts = [self.px(cx + c * a - s * b, cy + s * a + c * b) for a, b in
               ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))]
        cv2.fillConvexPoly(self.base, np.array(pts, np.int32), col, cv2.LINE_AA)

    def _draw_static(self):
        x0, y0, x1, y1 = T.ARENA
        cv2.rectangle(self.base, self.px(x0, y1), self.px(x1, y0), (120, 110, 100), 2)
        for bx, r, by0, by1 in T.BUMPS:
            self._poly(bx, (by0 + by1) / 2, 2 * r, by1 - by0, 0, (20, 150, 200))
        xs, (ry0, ry1) = T.RAMP["x"], T.RAMP["y"]
        self._poly((xs[0] + xs[1]) / 2, (ry0 + ry1) / 2, xs[1] - xs[0], ry1 - ry0, 0, (70, 110, 150))
        self._poly((xs[1] + xs[2]) / 2, (ry0 + ry1) / 2, xs[2] - xs[1], ry1 - ry0, 0, (90, 135, 175))
        self._poly((xs[2] + xs[3]) / 2, (ry0 + ry1) / 2, xs[3] - xs[2], ry1 - ry0, 0, (70, 110, 150))
        for cx, cy, sx, sy, h, yaw in T.rocks():
            self._poly(cx, cy, sx, sy, yaw, (125, 125, 125))
        for cx, cy, sx, sy, h, yawd in T.CRATES:
            self._poly(cx, cy, sx, sy, math.radians(yawd), (40, 90, 150))

    def draw(self, x, y, yaw, rng_m=None):
        img = self.base.copy()
        self.trail.append(self.px(x, y))
        if len(self.trail) > 1:
            cv2.polylines(img, [np.array(self.trail[-4000:], np.int32)], False, (0, 200, 255), 1, cv2.LINE_AA)
        if rng_m is not None and rng_m > 0:
            ox, oy = x + 0.06 * math.cos(yaw), y + 0.06 * math.sin(yaw)
            for da in (-0.26, 0.26):
                cv2.line(img, self.px(ox, oy), self.px(ox + rng_m * math.cos(yaw + da), oy + rng_m * math.sin(yaw + da)),
                         (80, 200, 80), 1, cv2.LINE_AA)
        c, s = math.cos(yaw), math.sin(yaw)
        pts = [self.px(x + c * a - s * b, y + s * a + c * b) for a, b in
               ((-0.066, -0.069), (0.066, -0.069), (0.066, 0.069), (-0.066, 0.069))]
        cv2.fillConvexPoly(img, np.array(pts, np.int32), (230, 230, 230), cv2.LINE_AA)
        cv2.line(img, self.px(x, y), self.px(x + 0.09 * c, y + 0.09 * s), (0, 0, 220), 2, cv2.LINE_AA)
        return img


def panel(view, info, mapimg, title="TRACKED bot  |  firmware core in the loop"):
    """view: 960x720 BGR; info: dict from the simulator; mapimg: Map.draw() image."""
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = BG
    img[:, :VIEW_W] = view
    img[:58, :VIEW_W] = (img[:58, :VIEW_W] * 0.45).astype(np.uint8)   # legible title band
    x = COL + 14
    _txt(img, title, 12, 26, 0.6, ACC, 1)
    _txt(img, f"t = {info['t']:6.1f} s" + (f"   playback x{info['speed']:g}" if info.get("speed", 1) != 1 else ""),
         12, 50, 0.5, WHITE)
    st = info["state"]
    _txt(img, "STATE", x, 32, 0.45, GREY)
    _txt(img, st, x, 60, 0.8, STATE_COL.get(st, WHITE), 2)
    y = 84
    rng = info["range_mm"]
    _txt(img, "HC-SR04" + (f"  {rng:5.0f} mm" if rng > 0 else "   no echo"), x, y, 0.45, WHITE)
    _bar(img, x, y + 6, 290, 9, (min(rng, 1500) / 1500.0) if rng > 0 else 1.0,
         (60, 60, 230) if 0 < rng < 250 else ((0, 190, 255) if 0 < rng < 550 else (90, 200, 90)))
    for mm, lab in ((250, "stop"), (550, "slow")):
        xx = x + int(290 * mm / 1500)
        cv2.line(img, (xx, y + 3), (xx, y + 18), WHITE, 1)
        _txt(img, lab, xx - 12, y + 30, 0.33, GREY)
    y += 52
    _txt(img, f"pitch {info['pitch']:+5.1f}   roll {info['roll']:+5.1f} deg", x, y, 0.45, WHITE)
    _bar(img, x, y + 6, 140, 9, info["pitch"] / 45.0, (0, 200, 255) if abs(info["pitch"]) < 14 else (60, 60, 230), True)
    _bar(img, x + 150, y + 6, 140, 9, info["roll"] / 45.0, (0, 200, 255) if abs(info["roll"]) < 14 else (60, 60, 230),
         True)
    y += 36
    _txt(img, "track   v (mm/s)   ref    PWM", x, y, 0.42, GREY)
    for k, nm in enumerate(("left", "right")):
        yy = y + 20 + 18 * k
        _txt(img, f"{nm:5s} {info['v'][k]:7.0f} {info['ref'][k]:7.0f} {info['pwm'][k]:6d}", x, yy, 0.45, WHITE)
    y += 64
    _bar(img, x, y, 140, 8, info["pwm"][0] / 255.0, (90, 200, 90), True)
    _bar(img, x + 150, y, 140, 8, info["pwm"][1] / 255.0, (90, 200, 90), True)
    y += 26
    vb = info["vbat"] / 1000.0
    _txt(img, f"battery {vb:5.2f} V   scans {info['scans']}  back-offs {info['backups']}", x, y, 0.42, WHITE)
    y += 20
    _txt(img, info.get("event", ""), x, y, 0.42, ACC)
    mh, mw = mapimg.shape[:2]
    img[H - mh - 10:H - 10, COL + 10:COL + 10 + mw] = mapimg
    _txt(img, "course map (trail, sonar cone)", COL + 14, H - mh - 16, 0.4, GREY)
    return img


def card(lines, frames, writer, accent=ACC):
    img = np.zeros((H, W, 3), np.uint8)
    img[:] = BG
    cv2.rectangle(img, (0, 0), (W, 8), accent, -1)
    y = 120
    for k, (s, sc) in enumerate(lines):
        col = accent if k == 0 else WHITE
        th = 2 if k == 0 else 1
        (tw, _), _ = cv2.getTextSize(s, FONT, sc, th)
        cv2.putText(img, s, ((W - tw) // 2 if k == 0 else 110, y), FONT, sc, col, th, cv2.LINE_AA)
        y += int(46 * sc) + 22
    for _ in range(frames):
        writer.write(img)


def to_mp4(avi, mp4, kbps=2500, keep=False):
    """MJPG AVI -> H.264 MP4 with GStreamer (openh264enc); ffmpeg is not used."""
    subprocess.run(["gst-launch-1.0", "-q", "filesrc", f"location={avi}", "!", "avidemux", "!", "jpegdec", "!",
                    "videoconvert", "!", "video/x-raw,format=I420", "!", "openh264enc", f"bitrate={kbps * 1000}",
                    "rate-control=bitrate", "complexity=high", "!", "h264parse", "!", "mp4mux", "faststart=true",
                    "!", "filesink", f"location={mp4}"], check=True)
    if not keep:
        os.remove(avi)
