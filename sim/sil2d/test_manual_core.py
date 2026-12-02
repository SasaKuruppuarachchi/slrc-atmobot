#!/usr/bin/env python3
"""Unit tests of firmware/manual_bot/src/manual_core.cpp through ctypes (libmanual_core.so).

  python3 sim/sil2d/test_manual_core.py
"""
from __future__ import annotations

import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import fwcores as cores  # noqa: E402

B = 0.32          # effective track (m)
VMAX = 550.0      # mm/s at PWM 255


class ManualCoreTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if "--no-build" not in sys.argv:
            cores.build()
        cls.lib = cores.load_manual()

    def setUp(self):
        self.lib.manual_init()
        self.t = 0
        self.inp, self.out = cores.ManualInputs(), cores.ManualOutputs()
        self.step()

    # ---- helpers ----
    def send(self, s: str):
        for b in s.encode():
            self.lib.manual_rx_byte(b)

    def step(self, n=1, dt=10):
        for _ in range(n):
            self.inp.t_ms = self.t
            self.lib.manual_step(self.inp, self.out)
            self.t += dt
        return self.out

    def dbg(self):
        d = cores.ManualDebug()
        self.lib.manual_get_debug(d)
        return d

    def drive_for(self, cmd: str, ms: int):
        """Send cmd every 100 ms (like the pilot) for ms milliseconds."""
        for k in range(ms // 10):
            if k % 10 == 0:
                self.send(cmd)
            self.step()
        return self.out

    # ---- parsing ----
    def test_tank_and_clamp(self):
        o = self.drive_for("T 100 -80\n", 500)
        self.assertEqual((o.pwm_l, o.pwm_r), (100, -80))
        o = self.drive_for("T 999 -999\n", 500)
        self.assertEqual((o.pwm_l, o.pwm_r), (255, -255))

    def test_lift_claw_fly_and_case(self):
        self.send("l -25\nC 150\nF 200\n")
        o = self.step(200)
        self.assertEqual((o.lift_deg, o.claw_mm, o.fly_pwm), (-25, 150, 200))
        self.send("L 500\nC -5\nF 300\n")
        o = self.step(200)
        self.assertEqual((o.lift_deg, o.claw_mm, o.fly_pwm), (90, 0, 255))

    def test_crlf_commas_spaces(self):
        self.send("  T  50,60 \r\n")
        o = self.step(30)
        self.assertEqual((o.pwm_l, o.pwm_r), (50, 60))

    def test_malformed_lines_ignored(self):
        self.send("T 50 60\n")
        self.step(10)
        before = self.dbg().err_count
        for bad in ("T 10\n", "T a b\n", "Q 1\n", "D 1 2 3\n", "F\n", "S 1\n", "TX 1 2\n", "L 1.5\n",
                    "C 12x\n", "T" + "9" * 80 + "\n"):
            self.send(bad)
        o = self.step(5)
        self.assertEqual((o.pwm_l, o.pwm_r), (50, 60))
        self.assertEqual(self.dbg().err_count - before, 10)
        self.send("\n\n")  # empty lines are not errors
        self.assertEqual(self.dbg().err_count - before, 10)

    def test_noise_bytes_dropped(self):
        self.send("\x00\xffT 40 40\x07\n")
        o = self.step(30)
        self.assertEqual((o.pwm_l, o.pwm_r), (40, 40))

    # ---- mixing ----
    def check_mix(self, v, w):
        vl, vr = v - w * B / 2, v + w * B / 2
        pl, pr = vl / VMAX * 255, vr / VMAX * 255
        m = max(abs(pl), abs(pr))
        if m > 255:
            pl, pr = pl * 255 / m, pr * 255 / m
        o = self.drive_for(f"D {v} {w}\n", 600)
        self.assertAlmostEqual(o.pwm_l, pl, delta=1.0, msg=f"D {v} {w}")
        self.assertAlmostEqual(o.pwm_r, pr, delta=1.0, msg=f"D {v} {w}")
        return o

    def test_mixing(self):
        self.check_mix(0, 0)
        self.check_mix(275, 0)            # half speed -> 127.5
        self.check_mix(0, 1000)           # spin: +-160 mm/s
        self.check_mix(200, -500)
        self.check_mix(-300, 800)

    def test_mixing_desaturates(self):
        o = self.check_mix(550, 2000)     # would be 230/870 mm/s -> scaled to keep curvature
        self.assertEqual(o.pwm_r, 255)
        self.assertAlmostEqual(o.pwm_l / o.pwm_r, 230 / 870, delta=0.01)

    # ---- slew-rate limit ----
    def test_slew_limit(self):
        self.send("T 255 -255\n")
        o = self.step(1)
        self.assertLessEqual(abs(o.pwm_l), 16)
        o = self.step(5)
        self.assertLess(o.pwm_l, 255)
        self.assertGreater(o.pwm_l, 50)
        o = self.step(15)
        self.assertEqual((o.pwm_l, o.pwm_r), (255, -255))

    # ---- watchdog ----
    def test_watchdog_stops_motors(self):
        self.send("T 200 200\n")
        o = self.step(25)                 # 250 ms after the command: still driving
        self.assertEqual(o.pwm_l, 200)
        self.assertEqual(self.dbg().watchdog, 0)
        o = self.step(7)                  # > 300 ms -> stop immediately (no slew)
        self.assertEqual((o.pwm_l, o.pwm_r), (0, 0))
        self.assertEqual(self.dbg().watchdog, 1)

    def test_watchdog_kept_alive(self):
        o = self.drive_for("D 300 0\n", 3000)
        self.assertGreater(o.pwm_l, 100)

    def test_watchdog_does_not_touch_servos_or_flywheel(self):
        self.send("F 180\nL 10\nT 100 100\n")
        o = self.step(100)
        self.assertEqual((o.pwm_l, o.fly_pwm, o.lift_deg), (0, 180, 10))

    # ---- stop ----
    def test_x_stops_everything(self):
        self.send("F 255\nS\nS\n")
        self.drive_for("T 150 150\n", 1000)
        self.send("X\n")
        o = self.step(1)
        self.assertEqual((o.pwm_l, o.pwm_r, o.fly_pwm), (0, 0, 0))
        self.assertEqual(self.dbg().feed_queue, 0)

    # ---- flywheel ----
    def test_flywheel_slew_up_immediate_down(self):
        self.send("F 200\n")
        o = self.step(10)
        self.assertLess(o.fly_pwm, 200)
        o = self.step(60)
        self.assertEqual(o.fly_pwm, 200)
        self.send("F 0\n")
        o = self.step(1)
        self.assertEqual(o.fly_pwm, 0)

    # ---- feeder ----
    def test_feeder_timing_and_queue(self):
        self.send("S\nS\n")
        pushes, prev, t_on = [], 0, None
        for k in range(150):
            o = self.step()
            if o.feed and not prev:
                t_on = k
            if not o.feed and prev:
                pushes.append((t_on, k - t_on))
            prev = o.feed
        self.assertEqual(len(pushes), 2)
        for _, dur in pushes:
            self.assertTrue(19 <= dur <= 21, dur)          # 200 ms push
        gap = pushes[1][0] - (pushes[0][0] + pushes[0][1])
        self.assertTrue(24 <= gap <= 26, gap)             # 250 ms retract between balls

    def test_feed_queue_max(self):
        self.send("S\n" * 9)
        self.assertEqual(self.dbg().feed_queue, 5)


if __name__ == "__main__":
    argv = [a for a in sys.argv if a != "--no-build"]
    unittest.main(argv=argv, verbosity=2)
