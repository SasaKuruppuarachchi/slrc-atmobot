#!/usr/bin/env python3
"""Host unit tests of firmware/tracked_bot/src/tracked_core.cpp through ctypes (libtracked_core.so).

  python3 sim/tracked/test_tracked_core.py            (builds the library first; --no-build to skip)
  make -C firmware/tracked_bot test
"""
from __future__ import annotations

import math
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tracked_cores as TC  # noqa: E402
from plant2d import Plant, run  # noqa: E402


def box_walls(x0, y0, x1, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


class Base(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if "--no-build" not in sys.argv:
            TC.build()

    def setUp(self):
        self.core = TC.TrackedCore()
        self.t = 0

    def step(self, n=1, **kw):
        out = None
        for _ in range(n):
            out = self.core.step(self.t, **kw)
            self.t += 10
        return out

    def drive(self, plant, seconds, **kw):
        self.t = run(self.core, plant, seconds, t0=self.t, **kw)
        return self.core.out


class Protocol(Base):
    def test_abi(self):
        import ctypes as C
        self.assertEqual(C.sizeof(TC.TrackedInputs), 32)
        self.assertEqual(C.sizeof(TC.TrackedOutputs), 16)
        self.assertEqual(TC.TrackedOutputs.arm_ddeg.offset, 12)
        self.assertEqual(TC.TrackedInputs.vbat_mv.offset, 28)

    def test_open_loop_pwm_and_clamp(self):
        self.core.send("p 120,-80")
        o = self.step(3)
        self.assertEqual((o.pwm_l, o.pwm_r), (120, -80))
        self.assertEqual(self.core.state_name(), "MANUAL")
        self.core.send("P 999 -999\r")
        o = self.step()
        self.assertEqual((o.pwm_l, o.pwm_r), (255, -255))

    def test_malformed_and_overlong_lines(self):
        for bad in ("Q", "T 10", "T 10 x", "D 1 2 3", "T 1234567 5", "K -1 5", "Z 1"):
            self.core.send(bad)
        self.core.send("T " + "1" * 60)
        self.step()
        d = self.core.debug()
        self.assertEqual(d.err_count, 8)
        self.assertEqual(d.cmd_count, 0)
        self.assertEqual(self.core.log.count("ERR"), 8)

    def test_watchdog(self):
        self.core.send("T 150 150")
        o = self.step(20)
        self.assertGreater(o.v_ref_l, 100)
        o = self.step(60)           # 800 ms after the command
        self.assertEqual((o.pwm_l, o.pwm_r), (0, 0))
        self.assertEqual(self.core.debug().watchdog, 1)
        self.assertEqual(self.core.state_name(), "MANUAL")

    def test_body_velocity_mixing(self):
        self.core.send("D 0 1000")   # 1 rad/s in place: tracks +-(B*k/2) = 85 mm/s
        o = self.step(30)
        self.assertAlmostEqual(o.v_ref_r, 85, delta=2)
        self.assertAlmostEqual(o.v_ref_l, -85, delta=2)

    def test_status_and_stream(self):
        self.core.send("S")
        self.step()
        self.assertTrue(any(l.startswith("# IDLE") for l in self.core.log))
        self.core.log.clear()
        self.core.send("R 100")
        self.step(100)
        self.assertGreaterEqual(sum(1 for l in self.core.log if l.startswith("# ")), 9)

    def test_button_toggles_auto(self):
        self.step(2, button=1)
        self.assertEqual(self.core.out.mode, TC.TRK_M_AUTO if hasattr(TC, "TRK_M_AUTO") else 2)
        self.step(2, button=0)
        self.step(2, button=1)
        self.assertEqual(self.core.state_name(), "IDLE")


class SpeedLoop(Base):
    def test_quadrature_sign(self):
        self.step(1, enc=(0, 0))
        for k in range(1, 10):
            self.step(1, enc=(-50 * k, 50 * k))     # 50 counts / 10 ms = 202 mm/s
        d = self.core.debug()
        self.assertLess(d.v_l, -150)
        self.assertGreater(d.v_r, 150)

    def _hold(self, ki_kp, drag):
        self.setUp()
        if ki_kp is not None:
            self.core.send(f"K {ki_kp[0]} {ki_kp[1]}")
        p = Plant()
        p.drag = [drag, 0.0]
        p.scale = [1.0, 0.85]
        errs = []

        def cmd(t, out):
            if t % 200 == 0:
                self.core.send("T 200 200")
            if t > 1500:
                errs.append((abs(p.v[0] - 200), abs(p.v[1] - 200)))
        self.core.send("T 200 200")
        self.t = run(self.core, p, 3.0, t0=self.t, on_step=cmd)
        return max(max(e) for e in errs)

    def test_pi_removes_load_error(self):
        closed = self._hold(None, 1.5)            # 1.5 N drag on the left, right motor 15 % weaker
        open_ = self._hold((0, 0), 1.5)            # feed-forward only
        self.assertLess(closed, 12.0)
        self.assertGreater(open_, 40.0)


class Autonomy(Base):
    def test_avoids_wall_and_turns_to_open_side(self):
        # corridor: wall 1 m ahead, open to the left (+Y), blocked on the right
        walls = [((1000, -600), (1000, 150)), ((-300, -400), (1000, -400))]
        p = Plant(walls=walls)
        self.core.send("A")
        min_rng = [1e9]

        def watch(t, out):
            r = p.sonar()
            if r > 0:
                min_rng[0] = min(min_rng[0], r)
        self.drive(p, 14.0, on_step=watch)
        d = self.core.debug()
        self.assertFalse(p.collided)
        self.assertGreaterEqual(d.scans, 1)
        self.assertGreater(min_rng[0], 150)
        self.assertGreater(p.y, 200, "should have gone left (+Y)")

    def test_stall_backs_up(self):
        p = Plant()
        self.core.send("A")
        self.drive(p, 1.0)
        p.blocked = True
        seen = []
        self.drive(p, 2.0, on_step=lambda t, o: seen.append(o.state))
        self.assertIn(6, seen)   # BACKUP
        self.assertEqual(TC.REASONS[self.core.debug().last_reason], "STALL")

    def test_steep_pitch_recovers_and_tilt_fault(self):
        p = Plant()
        self.core.send("A")
        self.drive(p, 1.0)
        seen = []
        self.drive(p, 1.0, imu=lambda t: (35.0, 0.0), on_step=lambda t, o: seen.append(o.state))
        self.assertIn(7, seen)   # TILT_RECOVER
        self.drive(p, 0.6, imu=lambda t: (70.0, 0.0))
        self.assertEqual(self.core.state_name(), "TILT_FAULT")
        self.assertEqual((self.core.out.pwm_l, self.core.out.pwm_r), (0, 0))
        self.drive(p, 1.3, imu=lambda t: (2.0, 1.0))
        self.assertEqual(self.core.state_name(), "IDLE")

    def test_sonar_ignored_nose_down(self):
        self.core.send("A")
        self.step(5, range_mm=150.0, pitch=-15.0)
        self.step(100, range_mm=150.0, pitch=-15.0)    # descending: the cone sees the ground, keep going
        self.assertEqual(self.core.state_name(), "CRUISE")
        self.step(5, range_mm=150.0, pitch=0.0)         # level again: a real obstacle
        self.assertIn(self.core.state_name(), ("TURN", "SCAN_LEFT"))

    def test_no_progress_backs_up(self):
        # belts report 120 mm/s but the sonar picture stays frozen (pushing a crate edge outside the cone)
        self.core.send("A")
        seen = []
        for k in range(300):
            enc = int(k * 1.2 * TC.TICKS_PER_REV / TC.MM_PER_REV)
            o = self.step(1, enc=(enc, enc), range_mm=800.0)
            seen.append(o.state)
        self.assertIn(6, seen)
        self.assertEqual(TC.REASONS[self.core.debug().last_reason], "NO_PROGRESS")

    def test_low_battery_latch(self):
        self.core.send("T 150 150")
        self.step(10, vbat_mv=11800)
        o = self.step(600, vbat_mv=10000)
        self.assertEqual(self.core.state_name(), "LOW_BATT")
        self.assertEqual((o.pwm_l, o.pwm_r), (0, 0))
        self.core.send("T 150 150")     # refused while latched
        self.step()
        self.assertEqual(self.core.state_name(), "LOW_BATT")

    def test_usb_only_does_not_latch(self):
        self.step(500, vbat_mv=0)
        self.assertEqual(self.core.state_name(), "IDLE")

    def test_heading_hold_on_uneven_tracks(self):
        p = Plant()
        p.scale = [1.0, 0.8]           # right motor much weaker: without heading hold the path curves right
        self.core.send("A")
        self.drive(p, 4.0)
        self.assertLess(abs(math.degrees(p.yaw)), 6.0)
        self.assertGreater(p.x, 600)


class Gripper(Base):
    """Front gripper joint commands (arm deg, gap mm): presets, limits, the GRAB / RELEASE sequences, AUTO."""

    def joints(self):
        o = self.core.out
        return o.arm_ddeg / 10.0, o.gap_dmm / 10.0

    def test_power_on_pose(self):
        self.step(2)
        self.assertEqual(self.joints(), (32.0, 58.0))        # STOW, CAD build gap

    def test_g_command_clamps_and_slews(self):
        self.core.send("G -40 200")
        self.step(1)
        arm, gap = self.joints()
        self.assertEqual(gap, 72.0)                           # soft limit
        self.assertGreater(arm, 30.0)                         # slewing at 90 deg/s from 32
        self.step(60)
        self.assertEqual(self.joints(), (-8.0, 72.0))         # 40 deg in ~0.45 s, clamped at -8
        self.assertIn("OK G", self.core.log)

    def test_grab_sequence_lifts_after_closing(self):
        self.core.send("H 1")                                 # READY: arm down, open
        self.step(60)
        self.assertEqual(self.joints(), (3.0, 70.0))
        self.core.send("H 2")                                 # GRAB: close, wait, lift
        self.step(20)
        arm, gap = self.joints()
        self.assertEqual((arm, gap), (3.0, 47.0))             # still down while the fingers close
        self.step(60)
        self.assertEqual(self.joints(), (28.0, 47.0))         # CARRY, still closed

    def test_release_sequence_opens_after_lowering(self):
        self.core.send("H 4")
        self.core.send("G 28 47")
        self.step(10)
        self.core.send("H 3")                                 # RELEASE: lower first
        self.step(10)
        self.assertEqual(self.joints()[1], 47.0)              # not open while the arm is still moving
        self.step(60)
        self.assertEqual(self.joints(), (3.0, 70.0))

    def test_auto_stows_or_carries_and_refuses_joint_commands(self):
        self.core.send("G 3 70")
        self.step(60)
        self.core.send("A")
        self.step(60)
        self.assertEqual(self.joints(), (32.0, 70.0))         # empty: STOW
        self.core.send("H 1")
        self.step()
        self.assertEqual(self.core.log[-1], "ERR")
        self.core.send("X")
        self.core.send("G 3 47")
        self.step(60)
        self.core.send("A")
        self.step(60)
        self.assertEqual(self.joints(), (28.0, 47.0))         # holding something: CARRY
        for bad in ("H 5", "H", "G 10"):
            self.core.send(bad)
        self.step()
        self.assertEqual(self.core.log[-3:], ["ERR"] * 3)


class JointHeaders(unittest.TestCase):
    def test_servo_joint_copy_identical(self):
        fw = os.path.join(os.path.dirname(os.path.dirname(HERE)), "firmware")
        with open(os.path.join(fw, "auto_bot", "src", "servo_joint.h"), "rb") as f:
            a = f.read()
        with open(os.path.join(fw, "tracked_bot", "src", "servo_joint.h"), "rb") as f:
            b = f.read()
        self.assertEqual(a, b, "firmware/tracked_bot/src/servo_joint.h must be a byte-identical copy")


if __name__ == "__main__":
    unittest.main(argv=[a for a in sys.argv if a != "--no-build"], verbosity=2)
