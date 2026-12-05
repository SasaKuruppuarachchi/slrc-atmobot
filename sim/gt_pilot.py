"""Ground-truth (GT) pilot for the manual bot.

In 2016 the manual bot was driven by a human with a phone over Bluetooth. Here
the same Bluetooth ASCII protocol (docs/SPEC.md §4) is generated automatically
from ground-truth poses: in simulation from the physics engine, on the real
field from an overhead camera / mocap (see tools in firmware/README.md).

The pilot is a sequence of small behaviours (python generators). Each step it
receives a `Perception` snapshot and yields a list of protocol lines.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import arena_spec as A

G = 9.81
# The claw head is rigid on the lift arm (as in the CAD), so the block keeps the arm's pitch change since the grasp.
# Approach the pit with the arm at LIFT_APPROACH (fingers clear of the rim), stop, then lower to the pick angle so the
# block sits flat over the hole before the claw opens (released at -12 it arrived 13 deg nose-up and wedged).
LIFT_PICK, LIFT_CARRY, LIFT_APPROACH = -25, 30, -12
LIFT_RELEASE = LIFT_PICK
CLAW_OPEN, CLAW_CLOSED = 150, 116   # 116: just past contact on the 120 mm box (no servo stall)
PIVOT_X, PIVOT_Z, CLAW_L = 0.130, 0.100, 0.120
MUZZLE_X, MUZZLE_Z, PITCH = 0.060, 0.180, math.radians(12.0)
FLY_MAX = 10.0
HANDOVER_WAIT_X = -0.62      # waiting in the lane: claw tip ~0.14 m short of the block's landing spot


def grip_offset(psi_deg):
    return PIVOT_X + CLAW_L * math.cos(math.radians(psi_deg)), PIVOT_Z + CLAW_L * math.sin(math.radians(psi_deg))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Perception:
    t: float
    x: float
    y: float
    yaw: float
    box: tuple             # clone A (x, y, z, speed)
    box2: tuple            # clone B (x, y, z)
    gate_angle: float      # deg; 0 closed, -90 fully open
    auto_xy: tuple
    auto_state: str
    holding: str | None
    ball_loaded: bool
    ball_scored: bool
    log: list = field(default_factory=list)


class GTPilot:
    def __init__(self, v_max=0.30, w_max=1.6, clone_a=(2, 6)):
        self.v_max, self.w_max = v_max, w_max
        self.clone_a = tuple(clone_a)   # the team sees where the judges put clone A (decides the handover row)
        self.phase = "init"
        self.reload_request = False
        self.shot_speed_bias = 0.0
        self.done = False
        self._gen = self._mission()
        self.pc: Perception | None = None

    # ------------------------------------------------------------ primitives
    def _drive(self, v, w):
        return [f"D {int(v * 1000)} {int(w * 1000)}"]

    def turn_to(self, heading, tol=0.03):
        """Turn in place; the forward/back command holds the along-track position (skid-steer turns drift)."""
        x0, y0 = self.pc.x, self.pc.y
        while True:
            e = wrap(heading - self.pc.yaw)
            if abs(e) < tol:
                break
            w = max(-self.w_max, min(self.w_max, 2.5 * e))
            if abs(w) < 0.35:
                w = math.copysign(0.35, e)
            along = (x0 - self.pc.x) * math.cos(self.pc.yaw) + (y0 - self.pc.y) * math.sin(self.pc.yaw)
            yield self._drive(max(-0.08, min(0.08, 2.0 * along)), w)
        for _ in range(6):
            yield self._drive(0, 0)

    def goto(self, x, y, v=None, tol=0.012, reverse=False, point=(0.0, 0.0)):
        """Turn-then-drive to put robot-frame point `point` on (x, y). Turns are precise (PGS), so this
        re-aims whenever the bearing error grows instead of chasing it with steering."""
        v = v or self.v_max
        while True:
            c, s = math.cos(self.pc.yaw), math.sin(self.pc.yaw)
            px = self.pc.x + point[0] * c - point[1] * s
            py = self.pc.y + point[0] * s + point[1] * c
            dx, dy = x - px, y - py
            d = math.hypot(dx, dy)
            along = dx * c + dy * s
            if d < tol or (d < 0.025 and abs(along) < tol):
                break
            hd = math.atan2(dy, dx)
            e = wrap(hd - self.pc.yaw)
            if abs(e) > (0.25 if d > 0.05 else 1.2):
                if point != (0.0, 0.0) and d < 0.10:
                    yield from self.straight(-0.10, v=0.10)   # too close to re-aim an offset point: back off
                    continue
                yield from self.turn_to(hd, tol=0.02)
                continue
            sp = max(-v, min(v, 1.6 * along))
            if abs(sp) < 0.025:
                sp = math.copysign(0.025, along)
            w = max(-self.w_max, min(self.w_max, 3.0 * e)) if d > 0.05 else 0.0
            yield self._drive(sp, w)
        for _ in range(6):
            yield self._drive(0, 0)

    def track_line(self, tx, ty, heading, gx=0.0, v=0.07, tol=0.005, wait_for=None):
        """Stanley controller: drive along the line through (tx, ty) with direction `heading` until the
        robot-frame point (gx, 0) reaches (tx, ty). Converges lateral error AND heading (unlike pursuit)."""
        hx, hy = math.cos(heading), math.sin(heading)
        cx, cy = tx - gx * hx, ty - gx * hy            # where the robot centre must end up
        while True:
            ex, ey = self.pc.x - cx, self.pc.y - cy
            along = -(ex * hx + ey * hy)                # >0: target still ahead
            cross = ex * -hy + ey * hx                  # >0: robot left of the line
            if abs(along) < tol:
                break
            if wait_for is not None and not wait_for(self.pc):   # checked every step, not once per try
                yield self._drive(0, 0)
                continue
            sp = max(-v, min(v, 1.5 * along))
            if abs(sp) < 0.02:
                sp = math.copysign(0.02, along)
            psi = wrap(heading - self.pc.yaw)
            w = 1.5 * (psi - math.atan2(0.8 * cross, abs(sp) + 0.10) * math.copysign(1.0, sp))
            yield self._drive(sp, max(-1.2, min(1.2, w)))
        for _ in range(8):
            yield self._drive(0, 0)

    def aligned_approach(self, tx, ty, heading, gx, pre=0.35, v=0.07, tol=0.005, xmin=-0.62, cross_tol=0.008,
                         yaw_tol=math.radians(4), on_lower=None, tries=4, wait_for=None):
        """Pre-pose -> turn -> Stanley approach; verify, otherwise back off and retry."""
        hx, hy = math.cos(heading), math.sin(heading)
        for k in range(tries):
            if k == 0:
                px = max(xmin, tx - (gx + pre) * hx)
                py = ty - (gx + pre) * hy
                yield from self.goto(px, py, tol=0.008)
                yield from self.turn_to(heading, tol=0.015)
                if on_lower:
                    yield from self.wait(0.5, on_lower)
            if wait_for is not None and not wait_for(self.pc):
                self.pc.log.append("MANUAL: holding - auto bot is probing the pit")
                yield from self.wait_until(wait_for)
            yield from self.track_line(tx, ty, heading, gx, v=v * (0.7 if k else 1.0), tol=tol, wait_for=wait_for)
            gxw = self.pc.x + gx * math.cos(self.pc.yaw)
            gyw = self.pc.y + gx * math.sin(self.pc.yaw)
            cross = (gxw - tx) * -hy + (gyw - ty) * hx
            yaw_e = wrap(heading - self.pc.yaw)
            self.pc.log.append(f"MANUAL: approach check: lateral {cross * 1000:+.1f} mm, yaw {math.degrees(yaw_e):+.1f} deg")
            if abs(cross) < cross_tol and abs(yaw_e) < yaw_tol:
                return True
            # retry: reverse along the approach line; Stanley in reverse also removes the lateral error
            back = min(0.30, max(0.0, (gx + pre) - 0.05))
            yield from self.track_line(tx - back * hx, ty - back * hy, heading, gx, v=0.08, tol=0.01)
        return False

    def straight(self, dist, v=0.15):
        x0, y0 = self.pc.x, self.pc.y
        h = self.pc.yaw
        while math.hypot(self.pc.x - x0, self.pc.y - y0) < abs(dist):
            e = wrap(h - self.pc.yaw)
            yield self._drive(math.copysign(v, dist), 3.0 * e)
        for _ in range(6):
            yield self._drive(0, 0)

    def wait(self, sec, cmds=None):
        t0 = self.pc.t
        while self.pc.t - t0 < sec:
            yield (cmds or []) + self._drive(0, 0)

    def wait_until(self, cond):
        while not cond(self.pc):
            yield self._drive(0, 0)

    def set_phase(self, name):
        self.phase = name
        self.pc.log.append(f"MANUAL: {name}")

    # ------------------------------------------------------------ mission
    def _mission(self):
        lane_x = -0.50
        yield ["X", f"L {LIFT_CARRY}", f"C {CLAW_OPEN}"]
        # 1. yellow start -> ramp -> wait in the lane beside the grid, facing the handover junction
        self.set_phase("leave the yellow start, west along north strip")
        yield from self.goto(lane_x, A.MANUAL_START[1])
        yield from self.turn_to(-math.pi / 2)
        self.set_phase("climb the ramp")
        yield from self.goto(lane_x, 2.25, v=0.22)
        gx, _ = grip_offset(LIFT_PICK)
        hi, hj = A.handover_junction(self.clone_a)   # same rule as the AUTO firmware (grid edge, row 7/6/8)
        hx, hy = A.junction_xy(hi, hj)
        drop_x = hx - A.AUTO_GRIP_REACH              # AUTO sets the block down this far beside the grid edge
        self.set_phase(f"wait beside the grid in front of the handover junction ({hi},{hj})")
        yield from self.goto(HANDOVER_WAIT_X, hy, tol=0.01)
        yield from self.turn_to(0.0, tol=0.015)
        settle = [0]

        def box_landed(pc):
            bx, by, bz, sp = pc.box
            ok = (bx < A.GRID_BOARD[0] - 0.02 and abs(by - hy) < 0.10 and bz < 0.08
                  and pc.auto_state == "WAIT_PICKUP")      # AUTO's arm is back up
            settle[0] = settle[0] + 1 if (ok and sp < 0.02) else 0
            return settle[0] > 15
        self.set_phase("receive clone A beside the grid")
        yield from self.wait_until(box_landed)

        # 2. pick clone A up (heading east, towards the grid), then turn clockwise to face south: the block
        #    sweeps the south-east quadrant only (clear of the lane wall and of the gate's swing)
        for attempt in range(4):
            bx, by = self.pc.box[0], self.pc.box[1]
            self.set_phase(f"approach box at ({bx:.2f}, {by:.2f})" + (f" (retry {attempt})" if attempt else ""))
            yield from self.wait(0.3, [f"L {LIFT_CARRY}", f"C {CLAW_OPEN}"])
            yield from self.aligned_approach(bx, by, 0.0, gx, pre=0.06, v=0.10, tol=0.006, cross_tol=0.015,
                                             yaw_tol=math.radians(10), on_lower=[f"L {LIFT_PICK}", f"C {CLAW_OPEN}"],
                                             xmin=HANDOVER_WAIT_X)
            self.set_phase("grip box")
            yield from self.wait(0.8, [f"C {CLAW_CLOSED}"])
            yield from self.wait(0.8, [f"L {LIFT_CARRY}"])
            if self.pc.holding == "clone A":
                break
            self.pc.log.append("MANUAL: missed the box, backing off to retry")
            yield from self.wait(0.3, [f"C {CLAW_OPEN}"])
            yield from self.straight(-0.06)
        self.set_phase("turn south with clone A")
        yield from self.turn_to(-math.pi / 2, tol=0.02)
        # 3. box -> pit
        yield from self._to_pit()
        # 4. shoot
        yield from self._shoot()

    def approach(self, tx, ty, gx, v=0.07, tol=0.006):
        """Pure-pursuit approach putting the grip centre on (tx, ty); returns True if within tolerance.

        Skid-steer in-place turns drift several cm, so no final in-place turn: the robot starts ~30 cm out and
        the pursuit steering removes lateral error on the way in."""
        yield from self.goto(tx, ty, v=v, tol=tol, point=(gx, 0.0))
        c, s = math.cos(self.pc.yaw), math.sin(self.pc.yaw)
        err = math.hypot(self.pc.x + gx * c - tx, self.pc.y + gx * s - ty)
        self.pc.log.append(f"MANUAL: grip-point error {err * 1000:.1f} mm")
        return err < max(2.5 * tol, 0.012)

    def _to_pit(self):
        px, py = A.junction_xy(*A.PIT_JUNCTION)
        gx, _ = grip_offset(LIFT_RELEASE)
        if self.pc.gate_angle < 60.0:
            self.set_phase("wait in the pocket: only the AUTO bot may open the gate")
            yield from self.wait_until(lambda pc: pc.gate_angle > 60.0)
            yield from self.wait(0.8)
        self.set_phase("through the gate, carry clone A to the pit")
        gx_ = (A.LANE_FENCE[1] + A.GATE_HINGE[0]) / 2          # middle of the opening between fence and pivot
        # line up on the opening north of the opened panel's end by more than the block's swing radius
        # (0.29 m) plus a margin, so neither the turn nor the block ever reaches the panel
        yw = A.GATE_HINGE[1] + A.GATE_LEN / 2 + 0.43
        if self.pc.y < yw - 0.02:
            yield from self.straight(-(yw - self.pc.y), v=0.15)   # facing south: back up north
        yield from self.goto(gx_, yw, tol=0.01)
        yield from self.turn_to(-math.pi / 2, tol=0.015)
        # well below the opened panel's south end (y = hinge - L/2) before turning: corners sweep r = 0.2 m
        yield from self.goto(gx_, A.GATE_HINGE[1] - A.GATE_LEN / 2 - 0.27, tol=0.015)
        self.set_phase("line up on the pit (130 mm hole, 120 mm box: +-2.5 mm, +-1.5 deg)")
        yield from self.aligned_approach(px, py, 0.0, gx, v=0.06, tol=0.003, cross_tol=0.0025,
                                         yaw_tol=math.radians(1.5), on_lower=[f"L {LIFT_APPROACH}"], tries=8,
                                         wait_for=lambda pc: pc.auto_state != "PIT_PROBE")
        yield from self.wait(0.8, [f"L {LIFT_RELEASE}"])           # block level, centred over the hole
        yield from self.wait(1.2, [f"C {CLAW_OPEN}"])
        self.set_phase("box released into the pit")
        yield from self.straight(-0.12)
        yield from self.wait(0.3, [f"L {LIFT_CARRY}"])

    def _shoot(self):
        zx, zy = A.SHOOT_ZONE
        self.set_phase("drive to the shoot zone (yellow square off the board's south-east corner)")
        # off the board all the way: down the west lane, then east along the strip south of the board
        yield from self.goto(-0.45, self.pc.y, tol=0.03)
        yield from self.goto(-0.45, zy, tol=0.03)
        yield from self.goto(zx, zy, tol=0.015)
        yield from self.turn_to(math.pi / 2)
        T = A.TARGET
        hx, hy, hz = A.hole_center()
        hy += 0.03                                           # just inside the south face
        self.set_phase("aim north up column 7; wait for the auto bot to take clone B to the Jedi zone")

        def path_clear(pc):
            gx, gy, gz = pc.box2
            clone_ok = abs(gx - hx) > 0.12 or gy > T["y"][0]     # clone B off the line of fire (column 7)
            ax, ay = pc.auto_xy
            auto_ok = abs(ax - hx) > 0.17 or ay > T["y"][1]
            return clone_ok and auto_ok and pc.auto_state in ("PARK", "DONE", "IDLE_DONE", "FINISHED")
        for attempt in range(3):
            # aim muzzle at the hole
            yield from self.wait_until(path_clear)
            for _ in range(4):      # iterate: aiming turns drift the robot, which changes the bearing
                mx = self.pc.x + MUZZLE_X * math.cos(self.pc.yaw)
                my = self.pc.y + MUZZLE_X * math.sin(self.pc.yaw)
                brg = math.atan2(hy - my, hx - mx)
                if abs(wrap(brg - self.pc.yaw)) < 0.006:
                    break
                yield from self.turn_to(brg, tol=0.005)
            mx = self.pc.x + MUZZLE_X * math.cos(self.pc.yaw)
            my = self.pc.y + MUZZLE_X * math.sin(self.pc.yaw)
            dx = math.hypot(hx - mx, hy - my)
            dz = MUZZLE_Z - hz
            v2 = G * dx * dx / (2 * math.cos(PITCH) ** 2 * (dz + dx * math.tan(PITCH)))
            v = math.sqrt(v2) + self.shot_speed_bias
            pwm = int(max(0, min(255, round(v / FLY_MAX * 255))))
            self.set_phase(f"spin flywheel (shot {attempt + 1}: {v:.2f} m/s, PWM {pwm})")
            yield from self.wait(2.5, [f"F {pwm}"])
            yield ["S"] + self._drive(0, 0)
            yield from self.wait(2.5, [f"F {pwm}"])
            if self.pc.ball_scored:
                self.set_phase("BALL IN! mission complete")
                yield from self.wait(0.5, ["F 0"])
                self.done = True
                while True:
                    yield ["F 0"] + self._drive(0, 0)
            self.pc.log.append("MANUAL: missed, team member reloads the ball")
            self.shot_speed_bias += 0.15
            self.reload_request = True
            yield from self.wait(1.0, ["F 0"])
        self.done = True
        while True:
            yield self._drive(0, 0)

    def step(self, pc: Perception):
        self.pc = pc
        for _ in range(2):
            gen = self._gen
            try:
                return next(gen)
            except StopIteration:
                if self._gen is gen:      # finished (not swapped for a retry branch)
                    self.done = True
                    return self._drive(0, 0)
        return self._drive(0, 0)


class BtLink:
    """Model of the HC-05 link (9600 baud ~ 960 B/s): servo/launcher commands only when they change (1 s
    keep-alive), drive commands at <= 30 Hz (the core's watchdog is 300 ms). Tracks the peak byte rate."""

    def __init__(self, drive_hz=30.0, baud=9600):
        self.last = {}
        self.t_last = {}
        self.dt_drive = 1.0 / drive_hz
        self.budget = baud / 10.0
        self.hist = []
        self.peak = 0.0

    def filter(self, lines, t):
        out = []
        for ln in lines:
            key = ln.split()[0]
            if key == "D":
                if ln != self.last.get("D") and ln == "D 0 0" or t - self.t_last.get("D", -1) >= self.dt_drive - 1e-6:
                    out.append(ln)
            elif key in ("L", "C", "F"):
                if ln != self.last.get(key) or t - self.t_last.get(key, -1) >= 1.0:
                    out.append(ln)
            else:
                out.append(ln)
        for ln in out:
            key = ln.split()[0]
            self.last[key] = ln
            self.t_last[key] = t
            self.hist.append((t, len(ln) + 1))
        self.hist = [h for h in self.hist if t - h[0] < 1.0]
        self.peak = max(self.peak, sum(b for _, b in self.hist))
        return out
