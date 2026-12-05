"""2-D world model for the AUTO bot software-in-the-loop harness (pure Python).

* differential-drive rigid body (mass, yaw inertia, no wheel slip) with the SPEC geometry, driven by two DC
  gearmotor models (2016: GB37Y3530 366 rpm on an L298N at 11.1 V). Per wheel, at the tyre:
      F = s * F_STALL * PWM/255  -  B_EMF * v  -  F_C * sgn(v)      (L298N PWM 0 = fast brake: back-EMF only)
  F_C (gearbox + rolling friction) makes the dead band, B_EMF (back-EMF) the top speed: unloaded, the steady
  speed is exactly the firmware's open-loop model (|PWM| - 20) / 235 * 1.00 m/s, the time constant
  M / (2 B_EMF) ~ 125 ms. Loads change the speed: the latched gate (GATE_PUSH_N), the carried block, a dragging
  wheel (wheel_drag), a weaker motor (wheel_scale = s), more friction (deadband). Integrated implicitly
  (Coulomb friction as velocity-dependent damping), so stiction is stable at any step.
* range sensor: HC-SR04 model (default) or the HAL's fused HC-SR04 + Sharp GP2Y0A41SK0F reading
  (range="fused": Sharp below 250 mm, clamped to its 40 mm minimum)
* 8 QTR sensors sampled with arena_spec.qtr_reading at their true world positions
* HC-SR04 raycast (3 rays, +-7.5 deg) against target, lane fence, gate panel and the clone blocks
* arm / gripper kinematics, attach/release of the two clone blocks (A in the box zone, B on
  arena_spec.CLONE_B); clone A set down beyond the grid's west edge = handover (it stays on the floor,
  visible to the sonar, until the manual bot collects it)
* the lane gate: a 2-D segment of length GATE_LEN pivoting about its CENTRE GATE_HINGE (closed = east-west);
  the robot footprint pushing it rotates it, past GATE_LATCH_DEG it snaps to +-GATE_OPEN_DEG
* a scripted "manual bot" collects clone A from beside the grid pickup_delay s after the handover and
  puts it into the pit (pit_state -> 'filled') fill_delay s after both the pickup and the gate opening
"""
from __future__ import annotations

import math
import os
import random
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..")))
import arena_spec as A  # noqa: E402

# ---- robot geometry (docs/SPEC.md section 1), metres ----
TRACK = 0.150
WHEEL_D = 0.066
TICKS_PER_REV = 360
VMAX = 1.00             # m/s wheel surface speed at PWM 255 (N20 1:100, ~300 rpm at ~10.9 V, 66 mm wheel)
PWM_DEADBAND = 20       # |PWM| at or below this: the motor does not turn
# DC gearmotor + chassis model (see the module doc)
M_ROBOT = 1.09          # kg, AUTO bot with battery (CAD estimate, buildable rebuild)
I_YAW = 0.0093          # kg m^2 about the axle centre (scaled with the mass)
F_STALL = 4.7           # N at the tyre per wheel, PWM 255, v = 0 (N20 1:100: 0.17 N m at 12 V -> 0.154 at 10.9 V / 33 mm)
F_C_NOM = F_STALL * PWM_DEADBAND / 255.0       # N, Coulomb friction = the 12-count dead band
B_EMF = (F_STALL - F_C_NOM) / VMAX              # N s/m, back-EMF damping -> 1.15 m/s at PWM 255
V_EPS = 0.0005          # m/s, Coulomb friction regularisation
GATE_PUSH_N = 3.0       # N, resistance of the latched gate panel while the robot shoves it
SENSOR_X = 0.085      # kept at 85 in the buildable rebuild: at 65 the array sits inside a 150 mm clone sticker while turning
QTR_PITCH = 0.009525
US_X = 0.085
PIVOT_X, PIVOT_Z, ARM_L = 0.050, 0.085, 0.180
ARM_RATE = 300.0        # deg/s physical servo speed (MG996R ~0.17 s / 60 deg)
GRIP_RATE = 400.0       # mm/s pad gap
# chassis footprint in the robot frame (x0, y0, x1, y1): lower deck and the wheel band
# buildable rebuild (axle 20 mm further forward under the chassis): decks x -100..80, HC-SR04 face at 85, and a PETG
# bumper (face x 91, y +-40, z 5..18) in front of the QTR array, which stays at 85 (it pushes the gate panel)
BODY_PARTS = ((-0.100, -0.065, 0.080, 0.065), (-0.033, -0.088, 0.033, 0.088), (0.070, -0.025, 0.085, 0.025),
              (0.075, -0.040, 0.091, 0.040))
ATTACH_TOL = 0.025


def rect_from_center(cx, cy, sx, sy):
    return (cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2)


def ray_rect(ox, oy, dx, dy, r):
    """Distance along unit ray (dx,dy) from (ox,oy) to axis-aligned rect r, or None."""
    tmin, tmax = -1e9, 1e9
    for o, d, lo, hi in ((ox, dx, r[0], r[2]), (oy, dy, r[1], r[3])):
        if abs(d) < 1e-12:
            if o < lo or o > hi:
                return None
        else:
            t1, t2 = (lo - o) / d, (hi - o) / d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin, tmax = max(tmin, t1), min(tmax, t2)
    if tmax < max(tmin, 0.0):
        return None
    return max(tmin, 0.0)


def seg_seg(p1, p2, q1, q2):
    """True if segments p1p2 and q1q2 intersect."""
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2 = orient(q1, q2, p1), orient(q1, q2, p2)
    d3, d4 = orient(p1, p2, q1), orient(p1, p2, q2)
    return (d1 * d2 <= 0) and (d3 * d4 <= 0)


def point_in_poly(pt, poly):
    inside = False
    n = len(poly)
    for k in range(n):
        (x1, y1), (x2, y2) = poly[k], poly[(k + 1) % n]
        if (y1 > pt[1]) != (y2 > pt[1]):
            if pt[0] < x1 + (pt[1] - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
    return inside


def ray_seg(ox, oy, dx, dy, a, b):
    """Distance along unit ray to segment ab, or None."""
    ex, ey = b[0] - a[0], b[1] - a[1]
    den = dx * ey - dy * ex
    if abs(den) < 1e-12:
        return None
    t = ((a[0] - ox) * ey - (a[1] - oy) * ex) / den
    u = ((a[0] - ox) * dy - (a[1] - oy) * dx) / den
    return t if t >= 0 and 0 <= u <= 1 else None


def rects_overlap(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


class Obj:
    def __init__(self, name, x, y, sx, sy, h):
        self.name, self.x, self.y, self.sx, self.sy, self.h = name, x, y, sx, sy, h
        self.yaw = 0.0          # world yaw of the object's local x axis
        self.state = "floor"    # floor | held | handed | manual | pit | on_gate
        self.rel = None         # (yaw offset) while held

    def rect(self):
        c, s = abs(math.cos(self.yaw)), abs(math.sin(self.yaw))
        ex = c * self.sx + s * self.sy
        ey = s * self.sx + c * self.sy
        return rect_from_center(self.x, self.y, ex, ey)


class Gate:
    """Lane gate: panel of length GATE_LEN pivoting about its centre GATE_HINGE. Angle 0 = closed (east-west),
    positive = CCW (east half swings north)."""

    def __init__(self):
        self.hinge = A.GATE_HINGE
        self.ang = 0.0
        self.open = False
        self.t_open = None
        self.contacts = []      # (t, robot state) while the robot touches the panel

    def ends(self, ang=None):
        a = math.radians(self.ang if ang is None else ang)
        h = A.GATE_LEN / 2
        cx, cy = self.hinge
        return (cx - h * math.cos(a), cy - h * math.sin(a)), (cx + h * math.cos(a), cy + h * math.sin(a))


class World:
    def __init__(self, box=A.BOX_DEFAULT, pit_state="open", fill_delay=20.0, encoders=True,
                 wheel_scale=(1.0, 1.0), with_box=True, with_gate=True, noise=0.0, seed=1,
                 with_clone_b=None, pickup_delay=4.0, deadband=PWM_DEADBAND, range_sensor="us",
                 wheel_drag=(0.0, 0.0), mass=M_ROBOT):
        self.t = 0.0
        self.wheel_drag = wheel_drag  # extra Coulomb friction per wheel (N): dragging bearing / tyre rub
        self.mass = mass
        self.v = self.w = 0.0       # forward speed (m/s), yaw rate (rad/s)
        self.gate_load = False
        self.deadband = deadband
        self.range_sensor = range_sensor
        self.x, self.y = A.AUTO_START
        self.th = A.AUTO_START_HEADING
        self.vl = self.vr = 0.0
        self.wheel_scale = wheel_scale
        self.noise = noise          # 0 = ideal; 1 = QTR sigma 40, US sigma 3 mm + 3 % dropouts
        self.rng = random.Random(seed)
        self.encoders = encoders
        self.enc = [0.0, 0.0]
        self.arm = 90.0
        self.grip = 110.0
        self.arm_cmd = 90.0
        self.grip_cmd = 110.0
        self.pit_state = pit_state
        self.fill_delay = fill_delay
        self.t_lane = None          # handover time (clone A landed behind the gate)
        self.t_pickup = None
        self.pickup_delay = pickup_delay
        self.handover_xy = None
        self.t_filled = None
        self.events = []
        self.collisions = []
        self.fell_in_pit = False
        self.held = None
        self.robot_state = ""
        bx, by = A.junction_xy(*box)
        self.box = Obj("cloneA", bx, by, A.BOX_SIZE, A.BOX_SIZE, A.BOX_SIZE) if with_box else None
        with_clone_b = with_box if with_clone_b is None else with_clone_b
        cx, cy = A.junction_xy(*A.CLONE_B)
        self.clone_b = Obj("cloneB", cx, cy, A.BOX_SIZE, A.BOX_SIZE, A.BOX_SIZE) if with_clone_b else None
        self.gate = Gate() if with_gate else None
        self.target = (A.TARGET["x"][0], A.TARGET["y"][0], A.TARGET["x"][1], A.TARGET["y"][1])
        gy = A.GATE_HINGE[1]
        self.lane_fence = (A.LANE_FENCE[0], gy - A.WALL_T / 2, A.LANE_FENCE[1], gy + A.WALL_T / 2)
        self.sensor_offsets = [(SENSOR_X, (k - 3.5) * QTR_PITCH) for k in range(8)]

    # ---------------------------------------------------------------- helpers
    def to_world(self, px, py):
        c, s = math.cos(self.th), math.sin(self.th)
        return self.x + c * px - s * py, self.y + s * px + c * py

    def grip_center(self):
        a = math.radians(self.arm)
        gx = PIVOT_X + ARM_L * math.cos(a)
        gz = PIVOT_Z + ARM_L * math.sin(a)
        wx, wy = self.to_world(gx, 0.0)
        return wx, wy, gz

    def objects(self):
        return [o for o in (self.box, self.clone_b) if o is not None]

    def body_polys(self):
        out = []
        for b in BODY_PARTS:
            out.append([self.to_world(px, py) for px, py in ((b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3]))])
        return out

    def body_hits(self, r):
        """Separating-axis test of the oriented chassis parts against an axis-aligned rect."""
        rp = [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]
        c, s = math.cos(self.th), math.sin(self.th)
        for poly in self.body_polys():
            sep = False
            for ax in ((1.0, 0.0), (0.0, 1.0), (c, s), (-s, c)):
                p1 = [px * ax[0] + py * ax[1] for px, py in poly]
                p2 = [px * ax[0] + py * ax[1] for px, py in rp]
                if max(p1) <= min(p2) or max(p2) <= min(p1):
                    sep = True
                    break
            if not sep:
                return True
        return False

    def log(self, what, **kw):
        self.events.append(dict(t=round(self.t, 2), what=what, **kw))

    # ---------------------------------------------------------------- sensors
    def qtr(self):
        out = []
        for px, py in self.sensor_offsets:
            wx, wy = self.to_world(px, py)
            v = A.qtr_reading(wx, wy, self.pit_state)
            if self.noise:
                v = int(max(0, min(1000, v + self.rng.gauss(0.0, 40.0 * self.noise))))
            out.append(v)
        return out

    def ultrasonic_mm(self):
        """Range reading fed to AutoInputs.us_mm (mm from the HC-SR04 face, -1 = no echo)."""
        d = self._hcsr04_mm()
        if self.range_sensor != "fused":
            return d
        # auto_bot.ino rangeFused(): Sharp GP2Y0A41SK0F (4..30 cm, mounted under the HC-SR04, same face plane)
        # wins below 250 mm; it cannot see closer than 40 mm (clamped, the HAL never reports < 40 from it)
        if 0 < d < 250.0:
            s = max(40.0, d)
            if self.noise:
                s *= 1.0 + self.rng.gauss(0.0, 0.02 * self.noise)
            return s
        return d

    def _hcsr04_mm(self):
        ox, oy = self.to_world(US_X, 0.0)
        rects = [self.target, self.lane_fence]
        for o in self.objects():
            if o.state == "floor":
                rects.append(o.rect())
        best = None
        for da in (-0.13, 0.0, 0.13):
            dx, dy = math.cos(self.th + da), math.sin(self.th + da)
            for r in rects:
                d = ray_rect(ox, oy, dx, dy, r)
                if d is not None and (best is None or d < best):
                    best = d
            if self.gate is not None:
                d = ray_seg(ox, oy, dx, dy, *self.gate.ends())
                if d is not None and (best is None or d < best):
                    best = d
        if best is None or best > 4.0:
            return -1.0
        if self.noise:
            if self.rng.random() < 0.03 * self.noise:
                return -1.0
            return max(2.0, best * 1000.0 + self.rng.gauss(0.0, 3.0 * self.noise))
        return best * 1000.0

    def encoder_ticks(self):
        if not self.encoders:
            return 0, 0
        return int(self.enc[0]), int(self.enc[1])

    # ---------------------------------------------------------------- dynamics
    def motor_speed(self, pwm):
        """Unloaded steady-state wheel surface speed (m/s) for a PWM command (the firmware's open-loop model)."""
        a = min(255.0, abs(float(pwm)))
        if a <= self.deadband:
            return 0.0
        v = (a - self.deadband) / (255.0 - self.deadband) * VMAX
        return v if pwm > 0 else -v

    def step(self, pwm_l, pwm_r, arm_cmd, grip_cmd, dt=0.01):
        n = 2
        h = dt / n
        a = TRACK / 2
        fc0 = F_STALL * self.deadband / 255.0
        d = [F_STALL * max(-1.0, min(1.0, pwm / 255.0)) * sc for pwm, sc in ((pwm_l, self.wheel_scale[0]),
                                                                              (pwm_r, self.wheel_scale[1]))]
        m = self.mass + (A.BOX_MASS if self.held is not None else 0.0)
        k_enc = TICKS_PER_REV / (math.pi * WHEEL_D)
        for _ in range(n):
            vw = (self.v - a * self.w, self.v + a * self.w)
            # per-wheel damping: back-EMF + regularised Coulomb friction (implicit)
            c = [B_EMF + (fc0 + self.wheel_drag[k]) / max(abs(vw[k]), V_EPS) for k in range(2)]
            cg = GATE_PUSH_N / max(abs(self.v), V_EPS) if self.gate_load else 0.0
            # (m/h + cl + cr + cg) v' + a (cr - cl) w' = m v/h + dl + dr
            # a (cr - cl) v' + (I/h + a^2 (cl + cr)) w' = I w/h + a (dr - dl)
            a11 = m / h + c[0] + c[1] + cg
            a12 = a * (c[1] - c[0])
            a22 = I_YAW / h + a * a * (c[0] + c[1])
            b1 = m * self.v / h + d[0] + d[1]
            b2 = I_YAW * self.w / h + a * (d[1] - d[0])
            det = a11 * a22 - a12 * a12
            v1 = (b1 * a22 - a12 * b2) / det
            w1 = (a11 * b2 - a12 * b1) / det
            dl, dr = (v1 - a * w1) * h, (v1 + a * w1) * h
            self.v, self.w = v1, w1
            self.vl, self.vr = v1 - a * w1, v1 + a * w1
            ds, dth = 0.5 * (dl + dr), (dr - dl) / TRACK
            self.x += ds * math.cos(self.th + dth / 2)
            self.y += ds * math.sin(self.th + dth / 2)
            self.th += dth
            self.enc[0] += dl * k_enc
            self.enc[1] += dr * k_enc
        self.t += dt
        # servos
        self.arm_cmd, self.grip_cmd = arm_cmd, grip_cmd
        da = ARM_RATE * dt
        self.arm += max(-da, min(da, arm_cmd - self.arm))
        dg = GRIP_RATE * dt
        self.grip += max(-dg, min(dg, grip_cmd - self.grip))
        self._gripper_logic()
        self._gate_logic()
        self._manual_bot()
        self._check_collisions()

    def _gripper_logic(self):
        gx, gy, gz = self.grip_center()
        if self.held is None and self.grip <= 122.0:
            for o in self.objects():
                if o.state != "floor":
                    continue
                d = math.hypot(o.x - gx, o.y - gy)
                if d <= ATTACH_TOL and gz < o.h:
                    self.held = o
                    o.state = "held"
                    o.rel = o.yaw - self.th
                    self.log("grab", obj=o.name, err_mm=round(d * 1000, 1))
                    break
                elif d <= 0.10 and self.grip <= 115.0 and gz < o.h and not getattr(o, "_miss_logged", False):
                    o._miss_logged = True
                    self.log("grab_miss", obj=o.name, err_mm=round(d * 1000, 1))
        if self.held is not None:
            o = self.held
            o.x, o.y = gx, gy
            o.yaw = self.th + o.rel
            if self.grip >= 128.0:
                self._release(o, gz)

    def _release(self, o, gz):
        self.held = None
        bottom = gz - o.h / 2
        r = o.rect()
        if o.name == "cloneA" and self.t_lane is None and r[2] < A.GRID_BOARD[0]:
            o.state = "floor"                    # beside the grid, in front of the manual bot
            o.drop_height = round(max(0.0, bottom), 3)
            self.t_lane = self.t
            self.handover_xy = (round(o.x, 3), round(o.y, 3))
            self.log("handover", x=round(o.x, 3), y=round(o.y, 3), bottom=round(bottom, 3))
            return
        if o.name == "cloneA" and self.gate is not None and not self.gate.open:
            gy, ht = A.GATE_HINGE[1], A.GATE_T / 2
            panel = (A.GATE_HINGE[0] - A.GATE_LEN / 2, gy - ht, A.GATE_HINGE[0] + A.GATE_LEN / 2, gy + ht)
            if rects_overlap(r, panel) or (bottom <= A.GATE_H and r[1] < gy + ht < r[3]):
                o.state = "on_gate"
                self.log("box_on_gate", x=round(o.x, 3), y=round(o.y, 3))
                return
            if r[1] > gy + ht and abs(o.x - A.GATE_HINGE[0]) < A.GATE_LEN / 2 + 0.1:
                o.state = "handed"
                self.t_lane = self.t
                self.handover_xy = (round(o.x, 3), round(o.y, 3))
                self.log("handover", x=round(o.x, 3), y=round(o.y, 3), bottom=round(bottom, 3))
                return
        o.state = "floor"
        o.drop_height = round(max(0.0, bottom), 3)
        self.log("release", obj=o.name, x=round(o.x, 3), y=round(o.y, 3), drop_h=o.drop_height)

    def _gate_hits(self, ang):
        a, b = self.gate.ends(ang)
        for poly in self.body_polys():
            if point_in_poly(a, poly) or point_in_poly(b, poly):
                return True
            for k in range(4):
                if seg_seg(a, b, poly[k], poly[(k + 1) % 4]):
                    return True
        return False

    def _gate_logic(self):
        g = self.gate
        self.gate_load = False
        if g is None or g.open:
            return
        if not self._gate_hits(g.ang):
            return
        self.gate_load = True       # the latch resists: load on the drive next step
        g.contacts.append((round(self.t, 2), self.robot_state))
        # the robot pushes the panel away from itself: robot south of the panel pushing its east half
        # (r > 0) turns it CCW (+), on the west half CW; mirrored for a robot north of the panel
        ca, sa = math.cos(math.radians(g.ang)), math.sin(math.radians(g.ang))
        rx, ry = self.x - g.hinge[0], self.y - g.hinge[1]
        r_along = rx * ca + ry * sa
        south = (-rx * sa + ry * ca) < 0
        side = (1.0 if r_along > 0 else -1.0) * (1.0 if south else -1.0)
        ang = g.ang
        while self._gate_hits(ang) and abs(ang) <= A.GATE_LATCH_DEG:
            ang += 0.1 * side
        g.ang = ang
        if abs(g.ang) > A.GATE_LATCH_DEG:
            g.ang = math.copysign(abs(A.GATE_OPEN_DEG), g.ang)  # latch released: swings fully open
            g.open = True
            g.t_open = self.t
            self.log("gate_open", by="AUTO", state=self.robot_state)

    def _manual_bot(self):
        if self.t_lane is not None and self.t_pickup is None and self.t >= self.t_lane + self.pickup_delay:
            self.t_pickup = self.t
            self.box.state = "manual"          # lifted away, out of the gate's swing
            self.box.x, self.box.y = -0.48, self.box.y
            self.log("manual_pickup")
        gate_ok = self.gate is None or self.gate.open
        if (self.t_pickup is not None and gate_ok and self.t_filled is None and
                self.t >= max(self.t_pickup, self.gate.t_open if self.gate else 0.0) + self.fill_delay):
            self.t_filled = self.t
            self.pit_state = "filled"
            if self.box is not None:
                self.box.state = "pit"
                self.box.x, self.box.y = A.junction_xy(*A.PIT_JUNCTION)
            self.log("pit_filled")

    def _check_collisions(self):
        for name, r in (("lane_fence", self.lane_fence), ("target", self.target)):
            if self.body_hits(r):
                self._collide(name)
        for o in self.objects():
            if o.state == "floor" and self.body_hits(o.rect()):
                self._collide(o.name)
        if self.pit_state == "open":
            pr = A.pit_rect()
            for px, py in ((0.0, TRACK / 2), (0.0, -TRACK / 2), (-0.085, 0.0)):
                wx, wy = self.to_world(px, py)
                if pr[0] <= wx <= pr[2] and pr[1] <= wy <= pr[3]:
                    if not self.fell_in_pit:
                        self.log("fell_in_pit")
                    self.fell_in_pit = True

    def _collide(self, name):
        if not self.collisions or self.collisions[-1][0] != name or self.t - self.collisions[-1][1] > 1.0:
            self.collisions.append((name, round(self.t, 2)))
