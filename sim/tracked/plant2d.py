"""Fast 2-D plant of the TRACKED bot for host tests (pure Python, no numpy).

Per track a DC gearmotor at the track:   m_t dv/dt = s*F_stall*duty - F_c*sgn(v) - b*v - F_load
  F_stall 8.7 N (N20 100:1 stall 1.75 kg.cm at 12 V -> ~0.157 N.m at 11.1 V on the 18.0 mm sprocket pitch
  radius), F_c = F_stall*25/255 (the firmware's 25-count dead band), b from the 577 mm/s no-load speed
  (305 rpm at 11.1 V x 113.3 mm). PWM 0 = TB6612 short brake (b only).
Skid steer: forward speed (v_l+v_r)/2, yaw rate (v_r-v_l)/(B*k_skid) with the true k_skid (default 1.45, the
firmware assumes 1.55), a turning-resistance force on each track while yawing, and an optional drag per track.
Encoders count track travel (2800 counts per 113.33 mm). Sonar: 3 rays (+-7.5 deg) from the mast (x = +58 mm)
against wall segments. IMU: pitch/roll injected by the test, yaw rate from the plant.
"""
from __future__ import annotations

import math

TICKS_PER_MM = 2800.0 / 113.33


class Plant:
    def __init__(self, x=0.0, y=0.0, yaw=0.0, walls=(), k_skid=1.45, mass=0.70):
        self.x, self.y, self.yaw = x, y, yaw          # mm, mm, rad
        self.v = [0.0, 0.0]                           # belt speeds mm/s
        self.pos = [0.0, 0.0]                         # belt travel mm
        self.walls = list(walls)                      # ((x0,y0),(x1,y1)) mm
        self.k_skid = k_skid
        self.m = mass / 2                             # kg per track
        self.f_stall = 8.7
        self.f_c = self.f_stall * 25 / 255
        self.b = (self.f_stall - self.f_c) / 0.577    # N per m/s
        self.scale = [1.0, 1.0]                       # motor strength per track
        self.drag = [0.0, 0.0]                        # extra resisting force per track (N)
        self.blocked = False                          # both tracks jammed (stall test)
        self.yaw_rate = 0.0
        self.collided = False

    def encoders(self):
        return int(round(self.pos[0] * TICKS_PER_MM)), int(round(self.pos[1] * TICKS_PER_MM))

    def step(self, pwm_l, pwm_r, dt=0.01, sub=10):
        h = dt / sub
        B = 110.0
        for _ in range(sub):
            yaw_rate = (self.v[1] - self.v[0]) / (B * self.k_skid)         # rad/s
            # turning resistance: skid friction opposes the differential motion of the belts
            f_turn = 0.8 if abs(self.v[1] - self.v[0]) > 5 else 0.0
            for k, pwm in enumerate((pwm_l, pwm_r)):
                v = self.v[k] / 1000.0
                if self.blocked:
                    self.v[k] = 0.0
                    continue
                f = self.scale[k] * self.f_stall * max(-1.0, min(1.0, pwm / 255.0)) - self.b * v
                diff = self.v[1] - self.v[0]
                sgn_turn = (-1 if k == 0 else 1) * (1 if diff > 0 else -1)
                f -= f_turn * sgn_turn
                resist = self.f_c + self.drag[k]
                # Coulomb friction: sticks when the remaining force cannot overcome it
                if abs(v) < 1e-4 and abs(f) <= resist:
                    self.v[k] = 0.0
                    continue
                f -= resist * (1 if (v > 0 or (v == 0 and f > 0)) else -1)
                nv = v + f / self.m * h
                if v != 0 and nv * v < 0:
                    nv = 0.0
                self.v[k] = nv * 1000.0
            vf = (self.v[0] + self.v[1]) / 2
            nx = self.x + vf * math.cos(self.yaw) * h
            ny = self.y + vf * math.sin(self.yaw) * h
            if self._hits(nx, ny):
                self.collided = True
            else:
                self.x, self.y = nx, ny
            self.yaw = (self.yaw + yaw_rate * h + math.pi) % (2 * math.pi) - math.pi
            self.yaw_rate = yaw_rate
            for k in range(2):
                self.pos[k] += self.v[k] * h

    def _hits(self, x, y, r=70.0):
        for (a, b) in self.walls:
            if _seg_dist(x, y, a, b) < r:
                return True
        return False

    def sonar(self, mast=58.0, max_mm=4000.0):
        ox = self.x + mast * math.cos(self.yaw)
        oy = self.y + mast * math.sin(self.yaw)
        best = -1.0
        for da in (-0.13, 0.0, 0.13):
            dx, dy = math.cos(self.yaw + da), math.sin(self.yaw + da)
            for (a, b) in self.walls:
                d = _ray_seg(ox, oy, dx, dy, a, b)
                if d is not None and d < max_mm and (best < 0 or d < best):
                    best = d
        return best


def _seg_dist(px, py, a, b):
    (x0, y0), (x1, y1) = a, b
    vx, vy = x1 - x0, y1 - y0
    t = max(0.0, min(1.0, ((px - x0) * vx + (py - y0) * vy) / (vx * vx + vy * vy)))
    return math.hypot(px - x0 - t * vx, py - y0 - t * vy)


def _ray_seg(ox, oy, dx, dy, a, b):
    (x0, y0), (x1, y1) = a, b
    ex, ey = x1 - x0, y1 - y0
    den = dx * ey - dy * ex
    if abs(den) < 1e-12:
        return None
    t = ((x0 - ox) * ey - (y0 - oy) * ex) / den
    u = ((x0 - ox) * dy - (y0 - oy) * dx) / den
    if t >= 0 and 0 <= u <= 1:
        return t
    return None


def run(core, plant, seconds, t0=0, imu=lambda t: (0.0, 0.0), vbat=11800, button=lambda t: 0, on_step=None):
    """Closed loop core <-> plant at 100 Hz. Returns the end time (ms)."""
    t = t0
    for _ in range(int(seconds * 100)):
        p, r = imu(t)
        out = core.step(t, plant.encoders(), plant.sonar(), p, r, math.degrees(plant.yaw_rate), vbat, 1, button(t))
        plant.step(out.pwm_l, out.pwm_r)
        if on_step:
            on_step(t, out)
        t += 10
    return t
