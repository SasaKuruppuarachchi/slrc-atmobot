"""CPU terrain SIL of the TRACKED bot: the firmware core on a 2.5-D rough-terrain model (numbers only, no video).

    ~/isaacsim/python.sh sim/tracked/terrain_sil.py --seconds 75            # ~4 s, log -> $TMPDIR
    (plain python with numpy - Isaac's bundled python is used for numpy only; no GPU, no Kit app)

A fast, GPU-free check of the firmware behaviour on the course (states, scans, back-offs, pitch/roll ranges). It is
NOT a contact simulation: the body rests on a heightmap under the track outline and walls/crates only block the
centre, so plates, tracks and the gripper can overlap rubble and bumps. That is why it has no renderer any more -
the demo video and the sim stills come from the Isaac PhysX run (sim/tracked/run_tracked.py, real colliders for
every plate, track module, gripper link and terrain object; frames checked by sim/tracked/contact_check.py and
encoded by sim/tracked/make_tracked_video.py). Model:
  * terrain: 4 mm heightmap of sim/tracked/terrain_spec.py (bumps, 15 deg ramp, rubble, crates, arena walls)
  * support: each step the body rests on the terrain under the tracks' real lower outline (from the CAD manifest:
    Pololu 30T track, stadium of radius 19.5 around the two sprocket axles 85 mm apart; 35 samples per track) plus
    belly plate, motor clamps, side-panel edges and the stowed gripper fingers; pitch, roll and height minimise
    the centre-of-mass height subject to "no sample below the ground" (a 3-variable LP solved on a local grid) ->
    the robot rocks over bumps, climbs the ramp, can be high-centred on rubble
  * drive: per track the same DC-gearmotor model as sim/tracked/plant2d.py (N20 100:1: stall 8.7 N at the track,
    25-count dead band, 577 mm/s no-load), loaded by gravity along the slope, rolling resistance (x3 in the
    rubble) and skid-steer turning resistance; a track off the ground spins free. Skid factor 1.45 (firmware 1.55).
  * walls and crates block motion (the tracks slip, the encoders keep counting, as on the real robot)
  * gripper: the arm / fingers follow the core's joint commands (arm_ddeg, gap_dmm); in AUTO the core keeps the
    arm at STOW (32 deg)
  * sensors: HC-SR04 = 3 rays (+-7.5 deg) ray-marched in 3-D from the mast, tilting with the body (it can see the
    ground when pitched down); MPU-6050 = pitch/roll/yaw-rate with noise; encoders = track travel x 24.7 /mm
"""
from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
import tempfile
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
REPO = os.path.dirname(SIM)
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, "cad", "tools"))
import terrain_spec as T  # noqa: E402
import tracked_cores as TC  # noqa: E402
import tracked_geom as G  # noqa: E402

MAN = json.load(open(os.path.join(REPO, "cad", "tracked_bot", "manifest.json")))
TR = MAN["track"]
RES = 0.004                       # heightmap cell (m)
DT = 0.005                        # plant step (s); core every 2 steps (10 ms)

# ============================================================== terrain heightmap
X0, Y0, X1, Y1 = T.ARENA
PAD = 0.12
GX0, GY0 = X0 - PAD, Y0 - PAD
NX, NY = int((X1 - X0 + 2 * PAD) / RES) + 1, int((Y1 - Y0 + 2 * PAD) / RES) + 1
xs_ = GX0 + np.arange(NX) * RES
ys_ = GY0 + np.arange(NY) * RES
HX, HY = np.meshgrid(xs_, ys_, indexing="ij")
HM = np.zeros((NX, NY), np.float32)
RUBBLE_MASK = np.zeros((NX, NY), bool)


def _rect_mask(cx, cy, sx, sy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    u = (HX - cx) * c + (HY - cy) * s
    v = -(HX - cx) * s + (HY - cy) * c
    return (np.abs(u) <= sx / 2) & (np.abs(v) <= sy / 2)


for bx, r, by0, by1 in T.BUMPS:
    d = np.clip(r * r - (HX - bx) ** 2, 0, None)
    HM = np.maximum(HM, np.where((HY >= by0) & (HY <= by1), np.sqrt(d), 0).astype(np.float32))
_ramp = np.vectorize(T.ramp_height)
rx = (HX >= T.RAMP["x"][0] - RES) & (HX <= T.RAMP["x"][3] + RES) & (HY >= T.RAMP["y"][0]) & (HY <= T.RAMP["y"][1])
HM[rx] = np.maximum(HM[rx], _ramp(HX[rx], HY[rx]))
for cx, cy, sx, sy, h, yaw in T.rocks():
    m = _rect_mask(cx, cy, sx, sy, yaw)
    HM[m] = np.maximum(HM[m], h)
RUBBLE_MASK = (HX >= T.RUBBLE["x"][0]) & (HX <= T.RUBBLE["x"][1]) & (HY >= T.RUBBLE["y"][0]) & (HY <= T.RUBBLE["y"][1])
TALL = np.zeros((NX, NY), bool)
for cx, cy, sx, sy, h, yawd in T.CRATES:
    m = _rect_mask(cx, cy, sx, sy, math.radians(yawd))
    HM[m] = np.maximum(HM[m], h)
    TALL |= m
walls = (HX < X0) | (HX > X1) | (HY < Y0) | (HY > Y1)
HM[walls] = T.WALL_H
TALL |= walls


def hgt(x, y):
    i = np.clip(((np.asarray(x) - GX0) / RES + 0.5).astype(int), 0, NX - 1)
    j = np.clip(((np.asarray(y) - GY0) / RES + 0.5).astype(int), 0, NY - 1)
    return HM[i, j], i, j


# ============================================================== body support points (body frame, m)
def lower_outline():
    """Lower envelope e(s) of one track (stadium: radius R_OUT about the two sprocket axles) from the manifest."""
    r = TR["outer_radius_mm"] / 1000.0
    xa = abs(TR["drive_x_mm"]["l"]) / 1000.0
    s = np.linspace(-(xa + r) + 0.0005, xa + r - 0.0005, 35)
    e = np.where(np.abs(s) <= xa, 0.0, r - np.sqrt(np.maximum(r * r - (np.abs(s) - xa) ** 2, 0.0)))
    return s, e


S_TR, E_TR = lower_outline()
YC = TR["track_centre_y_mm"] / 1000.0
PTS = []   # (s, y, e, kind) kind 0 = left track, 1 = right track, 2 = hull
for k, side in enumerate((1, -1)):
    for yy in (side * (YC - 0.006), side * (YC + 0.006)):
        for si, ei in zip(S_TR, E_TR):
            PTS.append((si, yy, ei, k))
for si in np.linspace(-0.028, 0.028, 5):            # belly plate (z 13 mm)
    for yy in (-0.045, 0.0, 0.045):
        PTS.append((si, yy, G.BELLY_Z / 1000.0, 2))
for sx in (-1, 1):                                   # motor clamps (z 12 mm), side-panel edges (z 11 mm)
    for yy in (0.028, 0.040):
        PTS.append((-sx * G.X_AX / 1000.0, sx * yy, G.CLAMP_Z[0] / 1000.0, 2))
    for si in (-0.052, -0.040, 0.040, 0.052):
        PTS.append((si, sx * 0.044, 0.011, 2))
for a in (G.PAD["a"][0], G.PAD["a"][1]):              # stowed gripper pads (bottom edge)
    px, pz = G.arm_to_world(a, G.PAD["n"][0], G.GRIP_POSES["stow"])
    for yy in (-0.032, 0.032):
        PTS.append((px / 1000.0, yy, pz / 1000.0, 2))
PTS = np.array(PTS)
PS, PY, PE, PK = PTS[:, 0], PTS[:, 1], PTS[:, 2], PTS[:, 3].astype(int)
COM = np.array(MAN["com_mm_estimate"]) / 1000.0
GRID = np.linspace(-0.05, 0.05, 15)


def support(x, y, yaw, a0, b0, span=1.0):
    """Body height z0, slopes a = tan(pitch) (nose up +), b = tan(roll) (left up +) resting on the heightmap."""
    c, s = math.cos(yaw), math.sin(yaw)
    wx = x + PS * c - PY * s
    wy = y + PS * s + PY * c
    th, _, _ = hgt(wx, wy)
    A = a0 + GRID * span
    B = b0 + GRID * span
    AA, BB = np.meshgrid(A, B, indexing="ij")
    # z0 needed so that every point is on or above the ground
    need = th[None, None, :] - PS[None, None, :] * AA[..., None] - PY[None, None, :] * BB[..., None] - PE[None, None, :]
    z0 = need.max(axis=2)
    obj = z0 + COM[0] * AA + COM[1] * BB
    i, j = np.unravel_index(np.argmin(obj), obj.shape)
    a, b, z = AA[i, j], BB[i, j], z0[i, j]
    gap = z + PS * a + PY * b + PE - th
    contact = gap < 0.002
    return z, a, b, contact


# ============================================================== plant
class Robot:
    M = MAN["mass_kg_total_estimate"]
    F_STALL, VNL = 8.7, 0.577
    F_C = 8.7 * 25 / 255
    B_EMF = (8.7 - 8.7 * 25 / 255) / 0.577
    K_SKID, B = 1.45, 2 * YC

    def __init__(self):
        self.x, self.y, self.yaw = T.START
        self.v = [0.0, 0.0]
        self.pos = [0.0, 0.0]
        self.a = self.b = 0.0
        self.z, self.a, self.b, self.contact = support(self.x, self.y, self.yaw, 0.0, 0.0, span=4)
        self.yaw_rate = 0.0
        self.blocked = 0
        self.max_pitch = self.max_roll = 0.0
        self.arm, self.gap = G.GRIP_POSES["stow"], G.GAP_HOME     # gripper joints (deg, mm) from the core

    def pitch(self):
        return math.degrees(math.atan(self.a))

    def roll(self):
        return math.degrees(math.atan(self.b))

    def step(self, pwm):
        m = self.M / 2
        side_contact = [bool(self.contact[PK == k].any()) for k in (0, 1)]
        _, i, j = hgt(np.array([self.x]), np.array([self.y]))
        rubble = bool(RUBBLE_MASK[i[0], j[0]])
        cp = 1 / math.sqrt(1 + self.a * self.a)
        sp = self.a * cp
        for k in range(2):
            v = self.v[k]
            f = self.F_STALL * max(-1.0, min(1.0, pwm[k] / 255.0)) - self.B_EMF * v
            load = self.F_C
            if side_contact[k]:
                f -= m * 9.81 * sp                                  # gravity along the slope
                load += (0.15 if rubble else 0.05) * m * 9.81 * cp  # rolling resistance
                diff = self.v[1] - self.v[0]
                if abs(diff) > 0.005:
                    f -= 0.8 * (1 if k == 1 else -1) * (1 if diff > 0 else -1)
            if abs(v) < 1e-4 and abs(f) <= load:
                self.v[k] = 0.0
                continue
            f -= load * (1 if (v > 0 or (v == 0 and f > 0)) else -1)
            nv = v + f / m * DT
            if v != 0 and nv * v < 0:
                nv = 0.0
            self.v[k] = nv
            self.pos[k] += nv * DT
        slip = 0.9 if rubble else 1.0
        if all(side_contact):
            vf = (self.v[0] + self.v[1]) / 2 * slip
            w = (self.v[1] - self.v[0]) / (self.B * self.K_SKID) * slip
        elif any(side_contact):
            k = 0 if side_contact[0] else 1
            vf = self.v[k] / 2 * slip
            w = (self.v[k] if k == 1 else -self.v[k]) / (self.B * self.K_SKID) * slip
        else:
            vf = w = 0.0
        nx = self.x + vf * math.cos(self.yaw) * DT * cp
        ny = self.y + vf * math.sin(self.yaw) * DT * cp
        nyaw = (self.yaw + w * DT + math.pi) % (2 * math.pi) - math.pi
        yaw_before = self.yaw
        now = self._hits(self.x, self.y, self.yaw)
        # contact with walls/crates: a move is allowed when it does not push further in (slides along faces)
        cands = [(nx, ny, nyaw), (nx, self.y, nyaw), (self.x, ny, nyaw)]
        cands += [(self.x + 0.002 * math.cos(a_), self.y + 0.002 * math.sin(a_), nyaw)      # the face pushes back
                  for a_ in np.linspace(0, 2 * math.pi, 8, endpoint=False)]
        cands += [(nx, ny, self.yaw), (self.x, self.y, nyaw)]
        for cx_, cy_, cyaw in cands:
            if self._hits(cx_, cy_, cyaw) <= now:
                moved = (cx_, cy_) != (nx, ny) or cyaw != nyaw
                self.x, self.y, self.yaw = cx_, cy_, cyaw
                break
        else:
            moved = True
        if moved:
            self.blocked += 1
            for kk in range(2):   # belts slip against the obstacle: traction-limited load (mu 0.9)
                self.v[kk] -= math.copysign(min(abs(self.v[kk]), 0.9 * 9.81 * DT), self.v[kk])
        self.yaw_rate = ((self.yaw - yaw_before + math.pi) % (2 * math.pi) - math.pi) / DT   # what the gyro sees
        z, a, b, contact = support(self.x, self.y, self.yaw, self.a, self.b)
        # the body cannot jump: limit the pitch/roll rate (a rocking chassis, ~60 deg/s)
        lim = math.tan(math.radians(60 * DT)) + 1e-6
        self.a += max(-lim, min(lim, a - self.a))
        self.b += max(-lim, min(lim, b - self.b))
        self.z, self.contact = z, contact
        self.max_pitch = max(self.max_pitch, abs(self.pitch()))
        self.max_roll = max(self.max_roll, abs(self.roll()))

    def _hits(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        u = np.linspace(-0.063, 0.125, 12)     # tracks at the rear, stowed gripper pads at the front
        v = np.linspace(-0.064, 0.064, 7)
        U, V = np.meshgrid(u, v)
        wx, wy = x + U * c - V * s, y + U * s + V * c
        _, i, j = hgt(wx.ravel(), wy.ravel())
        return int(TALL[i, j].sum())

    def R(self):
        """Body -> world rotation (yaw, then pitch nose-up, then roll left-up)."""
        p, r = math.atan(self.a), math.atan(self.b)
        cy, sy = math.cos(self.yaw), math.sin(self.yaw)
        Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        Ry = np.array([[math.cos(p), 0, -math.sin(p)], [0, 1, 0], [math.sin(p), 0, math.cos(p)]])
        Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
        return Rz @ Ry @ Rx

    def sonar(self):
        Rm = self.R()
        so = MAN["sensors"]["sonar_hcsr04"]["origin_mm"]
        o = np.array([self.x, self.y, self.z]) + Rm @ (np.array(so) / 1000.0)
        best = -1.0
        d_ = np.arange(0.02, 4.0, 0.004)
        for da in (-0.13, 0.0, 0.13):
            d = Rm @ np.array([math.cos(da), math.sin(da), 0.0])
            px, py, pz = o[0] + d_ * d[0], o[1] + d_ * d[1], o[2] + d_ * d[2]
            h, _, _ = hgt(px, py)
            hit = np.nonzero(pz <= h)[0]
            if len(hit):
                r = d_[hit[0]] * 1000.0
                if best < 0 or r < best:
                    best = r
        return best


# ============================================================== main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=75.0)
    ap.add_argument("--log", default=os.path.join(tempfile.gettempdir(), "tracked_terrain_sil.json"))
    args = ap.parse_args()

    TC.build()
    core = TC.TrackedCore()
    rob = Robot()
    rnd = random.Random(11)
    core.send("A")
    t = 0.0
    k = 0
    events, trail = [], []
    prev_state = None
    last_out = core.out
    rng_mm = -1.0
    wall0 = time.time()
    while t < args.seconds:
        if k % 2 == 0:
            rng_mm = rob.sonar()
            tpm = TC.TICKS_PER_REV / TC.MM_PER_REV * 1000.0      # counts per metre of track
            o = core.step(t * 1000.0, (round(rob.pos[0] * tpm), round(rob.pos[1] * tpm)), rng_mm,
                          rob.pitch() + rnd.gauss(0, 0.3), rob.roll() + rnd.gauss(0, 0.3),
                          math.degrees(rob.yaw_rate) + rnd.gauss(0, 0.4), 11800 - int(9 * t), 1, 0)
            last_out = o
            rob.arm, rob.gap = o.arm_ddeg / 10.0, o.gap_dmm / 10.0
            st = core.state_name()
            if st != prev_state:
                d = core.debug()
                events.append({"t": round(t, 2), "state": st, "x": round(rob.x, 3), "y": round(rob.y, 3),
                               "reason": TC.REASONS[d.last_reason]})
                prev_state = st
        rob.step((last_out.pwm_l, last_out.pwm_r))
        t += DT
        k += 1
        if k % 10 == 0:
            trail.append([round(t, 2), round(rob.x, 3), round(rob.y, 3), round(rob.z, 4), round(rob.pitch(), 1),
                          round(rob.roll(), 1)])
    d = core.debug()
    path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(trail, trail[1:]))
    result = dict(seconds=round(t, 1), wall_s=round(time.time() - wall0, 1), path_m=round(path, 2),
                  scans=d.scans, backups=d.backups, stalls=d.stalls, tilt_events=d.tilt_events,
                  max_pitch_deg=round(rob.max_pitch, 1), max_roll_deg=round(rob.max_roll, 1),
                  blocked_steps=rob.blocked, final=[round(rob.x, 3), round(rob.y, 3)],
                  crossed=dict(bumps=any(r[1] > T.BUMPS[1][0] + 0.05 for r in trail),
                               ramp=any(r[3] > T.RAMP["h"] - 0.005 for r in trail),
                               rubble=any(T.RUBBLE["x"][1] - 0.05 < r[1] for r in trail)))
    os.makedirs(os.path.dirname(os.path.abspath(args.log)), exist_ok=True)
    json.dump({"result": result, "events": events, "trail": trail, "firmware_log": core.log[-300:]},
              open(args.log, "w"), indent=0)
    print("RESULT", json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
