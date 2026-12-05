"""Runtime layer between Isaac Sim physics and the firmware cores.

* Sensor models: QTR-8RC (floor map from arena_spec + dynamic pit/box state),
  HC-SR04 (PhysX raycasts, 3-ray cone).
* Actuator models: PWM -> wheel speed with first-order lag, hobby-servo slew.
* Gripper: the head is rigid on the arm as in the CAD (the 'wrist' joint is held at 0; LEVEL_HEAD = True restores
  the old level-kept parallel-bar head); grasp = fixed joint created when the fingers close on an object that is
  centred between the pads; the joint keeps the object's pose relative to the head at that moment, so a held block
  tilts with later arm moves (the manual-bot pilot lowers to the pick angle again before releasing over the pit).
"""
from __future__ import annotations

import math

import numpy as np

import arena_spec as A
import scene as S

# buildable rebuild: both grippers are rigid on their arms (no parallel linkage), so the head tilts with the arm
LEVEL_HEAD = False


def _yaw(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def _rot(yaw, x, y):
    c, s = math.cos(yaw), math.sin(yaw)
    return c * x - s * y, s * x + c * y


class World:
    """Holds handles to the dynamic objects and evaluates the floor."""

    def __init__(self, stage):
        from isaacsim.core.experimental.prims import RigidPrim
        self.stage = stage
        self.box = RigidPrim("/World/Box")
        self.box2 = RigidPrim("/World/Box2")
        self.gate = RigidPrim("/World/GatePanel")
        self.gate_released = False
        self.ball = RigidPrim("/World/Ball")
        self.pit_covered = False
        self._box_pose = None

    def refresh(self):
        p, q = self.box.get_world_poses()
        self._box_pose = (p.numpy()[0], q.numpy()[0])

    def pose_of(self, prim):
        p, q = prim.get_world_poses()
        return p.numpy()[0], q.numpy()[0]

    def gate_angle(self):
        """Gate panel angle (deg, 0 = closed across the lane, negative = tip swung south)."""
        _, q = self.pose_of(self.gate)
        return math.degrees(_yaw(q))

    def gate_ends(self):
        """(west end, east end) of the centre-pivoted panel (names for the closed pose)."""
        p, q = self.pose_of(self.gate)
        y = _yaw(q)
        h = A.GATE_LEN / 2
        return ((p[0] - h * math.cos(y), p[1] - h * math.sin(y)), (p[0] + h * math.cos(y), p[1] + h * math.sin(y)))

    def update_gate_latch(self):
        """Spring latch: pushed past GATE_LATCH_DEG -> released -> swings open. Returns True on release."""
        import scene as S_
        if not self.gate_released and abs(self.gate_angle()) > A.GATE_LATCH_DEG:
            self.gate_released = True
            S_.set_gate(self.stage, True)
            return True
        return False

    def open_gate(self):
        """Dry run: the judges leave the gate open (the dry-run map includes (0,4)-(0,5))."""
        import scene as S_
        hx, hy = A.GATE_HINGE
        a = math.radians(A.GATE_OPEN_DEG)
        self.gate.set_world_poses(positions=np.array([[hx, hy, 0.0]]),
                                  orientations=np.array([[math.cos(a / 2), 0, 0, math.sin(a / 2)]]))
        self.gate_released = True
        S_.set_gate(self.stage, True)

    def reset_gate(self):
        import scene as S_
        hx, hy = A.GATE_HINGE
        self.gate.set_world_poses(positions=np.array([[hx, hy, 0.0]]), orientations=np.array([[1.0, 0, 0, 0]]))
        self.gate.set_velocities(linear_velocities=np.zeros((1, 3)), angular_velocities=np.zeros((1, 3)))
        self.gate_released = False
        S_.set_gate(self.stage, False)

    def box_in_pit(self):
        p, q = self._box_pose
        cx, cy = A.junction_xy(*A.PIT_JUNCTION)
        return abs(p[0] - cx) < 0.03 and abs(p[1] - cy) < 0.03 and p[2] < -A.BOX_SIZE / 2 + 0.015

    def qtr(self, x, y):
        """Calibrated QTR reading at a world point (0 white .. 1000 black)."""
        px0, py0, px1, py1 = A.pit_rect()
        if px0 <= x <= px1 and py0 <= y <= py1:
            if self.pit_covered:
                return A.qtr_reading(x, y, "covered")
            if self.box_in_pit():
                p, q = self._box_pose
                u, v = _rot(-_yaw(q), x - p[0], y - p[1])
                if abs(u) <= A.BOX_SIZE / 2 and abs(v) <= A.BOX_SIZE / 2:
                    on = abs(u) <= A.LINE_W / 2 or abs(v) <= A.LINE_W / 2
                    return 0 if on else 1000
            return 1000
        return A.qtr_reading(x, y, "covered" if self.pit_covered else "open")


class Servo:
    def __init__(self, value, rate):
        self.value, self.rate = float(value), rate

    def step(self, target, dt):
        d = max(-self.rate * dt, min(self.rate * dt, target - self.value))
        self.value += d
        return self.value


def _qconj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def _qmul(a, b):
    w0, x0, y0, z0 = a
    w1, x1, y1, z1 = b
    return np.array([w0 * w1 - x0 * x1 - y0 * y1 - z0 * z1, w0 * x1 + x0 * w1 + y0 * z1 - z0 * y1,
                     w0 * y1 - x0 * z1 + y0 * w1 + z0 * x1, w0 * z1 + x0 * y1 - y0 * x1 + z0 * w1])


def _qrot(q, v):
    """rotate vector v by unit quaternion q (w, x, y, z)"""
    return _qmul(_qmul(q, np.array([0.0, *v])), _qconj(q))[1:]


class Grasp:
    """Fixed-joint grasping. The joint keeps the object's pose relative to the head at the moment the fingers close,
    so with a head that is rigid on its arm a block picked up flat tilts by the arm's later angle change (as on the
    real robot); snapping it square to the head instead made the block jump to the head's pitch."""

    def __init__(self, stage, root, head="head", close_mm=125, tol=0.035):
        self.stage, self.root, self.head = stage, root, head
        self.close_mm, self.tol = close_mm, tol
        self.held = None
        self.joint_path = root + "/joints/grasp"

    def update(self, gap_mm, head_pose, objects, robot_yaw):
        """objects: dict name -> (RigidPrim, prim_path, half_height)."""
        from pxr import Gf, UsdPhysics
        import usdkit as K
        if self.held is None and gap_mm < self.close_mm:
            hp, hq = head_pose
            for name, (prim, path, hh) in objects.items():
                p, q = prim.get_world_poses()
                p = p.numpy()[0]
                if math.hypot(p[0] - hp[0], p[1] - hp[1]) < self.tol and (p[2] - hh - 0.01) <= hp[2] <= (p[2] + hh):
                    dz = float(p[2] - hp[2])
                    # snap: object centred between the pads and squared to the robot (what a squeezing gripper does)
                    yaw = robot_yaw
                    q_obj = np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])
                    p_obj = np.array([hp[0], hp[1], hp[2] + dz])
                    prim.set_world_poses(positions=p_obj[None, :], orientations=q_obj[None, :])
                    hq_c = _qconj(np.asarray(hq, dtype=float))          # object pose in the head frame
                    local = _qrot(hq_c, p_obj - np.asarray(hp, dtype=float))
                    rot = _qmul(hq_c, q_obj)
                    K.fixed_joint(self.stage, self.joint_path, self.root + f"/{self.head}", path,
                                  local0=tuple(local), rot0=tuple(rot))
                    self.held = name
                    return f"grasp {name}"
        elif self.held is not None and gap_mm >= self.close_mm:
            self.stage.RemovePrim(self.joint_path)
            name, self.held = self.held, None
            prim = objects[name][0] if name in objects else None
            if prim is not None:   # wake the body up (it can be left asleep when the joint disappears)
                prim.set_velocities(linear_velocities=np.array([[0.0, 0.0, -0.05]]),
                                    angular_velocities=np.zeros((1, 3)))
            return f"release {name}"
        return None


class AutoBotRT:
    P = S.AUTO
    # DC gearmotors (Olimex N20 MG-12V-1:100-DE, TB6612FNG, 3S LiPo): scene.AUTO f_stall / f_c / b_emf.
    # Real motors are never matched: the right one is 5 % weaker by default (--motor-scale); the firmware's
    # per-wheel speed PI on the encoders takes that out.
    MOTOR_SCALE = (1.0, 0.95)

    def __init__(self, stage, world, root="/World/AutoBot"):
        from isaacsim.core.experimental.prims import Articulation, RigidPrim
        self.stage, self.world, self.root = stage, world, root
        self.art = Articulation(root)
        self.head = RigidPrim(root + "/head")
        self.i_wheels = self.art.get_dof_indices(["wheel_l", "wheel_r"]).numpy()
        self.i_arm = self.art.get_dof_indices(["shoulder", "wrist"]).numpy()
        self.v = [0.0, 0.0]
        self.motor_scale = self.MOTOR_SCALE
        self.arm = Servo(90, 150.0)     # deg/s
        self.grip = Servo(140, 250.0)   # mm/s
        self.grasp = Grasp(stage, root)
        self.enc = [0.0, 0.0]
        self.fingers = [stage.GetPrimAtPath(root + "/head/finger_l"), stage.GetPrimAtPath(root + "/head/finger_r")]
        self.events = []

    def pose(self):
        p, q = self.art.get_world_poses()
        p, q = p.numpy()[0], q.numpy()[0]
        return p, _yaw(q)

    # ------------------------------------------------------------ sensors
    def sense(self):
        p, yaw = self.pose()
        line = []
        for k in range(8):
            yk = -3.5 * self.P["qtr_pitch"] + k * self.P["qtr_pitch"]
            dx, dy = _rot(yaw, self.P["qtr_x"], yk)
            line.append(self.world.qtr(p[0] + dx, p[1] + dy))
        us = self.ultrasonic(p, yaw)
        return line, us

    def ultrasonic(self, p, yaw):
        """Range fed to the core = HAL fusion of the Sharp GP2Y0A41SK0F (40..300 mm, narrow beam, face x=105,
        z=23.5 mm) and the HC-SR04 (>= 20 mm, ~15 deg cone, z=40 mm): Sharp if it reads < 250 mm, else sonar."""
        import omni.physics.core
        sq = omni.physics.core.get_physics_scene_query_interface()
        ox, oy = _rot(yaw, self.P["us"][0], 0)
        d0 = (math.cos(yaw), math.sin(yaw), 0.0)
        ret, hit = sq.raycast_closest((p[0] + ox, p[1] + oy, p[2] + 0.0235), d0, 0.30, False)
        if ret and hit.distance * 1000.0 < 250.0:
            return max(40.0, hit.distance * 1000.0)
        best = -1.0
        for da in (-0.13, 0.0, 0.13):  # HC-SR04 ~15 deg half-cone
            for dz in (0.0, 0.02):
                d = (math.cos(yaw + da), math.sin(yaw + da), 0.0)
                o = (p[0] + ox, p[1] + oy, p[2] + self.P["us"][1] + dz)
                ret, hit = sq.raycast_closest(o, d, 4.0, False)
                if ret:
                    mm = hit.distance * 1000.0
                    if mm >= 20.0 and (best < 0 or mm < best):
                        best = mm
        return best

    # ------------------------------------------------------------ actuators
    def actuate(self, pwm_l, pwm_r, arm_deg, grip_mm, dt):
        # PhysX velocity drive (stiffness 0, damping D = b r^2, limit = stall torque): tau = D (w_t - w). With the
        # no-load target w_t = (F_stall*duty - F_c) / (b r) that is the motor torque r (F_stall*duty - F_c) - b r^2 w,
        # integrated implicitly by the solver; the load (gate latch, block, caster, wheel slip) sets the speed.
        # PWM 0 = L298N fast brake: target 0, back-EMF damping only.
        P = self.P
        for k, pwm in enumerate((pwm_l, pwm_r)):
            drive = P["f_stall"] * max(-1.0, min(1.0, float(pwm) / 255.0)) * self.motor_scale[k]
            f = max(0.0, abs(drive) - P["f_c"])
            self.v[k] = math.copysign(f / P["b_emf"], drive) if f > 0 else 0.0   # no-load surface speed (m/s)
        w = np.array([[self.v[0] / P["wheel_r"], self.v[1] / P["wheel_r"]]])
        self.art.set_dof_velocity_targets(w, dof_indices=self.i_wheels)
        phi = self.arm.step(arm_deg, dt)
        q_sh = math.radians(-phi)
        self.art.set_dof_position_targets(np.array([[q_sh, -q_sh if LEVEL_HEAD else 0.0]]), dof_indices=self.i_arm)
        gap = self.grip.step(grip_mm, dt)
        self._fingers(gap)
        # encoders from measured joint velocity (360 ticks/rev)
        jv = self.art.get_dof_velocities(dof_indices=self.i_wheels).numpy()[0]
        for k in range(2):
            self.enc[k] += jv[k] * dt / (2 * math.pi) * 360.0
        p, yaw = self.pose()
        hp, hq = self.head.get_world_poses()
        objs = {"clone A": (self.world.box, "/World/Box", A.BOX_SIZE / 2),
                "clone B": (self.world.box2, "/World/Box2", A.BOX_SIZE / 2)}
        ev = self.grasp.update(gap, (hp.numpy()[0], hq.numpy()[0]), objs, yaw)
        if ev:
            self.events.append(ev)
        return gap

    def _fingers(self, gap_mm):
        import usdkit as K
        if gap_mm > (A.BOX_SIZE * 1000 - 2) and self.grasp.held is not None:
            pass
        g = max(gap_mm, 118.0 if self.grasp.held else 0.0) / 2000.0
        for prim, s in zip(self.fingers, (1, -1)):
            K.set_pose(prim, (0, s * g, 0))


class ManualBotRT:
    P = S.MANUAL
    PWM_SPEED = 0.55
    LAG = 0.05
    FLY_MAX = 10.0      # m/s muzzle speed at PWM 255

    def __init__(self, stage, world, root="/World/ManualBot"):
        from isaacsim.core.experimental.prims import Articulation, RigidPrim
        self.stage, self.world, self.root = stage, world, root
        self.art = Articulation(root)
        self.head = RigidPrim(root + "/head")
        self.i_wheels = self.art.get_dof_indices(["wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"]).numpy()
        self.i_arm = self.art.get_dof_indices(["lift", "wrist"]).numpy()
        self.v = [0.0, 0.0]
        self.lift = Servo(30, 120.0)
        self.claw = Servo(150, 250.0)
        self.fly = 0.0
        self.grasp = Grasp(stage, root, close_mm=125)
        self.fingers = [stage.GetPrimAtPath(root + "/head/finger_l"), stage.GetPrimAtPath(root + "/head/finger_r")]
        self.events = []
        self._feed_prev = 0
        self.ball_loaded = True
        self.shots = []

    def pose(self):
        p, q = self.art.get_world_poses()
        return p.numpy()[0], _yaw(q.numpy()[0])

    def head_pose(self):
        hp, hq = self.head.get_world_poses()
        return hp.numpy()[0], hq.numpy()[0]

    def actuate(self, pwm_l, pwm_r, lift_deg, claw_mm, fly_pwm, feed, dt):
        a = min(1.0, dt / self.LAG)
        for k, pwm in enumerate((pwm_l, pwm_r)):
            vc = max(-255, min(255, pwm)) / 255.0 * self.PWM_SPEED
            self.v[k] += (vc - self.v[k]) * a
        wl, wr = self.v[0] / self.P["wheel_r"], self.v[1] / self.P["wheel_r"]
        self.art.set_dof_velocity_targets(np.array([[wl, wr, wl, wr]]), dof_indices=self.i_wheels)
        psi = self.lift.step(lift_deg, dt)
        q = math.radians(-psi)
        self.art.set_dof_position_targets(np.array([[q, -q if LEVEL_HEAD else 0.0]]), dof_indices=self.i_arm)
        gap = self.claw.step(claw_mm, dt)
        import usdkit as K
        g = max(gap, 118.0 if self.grasp.held else 0.0) / 2000.0
        for prim, s in zip(self.fingers, (1, -1)):
            K.set_pose(prim, (0, s * g, 0))
        p, yaw = self.pose()
        objs = {"clone A": (self.world.box, "/World/Box", A.BOX_SIZE / 2)}
        ev = self.grasp.update(gap, self.head_pose(), objs, yaw)
        if ev:
            self.events.append(ev)
        # flywheel spin-up (first order, 0.4 s) and feeder rising edge -> launch
        self.fly += (fly_pwm / 255.0 * self.FLY_MAX - self.fly) * min(1.0, dt / 0.4)
        if feed and not self._feed_prev and self.ball_loaded:
            self.launch(p, yaw)
        self._feed_prev = feed

    def muzzle(self, p=None, yaw=None):
        if p is None:
            p, yaw = self.pose()
        mx, mz = self.P["muzzle"]
        dx, dy = _rot(yaw, mx, 0)
        pitch = math.radians(self.P["pitch"])
        d = np.array([math.cos(pitch) * math.cos(yaw), math.cos(pitch) * math.sin(yaw), math.sin(pitch)])
        return np.array([p[0] + dx, p[1] + dy, p[2] + mz]), d

    def launch(self, p, yaw):
        o, d = self.muzzle(p, yaw)
        o = o + d * 0.03
        v = d * self.fly
        self.world.ball.set_world_poses(positions=np.array([o]), orientations=np.array([[1.0, 0, 0, 0]]))
        self.world.ball.set_velocities(linear_velocities=np.array([v]), angular_velocities=np.array([[0.0, -30.0, 0.0]]))
        self.ball_loaded = False
        self.shots.append((o.tolist(), v.tolist()))
        self.events.append(f"launch {self.fly:.2f} m/s")

    def reload(self):
        """Team member hands a ball back (allowed in the 2016 run, see video 108-115 s)."""
        self.world.ball.set_world_poses(positions=np.array([[-0.6, 3.6, 0.03]]))
        self.world.ball.set_velocities(linear_velocities=np.zeros((1, 3)), angular_velocities=np.zeros((1, 3)))
        self.ball_loaded = True


def footprint_dist_to_gate(world, pose, half_len, half_w):
    """Min distance (m) between a robot's rectangular footprint and the gate panel segment."""
    (x, y, yaw) = pose
    (hx, hy), (tx, ty) = world.gate_ends()
    best = 9.0
    c, s = math.cos(yaw), math.sin(yaw)
    for a in np.linspace(-half_len, half_len, 9):
        for b in np.linspace(-half_w, half_w, 7):
            if abs(a) < half_len and abs(b) < half_w:
                continue
            px, py = x + a * c - b * s, y + a * s + b * c
            vx, vy = tx - hx, ty - hy
            t = max(0.0, min(1.0, ((px - hx) * vx + (py - hy) * vy) / (vx * vx + vy * vy)))
            best = min(best, math.hypot(px - hx - t * vx, py - hy - t * vy) - A.GATE_T / 2)
    return best


def ball_in_target(world):
    p, _ = world.pose_of(world.ball)
    T = A.TARGET
    return (T["x"][0] + T["wall_t"] < p[0] < T["x"][1] - T["wall_t"] and T["y"][0] + T["wall_t"] < p[1] < T["y"][1]
            and p[2] < T["h"])
