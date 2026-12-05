"""Isaac Sim 6 (PhysX) model of the TRACKED bot on the rough-terrain course (plain USD + UsdPhysics).

Run inside Isaac Sim's python (needs pxr): see run_tracked.py.

Collisions (2026-12-05: everything the camera shows has real contact):
  * chassis: the convex pieces in manifest sim_hints.chassis_colliders_mm (every plate as a box or a convex prism of
    its outline, motors + clamps, idler bolts, wing boards, Mega + USB jack, MG90S + shoulder gear, sonar, roof with
    its switch / button bodies). `sim/tracked/contact_check.py --cover` checks that they enclose every CAD vertex
    (to 2 mm: fastener heads).
  * gripper: arm, head, SG90, racks, carriages and pads (sim_hints.gripper_colliders_arm_frame_mm) at the STOW pose
    the firmware holds in AUTO, rigidly on the chassis body.
  * track modules: per side seven driven wheels whose collision cylinders have the Pololu track's OUTER radius
    (19.5 mm), evenly spaced from the drive sprocket to the idler (x -42.5 .. +42.5, on the axle line z 19.5 mm). Their
    union is the track loop (a stadium) to within 0.8 mm (the sagitta between neighbouring circles), sprockets
    included, so the track meets steps, bumps and rocks with its real outline. The belt is modelled by hard 1:1
    mimic joints (PhysxMimicJointAPI): the other six wheels turn exactly with the drive sprocket, which alone carries
    the track's DC-motor model (N20 100:1 at 11.1 V: velocity drive, damping = back-EMF, force limit = stall), so
    the full motor force reaches whichever wheel touches (as the belt does). Not modelled: belt stretch / tension.
  * terrain: ground, walls, speed bumps (half cylinders), ramp (convex prisms), crates are static colliders; the
    rubble stones are DYNAMIC rigid boxes (2.0 g/cm3) that the tracks push, climb and tip.
  * contact offset 2 mm, rest offset 0 on the robot and the stones (small parts: the default offsets would hold
    them visibly apart or let them sink).
"""
from __future__ import annotations

import json
import math
import os
import sys

from pxr import Gf, UsdGeom, UsdLux, UsdPhysics, PhysxSchema

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.dirname(HERE)
REPO = os.path.dirname(SIM)
sys.path.insert(0, SIM)
sys.path.insert(0, HERE)
import usdkit as K  # noqa: E402
import terrain_spec as T  # noqa: E402

MAN = json.load(open(os.path.join(REPO, "cad", "tracked_bot", "manifest.json")))
TR = MAN["track"]
R_OUT = TR["outer_radius_mm"] / 1000.0               # 0.0195
YC = TR["track_centre_y_mm"] / 1000.0
BELT_W = TR["track_width_mm"] / 1000.0
# DC gearmotor per track at the track (N20 100:1 at 11.1 V via the TB6612FNG): same numbers as plant2d.py
F_STALL = 8.7                                        # N
F_C = F_STALL * 25 / 255                             # dead band
VMAX = 0.577                                         # m/s no load at PWM 255
B_EMF = (F_STALL - F_C) / VMAX                       # N s/m
N_WHEELS = 7
BELT_MU = 1.1                                        # static friction of the track (dynamic 0.1 lower)
WHEEL_LIM_DEG = 1.0e7                                 # mimic joints need a limited revolute: ~28000 turns


def wheel_layout(side):
    """[(name, x, z)] in metres for side +1 (left) / -1 (right)."""
    s = 1 if side > 0 else -1
    t = "l" if s > 0 else "r"
    xs = TR["drive_x_mm"][t] / 1000.0
    xi = TR["idler_x_mm"][t] / 1000.0
    z = TR["axle_z_mm"] / 1000.0
    out = [(f"sprocket_{t}", xs, z)]
    for k in range(1, N_WHEELS - 1):
        out.append((f"mid_{t}{k}", xs + (xi - xs) * k / (N_WHEELS - 1), z))
    return out + [(f"idler_{t}", xi, z)]


ROCK_ROOT = "/World/Course/Rock"
ROCK_DENSITY = 2000.0                                # kg/m3 (broken stone / concrete chips)


def tight(prim, contact=0.002, rest=0.0):
    api = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    api.CreateContactOffsetAttr(contact)
    api.CreateRestOffsetAttr(rest)


def prism_mesh(c):
    """Convex prism collider (manifest kind 'prism', mm) -> (points m, triangle faces)."""
    a0, a1 = (v / 1000.0 for v in c["range"])
    poly = [(u / 1000.0, v / 1000.0) for u, v in c["poly"]]
    pts = []
    for a in (a0, a1):
        for u, v in poly:
            pts.append((a, u, v) if c["axis"] == "x" else (u, a, v))
    n = len(poly)
    faces = [(0, i, i + 1) for i in range(1, n - 1)] + [(n, n + i + 1, n + i) for i in range(1, n - 1)]
    for i in range(n):
        j = (i + 1) % n
        faces += [(i, j, n + j), (i, n + j, n + i)]
    return pts, faces


# ======================================================================= terrain
def build_course(stage):
    K.xform(stage, "/World/Course")
    ground_pm = K.physics_material(stage, "GroundPM", 0.9, 0.8)
    rock_pm = K.physics_material(stage, "RockPM", 0.8, 0.7)
    x0, y0, x1, y1 = T.ARENA
    floor = K.material(stage, "Concrete", (0.55, 0.55, 0.52), roughness=0.95)
    g = K.box(stage, "/World/Course/Ground", (x1 - x0 + 1.0, y1 - y0 + 1.0, 0.1), ((x0 + x1) / 2, (y0 + y1) / 2, -0.05),
              mat=floor)
    K.bind_physics_material(g, ground_pm)
    # grid lines (visual) every 0.5 m
    line = K.material(stage, "GridLine", (0.42, 0.42, 0.40), roughness=0.95)
    k = 0
    xx = math.ceil(x0 * 2) / 2
    while xx <= x1:
        K.box(stage, f"/World/Course/GridX{k}", (0.004, y1 - y0, 0.0004), (xx, (y0 + y1) / 2, 0.0002), mat=line, collide=False)
        xx += 0.5
        k += 1
    yy = math.ceil(y0 * 2) / 2
    while yy <= y1:
        K.box(stage, f"/World/Course/GridY{k}", (x1 - x0, 0.004, 0.0004), ((x0 + x1) / 2, yy, 0.0002), mat=line, collide=False)
        yy += 0.5
        k += 1
    wood = K.material(stage, "Plywood", (0.66, 0.50, 0.32), roughness=0.8)
    for nm, size, pos in (("WallW", (T.WALL_T, y1 - y0 + 2 * T.WALL_T, T.WALL_H), (x0 - T.WALL_T / 2, 0, T.WALL_H / 2)),
                          ("WallE", (T.WALL_T, y1 - y0 + 2 * T.WALL_T, T.WALL_H), (x1 + T.WALL_T / 2, 0, T.WALL_H / 2)),
                          ("WallS", (x1 - x0, T.WALL_T, T.WALL_H), (0, y0 - T.WALL_T / 2, T.WALL_H / 2)),
                          ("WallN", (x1 - x0, T.WALL_T, T.WALL_H), (0, y1 + T.WALL_T / 2, T.WALL_H / 2))):
        K.box(stage, f"/World/Course/{nm}", size, pos, mat=wood)
    # speed bumps: half-cylinders (axis Y) sunk to their centre line
    rubber = K.material(stage, "BumpYellow", (0.85, 0.65, 0.08), roughness=0.7)
    for k, (bx, r, by0, by1) in enumerate(T.BUMPS):
        c = K.cylinder(stage, f"/World/Course/Bump{k}", r, by1 - by0, (bx, (by0 + by1) / 2, 0.0), axis="Y", mat=rubber,
                       collide=True)
        K.bind_physics_material(c, ground_pm)
    # ramp: convex prisms (up slope, plateau, down slope)
    xs, (ry0, ry1), h = T.RAMP["x"], T.RAMP["y"], T.RAMP["h"]
    ply = K.material(stage, "RampPly", (0.72, 0.58, 0.40), roughness=0.8)
    for k, (a, b, ha, hb) in enumerate(((xs[0], xs[1], 0.0, h), (xs[1], xs[2], h, h), (xs[2], xs[3], h, 0.0))):
        pts = [(a, ry0, 0), (b, ry0, 0), (b, ry1, 0), (a, ry1, 0), (a, ry0, ha), (b, ry0, hb), (b, ry1, hb), (a, ry1, ha)]
        faces = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4), (1, 2, 6), (1, 6, 5), (2, 3, 7),
                 (2, 7, 6), (3, 0, 4), (3, 4, 7)]
        m = K.mesh(stage, f"/World/Course/Ramp{k}", pts, faces, mat=ply, collide=True, approx="convexHull")
        K.bind_physics_material(m, ground_pm)
    # rubble: loose stones (dynamic rigid bodies), resting on the ground
    stone = K.material(stage, "Stone", (0.46, 0.44, 0.42), roughness=0.95)
    for k, (cx, cy, sx, sy, hh, yaw) in enumerate(T.rocks()):
        p = K.box(stage, f"{ROCK_ROOT}{k}", (sx, sy, hh), (cx, cy, hh / 2 + 0.0002), mat=stone,
                  rot_deg_z=math.degrees(yaw))
        K.bind_physics_material(p, rock_pm)
        K.rigid(p, mass=sx * sy * hh * ROCK_DENSITY)
        tight(p)
    crate = K.material(stage, "Crate", (0.60, 0.42, 0.22), roughness=0.85)
    for k, (cx, cy, sx, sy, hh, yawd) in enumerate(T.CRATES):
        K.box(stage, f"/World/Course/Crate{k}", (sx, sy, hh), (cx, cy, hh / 2), mat=crate, rot_deg_z=yawd)
    # lights
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Dome")
    dome.CreateIntensityAttr(400)
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(2500)
    sun.CreateAngleAttr(1.5)
    K.set_pose(sun.GetPrim(), (0, 0, 5), quat=K.quat_axis_angle((1, 0.4, 0), -40))


# ======================================================================= robot
def _link(stage, path, pos, mass, size, com=(0, 0, 0)):
    x = K.xform(stage, path, pos)
    p = x.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(p)
    m = UsdPhysics.MassAPI.Apply(p)
    m.CreateMassAttr(mass)
    sx, sy, sz = size
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(mass * (sy * sy + sz * sz) / 12, mass * (sx * sx + sz * sz) / 12,
                                         mass * (sx * sx + sy * sy) / 12))
    m.CreateCenterOfMassAttr(Gf.Vec3f(*com))
    return p


class _CadLoader:
    """CAD visuals from cad/tracked_bot (manifest visual_parts, link STLs in the robot frame, mm)."""

    @staticmethod
    def _load_cad(stage, robot, link, parent_path, link_origin):
        info = MAN["links"].get(link)
        if not info:
            return False
        base = os.path.join(REPO, "cad", robot)
        parts = info.get("visual_parts") or {"": {"stl": info["stl"], "color": info["color"]}}
        for grp, vp in parts.items():
            src = os.path.join(base, vp["stl"])
            if not os.path.exists(src):
                continue
            mat = K.material(stage, f"trk_{link}_{grp}" if grp else f"trk_{link}", tuple(vp["color"]), roughness=0.6 if vp.get("opacity") else 0.5,
                             opacity=vp.get("opacity"))
            pts, faces = K.read_stl(src)
            P = [(p[0] * 0.001 - link_origin[0], p[1] * 0.001 - link_origin[1], p[2] * 0.001 - link_origin[2]) for p in pts]
            K.mesh(stage, parent_path + "/CAD" + (("_" + grp) if grp else ""), P, faces, mat=mat)
        return True


def build_tracked_bot(stage, root="/World/TrackedBot", pose=T.START, use_cad=True):
    S = _CadLoader
    x, y, yaw = pose
    K.xform(stage, root, (x, y, 0.001), math.degrees(yaw))
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath(root))
    PhysxSchema.PhysxArticulationAPI.Apply(stage.GetPrimAtPath(root)).CreateEnabledSelfCollisionsAttr(False)
    total = MAN["mass_kg_total_estimate"]
    wheels_mass = 2 * N_WHEELS * 0.006
    com = [v / 1000.0 for v in MAN["com_mm_estimate"]]
    ch = _link(stage, root + "/chassis", (0, 0, 0), total - wheels_mass, (0.13, 0.13, 0.08), com)
    slick = K.physics_material(stage, "ChassisPM", 0.4, 0.35)
    for c in MAN["sim_hints"]["chassis_colliders_mm"]:
        path = root + f"/chassis/col_{c['name']}"
        if c["kind"] == "box":
            prim = K.box(stage, path, [v / 1000.0 for v in c["size"]], [v / 1000.0 for v in c["center"]], visible=False)
        else:
            pts, faces = prism_mesh(c)
            prim = K.mesh(stage, path, pts, faces, collide=True, approx="convexHull")
            UsdGeom.Imageable(prim).MakeInvisible()
        K.bind_physics_material(prim, slick)
        tight(prim)
    # gripper at STOW: arm-frame boxes turned about the pivot (the arm's +phi turns about -Y)
    piv = [v / 1000.0 for v in MAN["joints"]["arm"]["origin_mm"]]
    stow = MAN["joints"]["arm"]["poses_deg"]["stow"]
    ph = math.radians(stow)
    q_stow = K.quat_axis_angle((0, -1, 0), stow)
    for c in MAN["sim_hints"]["gripper_colliders_arm_frame_mm"]:
        a, y, n = (v / 1000.0 for v in c["center"])
        ctr = (piv[0] + a * math.cos(ph) - n * math.sin(ph), y, piv[2] + a * math.sin(ph) + n * math.cos(ph))
        prim = K.box(stage, root + f"/chassis/grip_{c['name']}", [v / 1000.0 for v in c["size"]], ctr, quat=q_stow,
                     visible=False)
        K.bind_physics_material(prim, slick)
        tight(prim)
    if use_cad:
        S._load_cad(stage, "tracked_bot", "chassis", root + "/chassis", (0, 0, 0))
        for t in ("l", "r"):   # tracks are visual only: their own xform under the chassis (no name clash)
            K.xform(stage, root + f"/chassis/belt_{t}")
            S._load_cad(stage, "tracked_bot", f"track_{t}", root + f"/chassis/belt_{t}", (0, 0, 0))
        # gripper visuals: arm + fingers at STOW, rotated about the pivot (built level in the CAD); colliders above
        piv = [v / 1000.0 for v in MAN["joints"]["arm"]["origin_mm"]]
        stow = MAN["joints"]["arm"]["poses_deg"]["stow"]
        for link in ("arm", "finger_l", "finger_r"):
            g = K.xform(stage, root + f"/chassis/{link}_vis", piv, quat=K.quat_axis_angle((0, -1, 0), stow))
            S._load_cad(stage, "tracked_bot", link, root + f"/chassis/{link}_vis", piv)
    # silicone track with its moulded tread: mu 1.1 / 1.0 against everything (combine max)
    belt_pm = K.physics_material(stage, "BeltRubber", BELT_MU, BELT_MU - 0.1, combine="max")
    for side in (1, -1):
        for name, wx, wz in wheel_layout(side):
            wp = (wx, side * YC, wz)
            w = _link(stage, root + f"/{name}", wp, 0.006, (2 * R_OUT, BELT_W, 2 * R_OUT))
            c = K.cylinder(stage, root + f"/{name}/col", R_OUT, BELT_W, axis="Y", collide=True)
            UsdGeom.Imageable(c).MakeInvisible()
            tight(c)
            K.bind_physics_material(c, belt_pm)
            if use_cad and not name.startswith("mid"):
                S._load_cad(stage, "tracked_bot", name, root + f"/{name}", wp)
            # the belt couples the wheels: only the sprocket is driven (the whole motor), the other six follow it
            # through hard 1:1 mimic constraints, so the motor's force reaches whichever wheel is in contact
            # (a bump or a stone under the front wheel gets the full track force, as on the real track)
            sprocket = name.startswith("sprocket")
            j = K.revolute(stage, root + f"/joints/{name}", root + "/chassis", root + f"/{name}", wp, axis="Y",
                           lower=-WHEEL_LIM_DEG, upper=WHEEL_LIM_DEG,
                           drive=dict(stiffness=0.0, damping=B_EMF * R_OUT ** 2 * math.pi / 180.0,
                                      max_force=F_STALL * R_OUT) if sprocket else None)
            if sprocket:
                ref = j
            else:
                m = PhysxSchema.PhysxMimicJointAPI.Apply(j, "rotY")
                m.CreateReferenceJointRel().SetTargets([ref.GetPath()])
                m.CreateReferenceJointAxisAttr("rotY")
                m.CreateGearingAttr(-1.0)          # joint + gearing * ref = 0  ->  joint = ref
                m.CreateOffsetAttr(0.0)
    return root


def setup_physics(stage, hz=240):
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    px = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    px.CreateTimeStepsPerSecondAttr(hz)
    px.CreateEnableCCDAttr(True)
    px.CreateEnableGPUDynamicsAttr(False)
    px.CreateBroadphaseTypeAttr("MBP")
    px.CreateSolverTypeAttr("PGS")     # TGS drifted in skid-steer turns (sim/test_turn.py)
    return scene


def build_all(stage, use_cad=True):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    K.xform(stage, "/World")
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    setup_physics(stage)
    build_course(stage)
    build_tracked_bot(stage, use_cad=use_cad)
