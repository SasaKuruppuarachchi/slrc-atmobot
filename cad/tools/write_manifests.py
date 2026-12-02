"""Write cad/<robot>/manifest.json and cad/arena/manifest.json.

All numbers come from docs/SPEC.md sections 1-2 and sim/arena_spec.py.
Conventions (see cad/README.md):
  * every link STL is in the ROBOT frame (mm, +X fwd, +Y left, +Z up) at the
    HOME pose, so a link's mesh needs no offset when its joint value is 0;
  * joint "origin_mm" is in the robot frame at the home pose;
    "origin_in_parent_mm" is the same point relative to the parent joint
    frame (all joint frames are axis-aligned with the robot frame at home);
  * revolute joints: q in rad, positive about "axis" (right-hand rule);
  * prismatic finger joints: q in mm along "axis" (which points INWARD, so
    positive q closes the gripper): pad gap = home_gap - 2 q.
usage: python3 write_manifests.py
"""
import json
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)

KHAKI = [0.76, 0.70, 0.50]
OLIVE = [0.42, 0.44, 0.25]
DARK_OLIVE = [0.33, 0.37, 0.20]
BLACK = [0.08, 0.08, 0.08]
BLUE = [0.12, 0.35, 0.84]
RED = [0.78, 0.10, 0.10]
CARBON = [0.09, 0.09, 0.10]
# colour groups of the AUTO bot (same as tools/build_auto_bot.py)
AUTO_GROUPS = {"carbon": [0.09, 0.09, 0.10], "brass": [0.71, 0.57, 0.26], "blue": [0.12, 0.43, 0.78],
               "pcb_blue": [0.10, 0.29, 0.71], "alu": [0.75, 0.76, 0.78], "red": [0.75, 0.11, 0.12],
               "black": [0.06, 0.06, 0.06], "orange": [0.80, 0.47, 0.16], "white": [0.92, 0.92, 0.92],
               "acrylic": [0.80, 0.88, 0.92], "tyre": [0.05, 0.05, 0.05]}


def add_visual_parts(robot_dir, links):
    """visual_parts = the link split by colour group (stl/parts/<link>__<group>.stl); together they make up
    exactly the link's main STL, so render EITHER the main stl OR all of its parts."""
    pdir = os.path.join(robot_dir, "stl", "parts")
    if not os.path.isdir(pdir):
        return
    for f in sorted(os.listdir(pdir)):
        link, group = f[:-4].split("__")
        part = {"stl": f"stl/parts/{f}", "color": AUTO_GROUPS[group]}
        if group == "acrylic":
            part["opacity"] = 0.35
        links[link].setdefault("visual_parts", {})[group] = part


def sub(a, b):
    return [round(x - y, 4) for x, y in zip(a, b)]


def joint(parent, child, jtype, origin, axis, parent_origin, **extra):
    j = {"parent": parent, "child": child, "type": jtype, "origin_mm": origin, "axis": axis,
         "origin_in_parent_mm": sub(origin, parent_origin)}
    j.update(extra)
    return j


def auto_manifest():
    pivot = [70.0, 0.0, 85.0]
    grip = [70.0 + 180.0, 0.0, 85.0]
    links = {
        "chassis": {"stl": "stl/chassis.stl", "color": CARBON, "mass_kg_estimate": 0.655,
                    "step": "step/chassis.step"},
        "wheel_l": {"stl": "stl/wheel_l.stl", "color": BLACK, "mass_kg_estimate": 0.03, "step": "step/wheel_l.step"},
        "wheel_r": {"stl": "stl/wheel_r.stl", "color": BLACK, "mass_kg_estimate": 0.03, "step": "step/wheel_r.step"},
        "arm": {"stl": "stl/arm.stl", "color": CARBON, "mass_kg_estimate": 0.105, "step": "step/arm.step"},
        "finger_l": {"stl": "stl/finger_l.stl", "color": CARBON, "mass_kg_estimate": 0.015,
                     "step": "step/finger_l.step"},
        "finger_r": {"stl": "stl/finger_r.stl", "color": CARBON, "mass_kg_estimate": 0.015,
                     "step": "step/finger_r.step"},
    }
    add_visual_parts(os.path.join(CAD, "auto_bot"), links)
    zero = [0.0, 0.0, 0.0]
    joints = {
        "wheel_l_joint": joint("chassis", "wheel_l", "revolute", [0.0, 75.0, 33.0], [0, 1, 0], zero,
                               note="continuous; +q rolls the robot forward (+X)", wheel_radius_mm=33.0),
        "wheel_r_joint": joint("chassis", "wheel_r", "revolute", [0.0, -75.0, 33.0], [0, 1, 0], zero,
                               note="continuous; +q rolls the robot forward (+X)", wheel_radius_mm=33.0),
        "shoulder": joint("chassis", "arm", "revolute", pivot, [0, -1, 0], zero,
                          home_deg=0.0, limit_deg=[-10.0, 95.0],
                          note="q = phi (elevation from +X). Presets GRIP=-8, CARRY=60, DROP=40, STOW=90 deg; "
                               "grip centre = pivot + 180*(cos phi, 0, sin phi)"),
        "finger_l_joint": joint("arm", "finger_l", "prismatic", grip, [0, -1, 0], pivot,
                                home_gap_mm=140.0, limit_mm=[0.0, 70.0],
                                note="q = (140 - gap)/2 mm; OPEN gap 140 -> q=0, CLOSED gap 110 -> q=15"),
        "finger_r_joint": joint("arm", "finger_r", "prismatic", grip, [0, 1, 0], pivot,
                                home_gap_mm=140.0, limit_mm=[0.0, 70.0],
                                mimic={"joint": "finger_l_joint", "multiplier": 1.0, "offset": 0.0},
                                note="q = (140 - gap)/2 mm"),
    }
    return {
        "robot": "AUTO (SLRC 2016 Avengers, 2WD grid follower)",
        "units": "mm",
        "frame": "robot frame per docs/SPEC.md s.1: origin on the ground midway between the drive-wheel "
                 "contact points, +X forward, +Y left, +Z up",
        "home_pose": {"shoulder_phi_deg": 0.0, "gripper_gap_mm": 140.0},
        "mesh_convention": "every STL is in the robot frame at the home pose (no per-link offset); "
                           "in a URDF set each child link's visual/collision origin to -(joint origin_mm)",
        "links": links,
        "joints": joints,
        "sensors_mm": {
            "qtr8rc": {"sensor_face_z": 5.0, "x": 85.0, "pitch_y": 9.525,
                       "y_index0_rightmost": -33.3375, "y_index7_leftmost": 33.3375},
            "hc_sr04": {"front_face_x": 105.0, "z": 40.0, "y_transducers": [13.0, -13.0], "facing": [1, 0, 0]},
            "caster_balls": [
                {"center": [-65.0, 45.0, 12.7], "radius": 12.7},
                {"center": [-65.0, -45.0, 12.7], "radius": 12.7}],
            "caster_note": "two 1 inch (Ø25.4) ball casters at the rear corners, balls touch z=0 (the 2016 robot "
                           "used smaller metal casters; the sim needs 1 inch)",
            "sharp_gp2y0a41": {"front_face_x": 105.0, "body_center": [98.25, 0.0, 23.5],
                               "body_size": [13.5, 29.5, 13.0], "beam_origin": [105.0, 0.0, 23.5],
                               "facing": [1, 0, 0], "range_mm": [40, 300],
                               "note": "mounted directly below the HC-SR04, in a notch of the lower deck front edge"},
            "front_skid": {"center": [70.0, 0.0, 13.0], "radius": 10.0, "lowest_point": [70.0, 0.0, 3.0],
                           "shape": "hemisphere, flat face up at z=13", "material": "PTFE",
                           "note": "3 mm above the floor; only touches when the robot pitches forward"},
        },
        "shoulder_drive": {"servo_shaft_mm": [40.0, 0.0, 85.0], "servo_gear_pitch_radius": 12.0,
                           "arm_sector_pitch_radius": 18.0, "ratio_servo_per_arm": 1.5,
                           "note": "MG996R drives a spur gear meshing a sector on the arm; the shoulder joint "
                                   "(q = phi) is unchanged"},
        "glb_preview": "auto_bot.glb (whole assembly, per-body colours; glTF convention: metres, Y up)",
        "native": "auto_bot.sc (SolidCraft 0.44.1)",
        "step_assembly": "step/auto_bot.step",
    }


def manual_manifest():
    pivot = [130.0, 0.0, 100.0]
    grip = [130.0 + 120.0, 0.0, 100.0]
    zero = [0.0, 0.0, 0.0]
    links = {"chassis": {"stl": "stl/chassis.stl", "color": OLIVE, "mass_kg_estimate": 1.55,
                         "step": "step/chassis.step",
                         "note": "includes the launcher (barrel, flywheel pods + motors, breech, hopper, "
                                 "feeder servo) and both decks"}}
    wheels = {"fl": [80.0, 100.0], "fr": [80.0, -100.0], "rl": [-80.0, 100.0], "rr": [-80.0, -100.0]}
    joints = {}
    for w, (x, y) in wheels.items():
        links["wheel_" + w] = {"stl": f"stl/wheel_{w}.stl", "color": BLACK, "mass_kg_estimate": 0.06,
                               "step": f"step/wheel_{w}.step",
                               "visual_accents": [{"stl": f"stl/wheel_{w}_hub.stl", "color": RED}]}
        joints[f"wheel_{w}_joint"] = joint("chassis", "wheel_" + w, "revolute", [x, y, 42.5], [0, 1, 0], zero,
                                           note="continuous; +q rolls the robot forward (+X)",
                                           wheel_radius_mm=42.5)
    links["claw_arm"] = {"stl": "stl/claw_arm.stl", "color": KHAKI, "mass_kg_estimate": 0.09,
                         "step": "step/claw_arm.step"}
    links["claw_finger_l"] = {"stl": "stl/claw_finger_l.stl", "color": DARK_OLIVE, "mass_kg_estimate": 0.005,
                              "step": "step/claw_finger_l.step"}
    links["claw_finger_r"] = {"stl": "stl/claw_finger_r.stl", "color": DARK_OLIVE, "mass_kg_estimate": 0.005,
                              "step": "step/claw_finger_r.step"}
    joints["claw_lift"] = joint("chassis", "claw_arm", "revolute", pivot, [0, -1, 0], zero,
                                home_deg=0.0, limit_deg=[-30.0, 40.0],
                                note="q = psi (elevation from +X). Presets PICK=-25, CARRY=30 deg; "
                                     "grip centre = pivot + 120*(cos psi, 0, sin psi)")
    joints["claw_finger_l_joint"] = joint("claw_arm", "claw_finger_l", "prismatic", grip, [0, -1, 0], pivot,
                                          home_gap_mm=150.0, limit_mm=[0.0, 75.0],
                                          note="q = (150 - gap)/2 mm; OPEN 150 -> q=0, CLOSED 110 -> q=20")
    joints["claw_finger_r_joint"] = joint("claw_arm", "claw_finger_r", "prismatic", grip, [0, 1, 0], pivot,
                                          home_gap_mm=150.0, limit_mm=[0.0, 75.0],
                                          mimic={"joint": "claw_finger_l_joint", "multiplier": 1.0, "offset": 0.0},
                                          note="q = (150 - gap)/2 mm")
    a = math.radians(12.0)
    muzzle = [60.0, 0.0, 180.0]
    return {
        "robot": "MANUAL (SLRC 2016 Avengers, 4WD skid steer)",
        "units": "mm",
        "frame": "robot frame per docs/SPEC.md s.2: origin = chassis centre on the ground, +X forward, "
                 "+Y left, +Z up",
        "home_pose": {"claw_psi_deg": 0.0, "claw_gap_mm": 150.0},
        "mesh_convention": "every STL is in the robot frame at the home pose (no per-link offset); "
                           "in a URDF set each child link's visual/collision origin to -(joint origin_mm)",
        "links": links,
        "joints": joints,
        "launcher_mm": {
            "muzzle_center": muzzle,
            "direction": [round(math.cos(a), 6), 0.0, round(math.sin(a), 6)],
            "pitch_deg": 12.0, "bore_diameter": 46.0, "outer_diameter": 50.0, "length": 150.0,
            "breech_center": [round(60 - 150 * math.cos(a), 3), 0.0, round(180 - 150 * math.sin(a), 3)],
            "note": "spawn the ball at the muzzle centre (or inside the bore) with velocity along direction",
        },
        "glb_preview": "manual_bot.glb (whole assembly, per-body colours; glTF convention: metres, Y up)",
        "native": "manual_bot.sc (SolidCraft 0.44.1)",
        "step_assembly": "step/manual_bot.step",
    }


def arena_manifest():
    # world placement (mm) of each prop's local origin, from sim/arena_spec.py (2016 rules revision)
    P = 300.0  # PITCH
    clone_a = [2 * P, 6 * P, 0.0]       # BOX_DEFAULT (2, 6); judges may use any BOX_ZONE junction
    clone_b = [7 * P, 3 * P, 0.0]       # CLONE_B (7, 3), in front of the target hole
    jedi = [5 * P, 3 * P, 0.0]          # JEDI (5, 3)
    hinge = [-150.0, 1400.0, 0.0]       # GATE_HINGE
    cardboard = [0.69, 0.53, 0.36]
    white = [0.92, 0.92, 0.92]
    black = [0.05, 0.05, 0.05]
    return {
        "units": "mm",
        "frame": "each prop in its own local frame: origin at the bottom-centre of its footprint (gate: on the "
                 "pivot axis at floor level), Z up, axes parallel to the arena world frame of sim/arena_spec.py",
        "props": {
            "target": {"stl": "stl/target.stl", "step": "step/target.step", "color": cardboard,
                       "size": [340, 340, 340], "wall_t": 8, "open_bottom": True,
                       "hole": {"diameter": 220, "face": "-Y (south)", "center_local": [-25, -170, 200]},
                       "world_origin_mm": [2125, 1200, 0],
                       "note": "TARGET x 1955..2295, y 1030..1370, h 340 (arena_spec.py), standing ON the grid board "
                               "over junction (7,4); hole centre in the world = (hole_x 2100, y 1030, hole_z 200). "
                               "The manual bot shoots from the south: SHOOT_ZONE (2080, -420), due north up column 7 "
                               "(over clone B's sticker at (7,3) once AUTO has moved clone B)"},
            "clone_a": {"stl": "stl/clone_a.stl", "step": "step/clone_a.step", "color": white,
                        "size": [120, 120, 120], "mass_kg": 0.08, "world_origin_mm": clone_a,
                        "note": "default BOX_ZONE junction (2,6); top carries a white '+' on black (texture, not "
                                "modelled) so the grid stays continuous once it fills the pit"},
            "clone_b": {"stl": "stl/clone_b.stl", "step": "step/clone_b.step", "color": white,
                        "size": [120, 120, 120], "mass_kg": 0.08, "world_origin_mm": clone_b,
                        "note": "same geometry as clone_a; CLONE_B junction (7,3), 70 mm south of the target's south face, "
                                "blocks the line of fire until AUTO takes it to the Jedi zone"},
            "gate": {"stl": "stl/gate.stl", "step": "step/gate.step", "color": cardboard,
                     "panel": [660, 12, 120], "panel_z": [5, 125], "bore_diameter": 21, "hub_diameter": 32,
                     "mass_kg": 0.20, "world_origin_mm": hinge, "closed_yaw_deg": 0.0, "open_yaw_deg": 90.0,
                     "latch_deg": 10.0,
                     "joint": {"type": "revolute", "axis": [0, 0, 1], "origin_local_mm": [0, 0, 0],
                               "note": "swivels on gate_pole; closed = panel along X (x -480..+180 in the world); "
                                       "+yaw (CCW from above) swings the east half north"},
                     "note": "Ø32 hub sleeve added around the Ø21 bore: a bore wider than the 12 mm panel would "
                             "otherwise split the panel in two"},
            "gate_pole": {"stl": "stl/gate_pole.stl", "step": "step/gate_pole.step", "color": white,
                          "diameter": 20, "height": 500, "world_origin_mm": hinge, "fixed": True},
            "lane_fence": {"stl": "stl/lane_fence.stl", "step": "step/lane_fence.step", "color": cardboard,
                           "size": [310, 10, 120], "world_origin_mm": [-645, 1400, 0], "fixed": True,
                           "note": "LANE_FENCE x -800..-490 at y = GATE_HINGE y; 10 mm gap to the gate's west tip"},
            "ramp": {"stl": "stl/ramp.stl", "step": "step/ramp.step", "color": [0.16, 0.20, 0.65],
                     "size": [550, 400, 40], "profile": "triangle across Y: y=-200..0 up, 0..200 down, ridge along X",
                     "world_origin_mm": [-475, 2650, 0]},
            "cone": {"stl": "stl/cone.stl", "step": "step/cone.step", "color": [0.94, 0.43, 0.08],
                     "base_diameter": 80, "height": 150, "world_origin_mm": [2650, 2600, 0],
                     "note": "decorative (east margin)"},
            "clone_sticker": {"stl": "stl/clone_sticker.stl", "step": "step/clone_sticker.step",
                              "size": [150, 150, 0.6], "decal": True,
                              "parts": {"base": {"stl": "stl/clone_sticker_base.stl", "color": black,
                                                 "note": "150 mm black square with 4 square cut-outs (its 30 mm "
                                                         "centre square touches the rim only at its corners)"},
                                        "squares": {"stl": "stl/clone_sticker_squares.stl", "color": white,
                                                    "note": "four 30x30 white squares centred at (±30,0),(0,±30), "
                                                            "flush with the base"}},
                              "world_origins_mm": [clone_a, clone_b],
                              "note": "one sticker under each clone block (same junctions)"},
            "jedi_zone": {"stl": "stl/jedi_zone.stl", "step": "step/jedi_zone.step", "color": white,
                          "size": [90, 90, 0.6], "decal": True, "world_origin_mm": jedi,
                          "note": "JEDI junction (5,3), same row as clone B, 2 columns west; judges may move it"},
        },
        "decals": "clone_sticker* and jedi_zone are 0.6 mm thick visual decals lying on z=0..0.6; disable their "
                  "collision (or drop them 0.6 mm into the floor) so blocks and wheels are not lifted",
        "removed": ["wall", "pole", "wall_pole", "box (now clone_a)", "old 60x120x240 'gate' (it was clone B)"],
        "native": "arena_props.sc (props at local origins, overlapping); arena_layout_world.sc (props moved to "
                  "their world positions, one sticker under each clone; for checking only)",
    }


for rel, m in (("auto_bot/manifest.json", auto_manifest()), ("manual_bot/manifest.json", manual_manifest()),
               ("arena/manifest.json", arena_manifest())):
    p = os.path.join(CAD, rel)
    with open(p, "w") as f:
        json.dump(m, f, indent=2)
        f.write("\n")
    print("wrote", p)
