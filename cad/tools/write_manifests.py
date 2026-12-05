"""Write cad/arena/manifest.json (AUTO: auto_postprocess.py, MANUAL: manual_postprocess.py, TRACKED:
tracked_postprocess.py write the robot manifests from their CAD).

All numbers come from docs/SPEC.md sections 1-2 and sim/arena_spec.py.
Conventions (see cad/README.md):
  * every link STL is in the ROBOT frame (mm, +X fwd, +Y left, +Z up) at the
    HOME pose, so a link's mesh needs no offset when its joint value is 0;
  * joint "origin_mm" is in the robot frame at the home pose;
    "origin_in_parent_mm" is the same point relative to the parent joint
    frame (all joint frames are axis-aligned with the robot frame at home);
usage: python3 write_manifests.py
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)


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


# the robot manifests are written by auto_postprocess.py / manual_postprocess.py (masses / COM from the CAD)
for rel, m in (("arena/manifest.json", arena_manifest()),):
    p = os.path.join(CAD, rel)
    with open(p, "w") as f:
        json.dump(m, f, indent=2)
        f.write("\n")
    print("wrote", p)
