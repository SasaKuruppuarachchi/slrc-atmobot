"""Single source of truth for the AUTO bot (ATMoBOT) geometry, 2026 buildable revision.

Pure Python 3, no dependencies. Used by
  * build_auto_bot.py    -> SolidCraft batches (CAD), laser-cut DXFs, fastener counts, body list
  * auto_postprocess.py  -> print-ready STLs, manifest.json, GLB, mass / centre of mass
  * auto_fab.py          -> nested cut sheet + cut list
  * verify_auto.py / verify_cad.py -> checks against docs/SPEC.md s.1 and firmware/auto_bot/src/joints_auto.h

Robot frame (docs/SPEC.md): mm, origin on the ground midway between the drive-wheel contact points, +X forward,
+Y left, +Z up. Every number is tagged in cad/auto_bot/README.md as SPEC (interface the sim/firmware rely on),
DATUM (purchased part, to confirm on the real part) or DESIGN (chosen here).
"""
from __future__ import annotations

import math

from fablib import (Edge, Plate, arc_slot_points, gear_points, obround_loop, outline, poly_from_points,  # noqa: F401
                    polyline_loop, rack_points, rect_loop)

# ================================================================================================ SPEC interfaces
# 2026-12: the drive axle moved 20 mm forward relative to the chassis (COM fix). The robot frame keeps its origin on
# the axle, so every chassis / arm number below is the earlier one minus 20 in x (S); the wheels, motors and motor
# mounts did not move. Sharp: y -27, z 23.0. The QTR-8RC stays at x 85 (it moved 20 mm forward on the chassis:
# the 2-D SIL needs it 85 ahead of the axle to find the line next to a clone sticker) behind a PETG bumper (x 91).
S = -20.0
SPEC = dict(
    wheel_d=66.0, wheel_w=26.0, track=150.0, axle_z=33.0,
    caster_ball_d=25.4, caster_xy=(-85.0, 45.0),
    skid_d=20.0, skid_x=60.0, skid_low_z=2.5,
    qtr_x=85.0, qtr_face_z=5.0, qtr_pitch=9.525, qtr_n=8,
    us_face_x=85.0, us_z=40.0, us_tx_y=13.0,
    sharp_face_x=85.0, sharp_z=23.0, sharp_y=-27.5,
    pivot=(50.0, 85.0), arm_L=180.0, pad=(80.0, 40.0, 4.0), home_gap=140.0,
    deck_x=(-100.0, 80.0), deck_y=65.0, lower_z=20.0, upper_z=60.0,
    mass_kg=0.85,
)

# ================================================================================================ materials, joints
T = 4.0                 # clear cast acrylic (perspex), nominal; slots are drawn for T + SLOT_PLAY
SLOT_PLAY = 0.2         # total clearance across a tab slot (0.1 per side), before kerf
KERF = 0.15             # typical CO2 laser kerf on 4 mm acrylic; DXFs are nominal (see fab/README.md)
M3_CLR = 3.4
M2_CLR = 2.4
TS_DEPTH, TS_NUT = 10.0, 6.0    # M3 x 12 T-slot through a 4 mm plate: 8 mm penetration, nut 4.7..7.3 deep
TAB_H = T
SLOT_W = T + SLOT_PLAY
INSERT_HOLE = 4.0       # M3 x 4 heat-set insert (OD ~4.2) melted into a 4.0 hole
PETG_DENSITY = 1.27

LZ0, LZ1 = SPEC["lower_z"], SPEC["lower_z"] + T        # lower deck 20..24
UZ0, UZ1 = SPEC["upper_z"], SPEC["upper_z"] + T        # upper deck 60..64
DX0, DX1 = SPEC["deck_x"]
DY = SPEC["deck_y"]
AX_Z = SPEC["axle_z"]
PX, PZ = SPEC["pivot"]

# ------------------------------------------------------------------------------------------------ purchased-part datums
# N20 micro metal gearmotor 12 V with magnetic hall encoder (placeholder 100:1, 7 PPR): standard N20 datum
# N20 = Olimex MG-12V-1:100-DE: encoder board 17.3 x 10.5 incl. its side 6-pin connector, ~5 mm behind the can
N20 = dict(gear_w=10.0, gear_h=12.0, gear_l=9.0, can_d=12.0, can_flat=10.0, can_l=15.0, enc_gap=5.0,
           enc_board=(17.3, 10.5, 1.6), enc_conn=(5.0, 6.5, 4.5), shaft_d=3.0, shaft_flat=2.5, shaft_l=10.0,
           hole_pitch=9.0, boss_d=4.0)
# Pololu #2692 ball caster with 1" plastic ball (dimension drawing 2692-dimensions.pdf, 2015)
CASTER = dict(height=29.0, base_d=34.0, base_h=8.8, ball_d=25.4, holes=3, hole_d=3.2, pcd=14.0)
# MG996R (standard size): case 40.7 x 19.7 x 37 to the case top, 42.9 to the spline top; flange 54.5, holes 49.5 x 10
MG996R = dict(case=(40.7, 19.7, 37.0), top=42.9, flange_l=54.5, flange_t=2.5, flange_z0=26.5, hole_dx=49.5,
              hole_dz=10.0, shaft_from_end=10.2, boss_d=13.0, spline_d=5.9, horn_d=25.0, horn_t=2.0, horn_pcd=14.0,  # horn dia 20..25 (25 modelled)
              horn_face_above_spline=2.5, mass=55.0)
# MG90S (micro): case 22.8 x 12.2 x 22.7, spline top 28.5, flange 32.2 at 15.6..18.1, holes 27.8 apart
MG90S = dict(case=(22.8, 12.2, 22.7), top=28.5, flange_l=32.2, flange_z0=15.6, flange_t=2.5, hole_dx=27.8,
             shaft_from_end=6.1, boss_d=11.8, boss_h=2.0, spline_d=4.8, mass=13.4)
HCSR04 = dict(board=(45.0, 20.0, 1.6), can_d=16.0, can_l=11.9, tx_dy=13.0, holes=((21.0, 8.5),), hole_d=2.0, mass=8.5)
HC_PLATE_HOLE = ((20.75, 8.4), 3.0)          # front-plate hole: dia 3.0 takes M2 at +-20.5 x +-8.3 and +-21.0 x +-8.5
SHARP = dict(body=(13.5, 29.5, 13.0), flange=(1.6, 44.5, 7.5), hole_pitch=37.0, hole_d=3.2, mass=3.5)  # flange: rounded ends
# Pololu #961 dimension drawing: 74.9 x 12.7 x 1.57, sensor row 2.8 from the front edge, holes dia 2.18 at y +-34.95,
# 2.5 from the rear (header) edge
QTR = dict(board=(12.7, 74.9, 1.57), sensor=(3.6, 2.9, 1.7), sensor_from_front=2.8, hole_from_rear=2.5, hole_dy=34.95,
           hole_d=2.18, mass=3.1)
MEGA_HOLES_BOARD = [(13.97, 2.54), (15.24, 50.8), (90.17, 50.8), (96.52, 2.54)]   # Rev3, 4 corner holes used
LM2596 = dict(board=(43.0, 21.0, 1.6), holes=(15.0, 8.0), mass=12.0)              # holes on the diagonal (datum)
TB6612 = dict(board=(20.3, 20.3, 1.6), mass=2.0)                  # clone footprint 20.3 x 20.3 (Pololu #713: 15.2 x 20.3)
LIPO = dict(size=(34.0, 106.0, 25.0), mass=185.0)                                 # 3S 2200 mAh 25C, typical
KCD1 = dict(cutout=(13.0, 19.2), bezel=(15.0, 21.0, 2.0), body=(12.6, 19.0, 18.0))
BEARING = dict(name="625ZZ", od=16.0, id=5.0, w=5.0)
O_RING = dict(name="O-ring 57 x 3.5 NBR70 (AS568-229 equivalent)", cs=3.5, id=57.0)

# ================================================================================================ drive + wheels
TRACK_Y = SPEC["track"] / 2                 # 75
WHEEL_R = SPEC["wheel_d"] / 2               # 33
W_Y0, W_Y1 = TRACK_Y - 13.0, TRACK_Y + 13.0  # rim 62..88 (26 wide)
RIM_LAND_R = WHEEL_R - O_RING["cs"] + 1.0   # 30.47: rim land; O-rings sit in 1.0 mm deep grooves
GROOVE_R = WHEEL_R - O_RING["cs"]           # 29.47
GROOVE_W = 3.8
GROOVES_Y = (65.25, 70.25, 79.75, 84.75)    # O-ring centres (left wheel)
CUP_R = 26.0                                # wheel cup (open towards the robot): the motor mount nests inside
WEB_Y0 = 84.0                               # web y 84..88
HUB_R, HUB_Y0 = 9.0, 71.0                   # hub r 9 from y 71 to the web
BORE_R, BORE_FLAT = 1.55, 1.05              # D bore: r 1.55, flat 1.05 from the axis (shaft flat at 1.0)
BORE_Y1 = 79.5
GRUB_Y = 75.0                               # M3 x 6 grub (+z) on the flat, M3 nut in a trap open at the hub face
GEARFACE_Y = 68.0                           # N20 gearbox output face |y|
MOUNT_FRONT = (68.0, 70.5)                  # motor mount front wall
MOUNT_Y0 = 44.0
SHAFT_Y = (GEARFACE_Y, GEARFACE_Y + N20["shaft_l"])   # 68..78
POCKET = (10.4, 12.4)                       # gearbox / can pocket (x, z): +0.4 on the 10 x 12 datum (tolerant)
MOUNT_HW = 8.2                              # block half width x
MOUNT_TOP = AX_Z + POCKET[1] / 2 + 3.0      # 42.2
MOUNT_FLANGE = (14.2, 48.0, 58.0, 29.0)     # flange half-width, y0, y1, top z
MOUNT_SCREWS = [(11.2, 53.0), (-11.2, 53.0)]  # M3 from below into heat-set inserts

# ================================================================================================ casters + battery
CX, CY = SPEC["caster_xy"]
CASTER_MOUNT_Z = CASTER["height"]           # 29: caster base face (Pololu #2692: 29 mm ball bottom to base face)
CUP_PLATE = (29.0, 33.0)                    # printed caster cup top plate z (4 mm: M3 heat-set inserts)
CUP_RING = (17.8, 19.5)                     # ring inner / outer radius (z 24..29)
CUP_PLATE_R = 18.0
CUP_EARS = [(40.0, 23.5), (-40.0, 23.5)]    # (angle deg from +x, radius) of the 2 screw ears, symmetric -> L = R part
CUP_CLIP_X = DX0                            # cup flat at the deck rear edge
CASTER_HOLE_R = 17.5                        # lower deck cut-out for the caster base (dia 35)
BATTERY = dict(x0=DX0 + 0.5, z0=CUP_PLATE[1])   # the 3S LiPo lies across the rear on both caster cups
COLUMNS = [(-36.0 + S, 56.0), (-36.0 + S, -56.0)]   # printed rear columns (M3 x 50 through-bolts)
COLUMN_R = 4.5
STRAP_SLOT = (-45.0 + S, -42.5 + S, 11.0)           # upper deck slot for the 20 mm battery strap (x0, x1, half length)

# ================================================================================================ front sensors
FRONT_X = (82.5 + S, 86.5 + S)                     # front sensor plate (bulkhead)
FRONT_Y = 64.0
SENSOR_SPACER = 5.0                         # HC-SR04 board and Sharp flange stand 5 mm in front of the plate
US_BOARD_X = FRONT_X[1] + SENSOR_SPACER     # 91.5 board back
SHARP_Y = SPEC["sharp_y"]                           # Sharp under the right transducer (clears the HC-SR04 header pins)
SHARP_Z = SPEC["sharp_z"]                            # SPEC ~23.5; 0.5 lower clears the HC-SR04 corner screw heads
SHARP_HOLES = [(SHARP_Y - 18.5, SHARP_Z), (SHARP_Y + 18.5, SHARP_Z)]
TONGUE = (-50.0, -3.0, 17.0)                # plate tongue through the lower deck notch: u0, u1, bottom z
FRONT_NOTCH = (76.5 + S, -51.0, 7.0)            # lower deck front notch (x0, y0, y1): tongue, Sharp screws, HC header
SIDE_WALL_Y = (57.0, 61.0)
SIDE_WALL_X = (38.0, FRONT_X[0])        # starts 5 mm ahead of the tyre (x <= 33)
QTR_BOARD_X = (SPEC["qtr_x"] + QTR["sensor_from_front"] - QTR["board"][0], SPEC["qtr_x"] + QTR["sensor_from_front"])  # 75.1..87.8
QTR_HOLE_X = QTR_BOARD_X[0] + QTR["hole_from_rear"]                                  # 77.6
QTR_Z = (SPEC["qtr_face_z"] + QTR["sensor"][2], SPEC["qtr_face_z"] + QTR["sensor"][2] + QTR["board"][2])  # 6.7..8.3
BRACKET = dict(x0=60.0 + S, x1=91.0, y=40.0, z0=13.0, z1=LZ0, screws=[(63.0 + S, -12.0), (76.0 + S, 25.0), (76.0, 30.0)],
               channel=(59.0 + S, 76.0, 10.5, 18.5, 16.0),          # QTR cable recess (x0, x1, y0, y1, top z)
               sharp_pocket=(66.0, 92.0, -50.5, -5.0, 16.0))      # bracket top lowered to z 16 under the Sharp (+ flange)
BUMPER = dict(x0=88.8, x1=91.0, y=40.0, z0=7.0)               # PETG bumper ahead of the QTR board: x 88.8..91, z 7..20
                                                             # (z 7..16 in front of the Sharp; bottom 7 stays above the
                                                             # wheel-contact -> skid tipping line), part of the front bracket
SKID_C = (SPEC["skid_x"], 0.0, SPEC["skid_low_z"] + SPEC["skid_d"] / 2)   # (60, 0, 12.5): sphere centre
SKID_TOP = 13.0                             # dome trimmed flat at the bracket underside (dome 10.5 tall)
QTR_TIP_MIN = 1.0                           # QTR faces must clear the floor by >= 1 mm when tipped onto the skid


def tipped_clearance(x, z):
    """Height above the floor of a point (x, z) when the robot is tipped forward onto the skid (wheel contact at x 0)."""
    return z - SPEC["skid_low_z"] / SKID_C[0] * x
BUCKS = [(-31.5 + S, 22.5), (-31.5 + S, -22.5)]     # LM2596 centres (43 along y) on 3 mm spacers, behind the axle
LOWER_WINDOWS = [(12.0, 36.0, -38.0, 38.0)]                          # lightening + cable windows (x0, x1, y0, y1)
UPPER_WINDOWS = [(6.0 + S, 50.0 + S, -22.0, 20.0), (53.0 + S, 79.0 + S, -20.0, 20.0)]  # under the arm, between the shoulder plates

# ================================================================================================ top deck
MEGA_X1 = -24.7 + S                            # Mega board edge (by = 0) ; board along Y, USB at -Y (right side)
MEGA_Y0 = -50.8
MEGA_STANDOFF = 6.0
TB_XY = (-42.0, -42.0 + TB6612["board"][0], -10.15, 10.15)       # TB6612FNG breakout (x0, x1, y0, y1) on foam tape
SWITCH = (24.0, 31.5)                        # rocker cut-out corner (x0, y0); 13 along x, 19.2 along y
UP_PASSAGES = [((45.0, 42.0), (52.0, 42.0), 12.0), ((-18.0 + S, 38.0), (-12.0 + S, 38.0), 10.0),
               ((-18.0 + S, -38.0), (-12.0 + S, -38.0), 10.0)]

# ================================================================================================ shoulder + arm
GEAR_M = 1.0
BACKLASH = 0.12                              # total backlash per mesh (each gear thinned by half)
SERVO_GEAR = dict(z=24, centre=(PX - 30.0, PZ))   # pitch r 12
SECTOR = dict(z=36, keep=(67.0, 210.0))      # pitch r 18, teeth only where they can mesh (+1.5 teeth margin)
PINION = dict(z=16)                          # pitch r 8
R_SERVO = GEAR_M * SERVO_GEAR["z"] / 2       # 12
R_ARM = GEAR_M * SECTOR["z"] / 2             # 18
R_PINION = GEAR_M * PINION["z"] / 2          # 8
ARM_SOFT = (-12.0, 95.0)                     # firmware (joints_auto.h)
ARM_HARD = (-15.0, 98.0)                     # CAD hard stops (slot ends in the left shoulder plate)
GAP_SOFT = (105.0, 150.0)
GAP_HARD = (104.0, 152.0)                    # rack end stops: carriage on the central block / on the end blocks
# y stack (left = +y); the servo gear and the sector share y -17..-9
GEAR_Y = (-17.0, -9.0)
ARM_PLATE_Y = (17.0, 21.0)                   # |y| of both arm side plates
HUB_Y = (GEAR_Y[1], ARM_PLATE_Y[0])          # printed hub -9..17 (one part with the sector)
HUB_R = 16.0
BEARING_Y = [(-17.0, -12.0), (12.0, 17.0)]   # 625ZZ pockets at both hub ends
SH_L_Y = (25.0, 29.0)                        # left shoulder plate
SH_R_Y = (-35.4, -31.4)                      # right shoulder plate (carries the MG996R flange on its outer face)
HORN_Y = (-21.0, -19.0)                      # metal disc horn
GEAR_BOSS_Y = (-19.0, -17.0)                 # servo gear spacer boss (keeps the sector teeth off the horn rim)
SERVO_CASE_Y = (HORN_Y[1] - MG996R["horn_face_above_spline"] - MG996R["top"],
                HORN_Y[1] - MG996R["horn_face_above_spline"] - MG996R["top"] + MG996R["case"][2])  # -64.4..-27.4
SERVO_CASE_X = (SERVO_GEAR["centre"][0] - (MG996R["case"][0] - MG996R["shaft_from_end"]),
                SERVO_GEAR["centre"][0] + MG996R["shaft_from_end"])                              # 9.5..50.2
ARM_END_R = 16.0                             # arm plate round end about the pivot
ARM_BAR = 10.0                               # arm plate half height
DRIVE_R = 11.5                               # 2 x M3 drive bolts at local 90 / 270 deg
STOP_SLOT = dict(r=DRIVE_R, a0=90.0 + ARM_HARD[0], a1=90.0 + ARM_HARD[1], w=5.4)   # 75..188 deg
# gripper head
HEAD_X0, HEAD_X1 = 191.6 + S, 213.0 + S             # back plate 191.6..195.6, central block / end blocks to 213
HEAD_Z = (62.0, 108.0)
HEAD_HALF = 86.0
CENTRE_HALF = 40.0                           # cheeks |y| 28..40: rod sockets + closing stop
CHEEK_IN = 28.0
HEAD_STRIP = 17.0                            # servo mounting strip |y| <= 17 (x 191.6..195.6, full height)
TUBE_Z = (69.45, 100.55)                     # rack-window box / tube walls (2 mm round the window)
WINDOW_BOX_X0 = 201.7 + S
END_BLOCK = (80.0, 86.0)                     # separate rod end blocks (opening stop), pressed on the rods
END_X = (198.0 + S, 208.0 + S)
LUG_Y = (11.0, 17.0)
LUG_X0 = 171.0 + S
LUG_SCREWS_X = (177.0 + S, 186.0 + S)
PIN_X0, PIN_X1 = 203.6 + S, 210.0 + S               # pinion gear face; hub 198.5..203.6
RACK_X = (204.0 + S, 210.0 + S)
RACK_WINDOW = (203.7 + S, 210.3 + S, 71.45, 98.55)
ROD_X, ROD_Z, ROD_D = 203.0 + S, (66.0, 104.0), 4.0
RACK_LEN = 72.0
RACK_POCKET = 12.0
RACK_ADDENDUM = 0.9                          # < rp sin^2(20) = 0.94: no interference with the 16 T pinion
CARRIAGE_X = (196.1 + S, 210.0 + S)
CARRIAGE_IN, CARRIAGE_OUT = 12.0, 4.0        # carriage spans gap/2 - 12 .. gap/2 + 4
GRIP_C = (PX + SPEC["arm_L"], PZ)            # (250, 85)
PAD_X = (GRIP_C[0] - 40.0, GRIP_C[0] + 40.0)
PAD_Z = (PZ - 20.0, PZ + 20.0)
MG90S_BOTTOM_X = PIN_X0 - 1.6 - MG90S["top"]        # spline top at x 202 inside the pinion hub -> case bottom 173.5


def rack_pitch_z(side):
    """Pitch line of the left (+1, above the pinion, teeth down) / right (-1) rack."""
    return PZ + side * R_PINION


# ================================================================================================ plates
def _arc_pts(c, r, a0, a1, n):
    return [(c[0] + r * math.cos(math.radians(a0 + (a1 - a0) * k / n)),
             c[1] + r * math.sin(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]


def tab_slot(cu, cv, along_u, length):
    lw, tw = length + SLOT_PLAY, SLOT_W
    if along_u:
        return rect_loop(cu - lw / 2, cv - tw / 2, cu + lw / 2, cv + tw / 2)
    return rect_loop(cu - tw / 2, cv - lw / 2, cu + tw / 2, cv + lw / 2)


def front_plate_feats():
    bottom = [("tab", -55.0, 6.0), ("tslot", 14.0), ("tab", 22.0, 10.0), ("tslot", 35.0), ("tab", 50.0, 8.0)]
    top = [("tab", 52.0, 8.0), ("tslot", 42.0), ("tab", 18.0, 10.0), ("tslot", 0.0), ("tab", -18.0, 10.0),
           ("tslot", -42.0), ("tab", -52.0, 8.0)]
    return bottom, top


SIDE_FEATS = [("tab", 43.0, 8.0), ("tslot", 50.0), ("tab", 57.0, 8.0)]          # x along both long edges
SH_L_FEATS = [("tab", 50.0 + S, 8.0), ("tslot", 66.0 + S), ("tab", 82.0 + S, 8.0)]
SH_R_FEATS = [("tslot", 2.0 + S), ("tab", 30.0 + S, 10.0), ("tslot", 62.0 + S), ("tab", 80.0 + S, 8.0)]
SH_TOP = 106.0
SH_L_X = (40.0 + S, 92.0 + S)
SH_R_X = (-6.0 + S, 92.0 + S)


def buck_xy(bc, u, v):
    """LM2596 board frame: u along the 43 mm length (= robot y), v across (= robot x)."""
    return (bc[0] + v, bc[1] + u)


def buck_holes():
    hu, hv = LM2596["holes"]
    return [buck_xy(bc, s * hu, s * hv) for bc in BUCKS for s in (1, -1)]


def mega_holes():
    return [(MEGA_X1 - by, MEGA_Y0 + bx) for bx, by in MEGA_HOLES_BOARD]


def lower_deck():
    p = Plate("lower_deck", 1, "4 mm: motors, casters, front plate, side walls, bucks; QTR + skid bracket below")
    r, c = CASTER_HOLE_R, (CX, CY)
    xc = CX + 10.0                                               # corner cut x (10 ahead of the caster)
    a_out = math.degrees(math.acos((xc - CX) / r))              # where the cut circle meets x = xc
    y_out = CY + r * math.sin(math.radians(a_out))              # 59.36
    nx = 34.0                                                   # lower wheel notch |x|
    pts = [(DX0, 27.5), (DX0, -27.5), (CX, -27.5)]
    pts += _arc_pts((CX, -CY), r, 90.0, -a_out, 40)[1:]         # right caster: walk clockwise 90 -> -55
    pts += [(xc, -DY), (-nx, -DY), (-nx, -60.5), (nx, -60.5), (nx, -DY), (DX1, -DY),
            (DX1, FRONT_NOTCH[1]), (FRONT_NOTCH[0], FRONT_NOTCH[1]), (FRONT_NOTCH[0], FRONT_NOTCH[2]),
            (DX1, FRONT_NOTCH[2]), (DX1, DY), (nx, DY), (nx, 60.5), (-nx, 60.5), (-nx, DY), (xc, DY), (xc, y_out)]
    pts += _arc_pts((CX, CY), r, a_out, -90.0, 40)[1:]          # left caster: clockwise 55 -> -90
    fil = {}
    for i, q in enumerate(pts):
        if q in ((DX0, 27.5), (DX0, -27.5), (DX1, -DY), (DX1, DY)):
            fil[i] = 4.0
        elif q in ((xc, -DY), (xc, DY), (-nx, -DY), (nx, -DY), (-nx, DY), (nx, DY),
                   (DX1, FRONT_NOTCH[1]), (DX1, FRONT_NOTCH[2])):
            fil[i] = 2.0
    p.outer = polyline_loop(pts, fil)
    # front plate: tongue slot, tab slots, T-slot screw holes
    fx = (FRONT_X[0] + FRONT_X[1]) / 2
    bottom, _ = front_plate_feats()
    for f in bottom:
        if f[0] == "tab":
            p.inner.append(tab_slot(fx, f[1], False, f[2]))
        else:
            p.circles.append(((fx, f[1]), M3_CLR / 2))
    # side walls
    for s in (1, -1):
        yc = s * (SIDE_WALL_Y[0] + SIDE_WALL_Y[1]) / 2
        for f in SIDE_FEATS:
            if f[0] == "tab":
                p.inner.append(tab_slot(f[1], yc, True, f[2]))
            else:
                p.circles.append(((f[1], yc), M3_CLR / 2))
    # motor mounts (screws from below into inserts)
    for s in (1, -1):
        for mx, my in MOUNT_SCREWS:
            p.circles.append(((mx, s * my), M3_CLR / 2))
    # caster cup ears
    for s in (1, -1):
        for a, rr in CUP_EARS:
            p.circles.append(((CX + rr * math.cos(math.radians(a)), s * CY + rr * math.sin(math.radians(a))), M3_CLR / 2))
    # LM2596 bucks (2 diagonal holes each)
    for q in buck_holes():
        p.circles.append((q, M3_CLR / 2))
    # front bracket screws + skid screw
    for q in BRACKET["screws"]:
        p.circles.append((q, M3_CLR / 2))
    sx_, nx0, ny0, ny1 = SKID_C[0], *FRONT_NOTCH
    if not (sx_ >= nx0 and ny0 <= 0.0 <= ny1):        # skid screw only where the deck is (else from the bracket top)
        p.circles.append(((sx_, 0.0), M3_CLR / 2))
    # rear columns
    for q in COLUMNS:
        p.circles.append((q, M3_CLR / 2))
    for x0, x1, y0, y1 in LOWER_WINDOWS:     # the QTR / sensor cables come up through it
        p.inner.append(polyline_loop([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], {0: 4, 1: 4, 2: 4, 3: 4}))
    return p


def upper_deck():
    p = Plate("upper_deck", 1, "4 mm: Arduino Mega + shield, TB6612, rocker switch, shoulder (MG996R + arm)")
    nx = 22.0
    pts = [(DX0, -DY), (-nx, -DY), (-nx, -60.5), (nx, -60.5), (nx, -DY), (DX1, -DY), (DX1, DY), (nx, DY), (nx, 60.5),
           (-nx, 60.5), (-nx, DY), (DX0, DY)]
    fil = {0: 5.0, 1: 2.0, 4: 2.0, 5: 5.0, 6: 5.0, 7: 2.0, 10: 2.0, 11: 5.0}
    p.outer = polyline_loop(pts, fil)
    fx = (FRONT_X[0] + FRONT_X[1]) / 2
    _, top = front_plate_feats()
    for f in top:
        if f[0] == "tab":
            p.inner.append(tab_slot(fx, f[1], False, f[2]))
        else:
            p.circles.append(((fx, f[1]), M3_CLR / 2))
    for s in (1, -1):
        yc = s * (SIDE_WALL_Y[0] + SIDE_WALL_Y[1]) / 2
        for f in SIDE_FEATS:
            if f[0] == "tab":
                p.inner.append(tab_slot(f[1], yc, True, f[2]))
            else:
                p.circles.append(((f[1], yc), M3_CLR / 2))
    for feats, ys in ((SH_L_FEATS, SH_L_Y), (SH_R_FEATS, SH_R_Y)):
        yc = (ys[0] + ys[1]) / 2
        for f in feats:
            if f[0] == "tab":
                p.inner.append(tab_slot(f[1], yc, True, f[2]))
            else:
                p.circles.append(((f[1], yc), M3_CLR / 2))
    for q in COLUMNS:
        p.circles.append((q, M3_CLR / 2))
    for h in mega_holes():
        p.circles.append((h, M3_CLR / 2))
    sx, sy = SWITCH
    cw, ch = KCD1["cutout"]
    p.inner.append(rect_loop(sx, sy, sx + cw, sy + ch))
    x0, x1, hl = STRAP_SLOT
    p.inner.append(rect_loop(x0, -hl, x1, hl))
    for a, b, w in UP_PASSAGES:
        p.inner.append(obround_loop(a, b, w))
    for x0, x1, y0, y1 in UPPER_WINDOWS:
        p.inner.append(polyline_loop([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], {0: 4, 1: 4, 2: 4, 3: 4}))
    return p


def front_plate():
    """Front sensor plate (u = y, v = z), x 82.5..86.5: HC-SR04 and Sharp on 5 mm spacers in front of it."""
    p = Plate("front_plate", 1, "sensor bulkhead: HC-SR04 (4 x M2), Sharp GP2Y0A41 (2 x M3), tongue through the lower deck")
    Y = FRONT_Y
    bottom, top = front_plate_feats()
    u0, u1, vb = TONGUE

    def feats(lst, start, direction):
        out = []
        for f in lst:
            s = (f[1] - start) * direction
            if f[0] == "tab":
                out.append(("tab", s, f[2], TAB_H))
            else:
                out.append(("tslot", s, TS_DEPTH, TS_NUT))
        return out
    left_b = [f for f in bottom if f[1] < u0]
    right_b = [f for f in bottom if f[1] > u1]
    e = [Edge((-Y, LZ1), (u0, LZ1), feats(left_b, -Y, 1)),
         Edge((u0, LZ1), (u0, vb)), Edge((u0, vb), (u1, vb)), Edge((u1, vb), (u1, LZ1)),
         Edge((u1, LZ1), (Y, LZ1), feats(right_b, u1, 1)),
         Edge((Y, LZ1), (Y, UZ0)),
         Edge((Y, UZ0), (-Y, UZ0), feats(top, Y, -1)),
         Edge((-Y, UZ0), (-Y, LZ1))]
    p.outer = outline(e, {2: 2.0, 3: 2.0})
    # side wall tab slots (walls butt against the rear face)
    for s in (1, -1):
        p.inner.append(tab_slot(s * (SIDE_WALL_Y[0] + SIDE_WALL_Y[1]) / 2, 42.0, False, 10.0))
    # HC-SR04: 4 x M2 at the board corners
    (hy, hz), hd = HC_PLATE_HOLE
    for su in (1, -1):
        for sv in (1, -1):
            p.circles.append(((su * hy, SPEC["us_z"] + sv * hz), hd / 2))
    # Sharp flange: 2 x M3
    for q in SHARP_HOLES:
        p.circles.append((q, M3_CLR / 2))
    # cable windows: Sharp JST plug, HC-SR04 header wires
    p.inner.append(rect_loop(SHARP_Y - 5.5, 19.5, SHARP_Y + 5.5, 27.5))
    p.inner.append(polyline_loop([(-2.0, 26.0), (9.0, 26.0), (9.0, 35.0), (-2.0, 35.0)], {0: 1.5, 1: 1.5, 2: 1.5, 3: 1.5}))
    return p


def side_wall():
    p = Plate("side_wall", 2, "front side walls (identical): close the front box with the front plate and both decks")
    x0, x1 = SIDE_WALL_X
    bf = [("tab", f[1] - x0, f[2], TAB_H) if f[0] == "tab" else ("tslot", f[1] - x0, TS_DEPTH, TS_NUT) for f in SIDE_FEATS]
    tf = [("tab", x1 - f[1], f[2], TAB_H) if f[0] == "tab" else ("tslot", x1 - f[1], TS_DEPTH, TS_NUT) for f in SIDE_FEATS]
    e = [Edge((x0, LZ1), (x1, LZ1), bf), Edge((x1, LZ1), (x1, UZ0), [("tab", 42.0 - LZ1, 10.0, TAB_H)]),
         Edge((x1, UZ0), (x0, UZ0), tf), Edge((x0, UZ0), (x0, LZ1))]
    p.outer = outline(e)
    p.inner.append(polyline_loop([(44.5, 36.0), (55.5, 36.0), (55.5, 48.0), (44.5, 48.0)], {0: 3, 1: 3, 2: 3, 3: 3}))
    return p


def _shoulder_outline(x0, x1, feats):
    bf = [("tab", f[1] - x0, f[2], TAB_H) if f[0] == "tab" else ("tslot", f[1] - x0, TS_DEPTH, TS_NUT) for f in feats]
    e = [Edge((x0, UZ1), (x1, UZ1), bf), Edge((x1, UZ1), (x1, SH_TOP)), Edge((x1, SH_TOP), (x0, SH_TOP)),
         Edge((x0, SH_TOP), (x0, UZ1))]
    return outline(e, {2: 8.0, 3: 8.0})


def shoulder_plate_l():
    p = Plate("shoulder_plate_l", 1, "left shoulder plate: M5 axle, arc slot = arm hard stops (-15 / +98 deg)")
    p.outer = _shoulder_outline(*SH_L_X, SH_L_FEATS)
    p.circles.append(((PX, PZ), 2.6))
    s = STOP_SLOT
    p.inner.append(poly_from_points(arc_slot_points((PX, PZ), s["r"], s["a0"], s["a1"], s["w"])))
    return p


def shoulder_plate_r():
    p = Plate("shoulder_plate_r", 1, "right shoulder plate: M5 axle, MG996R through the window, flange on the outer face")
    p.outer = _shoulder_outline(*SH_R_X, SH_R_FEATS)
    p.circles.append(((PX, PZ), 2.6))
    x0, x1 = SERVO_CASE_X
    hz = MG996R["case"][1] / 2
    p.inner.append(rect_loop(x0 - 0.3, PZ - hz - 0.3, x1 + 0.3, PZ + hz + 0.3))
    xc = (x0 + x1) / 2
    for sx in (1, -1):
        for sz in (1, -1):
            p.circles.append(((xc + sx * MG996R["hole_dx"] / 2, PZ + sz * MG996R["hole_dz"] / 2), M3_CLR / 2))
    return p


def arm_plate():
    p = Plate("arm_plate", 2, "arm side plates (identical): pivot, 2 drive bolts, head bolts, lightening slot")
    xt = PX + math.sqrt(ARM_END_R ** 2 - ARM_BAR ** 2)
    a = math.degrees(math.asin(ARM_BAR / ARM_END_R))
    loop = polyline_loop([(xt, PZ - ARM_BAR), (HEAD_X0, PZ - ARM_BAR), (HEAD_X0, PZ + ARM_BAR), (xt, PZ + ARM_BAR)],
                         {1: 3.0, 2: 3.0})
    assert loop[-1][0] == "L"
    loop[-1] = ("A", (PX, PZ), ARM_END_R, a, 360.0 - a)
    p.outer = loop
    p.circles.append(((PX, PZ), 4.5))
    p.circles.append(((PX, PZ + DRIVE_R), M3_CLR / 2))
    p.circles.append(((PX, PZ - DRIVE_R), M3_CLR / 2))
    for x in LUG_SCREWS_X:
        p.circles.append(((x, PZ), M3_CLR / 2))
    p.inner.append(obround_loop((PX + 30.0, PZ), (PX + 92.0, PZ), 8.0))
    for x in (PX + 25.0, PX + 98.0):
        for dz in (-7.0, 7.0):
            p.circles.append(((x, PZ + dz), 1.25))        # cable-tie holes (gripper servo lead)
    return p


def plates():
    return [lower_deck(), upper_deck(), front_plate(), side_wall(), shoulder_plate_l(), shoulder_plate_r(), arm_plate()]


def placements():
    """(plate, instance, link, origin, x_dir, y_dir): sketch (u, v) -> origin + u x_dir + v y_dir; extrude T along
    x_dir x y_dir."""
    return [
        ("lower_deck", "", "chassis", (0, 0, LZ0), (1, 0, 0), (0, 1, 0)),
        ("upper_deck", "", "chassis", (0, 0, UZ0), (1, 0, 0), (0, 1, 0)),
        ("front_plate", "", "chassis", (FRONT_X[0], 0, 0), (0, 1, 0), (0, 0, 1)),
        ("side_wall", "l", "chassis", (0, SIDE_WALL_Y[1], 0), (1, 0, 0), (0, 0, 1)),
        ("side_wall", "r", "chassis", (0, -SIDE_WALL_Y[0], 0), (1, 0, 0), (0, 0, 1)),
        ("shoulder_plate_l", "", "chassis", (0, SH_L_Y[1], 0), (1, 0, 0), (0, 0, 1)),
        ("shoulder_plate_r", "", "chassis", (0, SH_R_Y[1], 0), (1, 0, 0), (0, 0, 1)),
        ("arm_plate", "l", "arm", (0, ARM_PLATE_Y[1], 0), (1, 0, 0), (0, 0, 1)),
        ("arm_plate", "r", "arm", (0, -ARM_PLATE_Y[0], 0), (1, 0, 0), (0, 0, 1)),
    ]


# ================================================================================================ gear profiles
def servo_gear_profile():
    """24 T in the (x, z) plane about (40, 85), a tooth pointing at the arm (+x) at home."""
    return gear_points(SERVO_GEAR["z"], GEAR_M, backlash=BACKLASH, centre=SERVO_GEAR["centre"], phase_deg=0.0)


def sector_profile():
    """36 T sector about the pivot in (x, z): a tooth GAP at 180 deg (towards the servo gear) at home; teeth only
    for local angles 67..210 deg, the rest of the outline follows the root circle (the hub r 16 is joined)."""
    k0, k1 = SECTOR["keep"]
    return gear_points(SECTOR["z"], GEAR_M, backlash=BACKLASH, centre=(PX, PZ), phase_deg=5.0,
                       keep=lambda a: k0 <= a <= k1)


def pinion_profile():
    """16 T in the (y, z) plane about (0, 85), a tooth pointing up (+z, into the left rack's gap) at home."""
    return gear_points(PINION["z"], GEAR_M, backlash=BACKLASH, centre=(0.0, PZ), phase_deg=90.0)


def rack_profile_left():
    """Left finger rack in the (y, z) plane at home (gap 140): teeth down, pitch line z 93, a gap centred at y 0.
    Spans y from the carriage inner face + pocket (70) down to 58 - 72 = -14."""
    y_in = SPEC["home_gap"] / 2 - CARRIAGE_IN       # 58
    zp = rack_pitch_z(+1)
    return rack_points(y_in - RACK_LEN, y_in + RACK_POCKET, zp, -1, 4.0, GEAR_M, backlash=BACKLASH, gap_at=0.0,
                       addendum=RACK_ADDENDUM)


def mesh_check():
    """Numbers for verify_auto.py: centre distances and ratios."""
    return dict(shoulder_centre_distance=PX - SERVO_GEAR["centre"][0], r_servo=R_SERVO, r_arm=R_ARM,
                r_pinion=R_PINION, rack_pitch_z=(rack_pitch_z(1), rack_pitch_z(-1)),
                servo_deg_per_arm_deg=-R_ARM / R_SERVO, servo_deg_per_gap_mm=-90.0 / (math.pi * R_PINION),
                arm_servo_travel_deg=(ARM_SOFT[1] - ARM_SOFT[0]) * R_ARM / R_SERVO,
                grip_servo_travel_deg=(GAP_SOFT[1] - GAP_SOFT[0]) / 2 / R_PINION * 180 / math.pi)


ESTIMATES = {
    "mass": "computed from the CAD volumes x densities + datasheet masses of the purchased parts (auto_postprocess.py)",
    "N20": "standard N20 datum (10 x 12 x 9 gearbox, 15 can, ~9 encoder, 3 mm D shaft 10 long, 2 x M1.6 9 apart)",
}
