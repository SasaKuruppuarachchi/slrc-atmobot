"""Single source of truth for the MANUAL bot geometry, 2026 buildable revision.

Pure Python 3, no dependencies. Used by
  * build_manual_bot.py    -> SolidCraft batches (CAD), laser-cut DXFs, fastener counts, body list
  * manual_postprocess.py  -> print-ready STLs, manifest.json, GLB, mass / centre of mass
  * manual_fab.py          -> nested cut sheet + cut list
  * verify_manual.py / verify_cad.py -> checks against docs/SPEC.md s.2 and firmware/manual_bot/src/joints_manual.h

Robot frame (docs/SPEC.md s.2): mm, origin = chassis centre on the ground, +X forward, +Y left, +Z up.
Every number is tagged in cad/manual_bot/README.md as SPEC (interface the sim / firmware rely on), DATUM (purchased
part, to confirm on the real part) or DESIGN (chosen here).

Launcher frame (local, used for everything on the launcher): u along the barrel axis (forward, pitched 12 deg up),
y = robot y, w perpendicular to the barrel in the XZ plane (up-back); origin = muzzle centre (60, 0, 180).
    world = (60 + u cos12 - w sin12,  y,  180 + u sin12 + w cos12)
The launcher bodies are modelled in this frame at the world origin and moved into place in one rotation (-12 deg
about +Y, i.e. +12 deg about -Y) + one translation.
"""
from __future__ import annotations

import math

from fablib import (Edge, Plate, arc_slot_points, gear_points, obround_loop, outline, poly_from_points,  # noqa: F401
                    polyline_loop, rack_points, rect_loop)

# ================================================================================================ SPEC interfaces
SPEC = dict(
    wheel_d=85.0, wheel_w=35.0, wheelbase=160.0, track=200.0, axle_z=42.5,
    deck_x=(-130.0, 130.0), deck_y=85.0, lower_z=40.0, upper_z=95.0,
    pivot=(130.0, 100.0), claw_L=120.0, pad=(70.0, 50.0, 4.0), home_gap=150.0,
    muzzle=(60.0, 180.0), pitch_deg=12.0, barrel_len=150.0, barrel_od=50.0,
    ball_d=40.0, ball_mass_g=2.7, cube=120.0, cube_mass_g=80.0,
    mass_kg=1.9, psi_pick=-25.0, psi_carry=30.0,
)

# ================================================================================================ materials, joints
T = 4.0                 # clear cast acrylic (perspex), nominal; slots are drawn for T + SLOT_PLAY
SLOT_PLAY = 0.2
KERF = 0.15
M3_CLR = 3.4
M2_CLR = 2.4
M5_CLR = 5.2
TS_DEPTH, TS_NUT = 10.0, 6.0    # M3 x 12 T-slot through a 4 mm plate
TAB_H = T
SLOT_W = T + SLOT_PLAY
INSERT_HOLE = 4.0       # M3 x 4 heat-set insert (OD ~4.2) melted into a 4.0 hole
PETG_DENSITY = 1.27

LZ0, LZ1 = SPEC["lower_z"], SPEC["lower_z"] + T        # lower deck 40..44
UZ0, UZ1 = SPEC["upper_z"], SPEC["upper_z"] + T        # upper deck 95..99
DX0, DX1 = SPEC["deck_x"]
DY = SPEC["deck_y"]
AX_Z = SPEC["axle_z"]
PX, PZ = SPEC["pivot"]
WB2 = SPEC["wheelbase"] / 2                             # 80
TR2 = SPEC["track"] / 2                                 # 100
WHEELS = {"fl": (WB2, TR2), "fr": (WB2, -TR2), "rl": (-WB2, TR2), "rr": (-WB2, -TR2)}

# ------------------------------------------------------------------------------------------------ purchased-part datums
# 25GA-370 / JGA25-370 12 V 300 rpm gearmotor (~1:20 gearbox), no encoder. Datum from typical listings; sourced part:
# Seeed drawing gives the output shaft 9.8-11.5 mm from the gearbox face -> the CAD uses the shortest, 9.8
MOTOR = dict(gear_d=25.0, gear_l=19.0, can_d=24.4, can_l=31.0, end_l=3.0, shaft_d=4.0, shaft_flat=0.5, shaft_l=9.8,
             shaft_l_max=11.5,
             boss_d=7.0, boss_l=2.5, hole_pitch=17.0, mass=90.0)
# MG996R (standard size): as the AUTO bot (cad/tools/auto_geom.py)
MG996R = dict(case=(40.7, 19.7, 37.0), top=42.9, flange_l=54.5, flange_t=2.5, flange_z0=26.5, hole_dx=49.5,
              hole_dz=10.0, shaft_from_end=10.2, boss_d=13.0, boss_h=3.4, spline_d=5.9, horn_d=20.0, horn_d_max=25.0, horn_t=2.0,
              horn_pcd=14.0, horn_face_above_spline=2.5, mass=55.0, horn_mass=6.0)
# SG90 micro servo (same housing as the MG90S datum of the AUTO bot), plastic single-arm horn
SG90 = dict(case=(22.8, 12.2, 22.7), top=28.5, flange_l=32.2, flange_z0=15.6, flange_t=2.5, hole_dx=27.8,
            shaft_from_end=6.1, boss_d=11.8, boss_h=2.0, spline_d=4.8, mass=9.0)
# 130-size DC motor (FA-130 class): flat can 20 x 15, 25 long, dia 2 x 8 shaft (sourced part)
M130 = dict(can_w=20.0, can_t=15.0, can_l=25.0, boss_d=6.0, boss_l=1.5, shaft_d=2.0, shaft_l=8.0, end_l=3.0,
            mass=18.0)
L298N = dict(board=(43.0, 43.0, 1.6), hole=37.0, hole_slot=1.0, mass=33.0)   # 4 x dia 3 holes, pitch unpublished: 37
#                                                                    assumed, deck holes slotted +-1 mm radially
XL4015 = dict(board=(65.0, 37.0, 1.6), height=20.0, mass=30.0, compact=(51.6, 26.3))   # 5 A buck: room for the
#                                       65 x 37 CC/CV board (the compact 51.6 x 26.3 one fits too), foam tape + cable tie
MOSFET = dict(name="D4184", board=(35.0, 16.0, 1.6), mass=5.0)    # D4184 logic-level module, on foam tape
DIODE = dict(name="SR560", d=5.3, l=9.5, mass=1.0)                # external flyback diode across the flywheel motors
HC05 = dict(board=(37.3, 15.5, 1.6), mass=4.0)
MEGA_HOLES_BOARD = [(13.97, 2.54), (15.24, 50.8), (90.17, 50.8), (96.52, 2.54)]   # Rev3, 4 corner holes used
LIPO = dict(size=(105.0, 34.0, 25.0), mass=185.0)                  # 3S 2200 mAh 25C (SPEC ~105 x 34 x 25)
SWITCH = dict(cutout=(32.0, 25.0), bezel=(35.0, 28.0, 2.0), body=(31.0, 24.0, 25.0), mass=10.0)   # KCD4 16 A rocker
#                                       (~32 x 25, 25 deep); 35 mm of depth is free under the deck
BEARING = dict(name="625ZZ", od=16.0, id=5.0, w=5.0, mass=4.5)
O_RING_WHEEL = dict(name="metric 76 x 3.5 NBR70", cs=3.5, id=76.0)
O_RING_FLY = dict(name="metric 42 x 3.5 NBR70", cs=3.5, id=42.0)
TUBE = dict(name="clear acrylic (PMMA) tube 50 OD x 46 ID (2 mm wall)", od=50.0, id=46.0, density=1.19,
            alt="50 mm uPVC pressure pipe, OD 50, ID ~45.5", alt_id=45.5)
CUBE_MASS = SPEC["cube_mass_g"]

# ================================================================================================ drive + wheels
WHEEL_R = SPEC["wheel_d"] / 2               # 42.5
W_Y0, W_Y1 = TR2 - 17.5, TR2 + 17.5         # rim 82.5..117.5 (left wheels)
RIM_LAND_R = WHEEL_R - O_RING_WHEEL["cs"] + 1.0   # 39.97: rim land; O-rings sit in 1.0 mm deep grooves
GROOVE_R = WHEEL_R - O_RING_WHEEL["cs"]           # 38.97
GROOVE_W = 3.8
GROOVES_Y = (86.0, 93.0, 100.0, 107.0, 114.0)     # O-ring centres (left wheels)
RIM_IN_R = 36.0                              # rim inner radius: the motor clamp nests inside the wheel
WEB_Y0 = 113.5                               # web y 113.5..117.5
WEB_HOLES = (6, 25.0, 7.0)                   # n lightening holes, pitch radius, hole radius
HUB_R, HUB_Y0 = 9.0, 104.0                   # hub r 9 from y 104 (0.5 off the clamp face plate) to the web
WHEEL_BORE_R, WHEEL_BORE_FLAT = 2.05, 1.55   # 4 mm D bore: r 2.05, flat 1.55 from the axis (shaft flat at 1.5)
WHEEL_BORE_Y1 = 112.5                        # blind bore: takes the longest shaft (11.5 -> y 112.5)
GRUB_Y = 107.0                               # M3 x 6 grub (+z) on the flat, M3 nut in a trap open at the hub face:
#                                              grub y 105.5..108.5 is on the 9.8 mm shaft (y 101..110.8)
GEARFACE_Y = 101.0                           # 25GA-370 gearbox output face |y|
SHAFT_Y = (GEARFACE_Y, GEARFACE_Y + MOTOR["shaft_l"])                  # 101..113
GEAR_Y0 = GEARFACE_Y - MOTOR["gear_l"]                                 # 82
CAN_Y0 = GEAR_Y0 - MOTOR["can_l"]                                      # 51
END_Y0 = CAN_Y0 - MOTOR["end_l"]                                       # 48
# motor clamp (PETG, two halves: cap above / cradle below the lower deck; the deck is clamped between them)
DECK_NOTCH_Y = 81.5                          # lower deck |y| limit beside the wheels
MOTOR_SLOT_HW = 13.0                         # lower deck motor slot half width (x)
MOTOR_SLOT_Y0 = 44.5
MC_DECK = dict(hw=22.0, y0=48.0, y1=82.0)    # deck part of the clamp (x half width, y range)
MC_CLAMP = dict(hw=21.0, y0=82.0, y1=GEARFACE_Y)   # gearbox clamp beyond the deck
MC_FACE = dict(hw=10.0, y0=GEARFACE_Y, y1=GEARFACE_Y + 2.5)   # face plate (2 x M3 into the gearbox face)
MC_TOP, MC_BOT = 58.0, 27.0                  # cap top z, cradle bottom z (3 mm over the can bore)
MC_SPLIT = (AX_Z - 0.25, AX_Z + 0.25)        # 0.5 mm clamp gap beyond the deck (cradle top / cap bottom)
MC_BOLTS_DECK = [(19.0, 54.0), (-19.0, 54.0), (19.0, 75.0), (-19.0, 75.0)]   # (dx, |y|): M3 x 30 through deck
MC_BOLTS_CLAMP = [(17.0, 92.0), (-17.0, 92.0)]                               # M3 x 30 cap + cradle
GEAR_BORE_R, CAN_BORE_R = 12.6, 12.3

# ================================================================================================ structure
CHEEK_R_Y = (-37.4, -33.4)                   # right claw cheek (MG996R lift servo flange on its outer face)
CHEEK_L_Y = (31.0, 35.0)                     # left claw cheek (stationary M5 bolt, arc slot = hard stops)
CHEEK_X0 = 84.0
CHEEK_TOP = 120.0
CHEEK_LOW = 84.0                             # lower edge of the part ahead of the deck front
CHEEK_R_X1, CHEEK_L_X1 = 169.0, 146.0
UPPER_NOTCH = (112.0, -67.0, 48.0)           # upper deck front notch x0, y0, y1 (claw arm, cheeks, lift servo, M5 nut)
CHEEK_BOTTOM = [("tab", 92.0, 10.0), ("tslot", 107.0), ("tab", 122.0, 10.0)]   # x on the lower deck
CHEEK_TOPF = [("tab", 92.0, 8.0), ("tslot", 104.0)]                            # x under the upper deck
SIDE_WALL_Y = (77.0, 81.0)
SIDE_WALL_X = (-34.0, 34.0)
SIDE_FEATS = [("tab", -20.0, 10.0), ("tslot", 0.0), ("tab", 20.0, 10.0)]      # x, both long edges
COLUMNS = [(-122.0, 62.0), (-122.0, -62.0)]
COLUMN_R = 5.0

# ================================================================================================ electronics
BATTERY = dict(x0=-62.0, z0=LZ1 + 1.0)       # along x, centred y, on 1 mm foam
STRAP_X = (-21.0, 1.0)                        # lower deck strap slots (x range), |y| 19..22
L298N_C = [(-22.0, 45.0), (-22.0, -45.0)]    # left pair / right pair drivers on the lower deck
L298N_SPACER = 3.0                            # local M3 nylon spacers: 3 high, OD 7
SPACER_OD = 7.0
BUCK_XY = (42.0, -84.0)                       # XL4015 board corner (x0, y0) on the UPPER deck, board along x
FUSE_XY = (8.0, -32.0, 48.0, -22.0)           # inline blade fuse holder + XT60 (x0, y0, x1, y1) on the lower deck
MEGA_X0, MEGA_Y0 = 2.0, -26.65                # Mega board corner (bx along x, USB end at x0)
MEGA_STANDOFF = 6.0
HC05_XY = (40.0, 32.0)                        # HC-05 breakout corner on the upper deck (along x)
MOSFET_XY = (5.0, -62.0)                      # D4184 module corner on the upper deck (along x)
DIODE_XY = (17.0, -43.0)                      # SR560 flyback diode (along x) beside it, wired across the motors
SWITCH_XY = (-108.0, 57.0)                    # rocker cut-out corner (x0, y0): 32 along x, 25 along y
UP_PASSAGES = [((-28.0, 42.0), (-12.0, 42.0), 9.0), ((-28.0, -42.0), (-12.0, -42.0), 9.0),
               ((62.0, -42.0), (72.0, -42.0), 7.0), ((100.0, -42.5), (106.0, -42.5), 7.0),
               ((-70.0, 64.0), (-58.0, 64.0), 9.0)]
LOW_PASSAGES = [((52.0, -6.0), (52.0, 6.0), 9.0)]   # vertical obround (battery / fuse leads to the switch)
LOW_WINDOWS = [(62.0, 100.0, -24.0, 24.0), (-100.0, -68.0, -24.0, 24.0)]   # lightening + cable windows
UP_WINDOWS = [(-110.0, -40.0, -18.0, 18.0)]                                  # under the breech, between the plates

# ================================================================================================ claw lift (pivot)
LIFT_SOFT = (-30.0, 35.0)                    # firmware (joints_manual.h LIFT)
LIFT_HARD = (-33.0, 38.0)                    # CAD hard stops (arc slot in the left cheek)
GAP_SOFT = (105.0, 155.0)
GAP_HARD = (103.0, 157.0)                    # rack end stops: carriage on the head cheeks / on the rod end blocks
ARM_PLATE_Y = (17.0, 21.0)                   # |y| of both arm side plates
HORN_Y = (-23.0, -21.0)                      # lift MG996R aluminium disc horn (face against the right arm plate)
LIFT_SPLINE_TOP_Y = HORN_Y[1] - MG996R["horn_face_above_spline"]          # -23.5 (horn face -21 on the arm plate)
LIFT_CASE_Y = (LIFT_SPLINE_TOP_Y - MG996R["top"], LIFT_SPLINE_TOP_Y - MG996R["top"] + MG996R["case"][2])  # -66.4..-29.4
LIFT_FLANGE_Y = (LIFT_CASE_Y[0] + MG996R["flange_z0"], LIFT_CASE_Y[0] + MG996R["flange_z0"] + MG996R["flange_t"])
LIFT_CASE_X = (PX - MG996R["shaft_from_end"], PX - MG996R["shaft_from_end"] + MG996R["case"][0])        # 119.8..160.5
ARM_END_R = 16.0                             # arm plate round end about the pivot
ARM_BAR = 10.0                               # arm plate half height
HUB_L_Y = (21.0, 27.0)                       # printed left hub: lip 21..22, 625ZZ 22..27
BEARING_Y = (22.0, 27.0)
HUB_R = 16.0
SLEEVE_Y = (27.0, 31.0)
STOP_R = 12.0                                # stop pin (M3 + printed dia 5 sleeve) radius, at local 90 deg
STOP_SLEEVE = dict(r=2.5, bore=1.3, l=10.0)  # PETG sleeve dia 5 x 10, 2.6 bore: the M3 self-taps into it
HUB_SCREWS = (210.0, 330.0)                  # M3 into heat-set inserts in the hub, local angles at r STOP_R
STOP_SLOT = dict(r=STOP_R, a0=90.0 + LIFT_HARD[0], a1=90.0 + LIFT_HARD[1], w=5.4)   # 57..128 deg
SPACER_X = (146.0, 153.0)                    # printed arm spacer between the plates (2 x M3 x 45)
SPACER_BOLTS = [(149.5, PZ - 6.0), (149.5, PZ + 6.0)]

# ================================================================================================ claw head + fingers
CLAW_PINION = dict(z=20)                     # module 1, pitch r 10 (joints_manual.h CLAW_R_PINION)
GEAR_M = 1.0
BACKLASH = 0.12
R_PINION = GEAR_M * CLAW_PINION["z"] / 2     # 10
RACK_ADDENDUM = 1.0                          # < r sin^2(20) = 1.17: no interference with the 20 T pinion
# claw MG996R along +x, shaft at (y 0, z 100); aluminium disc horn x 197..199, pinion boss 199..204.6, gear 205..213
CLAW_HORN_X = (197.0, 199.0)
CLAW_SPLINE_TOP_X = CLAW_HORN_X[1] - MG996R["horn_face_above_spline"]           # 196.5
CLAW_CASE_X = (CLAW_SPLINE_TOP_X - MG996R["top"], CLAW_SPLINE_TOP_X - MG996R["top"] + MG996R["case"][2])  # 153.6..190.6
CLAW_FLANGE_X = (CLAW_CASE_X[0] + MG996R["flange_z0"], CLAW_CASE_X[0] + MG996R["flange_z0"] + MG996R["flange_t"])
CLAW_CASE_Z = (PZ - MG996R["shaft_from_end"], PZ - MG996R["shaft_from_end"] + MG996R["case"][0])       # 89.8..130.5
PIN_BOSS = (199.0, 204.6, 12.0)              # pinion boss x0, x1, r (4 x M3 countersunk into the tapped horn)
PIN_X0, PIN_X1 = 204.6, 213.0                # gear teeth x (racks 205..213)
RACK_X = (205.0, 213.0)
HEAD_X0, HEAD_X1 = CLAW_FLANGE_X[1], 216.0   # servo strip back face (flange top) .. head front
HEAD_STRIP_T = 4.0
HEAD_Z = (72.0, 128.0)
STRIP_Z = (72.0, 139.0)                      # servo mounting strip (|y| <= 17), up to the upper flange screw
HEAD_STRIP = 17.0
CHEEK_IN, CENTRE_HALF = 25.5, 37.5           # head cheeks |y| 25.5..37.5: rod sockets + closing stop
RACK_WINDOW = (204.7, 213.3, 83.45, 116.55)
TUBE_Z = (RACK_WINDOW[2] - 2.0, RACK_WINDOW[3] + 2.0)
WINDOW_BOX_X0 = 200.0
LUG_Y = (11.0, 17.0)
LUG_X0 = 158.0
LUG_SCREWS_X = (164.0, 176.0)
ROD_X, ROD_Z, ROD_D = 205.5, (77.0, 123.0), 4.0
END_BLOCK = (82.5, 88.5)                     # rod end blocks |y| (opening stop)
END_X = (200.0, 211.0)
CARRIAGE_X = (196.0, 215.0)
CARRIAGE_IN, CARRIAGE_OUT = 14.0, 4.0        # carriage spans gap/2 - 14 .. gap/2 + 4
RACK_LEN = 73.0
RACK_POCKET = 12.0
GRIP_C = (PX + SPEC["claw_L"], PZ)           # (250, 100)
PAD_X = (GRIP_C[0] - 35.0, GRIP_C[0] + 35.0)  # 215..285
PAD_Z = (PZ - 25.0, PZ + 25.0)               # 75..125
CUBE_IN_CLAW_A = CARRIAGE_X[1] + SPEC["cube"] / 2 - PX   # 145: the cube sits against the head front, centre a = 145


def rack_pitch_z(side):
    """Pitch line of the left (+1, above the pinion, teeth down) / right (-1) rack."""
    return PZ + side * R_PINION


# ================================================================================================ launcher (local frame)
PITCH = math.radians(SPEC["pitch_deg"])
C12, S12 = math.cos(PITCH), math.sin(PITCH)
MUZZLE = SPEC["muzzle"]


def L2W(u, y, w):
    """Launcher frame -> robot frame."""
    return (MUZZLE[0] + u * C12 - w * S12, y, MUZZLE[1] + u * S12 + w * C12)


def W2L(x, y, z):
    dx, dz = x - MUZZLE[0], z - MUZZLE[1]
    return (dx * C12 + dz * S12, y, -dx * S12 + dz * C12)


BORE_R = 22.0                                # printed breech bore (ball dia 40: 2 mm radial clearance); tube bore 46
BARREL_U = (-SPEC["barrel_len"], 0.0)        # bore from the breech (u -150) to the muzzle
TUBE_U = (-86.0, 0.0)                        # purchased tube 86 long; the printed breech carries the bore -150..-86
SOCKET_U = (-86.0, -74.0)
SOCKET_R = (25.2, 28.5)
FRONT_CYL_U = (-100.0, -74.0)
SPINE_U = (-188.0, -100.0)
SPINE_HW = 26.0
SPINE_W = (-23.0, 25.0)
FLANGE_HW = 30.0                             # spine base flange over the launcher plates (w -23..-20)
FLANGE_W = (-23.0, -20.0)
CHAMBER_U = (SPINE_U[0] - 1.0, -130.0)
CHAMBER_HW = 22.0
CHAMBER_W = (-20.0, 22.0)                    # floor w -20: the ball (r 20) rides centred on the axis
ROOF_W = (22.0, 25.0)
KEEL_SLOT = (4.2, (SPINE_U[0] - 1.0, -128.0))   # floor slot half width, u range (slider keel)
HOPPER_U = -132.0                            # hopper axis (perpendicular to the barrel, along w)
HOPPER_W = (25.0, 105.0)                     # tube 80 long: 2 balls + 1 in the chamber
HOPPER_SOCKET_W = (25.0, 37.0)
NIP_U = -110.0                               # flywheel centre plane: the ball is gripped here
FW_R = 25.0                                  # flywheel tread radius (50 mm flywheels)
FW_SQUEEZE = 3.5                             # total squeeze on the 40 mm ball
FW_Y = SPEC["ball_d"] / 2 + FW_R - FW_SQUEEZE / 2   # 43.25 flywheel axis |y|
FW_LAND_R = FW_R - O_RING_FLY["cs"] + 1.0    # 22.47
FW_GROOVE_R = FW_R - O_RING_FLY["cs"]        # 21.47
FW_GROOVES_W = (-2.6, 2.6)
FW_RIM_W = (-5.0, 5.0)
FW_HUB = dict(r=5.0, w0=-8.5, bore_r=0.95)   # hub below the rim on the motor shaft (press fit on dia 2)
FW_WEB = dict(r_in=17.5, t=3.0)              # rim ring r 17.5..22.5 + 3 mm web
WHEEL_SLOT = dict(u=(-137.0, -88.0), w=(-6.5, 6.5), y_in=15.0)
POD = dict(u=(NIP_U - 14.0, NIP_U + 14.0), y=(FW_Y - 12.0, FW_Y + 12.0), w=(-37.0, -9.5))
POD_POCKET = (20.4, 15.4)                    # 130 motor can 20 x 15 (+0.4)
POD_LIP_W = -11.5                            # motor face (can end) against the pocket ceiling
POD_CAP_W = (-40.0, -37.0)                   # cap presses on the can end (w -36.5)
BRIDGE = dict(y=(SPINE_HW, FW_Y - 12.0), w=(-20.0, -9.5))
# feeder: SG90 + scotch-yoke pin driving the slider (pusher + gate)
SLIDER = dict(len=30.0, hw=15.0, w=(-20.0, 21.5), keel_hw=4.0, keel_w=(-22.8, -20.0), pin_from_face=12.0)
FACE_REST = HOPPER_U - BORE_R                # -154: slider face at rest = hopper outlet rear edge
FEED_REST, FEED_PUSH = 20.0, 110.0           # servo degrees (joints_manual.h FEED_REST / FEED_PUSH)
HORN_PIN_R = 14.0                            # pin in the horn hole at r 14


def horn_phi(servo_deg):
    """Horn pin angle in the (u, w) plane, from +u towards +w: rest 20 deg -> 135, push 110 deg -> 45."""
    return 155.0 - servo_deg


FEED_SHAFT = (FACE_REST - SLIDER["pin_from_face"] - HORN_PIN_R * math.cos(math.radians(horn_phi(FEED_REST))), -13.5)
STROKE = HORN_PIN_R * (math.cos(math.radians(horn_phi(FEED_PUSH))) - math.cos(math.radians(horn_phi(FEED_REST))))
FACE_PUSH = FACE_REST + STROKE               # -134.2
PIN_SLOT_W = (FEED_SHAFT[1] + HORN_PIN_R * math.sin(math.radians(45.0)) - 1.2, FEED_SHAFT[1] + HORN_PIN_R + 1.2)
WALL_WINDOW = (FEED_SHAFT[0] - HORN_PIN_R * 0.7071 - 2.0, FEED_SHAFT[0] + HORN_PIN_R * 0.7071 + 2.0,
               PIN_SLOT_W[0], PIN_SLOT_W[1])
FEED_HORN_Y = (-30.0, -28.5)                 # horn arm plane (pin points +y through the wall window); its
                                             # screw head (1.3) clears the spine side face (y -26) by 1.2
FEED_SPLINE_TOP_Y = -32.5
FEED_CASE_Y = (FEED_SPLINE_TOP_Y - SG90["top"], FEED_SPLINE_TOP_Y - SG90["top"] + SG90["case"][2])     # -59..-36.3
FEED_FLANGE_Y = (FEED_CASE_Y[0] + SG90["flange_z0"], FEED_CASE_Y[0] + SG90["flange_z0"] + SG90["flange_t"])
FEED_CASE_U = (FEED_SHAFT[0] + SG90["shaft_from_end"] - SG90["case"][0], FEED_SHAFT[0] + SG90["shaft_from_end"])
SERVO_BRACKET = dict(u=(-180.0, -142.0), y=(FEED_FLANGE_Y[1], FEED_FLANGE_Y[1] + 4.0), w=(-23.0, -5.0))
SHELF = dict(u=(-182.0, -140.0), y=(-FLANGE_HW, FEED_FLANGE_Y[1]), w=FLANGE_W)
# launcher plates (acrylic, |y| 26..30) carry the spine flange on their sloped top edge (w = -23)
LPLATE_Y = (26.0, 30.0)
LPLATE_TOP = [("tab", 12.0, 10.0), ("tslot", 45.0), ("tab", 78.0, 10.0)]   # s from the front end (u -100)
LPLATE_BOTTOM = [("tab", -108.0, 10.0), ("tslot", -78.0), ("tab", -48.0, 10.0)]   # x on the upper deck
LPLATE_TAB_H = 3.0                           # = flange thickness


LPLATE_GAP = 0.05                            # plate top edge 0.05 under the flange (no coincident tilted faces)


def lplate_corners():
    """World (x, z) of the plate's sloped top edge ends: rear (u -188) and front (u -100) at w -23.05."""
    r = L2W(SPINE_U[0], 0, FLANGE_W[0] - LPLATE_GAP)
    f = L2W(SPINE_U[1], 0, FLANGE_W[0] - LPLATE_GAP)
    return (r[0], r[2]), (f[0], f[2])


# ================================================================================================ plates
def _arc_pts(c, r, a0, a1, n):
    return [(c[0] + r * math.cos(math.radians(a0 + (a1 - a0) * k / n)),
             c[1] + r * math.sin(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]


def tab_slot(cu, cv, along_u, length):
    lw, tw = length + SLOT_PLAY, SLOT_W
    if along_u:
        return rect_loop(cu - lw / 2, cv - tw / 2, cu + lw / 2, cv + tw / 2)
    return rect_loop(cu - tw / 2, cv - lw / 2, cu + tw / 2, cv + lw / 2)


def cheek_yc(side):
    ys = CHEEK_L_Y if side > 0 else CHEEK_R_Y
    return (ys[0] + ys[1]) / 2


def mega_holes():
    return [(MEGA_X0 + bx, MEGA_Y0 + by) for bx, by in MEGA_HOLES_BOARD]


def l298n_holes(with_dir=False):
    h = L298N["hole"] / 2
    out = []
    for cx, cy in L298N_C:
        for sx in (1, -1):
            for sy in (1, -1):
                q = (cx + sx * h, cy + sy * h)
                out.append((q, (sx * 0.7071067811865476, sy * 0.7071067811865476)) if with_dir else q)
    return out


def slot_loop(c, d, half, w, n=12):
    """Closed slot (polyline) centred on c along the unit direction d: centres c +- half*d, width w."""
    r = w / 2
    a0 = math.degrees(math.atan2(d[1], d[0]))
    e1 = (c[0] + half * d[0], c[1] + half * d[1])
    e0 = (c[0] - half * d[0], c[1] - half * d[1])
    pts = [(e1[0] + r * math.cos(math.radians(a0 - 90 + 180 * k / n)), e1[1] + r * math.sin(math.radians(a0 - 90 + 180 * k / n)))
           for k in range(n + 1)]
    pts += [(e0[0] + r * math.cos(math.radians(a0 + 90 + 180 * k / n)), e0[1] + r * math.sin(math.radians(a0 + 90 + 180 * k / n)))
            for k in range(n + 1)]
    return poly_from_points(pts)


def motor_bolts():
    """Lower-deck holes of the 4 motor clamps (through cap, deck, cradle)."""
    out = []
    for x_w, y_w in WHEELS.values():
        s = 1 if y_w > 0 else -1
        for dx, yy in MC_BOLTS_DECK:
            out.append((x_w + dx, s * yy))
    return out


def lower_deck():
    p = Plate("lower_deck", 1, "4 mm: 4 motor clamps (slots for the coaxial motors), cheeks, side walls, battery, "
                               "2 x L298N, fuse")
    ny, sy = DECK_NOTCH_Y, MOTOR_SLOT_Y0
    hw = MOTOR_SLOT_HW
    pts = [(DX0, -ny), (-WB2 - hw, -ny), (-WB2 - hw, -sy), (-WB2 + hw, -sy), (-WB2 + hw, -ny), (-35.5, -ny),
           (-35.5, -DY), (35.5, -DY), (35.5, -ny), (WB2 - hw, -ny), (WB2 - hw, -sy), (WB2 + hw, -sy), (WB2 + hw, -ny),
           (DX1, -ny), (DX1, ny), (WB2 + hw, ny), (WB2 + hw, sy), (WB2 - hw, sy), (WB2 - hw, ny), (35.5, ny),
           (35.5, DY), (-35.5, DY), (-35.5, ny), (-WB2 + hw, ny), (-WB2 + hw, sy), (-WB2 - hw, sy), (-WB2 - hw, ny),
           (DX0, ny)]
    fil = {}
    for i, q in enumerate(pts):
        if q in ((DX0, -ny), (DX1, -ny), (DX1, ny), (DX0, ny)):
            fil[i] = 5.0
        elif q in ((-35.5, -DY), (35.5, -DY), (35.5, DY), (-35.5, DY)):
            fil[i] = 3.0
    p.outer = polyline_loop(pts, fil)
    for q in motor_bolts():
        p.circles.append((q, M3_CLR / 2))
    for side in (1, -1):
        yc = cheek_yc(side)
        for f in CHEEK_BOTTOM:
            if f[0] == "tab":
                p.inner.append(tab_slot(f[1], yc, True, f[2]))
            else:
                p.circles.append(((f[1], yc), M3_CLR / 2))
        ys = side * (SIDE_WALL_Y[0] + SIDE_WALL_Y[1]) / 2
        for f in SIDE_FEATS:
            if f[0] == "tab":
                p.inner.append(tab_slot(f[1], ys, True, f[2]))
            else:
                p.circles.append(((f[1], ys), M3_CLR / 2))
    for q in COLUMNS:
        p.circles.append((q, M3_CLR / 2))
    for q, d in l298n_holes(with_dir=True):           # radial slots: +-1 mm on the unpublished 37 mm pitch
        p.inner.append(slot_loop(q, d, L298N["hole_slot"], M3_CLR))
    for s in (1, -1):
        p.inner.append(rect_loop(STRAP_X[0], min(s * 19.0, s * 22.0), STRAP_X[1], max(s * 19.0, s * 22.0)))
    for (x0, y0), (x1, y1), w in LOW_PASSAGES:
        p.inner.append(obround_v_loop_safe((x0, y0), (x1, y1), w))
    for x0, x1, y0, y1 in LOW_WINDOWS:
        p.inner.append(polyline_loop([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], {0: 4, 1: 4, 2: 4, 3: 4}))
    return p


def obround_v_loop_safe(c0, c1, w):
    from fablib import obround_v_loop
    return obround_v_loop(c0, c1, w)


def upper_deck():
    p = Plate("upper_deck", 1, "4 mm: launcher plates, Arduino Mega + HC-05, D4184 + SR560, XL4015, rocker switch; front "
                               "notch for the claw arm, cheeks and lift servo")
    nx, ny0, ny1 = UPPER_NOTCH
    pts = [(DX0, -DY), (DX1, -DY), (DX1, ny0), (nx, ny0), (nx, ny1), (DX1, ny1), (DX1, DY), (DX0, DY)]
    p.outer = polyline_loop(pts, {0: 5.0, 1: 5.0, 2: 2.0, 5: 2.0, 6: 5.0, 7: 5.0})
    for side in (1, -1):
        yc = cheek_yc(side)
        for f in CHEEK_TOPF:
            if f[0] == "tab":
                p.inner.append(tab_slot(f[1], yc, True, f[2]))
            else:
                p.circles.append(((f[1], yc), M3_CLR / 2))
        ys = side * (SIDE_WALL_Y[0] + SIDE_WALL_Y[1]) / 2
        for f in SIDE_FEATS:
            if f[0] == "tab":
                p.inner.append(tab_slot(f[1], ys, True, f[2]))
            else:
                p.circles.append(((f[1], ys), M3_CLR / 2))
        yl = side * (LPLATE_Y[0] + LPLATE_Y[1]) / 2
        for f in LPLATE_BOTTOM:
            if f[0] == "tab":
                p.inner.append(tab_slot(f[1], yl, True, f[2]))
            else:
                p.circles.append(((f[1], yl), M3_CLR / 2))
    for q in COLUMNS:
        p.circles.append((q, M3_CLR / 2))
    for h in mega_holes():
        p.circles.append((h, M3_CLR / 2))
    sx, sy = SWITCH_XY
    cw, ch = SWITCH["cutout"]
    p.inner.append(rect_loop(sx, sy, sx + cw, sy + ch))
    for a, b, w in UP_PASSAGES:
        p.inner.append(obround_loop(a, b, w))
    for x0, x1, y0, y1 in UP_WINDOWS:
        p.inner.append(polyline_loop([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], {0: 4, 1: 4, 2: 4, 3: 4}))
    return p


def _cheek_edges(x1, side):
    bf = [("tab", f[1] - CHEEK_X0, f[2], TAB_H) if f[0] == "tab" else ("tslot", f[1] - CHEEK_X0, TS_DEPTH, TS_NUT)
          for f in CHEEK_BOTTOM]
    nx = UPPER_NOTCH[0]
    tf = [("tab", nx - f[1], f[2], TAB_H) if f[0] == "tab" else ("tslot", nx - f[1], TS_DEPTH, TS_NUT)
          for f in CHEEK_TOPF]
    e = [Edge((CHEEK_X0, LZ1), (DX1, LZ1), bf), Edge((DX1, LZ1), (DX1, CHEEK_LOW)), Edge((DX1, CHEEK_LOW), (x1, CHEEK_LOW)),
         Edge((x1, CHEEK_LOW), (x1, CHEEK_TOP)), Edge((x1, CHEEK_TOP), (nx, CHEEK_TOP)), Edge((nx, CHEEK_TOP), (nx, UZ0)),
         Edge((nx, UZ0), (CHEEK_X0, UZ0), tf), Edge((CHEEK_X0, UZ0), (CHEEK_X0, LZ1))]
    return outline(e, {3: 6.0, 4: 6.0, 5: 4.0})


def lift_flange_holes():
    xc = (LIFT_CASE_X[0] + LIFT_CASE_X[1]) / 2
    return [(xc + sx * MG996R["hole_dx"] / 2, PZ + sz * MG996R["hole_dz"] / 2) for sx in (1, -1) for sz in (1, -1)]


def cheek_r():
    p = Plate("cheek_r", 1, "right claw cheek: MG996R lift servo through the window, flange on the outer face (4 x M3)")
    p.outer = _cheek_edges(CHEEK_R_X1, -1)
    x0, x1 = LIFT_CASE_X
    hz = MG996R["case"][1] / 2
    p.inner.append(rect_loop(x0 - 0.3, PZ - hz - 0.3, x1 + 0.3, PZ + hz + 0.3))
    for q in lift_flange_holes():
        p.circles.append((q, M3_CLR / 2))
    p.inner.append(obround_loop((92.0, 70.0), (110.0, 70.0), 10.0))     # lift-servo / claw-servo leads
    return p


def cheek_l():
    p = Plate("cheek_l", 1, "left claw cheek: stationary M5 pivot bolt, arc slot = lift hard stops (-33 / +38 deg)")
    p.outer = _cheek_edges(CHEEK_L_X1, 1)
    p.circles.append(((PX, PZ), M5_CLR / 2))
    s = STOP_SLOT
    p.inner.append(poly_from_points(arc_slot_points((PX, PZ), s["r"], s["a0"], s["a1"], s["w"])))
    p.inner.append(obround_loop((92.0, 70.0), (110.0, 70.0), 10.0))
    return p


def side_wall():
    p = Plate("side_wall", 2, "side walls between the decks (identical): tab-and-slot + M3 T-slots, cable window")
    x0, x1 = SIDE_WALL_X
    bf = [("tab", f[1] - x0, f[2], TAB_H) if f[0] == "tab" else ("tslot", f[1] - x0, TS_DEPTH, TS_NUT) for f in SIDE_FEATS]
    tf = [("tab", x1 - f[1], f[2], TAB_H) if f[0] == "tab" else ("tslot", x1 - f[1], TS_DEPTH, TS_NUT) for f in SIDE_FEATS]
    e = [Edge((x0, LZ1), (x1, LZ1), bf), Edge((x1, LZ1), (x1, UZ0)), Edge((x1, UZ0), (x0, UZ0), tf),
         Edge((x0, UZ0), (x0, LZ1))]
    p.outer = outline(e)
    p.inner.append(polyline_loop([(-26.0, 55.0), (26.0, 55.0), (26.0, 84.0), (-26.0, 84.0)], {0: 4, 1: 4, 2: 4, 3: 4}))
    return p


def launcher_plate():
    p = Plate("launcher_plate", 2, "launcher plates (identical): carry the breech block on the sloped top edge "
                                   "(tabs + M3 T-slot), tabs + T-slot into the upper deck")
    (xr, zr), (xf, zf) = lplate_corners()
    bf = [("tab", f[1] - xr, f[2], TAB_H) if f[0] == "tab" else ("tslot", f[1] - xr, TS_DEPTH, TS_NUT)
          for f in LPLATE_BOTTOM]
    tf = [("tab", f[1], f[2], LPLATE_TAB_H + LPLATE_GAP) if f[0] == "tab" else ("tslot", f[1], TS_DEPTH, TS_NUT)
          for f in LPLATE_TOP]
    e = [Edge((xr, UZ1), (xf, UZ1), bf), Edge((xf, UZ1), (xf, zf)), Edge((xf, zf), (xr, zr), tf),
         Edge((xr, zr), (xr, UZ1))]
    p.outer = outline(e, {2: 3.0, 3: 3.0})
    p.inner.append(polyline_loop([(-70.0, 106.0), (-50.0, 106.0), (-50.0, 114.0), (-70.0, 114.0)],
                                 {0: 3, 1: 3, 2: 3, 3: 3}))
    return p


def lplate_top_u(s):
    """u (launcher frame) of a feature s mm behind the front end of the plate's top edge."""
    return SPINE_U[1] - s


def _arm_outline():
    xt = PX + math.sqrt(ARM_END_R ** 2 - ARM_BAR ** 2)
    a = math.degrees(math.asin(ARM_BAR / ARM_END_R))
    loop = polyline_loop([(xt, PZ - ARM_BAR), (HEAD_X0, PZ - ARM_BAR), (HEAD_X0, PZ + ARM_BAR), (xt, PZ + ARM_BAR)],
                         {1: 3.0, 2: 3.0})
    assert loop[-1][0] == "L"
    loop[-1] = ("A", (PX, PZ), ARM_END_R, a, 360.0 - a)
    return loop


def _arm_common(p):
    for q in SPACER_BOLTS:
        p.circles.append((q, M3_CLR / 2))
    for x in LUG_SCREWS_X:
        p.circles.append(((x, PZ), M3_CLR / 2))
    for x in (156.0,):
        for dz in (-6.5, 6.5):
            p.circles.append(((x, PZ + dz), 1.25))        # cable-tie holes (claw servo lead)


def horn_holes():
    r = MG996R["horn_pcd"] / 2
    return [(PX + r * math.cos(math.radians(45 + 90 * k)), PZ + r * math.sin(math.radians(45 + 90 * k)))
            for k in range(4)]


def polar(a_deg, r=STOP_R):
    return (PX + r * math.cos(math.radians(a_deg)), PZ + r * math.sin(math.radians(a_deg)))


def arm_plate_r():
    p = Plate("arm_plate_r", 1, "right arm plate: bolted to the lift MG996R aluminium disc horn (4 x M3, PCD 14)")
    p.outer = _arm_outline()
    p.circles.append(((PX, PZ), 3.5))                  # horn screw head + driver
    for q in horn_holes():
        p.circles.append((q, M3_CLR / 2))
    _arm_common(p)
    return p


def arm_plate_l():
    p = Plate("arm_plate_l", 1, "left arm plate: carries the printed 625ZZ hub (2 x M3) and the stop pin")
    p.outer = _arm_outline()
    p.circles.append(((PX, PZ), 6.5))                  # the stationary bolt head / washer turn inside it
    for a in HUB_SCREWS + (90.0,):
        p.circles.append((polar(a), M3_CLR / 2))
    _arm_common(p)
    return p


def plates():
    return [lower_deck(), upper_deck(), cheek_l(), cheek_r(), side_wall(), launcher_plate(), arm_plate_l(),
            arm_plate_r()]


def placements():
    """(plate, instance, link, origin, x_dir, y_dir): sketch (u, v) -> origin + u x_dir + v y_dir; extrude T along
    x_dir x y_dir."""
    return [
        ("lower_deck", "", "chassis", (0, 0, LZ0), (1, 0, 0), (0, 1, 0)),
        ("upper_deck", "", "chassis", (0, 0, UZ0), (1, 0, 0), (0, 1, 0)),
        ("cheek_l", "", "chassis", (0, CHEEK_L_Y[1], 0), (1, 0, 0), (0, 0, 1)),
        ("cheek_r", "", "chassis", (0, CHEEK_R_Y[1], 0), (1, 0, 0), (0, 0, 1)),
        ("side_wall", "l", "chassis", (0, SIDE_WALL_Y[1], 0), (1, 0, 0), (0, 0, 1)),
        ("side_wall", "r", "chassis", (0, -SIDE_WALL_Y[0], 0), (1, 0, 0), (0, 0, 1)),
        ("launcher_plate", "l", "chassis", (0, LPLATE_Y[1], 0), (1, 0, 0), (0, 0, 1)),
        ("launcher_plate", "r", "chassis", (0, -LPLATE_Y[0], 0), (1, 0, 0), (0, 0, 1)),
        ("arm_plate_l", "", "claw_arm", (0, ARM_PLATE_Y[1], 0), (1, 0, 0), (0, 0, 1)),
        ("arm_plate_r", "", "claw_arm", (0, -ARM_PLATE_Y[0], 0), (1, 0, 0), (0, 0, 1)),
    ]


# ================================================================================================ gear profiles
def pinion_profile():
    """20 T in the (y, z) plane about (0, 100), a tooth pointing up (+z, into the left rack's gap) at home."""
    return gear_points(CLAW_PINION["z"], GEAR_M, backlash=BACKLASH, centre=(0.0, PZ), phase_deg=90.0)


def rack_profile_left():
    """Left finger rack in the (y, z) plane at home (gap 150): teeth down, pitch line z 110, a gap centred at y 0.
    Spans y from the carriage inner face + pocket (73) down to 61 - 73 = -12."""
    y_in = SPEC["home_gap"] / 2 - CARRIAGE_IN       # 61
    return rack_points(y_in - RACK_LEN, y_in + RACK_POCKET, rack_pitch_z(+1), -1, 5.0, GEAR_M, backlash=BACKLASH,
                       gap_at=0.0, addendum=RACK_ADDENDUM)


def mesh_check():
    """Numbers for verify_manual.py."""
    return dict(r_pinion=R_PINION, rack_pitch_z=(rack_pitch_z(1), rack_pitch_z(-1)),
                servo_deg_per_gap_mm=-90.0 / (math.pi * R_PINION),
                grip_servo_travel_deg=(GAP_SOFT[1] - GAP_SOFT[0]) / 2 / R_PINION * 180 / math.pi,
                lift_servo_travel_deg=LIFT_SOFT[1] - LIFT_SOFT[0],
                feed_stroke_mm=STROKE, feed_face=(FACE_REST, FACE_PUSH))


def ball_path():
    """Feeder / flywheel geometry check (all in the launcher frame, mm)."""
    r_ball = SPEC["ball_d"] / 2
    ball_rest = FACE_REST + r_ball                             # ball centre at rest (rolls back against the face)
    # contact with the tyres when the centre is within r_ball + FW_R of a flywheel axis
    du_contact = math.sqrt(max(0.0, (r_ball + FW_R) ** 2 - FW_Y ** 2))
    gap_rest = HOPPER_U + BORE_R - FACE_REST                   # hopper opening left free at rest (ball needs 40)
    gap_push = HOPPER_U + BORE_R - FACE_PUSH                   # opening while pushed (must stay < 40: gate)
    return dict(ball_rest_u=ball_rest, ball_push_u=FACE_PUSH + r_ball, contact_u=NIP_U - du_contact,
                rest_clear_mm=(NIP_U - du_contact) - ball_rest, push_past_contact_mm=FACE_PUSH + r_ball - (NIP_U - du_contact),
                hopper_gap_rest=gap_rest, hopper_gap_push=gap_push,
                squeeze_mm=2 * (r_ball + FW_R) - 2 * FW_Y, bore_clearance_mm=BORE_R - r_ball)


ESTIMATES = {
    "mass": "computed from the CAD volumes x densities + datasheet masses of the purchased parts (manual_postprocess.py)",
    "25GA-370": "typical JGA25-370 listing (gearbox dia 25 x 19 for ~1:20, can dia 24.4 x 31, 4 mm D shaft 12 long, "
                "2 x M3 on the gearbox face 17 apart); CONFIRM on the sourced motor",
    "130 motor": "FA-130 class flat can 20 x 15 x 25, dia 2 shaft ~9 mm",
}
