"""Single source of truth for the TRACKED bot geometry (2016 rough-terrain mini tracked robot, rebuilt).

Pure Python 3, no dependencies. Used by
  * build_tracked_bot.py   -> SolidCraft batches (CAD), laser-cut DXFs, fastener counts, body list, pose batches
  * tracked_postprocess.py -> print-ready STLs, manifest.json (links, joints, limits, masses, CoM), GLB
  * verify_tracked.py      -> checks (CAD = DXF, joint limits, CoM with payload, interference report)
  * sim/tracked/*.py read cad/tracked_bot/manifest.json (written from here)

Robot frame (same convention as the other robots in this repo): mm, origin on the ground midway between the two
tracks, +X forward, +Y left, +Z up.

Drive (as built in 2016): Pololu 30T track set (#3035, white): per side one silicone track around a drive sprocket
and an idler sprocket, 85 mm apart, NO road wheels and NO tensioner (the track is elastic). Two N20 encoder
gearmotors are COAXIAL with the drive sprockets and transverse: the LEFT track is driven at the REAR, the RIGHT
track at the FRONT (staggered, so the two motors pass each other). The idlers turn on the Pololu M3 shoulder bolts
in the side panels.

Every number is a purchased-part datum (Pololu #3035 drawing, N20 / MG90S / SG90 / Arduino Mega / HC-SR04
datasheets), a design choice, or an estimate; cad/tracked_bot/README.md lists which is which.
"""
from __future__ import annotations

import math

from fablib import (Edge, Plate, arc_slot_points, dxf_text, gear_points, obround_loop, outline,  # noqa: F401
                    poly_from_points, polyline_loop, rack_points, rect_loop)

# ------------------------------------------------------------------------------------------------ materials
T = 4.0                 # clear cast acrylic (perspex) sheet, nominal; slots are drawn for T + SLOT_PLAY
SLOT_PLAY = 0.2         # total clearance across a tab slot (0.1 per side), BEFORE kerf
KERF = 0.15             # typical CO2 laser kerf on 4 mm acrylic; DXFs are nominal, see fab README
M3_CLR = 3.4            # M3 clearance hole
M3_AXLE = 3.2           # M3 axle hole (close fit)
M2_CLR = 2.4
INSERT_HOLE = 4.0       # M3 x 4 heat-set insert (OD 4.2) printed hole
TS_DEPTH, TS_NUT = 10.0, 6.0   # T-slot for an M3 x 12 through a 4 mm plate (fablib Edge 'tslot')
TAB_H = T
SLOT_W = T + SLOT_PLAY


def tab_slot(cu, cv, along_u, length):
    """Rectangular slot for a T-thick tab of `length`, centred at (cu, cv); along_u = slot long axis is u."""
    lw, tw = length + SLOT_PLAY, SLOT_W
    if along_u:
        return rect_loop(cu - lw / 2, cv - tw / 2, cu + lw / 2, cv + tw / 2)
    return rect_loop(cu - tw / 2, cv - lw / 2, cu + tw / 2, cv + lw / 2)


# ------------------------------------------------------------------------------------------------ Pololu 30T track set
# Pololu #3035 drawing (Track Set 30T White): sprockets dia 35, 30-link silicone track 15 wide, 39 tall over the
# sprockets, 123 long at the ideal 85 mm centre distance (the track is elastic: no tensioner).
POLOLU = dict(
    sprocket_d=35.0, drive_ring_d=24.0, drive_w=9.5, drive_lip=1.5, drive_bore="3 mm D (flat 2.5)", drive_bore_l=8.5,
    idler_w=11.0, idler_lip=1.5, idler_bore=4.0, idler_bore_l=7.2,
    track_w=15.0, track_h=39.0, track_len_at_85=123.0, links=30,
    bolt_head_d=6.0, bolt_head_h=3.5, shoulder_d=4.0, shoulder_l=8.0, bolt_thread=(5.0, 12.0),
    teeth=12,             # ESTIMATE: 12 teeth per sprocket inferred from the 30-link loop (see TRACK_PITCH)
    mass_set_g=40.0,      # ESTIMATE for 2 tracks + 4 sprockets + bolts (not on the product page)
)
C_DIST = 85.0                       # sprocket centre distance (Pololu's ideal value)
X_AX = C_DIST / 2                   # 42.5: |x| of the sprocket axles
Z_AX = POLOLU["track_h"] / 2        # 19.5: axle height (the track touches the ground below the axles)
R_OUT = Z_AX                        # track outer radius around an axle
TRACK_T = 2.0                       # band thickness modelled (grousers / inner lugs not modelled)
R_IN = R_OUT - TRACK_T              # 17.5 track inner surface
R_TIP = POLOLU["sprocket_d"] / 2 - 0.1   # 17.4 sprocket tips (0.1 inside the band)
# pitch from the loop: L = 2 C + pi d_p with 30 links of pitch p, 12-tooth sprockets: p = pi d_p / 12
TRACK_PITCH = 2 * C_DIST / (POLOLU["links"] - POLOLU["teeth"])     # 9.444 (estimate)
R_PITCH = POLOLU["teeth"] * TRACK_PITCH / (2 * math.pi)            # 18.04
MM_PER_REV = POLOLU["teeth"] * TRACK_PITCH                         # 113.3 mm of track per sprocket turn (estimate)

# y layout, LEFT side (the right side is the robot rotated 180 deg about Z)
SP_IN = 42.0            # side panel inner face |y|
SP_OUT = SP_IN + T      # 46
YC = 55.0               # track centre |y|
Y_TRK = (YC - POLOLU["track_w"] / 2, YC + POLOLU["track_w"] / 2)       # 47.5 .. 62.5
Y_DRV = (49.5, 59.0)    # drive sprocket: hub lip 49.5..51 (inboard), teeth 51..59 centred on the track
Y_IDL = (49.5, 60.5)    # idler: lips 49.5..51 and 59..60.5, teeth 51..59
Y_SPACER = (SP_OUT, 49.0)   # 3 mm nylon spacer (ID 3.2) between the panel and the shoulder bolt's shoulder
Y_SHOULDER = (49.0, 49.0 + POLOLU["shoulder_l"])                     # 49..57 (idler bore 49.5..56.7)
Y_BOLT_HEAD = (Y_SHOULDER[1], Y_SHOULDER[1] + POLOLU["bolt_head_h"])  # 57..60.5 (in the idler's counterbore)

# ------------------------------------------------------------------------------------------------ N20 gearmotor
# Olimex MG-12V-1:100-DE (JGA12-N20 type, 12 V, 100:1, 7 PPR magnetic encoder), 3 mm D shaft x 10
N20 = dict(gear_w=10.0, gear_h=12.0, gear_l=9.0, can_d=12.0, can_flat=10.0, can_l=15.0, enc_gap=5.0,
           enc_board=(17.3, 10.5, 1.6), enc_conn=(5.0, 6.5, 4.5), shaft_d=3.0, shaft_flat=2.5, shaft_l=10.0,
           boss_d=4.0, mass=12.0)
Y_GEARFACE = 48.7       # gearbox output face |y|: shaft 48.7..58.7 fills the sprocket bore (49.5..58) -> 8.5 mm
Y_GEAR = (Y_GEARFACE - N20["gear_l"], Y_GEARFACE)                   # 39.7 .. 48.7 (passes through the panel)
Y_CAN = (Y_GEAR[0] - N20["can_l"], Y_GEAR[0])                       # 24.7 .. 39.7
Y_ENC = Y_CAN[0] - N20["enc_gap"]                                   # 19.7: encoder board outer face
MOTOR_INNER_Y = Y_ENC - N20["enc_board"][2] - 0.5                   # ~17.6: innermost point (board + solder)
WINDOW = (10.2, 12.2)   # gearbox window in the side panel (x, z), snug: it carries the radial load
# printed motor clamp (cradle + cap) on the panel's inner face: clamps the gearbox + can (both 10 x 12)
CLAMP_X = 12.0          # half length along x
CLAMP_Y = (26.0, SP_IN)
CLAMP_Z = (12.0, 27.5)  # cradle 12..19.5, cap 19.5..27.5 (split on the motor axis)
CLAMP_PANEL_SCREWS = ((-9.0, 15.5), (9.0, 15.5))     # (dx, z): M3 from outside the panel into cradle inserts
CLAMP_CAP_SCREWS = ((-9.0, 31.0), (9.0, 31.0))       # (dx, y): M3 down through the cap into cradle inserts

# ------------------------------------------------------------------------------------------------ chassis levels
BELLY_Z = 13.0          # belly plate 13..17 (battery floor, removable from below)
BELLY_X = 30.0
BELLY_Y = 48.5
DECK_Z = 43.0           # deck 43..47 (4 mm above the 39 mm track top), covers both tracks
DECK_X, DECK_Y = 60.0, 64.0
TOP_Z = 85.0            # mast bridge 85..89 (front of the walls: carries the sonar mast, ties the wall tops)
TOP_X0, TOP_X1 = 16.0, 54.0
WALL_Y = 34.0           # tall clear side panels (walls) |y| 34..38, x -58..62: roof, mast bridge, gripper pivot
WALL_X1 = 62.0
SIDE_X = 58.0           # side panel half length
PANEL_STEP_X = 30.5     # side panel bottom: z 17 (belly) for |x| < 30.5, z 11 outboard
BATTERY = dict(size=(36.0, 75.0, 24.0), center=(-10.0, 0.0), mass=105.0)   # 3S 1200 mAh, <= 75 x 36 x 24 bay
BATT_Z0 = BELLY_Z + T + 1.0          # on 1 mm hook-and-loop tape: 18 .. 42 (deck at 43)
TB6612 = dict(board=(20.3, 20.3, 1.6), center=(19.5, 0.0), mass=2.0)
LM2596 = dict(board=(43.0, 21.0, 1.6), holes=(15.0, 8.0), mass=12.0)
# the deck's two wings (outboard of the walls, over the tracks, |y| 38..64) carry the small boards; the Arduino Mega
# sits low between the walls on the deck itself (lower CoM; 2026 follow-up: that is where it was on the real robot)
BUCKS = {"logic": (-22.5, 51.0), "servo": (-22.5, -51.0)}          # 5 V logic (left wing) / 6 V servo rail (right)
MPU_C = (10.5, -50.0)                                               # right wing, ahead of the servo buck
HC05_C = (22.0, 50.0)                                               # left wing, 37 x 16 along x
MEGA_HOLES_BOARD = [(13.97, 2.54), (15.24, 50.8), (90.17, 50.8), (96.52, 2.54)]   # Rev3, 4 corner holes used
MEGA_ORIGIN = (-61.0, -24.0)         # board corner on the deck (USB + barrel jack at the rear, open between the walls)
MEGA_STANDOFF = 10.0                 # M3 x 10 standoffs: room for the motor / battery leads under the board
MEGA_L, MEGA_W = 101.6, 53.3

# ------------------------------------------------------------------------------------------------ rear anti-tip tail
# Two printed PETG arms on the walls' outer faces reach back past the tracks to a round skid. Climbing a bump taller
# than the track's 19.5 mm axle height, the driven belt lifts the nose about the rear track contact; without a tail
# the robot reared over backwards on a 26 mm bump (Isaac PhysX run, 2026-12-05). The skid touches the ground at
# TAIL_LIMIT_DEG nose-up: more than the ~18 deg a 26 mm bump needs, less than the firmware's 30 deg tilt abort.
TAIL_LIMIT_DEG = 24.0
TAIL_Y = (WALL_Y + T, WALL_Y + T + 5.0)          # 38..43: on the wall's outer face, inboard of the track (47.5)
TAIL_MOUNT = (-58.0, 50.0, -46.0, 72.0)          # (x0, z0, x1, z1) plate on the wall, above the deck wing (z 47)
TAIL_HOLES = ((-52.0, 55.0), (-52.0, 67.0))      # 2 x M3 x 12 through the wall, nuts inside
TAIL_A = (-54.0, 61.0)                           # strut start (centre line), in the mounting plate
TAIL_W = 8.0                                     # strut width (in x-z)
TAIL_SKID_X, TAIL_SKID_R = -92.0, 5.0


def tail_skid_z(limit=TAIL_LIMIT_DEG):
    """Skid centre height so that skid and rear track touch the ground together at `limit` deg nose-up."""
    a = math.radians(limit)
    # ground contact = lowest point along the tilted vertical: x sin a + z cos a - r equal for both circles
    return (math.sin(a) * (-X_AX - TAIL_SKID_X) + math.cos(a) * Z_AX - R_OUT + TAIL_SKID_R) / math.cos(a)


TAIL_SKID_Z = tail_skid_z()                      # ~25.8: skid bottom ~20.8 mm above the ground when level


def tail_polys():
    """(mount, strut) convex outlines of one tail arm in (x, z); the strut ends in the skid circle."""
    x0, z0, x1, z1 = TAIL_MOUNT
    mount = [(x0, z0), (x1, z0), (x1, z1), (x0, z1)]
    ax, az = TAIL_A
    sx, sz = TAIL_SKID_X, TAIL_SKID_Z
    L = math.hypot(sx - ax, sz - az)
    nx, nz = -(sz - az) / L, (sx - ax) / L          # unit normal to the strut
    h = TAIL_W / 2
    strut = [(ax + h * nx, az + h * nz), (ax - h * nx, az - h * nz)]
    a_n = math.atan2(-nz, -nx)                      # half circle of the skid on the far side: from -n through the
    a_d = math.atan2(sz - az, sx - ax)              # strut direction to +n
    sgn = 1.0 if math.sin(a_d - a_n) > 0 else -1.0
    for k in range(13):
        t = a_n + sgn * math.pi * k / 12
        strut.append((sx + TAIL_SKID_R * math.cos(t), sz + TAIL_SKID_R * math.sin(t)))
    return mount, strut


def tail_outline():
    """One tail arm in (x, z): the mounting plate and the strut + skid as one (non-convex) outline."""
    mount, strut = tail_polys()
    x0, z0, x1, z1 = TAIL_MOUNT

    def cross_x0(p, q):                             # where the strut edge p -> q crosses x = x0
        t = (x0 - p[0]) / (q[0] - p[0])
        return (x0, p[1] + t * (q[1] - p[1]))
    lo_a, up_a, arc = strut[0], strut[1], strut[2:]
    zu = cross_x0(up_a, arc[0])
    zl = cross_x0(lo_a, arc[-1])
    assert z0 < zl[1] < zu[1] < z1
    return [(x1, z0), (x1, z1), (x0, z1), zu] + arc + [zl, (x0, z0)]


# ------------------------------------------------------------------------------------------------ roof + sonar mast
ROOF_ANG = 25.0
ROOF_Q0 = (-58.0, 109.0)  # (x, z) of the low (rear) end of the walls' roof edge
ROOF_LEN = 36.0
WALL_TOP = 93.0
TOP_TABS = (26.0,)                  # mast bridge side tabs into the walls
TOP_TSLOTS = (44.0,)
WALL_WINDOW = (-30.0, 51.0, -16.0, 63.0)   # cable window in each wall, just above the deck (wing boards <-> Mega)
MAST_X = 46.0               # sonar mast x 46..50 on the mast bridge
MAST_HALF = 26.0
SONAR_Z = 116.0             # HC-SR04 transducer axis height
MAST_TOP = 130.0
HCSR04 = dict(board=(45.0, 20.0, 1.6), can_d=16.0, can_l=11.9, tx_dy=13.0, hole=((20.75, 8.4), 3.0), mass=8.5)

# ------------------------------------------------------------------------------------------------ gripper
# the front ends of the tall side panels (walls, |y| 34..38) carry the arm pivot P
SH_Y = (WALL_Y, WALL_Y + T)
PX, PZ = 54.0, 66.0
# MG90S shoulder servo outside the RIGHT wall, spline along +Y, 16 T gear (m1) -> 24 T sector on the arm hub
MG90S = dict(case=(22.8, 12.2, 22.7), top=28.5, flange_l=32.2, flange_z0=15.6, flange_t=2.5, hole_dx=27.8,
             shaft_from_end=6.1, boss_d=11.8, boss_h=2.0, spline_d=4.8, mass=13.4)
# SG90: same envelope as the MG90S (the MG90S is its metal-gear drop-in), 9 g
SG90 = dict(MG90S, mass=9.0)
GEAR_M = 1.0
SERVO_GEAR_Z, SECTOR_Z, PINION_Z = 16, 24, 16
R_SERVO = GEAR_M * SERVO_GEAR_Z / 2      # 8
R_ARM = GEAR_M * SECTOR_Z / 2            # 12
R_PINION = GEAR_M * PINION_Z / 2         # 8
SERVO_X = PX - (R_SERVO + R_ARM)         # 34: MG90S spline axis x (z = PZ)
SERVO_BOTTOM_Y = -(SH_Y[1] + MG90S["flange_z0"] + MG90S["flange_t"])   # -56.1: flange seated on the wall's outer face
SERVO_CASE_X = (SERVO_X - (MG90S["case"][0] - MG90S["shaft_from_end"]), SERVO_X + MG90S["shaft_from_end"])  # 17.3..40.1
GEAR_Y = (-31.0, -25.0)                  # servo gear (horn pocket on the servo side; spline top -27.6)
SECTOR_Y = (-30.5, -25.5)                # arm sector
HUB_Y = 33.5                             # arm hub |y| (M3 washer to each wall)
HUB_R = 6.5
BEARING = dict(od=10.0, id=3.0, w=4.0)   # 623ZZ
STOP_DISC = dict(y=(HUB_Y - 6.0, HUB_Y), r=13.5)  # hub disc carrying the stop pin (M3 grub in an insert)
STOP_R, STOP_ANG = 9.5, 270.0            # pin at r 9.5, arm-frame angle 270 deg (below the axle)

# joint ranges: arm phi = elevation of the arm axis (deg, 0 = level, + up); gripper = pad gap (mm)
ARM_HARD = (-12.0, 44.0)                 # CAD hard stops: pin at the ends of the arc slot in the left plate
ARM_SOFT = (-8.0, 40.0)                  # firmware limits (joints_tracked.h)
GAP_HARD = (41.0, 74.0)                  # carriage on the head side wall / rack lug at the groove end
GAP_SOFT = (44.0, 72.0)
ARM_HOME, GAP_HOME = 0.0, 58.0           # CAD build pose (= servo centres: 1500 us + trim)
PAYLOAD = dict(cube=50.0, mass=50.0)     # design payload: 50 mm cube, 50 g (gripped on its side faces)

# head, in the ARM frame (a along the arm from the pivot, y, n = arm normal; at phi = 0: x = PX + a, z = PZ + n)
A_G, N_G = 40.0, -43.0                   # grip centre (pad centre): below the head, so the arm grips level
SG_A0 = 11.8                             # SG90 case bottom (shaft along +a; long side along +y, shaft at y = 0)
SG_CASE_Y = (-SG90["shaft_from_end"], SG90["case"][0] - SG90["shaft_from_end"])   # -6.1 .. 16.7
SG_FLANGE_A = (SG_A0 + SG90["flange_z0"], SG_A0 + SG90["flange_z0"] + SG90["flange_t"])   # 27.4 .. 29.9
HEAD_A = (SG_FLANGE_A[1], 43.0)          # housing (part of the arm print): back plate + rack channels
HEAD_Y = 20.5
HEAD_N = 15.5
COVER_A = (43.0, 46.0)                   # head cover (separate print, 2 x M2)
RACK_A = (37.2, 42.8)                    # rack thickness along a; channel 37.0 .. 43.0 (open at the front)
PIN_A = (36.8, 43.0)                     # pinion (16 T) on the SG90 spline
RACK_N = 8.0                             # pitch lines at n = +-8 (= R_PINION): left rack above, right rack below
RACK_BODY = 3.0
RACK_LEN = 45.0
RACK_IN_CARRIAGE = 4.0                   # rack outer end 4 mm inside the carriage
RACK_PIN = 2.5                           # M2 rack pin: 2.5 mm outboard of the pad face (head clears the head housing at gap 41)
LUG = dict(from_inner=3.0, length=4.0, h=1.5)
RAIL_N = (6.6, 10.6)                     # arm rails above / below the SG90 (|n|), |y| <= RAIL_Y
RAIL_Y = 6.0
RAIL_A = (4.0, HEAD_A[0] + 0.5)
CARRIAGE_A = (36.0, 44.0)
CARRIAGE_T = 7.0
PAD = dict(a=(A_G - 15.0, A_G + 15.0), n=(N_G - 15.0, N_G + 15.0), t=3.0)   # 30 x 30 x 3 pad, inner face at gap/2
CARRIAGE_N = {"l": (PAD["n"][1] - 1.0, RACK_N + 1.25 + RACK_BODY + 2.25),        # -29 .. 14.5 (rack above)
              "r": (PAD["n"][1] - 1.0, -RACK_N + 1.0 + 2.25)}                    # -29 .. -4.75 (rack below)

GRIP_POSES = {"grip": None, "carry": 28.0, "stow": 32.0}   # grip phi is solved below (pads level on the cube)


def arm_to_world(a, n, phi_deg):
    p = math.radians(phi_deg)
    return (PX + a * math.cos(p) - n * math.sin(p), PZ + a * math.sin(p) + n * math.cos(p))


def grip_phi(z_target=PAYLOAD["cube"] / 2):
    """Arm angle that puts the grip centre at height z_target (cube resting on the ground)."""
    lo, hi = -20.0, 40.0
    for _ in range(80):
        m = (lo + hi) / 2
        if arm_to_world(A_G, N_G, m)[1] < z_target:
            lo = m
        else:
            hi = m
    return (lo + hi) / 2


GRIP_POSES["grip"] = round(grip_phi(), 1)    # ~ +2.8 deg


def rack_inner_y(gap):
    return gap / 2 + RACK_IN_CARRIAGE - RACK_LEN


def lug_y(gap):
    y0 = rack_inner_y(gap) + LUG["from_inner"]
    return (y0, y0 + LUG["length"])


GROOVE_Y = (lug_y(GAP_HARD[0])[0], lug_y(GAP_HARD[1])[1])   # lug groove in the housing ceiling: the gap hard stops

ESTIMATES = {
    "track pitch": f"{TRACK_PITCH:.2f} mm, 12 teeth per sprocket: inferred from 30 links on 85 mm; count the teeth",
    "mm per sprocket turn": f"{MM_PER_REV:.1f} (estimate, calibrate with the 'K' command over 1 m)",
    "track mass": "track set ~40 g (estimate; Pololu lists no weight)",
    "N20 encoder board": "17.3 x 10.5 incl. its side connector, ~5 mm behind the can (typical listing)",
}


# ================================================================================================ track band
def track_plate():
    """Track band in the (x, z) frame: stadium ring between the two axles, outer R_OUT, inner R_IN."""
    p = Plate("track", 2)

    def stadium(r):
        return [("L", (-X_AX, Z_AX - r), (X_AX, Z_AX - r)), ("A", (X_AX, Z_AX), r, 270.0, 90.0),
                ("L", (X_AX, Z_AX + r), (-X_AX, Z_AX + r)), ("A", (-X_AX, Z_AX), r, 90.0, 270.0)]
    p.outer = stadium(R_OUT)
    p.inner = [stadium(R_IN)]
    return p


# ================================================================================================ plates
def side_panel():
    """Left side panel in (u = x, v = z); the right panel is the same part rotated 180 deg about Z.
    Rear (-x): gearbox window + 2 clamp screws; front (+x): idler shoulder-bolt hole."""
    p = Plate("side_panel", 2, "track frame: motor window + clamp (rear), idler shoulder bolt (front)")
    X, S = SIDE_X, PANEL_STEP_X
    e = [Edge((-X, 22.0), (-X + 5.0, 11.0)),
         Edge((-X + 5.0, 11.0), (-S, 11.0)),
         Edge((-S, 11.0), (-S, 17.0)),
         # belly edge, walked +x: tabs down into the belly at x +-15, T-slot at x 0 (screw from below)
         Edge((-S, 17.0), (S, 17.0), [("tab", S - 15.0, 10, TAB_H), ("tab", S + 15.0, 10, TAB_H),
                                      ("tslot", S, TS_DEPTH, TS_NUT)]),
         Edge((S, 17.0), (S, 11.0)),
         Edge((S, 11.0), (X - 5.0, 11.0)),
         Edge((X - 5.0, 11.0), (X, 22.0)),
         Edge((X, 22.0), (X, DECK_Z)),
         # top edge walked -x (s = X - u): tabs into the deck at x +-20, T-slots at x +-48
         Edge((X, DECK_Z), (-X, DECK_Z), [("tab", X - u, 12, TAB_H) for u in (20.0, -20.0)] +
              [("tslot", X - u, TS_DEPTH, TS_NUT) for u in (48.0, -48.0)]),
         Edge((-X, DECK_Z), (-X, 22.0))]
    p.outer = outline(e, {0: 3, 1: 3, 2: 1, 5: 1, 6: 3, 7: 3, 8: 3, 9: 3})
    ww, wh = WINDOW
    p.inner.append(rect_loop(-X_AX - ww / 2, Z_AX - wh / 2, -X_AX + ww / 2, Z_AX + wh / 2))
    for dx, z in CLAMP_PANEL_SCREWS:
        p.circles.append(((-X_AX + dx, z), M3_CLR / 2))
    p.circles.append(((X_AX, Z_AX), M3_CLR / 2))          # shoulder-bolt thread (M3)
    return p


def belly_plate():
    p = Plate("belly_plate", 1, "battery floor + TB6612; hangs on the side panels (4 screws), drops out for the battery")
    X, Y = BELLY_X, BELLY_Y
    p.outer = polyline_loop([(-X, -Y), (X, -Y), (X, Y), (-X, Y)], {0: 3, 1: 3, 2: 3, 3: 3})
    for sy in (1, -1):
        yc = sy * (SP_IN + T / 2)
        for x in (-15.0, 15.0):
            p.inner.append(tab_slot(x, yc, True, 10))
        p.circles.append(((0.0, yc), M3_CLR / 2))
    p.inner.append(obround_loop((14.0, 25.0), (26.0, 25.0), 6.0))     # TB6612 wires
    return p


def deck_plate():
    p = Plate("deck", 1, "covers both tracks; walls, Arduino Mega (between the walls); 2 x LM2596, MPU-6050, HC-05 "
                         "on the wings")
    X, Y = DECK_X, DECK_Y
    p.outer = polyline_loop([(-X, -Y), (X, -Y), (X, Y), (-X, Y)], {0: 8, 1: 8, 2: 8, 3: 8})
    for sy in (1, -1):
        yc = sy * (SP_IN + T / 2)
        for x in (-20.0, 20.0):
            p.inner.append(tab_slot(x, yc, True, 12))            # side panel tabs
        for x in (-48.0, 48.0):
            p.circles.append(((x, yc), M3_CLR / 2))               # side panel T-slot screws (from the top)
        yw = sy * (WALL_Y + T / 2)
        for x in WALL_TABS:
            p.inner.append(tab_slot(x, yw, True, 12))             # wall tabs
        for x in WALL_TSLOTS:
            p.circles.append(((x, yw), M3_CLR / 2))               # wall T-slot screws (from below)
    for x, y in ((-5.0, 20.0), (-5.0, -20.0), (20.0, 20.0), (20.0, -20.0)):   # motor/encoder, battery, TB6612 leads
        p.circles.append(((x, y), 5.0))                           # (they come up under the Mega)
    for h in mega_holes():
        p.circles.append((h, M3_CLR / 2))                         # Mega standoffs (screws from below)
    return p


WALL_TABS = (-44.0, -10.0, 22.0, 50.0)
WALL_TSLOTS = (-36.0, 14.0, 36.0)
MAST_TABS = (-18.0, 18.0)
MAST_TSLOTS = (-12.0, 12.0)


def wall_plate(side):
    """Tall side panel (wall) in (u = x, v = z): left (side=+1) y 34..38, right y -38..-34. Carries the mast bridge,
    the roof bridge and, at its front end, the gripper: arm pivot + hard-stop slot (left) or the MG90S
    shoulder servo (right, window + 2 flange holes)."""
    tag = "l" if side > 0 else "r"
    p = Plate(f"wall_{tag}", 1, "tall side panel: mast bridge, roof bridge, gripper pivot" +
              (" + arm hard-stop slot" if side > 0 else " + MG90S shoulder servo"))
    q0 = ROOF_Q0
    a = math.radians(ROOF_ANG)
    q1 = (q0[0] + ROOF_LEN * math.cos(a), q0[1] + ROOF_LEN * math.sin(a))
    xr, xf, zb, zt = q0[0], WALL_X1, DECK_Z + T, WALL_TOP
    bfeats = [("tab", u - xr, 12, TAB_H) for u in WALL_TABS] + [("tslot", u - xr, TS_DEPTH, TS_NUT) for u in WALL_TSLOTS]
    e = [Edge((xr, zb), (xf, zb), bfeats),
         Edge((xf, zb), (xf, 70.0)),
         Edge((xf, 70.0), (56.0, zt)),
         Edge((56.0, zt), (-14.0, zt)),
         Edge((-14.0, zt), q1),
         Edge(q1, q0, [("tab", 8.0, 8, TAB_H), ("tslot", 24.0, TS_DEPTH, TS_NUT)]),
         Edge(q0, (xr, zb))]
    p.outer = outline(e, {1: 3, 2: 6, 3: 4, 5: 3})
    for u in TOP_TABS:
        p.inner.append(tab_slot(u, TOP_Z + T / 2, True, 12))
    for u in TOP_TSLOTS:
        p.circles.append(((u, TOP_Z + T / 2), M3_CLR / 2))
    wx0, wz0, wx1, wz1 = WALL_WINDOW
    p.inner.append(polyline_loop([(wx0, wz0), (wx1, wz0), (wx1, wz1), (wx0, wz1)], {0: 3, 1: 3, 2: 3, 3: 3}))  # cables
    p.circles.append(((PX, PZ), M3_AXLE / 2))
    for hx, hz in TAIL_HOLES:                                     # rear anti-tip tail arm (outer face)
        p.circles.append(((hx, hz), M3_CLR / 2))
    if side > 0:
        a0, a1 = STOP_ANG + ARM_HARD[0], STOP_ANG + ARM_HARD[1]
        p.inner.append(poly_from_points(arc_slot_points((PX, PZ), STOP_R, a0, a1, 3.4)))
    else:
        cx0, cx1 = SERVO_CASE_X
        p.inner.append(rect_loop(cx0 - 0.3, PZ - MG90S["case"][1] / 2 - 0.3, cx1 + 0.3, PZ + MG90S["case"][1] / 2 + 0.3))
        xc = (cx0 + cx1) / 2
        for dx in (-MG90S["hole_dx"] / 2, MG90S["hole_dx"] / 2):
            p.circles.append(((xc + dx, PZ), 1.1))                # M2 x 8 + nut
    return p


def mast_bridge_plate():
    p = Plate("mast_bridge", 1, "front bridge between the wall tops: sonar mast, sonar cable slot")
    Y = WALL_Y
    feats_r = [("tab", u - TOP_X0, 12, TAB_H) for u in TOP_TABS] + [("tslot", u - TOP_X0, TS_DEPTH, TS_NUT)
                                                                    for u in TOP_TSLOTS]
    feats_l = [("tab", TOP_X1 - u, 12, TAB_H) for u in TOP_TABS] + [("tslot", TOP_X1 - u, TS_DEPTH, TS_NUT)
                                                                    for u in TOP_TSLOTS]
    e = [Edge((TOP_X0, -Y), (TOP_X1, -Y), feats_r), Edge((TOP_X1, -Y), (TOP_X1, Y)),
         Edge((TOP_X1, Y), (TOP_X0, Y), feats_l), Edge((TOP_X0, Y), (TOP_X0, -Y))]
    p.outer = outline(e, {1: 4, 2: 4, 3: 4, 0: 4})
    p.inner.append(obround_loop((24.0, 0.0), (36.0, 0.0), 4.0))       # sonar cable down to the Mega
    for y in MAST_TABS:
        p.inner.append(tab_slot(MAST_X + T / 2, y, False, 8))
    for y in MAST_TSLOTS:
        p.circles.append(((MAST_X + T / 2, y), M3_CLR / 2))
    return p


def roof_plate():
    """Roof bridge in (u = -y, v = distance up the slope from ROOF_Q0)."""
    p = Plate("roof_bridge", 1, "roll bar over the Mega USB: power switch, start button, LED, buzzer")
    U = WALL_Y + T + 2.0
    p.outer = polyline_loop([(-U, 0), (U, 0), (U, ROOF_LEN), (-U, ROOF_LEN)], {0: 3, 1: 3, 2: 3, 3: 3})
    for su in (1, -1):
        p.inner.append(tab_slot(su * (WALL_Y + T / 2), ROOF_LEN - 8.0, False, 8))
        p.circles.append(((su * (WALL_Y + T / 2), ROOF_LEN - 24.0), M3_CLR / 2))
    p.inner.append(rect_loop(-6.6, 22 - 9.7, 6.6, 22 + 9.7))   # KCD1 rocker 13 x 19.2 (+0.1)
    p.circles.append(((-16.0, 22.0), 6.1))     # 12 mm momentary push button
    p.circles.append(((-16.0, 8.0), 3.1))      # 5 mm LED
    p.circles.append(((18.0, 22.0), 6.1))      # 12 mm active buzzer
    p.circles.append(((4.0, 6.0), 3.0))        # wire pass
    return p


def mast_plate():
    """Sonar mast in (u = y, v = z), x 46..50 on the mast bridge: HC-SR04 behind, transducers through 2 holes."""
    p = Plate("sonar_mast", 1, "HC-SR04 mast on the mast bridge, above the gripper's stow sweep")
    H = MAST_HALF
    z0 = TOP_Z + T
    bfeats = [("tab", u + H, 8, TAB_H) for u in MAST_TABS] + [("tslot", u + H, TS_DEPTH, TS_NUT) for u in MAST_TSLOTS]
    e = [Edge((-H, z0), (H, z0), bfeats), Edge((H, z0), (H, MAST_TOP - 8)),
         Edge((H, MAST_TOP - 8), (H - 8, MAST_TOP)), Edge((H - 8, MAST_TOP), (-H + 8, MAST_TOP)),
         Edge((-H + 8, MAST_TOP), (-H, MAST_TOP - 8)), Edge((-H, MAST_TOP - 8), (-H, z0))]
    p.outer = outline(e, {2: 3, 3: 3, 4: 3, 5: 3})
    for u in (-HCSR04["tx_dy"], HCSR04["tx_dy"]):
        p.circles.append(((u, SONAR_Z), 8.25))
    (hy, hz), hd = HCSR04["hole"]
    for u in (-hy, hy):
        for dv in (-hz, hz):
            p.circles.append(((u, SONAR_Z + dv), hd / 2))
    p.inner.append(obround_loop((-6.0, 100.0), (6.0, 100.0), 4.0))   # sonar header / wires
    return p


def plates():
    return [side_panel(), belly_plate(), deck_plate(), wall_plate(1), wall_plate(-1), mast_bridge_plate(), roof_plate(),
            mast_plate()]


def mega_holes():
    return [(MEGA_ORIGIN[0] + bx, MEGA_ORIGIN[1] + by) for bx, by in MEGA_HOLES_BOARD]


# plane placements: (plate name, instance, origin, x_dir, y_dir): local (u, v) -> origin + u x_dir + v y_dir,
# the sheet is extruded T along x_dir x y_dir
def placements():
    a = math.radians(ROOF_ANG)
    s = (math.cos(a), 0.0, math.sin(a))
    return [
        ("side_panel", "l", (0, SP_OUT, 0), (1, 0, 0), (0, 0, 1)),
        ("side_panel", "r", (0, -SP_OUT, 0), (-1, 0, 0), (0, 0, 1)),
        ("belly_plate", "", (0, 0, BELLY_Z), (1, 0, 0), (0, 1, 0)),
        ("deck", "", (0, 0, DECK_Z), (1, 0, 0), (0, 1, 0)),
        ("wall_l", "", (0, WALL_Y + T, 0), (1, 0, 0), (0, 0, 1)),
        ("wall_r", "", (0, -WALL_Y, 0), (1, 0, 0), (0, 0, 1)),
        ("mast_bridge", "", (0, 0, TOP_Z), (1, 0, 0), (0, 1, 0)),
        ("roof_bridge", "", (ROOF_Q0[0], 0, ROOF_Q0[1]), (0, -1, 0), s),
        ("sonar_mast", "", (MAST_X, 0, 0), (0, 1, 0), (0, 0, 1)),
    ]


# ================================================================================================ gear profiles
def servo_gear_profile():
    """16 T servo gear at (SERVO_X, PZ) in the (x, z) plane, a tooth GAP facing the arm pivot (+x)."""
    return gear_points(SERVO_GEAR_Z, GEAR_M, centre=(SERVO_X, PZ), phase_deg=180.0 / SERVO_GEAR_Z)


def sector_profile():
    """24 T arm sector at the pivot in the (x, z) plane at phi = 0: a tooth faces the servo gear (180 deg); teeth
    only where the servo gear can reach over the arm range (+ 2 teeth margin)."""
    lo, hi = 180.0 - ARM_HARD[1] - 30.0, 180.0 - ARM_HARD[0] + 30.0
    return gear_points(SECTOR_Z, GEAR_M, centre=(PX, PZ), phase_deg=0.0, keep=lambda a: lo <= a <= hi)


def pinion_profile():
    """16 T gripper pinion in the (y, z) plane (axis along the arm, x), teeth at +-90 deg (the two racks)."""
    return gear_points(PINION_Z, GEAR_M, centre=(0.0, PZ), phase_deg=90.0)


def rack_profile(gap=GAP_HOME):
    """LEFT finger's rack in the (y, z) plane at phi = 0: pitch line z = PZ + RACK_N, teeth down, a gap at y = 0
    when the pinion is at the home angle (gap = GAP_HOME); y from the inner end to the outer end."""
    y0, y1 = rack_inner_y(gap), gap / 2 + RACK_IN_CARRIAGE
    dy = (GAP_HOME - gap) / 2       # rack shift vs home keeps the mesh phase
    return rack_points(y0, y1, PZ + RACK_N, -1, RACK_BODY, GEAR_M, gap_at=-dy)


def shoulder_numbers():
    return dict(centre_distance=PX - SERVO_X, r_servo=R_SERVO, r_arm=R_ARM, r_pinion=R_PINION,
                servo_deg_per_arm_deg=-R_ARM / R_SERVO, servo_deg_per_gap_mm=-90.0 / (math.pi * R_PINION),
                arm_servo_travel_deg=(ARM_SOFT[1] - ARM_SOFT[0]) * R_ARM / R_SERVO,
                grip_servo_travel_deg=(GAP_SOFT[1] - GAP_SOFT[0]) / 2 / R_PINION * 180 / math.pi)
