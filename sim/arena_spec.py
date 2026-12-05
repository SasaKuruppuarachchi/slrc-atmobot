"""
SLRC 2016 "Avengers" (University category) arena: single source of truth.

Pure Python (no third-party deps) so it can be imported by the Isaac Sim scene
builder, the 2-D SIL test harness, texture generators and docs tooling.

World frame
-----------
* Units: metres, Z up.
* Origin = centre of grid junction (0, 0) (front-left corner of the grid when
  viewed from the judges' camera in the reference video).
* +X = east (towards the target box), +Y = north (towards the start squares).
* Junction (i, j) sits at (i * PITCH, j * PITCH).

Reconstructed from the 2016 winning run video; dimensions are best estimates.
"""
from __future__ import annotations

import math

# --------------------------------------------------------------------------
# Grid
# --------------------------------------------------------------------------
PITCH = 0.30                 # junction spacing [m]
LINE_W = 0.03                # white line width [m]
NX, NY = 8, 10               # junction columns i=0..7, rows j=0..9

# Black grid board (lines end LINE_W/2 past the outermost junctions).
GRID_BOARD = (-0.15, -0.15, (NX - 1) * PITCH + 0.15, (NY - 1) * PITCH + 0.15)  # xmin,ymin,xmax,ymax

# Whole arena floor (blue everywhere that is not the black grid board).
FLOOR = (-0.80, -0.70, 2.85, 3.30)

# Manual-bot lane (blue, west of grid). The manual bot must stay on blue.
LANE = (-0.80, -0.70, -0.15, 3.30)

# Missing line segments (discovered by the auto bot's dry run).
# Each entry is ((i0, j0), (i1, j1)) for two 4-neighbour junctions.
# Rows 3|4 are cut everywhere except column 0, so the ONLY way from the
# north half to the south half is through junction (0, 3) == the PIT.
MISSING_SEGMENTS = [((i, 3), (i, 4)) for i in range(1, NX)] + [
    # the target cube stands on the board over (7,4) (2016 video): the lines it covers or crowds are unusable
    ((5, 4), (6, 4)), ((6, 4), (6, 5)), ((6, 4), (7, 4)), ((7, 4), (7, 5)),
    ((4, 7), (5, 7)),
    ((5, 5), (5, 6)),
    ((2, 1), (3, 1)),
    ((6, 8), (7, 8)),
]

# --------------------------------------------------------------------------
# Start squares (on the blue north strip)
# --------------------------------------------------------------------------
AUTO_START = (1.80, 3.05)    # red 0.25 m square, centred on a white stub line
AUTO_START_SIZE = 0.25
AUTO_START_JUNCTION = (6, 9) # stub runs from this junction north to AUTO_START
AUTO_START_HEADING = -math.pi / 2  # facing south

MANUAL_START = (0.90, 3.06)  # yellow 0.32 m square
MANUAL_START_SIZE = 0.32
MANUAL_START_HEADING = math.pi    # facing west (towards the ramp/lane)

# 2016 video: a yellow square just outside the board's south-east corner; the manual bot shoots due NORTH from
# it, along column 7, into the target's south-facing hole (over clone B's sticker until AUTO moves it)
SHOOT_ZONE = (2.08, -0.42)
SHOOT_ZONE_SIZE = 0.42

# --------------------------------------------------------------------------
# Props
# --------------------------------------------------------------------------
# (No separate handover fence: AUTO passes clone A over the closed GATE, then pushes it open.)
WALL_T = 0.010               # cardboard thickness used for the fixed lane fence
WALL_H = 0.12

# GATE (2016 video 86-96 s + team): a cardboard panel that swivels about a vertical axis (pole) through its
# CENTRE; the axis stands on the west EDGE OF THE GRID. AUTO first passes clone A over the closed gate (from
# (0,4) facing N) to MANUAL waiting behind it, then opens it. Closed, the panel lies east-west: its west half (plus a
# short fixed fence) shuts the manual bot's pocket off from the south lane, its east half lies across grid
# column 0 between rows 4 and 5, so AUTO cannot use segment (0,4)-(0,5) until it pushes the gate.
# AUTO pushes the east half NORTH (driving (0,4)->(0,5)); the panel turns CCW and, past GATE_LATCH_DEG, the
# spring latch releases and it swings to +90 deg (along the grid edge). In 2016 a judge's hand completed the
# swing (94 s). RULE: only the AUTO bot may push the gate; manual-bot contact is a foul.
GATE_HINGE = (-0.15, 1.40)   # pivot (pole) on the grid edge
GATE_LEN = 0.66              # full panel length, centred on the pivot (x -0.48 .. +0.18 when closed)
GATE_T, GATE_H = 0.012, 0.12   # low enough for AUTO to pass the 120 mm box over it
GATE_MASS = 0.20
GATE_LATCH_DEG = 10.0        # pushed this far -> latch releases
GATE_OPEN_DEG = 90.0         # east half swings north; panel ends up along the grid edge
GATE_BLOCKS = ((0, 4), (0, 5))   # grid segment blocked while the gate is closed
LANE_FENCE = (-0.80, -0.49)  # fixed fence along y = GATE_HINGE[1] between the border and the gate's west tip
POLE = (GATE_HINGE[0], GATE_HINGE[1], 0.020, 0.50)  # x, y, diameter, height
CONE = (2.65, 2.60, 0.08, 0.15)   # decorative cone (east margin)

# Ramp the manual bot must climb (triangular hump across the lane, north end).
RAMP = dict(x=(-0.75, -0.20), y=(2.45, 2.85), h=0.04)  # up over 0.20 m, down over 0.20 m

# CLONE BLOCKS (white 120 mm cubes). Each stands on a junction marked with a special sticker (rules mail,
# 2016): black centre, four 30x30 mm white squares, then a 30 mm black gap before the line resumes.
# Before pickup the sticker breaks the lines (not a junction); once the block is picked the intersection
# becomes a junction the robot may drive through. Judges choose the positions after the dry run.
#   Clone A: in the box zone; AUTO finds it (sonar), hands it over the fence, MANUAL puts it in the pit.
#            Its top carries a white "+" on black so the grid stays continuous once it fills the pit.
#   Clone B: on the sticker in front of the target hole (blocks the shot); AUTO carries it to the JEDI zone.
BOX_SIZE = 0.12
BOX_MASS = 0.08
BOX_ZONE = [(i, j) for i in (1, 2, 3) for j in (5, 6, 7, 8)]  # judges may place clone A on any of these
BOX_DEFAULT = (2, 6)
CLONE_B = (7, 3)             # sticker junction right in front of the target hole (2016 video)
JEDI = (5, 3)                # Jedi zone: a junction (white 90 mm square), same row, 2 columns west (2016 video)
JEDI_SIZE = 0.09
# Handover (2016): AUTO stands on a junction of the grid's west edge facing W and sets clone A down
# AUTO_GRIP_REACH ahead of its axle, beside the grid, in front of the manual bot (firmware auto_config.h).
AUTO_GRIP_REACH = 0.228
HANDOVER_ROWS = (7, 6, 8)


# Judges' choices: clone A anywhere in CLONE_A_ZONE, clone B on a junction of CLONE_B_ZONE (it must block the
# line of fire); both marked with a sticker. random_clones() draws them like the judges would.
CLONE_A_ZONE = BOX_ZONE
CLONE_B_ZONE = [(7, j) for j in range(0, 4)]   # on the line of fire (column 7), south of the target


def random_clones(rng):
    return tuple(rng.choice(CLONE_A_ZONE)), tuple(rng.choice(CLONE_B_ZONE))


def line_of_fire():
    """Segments (start_xy, end_xy) of the manual bot's shot, for drawing."""
    hx, hy, _ = hole_center()
    return [((SHOOT_ZONE[0], SHOOT_ZONE[1]), (hx, hy))]


def handover_junction(clone_a):
    """Grid-edge junction AUTO hands clone A over from (same rule as the firmware): the first of
    HANDOVER_ROWS whose east neighbour is not clone A's sticker and is connected to it."""
    for j in HANDOVER_ROWS:
        if tuple(clone_a) != (1, j) and segment_exists((0, j), (1, j)):
            return (0, j)
    return (0, HANDOVER_ROWS[0])
STICKER_SQ = 0.03            # sticker squares (rules say "3 mm"; the photo shows line-width squares)

# Pit (hole in the floor) at a grid junction on the west edge of the grid.
PIT_JUNCTION = (0, 3)
PIT_SIZE = 0.130             # square opening [m] (5 mm clearance per side around the 120 mm box)
PIT_DEPTH = 0.12             # box (0.12) fills it flush

# Target (2016 video: 0.375 +- 0.03 m cube, front face 0.11 +- 0.04 m north of the junction in front of it):
# cardboard cube standing ON the board over junction (7,4), east face at the board edge, round hole in the
# SOUTH face centred on column 7. 0.34 m with the face 130 mm behind (7,3) keeps 11 mm clear of ATMoBOT's
# 119 mm turning circle on (7,3) and (7,5).
TARGET = dict(x=(1.955, 2.295), y=(1.03, 1.37), h=0.34, hole_d=0.22, hole_z=0.20, hole_x=2.10, face="S",
              wall_t=0.008)


def hole_center():
    """(x, y, z) of the hole's centre in the target's front (south) face."""
    return TARGET["hole_x"], TARGET["y"][0], TARGET["hole_z"]

# Ball (ping-pong)
BALL_D = 0.040
BALL_MASS = 0.0027

# --------------------------------------------------------------------------
# Floor appearance / line-sensor model
# --------------------------------------------------------------------------
REFL_BLACK = 0.05
REFL_WHITE = 0.90
REFL_BLUE = 0.18
REFL_RED = 0.30
REFL_YELLOW = 0.70
REFL_PIT = 0.0

COLORS = {  # linear-ish RGB for rendering
    "black": (0.02, 0.02, 0.02),
    "white": (0.90, 0.90, 0.90),
    "blue": (0.10, 0.12, 0.65),
    "red": (0.80, 0.05, 0.05),
    "yellow": (0.95, 0.75, 0.05),
}


def junction_xy(i: int, j: int) -> tuple[float, float]:
    return (i * PITCH, j * PITCH)


def _seg_key(a, b):
    return (a, b) if a <= b else (b, a)


_MISSING = {_seg_key(a, b) for a, b in MISSING_SEGMENTS}


def segment_exists(a: tuple[int, int], b: tuple[int, int]) -> bool:
    """True if the white line between two 4-neighbour junctions is painted."""
    (i0, j0), (i1, j1) = a, b
    if abs(i0 - i1) + abs(j0 - j1) != 1:
        return False
    for i, j in (a, b):
        if not (0 <= i < NX and 0 <= j < NY):
            return False
    return _seg_key(a, b) not in _MISSING


def neighbours(n: tuple[int, int]):
    i, j = n
    for d in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        m = (i + d[0], j + d[1])
        if segment_exists(n, m):
            yield m


def all_segments():
    for i in range(NX):
        for j in range(NY):
            for m in ((i + 1, j), (i, j + 1)):
                if segment_exists((i, j), m):
                    yield (i, j), m


def pit_rect():
    cx, cy = junction_xy(*PIT_JUNCTION)
    h = PIT_SIZE / 2
    return (cx - h, cy - h, cx + h, cy + h)


def _in_rect(x, y, r):
    return r[0] <= x <= r[2] and r[1] <= y <= r[3]


def _sticker_label(u, v):
    """Clone sticker pattern in junction-local coords; None outside the sticker."""
    q = STICKER_SQ
    if max(abs(u), abs(v)) > 2.5 * q:
        return None
    on_v, on_u = abs(u) <= q / 2, abs(v) <= q / 2     # on the N-S / E-W arm
    if not (on_u or on_v):
        return "black"
    r = abs(v) if on_v and not on_u else abs(u) if on_u and not on_v else 0.0
    if r <= q / 2:
        return "black"          # centre square
    if r <= 1.5 * q:
        return "white"          # the four white squares
    return "black"              # gap before the line resumes


MARKS = {"stickers": (), "jedi": None}   # set by set_marks() at the judges' setup (after the dry run)


def set_marks(stickers=(), jedi=None):
    MARKS["stickers"] = tuple(stickers)
    MARKS["jedi"] = jedi


def floor_label(x: float, y: float, pit_state: str = "open") -> str:
    """Semantic label of the floor at (x, y).

    pit_state: "open" (hole), "covered" (dry-run cover, painted like grid) or
    "filled" (box inside; its top carries a white cross -> behaves like grid).
    """
    hw = LINE_W / 2
    if _in_rect(x, y, pit_rect()):
        if pit_state == "open":
            return "pit"
        # covered/filled: grid pattern continues across the pit
    # start squares and stub
    ax, ay = AUTO_START
    s = AUTO_START_SIZE / 2
    sx, sy = junction_xy(*AUTO_START_JUNCTION)
    if abs(x - sx) <= hw and sy <= y <= ay:
        return "white"
    if abs(x - ax) <= s and abs(y - ay) <= s:
        return "red"
    mx, my = MANUAL_START
    s = MANUAL_START_SIZE / 2
    if abs(x - mx) <= s and abs(y - my) <= s:
        return "yellow"
    zx, zy = SHOOT_ZONE
    s = SHOOT_ZONE_SIZE / 2
    if abs(x - zx) <= s and abs(y - zy) <= s and (abs(x - zx) >= s - 0.025 or abs(y - zy) >= s - 0.025):
        return "yellow"
    if not _in_rect(x, y, GRID_BOARD):
        return "blue"
    for (si, sj) in MARKS["stickers"]:
        lab = _sticker_label(x - si * PITCH, y - sj * PITCH)
        if lab is not None:
            return lab
    if MARKS["jedi"] is not None:
        jx, jy = junction_xy(*MARKS["jedi"])
        if abs(x - jx) <= JEDI_SIZE / 2 and abs(y - jy) <= JEDI_SIZE / 2:
            return "white"
    # white lines
    fi, fj = x / PITCH, y / PITCH
    i_near, j_near = round(fi), round(fj)
    # vertical line at column i_near (running along y)
    if abs(x - i_near * PITCH) <= hw and 0 <= i_near < NX:
        j0 = math.floor(fj)
        if (abs(y - j_near * PITCH) <= hw and 0 <= j_near < NY):
            # at a junction disc: white if the junction has any painted segment
            if any(True for _ in neighbours((i_near, j_near))):
                return "white"
        if 0 <= j0 < NY - 1 and segment_exists((i_near, j0), (i_near, j0 + 1)):
            return "white"
    if abs(y - j_near * PITCH) <= hw and 0 <= j_near < NY:
        i0 = math.floor(fi)
        if 0 <= i0 < NX - 1 and segment_exists((i0, j_near), (i0 + 1, j_near)):
            return "white"
    return "black"


_REFL = {"black": REFL_BLACK, "white": REFL_WHITE, "blue": REFL_BLUE, "red": REFL_RED,
         "yellow": REFL_YELLOW, "pit": REFL_PIT}


def reflectance(x: float, y: float, pit_state: str = "open") -> float:
    return _REFL[floor_label(x, y, pit_state)]


def qtr_reading(x: float, y: float, pit_state: str = "open", footprint: float = 0.006) -> int:
    """Simulated calibrated Pololu QTR-8RC value (0 = white ... 1000 = black).

    Averages reflectance over a small footprint (sensor spot ~6 mm)."""
    acc = 0.0
    n = 0
    for dx in (-footprint / 2, 0.0, footprint / 2):
        for dy in (-footprint / 2, 0.0, footprint / 2):
            acc += reflectance(x + dx, y + dy, pit_state)
            n += 1
    r = acc / n
    v = (REFL_WHITE - r) / (REFL_WHITE - REFL_BLACK)
    return int(max(0.0, min(1.0, v)) * 1000)


if __name__ == "__main__":  # quick ASCII render
    for j in range(int((FLOOR[3] - FLOOR[1]) / 0.05), -1, -1):
        y = FLOOR[1] + j * 0.05
        row = ""
        for k in range(int((FLOOR[2] - FLOOR[0]) / 0.025) + 1):
            x = FLOOR[0] + k * 0.025
            row += {"black": " ", "white": "#", "blue": ".", "red": "R", "yellow": "Y", "pit": "O"}[floor_label(x, y)]
        print(row)
