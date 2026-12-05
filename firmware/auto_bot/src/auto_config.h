// auto_config.h - tuning constants of the AUTO bot core (plain C++11, no Arduino headers).
//
// Geometry comes from docs/SPEC.md section 1 and sim/arena_spec.py. All distances in mm,
// speeds in mm/s, angles in degrees unless the name says otherwise.
#pragma once
#include <stdint.h>

namespace cfg {

// ---- arena grid --------------------------------------------------------------------------------
static const int   NX = 8;              // junction columns i = 0..7
static const int   NY = 10;             // junction rows    j = 0..9
static const int   NNODES = NX * NY;
static const float PITCH = 300.0f;      // junction spacing
static const int   START_I = 6, START_J = 9;   // stub from the red square ends at this junction
static const float STUB_LEN = 350.0f;   // axle travel start square -> (6,9)
static const int   PIT_I = 0, PIT_J = 3;     // pit junction; probed from (0,4)

// ---- robot geometry ----------------------------------------------------------------------------
static const float SENSOR_X = 85.0f;    // QTR sensor line ahead of the axle (kept at 85 when the axle moved 20 mm forward:
                                        // closer than ~80 the array sits inside a 150 mm clone sticker while turning on it)
static const float US_X = 85.0f;        // HC-SR04 front face ahead of the axle
static const float TRACK = 150.0f;      // wheel centre-centre
static const float WHEEL_D = 66.0f;
static const float TICKS_PER_REV = 360.0f;
static const float MM_PER_TICK = 3.14159265f * WHEEL_D / TICKS_PER_REV;   // 0.576
static const float QTR_PITCH = 9.525f;  // sensor pitch along Y

// ---- drive model (mm/s <-> PWM, and dead reckoning when no encoders are connected) --------------
// Buildable rebuild: 2 x N20 12 V 1:100 with 7 PPR hall encoders (Olimex MG-12V-1:100-DE datasheet: 330 rpm no-load
// and 0.17 N m / 0.9 A stall at 12 V), 66 mm wheels, TB6612FNG, 3S LiPo: ~10.9 V at the motor -> ~300 rpm no-load
// = 1.04 m/s; VMAX 1000 allows for the load (measure!). (2016: GB37Y3530 366 rpm + L298N -> 1150.)
// Motor model (also the SIL plant): |PWM| <= PWM_MIN -> wheel stalled, above it linear up to VMAX at 255:
//   v = sign(PWM) * (|PWM| - PWM_MIN) / (255 - PWM_MIN) * VMAX
// to_pwm() applies the exact inverse, so every speed > 0 maps to a PWM that actually moves the wheel.
static const float VMAX = 1000.0f;      // wheel speed at PWM 255
static const float PWM_MIN = 20.0f;     // motor dead band / minimum-PWM compensation offset; N20 estimate from no-load / stall
                                        // current 0.075 / 0.9 A = 8 % of 255 (measure: highest PWM that does not move the robot)
static const float LAG_MS = 125.0f;     // first-order wheel speed lag of the loaded drive: robot mass / (2 * back-EMF
                                        // damping) ~ 1.09 kg / (2 * 4.3 N s/m) (measure: PWM step, log the encoders)

// ---- per-wheel speed loop (needs the hall encoders; without ticks the output is the feed-forward alone) --------
// PWM = to_pwm(cmd)  [feed-forward, inverse motor model]
//     + SPD_KP * (v_ref - v_enc)            [v over the last SPD_WIN steps]
//     + SPD_KI * integral(v_ref - v_enc) dt  [= travel error in mm: exact, no differentiation of coarse ticks]
// v_ref is the first-order (LAG_MS) response of the commanded speed, i.e. what the feed-forward alone should
// give. The loop therefore only corrects model error (load, slope, a weaker motor, dead band, battery voltage)
// and stays quiet during the normal acceleration transient. Design: plant ~4.3 (mm/s)/PWM, tau 125 ms, ~35 ms
// measurement delay -> crossover ~10 rad/s (KP = 10 * tau / 4.3), integral time = tau (KI = KP / tau).
static const float SPD_KP = 0.29f;      // PWM per mm/s
static const float SPD_KI = 2.3f;       // PWM per mm of travel error
static const float SPD_I_MAX = 90.0f;   // PWM, anti-windup clamp of the integral term
static const int   SPD_WIN = 5;         // speed window (steps of 10 ms)

// ---- speeds ------------------------------------------------------------------------------------
static const float V_CRUISE = 200.0f;   // line following
static const float V_SLOW = 100.0f;     // approaching an object seen by the ultrasonic
static const float V_CREEP = 80.0f;     // pit probe, handover creep, backing off
static const float V_TURN = 120.0f;     // in-place turn wheel speed
static const float V_TURN_SLOW = 70.0f; // last 30 deg of a turn

// ---- line sensor thresholds (calibrated 0 = white ... 1000 = black) ------------------------------
static const uint16_t TH_WHITE = 500;   // below = sensor sees the white line
static const float    BG_LEVEL = 700.0f;// whiteness = max(0, BG_LEVEL - v): ignores blue/red floor

// ---- line-follow PD (output = differential wheel speed in mm/s, independent of VMAX) ----------------
static const float KP = 3.57f;          // mm/s per mm of line offset (pure pursuit ~4.1 at 200 mm/s)
static const float KD = 0.137f;         // (mm/s) per (mm/s) of offset rate
static const float U_MAX = 123.5f;      // clamp of the steering term (mm/s)

// ---- junction / segment logic ------------------------------------------------------------------
static const float JUNC_ACCEPT_MIN = 100.0f;  // sensor distance from last node before crossings count
static const float JUNC_ACCEPT_EARLY = 120.0f;// ... and not earlier than expected-120
static const float LINE_HALF = 15.0f;         // half the white line width
static const float LOST_CONFIRM = 8.0f;       // mm of no line before "lost"
static const float LINE_END_WINDOW = 45.0f;   // line end accepted as a node within expected-45 (a clone sticker
                                              // breaks the line at expected-75: that gap must not look like a dead end)
static const float SILENT_MARGIN = 50.0f;     // no crossing by expected+50 -> straight-only node
static const float BAND_MID_MAX = 110.0f;     // crossing bands up to this long (90 mm Jedi patch) -> use the midpoint
static const float BRIDGE_WIN = 110.0f;       // +-sensor window around a sticker junction: odometry only, no steering
// Clone sticker signature (2016 rules: black 150 mm square, black centre, four white squares on the arms):
// over the black centre the side squares whiten both ends of the array while the centre sensors see black.
// No line, crossing or Jedi patch looks like that. Its middle is the junction centre.
static const float STICKER_WIN = 60.0f;       // accept the signature within expected +-60
static const float SPLIT_MIN = 6.0f, SPLIT_MAX = 50.0f;   // plausible length of the signature (30 mm squares)
static const float JEDI_BAND_MIN = 60.0f;     // crossing band longer than this = the 90 mm Jedi patch
static const float GAP_FAIL = 70.0f;          // line lost mid-segment for this long -> error
static const float SETTLE_MS = 120.0f;        // stand still after stopping on a node

// ---- turns -------------------------------------------------------------------------------------
static const float TURN_GATE = 45.0f;   // ignore centre sensors until target-45 deg
static const float TURN_SLOW_AT = 30.0f;// slow down for the last 30 deg
static const float TURN_GIVEUP = 60.0f; // stop at target+60 deg even without a line
static const float TURN_POS_LEAD = 4.0f;// stop when the line position is within 4 mm of centre

// ---- arm / gripper presets (SPEC section 1) ------------------------------------------------------
static const int16_t ARM_GRIP = -8, ARM_CARRY = 85, ARM_STOW = 90;   // CARRY 85: with a block the CoM stays behind the axle (CAD: 60 deg puts it on the front skid)
static const int16_t GRIP_OPEN = 140, GRIP_CLOSED = 117;  // 3 mm past contact on the 120 mm box: grips without stalling the MG90S
static const float   ARM_RATE = 150.0f;     // deg/s commanded slew (gentle with the payload)
static const uint32_t GRIP_WAIT_MS = 350;   // gripper travel time
static const uint32_t ARM_SETTLE_MS = 200;  // after the arm ramp reached its target

// ---- ultrasonic object handling --------------------------------------------------------------------
static const float US_MAX_VALID = 600.0f;
static const float BOX_HALF = 60.0f;        // 120 mm box
static const float BOX_STOP = 83.0f;        // HC-SR04 reading with the box centred in the gripper
static const float US_STOP_LEAD = 3.0f;     // latency compensation at V_SLOW
static const float US_SLOW_RANGE = 120.0f;  // slow down when within stop+120
// valid implied object-centre position (mm from the sweep/approach start node)
static const float BOX_WIN_LO = 150.0f, BOX_WIN_HI = 1050.0f;   // columns 3..1 from column 4
static const float CLONE2_WIN_LO = 200.0f, CLONE2_WIN_HI = 400.0f; // clone centre 300 mm ahead of its approach node

// ---- mission -----------------------------------------------------------------------------------
static const int   SWEEP_START_I = 4;       // sweep each row westward from column 4 ...
static const int   SWEEP_END_I = 1;         // ... to column 1 (box zone is columns 1..3)
static const int   N_SWEEP_ROWS = 3;
static const int   SWEEP_ROWS[N_SWEEP_ROWS] = {8, 7, 6};   // BOX_ZONE rows (the gate swings through row 5)
// Sonar use (HC-SR04, fused with the Sharp below 250 mm in the HAL): measured standing still, averaged.
static const float US_MIN_VALID = 20.0f;       // HC-SR04 minimum range; closer readings are garbage
static const uint32_t US_AVG_MS = 300;         // averaging window
static const int   US_AVG_MIN_N = 5;           // fewer valid readings = no echo
// Grabbing a clone block: approach with the arm up and the gripper open, stop on the sonar, then creep until
// the block face reads BOX_STOP (block centre exactly under the grip point) before lowering and closing.
static const float GRAB_TOL = 2.0f;            // mm
static const int   GRAB_ITERS = 3;             // correction passes
static const float GRAB_MAX_CORR = 40.0f;      // largest single correction
static const float ALIGN_TOL = 1.0f;           // square-up: line within 1 mm of the array centre (0.7 deg)
static const float ALIGN_K = 3.0f;             // (mm/s wheel speed) per mm of line offset
static const float V_ALIGN_MAX = 40.0f, V_ALIGN_MIN = 12.0f;   // mm/s; MIN keeps the PWM above the dead band
static const uint32_t ALIGN_MS = 1500;
// Handover beside the grid (2016): AUTO stands on a junction of the grid's west edge facing W and sets clone A
// down 228 mm ahead of the axle = 78 mm outside the board, in front of the manual bot waiting in its lane.
static const int   HANDOVER_I = 0;
static const int   N_HANDOVER_ROWS = 3;
static const int   HANDOVER_ROWS[N_HANDOVER_ROWS] = {7, 6, 8};  // first one whose east neighbour is free
static const float DROP_CLEAR_MM = 230.0f;     // drop spot clear: no echo closer than this (block face lands at 83)
static const float PICKUP_GONE_MM = 150.0f;    // after the drop the sonar sees the block at ~83 mm ...
static const uint32_t PICKUP_CONFIRM_MS = 600; // ... gone (no echo < 150 mm) for this long = collected
static const uint32_t PICKUP_TIMEOUT_MS = 30000;
// Gate check from (0,4) facing N: the closed panel is ~109 mm ahead of the sonar face
static const float GATE_SEEN_MM = 200.0f;
static const int   GATE_TRIES = 3;
static const float PIT_PROBE_LEN = 280.0f;  // max creep: an open pit stops it at ~150 mm (line lost), the box-top cross ends at ~230 mm; caster reaches the pit at 320
static const uint32_t PIT_RETRY_MS = 2000;  // wait before probing again
static const float PIT_BAND_MIN = 150.0f;   // ignore wide bands closer than this (junction (0,4) itself)
static const float PIT_CLEAR_MM = 300.0f;   // sonar echo closer than this at (0,4): manual bot busy at the pit
static const float PIT_OBST_MM = 150.0f;    // abort a running probe if the sonar sees something this close
static const float PIT_LOST_MM = 25.0f;     // no line for this long during a probe = open pit (box/pit gap is ~5 mm)
static const uint32_t PIT_BUSY_MS = 500;    // re-check interval while the pit area is busy

// ---- 2016 rules: lane gate, clone blocks, Jedi zone -------------------------------------------------
// The judges' marks are on the floor during the dry run: the DFS records clone stickers and the Jedi patch
// in the map (bits 5/6). The sticker north of the pit is clone A, the one south of it clone B. Each clone is
// approached from the neighbour with the shortest path, facing the sticker; the Jedi junction likewise, but
// never from the line-of-fire row (the block is lowered 228 mm ahead of the axle = on the junction).
// Fallbacks, used only when the dry run did not see a mark: clone A -> row sweep, clone B/Jedi -> below.
static const int   CLONE_B_I = 7, CLONE_B_J = 3;   // sticker junction in front of the target hole (2016 video)
static const int   JEDI_I = 5, JEDI_J = 3;         // Jedi zone (white 90 mm square on a junction)
// The manual bot shoots north up column 7 (south of the target, rows 0..3) into the south-facing hole
static const int   FIRE_I = 7, FIRE_J_MAX = 3;
// Lane gate: panel pivoting about its centre on the grid edge (-0.15, 1.40); closed, its east half blocks
// segment (0,4)-(0,5). AUTO approaches (0,4) via column 1 (never via (0,5)), faces N and pushes the panel
// north with its nose; past 10 deg the latch releases and the panel swings to +90 (along the grid edge).
static const int   GATE_I = 0, GATE_S_J = 4, GATE_N_J = 5;  // blocked segment while the gate is closed
static const float GATE_PUSH_V = 100.0f;    // speed cap while the nose pushes the panel
static const float GRIP_REACH = 228.0f;     // grip centre ahead of the axle at ARM_GRIP (pivot x 50 + 180 cos 8 deg)
static const float JEDI_CREEP = PITCH - GRIP_REACH;  // 72 mm: block centre over the Jedi junction

// ---- path planner costs (turn-aware BFS / Dijkstra on (node, heading)) -------------------------------
static const uint8_t COST_EDGE = 4, COST_TURN90 = 2, COST_TURN180 = 3;

}  // namespace cfg
