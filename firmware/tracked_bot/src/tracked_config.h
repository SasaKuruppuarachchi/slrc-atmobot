// tracked_config.h - every tuning constant of the TRACKED bot core (rough-terrain mini tracked robot, 2016 rebuild).
//
// Geometry and drive data come from cad/tools/tracked_geom.py (CAD single source of truth):
//   * Pololu 30T track set (#3035): 12-tooth sprockets on a 30-link loop at 85 mm centres -> pitch 9.44 mm and
//     113.3 mm of track per sprocket revolution (ESTIMATE from the loop geometry: calibrate with `C` over 1 m).
//   * track centres at y = +-55 mm -> geometric track width 110 mm.
//   * Olimex MG-12V-1:100-DE (N20, 12 V, 330 rpm, 100:1) with a 7-PPR magnetic encoder on the motor shaft,
//     decoded 4x in the HAL: 7 x 4 x 100 = 2800 counts per sprocket revolution (check: `C` after one marked turn).
//   * TB6612FNG driver: no 2 V bridge drop (unlike the L298N); stall 0.82 A per motor at 11 V < 1.2 A continuous.
#pragma once
#include <stdint.h>

namespace tcfg {
// ---------------------------------------------------------------- drive / encoders
const float MM_PER_REV = 113.33f;         // track travel per sprocket revolution (12 teeth x 9.44 mm, estimate)
const float TICKS_PER_REV = 2800.0f;      // 4 x 7 PPR x 100:1 gear ratio (measure: `C` command, see README)
const float MM_PER_TICK = MM_PER_REV / TICKS_PER_REV;
const float TRACK_MM = 110.0f;            // centre-to-centre of the tracks
const float SKID_K = 1.55f;               // effective/geometric track width for encoder yaw (skid steer); measured
                                          // value for silicone tracks on concrete is typically 1.3-1.8
const float VMAX = 500.0f;                // mm/s track speed at PWM 255 (~265 rpm loaded at 11.1 V; no load 330 rpm
                                          // at 12 V = 620 mm/s)
const int PWM_MIN = 25;                   // static friction dead band of gearbox + track
const float ACC = 900.0f;                 // mm/s^2 reference slew (both tracks)
// ---------------------------------------------------------------- per-track speed PI (PWM units)
const float SPD_KP = 0.25f;               // PWM per mm/s (= the JGA25 build's 0.35 x 360/500)
const float SPD_KI = 2.2f;                // PWM per mm (integral of the speed error)
const float SPD_I_MAX = 120.0f;           // anti-windup clamp of the integral term (PWM)
const int SPD_WIN = 4;                    // speed estimate window (steps of 10 ms)
// ---------------------------------------------------------------- manual / protocol
const uint32_t WATCHDOG_MS = 500;         // drive command must repeat at least this often
const int LINE_MAX = 47;
// ---------------------------------------------------------------- autonomous behaviour
const float V_CRUISE = 220.0f;            // mm/s
const float V_SLOW_MIN = 0.35f;           // fraction of cruise at the stop distance
const float V_BACK = 150.0f;              // reverse speed
const float W_TURN = 2.2f;                // rad/s max in-place turn rate
const float W_TURN_MIN = 0.7f;            // rad/s min (beats skid friction)
const float K_TURN = 3.0f;                // rad/s per rad
const float TURN_TOL_DEG = 5.0f;
const uint32_t TURN_TIMEOUT_MS = 5000;
const float K_HEADING = 2.0f;             // heading hold while cruising, rad/s per rad
const float W_HOLD_MAX = 0.8f;
const float RANGE_STOP = 250.0f;          // mm: obstacle -> stop and scan
const float RANGE_SLOW = 550.0f;          // mm: start slowing down
const float RANGE_CLEAR = 600.0f;         // mm: a scan direction is "open"
const float RANGE_NONE = 4000.0f;         // no echo = open
const float RANGE_MIN_VALID = 20.0f;      // HC-SR04 minimum
const int RANGE_CONFIRM = 3;              // consecutive close readings before stopping (noise)
const float SONAR_PITCH_IGNORE = 8.0f;    // deg nose down: the sonar looks into the ground (descending a slope)
const float SCAN_DEG = 60.0f;
const uint32_t SETTLE_MS = 250;           // stand still before a range sample
const uint32_t SAMPLE_MS = 200;           // average this long
const float BACK_MM = 120.0f;
const float ESCAPE_DEG = 75.0f;
// stall: commanded >= STALL_V_MIN but measured < STALL_FRAC of it for STALL_MS (both tracks averaged)
const float STALL_V_MIN = 50.0f;
const float STALL_FRAC = 0.2f;
const uint32_t STALL_MS = 1200;
// no progress: the belts report >= PROGRESS_MIN_MM of travel in PROGRESS_MS but the sonar range (a valid echo
// both times) changed less than PROGRESS_RANGE_MM -> pushing against something outside the sonar cone
const uint32_t PROGRESS_MS = 2000;
const float PROGRESS_MIN_MM = 100.0f;
const float PROGRESS_RANGE_MM = 40.0f;
const float PROGRESS_MAX_RANGE = 3000.0f;
// tilt (IMU): slow on slopes, back off when too steep, stop when about to roll over
const float PITCH_SLOW = 14.0f;           // deg: cruise x 0.6 beyond this
const float PITCH_MAX = 30.0f;            // deg nose up or down: back off + turn away
const float ROLL_MAX = 28.0f;             // deg: back off + turn towards the low side
const float TILT_FAULT = 50.0f;           // deg pitch or roll: motors off (on its side / upside down)
const uint32_t TILT_CONFIRM_MS = 300;
const uint32_t LEVEL_MS = 1000;           // level this long to clear a tilt fault
// ---------------------------------------------------------------- front gripper (joint values; the HAL maps them to
// servo pulses through src/joints_tracked.h + servo_joint.h). Presets from the CAD (cad/tracked_bot/README.md):
const float ARM_STOW = 32.0f;             // deg: driving pose, head clear of the sonar cone, pads 30 mm above ground
const float ARM_GRIP = 3.0f;              // deg: pads level, payload centre at z 25 (50 mm cube on the ground)
const float ARM_CARRY = 28.0f;            // deg: holding the payload, cube bottom >= 14 mm above ground
const float ARM_MIN = -8.0f, ARM_MAX = 40.0f;   // soft limits (CAD hard stops -12 / +44)
const float GAP_OPEN = 70.0f;             // mm: 10 mm each side of the 50 mm design payload
const float GAP_CLOSED = 47.0f;           // mm: 3 mm past contact -> the SG90 squeezes without stalling hard
const float GAP_HOME = 58.0f;             // mm: power-on / CAD build pose
const float GAP_MIN = 44.0f, GAP_MAX = 72.0f;   // soft limits (hard 41 / 74)
const float GAP_HOLDING = 52.0f;          // below this the gripper is assumed to hold something (AUTO carries it)
const float ARM_RATE = 90.0f;             // deg/s commanded arm slew (gentle with the payload)
const uint32_t GRIP_WAIT_MS = 450;        // gripper travel time before the arm moves (grab / release)
const uint32_t ARM_SETTLE_MS = 250;       // after the arm ramp reached its target
// ---------------------------------------------------------------- battery (3S LiPo through 20k/10k divider)
const uint16_t VBAT_PRESENT = 6000;       // mV: below this the robot runs from USB only (no motor power)
const uint16_t VBAT_WARN = 10800;         // 3.6 V/cell: cruise speed x 0.7, chirp every 10 s
const uint16_t VBAT_CUT = 10200;          // 3.4 V/cell for CUT_MS: motors off, latched until reset/button
const uint32_t VBAT_CUT_MS = 3000;
const float VBAT_TAU_MS = 800.0f;         // filter of the sense input
}  // namespace tcfg
