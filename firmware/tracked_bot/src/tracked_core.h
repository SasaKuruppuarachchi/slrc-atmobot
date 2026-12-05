// tracked_core.h - hardware-independent core of the TRACKED bot (2016 rough-terrain mini tracked robot, rebuilt).
//
// Plain C++11, no Arduino headers, no heap. Used by tracked_bot.ino and by the simulators via ctypes
// (firmware/build/libtracked_core.so). The HAL never makes decisions: it fills TrackedInputs every 10 ms,
// calls tracked_step() and applies TrackedOutputs.
//
// Drive: skid-steer Pololu silicone tracks, one N20 gearmotor + quadrature hall encoder per track (coaxial with
// its drive sprocket: left track driven at the rear, right at the front), per-track speed PI with feed-forward.
// Modes: IDLE, MANUAL (serial / Bluetooth commands with a watchdog), AUTO (obstacle-avoiding rough-terrain
// explorer: cruise with IMU heading hold, sonar scan, stall and tilt recovery).
// Front gripper: the core commands JOINT values (arm elevation in deg, pad gap in mm, see tracked_config.h);
// the HAL maps them to servo pulses (src/joints_tracked.h + servo_joint.h, per-robot trims in EEPROM).
//
// ASCII protocol, one command per line ('\n', optional '\r'), letter case-insensitive, integer arguments
// separated by spaces/commas (USB serial 115200 and HC-05 9600 share it):
//   D <v_mm_s> <w_mrad_s>   body velocity (closed loop), MANUAL; repeat within 500 ms (watchdog)
//   T <l_mm_s> <r_mm_s>     per-track speed (closed loop), MANUAL; watchdog
//   P <l_pwm> <r_pwm>       open-loop PWM -255..255 (calibration), MANUAL; watchdog
//   A                       start the autonomous run           M   manual mode (stop)
//   X                       stop everything -> IDLE            S   one status line now
//   R <ms>                  status line every <ms> (0 = off, min 50)
//   V <mm_s>                autonomous cruise speed (50..VMAX)
//   K <kp_x1000> <ki_x1000> speed-loop gains (PWM per mm/s, PWM per mm) x 1000
//   C                       encoder counts line (calibration: drive 1 m, read counts)
//   G <arm_deg> <gap_mm>    gripper joint targets (clamped to the soft limits), not in AUTO
//   H <n>                   gripper preset, not in AUTO: 0 STOW (arm up, gap kept), 1 READY (arm down, open),
//                           2 GRAB (close, then lift to CARRY), 3 RELEASE (arm down, then open), 4 CARRY
// In AUTO the arm goes to CARRY when the gripper holds something (gap < GAP_HOLDING), else to STOW.
// Replies are queued text lines; the HAL drains them with tracked_tx_pop().
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
  uint32_t t_ms;
  int32_t enc_l, enc_r;     // quadrature counts, + = that track moves the robot forward
  float range_mm;           // forward HC-SR04 range; <= 0 = no echo
  float pitch_deg;          // + = nose up
  float roll_deg;           // + = left side up
  float yaw_rate_dps;       // gyro z, + = counter-clockwise (turning left)
  uint16_t vbat_mv;         // battery voltage (after the divider is undone)
  uint8_t imu_ok;           // 1 when pitch/roll/yaw_rate are valid
  uint8_t button;           // 1 while the start button is pressed
} TrackedInputs;

typedef struct {
  int16_t pwm_l, pwm_r;     // -255..255, + = forward
  uint8_t state;            // TRK_S_*
  uint8_t mode;             // TRK_M_*
  uint8_t led;              // status LED on/off
  uint8_t buzzer;           // active buzzer on/off
  int16_t v_ref_l, v_ref_r; // mm/s reference of the speed loop (telemetry)
  int16_t arm_ddeg;         // arm elevation command, 0.1 deg (slewed by the core)
  int16_t gap_dmm;          // gripper pad gap command, 0.1 mm (the HAL's ServoJoint slews it)
} TrackedOutputs;

enum {
  TRK_S_IDLE = 0, TRK_S_MANUAL = 1, TRK_S_CRUISE = 2, TRK_S_SCAN_LEFT = 3, TRK_S_SCAN_RIGHT = 4, TRK_S_TURN = 5,
  TRK_S_BACKUP = 6, TRK_S_TILT_RECOVER = 7, TRK_S_TILT_FAULT = 8, TRK_S_LOW_BATT = 9, TRK_S_COUNT = 10
};
enum { TRK_M_IDLE = 0, TRK_M_MANUAL = 1, TRK_M_AUTO = 2 };

void tracked_init(void);
void tracked_rx_byte(uint8_t c);
void tracked_step(const TrackedInputs *in, TrackedOutputs *out);   // every 10 ms
int tracked_tx_pop(char *buf, int max);   // copies the next queued line (with '\n'); returns its length, 0 = none
const char *tracked_state_name(uint8_t state);

// diagnostics (telemetry, tests, simulator HUD)
typedef struct {
  float v_l, v_r;           // measured belt speeds (mm/s)
  float x_mm, y_mm, yaw_deg;  // dead reckoning (IMU yaw when available)
  float range_f;            // range used by the behaviour (mm, RANGE_NONE when no echo)
  float vbat_f;             // filtered battery (mV)
  float i_l, i_r;           // speed-loop integral terms (PWM)
  float yaw_goal_deg;
  uint32_t cmd_count, err_count;
  uint16_t scans, backups, stalls, tilt_events;
  uint8_t watchdog;         // 1 while the manual watchdog holds the tracks stopped
  uint8_t low_warn;         // 1 below VBAT_WARN
  uint8_t last_reason;      // TRK_R_*: why the last BACKUP / TURN started
  uint8_t grip_seq;         // gripper sequence step (0 = none)
  float arm_target, gap_target;   // gripper joint targets (deg, mm)
} TrackedDebug;
enum { TRK_R_NONE = 0, TRK_R_OBSTACLE = 1, TRK_R_STALL = 2, TRK_R_PITCH = 3, TRK_R_ROLL = 4, TRK_R_BLOCKED = 5,
       TRK_R_NO_PROGRESS = 6 };
void tracked_get_debug(TrackedDebug *dbg);

#ifdef __cplusplus
}  // extern "C"

#if !defined(__AVR__)
#include <stddef.h>
static_assert(sizeof(TrackedInputs) == 32 && offsetof(TrackedInputs, range_mm) == 12 &&
              offsetof(TrackedInputs, vbat_mv) == 28 && offsetof(TrackedInputs, button) == 31, "TrackedInputs ABI");
static_assert(sizeof(TrackedOutputs) == 16 && offsetof(TrackedOutputs, v_ref_l) == 8 &&
              offsetof(TrackedOutputs, arm_ddeg) == 12, "TrackedOutputs ABI");
#endif
#endif
