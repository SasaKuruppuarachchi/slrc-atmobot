// manual_core.h - hardware-independent core of the MANUAL bot (SLRC 2016 "Avengers").
//
// Plain C++11, no Arduino headers, no heap. Used by manual_bot.ino and by the simulators via ctypes.
// Contract: docs/SPEC.md section 4. Additions beyond the SPEC are marked [ext].
//
// Bluetooth ASCII protocol, one command per line ('\n', optional '\r'), case-insensitive letter,
// integer arguments separated by spaces/commas:
//   D <v_mm_s> <w_mrad_s>    body-velocity drive (used by the GT pilot)
//   T <left_pwm> <right_pwm> tank drive (used by the phone/gamepad app)
//   L <deg>                  claw lift angle psi (clamped -30 ... 90)
//   C <mm>                   claw gap (clamped 0 ... 150)
//   F <pwm>                  flywheel PWM 0..255
//   S                        feed one ball (servo push, auto-retract); up to 5 queued
//   X                        stop everything (drive, flywheel, feeder queue) immediately
// Watchdog: no drive command (D/T) for 300 ms => motors stop.
// Malformed lines and lines longer than 47 characters are ignored.
#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { uint32_t t_ms; } ManualInputs;
typedef struct {
  int16_t pwm_l, pwm_r;   // applied to both wheels of each side (-255 ... 255, + = forward)
  int16_t lift_deg;  int16_t claw_mm;
  int16_t fly_pwm;   uint8_t feed;  // feed = 1 while the feeder servo is pushing
} ManualOutputs;

void manual_init(void);
void manual_rx_byte(uint8_t c);                                // feed bytes from Serial/Bluetooth
void manual_step(const ManualInputs *in, ManualOutputs *out);  // 100 Hz

// [ext] diagnostics (optional)
typedef struct {
  uint32_t cmd_count;     // accepted command lines
  uint32_t err_count;     // rejected lines (unknown letter, bad args, overflow)
  uint8_t  watchdog;      // 1 while the drive watchdog holds the motors stopped
  uint8_t  feed_queue;    // queued feed requests
  char     last_cmd;      // letter of the last accepted command (0 if none)
  int16_t  target_l, target_r;  // drive targets before slew limiting
} ManualDebug;
void manual_get_debug(ManualDebug *dbg);

#ifdef __cplusplus
}  // extern "C"

#if !defined(__AVR__)
#include <stddef.h>
static_assert(sizeof(ManualInputs) == 4, "ManualInputs ABI");
static_assert(sizeof(ManualOutputs) == 12 && offsetof(ManualOutputs, fly_pwm) == 8 &&
              offsetof(ManualOutputs, feed) == 10, "ManualOutputs ABI");
#endif
#endif
