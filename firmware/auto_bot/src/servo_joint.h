// servo_joint.h - joint-space control of hobby servos through a mechanism (hardware independent).
//
// The cores command JOINT values (shoulder elevation in degrees, gripper gap in mm, ...). Between the joint and
// the servo there is a mechanism (a gear pair, a rack and pinion, a horn), so the servo pulse is
//     us = 1500 + trim_us + (q - q_at_center) * servo_deg_per_q * us_per_servo_deg       (clamped to us_min..us_max)
// with servo_deg_per_q taken from the CAD (gear_gain / rack_gain below) and trim_us from a bench calibration that
// the HAL stores in EEPROM. q is soft-limited to q_min..q_max and optionally slew-limited (units/s).
//
// The SAME file is used by both robots' HALs (firmware/auto_bot/src and firmware/manual_bot/src: Arduino only
// compiles files inside the sketch folder, so it is copied; firmware/tests/test_servo_joint.cpp checks that the
// copies are identical) and by the host unit test.
#pragma once
#include <stdint.h>

struct ServoJointSpec {
  float q_min, q_max;        // soft limits, joint units (deg or mm)
  float q_at_center;         // joint value with the servo shaft at its centre (1500 us + trim)
  float servo_deg_per_q;     // mechanism gain: servo shaft degrees per joint unit (sign = direction)
  float us_per_servo_deg;    // servo: pulse change per shaft degree (MG996R / MG90S ~ 10.3, SG90 ~ 10.0)
  uint16_t us_min, us_max;   // pulse range allowed (MG996R / MG90S / SG90 accept 500..2500 us = ~180 deg)
  float slew;                // max joint speed in units/s; 0 = no limit (the servo's own speed)
};

// External spur gear pair: servo gear pitch radius r_servo drives the joint gear r_joint. The mesh reverses the
// direction, the joint turns r_servo / r_joint times the servo angle -> servo deg per joint deg = -r_joint / r_servo.
inline float gear_gain(float r_servo, float r_joint) { return -r_joint / r_servo; }

// Parallel gripper: one pinion (pitch radius r_pinion) between two opposed racks, one per finger. A pinion turn of
// dθ moves each finger r·dθ, so the gap changes by -2·r·dθ -> servo deg per mm of gap = -90 / (π r).
inline float rack_gain(float r_pinion) { return -90.0f / (3.14159265f * r_pinion); }

struct ServoJoint {
  const ServoJointSpec* s = nullptr;
  float trim_us = 0.0f;      // calibration: pulse offset that makes q_at_center true on this robot
  float q = 0.0f;            // current (slew-limited) joint command

  void begin(const ServoJointSpec* spec, float q0, float trim = 0.0f) {
    s = spec;
    trim_us = trim;
    q = clamp_q(q0);
  }
  float clamp_q(float x) const { return x < s->q_min ? s->q_min : (x > s->q_max ? s->q_max : x); }

  // pulse width (us) for joint value qv, trim included, clamped to the allowed pulse range
  uint16_t pulse(float qv) const {
    float us = 1500.0f + trim_us + (clamp_q(qv) - s->q_at_center) * s->servo_deg_per_q * s->us_per_servo_deg;
    if (us < s->us_min) us = s->us_min;
    if (us > s->us_max) us = s->us_max;
    return (uint16_t)(us + 0.5f);
  }

  // joint value that a pulse corresponds to (for reports and the bench 'j' table)
  float q_of_pulse(uint16_t us) const {
    return s->q_at_center + ((float)us - 1500.0f - trim_us) / (s->servo_deg_per_q * s->us_per_servo_deg);
  }

  // advance the command towards q_target by at most slew*dt, return the pulse to write
  uint16_t update(float q_target, float dt_s) {
    float tgt = clamp_q(q_target);
    if (s->slew > 0.0f && dt_s > 0.0f) {
      float step = s->slew * dt_s, d = tgt - q;
      q += d > step ? step : (d < -step ? -step : d);
    } else {
      q = tgt;
    }
    return pulse(q);
  }

  bool reached(float q_target, float tol) const {
    float d = clamp_q(q_target) - q;
    return d <= tol && d >= -tol;
  }
};
