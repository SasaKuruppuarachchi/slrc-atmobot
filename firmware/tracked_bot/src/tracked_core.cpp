// tracked_core.cpp - see tracked_core.h. Plain C++11, no heap, no Arduino headers.
#include "tracked_core.h"

#include <math.h>
#include <string.h>

#include "tracked_config.h"

using namespace tcfg;

namespace {

const float PI_F = 3.14159265f;
const float DEG = PI_F / 180.0f;

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float fabsf_(float v) { return v < 0 ? -v : v; }
float signf(float v) { return v < 0 ? -1.0f : 1.0f; }
float wrap_pi(float a) {
  while (a > PI_F) a -= 2 * PI_F;
  while (a < -PI_F) a += 2 * PI_F;
  return a;
}

// ------------------------------------------------------------------ text output queue
const int TXQ = 384;
struct TxQueue {
  char buf[TXQ];
  int head, tail;   // head = write, tail = read
  int used() const { return (head - tail + TXQ) % TXQ; }
  void push_line(const char *s) {
    int n = (int)strlen(s);
    if (n + 1 > TXQ - 1 - used()) return;           // drop whole line when full
    for (int k = 0; k < n; ++k) { buf[head] = s[k]; head = (head + 1) % TXQ; }
    buf[head] = '\n';
    head = (head + 1) % TXQ;
  }
  int pop_line(char *out, int max) {
    if (head == tail || max < 2) return 0;
    int n = 0;
    while (tail != head) {
      char c = buf[tail];
      tail = (tail + 1) % TXQ;
      if (n < max - 1) out[n++] = c;
      if (c == '\n') break;
    }
    out[n] = 0;
    return n;
  }
};

// small formatter (no printf: avr-libc printf has no float support by default)
struct Fmt {
  char s[160];
  int n;
  Fmt() : n(0) { s[0] = 0; }
  Fmt &str(const char *t) {
    while (*t && n < (int)sizeof(s) - 1) s[n++] = *t++;
    s[n] = 0;
    return *this;
  }
  Fmt &i(long v) {
    char tmp[12];
    int k = 0;
    bool neg = v < 0;
    unsigned long u = neg ? (unsigned long)(-v) : (unsigned long)v;
    do { tmp[k++] = (char)('0' + u % 10); u /= 10; } while (u && k < 11);
    if (neg && n < (int)sizeof(s) - 1) s[n++] = '-';
    while (k && n < (int)sizeof(s) - 1) s[n++] = tmp[--k];
    s[n] = 0;
    return *this;
  }
  Fmt &f1(float v) {   // one decimal
    long t = (long)(v * 10.0f + (v < 0 ? -0.5f : 0.5f));
    if (t < 0) { str("-"); t = -t; }
    i(t / 10).str(".").i(t % 10);
    return *this;
  }
};

// ------------------------------------------------------------------ state
struct Track {
  float target;      // requested speed (mm/s), before slew
  float ref;         // slewed reference
  float integ;       // PI integral (PWM)
  float v;           // measured speed
  int32_t hist[SPD_WIN + 1];
  uint32_t thist[SPD_WIN + 1];
  int pwm;
};

struct Core {
  // protocol
  char line[LINE_MAX + 1];
  int len;
  bool overflow;
  TxQueue tx;
  uint32_t cmd_count, err_count;
  // time
  uint32_t now, last_t;
  bool first;
  float dt;
  // drive
  Track L, R;
  int hidx, hfill;
  int32_t enc_l0, enc_r0;
  bool open_loop;           // P command active
  int pwm_cmd_l, pwm_cmd_r;
  uint32_t last_drive_ms;
  bool watchdog;
  float kp, ki;
  // odometry
  float x, y, yaw;
  float odo_abs;            // |ds| accumulated (backup distance)
  // mode / state
  uint8_t mode, state;
  uint32_t state_t0;
  // behaviour
  float v_cruise;
  float yaw_hold, yaw0, yaw_goal;
  uint8_t turn_next;
  uint32_t turn_t0;
  float range_f;
  int close_count;
  float sample_sum;
  int sample_n;
  float rng_left, rng_right;
  float back_start, back_mm, escape_sign_next, escape_deg;
  uint8_t back_kind;         // state id used while backing (BACKUP or TILT_RECOVER)
  uint32_t stall_t0;
  bool stall_on;
  uint32_t prog_t0;
  float prog_odo0, prog_rng0;
  uint32_t tilt_t0, level_t0, fault_t0;
  bool tilt_on;
  uint8_t last_reason;
  uint16_t scans, backups, stalls, tilt_events;
  // inputs cache
  float pitch, roll, yaw_rate;
  bool imu_ok;
  // battery
  float vbat_f;
  bool vbat_init;
  uint32_t cut_t0;
  bool cut_on, low_warn;
  uint32_t warn_chirp_t;
  // UI
  uint8_t button_prev;
  int beeps;
  uint32_t beep_t;
  bool beep_on;
  uint32_t tel_ms, tel_last;
  bool status_now, counts_now;
  int32_t enc_l_raw, enc_r_raw;
  // front gripper (joint space)
  float arm_target, arm_cmd, gap_target;
  uint8_t grip_seq;
  uint32_t grip_t0;
};

Core C;

const char *const NAMES[TRK_S_COUNT] = {"IDLE", "MANUAL", "CRUISE", "SCAN_LEFT", "SCAN_RIGHT", "TURN", "BACKUP",
                                        "TILT_RECOVER", "TILT_FAULT", "LOW_BATT"};

void beep(int n) { C.beeps += n; }

void set_state(uint8_t s) {
  if (s != C.state) {
    C.state = s;
    C.state_t0 = C.now;
    C.prog_t0 = C.now;
    C.prog_odo0 = C.odo_abs;
    C.prog_rng0 = RANGE_NONE;
    Fmt f;
    f.str("> ").str(NAMES[s]);
    C.tx.push_line(f.s);
  }
}

void stop_tracks() {
  C.L.target = C.R.target = 0;
  C.open_loop = false;
}

void set_body(float v, float w) {
  float half = w * TRACK_MM * SKID_K / 2.0f;
  float l = v - half, r = v + half;
  float m = fabsf_(l) > fabsf_(r) ? fabsf_(l) : fabsf_(r);
  float lim = VMAX * 0.95f;
  if (m > lim) { l *= lim / m; r *= lim / m; }
  C.L.target = l;
  C.R.target = r;
  C.open_loop = false;
}

void enter_idle() {
  C.mode = TRK_M_IDLE;
  stop_tracks();
  set_state(TRK_S_IDLE);
}

void start_turn(float goal, uint8_t next) {
  C.yaw_goal = wrap_pi(goal);
  C.turn_next = next;
  C.turn_t0 = C.now;
  set_state(TRK_S_TURN);
}

void start_backup(uint8_t reason, float mm, float escape_deg, uint8_t kind) {
  C.last_reason = reason;
  C.back_start = C.odo_abs;
  C.back_mm = mm;
  C.escape_deg = escape_deg;
  C.back_kind = kind;
  C.backups++;
  beep(reason == TRK_R_STALL ? 3 : 2);
  set_state(kind);
}

void start_auto() {
  C.mode = TRK_M_AUTO;
  C.cut_on = false;
  C.yaw_hold = C.yaw;
  C.close_count = 0;
  C.stall_on = false;
  C.tilt_on = false;
  beep(2);
  set_state(TRK_S_CRUISE);
}

void enter_manual() {
  if (C.mode != TRK_M_MANUAL) {
    C.mode = TRK_M_MANUAL;
    stop_tracks();
    set_state(TRK_S_MANUAL);
  }
}

// ------------------------------------------------------------------ protocol
bool parse_ints(const char *p, long *v, int n) {
  for (int k = 0; k < n; ++k) {
    while (*p == ' ' || *p == ',' || *p == '\t') ++p;
    bool neg = false;
    if (*p == '-' || *p == '+') { neg = (*p == '-'); ++p; }
    if (*p < '0' || *p > '9') return false;
    long a = 0;
    int digits = 0;
    while (*p >= '0' && *p <= '9') {
      if (++digits > 6) return false;
      a = a * 10 + (*p - '0');
      ++p;
    }
    v[k] = neg ? -a : a;
  }
  while (*p == ' ' || *p == ',' || *p == '\t') ++p;
  return *p == 0;
}

void grip_preset(long n) {
  C.grip_seq = 0;
  switch (n) {
    case 0: C.arm_target = ARM_STOW; break;
    case 1: C.arm_target = ARM_GRIP; C.gap_target = GAP_OPEN; break;
    case 2: C.gap_target = GAP_CLOSED; C.grip_seq = 1; C.grip_t0 = C.now; break;     // close, then lift
    case 3: C.arm_target = ARM_GRIP; C.grip_seq = 2; break;                            // lower, then open
    default: C.arm_target = ARM_CARRY; break;
  }
}

void reply_ok(char c) {
  char s[6] = {'O', 'K', ' ', c, 0, 0};
  C.tx.push_line(s);
}

void handle_line(const char *s) {
  while (*s == ' ') ++s;
  if (!*s) return;
  char c = *s;
  if (c >= 'a' && c <= 'z') c = (char)(c - 32);
  const char *a = s + 1;
  long v[2];
  bool ok = true;
  switch (c) {
    case 'D':
    case 'T':
    case 'P':
      if (!parse_ints(a, v, 2)) { ok = false; break; }
      if (C.state == TRK_S_TILT_FAULT || C.state == TRK_S_LOW_BATT) { ok = false; break; }
      enter_manual();
      C.last_drive_ms = C.now;
      C.watchdog = false;
      if (c == 'D') {
        set_body(clampf((float)v[0], -VMAX, VMAX), clampf((float)v[1], -6000, 6000) / 1000.0f);
      } else if (c == 'T') {
        C.L.target = clampf((float)v[0], -VMAX, VMAX);
        C.R.target = clampf((float)v[1], -VMAX, VMAX);
        C.open_loop = false;
      } else {
        C.open_loop = true;
        C.pwm_cmd_l = (int)clampf((float)v[0], -255, 255);
        C.pwm_cmd_r = (int)clampf((float)v[1], -255, 255);
      }
      break;
    case 'A':
      if (!parse_ints(a, v, 0) || C.state == TRK_S_TILT_FAULT) { ok = false; break; }
      start_auto();
      break;
    case 'M':
      if (!parse_ints(a, v, 0)) { ok = false; break; }
      C.mode = TRK_M_IDLE;  // force re-entry
      enter_manual();
      break;
    case 'X':
      if (!parse_ints(a, v, 0)) { ok = false; break; }
      enter_idle();
      break;
    case 'S':
      if (!parse_ints(a, v, 0)) { ok = false; break; }
      C.status_now = true;
      break;
    case 'C':
      if (!parse_ints(a, v, 0)) { ok = false; break; }
      C.counts_now = true;
      break;
    case 'R':
      if (!parse_ints(a, v, 1) || v[0] < 0) { ok = false; break; }
      C.tel_ms = v[0] == 0 ? 0 : (uint32_t)(v[0] < 50 ? 50 : v[0]);
      break;
    case 'V':
      if (!parse_ints(a, v, 1)) { ok = false; break; }
      C.v_cruise = clampf((float)v[0], 50, VMAX);
      break;
    case 'G':
      if (!parse_ints(a, v, 2) || C.mode == TRK_M_AUTO) { ok = false; break; }
      C.grip_seq = 0;
      C.arm_target = clampf((float)v[0], ARM_MIN, ARM_MAX);
      C.gap_target = clampf((float)v[1], GAP_MIN, GAP_MAX);
      break;
    case 'H':
      if (!parse_ints(a, v, 1) || v[0] < 0 || v[0] > 4 || C.mode == TRK_M_AUTO) { ok = false; break; }
      grip_preset(v[0]);
      break;
    case 'K':
      if (!parse_ints(a, v, 2) || v[0] < 0 || v[1] < 0) { ok = false; break; }
      C.kp = v[0] / 1000.0f;
      C.ki = v[1] / 1000.0f;
      break;
    default:
      ok = false;
  }
  if (ok) {
    C.cmd_count++;
    if (c != 'D' && c != 'T' && c != 'P') reply_ok(c);
  } else {
    C.err_count++;
    C.tx.push_line("ERR");
  }
}

// ------------------------------------------------------------------ drive
float ff_pwm(float v) {
  if (fabsf_(v) < 1.0f) return 0;
  return signf(v) * (PWM_MIN + fabsf_(v) / VMAX * (255 - PWM_MIN));
}

void speed_loop(Track &T) {
  float step = ACC * C.dt;
  T.ref += clampf(T.target - T.ref, -step, step);
  if (fabsf_(T.ref) < 1.0f && fabsf_(T.target) < 1.0f) {
    T.ref = 0;
    T.integ = 0;
    T.pwm = 0;
    return;
  }
  float e = T.ref - T.v;
  float integ = clampf(T.integ + C.ki * e * C.dt, -SPD_I_MAX, SPD_I_MAX);
  float u = ff_pwm(T.ref) + C.kp * e + integ;
  if (u > 255 || u < -255) {            // anti-windup: keep the integral when it would drive deeper into saturation
    if ((u > 255 && e > 0) || (u < -255 && e < 0)) integ = T.integ;
    u = clampf(ff_pwm(T.ref) + C.kp * e + integ, -255, 255);
  }
  T.integ = integ;
  if (T.ref > 0 && u < 0) u = 0;        // never drive against the commanded direction
  if (T.ref < 0 && u > 0) u = 0;
  T.pwm = (int)(u + (u < 0 ? -0.5f : 0.5f));
}

void measure_speed(const TrackedInputs *in) {
  int k = C.hidx;
  C.L.hist[k] = in->enc_l;
  C.R.hist[k] = in->enc_r;
  C.L.thist[k] = C.R.thist[k] = in->t_ms;
  if (C.hfill < SPD_WIN + 1) C.hfill++;
  int old = (k + 1) % (SPD_WIN + 1);
  if (C.hfill < SPD_WIN + 1) old = 0;
  uint32_t dtw = in->t_ms - C.L.thist[old];
  if (dtw > 0 && C.hfill > 1) {
    C.L.v = (float)(C.L.hist[k] - C.L.hist[old]) * MM_PER_TICK * 1000.0f / (float)dtw;
    C.R.v = (float)(C.R.hist[k] - C.R.hist[old]) * MM_PER_TICK * 1000.0f / (float)dtw;
  }
  C.hidx = (k + 1) % (SPD_WIN + 1);
}

void odometry(const TrackedInputs *in) {
  if (C.first) {
    C.enc_l0 = in->enc_l;
    C.enc_r0 = in->enc_r;
    return;
  }
  float dl = (float)(in->enc_l - C.enc_l0) * MM_PER_TICK;
  float dr = (float)(in->enc_r - C.enc_r0) * MM_PER_TICK;
  C.enc_l0 = in->enc_l;
  C.enc_r0 = in->enc_r;
  float ds = (dl + dr) / 2;
  float dyaw = C.imu_ok ? C.yaw_rate * DEG * C.dt : (dr - dl) / (TRACK_MM * SKID_K);
  float ym = C.yaw + dyaw / 2;
  C.x += ds * cosf(ym);
  C.y += ds * sinf(ym);
  C.yaw = wrap_pi(C.yaw + dyaw);
  C.odo_abs += fabsf_(ds);
}

// ------------------------------------------------------------------ behaviour
float range_now(const TrackedInputs *in) {
  // nose down (descending a slope or tipping over a bump): the HC-SR04 cone hits the ground ahead -> no reading
  if (C.imu_ok && C.pitch < -SONAR_PITCH_IGNORE) return RANGE_NONE;
  return (in->range_mm >= RANGE_MIN_VALID) ? in->range_mm : RANGE_NONE;
}

// common safety checks; return true when they took over
bool tilt_checks() {
  if (!C.imu_ok) return false;
  float ap = fabsf_(C.pitch), ar = fabsf_(C.roll);
  if (ap > TILT_FAULT || ar > TILT_FAULT) {
    if (!C.fault_t0) C.fault_t0 = C.now ? C.now : 1;
    if (C.now - C.fault_t0 >= TILT_CONFIRM_MS && C.state != TRK_S_TILT_FAULT) {
      C.tilt_events++;
      stop_tracks();
      C.mode = TRK_M_IDLE;
      beep(5);
      set_state(TRK_S_TILT_FAULT);
      C.level_t0 = 0;
      return true;
    }
  } else {
    C.fault_t0 = 0;
  }
  return C.state == TRK_S_TILT_FAULT;
}

void auto_step(const TrackedInputs *in) {
  float rng = range_now(in);
  C.range_f = rng;
  switch (C.state) {
    case TRK_S_CRUISE: {
      // obstacle
      if (rng < RANGE_STOP) C.close_count++; else C.close_count = 0;
      if (C.close_count >= RANGE_CONFIRM) {
        C.close_count = 0;
        stop_tracks();
        C.scans++;
        C.last_reason = TRK_R_OBSTACLE;
        C.yaw0 = C.yaw;
        beep(1);
        start_turn(C.yaw0 + SCAN_DEG * DEG, TRK_S_SCAN_LEFT);
        break;
      }
      // too steep: back off and turn away
      if (C.imu_ok && (fabsf_(C.pitch) > PITCH_MAX || fabsf_(C.roll) > ROLL_MAX)) {
        if (!C.tilt_on) { C.tilt_on = true; C.tilt_t0 = C.now; }
        if (C.now - C.tilt_t0 >= TILT_CONFIRM_MS) {
          C.tilt_on = false;
          C.tilt_events++;
          bool roll = fabsf_(C.roll) > ROLL_MAX && fabsf_(C.roll) / ROLL_MAX > fabsf_(C.pitch) / PITCH_MAX;
          float esc = roll ? -signf(C.roll) * ESCAPE_DEG * 1.2f : ESCAPE_DEG * 1.5f;
          start_backup(roll ? TRK_R_ROLL : TRK_R_PITCH, BACK_MM * 1.5f, esc, TRK_S_TILT_RECOVER);
          break;
        }
      } else {
        C.tilt_on = false;
      }
      // stall (tracks commanded but not turning)
      float ref = (fabsf_(C.L.ref) + fabsf_(C.R.ref)) / 2, meas = (fabsf_(C.L.v) + fabsf_(C.R.v)) / 2;
      if (ref >= STALL_V_MIN && meas < STALL_FRAC * ref) {
        if (!C.stall_on) { C.stall_on = true; C.stall_t0 = C.now; }
        if (C.now - C.stall_t0 >= STALL_MS) {
          C.stall_on = false;
          C.stalls++;
          float esc = C.escape_sign_next * ESCAPE_DEG;
          C.escape_sign_next = -C.escape_sign_next;
          start_backup(TRK_R_STALL, BACK_MM, esc, TRK_S_BACKUP);
          break;
        }
      } else {
        C.stall_on = false;
      }
      // progress: belts moving but the sonar picture frozen (window starts at the first valid echo)
      if (C.prog_rng0 >= PROGRESS_MAX_RANGE) {
        C.prog_rng0 = rng;
        C.prog_t0 = C.now;
        C.prog_odo0 = C.odo_abs;
      }
      if (C.now - C.prog_t0 >= PROGRESS_MS) {
        bool valid = rng < PROGRESS_MAX_RANGE && C.prog_rng0 < PROGRESS_MAX_RANGE;
        if (valid && C.odo_abs - C.prog_odo0 >= PROGRESS_MIN_MM && fabsf_(rng - C.prog_rng0) < PROGRESS_RANGE_MM) {
          C.stalls++;
          float esc = C.escape_sign_next * ESCAPE_DEG;
          C.escape_sign_next = -C.escape_sign_next;
          C.prog_t0 = C.now;
          start_backup(TRK_R_NO_PROGRESS, BACK_MM, esc, TRK_S_BACKUP);
          break;
        }
        C.prog_t0 = C.now;
        C.prog_odo0 = C.odo_abs;
        C.prog_rng0 = rng;
      }
      float k = clampf((rng - RANGE_STOP) / (RANGE_SLOW - RANGE_STOP), V_SLOW_MIN, 1.0f);
      if (C.imu_ok && fabsf_(C.pitch) > PITCH_SLOW) k *= 0.6f;
      if (C.low_warn) k *= 0.7f;
      float w = clampf(K_HEADING * wrap_pi(C.yaw_hold - C.yaw), -W_HOLD_MAX, W_HOLD_MAX);
      set_body(C.v_cruise * k, w);
      break;
    }
    case TRK_S_TURN: {
      float err = wrap_pi(C.yaw_goal - C.yaw);
      bool done = fabsf_(err) < TURN_TOL_DEG * DEG;
      if (!done && C.now - C.turn_t0 > TURN_TIMEOUT_MS && C.turn_next == TRK_S_CRUISE) {
        // wedged (a corner, a crate edge): back out first, then try the other way round
        stop_tracks();
        float esc = C.escape_sign_next * ESCAPE_DEG;
        C.escape_sign_next = -C.escape_sign_next;
        start_backup(TRK_R_BLOCKED, BACK_MM, esc, TRK_S_BACKUP);
        break;
      }
      if (done || C.now - C.turn_t0 > TURN_TIMEOUT_MS) {
        stop_tracks();
        uint8_t nx = C.turn_next;
        if (nx == TRK_S_CRUISE) {
          C.yaw_hold = C.yaw_goal;
          C.close_count = 0;
          C.stall_on = false;
        }
        C.sample_sum = 0;
        C.sample_n = 0;
        set_state(nx);
        break;
      }
      float w = clampf(K_TURN * fabsf_(err), W_TURN_MIN, W_TURN) * signf(err);
      set_body(0, w);
      break;
    }
    case TRK_S_SCAN_LEFT:
    case TRK_S_SCAN_RIGHT: {
      stop_tracks();
      uint32_t t = C.now - C.state_t0;
      if (t < SETTLE_MS) break;
      if (t < SETTLE_MS + SAMPLE_MS) {
        C.sample_sum += rng;
        C.sample_n++;
        break;
      }
      float r = C.sample_n ? C.sample_sum / C.sample_n : RANGE_NONE;
      if (C.state == TRK_S_SCAN_LEFT) {
        C.rng_left = r;
        start_turn(C.yaw0 - SCAN_DEG * DEG, TRK_S_SCAN_RIGHT);
      } else {
        C.rng_right = r;
        if (C.rng_left >= C.rng_right && C.rng_left > RANGE_CLEAR) {
          start_turn(C.yaw0 + SCAN_DEG * DEG, TRK_S_CRUISE);
        } else if (C.rng_right > RANGE_CLEAR) {
          start_turn(C.yaw0 - SCAN_DEG * DEG, TRK_S_CRUISE);   // already facing it: completes at once
        } else {
          C.last_reason = TRK_R_BLOCKED;
          start_turn(C.yaw0 + PI_F, TRK_S_CRUISE);
        }
      }
      break;
    }
    case TRK_S_BACKUP:
    case TRK_S_TILT_RECOVER: {
      float gone = C.odo_abs - C.back_start;
      if (gone >= C.back_mm || C.now - C.state_t0 > 3000) {
        stop_tracks();
        start_turn(C.yaw + C.escape_deg * DEG, TRK_S_CRUISE);
        break;
      }
      set_body(-V_BACK, 0);
      break;
    }
    default:
      break;
  }
}

void battery(const TrackedInputs *in) {
  float v = in->vbat_mv;
  if (!C.vbat_init) {
    C.vbat_f = v;
    C.vbat_init = true;
  } else {
    float a = clampf(C.dt * 1000.0f / VBAT_TAU_MS, 0, 1);
    C.vbat_f += (v - C.vbat_f) * a;
  }
  bool present = C.vbat_f > VBAT_PRESENT;
  C.low_warn = present && C.vbat_f < VBAT_WARN;
  if (present && C.vbat_f < VBAT_CUT) {
    if (!C.cut_on) { C.cut_on = true; C.cut_t0 = C.now; }
    if (C.now - C.cut_t0 >= VBAT_CUT_MS && C.state != TRK_S_LOW_BATT) {
      stop_tracks();
      C.mode = TRK_M_IDLE;
      beep(3);
      set_state(TRK_S_LOW_BATT);
    }
  } else {
    C.cut_on = false;
  }
  if (C.low_warn && C.now - C.warn_chirp_t > 10000) {
    C.warn_chirp_t = C.now;
    beep(1);
  }
}

void ui(const TrackedInputs *in, TrackedOutputs *out) {
  // button: rising edge toggles the autonomous run
  if (in->button && !C.button_prev) {
    if (C.mode == TRK_M_AUTO) enter_idle();
    else if (C.state != TRK_S_TILT_FAULT) start_auto();
  }
  C.button_prev = in->button;
  // LED
  uint32_t ph = C.now % 1000;
  uint8_t led;
  switch (C.state) {
    case TRK_S_IDLE: led = ph < 80; break;
    case TRK_S_MANUAL: led = C.watchdog ? (ph < 500) : 1; break;
    case TRK_S_TILT_FAULT:
    case TRK_S_LOW_BATT: led = (C.now / 62) % 2; break;
    default: led = (C.now / 250) % 2; break;
  }
  out->led = led;
  // buzzer: queued beeps 80 ms on / 120 ms off; repeat 3 beeps every 5 s in LOW_BATT
  if (C.state == TRK_S_LOW_BATT && C.now - C.warn_chirp_t > 5000) {
    C.warn_chirp_t = C.now;
    beep(3);
  }
  if (C.beep_on) {
    if (C.now - C.beep_t >= 80) { C.beep_on = false; C.beep_t = C.now; }
  } else if (C.beeps > 0 && C.now - C.beep_t >= 120) {
    C.beeps--;
    C.beep_on = true;
    C.beep_t = C.now;
  }
  out->buzzer = C.beep_on;
}

// ------------------------------------------------------------------ gripper
void gripper_step() {
  if (C.mode == TRK_M_AUTO) {           // driving: keep the head out of the sonar cone, carry what it holds
    C.grip_seq = 0;
    C.arm_target = C.gap_target < GAP_HOLDING ? ARM_CARRY : ARM_STOW;
  }
  switch (C.grip_seq) {
    case 1:   // GRAB: wait for the fingers, then lift
      if (C.now - C.grip_t0 >= GRIP_WAIT_MS) { C.arm_target = ARM_CARRY; C.grip_seq = 0; }
      break;
    case 2:   // RELEASE: wait until the arm is down, settle, then open
      if (fabsf_(C.arm_cmd - C.arm_target) < 0.5f) { C.grip_seq = 3; C.grip_t0 = C.now; }
      break;
    case 3:
      if (C.now - C.grip_t0 >= ARM_SETTLE_MS) { C.gap_target = GAP_OPEN; C.grip_seq = 0; }
      break;
    default: break;
  }
  float step = ARM_RATE * C.dt, d = C.arm_target - C.arm_cmd;
  C.arm_cmd += d > step ? step : (d < -step ? -step : d);
}

void telemetry(const TrackedInputs *in) {
  bool due = C.tel_ms && (C.now - C.tel_last >= C.tel_ms);
  if (due || C.status_now) {
    C.tel_last = C.now;
    C.status_now = false;
    Fmt f;
    f.str("# ").str(NAMES[C.state]).str(" v=").i((long)C.L.v).str(",").i((long)C.R.v);
    f.str(" ref=").i((long)C.L.ref).str(",").i((long)C.R.ref).str(" pwm=").i(C.L.pwm).str(",").i(C.R.pwm);
    f.str(" rng=").i((long)C.range_f).str(" pit=").f1(C.pitch).str(" rol=").f1(C.roll);
    f.str(" yaw=").f1(C.yaw / DEG).str(" x=").i((long)C.x).str(" y=").i((long)C.y);
    f.str(" vb=").i((long)C.vbat_f).str(" arm=").f1(C.arm_cmd).str(" gap=").f1(C.gap_target);
    C.tx.push_line(f.s);
  }
  if (C.counts_now) {
    C.counts_now = false;
    Fmt f;
    f.str("# enc ").i((long)in->enc_l).str(" ").i((long)in->enc_r).str(" mm ").i((long)(in->enc_l * MM_PER_TICK));
    f.str(" ").i((long)(in->enc_r * MM_PER_TICK));
    C.tx.push_line(f.s);
  }
}

}  // namespace

// ================================================================== API
extern "C" {

void tracked_init(void) {
  memset(&C, 0, sizeof(C));
  C.first = true;
  C.kp = SPD_KP;
  C.ki = SPD_KI;
  C.v_cruise = V_CRUISE;
  C.escape_sign_next = 1.0f;
  C.range_f = RANGE_NONE;
  C.rng_left = C.rng_right = RANGE_NONE;
  C.mode = TRK_M_IDLE;
  C.state = TRK_S_IDLE;
  C.arm_target = C.arm_cmd = ARM_STOW;
  C.gap_target = GAP_HOME;
  C.tx.push_line("# tracked_bot ready");
}

void tracked_rx_byte(uint8_t c) {
  if (c == '\r') return;
  if (c == '\n') {
    if (!C.overflow) {
      C.line[C.len] = 0;
      handle_line(C.line);
    } else {
      C.err_count++;
      C.tx.push_line("ERR");
    }
    C.len = 0;
    C.overflow = false;
    return;
  }
  if (C.len < LINE_MAX) C.line[C.len++] = (char)c;
  else C.overflow = true;
}

void tracked_step(const TrackedInputs *in, TrackedOutputs *out) {
  C.now = in->t_ms;
  C.dt = C.first ? 0.01f : clampf((float)(in->t_ms - C.last_t) / 1000.0f, 0.0f, 0.1f);
  C.last_t = in->t_ms;
  C.imu_ok = in->imu_ok != 0;
  C.pitch = C.imu_ok ? in->pitch_deg : 0;
  C.roll = C.imu_ok ? in->roll_deg : 0;
  C.yaw_rate = C.imu_ok ? in->yaw_rate_dps : 0;
  C.enc_l_raw = in->enc_l;
  C.enc_r_raw = in->enc_r;

  measure_speed(in);
  odometry(in);
  battery(in);
  C.range_f = range_now(in);

  if (!tilt_checks()) {
    if (C.mode == TRK_M_MANUAL) {
      if (C.now - C.last_drive_ms > WATCHDOG_MS) {
        if (!C.watchdog) stop_tracks();
        C.watchdog = true;
      }
    } else if (C.mode == TRK_M_AUTO) {
      auto_step(in);
    } else {
      stop_tracks();
    }
  } else if (C.state == TRK_S_TILT_FAULT) {
    stop_tracks();
    bool level = fabsf_(C.pitch) < 10 && fabsf_(C.roll) < 10;
    if (level) {
      if (!C.level_t0) C.level_t0 = C.now ? C.now : 1;
      if (C.now - C.level_t0 >= LEVEL_MS) enter_idle();
    } else {
      C.level_t0 = 0;
    }
  }
  if (C.state == TRK_S_LOW_BATT || C.state == TRK_S_TILT_FAULT) stop_tracks();

  if (C.open_loop && C.mode == TRK_M_MANUAL && !C.watchdog) {
    C.L.pwm = C.pwm_cmd_l;
    C.R.pwm = C.pwm_cmd_r;
    C.L.ref = C.R.ref = 0;
    C.L.integ = C.R.integ = 0;
  } else {
    speed_loop(C.L);
    speed_loop(C.R);
  }
  out->pwm_l = (int16_t)C.L.pwm;
  out->pwm_r = (int16_t)C.R.pwm;
  out->v_ref_l = (int16_t)C.L.ref;
  out->v_ref_r = (int16_t)C.R.ref;
  out->state = C.state;
  out->mode = C.mode;
  gripper_step();
  out->arm_ddeg = (int16_t)(C.arm_cmd * 10.0f + (C.arm_cmd >= 0 ? 0.5f : -0.5f));
  out->gap_dmm = (int16_t)(C.gap_target * 10.0f + 0.5f);
  ui(in, out);
  telemetry(in);
  C.first = false;
}

int tracked_tx_pop(char *buf, int max) { return C.tx.pop_line(buf, max); }

const char *tracked_state_name(uint8_t s) { return s < TRK_S_COUNT ? NAMES[s] : "?"; }

void tracked_get_debug(TrackedDebug *d) {
  d->v_l = C.L.v;
  d->v_r = C.R.v;
  d->x_mm = C.x;
  d->y_mm = C.y;
  d->yaw_deg = C.yaw / DEG;
  d->range_f = C.range_f;
  d->vbat_f = C.vbat_f;
  d->i_l = C.L.integ;
  d->i_r = C.R.integ;
  d->yaw_goal_deg = C.yaw_goal / DEG;
  d->cmd_count = C.cmd_count;
  d->err_count = C.err_count;
  d->scans = C.scans;
  d->backups = C.backups;
  d->stalls = C.stalls;
  d->tilt_events = C.tilt_events;
  d->watchdog = C.watchdog;
  d->low_warn = C.low_warn;
  d->last_reason = C.last_reason;
  d->grip_seq = C.grip_seq;
  d->arm_target = C.arm_target;
  d->gap_target = C.gap_target;
}

}  // extern "C"
