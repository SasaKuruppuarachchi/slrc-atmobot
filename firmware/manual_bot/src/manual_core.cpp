// manual_core.cpp - see manual_core.h
#include "manual_core.h"
#include <string.h>

namespace {

// ---- tuning ------------------------------------------------------------------------------------
const float TRACK_EFF_M = 0.32f;        // slip-corrected effective track for D v w
const float VWHEEL_MAX_MM_S = 550.0f;   // wheel surface speed at PWM 255
const uint32_t WATCHDOG_MS = 300;
const float DRIVE_SLEW = 1500.0f;       // PWM per second (0 -> 255 in 170 ms)
const float FLY_SLEW_UP = 400.0f;       // PWM per second spin-up (limits inrush)
const uint32_t FEED_PUSH_MS = 200;      // feeder servo pushing
const uint32_t FEED_RETRACT_MS = 250;   // feeder servo returning
const uint8_t FEED_QUEUE_MAX = 5;
const int16_t LIFT_MIN = -30, LIFT_MAX = 90, LIFT_INIT = 30;   // psi presets: PICK -25, CARRY 30
const int16_t CLAW_MIN = 0, CLAW_MAX = 150, CLAW_INIT = 110;   // OPEN 150, CLOSED 110
const int LINE_MAX = 48;

struct State {
  char buf[LINE_MAX];
  int len;
  bool overflow;
  // targets
  float tgt_l, tgt_r;
  float out_l, out_r;
  int16_t lift, claw;
  float fly_tgt, fly_out;
  // watchdog
  bool drive_fresh, have_drive, wd;
  uint32_t last_drive_ms;
  bool hard_stop;   // X or watchdog: zero outputs without slew
  // feeder
  uint8_t feed_q;
  uint8_t feed_phase;  // 0 idle, 1 push, 2 retract
  uint32_t feed_t0;
  // time
  bool started;
  uint32_t t_prev;
  // diagnostics
  uint32_t cmd_count, err_count;
  char last_cmd;
};

State S;

int16_t clamp16(long v, long lo, long hi) { return (int16_t)(v < lo ? lo : (v > hi ? hi : v)); }
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

// parse up to n integers from p; returns count parsed, -1 on garbage
int parse_ints(const char *p, long *vals, int n) {
  int cnt = 0;
  while (*p) {
    while (*p == ' ' || *p == ',' || *p == '\t') ++p;
    if (!*p) break;
    bool neg = false;
    if (*p == '+' || *p == '-') { neg = (*p == '-'); ++p; }
    if (*p < '0' || *p > '9') return -1;
    long v = 0;
    while (*p >= '0' && *p <= '9') {
      if (v >= 100000L) return -1;  // overlong number: reject the whole line (corrupted byte)
      v = v * 10 + (*p - '0');
      ++p;
    }
    if (*p && *p != ' ' && *p != ',' && *p != '\t') return -1;
    if (cnt >= n) return -1;
    vals[cnt++] = neg ? -v : v;
  }
  return cnt;
}

void mix_body(long v_mm_s, long w_mrad_s) {
  // v_l = v - w*B/2, v_r = v + w*B/2  (w in mrad/s * B in m = mm/s)
  float half = 0.5f * TRACK_EFF_M * (float)w_mrad_s;
  float vl = (float)v_mm_s - half, vr = (float)v_mm_s + half;
  float pl = vl / VWHEEL_MAX_MM_S * 255.0f, pr = vr / VWHEEL_MAX_MM_S * 255.0f;
  // desaturate: scale both sides so the larger one hits 255 (keeps the curvature)
  float m = pl < 0 ? -pl : pl, mr = pr < 0 ? -pr : pr;
  if (mr > m) m = mr;
  if (m > 255.0f) { pl *= 255.0f / m; pr *= 255.0f / m; }
  S.tgt_l = pl;
  S.tgt_r = pr;
}

void stop_all() {
  S.tgt_l = S.tgt_r = 0;
  S.fly_tgt = 0;
  S.feed_q = 0;
  S.have_drive = false;
  S.hard_stop = true;
}

void exec_line(const char *line) {
  while (*line == ' ' || *line == '\t') ++line;
  if (!*line) return;  // empty line: ignore silently
  char c = *line;
  if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
  const char *args = line + 1;
  if (*args && *args != ' ' && *args != '\t' && *args != ',' && *args != '-' && *args != '+' &&
      !(*args >= '0' && *args <= '9')) { S.err_count++; return; }
  long v[2] = {0, 0};
  int n = parse_ints(args, v, 2);
  bool ok = true;
  switch (c) {
    case 'D':
      if (n != 2) { ok = false; break; }
      mix_body(v[0], v[1]);
      S.drive_fresh = true;
      break;
    case 'T':
      if (n != 2) { ok = false; break; }
      S.tgt_l = clamp16(v[0], -255, 255);
      S.tgt_r = clamp16(v[1], -255, 255);
      S.drive_fresh = true;
      break;
    case 'L':
      if (n != 1) { ok = false; break; }
      S.lift = clamp16(v[0], LIFT_MIN, LIFT_MAX);
      break;
    case 'C':
      if (n != 1) { ok = false; break; }
      S.claw = clamp16(v[0], CLAW_MIN, CLAW_MAX);
      break;
    case 'F':
      if (n != 1) { ok = false; break; }
      S.fly_tgt = clamp16(v[0], 0, 255);
      break;
    case 'S':
      if (n != 0) { ok = false; break; }
      if (S.feed_q < FEED_QUEUE_MAX) S.feed_q++;
      break;
    case 'X':
      if (n != 0) { ok = false; break; }
      stop_all();
      break;
    default:
      ok = false;
      break;
  }
  if (ok) { S.cmd_count++; S.last_cmd = c; }
  else S.err_count++;
}

float slew(float cur, float tgt, float max_step) {
  float d = tgt - cur;
  if (d > max_step) d = max_step;
  if (d < -max_step) d = -max_step;
  return cur + d;
}

int16_t round16(float v) { return (int16_t)(v >= 0 ? v + 0.5f : v - 0.5f); }

}  // namespace

extern "C" {

void manual_init(void) {
  memset(&S, 0, sizeof(S));
  S.lift = LIFT_INIT;
  S.claw = CLAW_INIT;
  S.wd = true;
}

void manual_rx_byte(uint8_t c) {
  if (c == '\n' || c == '\r') {
    if (S.overflow) S.err_count++;
    else if (S.len > 0) { S.buf[S.len] = 0; exec_line(S.buf); }
    S.len = 0;
    S.overflow = false;
    return;
  }
  if (S.overflow) return;
  if (c < 0x20 || c > 0x7E) return;  // drop control / non-ASCII bytes (BT noise)
  if (S.len >= LINE_MAX - 1) { S.overflow = true; return; }
  S.buf[S.len++] = (char)c;
}

void manual_step(const ManualInputs *in, ManualOutputs *out) {
  uint32_t t = in ? in->t_ms : 0;
  if (!S.started) { S.started = true; S.t_prev = t - 10; }
  uint32_t dms = t - S.t_prev;
  if (dms > 100) dms = 100;
  S.t_prev = t;
  float dt = (float)dms * 0.001f;

  // ---- watchdog ----
  if (S.drive_fresh) { S.drive_fresh = false; S.have_drive = true; S.last_drive_ms = t; S.wd = false; }
  if (S.have_drive && (t - S.last_drive_ms) > WATCHDOG_MS) {
    S.have_drive = false;
    S.tgt_l = S.tgt_r = 0;
    S.hard_stop = true;
  }
  if (!S.have_drive) S.wd = true;

  // ---- drive with slew-rate limit (stops are immediate) ----
  if (S.hard_stop) {
    S.out_l = S.out_r = 0;
    S.hard_stop = false;
    if (S.fly_tgt == 0) S.fly_out = 0;
  } else {
    float st = DRIVE_SLEW * dt;
    S.out_l = slew(S.out_l, S.tgt_l, st);
    S.out_r = slew(S.out_r, S.tgt_r, st);
  }

  // ---- flywheel: slew up, immediate down ----
  if (S.fly_tgt > S.fly_out) S.fly_out = slew(S.fly_out, S.fly_tgt, FLY_SLEW_UP * dt);
  else S.fly_out = S.fly_tgt;

  // ---- feeder ----
  switch (S.feed_phase) {
    case 0:
      if (S.feed_q > 0) { S.feed_q--; S.feed_phase = 1; S.feed_t0 = t; }
      break;
    case 1:
      if (t - S.feed_t0 >= FEED_PUSH_MS) { S.feed_phase = 2; S.feed_t0 = t; }
      break;
    default:
      if (t - S.feed_t0 >= FEED_RETRACT_MS) S.feed_phase = 0;
      break;
  }

  if (out) {
    out->pwm_l = round16(clampf(S.out_l, -255, 255));
    out->pwm_r = round16(clampf(S.out_r, -255, 255));
    out->lift_deg = S.lift;
    out->claw_mm = S.claw;
    out->fly_pwm = round16(S.fly_out);
    out->feed = S.feed_phase == 1 ? 1 : 0;
  }
}

void manual_get_debug(ManualDebug *d) {
  if (!d) return;
  d->cmd_count = S.cmd_count;
  d->err_count = S.err_count;
  d->watchdog = S.wd ? 1 : 0;
  d->feed_queue = S.feed_q;
  d->last_cmd = S.last_cmd;
  d->target_l = round16(S.tgt_l);
  d->target_r = round16(S.tgt_r);
}

}  // extern "C"
