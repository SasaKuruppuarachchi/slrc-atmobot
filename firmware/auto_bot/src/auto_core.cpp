// auto_core.cpp - AUTO bot behaviour (hardware independent). See auto_core.h and firmware/README.md.
//
// Layers (all advanced once per auto_step at 100 Hz, no blocking, no heap):
//   1. sensing      : line analysis (white count, wide crossing, PID position), odometry
//                     (encoders if they tick, otherwise the PWM -> speed model with 30 ms lag)
//   2. primitives   : SEG  - line-follow to the next junction, stop/pass with the axle on it
//                     TURN - in-place 90/180 deg turn, ends when a centre sensor reacquires a line
//                     DRIVE- straight or line-following move by a distance (pit probe, back-offs)
//                     WAIT, SERVO - timed pauses, arm/gripper moves
//   3. navigation   : turn-aware shortest path on the junction map, executes it with SEG/TURN,
//                     passes straight through junctions without stopping
//   4. mission      : dry-run DFS mapping, main-run sequence (2016 rules: clone A over the closed gate,
//                     push the lane gate, cross the filled pit, clone B -> Jedi zone)
#include "auto_core.h"
#include "auto_config.h"
#include "grid_map.h"
#include <math.h>
#include <string.h>

using namespace grid;

namespace {

enum Prim : uint8_t { P_NONE = 0, P_SEG, P_TURN, P_DRIVE, P_WAIT, P_SERVO, P_COUNT };
enum Res : uint8_t { R_BUSY = 0, R_DONE, R_ARRIVED, R_US_STOP, R_LOST, R_FAIL };
enum NavPhase : uint8_t { NV_AT_NODE = 0, NV_TURN, NV_SEG, NV_STOPPING, NV_FINAL_TURN, NV_DONE };
enum DfsPhase : uint8_t { DX_DECIDE_MOVING = 0, DX_SETTLE, DX_DECIDE_STILL, DX_TURN, DX_SEG, DX_NAV };
enum Err : int16_t { E_NONE = 0, E_NO_PATH = 1, E_LINE_LOST = 2, E_TURN = 3, E_NO_BOX = 4, E_NO_CLONE2 = 5,
                     E_GATE = 6 };

struct LineInfo {
  bool w[8];
  int nwhite;
  bool left_wide, right_wide, wide, centre, mid, any;
  bool pos_valid;
  float pos;  // mm, + = line is to the left (+Y)
};

struct UsWatch {
  bool on;
  float ref;    // odo at the reference junction
  float lo, hi; // valid implied object-centre distance from the reference junction
  float half;   // object half depth along the line
  float stop;   // stop when the reading is <= stop (+ lead)
};

struct Seg {
  float fix;      // odo with the axle on the junction we came from
  float expect;   // nominal distance to the next junction
  uint8_t phase;  // 0 follow, 1 advance (axle -> junction)
  bool wide_on, wl, wr, lost_on;
  float w0, lost0, node_s;
  bool left, right, straight;
  uint8_t kind;   // 1 crossing, 2 line end, 3 silent (odometry only), 4 bridged sticker (odometry only),
                  // 5 sticker seen (centre of its signature)
  bool bridge;    // the junction ahead carries a known clone sticker: lines are broken within +-75 mm
  float vcap;     // speed cap (0 = none)
  bool sp_on;     // inside the sticker signature (both array ends white, centre black)
  float sp0;      // where it started
  uint8_t mark;   // judges' mark seen on the junction: 0 none, 1 clone sticker, 2 Jedi patch
};

struct Turn {
  int8_t dir;     // +1 clockwise (right), -1 counter-clockwise (left)
  float target, acc;
  uint8_t phase;
  uint32_t t0;
};

struct Drive {
  float start, dist, speed;
  bool follow, lost_abort, us_abort;
  float us_stop;
  bool lost_on;
  float lost0;
  uint8_t phase;
  uint32_t t0;
  Res result;
};

struct Wait { uint32_t t0, ms; };

struct Servo {
  uint8_t phase;
  uint32_t t0, ms;
};

struct Nav {
  uint8_t path[cfg::NNODES + 2];
  int len, k;
  int8_t final_h, turn_to;
  uint8_t phase;
  UsWatch us;
  float vcap;     // speed cap for every segment of this path (0 = cruise)
};

struct Core {
  // time
  uint32_t t, t_prev;
  bool started;
  float dt;  // s
  // inputs
  LineInfo li;
  float us;
  uint8_t btn_prev;
  // odometry
  float vl, vr;          // modelled wheel speeds (mm/s)
  float odo, yaw, dyaw;  // mm, rad, rad (this step)
  bool enc_ok, enc_init;
  int32_t enc_l_prev, enc_r_prev;
  // line PID
  float pos_prev, dpos_f;
  bool pos_prev_ok;
  // actuators
  float cmd_l, cmd_r;    // mm/s
  int16_t pwm_l, pwm_r;  // last output
  // per-wheel speed loop (encoders): ring of (encoder - reference) travel, integral terms
  float ref_l, ref_r;    // reference travel (mm), first-order response of the command
  float enc_mm_l, enc_mm_r;
  float hist_ref[2][cfg::SPD_WIN + 1], hist_enc[2][cfg::SPD_WIN + 1];
  uint8_t hist_k, hist_n;
  float pi_int[2];       // integral term (PWM)
  float pi_cmd_prev[2];
  float v_ref_w[2], v_enc_w[2];  // window speeds (telemetry)
  int16_t pi_out[2];
  float arm_cur;
  int16_t arm_tgt, grip;
  // bookkeeping
  int node;
  int8_t heading;
  float node_fix;
  // mission
  uint8_t state, sub, mode;
  int row_idx;
  bool box_found, clone2_found;
  int clone_a;          // sticker junction of clone A (-1 until grabbed)
  int ca_node, cb_node, jedi_node;  // main run: marks from the dry-run map (ca -1 = none: row sweep)
  bool clone_b_picked;  // before that, clone B's sticker junction is never planned through
  bool gate_closed;     // main run: lane gate still closed -> segment (0,4)-(0,5) unusable
  uint16_t pit_tries;
  // sonar averaging (stand still, mean of the valid readings)
  float us_sum; int us_n; uint32_t us_t0;
  uint8_t grab_iter;    // sonar fine-positioning passes before lowering the gripper
  int ho_node;          // handover junction on the grid edge
  bool clear_on; uint32_t clear_t0;  // pickup watch: the box is gone from in front of the sonar
  uint32_t wait_t0;
  uint8_t gate_tries;
  int8_t gate_seen;     // sonar check at (0,4) facing N: 1 panel seen, 0 none, -1 not checked
  bool nav_on;          // a planned path is being driven (telemetry: auto_get_path)
  bool rb_on, rb_ok;    // reversing onto a junction: inside / past its crossing band under the sensor bar
  float rb0, rb_mid;
  bool pw_on;    // pit probe: inside the white band of the box-top cross
  bool pl_on;    // pit probe: no line under the array
  float pl0;     // odo where the line disappeared
  float pw0;     // odo where that band started
  int16_t err;
  // primitives
  uint8_t prim;
  Seg seg;
  Turn turn;
  Drive drive;
  Wait wait;
  Servo servo;
  Nav nav;
  UsWatch us_box, us_clone2;
  // map + dry run
  Map map;
  Map pmap;             // planning copy (map minus the gated segment)
  bool map_valid;
  uint8_t stack[cfg::NNODES];
  int sp;
  uint8_t dfs_phase;
  int8_t dfs_turn_to;
  uint8_t blocked[cfg::NNODES];
};

Core C;

const char *const kStateNames[AUTO_S_COUNT] = {
    "IDLE",          "LEAVE_START",  "DRY_EXPLORE",     "DRY_RETURN",    "DRY_HOME",
    "DRY_DONE",      "GOTO_CLONE_A", "OPEN_GRIPPER",        "CLONE_A_APPROACH", "GRAB_BOX",
    "GOTO_HANDOVER", "HANDOVER",     "DROP_BOX",        "WAIT_PICKUP",   "PIT_PROBE",
    "PIT_BACKOFF",   "PIT_WAIT",     "PUSH_GATE",       "GOTO_CLONE2",   "CLONE2_APPROACH",
    "GRAB_CLONE2",   "CLONE2_BACK",  "GOTO_JEDI",       "DONE",          "ERROR",
    "ABORTED",       "PLACE_JEDI",   "GOTO_PIT"};
const char *const kPrimNames[P_COUNT] = {"NONE", "SEG", "TURN", "DRIVE", "WAIT", "SERVO"};

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline float maxf(float a, float b) { return a > b ? a : b; }
inline float minf(float a, float b) { return a < b ? a : b; }

// =============================================================================================
// 1. sensing
// =============================================================================================
void analyse_line(const uint16_t *v) {
  LineInfo &L = C.li;
  L.nwhite = 0;
  float sw = 0, swy = 0;
  for (int k = 0; k < 8; ++k) {
    L.w[k] = v[k] < cfg::TH_WHITE;
    L.nwhite += L.w[k];
    float wt = cfg::BG_LEVEL - (float)v[k];
    if (wt > 0) { sw += wt; swy += wt * ((float)k - 3.5f) * cfg::QTR_PITCH; }
  }
  // a crossing branch whitens a whole half of the array including a centre sensor; a merely
  // off-centre line (e.g. right after a turn) never covers 4 contiguous sensors incl. a centre one
  L.left_wide = L.w[4] && L.w[5] && L.w[6] && L.w[7];
  L.right_wide = L.w[0] && L.w[1] && L.w[2] && L.w[3];
  L.wide = L.left_wide || L.right_wide || L.nwhite >= 6;
  L.centre = L.w[3] || L.w[4];
  L.mid = L.w[2] || L.w[3] || L.w[4] || L.w[5];
  L.any = L.nwhite > 0;
  L.pos_valid = sw > 300.0f;
  L.pos = L.pos_valid ? swy / sw : 0.0f;
}

// motor model (auto_config.h): dead band up to PWM_MIN, then linear up to VMAX at PWM 255
float pwm_to_speed(int16_t pwm) {
  float a = fabsf((float)pwm);
  if (a > 255.0f) a = 255.0f;
  if (a <= cfg::PWM_MIN) return 0.0f;
  float v = (a - cfg::PWM_MIN) / (255.0f - cfg::PWM_MIN) * cfg::VMAX;
  return pwm < 0 ? -v : v;
}

int16_t to_pwm(float v);

void odometry(const AutoInputs *in) {
  const float tau = cfg::LAG_MS * 0.001f;
  float a = expf(-C.dt / tau);
  // model response to the command applied over the last step (= the feed-forward PWM). Without encoders this is
  // the dead reckoning; with them it is the speed loop's reference.
  float al = pwm_to_speed(to_pwm(C.cmd_l)), ar = pwm_to_speed(to_pwm(C.cmd_r));
  // exact travel of a first-order lag towards the applied command over dt
  float dl = al * C.dt + (C.vl - al) * tau * (1.0f - a);
  float dr = ar * C.dt + (C.vr - ar) * tau * (1.0f - a);
  C.vl = al + (C.vl - al) * a;
  C.vr = ar + (C.vr - ar) * a;
  if (!C.enc_init) { C.enc_init = true; C.enc_l_prev = in->enc_l; C.enc_r_prev = in->enc_r; }
  int32_t el = in->enc_l - C.enc_l_prev, er = in->enc_r - C.enc_r_prev;
  C.enc_l_prev = in->enc_l;
  C.enc_r_prev = in->enc_r;
  if (el != 0 || er != 0) C.enc_ok = true;
  // speed loop bookkeeping: reference travel vs encoder travel over a window of SPD_WIN steps
  C.ref_l += dl;
  C.ref_r += dr;
  C.enc_mm_l += (float)el * cfg::MM_PER_TICK;
  C.enc_mm_r += (float)er * cfg::MM_PER_TICK;
  C.hist_k = (uint8_t)((C.hist_k + 1) % (cfg::SPD_WIN + 1));
  C.hist_ref[0][C.hist_k] = C.ref_l; C.hist_ref[1][C.hist_k] = C.ref_r;
  C.hist_enc[0][C.hist_k] = C.enc_mm_l; C.hist_enc[1][C.hist_k] = C.enc_mm_r;
  if (C.hist_n < cfg::SPD_WIN) ++C.hist_n;
  {
    int k0 = (C.hist_k + cfg::SPD_WIN + 1 - C.hist_n) % (cfg::SPD_WIN + 1);
    float span = (float)C.hist_n * C.dt;
    for (int w = 0; w < 2; ++w) {
      C.v_ref_w[w] = C.hist_n ? (C.hist_ref[w][C.hist_k] - C.hist_ref[w][k0]) / span : 0.0f;
      C.v_enc_w[w] = C.hist_n ? (C.hist_enc[w][C.hist_k] - C.hist_enc[w][k0]) / span : 0.0f;
    }
  }
  // integral term: travel error of this step (exact, quantised to one tick)
  if (C.enc_ok) {
    float de[2] = {dl - (float)el * cfg::MM_PER_TICK, dr - (float)er * cfg::MM_PER_TICK};
    for (int w = 0; w < 2; ++w)
      C.pi_int[w] = clampf(C.pi_int[w] + cfg::SPD_KI * de[w], -cfg::SPD_I_MAX, cfg::SPD_I_MAX);
  }
  if (C.enc_ok) { dl = (float)el * cfg::MM_PER_TICK; dr = (float)er * cfg::MM_PER_TICK; }
  C.odo += 0.5f * (dl + dr);
  C.dyaw = (dr - dl) / cfg::TRACK;
  C.yaw += C.dyaw;
}

float speed_now() { return 0.5f * fabsf(C.vl + C.vr); }

void set_wheels(float l, float r) { C.cmd_l = l; C.cmd_r = r; }
void stop_wheels() { set_wheels(0, 0); }

// Differential steering term (mm/s) from the line position. 0 when no usable line / on a crossing.
float steer(float v) {
  const LineInfo &L = C.li;
  if (!L.pos_valid || L.wide) { C.pos_prev_ok = false; C.dpos_f = 0; return 0; }
  float d = 0;
  if (C.pos_prev_ok) d = (L.pos - C.pos_prev) / C.dt;
  C.dpos_f += 0.4f * (d - C.dpos_f);
  C.pos_prev = L.pos;
  C.pos_prev_ok = true;
  float scale = clampf(fabsf(v) / cfg::V_CRUISE, 0.4f, 1.2f);
  float u = scale * (cfg::KP * L.pos + cfg::KD * C.dpos_f);
  u = clampf(u, -cfg::U_MAX, cfg::U_MAX);
  return u;
}

// =============================================================================================
// 2. primitives
// =============================================================================================
void wait_begin(uint32_t ms) { C.prim = P_WAIT; C.wait.t0 = C.t; C.wait.ms = ms; stop_wheels(); }
Res wait_step() {
  stop_wheels();
  return (C.t - C.wait.t0 >= C.wait.ms) ? R_DONE : R_BUSY;
}

// arm < -900 keeps the arm, grip < 0 keeps the gripper
void servo_begin(int16_t arm, int16_t grip) {
  C.prim = P_SERVO;
  uint32_t ms = cfg::ARM_SETTLE_MS;
  if (arm > -900 && arm != C.arm_tgt) C.arm_tgt = arm;
  if (grip >= 0 && grip != C.grip) { C.grip = grip; if (cfg::GRIP_WAIT_MS > ms) ms = cfg::GRIP_WAIT_MS; }
  C.servo.phase = 0;
  C.servo.ms = ms;
  stop_wheels();
}
Res servo_step() {
  stop_wheels();
  if (C.servo.phase == 0) {
    if (fabsf(C.arm_cur - (float)C.arm_tgt) < 0.5f) { C.servo.phase = 1; C.servo.t0 = C.t; }
    return R_BUSY;
  }
  return (C.t - C.servo.t0 >= C.servo.ms) ? R_DONE : R_BUSY;
}

void seg_begin(float fix, float expect) {
  C.prim = P_SEG;
  memset(&C.seg, 0, sizeof(C.seg));
  C.seg.fix = fix;
  C.seg.expect = expect;
}

// Clone stickers break the lines within +-75 mm of their junction (black centre, white squares, black gap).
// The dry run finds them (map bit 5). Before pickup such an intersection is not a junction (never planned
// through); afterwards it is crossed on odometry ("bridged"), and so is any known sticker on a dry-run path.
bool is_sticker(int n) {
  if (n < 0) return false;
  if (C.map.sticker(n)) return true;
  if (C.mode != 0) return false;
  return n == C.clone_a || n == C.cb_node;
}

Res seg_step(const UsWatch *us) {
  Seg &s = C.seg;
  const LineInfo &L = C.li;
  C.prim = P_SEG;
  float d_sens = C.odo - s.fix + cfg::SENSOR_X;  // sensor distance past the last junction
  float v = cfg::V_CRUISE;
  if (s.vcap > 0) v = minf(v, s.vcap);
  bool bridging = s.bridge && fabsf(d_sens - s.expect) <= cfg::BRIDGE_WIN;

  if (us && us->on && C.us > 0 && C.us < cfg::US_MAX_VALID) {
    float s_obj = C.odo - us->ref + cfg::US_X + C.us + us->half;
    if (s_obj >= us->lo && s_obj <= us->hi) {
      if (C.us <= us->stop + cfg::US_STOP_LEAD) { stop_wheels(); return R_US_STOP; }
      if (C.us < us->stop + cfg::US_SLOW_RANGE) v = minf(v, cfg::V_SLOW);
    }
  }

  if (s.phase == 0 && bridging) {
    // sticker junction: ignore crossings, line ends and gaps; the junction is where odometry says
    s.wide_on = s.lost_on = false;
    if (d_sens >= s.expect) {
      s.node_s = s.expect;
      s.left = s.right = false;
      s.kind = 4;
      s.phase = 1;
    }
  } else if (s.phase == 0) {
    // clone sticker: over its black centre the side squares whiten both ends of the array, centre black
    bool split = (L.w[0] || L.w[1]) && (L.w[6] || L.w[7]) && !L.w[3] && !L.w[4];
    if (split && fabsf(d_sens - s.expect) <= cfg::STICKER_WIN) {
      if (!s.sp_on) { s.sp_on = true; s.sp0 = d_sens; }
      s.wide_on = s.lost_on = false;
    } else if (s.sp_on) {
      float len = d_sens - s.sp0;
      s.sp_on = false;
      if (len >= cfg::SPLIT_MIN && len <= cfg::SPLIT_MAX) {
        s.node_s = 0.5f * (s.sp0 + d_sens);  // exact junction centre
        s.left = s.right = false;            // the sticker hides the side branches (the neighbours record them)
        s.kind = 5;
        s.mark = 1;
        s.phase = 1;
      }
    }
  }
  if (s.phase == 0 && !bridging && !s.sp_on) {
    float accept = maxf(cfg::JUNC_ACCEPT_MIN, s.expect - cfg::JUNC_ACCEPT_EARLY);
    if (L.wide && d_sens >= accept) {
      if (!s.wide_on) { s.wide_on = true; s.w0 = d_sens; s.wl = s.wr = false; }
      s.wl = s.wl || L.left_wide;
      s.wr = s.wr || L.right_wide;
    } else if (s.wide_on) {  // left the crossing line: junction centre = middle of the wide band
      float len = d_sens - s.w0;
      s.node_s = (len <= cfg::BAND_MID_MAX) ? 0.5f * (s.w0 + d_sens) : s.w0 + cfg::LINE_HALF;
      s.left = s.wl;
      s.right = s.wr;
      if (len > cfg::JEDI_BAND_MIN) {  // the 90 mm Jedi patch: it whitens the whole array, side branches unknown
        s.left = s.right = false;
        s.mark = 2;
      }
      s.kind = 1;
      s.phase = 1;
    }
    if (s.phase == 0) {
      if (!L.any) {
        if (!s.lost_on) { s.lost_on = true; s.lost0 = d_sens; }
        float lost_len = d_sens - s.lost0;
        if (!s.wide_on && lost_len >= cfg::LOST_CONFIRM && s.lost0 >= s.expect - cfg::LINE_END_WINDOW) {
          s.node_s = s.lost0 - cfg::LINE_HALF;  // dead end: line stops 15 mm past the junction
          s.kind = 2;
          s.phase = 1;
        } else if (lost_len >= cfg::GAP_FAIL) {
          stop_wheels();
          return R_FAIL;
        }
      } else {
        s.lost_on = false;
      }
    }
    if (s.phase == 0 && !s.wide_on && !s.lost_on && d_sens > s.expect + cfg::SILENT_MARGIN) {
      s.node_s = s.expect;  // straight-only junction: no crossing visible, use odometry
      s.kind = 3;
      s.phase = 1;
    }
  }

  if (s.phase == 1) {
    float remaining = s.fix + s.node_s - C.odo;
    float comp = speed_now() * cfg::LAG_MS * 0.001f;
    if (remaining <= comp) {
      s.straight = L.mid;  // sensors are SENSOR_X past the junction now
      return R_ARRIVED;    // caller decides: continue (seg_begin) or stop
    }
  }
  float u = 0;
  if (bridging) { C.pos_prev_ok = false; C.dpos_f = 0; }  // broken line: hold the heading
  else u = steer(v);
  set_wheels(v - u, v + u);
  return R_BUSY;
}

// rel: 1 = right 90, 2 = 180, 3 = left 90
void turn_begin(int rel) {
  C.prim = P_TURN;
  C.turn.dir = (rel == 3) ? -1 : 1;
  C.turn.target = (rel == 2) ? 180.0f : 90.0f;
  C.turn.acc = 0;
  C.turn.phase = 0;
}

Res turn_step() {
  Turn &t = C.turn;
  const LineInfo &L = C.li;
  t.acc += fabsf(C.dyaw) * 57.29578f;
  if (t.phase == 0) {
    // the line sweeps across the array opposite to the rotation (CCW: from +Y to -Y); stop once its
    // weighted position has reached the centre (minus the lag lead), not at its first edge
    bool seen = (L.w[3] || L.w[4]) && L.pos_valid &&
                (t.dir < 0 ? L.pos <= cfg::TURN_POS_LEAD : L.pos >= -cfg::TURN_POS_LEAD);
    if (t.acc >= t.target - cfg::TURN_GATE && seen) {
      t.phase = 1; t.t0 = C.t;
    } else if (t.acc >= t.target + cfg::TURN_GIVEUP) {
      t.phase = 1; t.t0 = C.t;
      C.err = E_TURN;
    } else {
      float v = (t.acc < t.target - cfg::TURN_SLOW_AT) ? cfg::V_TURN : cfg::V_TURN_SLOW;
      set_wheels((float)t.dir * v, -(float)t.dir * v);
      return R_BUSY;
    }
  }
  stop_wheels();
  return (C.t - t.t0 >= (uint32_t)cfg::SETTLE_MS) ? R_DONE : R_BUSY;
}

// dist signed (mm, negative = reverse). follow: line-follow (forward only).
void drive_begin(float dist, float speed, bool follow, bool lost_abort) {
  C.prim = P_DRIVE;
  memset(&C.drive, 0, sizeof(C.drive));
  C.drive.start = C.odo;
  C.drive.dist = dist;
  C.drive.speed = speed;
  C.drive.follow = follow && dist > 0;
  C.drive.lost_abort = lost_abort;
}

Res drive_step() {
  Drive &d = C.drive;
  if (d.phase == 0) {
    float moved = C.odo - d.start;
    float comp = speed_now() * cfg::LAG_MS * 0.001f;
    bool done = fabsf(moved) >= fabsf(d.dist) - comp;
    Res r = R_DONE;
    if (!done && d.us_abort && C.us > 0 && C.us <= d.us_stop) done = true;
    if (!done && d.follow) {
      if (!C.li.any) {
        if (!d.lost_on) { d.lost_on = true; d.lost0 = moved; }
        if (d.lost_abort && moved - d.lost0 >= cfg::LOST_CONFIRM) { done = true; r = R_LOST; }
      } else {
        d.lost_on = false;
      }
    }
    if (done) {
      d.phase = 1; d.t0 = C.t; d.result = r;
    } else {
      float v = d.dist >= 0 ? d.speed : -d.speed;
      float u = d.follow ? steer(v) : 0.0f;
      set_wheels(v - u, v + u);
      return R_BUSY;
    }
  }
  stop_wheels();
  return (C.t - d.t0 >= (uint32_t)cfg::SETTLE_MS) ? d.result : R_BUSY;
}

// =============================================================================================
// 3. navigation
// =============================================================================================
// map used for planning: while the lane gate is closed its segment does not exist
const Map &plan_map() {
  if (!C.gate_closed) return C.map;
  C.pmap = C.map;
  C.pmap.set(node_idx(cfg::GATE_I, cfg::GATE_S_J), DIR_N, false);
  return C.pmap;
}

bool nav_goto(int goal, int goal_h, const uint8_t *blocked, const UsWatch *us) {
  Nav &n = C.nav;
  int len = plan(plan_map(), C.node, C.heading, goal, goal_h, blocked, n.path, (int)sizeof(n.path));
  if (len < 0) { C.err = E_NO_PATH; return false; }
  n.len = len;
  n.k = 0;
  n.final_h = (int8_t)goal_h;
  n.phase = NV_AT_NODE;
  n.vcap = 0;
  if (us) n.us = *us; else n.us.on = false;
  C.nav_on = true;
  return true;
}

// start the segment path[k] -> path[k+1] from the junction fix
void nav_seg_begin(float fix) {
  Nav &n = C.nav;
  seg_begin(fix, cfg::PITCH);
  C.seg.bridge = is_sticker(n.path[n.k + 1]);
  C.seg.vcap = n.vcap;
}

// Re-plan while paused inside a segment (after an ultrasonic stop): keep driving to the junction
// ahead, then continue to the new goal.
bool nav_replan_in_seg(int goal, int goal_h, const uint8_t *blocked) {
  Nav &n = C.nav;
  if (n.phase != NV_SEG || n.k + 1 >= n.len) return nav_goto(goal, goal_h, blocked, 0);
  uint8_t from = n.path[n.k], next = n.path[n.k + 1];
  uint8_t tmp[cfg::NNODES + 2];
  // a sticker junction ahead is only ever crossed straight: plan from the junction behind it
  int start = next, pre = 1;
  if (is_sticker(next) && next != goal) {
    int n2 = neighbour(next, C.heading);
    if (n2 >= 0 && plan_map().has(next, C.heading)) { start = n2; pre = 2; }
  }
  int len = plan(plan_map(), start, C.heading, goal, goal_h, blocked, tmp, (int)sizeof(tmp) - 2);
  if (len < 0) { C.err = E_NO_PATH; return false; }
  n.path[0] = from;
  if (pre == 2) n.path[1] = next;
  for (int k = 0; k < len; ++k) n.path[k + pre] = tmp[k];
  len += pre;
  n.len = len;
  n.k = 0;
  n.final_h = (int8_t)goal_h;
  n.us.on = false;
  n.vcap = 0;
  C.seg.bridge = is_sticker(next);  // e.g. clone A's sticker just ahead after the grab
  C.seg.vcap = 0;
  return true;  // phase stays NV_SEG: the paused segment resumes
}

Res nav_step_inner();
Res nav_step() {
  Res r = nav_step_inner();
  if (r != R_BUSY) C.nav_on = false;
  return r;
}

Res nav_step_inner() {
  Nav &n = C.nav;
  for (int guard = 0; guard < 4; ++guard) {
    switch (n.phase) {
      case NV_AT_NODE: {
        if (n.k >= n.len - 1) {
          if (n.final_h >= 0 && n.final_h != C.heading) {
            n.turn_to = n.final_h;
            turn_begin((n.final_h - C.heading) & 3);
            n.phase = NV_FINAL_TURN;
            continue;
          }
          n.phase = NV_DONE;
          return R_DONE;
        }
        int d = dir_to(n.path[n.k], n.path[n.k + 1]);
        if (d < 0) { C.err = E_NO_PATH; return R_FAIL; }
        if (d != C.heading) {
          n.turn_to = (int8_t)d;
          turn_begin((d - C.heading) & 3);
          n.phase = NV_TURN;
          continue;
        }
        nav_seg_begin(C.node_fix);
        n.phase = NV_SEG;
        continue;
      }
      case NV_TURN:
      case NV_FINAL_TURN: {
        if (turn_step() != R_DONE) return R_BUSY;
        C.heading = n.turn_to;
        if (n.phase == NV_FINAL_TURN) { n.phase = NV_DONE; return R_DONE; }
        nav_seg_begin(C.node_fix);
        n.phase = NV_SEG;
        continue;
      }
      case NV_SEG: {
        Res r = seg_step(n.us.on ? &n.us : 0);
        if (r == R_ARRIVED) {
          n.k++;
          C.node = n.path[n.k];
          C.node_fix = C.seg.fix + C.seg.node_s;
          bool more = n.k < n.len - 1;
          if (more && dir_to(n.path[n.k], n.path[n.k + 1]) == C.heading) {
            nav_seg_begin(C.node_fix);  // pass straight through
            seg_step(n.us.on ? &n.us : 0);
            return R_BUSY;
          }
          wait_begin((uint32_t)cfg::SETTLE_MS);
          n.phase = NV_STOPPING;
          return R_BUSY;
        }
        if (r == R_FAIL) { C.err = E_LINE_LOST; return R_FAIL; }
        return r;  // R_BUSY or R_US_STOP
      }
      case NV_STOPPING:
        if (wait_step() != R_DONE) return R_BUSY;
        n.phase = NV_AT_NODE;
        continue;
      case NV_DONE:
      default:
        stop_wheels();
        return R_DONE;
    }
  }
  return R_BUSY;
}

// =============================================================================================
// 4. mission
// =============================================================================================
void enter(uint8_t s) { C.state = s; C.sub = 0; }

void fail(int16_t code) {
  if (code) C.err = code;
  C.nav_on = false;
  stop_wheels();
  C.prim = P_NONE;
  enter(AUTO_S_ERROR);
}

// main-run planning mask: both clone stickers before pickup (a block stands on them); without a mapped
// clone A sticker also the unswept box-zone rows (from_idx..3) of the fallback row sweep
void block_rows(int from_idx) {
  memset(C.blocked, 0, sizeof(C.blocked));
  if (C.ca_node < 0) {
    for (int r = from_idx; r < cfg::N_SWEEP_ROWS; ++r)
      for (int i = cfg::SWEEP_END_I; i < cfg::SWEEP_START_I; ++i) C.blocked[node_idx(i, cfg::SWEEP_ROWS[r])] = 1;
  } else if (!C.box_found) {
    C.blocked[C.ca_node] = 1;
  }
  if (!C.clone_b_picked && C.cb_node >= 0) C.blocked[C.cb_node] = 1;
  // a picked sticker junction may be crossed straight (bridged), but never used to stop or turn: the turn's
  // line reacquisition at r = 85 mm has only 10 mm margin to the sticker's 75 mm. Plans avoid it; the one
  // straight crossing right after the grab starts ON the edge towards it (start nodes are never blocked).
  if (C.clone_a >= 0) C.blocked[C.clone_a] = 1;
}

// junction about `ahead` mm in front of the axle, counted from the last junction along the heading
int node_ahead(float ahead) {
  int steps = (int)floorf((C.odo - C.node_fix + ahead) / cfg::PITCH + 0.5f);
  int n = C.node;
  for (int k = 0; k < steps && n >= 0; ++k) n = neighbour(n, C.heading);
  return n;
}

// ---- dry run (DFS) ---------------------------------------------------------------------------------
void dfs_record(int v, int arr_h, bool from_grid) {
  const Seg &s = C.seg;
  C.map.set_visited(v);
  if (s.mark == 1) C.map.set_flag(v, STICKER_BIT);   // judges' marks, for the main run
  if (s.mark == 2) C.map.set_flag(v, JEDI_BIT);
  if (from_grid) C.map.set(v, (arr_h + 2) & 3, true);
  if (s.left) C.map.set(v, (arr_h + 3) & 3, true);   // Map::set ignores out-of-grid directions
  if (s.right) C.map.set(v, (arr_h + 1) & 3, true);
  if (s.straight) C.map.set(v, arr_h, true);
  if (C.sp < cfg::NNODES) C.stack[C.sp++] = (uint8_t)v;
}

int dfs_pick(int n) {
  static const int8_t order[4] = {0, 3, 1, 2};  // straight, left, right, back
  for (int k = 0; k < 4; ++k) {
    int d = (C.heading + order[k]) & 3;
    if (!C.map.has(n, d)) continue;
    int m = neighbour(n, d);
    if (m >= 0 && !C.map.visited(m)) return d;
  }
  return -1;
}

void dry_step() {
  for (int guard = 0; guard < 4; ++guard) {
    switch (C.dfs_phase) {
      case DX_DECIDE_MOVING: {  // just arrived (still rolling) at a newly recorded junction
        int d = dfs_pick(C.node);
        if (d >= 0 && d == C.heading) {
          seg_begin(C.node_fix, cfg::PITCH);
          seg_step(0);
          C.dfs_phase = DX_SEG;
          return;
        }
        wait_begin((uint32_t)cfg::SETTLE_MS);
        C.dfs_phase = DX_SETTLE;
        return;
      }
      case DX_SETTLE:
        if (wait_step() != R_DONE) return;
        C.dfs_phase = DX_DECIDE_STILL;
        continue;
      case DX_DECIDE_STILL: {
        while (C.sp > 0 && dfs_pick(C.stack[C.sp - 1]) < 0) C.sp--;
        if (C.sp == 0) {  // every reachable junction visited
          C.map_valid = true;
          if (!nav_goto(node_idx(cfg::START_I, cfg::START_J), DIR_N, 0, 0)) { fail(E_NO_PATH); return; }
          enter(AUTO_S_DRY_RETURN);
          return;
        }
        int top = C.stack[C.sp - 1];
        if (top != C.node) {
          // back-track over visited junctions, avoiding sticker junctions (no turns on a broken line) if possible
          for (int k = 0; k < cfg::NNODES; ++k) C.blocked[k] = (C.map.visited(k) && !C.map.sticker(k)) ? 0 : 1;
          if (!nav_goto(top, -1, C.blocked, 0)) {
            for (int k = 0; k < cfg::NNODES; ++k) C.blocked[k] = C.map.visited(k) ? 0 : 1;
            if (!nav_goto(top, -1, C.blocked, 0)) { fail(E_NO_PATH); return; }
            C.err = E_NONE;
          }
          C.dfs_phase = DX_NAV;
          continue;
        }
        int d = dfs_pick(top);
        if (d != C.heading) {
          C.dfs_turn_to = (int8_t)d;
          turn_begin((d - C.heading) & 3);
          C.dfs_phase = DX_TURN;
          continue;
        }
        seg_begin(C.node_fix, cfg::PITCH);
        C.dfs_phase = DX_SEG;
        continue;
      }
      case DX_TURN:
        if (turn_step() != R_DONE) return;
        C.heading = C.dfs_turn_to;
        seg_begin(C.node_fix, cfg::PITCH);
        C.dfs_phase = DX_SEG;
        continue;
      case DX_SEG: {
        Res r = seg_step(0);
        if (r == R_FAIL) { fail(E_LINE_LOST); return; }
        if (r != R_ARRIVED) return;
        int nb = neighbour(C.node, C.heading);
        if (nb < 0) { fail(E_LINE_LOST); return; }
        C.map.set(C.node, C.heading, true);
        C.node = nb;
        C.node_fix = C.seg.fix + C.seg.node_s;
        if (!C.map.visited(nb)) dfs_record(nb, C.heading, true);
        C.dfs_phase = DX_DECIDE_MOVING;
        continue;
      }
      case DX_NAV: {
        Res r = nav_step();
        if (r == R_FAIL) { fail(0); return; }
        if (r != R_DONE) return;
        C.dfs_phase = DX_DECIDE_STILL;
        continue;
      }
    }
  }
}

// ---- main run ----------------------------------------------------------------------------------------
int cur_row_j() { return cfg::SWEEP_ROWS[C.row_idx]; }

// Neighbour of `target` to approach it from (facing it): mapped segment, not blocked, shortest plan from here.
// avoid_fire: never on the line of fire (the robot parks there afterwards).
bool pick_approach(int target, bool avoid_fire, int *out_m, int *out_h) {
  uint8_t tmp[cfg::NNODES + 2];
  int best = -1, best_len = 1 << 14, best_h = 0;
  for (int d = 0; d < 4; ++d) {
    if (!plan_map().has(target, d)) continue;
    int m = neighbour(target, d);
    if (m < 0 || C.blocked[m] || is_sticker(m)) continue;
    if (avoid_fire && node_i(m) == cfg::FIRE_I && node_j(m) <= cfg::FIRE_J_MAX) continue;
    int h = (d + 2) & 3;
    int len = plan(plan_map(), C.node, C.heading, m, h, C.blocked, tmp, (int)sizeof(tmp));
    if (len > 0 && len < best_len) { best = m; best_len = len; best_h = h; }
  }
  if (best < 0) { C.err = E_NO_PATH; return false; }
  *out_m = best;
  *out_h = best_h;
  return true;
}

void start_goto_row() {
  block_rows(C.row_idx);
  if (C.ca_node >= 0) {  // sticker mapped by the dry run: straight to a neighbour of it
    int m, h;
    if (!pick_approach(C.ca_node, false, &m, &h) || !nav_goto(m, h, C.blocked, 0)) { fail(E_NO_PATH); return; }
  } else if (!nav_goto(node_idx(cfg::SWEEP_START_I, cur_row_j()), DIR_W, C.blocked, 0)) {
    fail(E_NO_PATH); return;
  }
  enter(AUTO_S_GOTO_CLONE_A);
}

// planning mask to (0,4) without touching the closed panel: (0,5) is blocked too (a robot standing there
// facing S has its nose on the panel), so the path comes down column 1: ...(1,5)->(1,4)->(0,4)
void block_for_handover() {
  block_rows(cfg::N_SWEEP_ROWS);
  C.blocked[node_idx(cfg::GATE_I, cfg::GATE_N_J)] = 1;
}

// (0,4) -> (0,5) slowly: the nose meets the panel ~150 mm east of its pivot with the axle at y ~ 1.30 m
// and keeps pushing; no ultrasonic watch here (the panel is right in front of the sonar)
// The gate's segment (0,4)-(0,5) is in the dry-run map (the gate was open then). Main run: to (0,4) facing
// N with the gate still closed in planning, check the panel with the sonar, push through to (0,5), reverse
// to (0,4) and verify with the sonar that the panel has gone; push again if it has not.
void start_push_gate() {
  C.gate_tries = 0;
  C.gate_seen = -1;
  block_for_handover();
  if (!nav_goto(node_idx(cfg::GATE_I, cfg::GATE_S_J), DIR_N, C.blocked, 0)) { fail(E_NO_PATH); return; }
  enter(AUTO_S_PUSH_GATE);
}

void push_gate_through() {
  C.gate_closed = false;
  C.gate_tries++;
  block_rows(cfg::N_SWEEP_ROWS);
  if (!nav_goto(node_idx(cfg::GATE_I, cfg::GATE_N_J), -1, C.blocked, 0)) { fail(E_NO_PATH); return; }
  C.nav.vcap = cfg::GATE_PUSH_V;
  C.sub = 2;
}

void start_goto_pit() {
  block_rows(cfg::N_SWEEP_ROWS);
  if (!nav_goto(node_idx(cfg::PIT_I, cfg::PIT_J + 1), DIR_S, C.blocked, 0)) { fail(E_NO_PATH); return; }
  enter(AUTO_S_GOTO_PIT);
}

// Handover on the grid edge: from (0, j) facing W (out of the grid) the box is set down 248 mm ahead of the
// axle, i.e. beside the grid in front of the waiting manual bot. The junction must be entered from the east
// (heading W already): beyond the edge there is no line for a turn to end on.
void start_goto_handover() {
  block_for_handover();
  C.ho_node = -1;
  for (int k = 0; k < cfg::N_HANDOVER_ROWS && C.ho_node < 0; ++k) {
    int j = cfg::HANDOVER_ROWS[k];
    int n = node_idx(cfg::HANDOVER_I, j), m = node_idx(cfg::HANDOVER_I + 1, j);
    if (C.blocked[m] || C.blocked[n] || !plan_map().has(n, DIR_E)) continue;
    C.ho_node = n;
  }
  if (C.ho_node < 0) { fail(E_NO_PATH); return; }
  int j = node_j(C.ho_node);
  if (j + 1 < cfg::NY) C.blocked[node_idx(cfg::HANDOVER_I, j + 1)] = 1;
  if (j - 1 >= 0) C.blocked[node_idx(cfg::HANDOVER_I, j - 1)] = 1;
  if (!nav_goto(C.ho_node, DIR_W, C.blocked, 0)) { fail(E_NO_PATH); return; }
  enter(AUTO_S_GOTO_HANDOVER);
}

// The manual bot works right at the pit edge while it lowers the box; never creep into it.
bool pit_area_busy() { return C.us > 0.0f && C.us < cfg::PIT_CLEAR_MM; }

// ---- sonar averaging: stand still for US_AVG_MS, mean of the valid readings (-1 = no echo)
void us_avg_begin() { C.us_sum = 0; C.us_n = 0; C.us_t0 = C.t; C.prim = P_WAIT; stop_wheels(); }
bool us_avg_step(float *avg) {
  stop_wheels();
  C.prim = P_WAIT;
  if (C.us > cfg::US_MIN_VALID && C.us < cfg::US_MAX_VALID) { C.us_sum += C.us; C.us_n++; }
  if (C.t - C.us_t0 < cfg::US_AVG_MS) return false;
  *avg = (C.us_n >= cfg::US_AVG_MIN_N) ? C.us_sum / (float)C.us_n : -1.0f;
  return true;
}

// ---- grab a clone block with the sonar: the approach stopped (arm up, gripper open) with the box face near
// BOX_STOP. First square up on the line (rotate in place until the line is centred under the QTR array: axle,
// sensors and grip point then lie on the line to the block - a 2.7 deg heading error would put the grip point
// 12 mm sideways), then measure standing still, creep the remaining error, re-measure, lower the arm, close.
// Returns true once the block is gripped and lifted to CARRY.
bool grab_step() {
  float avg;
  switch (C.sub) {
    case 0:
      C.wait_t0 = C.t;
      C.sub = 6;
      return false;
    case 6: {   // square up on the line
      C.prim = P_TURN;
      const LineInfo &L = C.li;
      bool done = !L.pos_valid || L.wide || fabsf(L.pos) <= cfg::ALIGN_TOL || C.t - C.wait_t0 >= cfg::ALIGN_MS;
      if (!done) {
        float u = clampf(cfg::ALIGN_K * L.pos, -cfg::V_ALIGN_MAX, cfg::V_ALIGN_MAX);
        if (fabsf(u) < cfg::V_ALIGN_MIN) u = u < 0 ? -cfg::V_ALIGN_MIN : cfg::V_ALIGN_MIN;
        set_wheels(-u, u);   // line to the left (+) -> turn left
        return false;
      }
      us_avg_begin();
      C.sub = 1;
      return false;
    }
    case 1:
      if (!us_avg_step(&avg)) return false;
      if (avg > 0 && fabsf(avg - cfg::BOX_STOP) > cfg::GRAB_TOL && C.grab_iter < cfg::GRAB_ITERS) {
        C.grab_iter++;
        drive_begin(clampf(avg - cfg::BOX_STOP, -cfg::GRAB_MAX_CORR, cfg::GRAB_MAX_CORR), cfg::V_CREEP * 0.5f,
                    false, false);
        C.sub = 2;
        return false;
      }
      servo_begin(cfg::ARM_GRIP, -1);   // box centred under the open gripper: lower it around the box
      C.sub = 3;
      return false;
    case 2:
      if (drive_step() == R_BUSY) return false;
      us_avg_begin();                   // re-measure
      C.sub = 1;
      return false;
    case 3:
      if (servo_step() != R_DONE) return false;
      servo_begin(-999, cfg::GRIP_CLOSED);
      C.sub = 4;
      return false;
    case 4:
      if (servo_step() != R_DONE) return false;
      servo_begin(cfg::ARM_CARRY, -1);
      C.sub = 5;
      return false;
    default:
      return servo_step() == R_DONE;
  }
}

void start_grab(uint8_t state) {
  stop_wheels();
  C.grab_iter = 0;
  enter(state);   // sub 0
}

void start_probe() {
  C.pit_tries++;
  C.pw_on = false;
  C.pl_on = false;
  // own line-lost logic below: the 10 mm dark gap between box and pit wall must not count as "open"
  drive_begin(cfg::PIT_PROBE_LEN - (C.odo - C.node_fix), cfg::V_CREEP, true, false);
  enter(AUTO_S_PIT_PROBE);
}

void start_run(uint8_t mode) {
  C.mode = mode;
  C.err = E_NONE;
  C.box_found = C.clone2_found = false;
  C.clone_a = -1;
  C.clone_b_picked = false;
  C.gate_closed = (mode == 0);  // judges close the gate after the dry run
  C.pit_tries = 0;
  C.row_idx = 0;
  C.sp = 0;
  C.node = node_idx(cfg::START_I, cfg::START_J);
  C.heading = DIR_S;
  C.node_fix = C.odo - cfg::STUB_LEN;  // "previous junction" = virtual node behind the stub
  C.arm_tgt = cfg::ARM_STOW;
  C.grip = cfg::GRIP_CLOSED;
  if (mode == 1) { C.map.clear(); C.map_valid = false; }
  // judges' marks recorded by the dry run: the sticker north of the pit is clone A, south of it clone B
  C.ca_node = C.cb_node = C.jedi_node = -1;
  if (mode == 0) {
    for (int k = 0; k < cfg::NNODES; ++k) {
      if (C.map.sticker(k)) {
        if (node_j(k) > cfg::PIT_J) { if (C.ca_node < 0) C.ca_node = k; }
        else if (C.cb_node < 0) C.cb_node = k;
      }
      if (C.map.jedi(k) && C.jedi_node < 0) C.jedi_node = k;
    }
    if (C.cb_node < 0) C.cb_node = node_idx(cfg::CLONE_B_I, cfg::CLONE_B_J);
    if (C.jedi_node < 0) C.jedi_node = node_idx(cfg::JEDI_I, cfg::JEDI_J);
  }
  seg_begin(C.odo, cfg::STUB_LEN);
  enter(AUTO_S_LEAVE_START);
}

void mission_step() {
  Res r;
  switch (C.state) {
    case AUTO_S_IDLE:
    case AUTO_S_DONE:
    case AUTO_S_DRY_DONE:
    case AUTO_S_ERROR:
    case AUTO_S_ABORTED:
      stop_wheels();
      C.prim = P_NONE;
      return;

    case AUTO_S_LEAVE_START:
      r = seg_step(0);
      if (r == R_FAIL) { fail(E_LINE_LOST); return; }
      if (r != R_ARRIVED) return;
      C.node_fix = C.seg.fix + C.seg.node_s;
      C.node = node_idx(cfg::START_I, cfg::START_J);
      if (C.mode == 1) {
        C.map_valid = false;
        dfs_record(C.node, C.heading, false);
        C.dfs_phase = DX_DECIDE_MOVING;
        enter(AUTO_S_DRY_EXPLORE);
        dry_step();
      } else {
        wait_begin((uint32_t)cfg::SETTLE_MS);
        C.sub = 1;  // settle, then plan the first row
        enter(AUTO_S_GOTO_CLONE_A);
        C.sub = 1;
      }
      return;

    // ---------------- dry run ----------------
    case AUTO_S_DRY_EXPLORE:
      dry_step();
      return;
    case AUTO_S_DRY_RETURN:
      r = nav_step();
      if (r == R_FAIL) { fail(0); return; }
      if (r != R_DONE) return;
      drive_begin(cfg::STUB_LEN - (C.odo - C.node_fix), cfg::V_CRUISE, true, false);
      enter(AUTO_S_DRY_HOME);
      return;
    case AUTO_S_DRY_HOME:
      if (drive_step() == R_BUSY) return;
      C.map_valid = true;
      enter(AUTO_S_DRY_DONE);
      return;

    // ---------------- main run: box ----------------
    case AUTO_S_GOTO_CLONE_A:
      if (C.sub == 1) {  // settle after leaving the start, then plan
        if (wait_step() != R_DONE) return;
        start_goto_row();
        return;
      }
      r = nav_step();
      if (r == R_FAIL) { fail(0); return; }
      if (r != R_DONE) return;
      servo_begin(cfg::ARM_STOW, cfg::GRIP_OPEN);   // arm up: the sonar sees the block's face unobstructed
      enter(AUTO_S_ARM_DOWN);
      return;
    case AUTO_S_ARM_DOWN:
      if (servo_step() != R_DONE) return;
      C.us_box.on = true;
      C.us_box.ref = C.node_fix;
      C.us_box.half = cfg::BOX_HALF;
      C.us_box.stop = cfg::BOX_STOP;
      if (C.ca_node >= 0) {  // one pitch towards the sticker; the sonar stops it long before
        C.us_box.lo = cfg::CLONE2_WIN_LO;
        C.us_box.hi = cfg::CLONE2_WIN_HI;
        if (!nav_goto(C.ca_node, -1, 0, &C.us_box)) { fail(E_NO_PATH); return; }
      } else {
        C.us_box.lo = cfg::BOX_WIN_LO;
        C.us_box.hi = cfg::BOX_WIN_HI;
        block_rows(C.row_idx + 1);
        if (!nav_goto(node_idx(cfg::SWEEP_END_I, cur_row_j()), -1, C.blocked, &C.us_box)) { fail(E_NO_PATH); return; }
      }
      enter(AUTO_S_CLONE_A_APPROACH);
      return;
    case AUTO_S_CLONE_A_APPROACH:
      if (C.sub == 0) {
        r = nav_step();
        if (r == R_FAIL) { fail(0); return; }
        if (r == R_US_STOP) { C.nav_on = false; start_grab(AUTO_S_GRAB_BOX); return; }
        if (r != R_DONE) return;
        servo_begin(cfg::ARM_STOW, cfg::GRIP_CLOSED);  // empty row: close the gripper before turning
        C.sub = 1;
        return;
      }
      if (servo_step() != R_DONE) return;
      C.row_idx++;
      if (C.ca_node >= 0) { C.err = E_NO_BOX; start_goto_handover(); }  // on the sticker, nothing seen
      else if (C.row_idx < cfg::N_SWEEP_ROWS) start_goto_row();
      else { C.err = E_NO_BOX; start_goto_handover(); }
      return;
    case AUTO_S_GRAB_BOX:
      if (C.sub == 10) {  // reversed onto the approach junction with clone A
        if (drive_step() == R_BUSY) return;
        start_goto_handover();
        return;
      }
      if (!grab_step()) return;
      C.box_found = true;
      if (C.ca_node >= 0) {  // its sticker stays on the floor: bridge it from now on, but reverse off it first
        C.clone_a = C.ca_node;
        drive_begin(-(C.odo - C.node_fix), cfg::V_CREEP * 1.5f, false, false);
        C.sub = 10;
        return;
      }
      C.clone_a = node_ahead(cfg::GRIP_REACH);  // its sticker stays on the floor: bridge it from now on
      block_for_handover();
      if (!nav_replan_in_seg(node_idx(cfg::GATE_I, cfg::GATE_S_J), DIR_N, C.blocked)) { fail(E_NO_PATH); return; }
      enter(AUTO_S_GOTO_HANDOVER);
      return;
    case AUTO_S_GOTO_HANDOVER:
      r = nav_step();
      if (r == R_FAIL) { fail(0); return; }
      if (r != R_DONE) return;
      if (!C.box_found) { start_push_gate(); return; }  // nothing to hand over
      us_avg_begin();
      enter(AUTO_S_HANDOVER);
      return;
    case AUTO_S_HANDOVER: {
      // on the edge junction facing out of the grid: the drop spot (box face 83 mm ahead) must be clear
      float avg;
      if (C.sub == 1) { if (wait_step() != R_DONE) return; us_avg_begin(); C.sub = 0; return; }
      if (!us_avg_step(&avg)) return;
      if (avg > 0 && avg < cfg::DROP_CLEAR_MM) { wait_begin(cfg::PIT_BUSY_MS); C.sub = 1; return; }
      servo_begin(cfg::ARM_GRIP, -1);   // set the block down on the floor beside the grid
      enter(AUTO_S_DROP_BOX);
      return;
    }
    case AUTO_S_DROP_BOX:
      if (servo_step() != R_DONE) return;
      if (C.sub == 0) { servo_begin(-999, cfg::GRIP_OPEN); C.sub = 1; return; }
      if (C.sub == 1) { servo_begin(cfg::ARM_STOW, -1); C.sub = 2; return; }
      C.clear_on = false;
      C.wait_t0 = C.t;
      enter(AUTO_S_WAIT_PICKUP);
      return;

    // ---------------- main run: lane gate ----------------
    case AUTO_S_WAIT_PICKUP: {
      // the sonar sees the block (~83 mm) until the manual bot has lifted it away
      stop_wheels();
      C.prim = P_WAIT;
      bool gone = !(C.us > cfg::US_MIN_VALID && C.us < cfg::PICKUP_GONE_MM);
      if (gone) { if (!C.clear_on) { C.clear_on = true; C.clear_t0 = C.t; } }
      else C.clear_on = false;
      bool confirmed = C.clear_on && C.t - C.clear_t0 >= cfg::PICKUP_CONFIRM_MS;
      if (confirmed || C.t - C.wait_t0 >= cfg::PICKUP_TIMEOUT_MS) start_push_gate();
      return;
    }
    case AUTO_S_PUSH_GATE: {
      float avg;
      switch (C.sub) {
        case 0:   // to (0,4) facing N
          r = nav_step();
          if (r == R_FAIL) { fail(0); return; }
          if (r != R_DONE) return;
          us_avg_begin();
          C.sub = 1;
          return;
        case 1:   // is the closed panel there? (~89 mm from (0,4))
          if (!us_avg_step(&avg)) return;
          C.gate_seen = (avg > 0 && avg < cfg::GATE_SEEN_MM) ? 1 : 0;
          if (!C.gate_seen) { C.gate_closed = false; start_goto_pit(); return; }  // already open
          push_gate_through();
          return;
        case 2:   // nose pushes the panel north while driving (0,4)->(0,5)
          r = nav_step();
          if (r == R_FAIL) { fail(0); return; }
          if (r != R_DONE) return;
          // back to (0,4) still facing N. Not on odometry alone: the wheels slip while shoving the latched
          // panel. Re-anchor on (0,4)'s crossing band passing under the sensor bar (ignore (0,5)'s own band)
          drive_begin(-(cfg::PITCH + (C.odo - C.node_fix) + cfg::SENSOR_X + 150.0f), cfg::V_CREEP * 1.5f,
                      false, false);
          C.rb_on = C.rb_ok = false;
          C.sub = 3;
          return;
        case 3: {
          float moved = C.drive.start - C.odo;   // reversed so far
          if (moved > 0.6f * cfg::PITCH && C.li.wide) {
            if (!C.rb_on) { C.rb_on = true; C.rb0 = C.odo; }
          } else if (C.rb_on && !C.rb_ok) {
            C.rb_on = false;
            C.rb_ok = true;
            C.rb_mid = 0.5f * (C.rb0 + C.odo);   // sensors over the junction centre: axle SENSOR_X behind it
          }
          if (C.rb_ok) {
            stop_wheels();
            drive_begin((C.rb_mid + cfg::SENSOR_X) - C.odo, cfg::V_CREEP, false, false);
            C.sub = 5;
            return;
          }
          if (drive_step() == R_BUSY) return;   // no band seen: odometry only, undo the planned overshoot
          drive_begin(cfg::SENSOR_X + 150.0f, cfg::V_CREEP, false, false);
          C.sub = 5;
          return;
        }
        case 5:   // axle on (0,4)
          if (drive_step() == R_BUSY) return;
          C.node = node_idx(cfg::GATE_I, cfg::GATE_S_J);
          C.node_fix = C.odo;
          us_avg_begin();
          C.sub = 4;
          return;
        default:  // verify: the panel must have gone from in front of the sonar
          if (!us_avg_step(&avg)) return;
          if (avg > 0 && avg < cfg::GATE_SEEN_MM) {
            if (C.gate_tries >= cfg::GATE_TRIES) { fail(E_GATE); return; }
            push_gate_through();
            return;
          }
          start_goto_pit();
          return;
      }
    }
    case AUTO_S_GOTO_PIT:
      r = nav_step();
      if (r == R_FAIL) { fail(0); return; }
      if (r != R_DONE) return;
      servo_begin(cfg::ARM_STOW, cfg::GRIP_CLOSED);
      C.sub = 1;
      enter(AUTO_S_PIT_PROBE);
      C.sub = 1;
      return;
    case AUTO_S_PIT_PROBE:
      if (C.sub == 1) {
        if (servo_step() != R_DONE) return;
        if (pit_area_busy()) { wait_begin(cfg::PIT_BUSY_MS); enter(AUTO_S_PIT_WAIT); return; }
        start_probe();
        return;
      }
      if (C.sub == 3) {  // advancing the axle onto junction (0,3) = the filled pit
        if (drive_step() == R_BUSY) return;
        C.node = node_idx(cfg::PIT_I, cfg::PIT_J);
        C.node_fix = C.odo;
        block_rows(cfg::N_SWEEP_ROWS);
        int m, h;
        if (!pick_approach(C.cb_node, false, &m, &h) || !nav_goto(m, h, C.blocked, 0)) { fail(E_NO_PATH); return; }
        enter(AUTO_S_GOTO_CLONE2);
        return;
      }
      if (C.us > 0.0f && C.us < cfg::PIT_OBST_MM) {  // something (the manual bot) at the pit: abort the probe
        stop_wheels();
        drive_begin(-(C.odo - C.node_fix), cfg::V_CREEP, false, false);
        enter(AUTO_S_PIT_BACKOFF);
        return;
      }
      if (!C.li.any) {
        if (!C.pl_on) { C.pl_on = true; C.pl0 = C.odo; }
        if (C.odo - C.pl0 >= cfg::PIT_LOST_MM) {  // all black for a while: the pit is still open
          stop_wheels();
          drive_begin(-(C.odo - C.node_fix), cfg::V_CREEP, false, false);
          enter(AUTO_S_PIT_BACKOFF);
          return;
        }
      } else {
        C.pl_on = false;
      }
      // Filled pit = the white cross on the box top is SEEN (a wide band ~215 mm out). Distance alone is not
      // trusted: open-loop back-offs drift. The band also re-anchors odometry exactly on junction (0,3).
      if (C.li.wide && (C.odo - C.node_fix) >= cfg::PIT_BAND_MIN) {
        if (!C.pw_on) { C.pw_on = true; C.pw0 = C.odo; }
      } else if (C.pw_on) {
        float centre = 0.5f * (C.pw0 + C.odo);
        C.pw_on = false;
        drive_begin(centre + cfg::SENSOR_X - C.odo, cfg::V_CREEP, true, false);
        C.sub = 3;
        return;
      }
      r = drive_step();
      if (r == R_BUSY) return;
      // all black ahead (pit still open) or no cross within reach: back off and wait
      drive_begin(-(C.odo - C.node_fix), cfg::V_CREEP, false, false);
      enter(AUTO_S_PIT_BACKOFF);
      return;
    case AUTO_S_PIT_BACKOFF:
      if (drive_step() == R_BUSY) return;
      wait_begin(cfg::PIT_RETRY_MS);
      enter(AUTO_S_PIT_WAIT);
      return;
    case AUTO_S_PIT_WAIT:
      if (wait_step() != R_DONE) return;
      if (pit_area_busy()) { wait_begin(cfg::PIT_BUSY_MS); return; }  // manual bot still at the pit
      start_probe();
      return;

    // ---------------- main run: clone B -> Jedi ----------------
    case AUTO_S_GOTO_CLONE2:
      r = nav_step();
      if (r == R_FAIL) { fail(0); return; }
      if (r != R_DONE) return;
      servo_begin(cfg::ARM_STOW, cfg::GRIP_OPEN);   // arm up: the sonar sees the block's face unobstructed
      enter(AUTO_S_CLONE2_APPROACH);
      return;
    case AUTO_S_CLONE2_APPROACH:
      if (C.sub == 0) {
        if (servo_step() != R_DONE) return;
        C.us_clone2.on = true;
        C.us_clone2.ref = C.node_fix;
        C.us_clone2.lo = cfg::CLONE2_WIN_LO;
        C.us_clone2.hi = cfg::CLONE2_WIN_HI;
        C.us_clone2.half = cfg::BOX_HALF;
        C.us_clone2.stop = cfg::BOX_STOP;
        // the goal is clone B's own sticker junction (goals are never blocked); stops on the sonar long before
        if (!nav_goto(C.cb_node, -1, 0, &C.us_clone2)) { fail(E_NO_PATH); return; }
        C.sub = 1;
        return;
      }
      r = nav_step();
      if (r == R_FAIL) { fail(0); return; }
      if (r == R_US_STOP) { C.nav_on = false; start_grab(AUTO_S_GRAB_CLONE2); return; }
      if (r != R_DONE) return;
      C.err = E_NO_CLONE2;  // reached the sticker junction without seeing clone B
      servo_begin(cfg::ARM_STOW, cfg::GRIP_CLOSED);
      enter(AUTO_S_PLACE_JEDI);
      C.sub = 6;
      return;
    case AUTO_S_GRAB_CLONE2:
      if (!grab_step()) return;
      C.clone2_found = true;
      C.clone_b_picked = true;
      drive_begin(-(C.odo - C.node_fix), cfg::V_CREEP * 1.5f, false, false);  // back to the approach junction
      enter(AUTO_S_CLONE2_BACK);
      return;
    case AUTO_S_CLONE2_BACK:
      if (drive_step() == R_BUSY) return;
      block_rows(cfg::N_SWEEP_ROWS);
      {
        int m, h;
        if (!pick_approach(C.jedi_node, true, &m, &h) || !nav_goto(m, h, C.blocked, 0)) { fail(E_NO_PATH); return; }
      }
      enter(AUTO_S_GOTO_JEDI);
      return;
    case AUTO_S_GOTO_JEDI:
      r = nav_step();
      if (r == R_FAIL) { fail(0); return; }
      if (r != R_DONE) return;
      drive_begin(cfg::JEDI_CREEP, cfg::V_CREEP, true, false);  // block centre over the Jedi junction
      enter(AUTO_S_PLACE_JEDI);
      return;
    case AUTO_S_PLACE_JEDI:
      switch (C.sub) {
        case 0:
          if (drive_step() == R_BUSY) return;
          servo_begin(cfg::ARM_GRIP, -1); C.sub = 1; return;
        case 1:
          if (servo_step() != R_DONE) return;
          servo_begin(-999, cfg::GRIP_OPEN); C.sub = 2; return;
        case 2:
          if (servo_step() != R_DONE) return;
          drive_begin(-cfg::JEDI_CREEP, cfg::V_CREEP, false, false); C.sub = 3; return;
        case 3:
          if (drive_step() == R_BUSY) return;
          servo_begin(cfg::ARM_STOW, -1); C.sub = 4; return;
        case 4:
          if (servo_step() != R_DONE) return;
          servo_begin(-999, cfg::GRIP_CLOSED); C.sub = 5; return;
        default:  // 5: parked at the Jedi approach junction (out of the y = 0.60 m line of fire); 6: fallback
          if (servo_step() != R_DONE) return;
          enter(AUTO_S_DONE);
          return;
      }
    default:
      return;
  }
}

uint8_t led_for_state(uint8_t s) {
  switch (s) {
    case AUTO_S_IDLE: return AUTO_LED_IDLE;
    case AUTO_S_LEAVE_START: return C.mode == 1 ? AUTO_LED_DRY : AUTO_LED_MAIN;
    case AUTO_S_DRY_EXPLORE: case AUTO_S_DRY_RETURN: case AUTO_S_DRY_HOME: return AUTO_LED_DRY;
    case AUTO_S_PIT_BACKOFF: case AUTO_S_PIT_WAIT: return AUTO_LED_WAIT;
    case AUTO_S_DONE: case AUTO_S_DRY_DONE: return AUTO_LED_DONE;
    case AUTO_S_ERROR: case AUTO_S_ABORTED: return AUTO_LED_ERROR;
    default: return AUTO_LED_MAIN;
  }
}

// inverse of pwm_to_speed: minimum-PWM compensation so that slow speeds still move the wheels
int16_t to_pwm(float v) {
  float a = fabsf(v);
  if (a < 0.5f) return 0;
  float p = cfg::PWM_MIN + a / cfg::VMAX * (255.0f - cfg::PWM_MIN);
  p = clampf(p, 0.0f, 255.0f);
  int16_t q = (int16_t)(p + 0.5f);
  return v < 0 ? (int16_t)-q : q;
}

// Per-wheel speed loop: feed-forward + PI on the encoder speed error relative to the model reference.
// Command 0 = brake (PWM 0, L298N fast brake) and a cleared integral; a direction change also clears it.
int16_t wheel_pwm(int w, float cmd) {
  if (fabsf(cmd) < 0.5f) { C.pi_int[w] = 0; C.pi_cmd_prev[w] = 0; C.pi_out[w] = 0; return 0; }
  if (cmd * C.pi_cmd_prev[w] < 0.0f) C.pi_int[w] = 0;
  C.pi_cmd_prev[w] = cmd;
  float ff = (float)to_pwm(cmd);
  if (!C.enc_ok) { C.pi_out[w] = 0; return (int16_t)ff; }
  float corr = cfg::SPD_KP * (C.v_ref_w[w] - C.v_enc_w[w]) + C.pi_int[w];
  float u = ff + corr;
  if (u > 255.0f || u < -255.0f) {   // anti-windup: do not let the integral grow into saturation
    float lim = u > 0 ? 255.0f : -255.0f;
    C.pi_int[w] = clampf(C.pi_int[w] - (u - lim), -cfg::SPD_I_MAX, cfg::SPD_I_MAX);
    u = lim;
  }
  // never reverse the wheel against the command: at worst coast the motor (PWM 0)
  if (cmd > 0 && u < 0) u = 0;
  if (cmd < 0 && u > 0) u = 0;
  int16_t q = (int16_t)(u >= 0 ? u + 0.5f : u - 0.5f);
  C.pi_out[w] = (int16_t)(q - (int16_t)ff);
  return q;
}

}  // namespace

// =============================================================================================
// C API
// =============================================================================================
extern "C" {

void auto_init(void) {
  memset(&C, 0, sizeof(C));
  C.map.full();
  C.map_valid = false;
  C.arm_tgt = cfg::ARM_STOW;
  C.arm_cur = (float)cfg::ARM_STOW;
  C.grip = cfg::GRIP_CLOSED;
  C.node = node_idx(cfg::START_I, cfg::START_J);
  C.heading = DIR_S;
  C.state = AUTO_S_IDLE;
  C.clone_a = -1;
  C.ca_node = C.cb_node = C.jedi_node = -1;
  C.ho_node = -1;
  C.gate_seen = -1;
}

void auto_set_map(const uint8_t *edges, int n) {
  if (!edges || n < AUTO_MAP_BYTES) return;
  Map m;
  m.load(edges, n);
  if (m.segment_count() == 0) return;  // blank EEPROM: keep the default full grid
  C.map = m;
  C.map_valid = true;
}

int auto_get_map(uint8_t *edges, int cap) {
  if (!edges || cap < AUTO_MAP_BYTES) return -1;
  memcpy(edges, C.map.e, AUTO_MAP_BYTES);
  return AUTO_MAP_BYTES;
}

void auto_step(const AutoInputs *in, AutoOutputs *out) {
  // ---- time ----
  if (!C.started) { C.started = true; C.t_prev = in->t_ms - 10; }
  C.t = in->t_ms;
  uint32_t dms = C.t - C.t_prev;
  if (dms < 1) dms = 1;
  if (dms > 50) dms = 50;
  C.dt = (float)dms * 0.001f;
  C.t_prev = C.t;

  // ---- sensing ----
  analyse_line(in->line);
  C.us = in->us_mm;
  odometry(in);

  // ---- start button (rising edge) ----
  bool press = in->button && !C.btn_prev;
  C.btn_prev = in->button;
  if (press) {
    switch (C.state) {
      case AUTO_S_IDLE: case AUTO_S_DONE: case AUTO_S_DRY_DONE: case AUTO_S_ERROR: case AUTO_S_ABORTED:
        start_run(in->start_mode ? 1 : 0);
        break;
      default:
        stop_wheels();
        C.prim = P_NONE;
        enter(AUTO_S_ABORTED);
        break;
    }
  }

  mission_step();

  // ---- actuators ----
  float da = cfg::ARM_RATE * C.dt;
  float diff = (float)C.arm_tgt - C.arm_cur;
  C.arm_cur += clampf(diff, -da, da);
  C.pwm_l = wheel_pwm(0, C.cmd_l);
  C.pwm_r = wheel_pwm(1, C.cmd_r);

  if (out) {
    out->pwm_l = C.pwm_l;
    out->pwm_r = C.pwm_r;
    out->arm_deg = (int16_t)(C.arm_cur >= 0 ? C.arm_cur + 0.5f : C.arm_cur - 0.5f);
    out->grip_mm = C.grip;
    out->led = led_for_state(C.state);
    out->state = C.state;
    out->node_i = (int16_t)node_i(C.node);
    out->node_j = (int16_t)node_j(C.node);
    out->heading = C.heading;
  }
}

const char *auto_state_name(uint8_t state) {
  return state < AUTO_S_COUNT ? kStateNames[state] : "?";
}

void auto_get_debug(AutoDebug *d) {
  if (!d) return;
  d->odo_mm = C.odo;
  d->yaw_deg = C.yaw * 57.29578f;
  d->node_fix_mm = C.node_fix;
  d->prim = C.prim;
  d->seg_phase = C.seg.phase;
  d->box_found = C.box_found;
  d->clone2_found = C.clone2_found;
  d->map_valid = C.map_valid;
  d->enc_used = C.enc_ok;
  d->pit_tries = C.pit_tries;
  d->err_code = C.err;
  d->clone_a_node = C.clone_a >= 0 ? (uint8_t)C.clone_a : 255;
  d->sticker_mask = (uint8_t)((C.clone_a >= 0 ? 1 : 0) | (C.clone_b_picked ? 2 : 0) | (C.gate_closed ? 4 : 0));
  d->clone_a_sticker = C.ca_node >= 0 ? (uint8_t)C.ca_node : 255;
  d->clone_b_sticker = C.cb_node >= 0 ? (uint8_t)C.cb_node : 255;
  d->jedi_node = C.jedi_node >= 0 ? (uint8_t)C.jedi_node : 255;
  d->v_ref_l = C.v_ref_w[0];
  d->v_ref_r = C.v_ref_w[1];
  d->v_enc_l = C.v_enc_w[0];
  d->v_enc_r = C.v_enc_w[1];
  d->pi_l = C.pi_out[0];
  d->pi_r = C.pi_out[1];
  d->spd_loop = C.enc_ok;
}

const char *auto_prim_name(uint8_t prim) { return prim < P_COUNT ? kPrimNames[prim] : "?"; }

int auto_get_path(uint8_t *nodes, int cap) {
  if (!nodes || cap <= 0 || !C.nav_on) return 0;
  int n = 0;
  for (int k = C.nav.k; k < C.nav.len && n < cap; ++k) nodes[n++] = C.nav.path[k];
  return n;
}

}  // extern "C"
