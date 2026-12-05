// Host unit test of servo_joint.h and both robots' joint specs.   make -C firmware test_joints
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "../auto_bot/src/auto_config.h"
#include "../auto_bot/src/joints_auto.h"
namespace manualj {
#include "../manual_bot/src/joints_manual.h"
}

static int fails = 0, checks = 0;
#define CHECK(c, ...)                                   \
  do {                                                  \
    ++checks;                                           \
    if (!(c)) {                                         \
      ++fails;                                          \
      std::printf("FAIL %s:%d  ", __FILE__, __LINE__);  \
      std::printf(__VA_ARGS__);                         \
      std::printf("\n");                                \
    }                                                   \
  } while (0)

static std::string slurp(const char* p) {
  std::ifstream f(p);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

// every joint value in the soft range must map to a pulse strictly inside the allowed range, with room for a
// +-TRIM_ROOM us calibration trim (otherwise the clamp would silently flatten the end of the range)
static void range_ok(const char* name, const ServoJointSpec& s) {
  const float TRIM_ROOM = 100.0f;
  ServoJoint j;
  j.begin(&s, s.q_at_center);
  for (float t : {-TRIM_ROOM, TRIM_ROOM}) {
    j.trim_us = t;
    for (float q : {s.q_min, s.q_max}) {
      float us = 1500.0f + t + (q - s.q_at_center) * s.servo_deg_per_q * s.us_per_servo_deg;
      CHECK(us > s.us_min && us < s.us_max, "%s q=%.1f trim=%.0f -> %.0f us outside %u..%u", name, q, t, us, s.us_min,
            s.us_max);
    }
  }
  // servo travel used must stay below the ~180 deg a standard servo turns
  float travel = std::fabs((s.q_max - s.q_min) * s.servo_deg_per_q);
  CHECK(travel <= 170.0f, "%s uses %.0f deg of servo travel", name, travel);
}

int main() {
  // 1. both sketches carry the same servo_joint.h
  CHECK(slurp("auto_bot/src/servo_joint.h") == slurp("manual_bot/src/servo_joint.h"),
        "auto_bot/src/servo_joint.h and manual_bot/src/servo_joint.h differ (copy one over the other)");

  // 2. mechanism gains
  CHECK(std::fabs(gear_gain(12, 18) + 1.5f) < 1e-6f, "gear_gain(12,18) = %f", gear_gain(12, 18));
  // rack: 1 mm of gap = 0.5 mm per finger = 0.5/r rad of pinion
  CHECK(std::fabs(rack_gain(8) - (-0.5f / 8 * 180 / 3.14159265f)) < 1e-4f, "rack_gain(8) = %f", rack_gain(8));

  // 3. pulse maths: centre, inverse, clamp, trim
  ServoJoint arm;
  arm.begin(&joints::ARM, cfg::ARM_STOW);
  CHECK(arm.pulse(joints::ARM.q_at_center) == 1500, "centre pulse %u", arm.pulse(joints::ARM.q_at_center));
  for (float q : {-8.0f, 0.0f, 60.0f, 90.0f})
    CHECK(std::fabs(arm.q_of_pulse(arm.pulse(q)) - q) < 0.15f, "inverse at %.0f", q);
  CHECK(arm.pulse(-50) == arm.pulse(joints::ARM.q_min), "soft limit low");
  CHECK(arm.pulse(200) == arm.pulse(joints::ARM.q_max), "soft limit high");
  // gear pair reverses: raising the arm turns the servo the other way, 1.5x as far
  float d_us = (float)arm.pulse(60) - (float)arm.pulse(0);
  CHECK(std::fabs(d_us - (-60 * 1.5f * 10.3f)) < 1.0f, "arm 0->60 deg = %.0f us", d_us);
  arm.trim_us = 40;
  CHECK(arm.pulse(joints::ARM.q_at_center) == 1540, "trim");

  // 4. slew limit (gripper 120 mm/s): OPEN -> CLOSED in 0.2 s at 100 Hz
  ServoJoint g;
  g.begin(&joints::GRIP, cfg::GRIP_OPEN);
  int steps = 0;
  while (!g.reached(cfg::GRIP_CLOSED, 0.01f) && steps < 1000) {
    g.update(cfg::GRIP_CLOSED, 0.01f);
    ++steps;
  }
  float expect = (cfg::GRIP_OPEN - cfg::GRIP_CLOSED) / joints::GRIP.slew / 0.01f;
  CHECK(std::abs(steps - (int)std::ceil(expect)) <= 1, "gripper slew: %d steps, expected %.1f", steps, expect);
  CHECK(steps * 10 <= (int)cfg::GRIP_WAIT_MS, "gripper travel %d ms > the core's GRIP_WAIT_MS", steps * 10);
  // closing the gripper must increase... the pinion angle sign: smaller gap -> pulse goes up (rack_gain < 0)
  CHECK(g.pulse(cfg::GRIP_CLOSED) > g.pulse(cfg::GRIP_OPEN), "gripper direction");

  // 5. every preset the cores / pilot use is inside the joint ranges, ranges fit the servos with trim room
  for (float q : {(float)cfg::ARM_GRIP, (float)cfg::ARM_CARRY, (float)cfg::ARM_STOW})
    CHECK(q >= joints::ARM.q_min && q <= joints::ARM.q_max, "ARM preset %.0f outside the joint", q);
  for (float q : {(float)cfg::GRIP_OPEN, (float)cfg::GRIP_CLOSED})
    CHECK(q >= joints::GRIP.q_min && q <= joints::GRIP.q_max, "GRIP preset %.0f outside the joint", q);
  // MANUAL pilot presets (sim/gt_pilot.py): lift PICK -25, CARRY 30, RELEASE -12; claw OPEN 150, CLOSED 116
  for (float q : {-25.0f, 30.0f, -12.0f})
    CHECK(q >= manualj::joints::LIFT.q_min && q <= manualj::joints::LIFT.q_max, "LIFT preset %.0f", q);
  for (float q : {150.0f, 116.0f})
    CHECK(q >= manualj::joints::CLAW.q_min && q <= manualj::joints::CLAW.q_max, "CLAW preset %.0f", q);
  range_ok("ARM", joints::ARM);
  range_ok("GRIP", joints::GRIP);
  range_ok("LIFT", manualj::joints::LIFT);
  range_ok("CLAW", manualj::joints::CLAW);
  range_ok("FEED", manualj::joints::FEED);

  std::printf("%s: %d/%d checks passed\n", fails ? "FAILED" : "ok", checks - fails, checks);
  return fails ? 1 : 0;
}
