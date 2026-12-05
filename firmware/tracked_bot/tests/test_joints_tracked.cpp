// Host unit test of the TRACKED bot's gripper joint specs (src/joints_tracked.h) through servo_joint.h.
//   make -C firmware/tracked_bot test
#include <cmath>
#include <cstdio>
#include <initializer_list>

#include "../src/joints_tracked.h"
#include "../src/tracked_config.h"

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

// every joint value of the soft range maps strictly inside 500..2500 us with +-100 us of trim room
static void range_ok(const char* name, const ServoJointSpec& s) {
  ServoJoint j;
  for (float trim : {-100.0f, 100.0f}) {
    j.begin(&s, s.q_at_center, trim);
    for (float q = s.q_min; q <= s.q_max + 1e-3f; q += (s.q_max - s.q_min) / 50.0f) {
      uint16_t us = j.pulse(q);
      CHECK(us > s.us_min && us < s.us_max, "%s q %.1f trim %.0f -> %u us at the clamp", name, q, trim, us);
      CHECK(std::fabs(j.q_of_pulse(us) - q) < 0.15f, "%s q_of_pulse(pulse(%.2f)) = %.2f", name, q, j.q_of_pulse(us));
    }
  }
}

int main() {
  using namespace joints;
  // mechanism gains from the CAD: 16 T servo gear -> 24 T sector, 16 T pinion between two racks
  CHECK(std::fabs(ARM.servo_deg_per_q + 1.5f) < 1e-6f, "arm gain %.4f (expect -1.5)", ARM.servo_deg_per_q);
  CHECK(std::fabs(GRIP.servo_deg_per_q + 90.0f / (3.14159265f * 8.0f)) < 1e-5f, "grip gain %.4f", GRIP.servo_deg_per_q);
  range_ok("ARM", ARM);
  range_ok("GRIP", GRIP);
  // servo travel over the soft ranges stays inside the 180 deg of the MG90S / SG90
  float arm_travel = (ARM.q_max - ARM.q_min) * std::fabs(ARM.servo_deg_per_q);
  float grip_travel = (GRIP.q_max - GRIP.q_min) * std::fabs(GRIP.servo_deg_per_q);
  CHECK(arm_travel < 170.0f && grip_travel < 170.0f, "servo travel arm %.0f grip %.0f deg", arm_travel, grip_travel);
  // the core's presets and limits are the joint specs' soft limits
  CHECK(tcfg::ARM_MIN == ARM.q_min && tcfg::ARM_MAX == ARM.q_max, "arm limits core vs joint spec");
  CHECK(tcfg::GAP_MIN == GRIP.q_min && tcfg::GAP_MAX == GRIP.q_max, "gap limits core vs joint spec");
  for (float q : {tcfg::ARM_STOW, tcfg::ARM_GRIP, tcfg::ARM_CARRY})
    CHECK(q >= ARM.q_min && q <= ARM.q_max, "arm preset %.1f outside the soft range", q);
  for (float q : {tcfg::GAP_OPEN, tcfg::GAP_CLOSED, tcfg::GAP_HOME})
    CHECK(q >= GRIP.q_min && q <= GRIP.q_max, "gap preset %.1f outside the soft range", q);
  // directions: raising the arm turns the servo the other way (external mesh); opening the gripper too
  ServoJoint a, g;
  a.begin(&ARM, 0.0f);
  g.begin(&GRIP, 58.0f);
  CHECK(a.pulse(30.0f) < a.pulse(0.0f), "arm: + phi must lower the pulse (gear reverses)");
  CHECK(g.pulse(70.0f) < g.pulse(50.0f), "grip: wider gap must lower the pulse (rack_gain < 0)");
  // the gripper slew (80 mm/s) needs ~0.29 s from OPEN to CLOSED: the core waits GRIP_WAIT_MS before lifting
  float t_close = (tcfg::GAP_OPEN - tcfg::GAP_CLOSED) / GRIP.slew;
  CHECK(t_close * 1000.0f < tcfg::GRIP_WAIT_MS, "grip travel %.0f ms > GRIP_WAIT_MS", t_close * 1000.0f);
  std::printf("test_joints_tracked: %d checks, %d failures\n", checks, fails);
  return fails ? 1 : 0;
}
