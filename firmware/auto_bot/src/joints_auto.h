// joints_auto.h - ATMoBOT joint mechanisms (numbers from cad/auto_bot, see cad/README.md) for servo_joint.h.
#pragma once
#include "servo_joint.h"

namespace joints {
// Shoulder: MG996R with a PETG spur gear (module 1, 24 T, pitch radius 12) driving the arm's gear sector
// (36 T equivalent, pitch radius 18) on the pivot shaft: external mesh, arm turns 2/3 of the servo angle.
static const float SHOULDER_R_SERVO = 12.0f, SHOULDER_R_ARM = 18.0f;
// Gripper: MG90S with a PETG pinion (module 1, 16 T, pitch radius 8) between the two finger racks.
static const float GRIP_R_PINION = 8.0f;

// arm phi: -12 (below ARM_GRIP -8) .. 95 (past ARM_STOW 90); the hard stops in the CAD are at -15 and 98
static const ServoJointSpec ARM = {-12.0f, 95.0f, 41.5f, gear_gain(SHOULDER_R_SERVO, SHOULDER_R_ARM), 10.3f,
                                   500, 2500, 0.0f /* the core already slews the arm (cfg::ARM_RATE) */};
// gripper gap: 105 (fingers 7.5 mm past contact on the 120 mm block) .. 150 (rack end stops at 104 / 152)
static const ServoJointSpec GRIP = {105.0f, 150.0f, 127.5f, rack_gain(GRIP_R_PINION), 10.3f, 500, 2500,
                                    120.0f /* mm/s: softer grip, ~0.2 s for OPEN -> CLOSED */};
}  // namespace joints
