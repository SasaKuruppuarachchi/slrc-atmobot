// joints_manual.h - MANUAL bot joint mechanisms (numbers from cad/manual_bot, see cad/README.md) for servo_joint.h.
#pragma once
#include "servo_joint.h"

namespace joints {
// Claw lift: MG996R horn bolted straight to the claw arm on the pivot axis (direct drive, + = up).
// Claw: MG996R with a PETG pinion (module 1, 20 T, pitch radius 10) between the two finger racks.
static const float CLAW_R_PINION = 10.0f;

// lift psi: -30 (below PICK -25) .. 35 (past CARRY 30); hard stops in the CAD at -33 / 38
static const ServoJointSpec LIFT = {-30.0f, 35.0f, 2.5f, 1.0f, 10.3f, 500, 2500,
                                    90.0f /* deg/s: the pilot's lift steps arrive as jumps, keep the claw smooth */};
// claw gap: 105 .. 155 (rack end stops at 103 / 157)
static const ServoJointSpec CLAW = {105.0f, 155.0f, 130.0f, rack_gain(CLAW_R_PINION), 10.3f, 500, 2500, 150.0f};
// feeder: SG90 driving the ball pusher directly, joint value = servo degrees (rest 20, push 110)
static const ServoJointSpec FEED = {10.0f, 120.0f, 90.0f, 1.0f, 10.0f, 500, 2500, 0.0f};
static const float FEED_REST = 20.0f, FEED_PUSH = 110.0f;
}  // namespace joints
