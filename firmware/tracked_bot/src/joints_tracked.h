// joints_tracked.h - TRACKED bot front-gripper mechanisms (numbers from cad/tools/tracked_geom.py, checked by
// cad/tools/verify_tracked.py) for servo_joint.h (byte-identical copy of firmware/auto_bot/src/servo_joint.h).
#pragma once
#include "servo_joint.h"

namespace joints {
// Shoulder: MG90S outside the right wall with a PETG spur gear (module 1, 16 T, pitch radius 8) driving the 24 T
// sector (pitch radius 12) on the arm hub: external mesh, the arm turns 2/3 of the servo angle.
static const float SHOULDER_R_SERVO = 8.0f, SHOULDER_R_ARM = 12.0f;
// Gripper: SG90 in the head with a PETG pinion (module 1, 16 T, pitch radius 8) between the two finger racks.
static const float GRIP_R_PINION = 8.0f;

// arm phi (deg, 0 = level, + up): soft -8 .. 40 (CAD hard stops -12 / +44: grub pin in the left wall's arc slot).
// Centre 16 deg: assemble the servo gear with the servo at 1500 us and the arm at +16 deg (bench 'a 16').
// Servo travel over the soft range: 48 x 1.5 = 72 deg.
static const ServoJointSpec ARM = {-8.0f, 40.0f, 16.0f, gear_gain(SHOULDER_R_SERVO, SHOULDER_R_ARM), 10.3f,
                                   500, 2500, 0.0f /* the core slews the arm (tcfg::ARM_RATE) */};
// gripper pad gap (mm): soft 44 .. 72 (hard 41: carriages on the head walls; 74: rack lugs at the groove ends),
// centre 58 = the CAD build pose. Servo travel over the soft range: 28 x 3.58 = 100 deg. SG90 ~10.0 us/deg.
static const ServoJointSpec GRIP = {44.0f, 72.0f, 58.0f, rack_gain(GRIP_R_PINION), 10.0f, 500, 2500,
                                    80.0f /* mm/s: ~0.3 s OPEN -> CLOSED, soft contact on the payload */};
}  // namespace joints
