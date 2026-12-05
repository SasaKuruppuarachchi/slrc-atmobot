# TRACKED bot firmware (Arduino Mega 2560)

Same split as the SLRC robots: a **hardware-independent core** (`src/tracked_core.cpp`, plain C++11, no heap, no
Arduino headers) and a thin **HAL** (`tracked_bot.ino`). The core is compiled for the host and driven through
ctypes by the unit tests, the CPU terrain SIL and the Isaac Sim model (`sim/tracked/`), so what is tested is what
runs on the robot. 2026 redesign: Pololu 30T tracks, 2 x N20 encoder gearmotors (Olimex MG-12V-1:100-DE), TB6612FNG,
front gripper (MG90S shoulder + SG90 rack-and-pinion fingers).

```
firmware/tracked_bot/
  tracked_bot.ino          HAL: 4x quadrature encoders (4 external interrupts), TB6612FNG on Timer4 (3.9 kHz),
                           MG90S + SG90 on the Servo library (Timer5), HC-SR04 (pin-change interrupt, 25 Hz),
                           MPU-6050 (I2C, complementary filter), battery divider, button / LED / buzzer,
                           USB + HC-05 (Serial2), '#' bench commands + joint trims in EEPROM
  src/tracked_core.h/.cpp  behaviour, speed loops, odometry, gripper sequencing, protocol, telemetry
  src/tracked_config.h     every tuning constant (drive, behaviour, gripper poses, battery)
  src/joints_tracked.h     gripper mechanisms: gear / rack gains, soft limits, servo centres (numbers from the CAD)
  src/servo_joint.h        byte-identical copy of firmware/auto_bot/src/servo_joint.h (joint value -> pulse)
  tests/test_joints_tracked.cpp   joint-spec unit test (host)
  Makefile                 host library (../build/libtracked_core.so), tests, arduino-cli compile
```

## Core

| Layer | What it does |
|---|---|
| encoders | **2800 counts per sprocket turn** (`TICKS_PER_REV` = 7 PPR x 4 x 100:1) = **113.33 mm of track** (`MM_PER_REV`: 12 teeth x 9.44 mm pitch, an estimate from the 30-link loop: calibrate). Speed = counts over a 40 ms window |
| speed loop | per track: PWM = feed-forward (25-count dead band, linear to `VMAX` 500 mm/s at 255) + PI on the encoder speed (Kp 0.25 PWM per mm/s, Ki 2.2 PWM per mm, anti-windup 120 PWM, brake at 0). References slew at 900 mm/s^2 |
| odometry | x, y from the tracks; yaw from the IMU gyro when present, else from the tracks with an effective track width 1.55 x 110 mm (skid steer) |
| manual | `D v w`, `T l r` (closed loop), `P l r` (open-loop PWM) with a 500 ms watchdog; `A` auto, `M` manual, `X` stop, `S` status, `R ms` stream, `V mm/s` cruise, `K kp ki`, `C` encoder counts |
| gripper | `G <arm_deg> <gap_mm>` joint targets (clamped to arm -8..40 deg, gap 44..72 mm); `H n` presets: 0 STOW (arm +32), 1 READY (arm +3, gap 70), 2 GRAB (gap 47, then after 450 ms arm to CARRY +28), 3 RELEASE (arm +3, then open), 4 CARRY. The arm command slews at 90 deg/s in the core; the gap slews at 80 mm/s in the HAL's `ServoJoint`. Refused in AUTO: there the arm goes to CARRY when the gripper holds something (gap < 52), else STOW |
| autonomous | `CRUISE` at 220 mm/s with IMU heading hold, slowing from 550 mm to 250 mm; obstacle (3 close echoes) -> `SCAN_LEFT` (+60 deg) / `SCAN_RIGHT` (-60 deg), 200 ms averaged range each -> turn to the open side (> 600 mm) or about (180 deg) |
| rough terrain | 0.6 x speed beyond 14 deg pitch; sonar readings ignored while nose-down > 8 deg; `TILT_RECOVER` when pitch > 30 deg or roll > 28 deg for 300 ms (back off 120 mm, turn away); `TILT_FAULT` (motors off) beyond 50 deg until level for 1 s |
| stuck | stall (commanded >= 50 mm/s, measured < 20 % for 1.2 s) or **no progress** (tracks report >= 100 mm in 2 s but the sonar range changed < 40 mm) -> `BACKUP` 120 mm, turn +-75 deg (alternating); a turn that cannot finish in 5 s also backs out |
| battery | 3S through 20k/10k, filtered 0.8 s: < 10.8 V warns (70 % speed, chirp every 10 s); < 10.2 V for 3 s -> `LOW_BATT` (motors off, latched until the button or `X`); < 6 V = USB only, ignored |
| UI | button toggles the autonomous run; LED: idle heartbeat, manual solid, auto 2 Hz, faults 8 Hz; buzzer chirps on events |

States: 0 IDLE, 1 MANUAL, 2 CRUISE, 3 SCAN_LEFT, 4 SCAN_RIGHT, 5 TURN, 6 BACKUP, 7 TILT_RECOVER, 8 TILT_FAULT,
9 LOW_BATT. Telemetry line (`S` / `R 200`): `# CRUISE v=212,209 ref=220,220 pwm=121,118 rng=1240 pit=3.1 rol=-0.4
yaw=12.5 x=1830 y=-42 vb=11790 arm=32.0 gap=58.0`.

ABI (pinned by `static_assert`s): `TrackedInputs` 32 B (t_ms, enc_l, enc_r, range_mm, pitch, roll, yaw_rate,
vbat_mv u16, imu_ok, button), `TrackedOutputs` 16 B (pwm_l, pwm_r, state, mode, led, buzzer, v_ref_l, v_ref_r,
arm_ddeg = arm command in 0.1 deg, gap_dmm = gap command in 0.1 mm).

## Gripper joints (`src/joints_tracked.h`, ATMoBOT's `servo_joint.h`)

| Joint | Mechanism (CAD) | Gain | Soft / hard range | Servo centre (1500 us) |
|---|---|---|---|---|
| arm phi (deg) | MG90S, 16 T gear (r 8) -> 24 T sector (r 12), external mesh | `gear_gain(8, 12)` = -1.5 servo deg per arm deg, 10.3 us/deg | -8..40 / -12..44 (grub pin in the left wall's arc slot) | arm +16 deg |
| gap (mm) | SG90, 16 T pinion (r 8) between two racks | `rack_gain(8)` = -3.58 servo deg per mm, 10.0 us/deg | 44..72 / 41..74 (carriage on the head wall / rack lug at the groove end) | gap 58 |

`verify_tracked.py` checks these numbers against the CAD; `tests/test_joints_tracked.cpp` checks every soft-range
value maps inside 500..2500 us with +-100 us of trim room, the directions, the presets, and that the gripper closes
within `GRIP_WAIT_MS`.

## Bench commands (HAL, lines starting with `#`, IDLE only)

`#j` joint table (command, pulse, trim) - `#a <deg>` arm, `#g <mm>` gap (bench mode: the servos follow these) -
`#t a <us>` / `#t g <us>` trim = pulse offset at the joint's centre value - `#w` save the trims to EEPROM - `#x`
leave bench mode. Trim: `#a 0` -> adjust `#t a ..` until the arm is level; `#g 50` -> adjust `#t g ..` until the pads
are 50 mm apart (the design cube slides in without play); `#w`.

## Build, test, flash

```bash
make -C firmware/tracked_bot            # host library -> firmware/build/libtracked_core.so
make -C firmware/tracked_bot test       # servo_joint.h copy check + joint-spec test + 23 host unit tests
make -C firmware/tracked_bot arduino    # arduino-cli 1.6.0, arduino:avr 1.8.8 (Wire, Servo, EEPROM)
~/tools/arduino-cli/arduino-cli upload -p /dev/ttyACM0 --fqbn arduino:avr:mega firmware/tracked_bot
```

Results (2026-12-05): `cmp` with `firmware/auto_bot/src/servo_joint.h` identical; joint-spec test 422 checks, 0
failures; 23/23 unit tests pass (protocol, watchdog, mixing, quadrature sign, PI vs feed-forward under a 1.5 N drag
and a 15 % weaker motor, obstacle scan picks the open side, stall and no-progress back-offs, sonar gating nose-down,
tilt recover / fault / clear, battery latch, heading hold, gripper power-on pose, limits + slew, GRAB / RELEASE
sequences, AUTO stow / carry and refusal, servo_joint copy). Arduino: **32.2 KB flash (12 %), 2.3 KB RAM (27 %)**,
no warnings with `--warnings all`.

## Calibrate on the robot

1. `P 80 0` must drive the left track forward, `P 0 80` the right one; otherwise flip `MOTOR_*_INVERT`.
2. `C` after pushing the robot forward: both counts must increase; otherwise flip `ENC_*_INVERT`. Mark a sprocket,
   turn it once by hand: 2800 counts (`TICKS_PER_REV`). Drive 1 m with `T 150 150` and compare `C` with 24,706
   counts to correct `MM_PER_REV` (track pitch / tooth count estimate).
3. `P 255 255` on the floor, `S`: the measured `v` is `VMAX`; the lowest PWM that moves the tracks is `PWM_MIN`.
4. Turn 360 deg in place with `D 0 1500` while watching `yaw` with the IMU unplugged to measure `SKID_K`.
5. Keep the robot still for 1 s after power-on (gyro bias). Trim the gripper joints (bench commands above).
