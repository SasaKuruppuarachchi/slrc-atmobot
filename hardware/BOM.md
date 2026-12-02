# Bill of materials

Rough street prices (Sri Lankan hobby-electronics shops / AliExpress, late 2026), 1 USD ~ 300 LKR.
Prices are estimates for budgeting only; clones are assumed where noted. Part choices follow docs/SPEC.md
and the wiring in `auto_bot_wiring.svg` / `manual_bot_wiring.svg`.

## AUTO bot

Parts as photographed on the 2016 robot (docs/img/build_2016: dsc_5632 front, dsc_5601 motor label, dsc_5551
underside, dsc_5552/5553 sides, dsc_5554 shield). Wiring: `auto_bot_wiring.svg`, pins: `PINOUT.md`.

| # | Group | Part | Qty | Unit USD | Unit LKR | Total USD | Total LKR | Note |
|---|---|---|---|---|---|---|---|---|
| 1 | Controller | Arduino Mega 2560 R3 (CH340 clone) | 1 | 15.00 | 4,500 | 15.00 | 4,500 | auto_bot.ino HAL |
| 2 | Controller | Custom "HyperMECH [Auto]" Mega shield PCB (2016): buzzer, reset button, LED, headers QTR / Sharp / servos / motors L-R / Bluetooth | 1 | 8.00 | 2,400 | 8.00 | 2,400 | local 1-layer PCB + headers; a Mega proto shield ~USD 4 works too |
| 3 | Sensor | 8-sensor reflectance array, QTR-8RC (8 x RC), shield header QTR | 1 | 10.00 | 3,000 | 10.00 | 3,000 | clone ~USD 5 |
| 4 | Sensor | HC-SR04 ultrasonic ranger (under the top deck) | 1 | 2.00 | 600 | 2.00 | 600 |  |
| 5 | Sensor | Sharp GP2Y0A41SK0F IR distance sensor 4-30 cm + JST cable | 1 | 6.00 | 1,800 | 6.00 | 1,800 | below the HC-SR04, A1 |
| 6 | Drive | L298N dual H-bridge module (red, heatsink) | 1 | 3.00 | 900 | 3.00 | 900 | replaces the TB6612FNG |
| 7 | Drive | GB37Y3530 37 mm DC12V 366 rpm gearmotor, hall encoder (6-wire) | 2 | 14.00 | 4,200 | 28.00 | 8,400 | ~30:1, 11 PPR |
| 8 | Drive | 37 mm motor L-bracket (blue anodised) + screws | 2 | 1.50 | 450 | 3.00 | 900 |  |
| 9 | Drive | Aluminium flange coupling 6 mm | 2 | 1.50 | 450 | 3.00 | 900 |  |
| 10 | Drive | Wheel ~66 mm (rubber tyre, aluminium hub) | 2 | 2.50 | 750 | 5.00 | 1,500 |  |
| 11 | Drive | Ball caster (rear corners) | 2 | 3.00 | 900 | 6.00 | 1,800 |  |
| 12 | Actuator | MG996R metal-gear servo (shoulder) | 1 | 5.00 | 1,500 | 5.00 | 1,500 | 6 V rail |
| 13 | Actuator | MG90S metal-gear micro servo (gripper) | 1 | 3.00 | 900 | 3.00 | 900 | 6 V rail |
| 14 | Power | 3S LiPo 11.1 V 2200 mAh 25C, XT60 | 1 | 20.00 | 6,000 | 20.00 | 6,000 |  |
| 15 | Power | LM2596 buck module (#1 5.0 V logic, #2 6.0 V servos) | 2 | 1.50 | 450 | 3.00 | 900 |  |
| 16 | Power | Rocker switch 10 A, inline blade fuse holder + 7.5 A fuse, XT60 pair | 1 | 2.50 | 750 | 2.50 | 750 |  |
| 17 | Power | Capacitors 1000 uF/10 V + 10 uF, resistors 20k + 10k + 330R + 1k + 2k | 1 | 0.70 | 210 | 0.70 | 210 |  |
| 18 | Comms | HC-05 Bluetooth module (shield header, Serial3) | 1 | 4.00 | 1,200 | 4.00 | 1,200 | optional: wireless log |
| 19 | UI | Start push button, mini toggle switch, 5 mm LED, active 5 V buzzer + NPN | 1 | 2.00 | 600 | 2.00 | 600 | buzzer/LED on the shield |
| 20 | Mech | Decks: carbon-fibre sheet 2 mm (2016 build) or 3 mm acrylic, laser cut (x2) | 1 | 6.00 | 1,800 | 6.00 | 1,800 | acrylic price; CF ~USD 25; cad/auto_bot |
| 21 | Mech | Brass standoffs, M3 screws/nuts | 1 | 4.00 | 1,200 | 4.00 | 1,200 |  |
| 22 | Mech | Parallel gripper + arm parts (carbon / acrylic / 3D print) | 1 | 5.00 | 1,500 | 5.00 | 1,500 |  |
| 23 | Wiring | Silicone wire 16/20/22 AWG, Dupont jumpers, headers, heat-shrink | 1 | 5.00 | 1,500 | 5.00 | 1,500 |  |
| | | **Total** | | | | **149.20** | **44,760** | |

## MANUAL bot

| # | Group | Part | Qty | Unit USD | Unit LKR | Total USD | Total LKR | Note |
|---|---|---|---|---|---|---|---|---|
| 1 | Controller | Arduino Mega 2560 R3 (CH340 clone) | 1 | 15.00 | 4,500 | 15.00 | 4,500 | manual_bot.ino HAL |
| 2 | Comms | HC-05 Bluetooth module (with breakout) | 1 | 4.00 | 1,200 | 4.00 | 1,200 |  |
| 3 | Drive | L298N dual H-bridge module | 2 | 3.00 | 900 | 6.00 | 1,800 |  |
| 4 | Drive | 25GA-370 12 V 300 rpm gearmotor | 4 | 6.00 | 1,800 | 24.00 | 7,200 |  |
| 5 | Drive | Wheel 85 mm x 35 mm + 6 mm hub coupler | 4 | 3.00 | 900 | 12.00 | 3,600 |  |
| 6 | Actuator | MG996R servo (claw lift + claw) | 2 | 5.00 | 1,500 | 10.00 | 3,000 |  |
| 7 | Actuator | SG90 micro servo (ball feeder) | 1 | 1.50 | 450 | 1.50 | 450 |  |
| 8 | Launcher | 130-size DC motor (flywheels) | 2 | 0.60 | 180 | 1.20 | 360 |  |
| 9 | Launcher | 50 mm rubber flywheel wheel | 2 | 1.50 | 450 | 3.00 | 900 |  |
| 10 | Launcher | IRF540N MOSFET (IRLZ44N recommended), SR560 Schottky, 220R, 10k | 1 | 1.00 | 300 | 1.00 | 300 |  |
| 11 | Launcher | 50 mm PVC barrel 150 mm + mounts | 1 | 1.50 | 450 | 1.50 | 450 |  |
| 12 | Power | 3S LiPo 11.1 V 2200 mAh 25C, XT60 | 1 | 20.00 | 6,000 | 20.00 | 6,000 |  |
| 13 | Power | 5 V 5 A buck module (XL4015 class) | 1 | 3.00 | 900 | 3.00 | 900 |  |
| 14 | Power | Rocker switch 15 A, inline blade fuse holder + 10 A fuse, XT60 pair | 1 | 2.50 | 750 | 2.50 | 750 |  |
| 15 | Power | Capacitor 1000 uF/10 V, resistors 33k + 10k + 1k + 2k | 1 | 0.50 | 150 | 0.50 | 150 |  |
| 16 | Mech | Acrylic decks 260 x 170 x 3 mm, laser cut (x2) | 1 | 8.00 | 2,400 | 8.00 | 2,400 | cad/manual_bot |
| 17 | Mech | Standoffs, motor brackets (x4), screws/nuts | 1 | 5.00 | 1,500 | 5.00 | 1,500 |  |
| 18 | Mech | Claw fingers + lift arm parts (acrylic / 3D print) | 1 | 5.00 | 1,500 | 5.00 | 1,500 |  |
| 19 | Wiring | Silicone wire 14/16/22 AWG, Dupont jumpers, headers, heat-shrink | 1 | 6.00 | 1,800 | 6.00 | 1,800 |  |
| | | **Total** | | | | **129.20** | **38,760** | |

## Shared / tools

| # | Group | Part | Qty | Unit USD | Unit LKR | Total USD | Total LKR | Note |
|---|---|---|---|---|---|---|---|---|
| 1 | Tools | LiPo balance charger (e.g. iMAX B6 clone) + LiPo safe bag | 1 | 25.00 | 7,500 | 25.00 | 7,500 | shared by both robots |
| 2 | Tools | Spare servos / fuses / LiPo connectors | 1 | 10.00 | 3,000 | 10.00 | 3,000 |  |
| | | **Total** | | | | **35.00** | **10,500** | |

**Grand total** ~ USD 313 (~ LKR 94,020); robots only ~ USD 278 (~ LKR 83,520).

Notes:

* The AUTO motors (GB37Y3530, 12 V 366 rpm) run from 3S (11.1 V) through the L298N (2 A per channel, ~2 V drop).
  The firmware assumes 366 rpm x pi x 66 mm at 11.1 V ~ 1.15 m/s wheel surface speed at PWM 255 (`cfg::VMAX`) with a
  dead band up to PWM 12 (`cfg::PWM_MIN`). With the L298N drop the real top speed may be nearer 0.95-1.0 m/s -
  measure both on the robot (the mission speeds are in mm/s and stay correct once VMAX/PWM_MIN are right).
* The MANUAL L298N modules drop ~2 V; with 3S (11.1 V) the 12 V 300 rpm 25GA-370 motors see ~9 V. The mixing
  assumes 0.55 m/s wheel surface speed at PWM 255 (124 rpm at 85 mm) - calibrate that constant on the real robot.
* IRF540N is what the 2016 robot used; an IRLZ44N (logic level) is a better drop-in for a 5 V gate drive.

## Power review notes (2026-12, independent review)

* **Servo stall budget.** AUTO (2016 build): the servos already have their own LM2596 at 6 V, so a servo stall can no longer
  brown out the Mega. MG996R (~2.5 A stall at 6 V) + MG90S (~0.7 A) ≈ 3.2 A peak is still above what an LM2596 "3 A" module
  delivers continuously (~2 A); short peaks are fine, a held stall makes the 6 V rail sag. Upgrade if that shows up: a
  6 V / 5 A UBEC or XL4015 module (≈ 1 500 LKR, ≈ 5 USD). MANUAL: 2 × MG996R + SG90 ≈ 5.7 A peak on an XL4015 "5 A" module;
  a dedicated 6 V / 5 A UBEC for its servos (shared ground, Mega on its own buck) is recommended.
* The firmware no longer commands the grippers into a stall: AUTO `GRIP_CLOSED` = 117 mm, MANUAL claw `C 116` (3–4 mm past
  contact on the 120 mm box).
* AUTO encoders: the HAL rescales ISR counts to the core's 360 ticks/rev (`ENC_TICKS_PER_WHEEL_REV`, placeholder 330 =
  11 PPR hall encoder x ~30:1 gearbox counting rising edges of channel A). Measure it on the real robot (`r` command).
* AUTO fuse: 7.5 A blade fuse - two GB37Y3530 stall at ~2-3 A each through the L298N (which limits to ~2 A/channel), plus
  ~3 A of servo peaks via the 6 V buck.
