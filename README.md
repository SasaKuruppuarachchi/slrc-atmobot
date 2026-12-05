# SLRC 2016 "Avengers": the winning university-category run, rebuilt

In November 2016 our two robots (team **HyperMECH**: the autonomous **ATMoBOT** and a manual bot) won the university category of the **Sri Lanka Robotics Challenge**
(SLRC 2016, theme *"Avengers"*, run by the University of Moratuwa E-Club). All the original CAD, wiring and
code were lost. This repository rebuilds both robots from the 152-second video of that run.

* **CAD**: both robots and every arena prop, modelled parametrically in SolidCraft, exported as STEP, STL and GLB.
* **Wiring diagrams**, pin tables and a bill of materials, generated from the same pin constants the firmware uses.
* **Arduino Mega firmware** for both robots. Each is split into a hardware-independent C++ *core* and a thin
  Arduino *HAL*.
* **The task**: a reconstruction of the arena and rules from the video, plus an **NVIDIA Isaac Sim 6** world in
  which the *same firmware cores* drive physically simulated robots (software-in-the-loop).
* The **manual bot can now be driven by ground truth (GT)**. A pilot program sends the robot's own Bluetooth
  protocol (the one the 2016 phone app used), computed from ground-truth poses: from physics in simulation,
  or from an overhead camera or motion capture on a real field.

▶ **Demo video:** [`media/demo.mp4`](media/demo.mp4) (H.264, 1600×720). It shows the grid search mapping the clone
stickers and the Jedi zone, clone A set down beside the grid, the sonar-checked gate push, the pit, clone B to the
Jedi zone and the shot. Nothing covers the 3-D view: a left sidebar shows ATMoBOT's live measurements (QTR-8 and the
pattern the firmware sees, line position, sonar with its decision thresholds, wheel PWM and encoders, odometry, arm
and gripper, marks in its map), and the right column shows a chase camera and a top-down map with the firmware's
planned path.

![auto bot](docs/img/cad_auto_bot_iso.png) ![manual bot](docs/img/cad_manual_bot_iso.png)

The CAD and parts list follow the **2016 build photos** of the auto bot (October 2016,
from the [ATMoBot build post](https://sasakuruppuarachchi.github.io/projects:%20other/projects:%20robotic/2017/10/27/atmobot-arduino-based-line-follower-for-slrc-2017.html)).
A selection is in [`docs/img/build_2016/`](docs/img/build_2016/).

| | | |
|---|---|---|
| ![front](docs/img/build_2016/dsc_5632.jpg) | ![arm](docs/img/build_2016/dsc_5582.jpg) | ![underside](docs/img/build_2016/dsc_5551.jpg) |
| HC-SR04 over a Sharp IR, reflectance array, gear-sector arm drive | parallel-bar arm and gripper, custom shield | 37 mm gearmotors, 3S LiPo, two LM2596 bucks, rear casters |

## The task (details in [docs/TASK.md](docs/TASK.md))

Two interdependent robots work on an 8 × 10 line grid with a 300 mm pitch, where some lines are missing.

0. **Dry run (grid search).** ATMoBOT maps the grid. The judges' **clone stickers** and the **Jedi zone** are
   already on the floor, so the map also says where the blocks will stand. The gate is open.
1. The judges put two **clone blocks** on the stickers (positions of their choosing) and close the **gate**.
2. **ATMoBOT** (red start) drives to clone A's sticker, places it under its gripper with the sonar, grips it and
   sets it down **beside the grid** in front of MANUAL (yellow start), which climbed a **ramp** into its lane.
3. **ATMoBOT** pushes the **gate** open (it swivels on a pole at the grid edge) and checks with the sonar that
   it is open. *Only the auto bot may push the gate.*
4. **MANUAL** leaves through the gate and drops clone A **into a pit**. The filled pit is ATMoBOT's **only way**
   into the other half of the grid.
5. **ATMoBOT** carries **clone B**, which stands in front of the target's hole, to the **Jedi zone**.
6. **MANUAL** shoots a ping-pong ball north from the yellow square off the board's south-east corner into the
   target's south-facing hole.

## Repository map

| Path | What's inside |
|---|---|
| [`docs/TASK.md`](docs/TASK.md) | Task reconstruction with a second-by-second timeline of the 2016 video |
| [`docs/SPEC.md`](docs/SPEC.md) | Engineering contract: robot geometry, frames, presets, firmware core C API |
| [`sim/arena_spec.py`](sim/arena_spec.py) | Arena as code. The single source of truth for geometry, missing lines and the QTR floor model. |
| [`cad/`](cad/README.md) | SolidCraft native designs, STEP and per-link STL (robot frame, home pose), manifests, verify script |
| [`hardware/`](hardware/) | Wiring SVGs ([auto](hardware/auto_bot_wiring.svg), [manual](hardware/manual_bot_wiring.svg)), `PINOUT.md`, `BOM.md` and the generator |
| [`firmware/`](firmware/README.md) | `auto_bot/` and `manual_bot/` Arduino sketches, plus `src/` cores, CMake and Makefile |
| [`sim/sil2d/`](sim/sil2d/) | Fast 2-D SIL harness. Dry run plus all 12 box positions in seconds. |
| [`sim/`](sim/) | Isaac Sim world (`scene.py`), sensor and actuator models (`runtime.py`), ctypes bridge (`cores.py`), GT pilot (`gt_pilot.py`), mission runner and HUD |
| [`media/`](media/) | Demo video |
| [`cad/tracked_bot/`](cad/tracked_bot/README.md), [`firmware/tracked_bot/`](firmware/tracked_bot/README.md), [`sim/tracked/`](sim/tracked/README.md), [`hardware/BOM_tracked_bot.md`](hardware/BOM_tracked_bot.md) | A separate 2016 robot: the rough-terrain mini tracked robot (see below) |

## The robots

| | Auto bot (ATMoBOT) | Manual bot |
|---|---|---|
| Drive | 2WD differential, 2 × GB37Y3530 12 V 366 rpm encoder gearmotors, L298N, two rear ball casters plus front PTFE skid | 4WD skid steer, Ø85 wheels |
| Brain | Arduino Mega 2560 + custom "HyperMECH [Auto]" shield, 3S LiPo + 2 × LM2596 | Arduino Mega 2560, 2 × L298N, HC-05 Bluetooth |
| Sensors | 8-sensor reflectance array (down), HC-SR04 plus Sharp GP2Y0A41SK0F (forward), wheel encoders | Overhead-camera or mocap ground truth, optional |
| Effectors | Parallel-bar arm (MG996R) with a level two-finger gripper (MG90S) | Parallel-bar claw (2 × MG996R), flywheel ball launcher with servo feeder |
| Control | Fully autonomous: DFS mapping that also records the clone stickers and the Jedi patch, turn-aware shortest-path planning, PD line following, per-wheel encoder speed PI, sonar-guided gripping, handover beside the grid, sonar-verified gate push, clone B to the Jedi zone | Phone or gamepad over Bluetooth, **or the GT pilot**, using the same ASCII protocol |

## Also rebuilt: the rough-terrain mini tracked robot (2016)

A separate, small autonomous robot from 2016 (not part of the SLRC run): a clear-perspex tracked chassis with an
Arduino Mega. It was rebuilt as a buildable design with the same tooling as the two SLRC robots, to the robot as it
was built in 2016: Pololu silicone tracks, two encoder gearmotors coaxial with the drive sprockets (one at the
front, one at the back), driver and battery between them, the Arduino Mega on standoffs on the deck right above them, and a servo front gripper. A printed rear anti-tip tail lets it climb the 20 and 26 mm bumps of the course.

![tracked bot](docs/img/cad_tracked_bot_front.png)

| | Tracked bot |
|---|---|
| Size, mass | 206 x 128 x 130 mm (gripper level, with the rear anti-tip tail), 0.65 kg (estimate; 0.70 kg with the 50 g design payload), CoM 49 mm above the ground, tips forward past 32.7 deg (worst pose), 19.5 mm approach height, 11-13 mm ground clearance; climbs 20 and 26 mm half-round bumps in the PhysX run (the tail catches it at 24 deg nose-up) |
| Chassis | 9 laser-cut 4 mm clear acrylic plates (drawn frosted) with tab-and-slot + M3 T-slot joints ([DXFs](cad/tracked_bot/fab/)), 14 PETG parts (incl. the 2 tail arms) |
| Drive | Pololu 30T Track Set (#3035), 85 mm sprocket centres, no tensioner; 2 x N20 100:1 encoder gearmotors (Olimex MG-12V-1:100-DE) coaxial with the drive sprockets, left track driven at the rear, right at the front; idlers on Pololu shoulder bolts |
| Gripper | arm on the front of the tall side panels: MG90S through a 16:24 gear pair, SG90 rack-and-pinion parallel fingers (gap 44-72 mm), hard stops, grips a 50 mm cube on the ground with the arm level |
| Brain, sensors | Arduino Mega 2560 (on the deck, USB and jack at the rear), TB6612FNG, HC-SR04 on a mast, MPU-6050, HC-05, 3S LiPo + 2 x LM2596 (5 V logic, 6 V servos) |
| Firmware | hardware-independent core + HAL: per-track quadrature speed PI, IMU heading hold, sonar scan-and-turn, stall / no-progress / tilt recovery, battery cut-off, gripper joints and presets via ATMoBOT's `servo_joint.h`, serial + Bluetooth protocol ([firmware/tracked_bot](firmware/tracked_bot/README.md)); 23 host unit tests + a joint-spec test |
| Simulation | Isaac Sim 6 / PhysX with colliders on every plate, track module, gripper part and terrain object, loose stones dynamic, every frame checked for interpenetration ([`media/tracked_demo.mp4`](media/tracked_demo.mp4), raw [`media/tracked_isaac.mp4`](media/tracked_isaac.mp4)); CPU terrain SIL for quick numbers ([sim/tracked](sim/tracked/README.md)) |
| Docs | [CAD and assembly](cad/tracked_bot/README.md), [fabrication](cad/tracked_bot/fab/README.md), [BOM](hardware/BOM_tracked_bot.md), [wiring](hardware/tracked_bot_wiring.svg), [pins](hardware/PINOUT_tracked_bot.md) |

## Software architecture

```
           ┌──────────── firmware/*/src/*_core.cpp (plain C++11, no Arduino headers) ────────────┐
           │  auto: line PD · wheel speed PI · junctions · DFS map · planner · mission states     │
           │  manual: Bluetooth ASCII protocol · skid-steer mixing · watchdog · launcher feeder   │
           └───────────────┬──────────────────────────────┬──────────────────────────────┬───────┘
                Arduino HAL (*.ino)                2-D SIL (sim/sil2d)            Isaac Sim SIL (sim/)
          QTR RC timing, HC-SR04, servos,       DC-motor plant + floor map,     PhysX articulations, raycast sonar,
          motor drivers, EEPROM, HC-05            all box positions in ~1 s      QTR from the floor map, real grasping,
                                                                                ramp/pit/gate/ball physics, GT pilot
```

The ground-truth pilot ([`sim/gt_pilot.py`](sim/gt_pilot.py)) is a sequence of small behaviours:
turn-then-drive `goto`, a Stanley line tracker for precise lateral and heading alignment, verify-and-retry
approaches, and iterative ballistic aiming. It only ever emits protocol lines such as `D <v_mm_s> <w_mrad_s>`,
`L <deg>`, `C <mm>`, `F <pwm>` and `S`. The manual bot's firmware core turns those lines into motor commands
exactly as it would on the robot.

## Quick start

```bash
# firmware: host libraries, unit tests, 2-D SIL (dry run + 12 box positions)
make -C firmware test
# Arduino build (needs arduino-cli with arduino:avr and Servo)
make -C firmware arduino

# Isaac Sim 6.0 full mission (headless). Add --gui to watch, --record to film it.
~/isaacsim/python.sh sim/run_mission.py                       # judges' random clone positions (--seed N)
~/isaacsim/python.sh sim/run_mission.py --seed 2016 --record media/demo_master.webm
~/isaacsim/python.sh sim/make_demo.py media/demo_master.webm sim/out/mission_log.json media/demo.mp4   # needs gst-launch-1.0 + openh264
```

## Results (Isaac Sim 6.0, judges' random draw `--seed 2016`: clone A on (3,8), clone B on (7,3), final code)

| Check | Result |
|---|---|
| Grid search (DFS, physics) | `DRY_DONE` at 227 s. The map matches the arena and holds exactly the two stickers (3,8), (7,3) and the Jedi zone (5,3). |
| Clone A | ATMoBOT drives straight to its sticker, squares up, places it under the gripper with the sonar and grips it; sets it down beside the grid at (0,7), 98 mm outside the board |
| Pickup | MANUAL picks clone A up beside the grid: 0.3 mm / 0.2° grip error, first try; ATMoBOT's sonar sees it gone |
| Gate | Sonar sees the closed panel, **ATMoBOT pushes it open**, reverses onto (0,4) and the sonar confirms it has gone. Manual-bot fouls: **0** |
| Pit | MANUAL goes through the gate and places clone A to 1.1 mm / 0.4°. ATMoBOT sees the box-top cross, re-anchors and crosses. |
| Clone B | Same sonar grab from (6,3); carried to the **Jedi zone** (5,3) |
| Shot | 6.0 m/s due north up column 7 from the south-east yellow square. **Ball in on the first shot.** |
| Main run | **118.1 s** of simulated time, wheels as torque-limited DC motors (right motor 5 % weaker) under the per-wheel speed PI. Peak Bluetooth load 341 B/s against a 960 B/s budget. |
| 2-D SIL | 76/76: 31 nominal (grid search on the plain grid; grid search + main run for all 12 clone A and all 4 clone B positions) and 45 in nine robustness variants (no encoders, wheel mismatch, a 15 % weaker motor, a dragging wheel, 40 % more mass, motor dead band, noise, fused sonar+Sharp); worst grab error 4.1 mm closed loop |
| Arduino | auto_bot 36.5 KB flash / 4.2 KB RAM; manual_bot 10.8 KB / 0.7 KB (Mega 2560) |

## What the simulation taught the hardware

Running the real firmware against physics caught problems that the 2-D SIL could not:

* **The auto bot nosed over** when the arm was out and caught the pit edge. Fix: battery at the rear and a PTFE
  front skid that sits 3 mm clear of the floor.
* **The Ø15 ball caster and the skid dropped into the gap** between the box and the pit wall. Fix: a 1″ caster and
  a tighter pit (130 mm for the 120 mm box). The GT pilot places the box to ±2.5 mm and ±1.5°.
* **The rules recovered later changed the task.** Clone blocks sit on sticker junctions, the gate swivels about a
  centre pole on the grid edge, AUTO passes clone A over it and then pushes it open, and clone B goes to the
  Jedi zone. The firmware gained the matching states, and it bridges a picked sticker junction on odometry,
  because the sticker breaks the lines.
* **Robots collided at the pit.** The auto bot probed while the manual bot was still lowering the box, its wheels
  slipped, and odometry drifted. Fixes:
  * The auto bot only probes when its sonar sees nothing within 300 mm, and aborts on any echo under 150 mm.
  * It declares the pit filled only when it **sees** the white cross on the box top, and re-anchors odometry on
    that cross.
  * The pilot never starts its final pit approach while the auto bot is mid-probe.
* **The box/pit gap is longer than the line-lost threshold.** The 10 mm dark gap tripped the normal 8 mm
  line-lost test. The pit probe now has its own 25 mm threshold.
* **A grip point 10 mm sideways.** After the turn onto the approach line ATMoBOT is yawed up to 2.7° (the turn
  stops when the line is within 4 mm of the array centre), which puts the grip point 248 mm ahead 12 mm
  sideways. It now squares up on the line before the sonar measurement: worst grab error 4.4 mm over the
  2-D variants (was 10.6 mm), except with a dragging wheel: 10.8 mm, still a successful grab.
* **Wheels slip while shoving the latched gate**, so reversing back onto (0,4) on odometry alone left the robot
  74 mm short and it never recognised the filled pit. It now re-anchors on (0,4)'s crossing band.
* **Open-loop motors are not enough.** With the wheels modelled as DC gearmotors (stall torque, back-EMF,
  gearbox friction) instead of ideal speed sources, the feed-forward alone crawls at ~19 mm/s against the gate
  latch, and a 15 % weaker motor or a 1 N dragging wheel makes ATMoBOT lose the line on the start stub. The
  firmware now runs a per-wheel PI on the hall encoders on top of the feed-forward
  ([firmware/README.md](firmware/README.md), speed loop). Isaac runs with the right motor 5 % weaker.
* **The PhysX TGS solver made 4-wheel skid-steer turns drift** by about 10 cm per half turn. The PGS solver gives
  2 mm per full turn ([`sim/test_turn.py`](sim/test_turn.py)).

An independent review agent then audited the firmware, wiring and sim integration. These fixes came out of it:

* encoder rescaling in the HAL for the BOM gearmotors
* the wall creep only trusts sonar readings above the HC-SR04's 20 mm minimum
* grippers close just past contact instead of stalling the servos
* a servo UBEC added to the BOM
* the pilot's pit-wait check now runs on every step of the approach
* a model of the HC-05 link bandwidth
* the protocol parser rejects overlong numbers

## Credits

* Original 2016 robots and run: team **HyperMECH** (University category winners, SLRC 2016).
* 2026 rebuild (CAD, firmware, wiring, Isaac Sim SIL, demo) was produced with Claude Code and its subagents,
  driven by the team.
* Sources for the task: UoC and UoM news posts on SLRC 2016 (see [docs/TASK.md](docs/TASK.md)).

License: MIT (see [LICENSE](LICENSE)).
