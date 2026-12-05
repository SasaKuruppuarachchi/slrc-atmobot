# Engineering spec (single source of truth)

Arena geometry lives in [`sim/arena_spec.py`](../sim/arena_spec.py) (metres, world frame described there).
This file fixes the **robot geometry**, the **frames**, and the **firmware-core API** shared by
the CAD, the Arduino firmware and the Isaac Sim software-in-the-loop (SIL) simulation.

CAD units are **millimetres**; sim units are metres. Every robot frame: origin on the ground plane,
+X forward, +Y left, +Z up.

---

## 1. Auto bot ("AUTO") — 2WD differential-drive grid follower

2026 rebuild (cad/auto_bot/README.md): clear 4 mm perspex decks + PETG parts, 2 × N20 12 V encoder gearmotors coaxial on the axle, TB6612FNG driver, PETG gear/rack shoulder and gripper; deck thickness 4 mm, and the drive axle 20 mm further forward under the chassis than in 2016 (COM behind the axle: the robot frame keeps its origin on the axle, so the chassis numbers below are 20 mm smaller in x than before; the QTR-8RC stays at x = +85 and sits behind a PETG bumper). As built in 2016 (see the build photos in [`img/build_2016/`](img/build_2016/)): Arduino Mega 2560 under the custom
"HyperMECH [Auto]" shield (buzzer, reset, headers), 8-sensor reflectance array (down, QTR header), HC-SR04 ultrasonic
(forward) with a Sharp GP2Y0A41SK0F IR distance sensor (4–30 cm) right below it, L298N motor driver, 2 × GB37Y3530
37 mm 12 V 366 rpm encoder gearmotors on aluminium L-brackets, shoulder servo MG996R driving the arm through a gear
sector, gripper servo MG90S, 3S 2200 mAh LiPo (mounted at the rear, CoM ≈ 35 mm behind the axle) with two LM2596
bucks (5 V logic, 6 V servos), carbon-fibre-look decks.

Frame origin: midpoint between the two drive-wheel contact points.

| Item | Value (mm) |
|---|---|
| Drive wheels | Ø66 × 26 wide, axle at x=0, z=33, track (centre-centre) 150 |
| Lower deck (clear 4 mm cast acrylic) | 180 (x) × 130 (y) × 4, spans x = −100 … +80, bottom face z = 20 (top z = 24) |
| Upper deck | 180 × 130 × 4, bottom face z = 60 (36 mm between the decks: front sensor plate + 2 side walls tab-and-slot, 2 printed rear columns) |
| Rear ball casters | **two**, at x = −85, y = ±45 (Pololu #2692, ball on z = 0); modelled as **Ø25.4 (1″) balls**. The original metal casters looked smaller, but small balls snagged in the box/pit gap in simulation. |
| Front skid | Ø20 dome under the front bracket, lowest point x = +60, z = 2.5 (stops nose-over with the arm out; tipped onto it, the QTR faces still clear the floor by 1.4 mm and the bumper by 3.2 mm) |
| QTR-8RC | board 75 × 13 (x 75.5…88.5), 8 sensors at pitch 9.525 along y, sensor centres x = +85, sensor face z = 5 |
| Front bumper | PETG, front face x = +91, y = ±40, z = 5…20 (5…16 in front of the Sharp, y −48.5…−5.5); first contact with walls / the gate panel |
| HC-SR04 | front face at x = +85, centre z = 40, facing +X (transducers Ø16 at y = ±13) |
| Sharp GP2Y0A41SK0F | front face at x = +85, centre z = 23, y = −27.5 (under the right transducer; its 44.5 mm flange clears the HC-SR04 header), facing +X |
| Shoulder pivot | axis ‖ Y at x = +50, z = 85 (MG996R shaft at x = +20, z = 85) |
| Arm | length pivot → grip centre L = 180; angle φ = elevation from +X (deg) |
| Gripper | two parallel finger pads (80 long × 40 tall × 4) moving along ±Y; opening 0…140 (pad gap) |
| Mass | 2016: ≈ 0.85 kg; 2026 CAD estimate ≈ 1.08 kg (cad/auto_bot/manifest.json: mass and COM per link) |

Arm presets (φ, deg): `GRIP = −8` (grip centre at x≈228, z≈60 → centre of a 120 mm box on the floor),
`CARRY = 85` (with an 80 g block held at 60° the COM is 5 mm ahead of the axle and the robot rides on the skid; at 85° it stays on its casters), `DROP = 40` (releases a carried box beyond a 120 mm wall that is ≤ 25 mm ahead of the nose),
`STOW = 90`.
Gripper presets (pad gap): `OPEN = 140`, `CLOSED = 110` (squeezes a 120 mm box).

Ultrasonic stop distance for grabbing: box near face is 168 mm ahead of the axle when its centre is at the
grip centre ⇒ HC-SR04 (face x = 85) reads **83 mm** (± 10) when correctly placed for a grab.

Drive (buildable rebuild, 2 × N20 12 V 1:100, Olimex MG-12V-1:100-DE): max wheel speed 1.0 m/s (PWM 255; dead band up to PWM 20, then linear; ~125 ms time constant loaded; stall ~4.7 N per wheel). The 2016 GB37Y3530 drive: 1.15 m/s, dead band 12, 50 ms.
Per-wheel speed PI on the hall encoders on top of the inverse-model feed-forward (firmware/README.md, speed
loop). Line-follow cruise 0.20 m/s, turns in place at 0.12 m/s wheel speed.

## 2. Manual bot ("MANUAL") — 4WD skid steer

Arduino Mega 2560, HC-05 Bluetooth, 2 × L298N (left pair / right pair), 4 × 12 V 25GA-370 gearmotors
(300 rpm), lift servo MG996R, claw servo MG996R, launcher: 2 × 130-size flywheel motors driven by an IRF540N
MOSFET (2026 build: D4184 logic-level module + SR560 flyback diode) + feeder servo SG90, 3S LiPo 11.1 V + 5 V 5 A buck. Optional overhead-camera ground-truth (GT) pose via
the same Bluetooth link.

Frame origin: chassis centre on the ground.

| Item | Value (mm) |
|---|---|
| Wheels | Ø85 × 35, wheelbase (front–rear axle) 160, track 200, axles at z = 42.5 |
| Lower deck | 260 × 170 × 4 (clear perspex, 2026 rebuild; was 3), spans x = −130 … +130, bottom face z = 40 |
| Upper deck | 260 × 170 × 4 (was 3), bottom face z = 95 (front notch x ≥ 112 for the claw pivot) |
| Claw pivot (lift) | axis ‖ Y at x = +130, z = 100 |
| Claw arm | L = 120 to grip centre; angle ψ elevation from +X |
| Claw fingers | two parallel pads 70 long × 50 tall × 4 moving ±Y, home gap 150 (rack-and-pinion, end stops 103…157, firmware 105…155) |
| Launcher barrel | Ø50 tube, 150 long (bore Ø44 printed breech + Ø46 tube), axis in XZ plane, pitch 12° up, muzzle at x = +60, z = 180 |
| Mass | ≈ 1.9 kg (2026 CAD estimate 2.2 kg: cad/manual_bot/README.md) |

Claw presets (ψ, deg): `PICK = −25` (grip centre x≈239, z≈49), `CARRY = 30`. Claw gap: `OPEN = 150`, `CLOSED = 110`.
Launcher: muzzle speed set by flywheel PWM, linear 0…255 ↔ 0…10 m/s (two 130-size motors at 11.1 V on 50 mm wheels).

## 3. Task sequence (reconstructed from the 2016 winning run + the recovered rules email)

0. **Dry run** (before the timed run, pit covered, gate open, no blocks): the judges' **clone stickers** and the
   **Jedi zone** (a junction with a white 90 mm square) are already on the floor. AUTO explores every reachable
   segment with DFS, recognises the stickers (both ends of the QTR array white over the black centre) and the
   Jedi patch (a crossing band > 60 mm) and stores all of it in EEPROM (map bits 5/6).
1. Judges place clones A and B on their stickers (clone A in `BOX_ZONE`, columns 1–3 × rows 5–8; clone B on the
   line of fire, column 7, rows 0–3), close the **gate**, remove the pit cover.
2. AUTO leaves the red square and drives straight to clone A's sticker (the sticker north of the pit), approaching
   from the neighbour junction with the shortest path, arm up and gripper open. It stops on the sonar, squares up
   on the line, averages the sonar standing still and creeps until the block reads 83 ± 2 mm (centred under the
   grip point), then lowers the arm and closes. It reverses to the approach junction, drives to the grid-edge
   junction (0,7) (or (0,6)) entering it heading W, checks with the sonar that the spot beside the grid is clear
   and sets clone A down 78 mm outside the board (grip reach 228 mm), in front of MANUAL. It waits until the sonar no longer sees the
   block (MANUAL has lifted it). The emptied sticker junction becomes a junction: AUTO bridges it by odometry.
3. The **gate** swivels about a pole through its centre on the grid's west edge (−0.15, 1.40). Closed, its east half
   blocks (0,4)–(0,5). AUTO plans to (0,4) facing N, confirms the panel with the sonar, drives (0,4)→(0,5) pushing
   the east half north (past 10° the latch releases and the gate swings to 90° along the grid edge), reverses
   onto (0,4) (re-anchored on its crossing band: the wheels slip while shoving the panel) and verifies with the
   sonar that the panel has gone; otherwise it pushes again. **Only AUTO may push the gate.**
4. MANUAL (yellow start, over the **ramp** into its lane) has picked clone A up beside the grid, leaves through the
   open gate and drops it into the **pit** (the box top carries a white cross so the grid is continuous again).
5. AUTO crosses the filled pit (the only link between the halves), grabs **clone B** in front of the target hole
   (same sonar routine) and places it on the **Jedi zone** (approached off the line of fire, creeping 52 mm).
   Pit handshake (learned in simulation): AUTO waits at (0,4) facing S; it only probes when the sonar sees nothing
   within 300 mm, aborts a probe on any echo < 150 mm, declares the pit filled only when it *sees* the white cross
   on the box top (and re-anchors odometry on it), and treats ≥ 25 mm of black as an open pit.
6. MANUAL drives along the strip south of the board to the yellow **shoot zone** off the south-east corner and
   launches the ping-pong ball due north up column 7 into the target's south-facing hole.

## 4. Firmware cores (shared by Arduino and the simulator)

Both firmwares are split into a hardware-independent **core** (plain C++11, no Arduino headers, no dynamic
allocation) and a thin Arduino HAL (`.ino`). The simulator compiles the same core into a shared library and
calls it through `ctypes` (software-in-the-loop).

```c
// firmware/auto_bot/src/auto_core.h   (extern "C")
typedef struct {
  uint32_t t_ms;          // monotonic time
  uint16_t line[8];       // calibrated QTR-8RC, 0 = white … 1000 = black; index 0 = rightmost (−Y), 7 = leftmost (+Y)
  float    us_mm;         // HC-SR04 distance in mm, < 0 if no echo (range 20…4000)
  int32_t  enc_l, enc_r;  // wheel encoder ticks (360 ticks / wheel rev); may be ignored
  uint8_t  button;        // start button (1 = pressed this cycle)
  uint8_t  start_mode;    // 0 = MAIN RUN, 1 = DRY RUN (mapping)
} AutoInputs;

typedef struct {
  int16_t pwm_l, pwm_r;   // −255 … 255 (positive = forward)
  int16_t arm_deg;        // shoulder elevation φ (deg), see presets
  int16_t grip_mm;        // gripper pad gap (mm)
  uint8_t led;            // status LED pattern id
  uint8_t state;          // current state id (debug/telemetry)
  int16_t node_i, node_j; // believed current junction
  int8_t  heading;        // 0=N(+Y) 1=E(+X) 2=S 3=W
} AutoOutputs;

void auto_init(void);                                    // power-on
void auto_set_map(const uint8_t *edges, int n);          // load map (EEPROM) — see auto_core.h for layout
int  auto_get_map(uint8_t *edges, int cap);              // export map discovered by dry run
void auto_step(const AutoInputs *in, AutoOutputs *out);  // call at 100 Hz
const char *auto_state_name(uint8_t state);
```

```c
// firmware/manual_bot/src/manual_core.h   (extern "C")
// Bluetooth ASCII protocol, one command per line ('\n'):
//   D <v_mm_s> <w_mrad_s>   body-velocity drive (used by the GT pilot)
//   T <left_pwm> <right_pwm> tank drive (used by the phone/gamepad app)
//   L <deg>                 claw lift angle ψ
//   C <mm>                  claw gap
//   F <pwm>                 flywheel PWM 0..255
//   S                       feed one ball (servo push, auto-retract)
//   X                       stop everything
// Watchdog: no drive command for 300 ms ⇒ motors stop.
typedef struct { uint32_t t_ms; } ManualInputs;
typedef struct {
  int16_t pwm_l, pwm_r;   // applied to both wheels of each side
  int16_t lift_deg;  int16_t claw_mm;
  int16_t fly_pwm;   uint8_t feed;  // feed = 1 while the feeder servo is pushing
} ManualOutputs;
void manual_init(void);
void manual_rx_byte(uint8_t c);                          // feed bytes from Serial/Bluetooth
void manual_step(const ManualInputs *in, ManualOutputs *out);  // 100 Hz
```

Skid-steer mixing in `manual_core` for `D v w`: `v_l = v − w·B/2`, `v_r = v + w·B/2` with effective track
B = 0.32 m (slip-corrected), PWM = v / 0.55 m/s · 255 (max wheel surface speed 0.55 m/s).
