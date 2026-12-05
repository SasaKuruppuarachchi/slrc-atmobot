# Firmware - SLRC 2016 "Avengers" (rebuilt)

Arduino Mega 2560 firmware of the two robots, split into a **hardware-independent core** (plain C++11,
no Arduino headers, no heap) and a **thin Arduino HAL** (`.ino`). The same core sources are compiled
for the host as shared libraries and driven by the simulators through `ctypes` (software-in-the-loop).
Contracts: [`docs/SPEC.md`](../docs/SPEC.md) (robots, task sequence §3, API §4) and
[`sim/arena_spec.py`](../sim/arena_spec.py) (arena, floor/QTR model). Wiring: [`hardware/`](../hardware).

```
firmware/
  Makefile, CMakeLists.txt          host build -> build/libauto_core.so, build/libmanual_core.so
  auto_bot/auto_bot.ino             HAL: QTR-8RC (RC timing on PORTK), HC-SR04 (interrupt) fused with a
                                    Sharp GP2Y0A41SK0F (A1), TB6612FNG (or L298N), N20 hall encoders,
                                    joint servos, button/switch/LED/buzzer, HC-05 log on Serial3,
                                    EEPROM map + QTR calibration + joint trims, bench commands
  auto_bot/src/servo_joint.h        joint-space servo control through a mechanism (shared, see §6.1)
  auto_bot/src/joints_auto.h        ATMoBOT mechanisms: shoulder gear pair 12/18, gripper rack & pinion R8
  auto_bot/src/auto_core.h/.cpp     AUTO core: sensing, motion primitives, navigation, mission
  auto_bot/src/grid_map.h/.cpp      junction map (edge bitmask) + turn-aware shortest-path planner
  auto_bot/src/auto_config.h        every tuning constant
  manual_bot/manual_bot.ino         HAL: HC-05 on Serial1 @ 9600, 2x L298N, flywheel MOSFET, 3 joint servos
  manual_bot/src/joints_manual.h    MANUAL mechanisms: direct lift horn, claw rack & pinion R10, feeder
  manual_bot/src/manual_core.h/.cpp MANUAL core: ASCII protocol, skid-steer mixing, slew, watchdog, feeder
  tests/test_servo_joint.cpp        host unit test of the joint layer and every preset vs the joint ranges
  tracked_bot/                      the 2016 rough-terrain tracked robot (own core, Makefile, README)
sim/sil2d/                          2-D SIL harness + unit tests (pure Python, no numpy)
```

## 1. Architecture

```mermaid
flowchart LR
  subgraph Arduino["Arduino Mega 2560 (100 Hz loop)"]
    HAL["auto_bot.ino / manual_bot.ino<br/>pins, timers, EEPROM, servos"] -->|AutoInputs / bytes| CORE
    CORE["auto_core / manual_core<br/>(plain C++11, no heap)"] -->|AutoOutputs / ManualOutputs| HAL
  end
  subgraph Host["Host (g++ -shared)"]
    LIB["libauto_core.so<br/>libmanual_core.so"]
  end
  CORE -. same sources .-> LIB
  LIB -->|ctypes| ISAAC["Isaac Sim SIL<br/>(sim/*.py)"]
  LIB -->|ctypes| SIL2D["2-D SIL<br/>(sim/sil2d)"]
```

The HAL never makes decisions: it converts sensor readings into `AutoInputs`, calls `auto_step()` every
10 ms, and applies `AutoOutputs` (PWM, servo angles, LED). Everything the simulator exercises is
therefore exactly what runs on the robot.

### AUTO core layers (all non-blocking, advanced once per `auto_step`)

| Layer | What it does |
|---|---|
| sensing | line analysis (white count, "wide" crossing = 4 contiguous white sensors incl. a centre one, weighted line position), odometry from encoders **if they tick**, otherwise from the PWM->speed model (dead band up to PWM 20, then linear to 1000 mm/s at 255; 125 ms first-order lag, integrated exactly) |
| speed loop | per wheel: PWM = feed-forward `to_pwm(cmd)` (inverse motor model) + PI on the encoder speed error against the model reference (the 125 ms first-order response of the command). The I term is the accumulated travel error (exact, one tick resolution), so the loop only removes model error (load, a weaker motor, a dragging wheel, dead band, battery sag) and stays quiet in normal acceleration. Anti-windup clamp 90 PWM, back-calculation at +-255, never reverses a wheel against its command, cleared on stop (PWM 0 = brake) and on a direction change. Without encoder ticks: feed-forward only |
| primitives | `SEG` line-follow to the next junction and stop/pass with the **axle** on it, `TURN` in-place 90/180 deg, `DRIVE` straight or line-following by a distance (pit probe, back-offs), `WAIT`, `SERVO` |
| navigation | turn-aware shortest path (Dijkstra on (junction, heading), edge cost 4, 90 deg 2, 180 deg 3 - a weighted BFS) on the stored map; drives straight through junctions without stopping |
| mission | dry-run DFS mapping, main-run sequence of SPEC §3 |

**Junction handling (`SEG`).** The sensor bar is 85 mm ahead of the axle. While following, a crossing
is the band where the left or right half of the bar is white; the junction is the middle of that band
(sensor odometry), the robot then keeps going until the axle has travelled the extra 85 mm (minus the
lag coast `v*tau`) and records whether the line continues straight ahead (centre sensors white).
A junction without side branches (e.g. (7,8)) is invisible to the bar: if no crossing is seen by
`expected + 50 mm` the junction is placed by odometry ("silent" junction). A line that ends within
60 mm of the expected junction is a dead end (junction = line end - 15 mm). Losing the line anywhere
else for 70 mm is an error. Side-branch flags (left/right) and the straight flag are the dry-run sensing.

**Turns.** In place at 120 mm/s wheel speed (70 mm/s for the last 30 deg). The centre sensors are ignored
until the dead-reckoned angle reaches `target - 45 deg` (so a 180 deg turn skips the 90 deg branch);
the turn ends when a centre sensor is white **and** the weighted line position has crossed the centre
(<= 4 mm, lag lead). This matters after the wall back-off where the axle is 25 mm off the line.

**Planner / map.** `uint8_t map[80]`, byte `j*8+i` = junction (i, j): bit0 N, bit1 E, bit2 S, bit3 W,
bit4 visited by the dry run, **bit5 clone sticker seen, bit6 Jedi patch seen**. Both endpoints carry each
segment; `auto_set_map` OR-merges them and keeps the flag bits. A blank image (no segments) is ignored and
the default **full grid** stays. The planner accepts a "blocked junctions" mask (clone stickers before
pickup; in the dry run, unvisited junctions). It runs only when the robot is standing on a junction (worst
case ~15 ms on the Mega). `auto_get_path()` exports the path being driven (telemetry).

**Judges' marks in the dry run.** The clone stickers and the Jedi patch are on the floor while the robot
explores, so the map tells the main run where the blocks are:

* Sticker: over its black centre the two side squares whiten both ends of the QTR array while the centre
  sensors see black (`(w0|w1) & (w6|w7) & !w3 & !w4`). No line, crossing or patch looks like that. The
  middle of that 6..50 mm signature is the junction centre. The line gap 75 mm before a sticker is not a
  dead end (`LINE_END_WINDOW` 45 mm).
* Jedi patch: a crossing band longer than 60 mm (the 90 mm white square).
* At both, the side branches are hidden; the neighbouring junctions record those segments.
* Main run: the sticker north of the pit is clone A, the one south of it clone B.

## 2. State machines

### AUTO mission (`AutoOutputs.state`, names from `auto_state_name()`)

2016 rules (recovered; see section 9): take clone A from its sticker (mapped in the dry run) and set it down
beside the grid in front of the manual bot, push the closed lane gate open, cross the filled pit, carry
clone B from in front of the target hole to the Jedi junction.

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> LEAVE_START: button (rising edge)
  LEAVE_START --> DRY_EXPLORE: mode = DRY RUN, at (6,9)
  DRY_EXPLORE --> DRY_RETURN: every reachable junction visited
  DRY_RETURN --> DRY_HOME: at (6,9) facing N
  DRY_HOME --> DRY_DONE: back on the red square (HAL saves map to EEPROM)
  LEAVE_START --> GOTO_CLONE_A: mode = MAIN RUN, at (6,9)
  GOTO_CLONE_A --> OPEN_GRIPPER: at the neighbour of clone A's sticker with the shortest path, facing it
  OPEN_GRIPPER --> CLONE_A_APPROACH: arm up (STOW), gripper OPEN - the sonar sees the block's face
  CLONE_A_APPROACH --> GRAB_BOX: sonar <= 86 mm (block centre plausibly 200..400 mm ahead)
  GRAB_BOX --> GOTO_HANDOVER: square up on the line, sonar averaged -> creep to 83 +- 2 mm, arm GRIP, CLOSE, CARRY, reverse to the approach junction
  GOTO_HANDOVER --> HANDOVER: at grid-edge junction (0,j), j = 7/6/8, entered from (1,j) heading W (no line beyond the edge to turn on)
  HANDOVER --> DROP_BOX: sonar: drop spot clear (no echo < 230 mm)
  DROP_BOX --> WAIT_PICKUP: arm GRIP (block on the floor 98 mm outside the board), OPEN, STOW
  WAIT_PICKUP --> PUSH_GATE: sonar no longer sees the block (< 150 mm) for 0.6 s = manual bot has it
  PUSH_GATE --> GOTO_PIT: to (0,4) facing N, sonar sees the panel (< 200 mm), push through to (0,5), reverse to (0,4), sonar: panel gone (else push again, 3 tries)
  GOTO_PIT --> PIT_PROBE: turn at (0,4) to face S
  PIT_PROBE --> PIT_BACKOFF: >= 25 mm all black (pit open) / sonar < 150 mm / 280 mm without the cross
  PIT_BACKOFF --> PIT_WAIT: back at (0,4)
  PIT_WAIT --> PIT_PROBE: 2 s and sonar clear of 300 mm
  PIT_PROBE --> GOTO_CLONE2: white cross on the box top SEEN -> axle re-anchored on (0,3)
  GOTO_CLONE2 --> CLONE2_APPROACH: at the neighbour of clone B's sticker, facing it; arm up, OPEN
  CLONE2_APPROACH --> GRAB_CLONE2: sonar <= 86 mm (block centre 200..400 mm ahead)
  GRAB_CLONE2 --> CLONE2_BACK: square up, sonar creep to 83 mm, GRIP, CLOSE, CARRY
  CLONE2_BACK --> GOTO_JEDI: reversed to the approach junction
  GOTO_JEDI --> PLACE_JEDI: at a neighbour of the Jedi junction off the line of fire, facing it
  PLACE_JEDI --> DONE: creep 52 mm, GRIP, OPEN, back 52 mm, STOW, close
  DONE --> LEAVE_START: button
  note right of IDLE: button during any run -> ABORTED, path/line failure -> ERROR
```

State ids (stable where the meaning is unchanged): 0 IDLE, 1 LEAVE_START, 2 DRY_EXPLORE, 3 DRY_RETURN,
4 DRY_HOME, 5 DRY_DONE, 6 GOTO_CLONE_A, 7 OPEN_GRIPPER, 8 CLONE_A_APPROACH, 9 GRAB_BOX, 10 GOTO_HANDOVER, 11 HANDOVER,
12 DROP_BOX, 13 WAIT_PICKUP, 14 PIT_PROBE, 15 PIT_BACKOFF, 16 PIT_WAIT, 17 PUSH_GATE, 18 GOTO_CLONE2,
19 CLONE2_APPROACH, 20 GRAB_CLONE2, 21 CLONE2_BACK, 22 GOTO_JEDI, 23 DONE, 24 ERROR, 25 ABORTED,
26 PLACE_JEDI, 27 GOTO_PIT.

### Dry-run DFS (inside `DRY_EXPLORE`)

```mermaid
stateDiagram-v2
  [*] --> DECIDE_MOVING: arrived at a new junction (record exits, push)
  DECIDE_MOVING --> SEG: unvisited neighbour straight ahead (no stop)
  DECIDE_MOVING --> SETTLE: otherwise stop
  SETTLE --> DECIDE_STILL
  DECIDE_STILL --> TURN: top of stack is here, unvisited neighbour to the side/back
  DECIDE_STILL --> NAV: pop exhausted junctions; plan to the new stack top over visited junctions
  DECIDE_STILL --> [*]: stack empty -> DRY_RETURN
  NAV --> DECIDE_STILL: arrived
  TURN --> SEG
  SEG --> DECIDE_MOVING: next junction reached
```

Exits recorded at a new junction: the segment we came along, left/right from the crossing band, and
"straight" from the centre sensors with the axle on the junction. Exploring every reachable junction
therefore discovers every reachable segment (a segment between two visited junctions is seen from both).

### Motion primitive `SEG`

```mermaid
stateDiagram-v2
  [*] --> FOLLOW
  FOLLOW --> FOLLOW: PID on the line (steering frozen on a crossing)
  FOLLOW --> ADVANCE: crossing band ended, line end near expected, or nothing by expected+50 mm
  FOLLOW --> ADVANCE: sticker signature ended (node at its middle; dry run records the sticker)
  FOLLOW --> ADVANCE: known sticker junction ahead - inside +-110 mm only odometry (node at expected)
  FOLLOW --> FAIL: line lost 70 mm mid-segment
  FOLLOW --> US_STOP: watched object at the stop distance (paused, resumable)
  ADVANCE --> ARRIVED: axle on the junction (minus lag coast)
```

### MANUAL core

```mermaid
stateDiagram-v2
  [*] --> STOPPED
  STOPPED --> DRIVING: D or T line
  DRIVING --> DRIVING: D / T within 300 ms (targets updated, slew-limited)
  DRIVING --> STOPPED: no D/T for > 300 ms (watchdog, immediate) or X
  state Feeder {
    [*] --> IDLE
    IDLE --> PUSH: queued S (max 5)
    PUSH --> RETRACT: 200 ms (feed = 1)
    RETRACT --> IDLE: 250 ms
  }
```

## 3. API, ctypes layout, deviations

`auto_core.h` / `manual_core.h` implement SPEC §4 **unchanged** (same structs, functions, semantics).
Host-side `static_assert`s pin the layout below (x86-64 / aarch64 natural alignment; AVR packs without
padding, which does not matter there).

| Struct | Size | Fields (offset) |
|---|---|---|
| `AutoInputs` | 36 | `uint32 t_ms`@0, `uint16 line[8]`@4, `float us_mm`@20, `int32 enc_l`@24, `int32 enc_r`@28, `uint8 button`@32, `uint8 start_mode`@33, pad 2 |
| `AutoOutputs` | 16 | `int16 pwm_l`@0, `int16 pwm_r`@2, `int16 arm_deg`@4, `int16 grip_mm`@6, `uint8 led`@8, `uint8 state`@9, `int16 node_i`@10, `int16 node_j`@12, `int8 heading`@14, pad 1 |
| `ManualInputs` | 4 | `uint32 t_ms`@0 |
| `ManualOutputs` | 12 | `int16 pwm_l`@0, `pwm_r`@2, `lift_deg`@4, `claw_mm`@6, `fly_pwm`@8, `uint8 feed`@10, pad 1 |

Libraries: `firmware/build/libauto_core.so`, `firmware/build/libmanual_core.so` (both `make -C firmware`
and `cmake -S firmware -B firmware/build && cmake --build firmware/build` put them there).

Additive extensions (optional, backward compatible):

* `void auto_get_debug(AutoDebug*)` - odometry, yaw, last junction fix, primitive id, flags, pit probes,
  error code; `const char *auto_prim_name(uint8_t)`; `AUTO_S_*` / `AUTO_LED_*` enums; `AUTO_MAP_BYTES` = 80.
* `void manual_get_debug(ManualDebug*)` - accepted/rejected line counts, watchdog flag, feed queue.

Semantics worth knowing when driving the core from a simulator:

* `button`: the **rising edge** starts a run with the current `start_mode`; a press during a run aborts
  (`ABORTED`); a press in `DONE / DRY_DONE / ERROR / ABORTED` starts a new run (map kept).
* `us_mm <= 0` = no echo. Readings are only accepted as a clone block if the implied object position along
  the line is plausible (200..400 mm ahead of the approach junction), so the target behind clone B never
  triggers a grab. Decisions (grab distance, drop spot, pickup, gate) use the mean of 300 ms of readings
  taken standing still.
* Clone stickers follow the `arena_spec._sticker_label` pattern (lines broken within +-75 mm: black
  centre, white 30 mm squares, black 30 mm gap). The core never plans through a sticker before its block
  is picked, and afterwards plans around it (no stop or turn on it: the turn's reacquisition radius of
  85 mm is only 10 mm outside the sticker); a known sticker crossed straight is bridged on odometry with
  the steering frozen (+-110 mm sensor window).
* The gate is OPEN during the dry run (its segment (0,4)-(0,5) is mapped) and CLOSED at the start of a
  main run: unusable for planning until `PUSH_GATE`, which plans through it and verifies the result with
  the sonar.
* Encoders: positive = forward, 360 ticks/wheel rev. Leave them at 0 if not simulated - the core switches
  to encoder odometry the first time a tick changes.
* `auto_set_map` with fewer than 80 bytes or an all-zero image is ignored (default = full 8x10 grid).

Clarifications / deliberate choices vs. the task text:

1. Clone positions come from the dry-run map. Without a mapped sticker for clone A the core falls back to
   sweeping rows 8, 7, 6 west from column 4; without mapped marks for clone B / the Jedi zone it uses
   `CLONE_B_I/J` / `JEDI_I/J`.
2. Each block is approached from the neighbour junction with the shortest path (the Jedi junction never
   from the line of fire, column 7, where the robot would park in the shot). The arm stays up until the sonar
   has placed the block under the grip point: turning or driving with the arm down could sweep the open
   gripper into a block.
3. The handover junction must be entered heading W: beyond the grid edge there is no line for a turn to
   end on, so its column-0 neighbours are blocked for that plan.
4. If no clone A is found, the robot still goes to (0,4) and pushes the gate (no handover).

## 4. Tuning constants (`auto_bot/src/auto_config.h`)

| Constant | Value | Meaning |
|---|---|---|
| `V_CRUISE / V_SLOW / V_CREEP` | 200 / 100 / 80 mm/s | line following / object approach / pit probe, back-offs |
| `V_TURN / V_TURN_SLOW` | 120 / 70 mm/s | in-place turn wheel speed, last 30 deg |
| `TH_WHITE`, `BG_LEVEL` | 500, 700 | white threshold; whiteness = max(0, 700 - v) (ignores blue 847 / red 706) |
| `KP`, `KD`, `U_MAX` | 3.57 (mm/s)/mm, 0.137, 123.5 mm/s | line PD on the differential wheel speed (mm/s, independent of VMAX; = the old 2.6 PWM/mm at 350 mm/s), scaled by speed |
| `SENSOR_X`, `US_X`, `TRACK` | 85, 105, 150 mm | geometry (SPEC §1) |
| `SPD_KP`, `SPD_KI`, `SPD_I_MAX`, `SPD_WIN` | 0.29 PWM/(mm/s), 2.3 PWM/mm, 90 PWM, 5 steps | per-wheel speed PI (see the speed loop layer). Plant ~4.3 (mm/s)/PWM, tau 125 ms, ~35 ms measurement delay: crossover ~10 rad/s, integral time = tau |
| `LAG_MS`, `VMAX`, `PWM_MIN` | 125 ms, 1000 mm/s, 20 | motor model: PWM <= 20 stalls, then linear to VMAX at 255 (N20 1:100, 330 rpm at 12 V -> ~300 rpm at ~10.9 V, 66 mm wheel; dead band from no-load / stall current 0.075 / 0.9 A). `to_pwm()` adds the 20-count offset (minimum-PWM compensation) so 70 mm/s is PWM 36, not 16. Dead reckoning and stop compensation use the same model (2016 GB37Y3530 build: 50 ms, 1150 mm/s, 12) |
| `JUNC_ACCEPT_*`, `SILENT_MARGIN`, `LINE_END_WINDOW`, `GAP_FAIL` | 100/120, 50, 45, 70 mm | junction acceptance window, silent junction, dead end (a sticker's line gap at expected-75 is not one), lost-line error |
| `STICKER_WIN`, `SPLIT_MIN/MAX`, `JEDI_BAND_MIN` | 60, 6/50, 60 mm | sticker signature window and length; crossing band longer than 60 mm = Jedi patch |
| `TURN_GATE`, `TURN_POS_LEAD`, `TURN_GIVEUP` | 45 deg, 4 mm, +60 deg | turn acceptance |
| `BOX_STOP`, `US_STOP_LEAD`, `US_SLOW_RANGE` | 83, 3, 120 mm | sonar reading with the block centred under the grip point (both clone blocks) |
| `US_AVG_MS`, `GRAB_TOL`, `GRAB_ITERS`, `GRAB_MAX_CORR` | 300 ms, 2 mm, 3, 40 mm | grab: average the sonar standing still, creep the error, repeat |
| `ALIGN_TOL`, `ALIGN_K`, `V_ALIGN_*`, `ALIGN_MS` | 1 mm, 3, 12..40 mm/s, 1.5 s | grab: square up on the line before measuring (heading error would move the grip point sideways) |
| `BOX_WIN_*`, `CLONE2_WIN_*` | 150..1050, 200..400 mm | plausible block-centre window from the sweep / approach start junction |
| `ARM_* / GRIP_*` | -8/60/90 deg, 140/117 mm | GRIP / CARRY / STOW; CLOSED 117 = 3 mm squeeze; `ARM_RATE` 150 deg/s ramp |
| `BAND_MID_MAX` | 110 mm | crossing bands up to this long (90 mm Jedi patch) give the junction at their midpoint |
| `BRIDGE_WIN` | 110 mm | +-sensor window around a picked sticker junction: odometry only, steering frozen |
| `PIT_PROBE_LEN`, `PIT_RETRY_MS` | 280 mm, 2000 ms | pit probe max creep / wait between probes |
| `PIT_BAND_MIN`, `PIT_LOST_MM` | 150 mm, 25 mm | ignore wide bands closer than this (junction (0,4) itself) / black run that means "open pit" |
| `PIT_CLEAR_MM`, `PIT_OBST_MM`, `PIT_BUSY_MS` | 300 mm, 150 mm, 500 ms | sonar handshake with the manual bot at the pit |
| `HANDOVER_I`, `HANDOVER_ROWS` | 0; 7, 6, 8 | handover junction on the west edge (first whose east neighbour is free) |
| `DROP_CLEAR_MM`, `PICKUP_GONE_MM`, `PICKUP_CONFIRM_MS` | 230 mm, 150 mm, 600 ms | sonar: drop spot clear / block collected |
| `GATE_SEEN_MM`, `GATE_TRIES` | 200 mm, 3 | sonar from (0,4) facing N: panel there (closed) or gone (open) |
| `US_MIN_VALID` | 20 mm | HC-SR04 minimum range |
| `N_SWEEP_ROWS`, `SWEEP_ROWS` | 3: 8, 7, 6 | fallback only (no sticker in the map): row sweep for clone A |
| `GATE_I`, `GATE_S_J`, `GATE_N_J`, `GATE_PUSH_V` | 0, 4, 5, 100 mm/s | gated segment, push speed cap |
| `CLONE_B_I/J`, `JEDI_I/J`, `FIRE_I`, `FIRE_J_MAX` | (7,3), (5,3), 7, 3 | fallbacks when the dry run did not see the marks; the line of fire (column 7, rows 0..3) |
| `GRIP_REACH`, `JEDI_CREEP` | 248, 52 mm | grip centre ahead of the axle; creep from the approach junction to put the block on the Jedi junction |
| `COST_EDGE / TURN90 / TURN180` | 4 / 2 / 3 | planner costs |

MANUAL (`manual_core.cpp`): effective track B = 0.32 m, 0.55 m/s wheel speed at PWM 255, drive slew
1500 PWM/s (0 -> 255 in 170 ms, stops immediate), flywheel spin-up 400 PWM/s (down immediate), watchdog
300 ms, feeder push 200 ms / retract 250 ms, queue 5, lift clamp -30..90 deg, claw 0..150 mm.

## 5. MANUAL protocol (HC-05, 9600 8N1; also USB serial 115200)

One command per line (`\n`, `\r\n` ok), letter case-insensitive, integers separated by spaces or commas.

| Command | Effect |
|---|---|
| `D <v_mm_s> <w_mrad_s>` | body velocity: `v_l = v - w*B/2`, `v_r = v + w*B/2`, PWM = v/0.55 m/s*255; if a side saturates both are scaled (curvature kept) |
| `T <l> <r>` | tank PWM, clamped to +-255 |
| `L <deg>` / `C <mm>` | claw lift angle / claw gap |
| `F <pwm>` | flywheel 0..255 (0..10 m/s muzzle speed) |
| `S` | feed one ball (200 ms push, 250 ms retract, queue up to 5) |
| `X` | stop drive, flywheel, clear feed queue (immediate) |

`D`/`T` must be repeated at least every 300 ms (watchdog). Malformed / unknown / over-long (> 47 chars)
lines are counted and ignored. The bot reports `# vbat <V> cmds <n> errs <n>` once per second.

## 6. HAL details

**AUTO** (`auto_bot.ino`): 100 Hz loop (`millis()` scheduler). QTR-8RC read by RC timing on PORTK
(A8..A15, all 8 sensors in one register read, 2.5 ms timeout), calibrated with per-sensor min/max from
EEPROM. Hold the start button at power-on to calibrate: the bot rocks left/right over the start stub for
3 s and stores min/max. HC-SR04 is non-blocking (trigger every 30 ms, echo timed in an external-interrupt ISR on
D19, 25 ms timeout -> `-1`). The Sharp GP2Y0A41SK0F on A1 is sampled once per loop, median of the last 3,
converted with the datasheet power-law fit d = 120.8 mm x V^-1.058, clamped to 40 mm (below 4 cm its output
folds back) and dropped beyond 300 mm. **Fusion** (`rangeFused()` -> `in.us_mm`): a valid Sharp reading
below 250 mm wins (precise at the 83 mm grab stop and for the 150/300 mm pit handshake, no HC-SR04 misses
off the slanted gate panel); otherwise the HC-SR04. The Sharp cannot see below 40 mm, so the handover creep
(stop at a 25 mm reading) ends on its odometry limit `min(us - 25, 90)`, which the SIL `sharp` variant
covers. Motor driver: **TB6612FNG** (`DRIVER_TB6612 = true`): PWMA/PWMB on D9/D10 (Timer2; the Servo library
owns Timer5), AIN1/AIN2 D30/D31, BIN1/BIN2 D32/D33, STBY D34 (HIGH at boot); zero command = brake
(IN1 = IN2 = HIGH). With `DRIVER_TB6612 = false` the same pins drive an L298N (brake = IN1 = IN2 = LOW,
EN 255). Encoders (N20 magnetic, 2 channels): **both edges of channel A** are counted in a CHANGE interrupt
that reads both channels straight from the port registers (a few µs, fine at the N20's ~5 kHz edge rate at
top speed); after an A edge the wheel moved forward when A != B, times `ENC_L_SIGN` / `ENC_R_SIGN`.
`ENC_TICKS_PER_WHEEL_REV = 2 · ENC_PPR · GEAR_RATIO` (placeholders 7 PPR, 100:1 = 1400 until the motor is
bought; check by pushing the robot 10 wheel turns and reading `r`), rescaled to the core's 360/rev. EEPROM: `"SLRC"`, version, NX, NY, 80-byte map, checksum at 0..87 (saved
automatically on `DRY_DONE`, loaded at boot); QTR calibration at 128.. USB serial 115200 (mirrored to the
HC-05 on Serial3 at 9600): state changes with junction, heading and battery voltage; `m` prints the map,
`e` erases it, `r` prints sonar / Sharp / fused range, raw encoder counts and VBAT (calibration); the
bench commands of §6.2 drive the joints and check the encoders. LED
patterns: idle heartbeat, 2.5 Hz dry run, solid main run, 5 Hz waiting at the pit, long-on done, 10 Hz
error. Buzzer (active, on/off - `tone()` would take Timer2): chirp on every state change, 2 beeps done /
calibrated, 3 long beeps error/abort, a long double beep at boot without a stored map, 3 short beeps every
5 s when idle below 10.5 V.

**MANUAL** (`manual_bot.ino`): bytes from Serial1 (HC-05) and USB go to `manual_rx_byte`; 100 Hz
`manual_step`; both motors of a side get the same PWM (right side inverted in the HAL); coast on 0;
flywheel `analogWrite` on D8; all three servos go through the joint layer (§6.1): lift ψ from
`out.lift_deg` (direct horn, slew 90 °/s so the pilot's lift steps stay smooth), claw gap from `out.claw_mm`
(rack & pinion R10, 150 mm/s), feeder 20° rest / 110° push. Trims in EEPROM (magic `0x10 0x1B` at 0).

### 6.1 Joint layer (`servo_joint.h`, `joints_auto.h`, `joints_manual.h`)

The cores command **joint values** (arm elevation φ in degrees, gripper/claw gap in mm, lift ψ in degrees);
between joint and servo there is a mechanism from the CAD, so the HAL computes

```
us = 1500 + trim + (q - q_at_center) · servo_deg_per_q · us_per_servo_deg      clamped to 500..2500 µs
```

| Joint | Mechanism (CAD) | servo deg per unit | Soft range | CAD hard stops | Slew |
|---|---|---|---|---|---|
| AUTO arm φ | MG996R, PETG gear 24 T m1 (R12) → arm sector R18 | `gear_gain(12,18)` = −1.5 (mesh reverses) | −12 … 95° (centre 41.5) | −15 / 98° | core (`ARM_RATE`) |
| AUTO gripper gap | MG90S, pinion 16 T m1 (R8) between two racks | `rack_gain(8)` = −90/(π·8) = −3.58 °/mm | 105 … 150 mm | 104 / 152 | 120 mm/s |
| MANUAL lift ψ | MG996R horn bolted to the claw arm (direct) | 1 | −30 … 35° | −33 / 38° | 90 °/s |
| MANUAL claw gap | MG996R, pinion 20 T m1 (R10) between two racks | `rack_gain(10)` = −2.86 °/mm | 105 … 155 mm | 103 / 157 | 150 mm/s |
| MANUAL feeder | SG90 on the pusher (joint = servo deg) | 1 | 10 … 120° | - | - |

The old HAL mapped φ to the servo 1:1 and ignored the 12/18 gear pair: φ = 60° would have turned the arm
only 40°. `make -C firmware test_joints` checks the maths, that every preset the cores and the pilot use is
inside its joint range, and that every range leaves ±100 µs of trim room inside 500..2500 µs and uses at most
170° of servo travel. `servo_joint.h` is copied into both sketch folders (Arduino compiles only files inside
the sketch); the test fails if the copies differ.

### 6.2 Bench commands and calibration

**AUTO** (USB 115200 or the HC-05; single letters act at once, the others end with Enter; joint and
encoder commands only in IDLE):

| Command | Does |
|---|---|
| `j` | joint table: command, pulse, trim |
| `a <deg>` / `g <mm>` | bench mode: hold the arm at φ / the gripper at a gap (slew-limited) |
| `t a <us>` / `t g <us>` | set the arm / gripper trim (−300 … 300 µs) |
| `w` | save the trims to EEPROM (magic `0x10 0x1A` at 200) |
| `x` | leave bench mode (the core drives the joints again; any state change also leaves it) |
| `k` | encoder check: each wheel forward at PWM 90 for 0.4 s → `OK`, `WRONG SIGN: flip ENC_x_SIGN` or `NO COUNTS` |
| `v` | toggle a 10 Hz stream of encoder counts and wheel speeds (mm/s) |
| `r`, `m`, `e` | raw ranges + counts + VBAT, print map, erase map |

Trim procedure: `a 0` and adjust `t a …` until the arm is level; `g 120` and adjust `t g …` until a clone block
slides in without play; `w`. Encoder bring-up: first flip `MOTOR_x_INVERT` until both wheels roll forward on
`k`, then flip `ENC_x_SIGN` until `k` says OK, then calibrate `ENC_TICKS_PER_WHEEL_REV` with `r`.

**MANUAL** (USB only, lines starting with `!`; everything else still goes to the pilot protocol, so a
Bluetooth pilot cannot trigger them): `!j` joint table, `!t l|c|f <us>` lift / claw / feeder trim, `!w` save.

Pins and wiring: [`hardware/PINOUT.md`](../hardware/PINOUT.md) (generated, cross-checked against the
`PIN_*` constants of both sketches by `hardware/gen_wiring.py`).

## 7. Build and flash

```bash
# host libraries for the simulators
make -C firmware                          # -> firmware/build/libauto_core.so, libmanual_core.so
# or: cmake -S firmware -B firmware/build && cmake --build firmware/build

# Arduino (arduino-cli 1.6.0 in ~/tools/arduino-cli, core arduino:avr 1.8.8, library Servo 1.3.0)
ARDUINO_CLI=~/tools/arduino-cli/arduino-cli
$ARDUINO_CLI core install arduino:avr && $ARDUINO_CLI lib install Servo
make -C firmware arduino                  # compiles both sketches for arduino:avr:mega
$ARDUINO_CLI upload -p /dev/ttyACM0 --fqbn arduino:avr:mega firmware/auto_bot
$ARDUINO_CLI upload -p /dev/ttyACM0 --fqbn arduino:avr:mega firmware/manual_bot
```

Compile sizes (arduino:avr:mega, avr-gcc 7.3, arduino:avr 1.8.8):

| Sketch | Flash | RAM (globals) |
|---|---|---|
| `auto_bot` | 40 990 B (16 %) | 4 353 B (53 %; 1.9 KB is the planner's static work arrays) |
| `manual_bot` | 13 026 B (5 %) | 860 B (10 %) |
| `tracked_bot` | 25.8 KB | 1.8 KB (see `tracked_bot/README.md`) |

No warnings from the project sources with `--warnings all`.

## 8. Software-in-the-loop tests (`sim/sil2d`)

```bash
python3 sim/sil2d/test_manual_core.py     # 15 unit tests: parsing, clamping, mixing, slew, watchdog, feeder
python3 sim/sil2d/test_auto_core.py       # API tests: struct ABI, map I/O and marks, idle/abort, state names, debug
python3 sim/sil2d/run_sil.py              # grid search + main run for all 12 clone A and 4 clone B positions
python3 sim/sil2d/run_sil.py --variants   # + no encoders (feed-forward only), wheel mismatch (-4 %/+3 %), right
                                          #   motor 15 % weaker, 1 N dragging wheel, 40 % heavier, sensor noise,
                                          #   motor dead band 18 / 14 without encoders, fused HC-SR04 + Sharp
python3 sim/sil2d/speed_loop.py           # speed PI vs feed-forward alone -> out/speed_loop.svg / .json
python3 sim/sil2d/run_sil.py --box 2,6 -v # one main run with the state trace
make -C firmware test                     # build + unit tests + run_sil
```

The harness (`world.py`) simulates the AUTO bot as a differential-drive rigid body (1.0 kg, yaw inertia
0.0085 kg m^2, no wheel slip) driven by two DC gearmotor models. Per wheel, at the tyre:

    F = s * F_stall * PWM/255 - b * v - F_c * sgn(v)        F_stall = 12 N, F_c = 12/255 F_stall, b = 9.9 N s/m

F_c (gearbox and rolling friction) produces the 12-count dead band and b (back-EMF) the 1.15 m/s top speed,
so unloaded the steady speed is exactly the firmware's open-loop model; the time constant is M / 2b ~ 125 ms (N20 drive; 50 ms with the 2016 GB37 motors).
PWM 0 is the L298N fast brake (back-EMF only). Loads change the speed as on the robot: the latched gate
(3 N while it is shoved), the carried block, a weaker motor (`wheel_scale`), a dragging wheel (`wheel_drag`),
mass, more friction (`deadband`). Integrated implicitly (Coulomb friction as velocity-dependent damping).
Encoders tick at 360 per wheel turn (on by default, as on the 2016 bot). The harness samples the 8 QTR
sensors with `arena_spec.qtr_reading` at their true positions (judges' marks on the floor for the dry and
main runs), raycasts the HC-SR04 (3 rays +-7.5 deg, 30 ms update; `range_sensor="fused"` emulates the
HAL's Sharp fusion: < 250 mm reported by the Sharp, never below 40 mm) against the lane fence, target, gate
panel and both clone blocks, and attaches a block when the gripper closes with its centre within +-25 mm of
the grip centre. Clone A set down beyond the grid's west edge is the handover; the manual-bot stand-in
collects it 4 s later and fills the pit 20 s after both the pickup and the gate opening. The gate is a
segment pivoting about its centre `GATE_HINGE` (open in the dry run, closed in the main run); the robot
footprint pushing it rotates it, past 10 deg it snaps open. Collisions: separating-axis test of the footprint
against lane fence/target/blocks; gate contacts are only allowed in `PUSH_GATE`. Pass criteria per main run:
`DONE` within 300 s, clone A handed over beside the grid, collected, then in the pit; gate opened by AUTO
after the pickup; clone B within 30 mm of the Jedi junction; robot clear of the line of fire; no collisions;
no wheel over the open pit. Plots: `sim/sil2d/out/*.svg`, summary `sim/sil2d/out/results.json`.

### Results (closed-loop speed control, DC-motor plant, 2026-12)

`run_sil.py --variants`: **76/76**. Grid search on the plain grid and with the marks for every clone
position: 127/127 segments, exactly the two stickers and the Jedi patch, home within 2.3 mm. Main runs for
all 12 clone A positions and all 4 clone B positions: `DONE` in 90.9-103.1 s, clone B on the Jedi junction
within 5.7 mm, no collisions. Nine variants x (4 grid searches + 4 main runs) all pass; worst grab error
4.1 mm closed loop, 6.8 mm with the feed-forward alone and a wrong dead band (`deadband_ff`).

Speed loop (`speed_loop.py`, clone A on (2,6)):

| Plant | Loop | Mission | Speed error vs reference (median / p95) | Shoving the gate |
|---|---|---|---|---|
| nominal | PI + feed-forward | DONE 90.9 s | 0.6 % / 4.5 % | 0.35 s at 63 mm/s |
| nominal | feed-forward only | DONE 90.9 s | 0.0 % / 3.6 % | 0.88 s at 19 mm/s |
| right motor 15 % weaker | PI + feed-forward | DONE 91.6 s | 0.5 % / 3.9 % | 0.34 s at 59 mm/s |
| right motor 15 % weaker | feed-forward only | **ERROR** at 2.4 s (loses the start stub) | 3.4 % / 19.4 % | - |
| left wheel drags (1 N) | PI + feed-forward | DONE 92.2 s | 0.6 % / 5.1 % | 0.34 s at 62 mm/s |
| left wheel drags (1 N) | feed-forward only | **ERROR** at 2.2 s | 1.4 % / 40.1 % | - |
| 40 % heavier | PI + feed-forward | DONE 91.0 s | 0.5 % / 6.8 % | 0.34 s at 61 mm/s |
| 40 % heavier | feed-forward only | DONE 91.6 s | 0.0 % / 4.3 % | 0.90 s at 18 mm/s |

With a perfect motor model the feed-forward alone tracks exactly (the PI's 0.6 % is encoder quantisation);
the loop earns its place on the real robot, where the two motors, the bearings and the battery voltage never
match the model. The PI spike when the gate latch releases is the integral unwinding (~15 mm of extra travel).

![speed loop](../sim/sil2d/out/speed_loop.svg)

## Changes after Isaac Sim software-in-the-loop (2026-12)

Running these cores against PhysX (sim/run_mission.py) exposed issues the kinematic 2-D SIL cannot show; the
pit handshake was redesigned accordingly (all 13 2-D SIL scenarios still pass):

* the probe declares the pit **filled only when it sees the white cross** on the box top and uses that band to
  re-anchor odometry exactly on junction (0,3) (distance-based success drifted after repeated back-offs);
* its own 25 mm "line lost" threshold (the dark gap between box and pit wall is longer than `LOST_CONFIRM`);
* sonar handshake: no probe while something is within 300 mm, abort on < 150 mm (the manual bot works right at
  the pit edge; collisions made the wheels slip and corrupted odometry).

## 9. 2016 rules recovered (2026-12 update)

The recovered rules changed the AUTO main run (the dry run is unchanged):

* **Clone blocks** replace "the box" and "the gate at the target". Clone A (box zone, rows 6..8) is handed
  to the manual bot OVER the closed lane gate (no separate fence any more); clone B stands on sticker
  junction (7,2) in front of the target hole and is carried to the **Jedi** junction (4,1) (white 90 mm
  square), placed from (5,1) facing W.
* **Stickers** under the clones break the lines within +-75 mm. Before pickup a sticker junction is not a
  junction (clone B's is never planned through); after pickup it is crossed on odometry ("bridged"). Clone
  A's junction is recorded at the grab as the junction ~248 mm ahead of the axle.
* **Lane gate**: a 120 mm high panel pivoting about its centre on the grid edge (-0.15, 1.40); closed, its
  east half blocks segment (0,4)-(0,5). AUTO reaches (0,4) via column 1, faces N, creeps until the sonar
  reads 25 mm (axle y ~ 1.27 m), drops clone A over the panel (it lands at ~(0, 1.48)), backs to (0,4),
  waits 8 s for the manual bot, then drives to (0,5) at 100 mm/s: its nose (HC-SR04 / deck front) meets the
  panel 85..215 mm east of the pivot with the axle at y ~ 1.30 m and turns it CCW; past 10 deg the latch
  releases and the panel swings to +90 (along the grid edge, 31 mm clear of the robot's turning circle at
  (0,5)). Then U-turn at (0,5) and the pit logic.
* Wide bands up to 110 mm (Jedi patch) give the junction at their midpoint.

## 10. 2016 hardware (from build photos)

Build photos of the AUTO bot (`docs/img/build_2016`: dsc_5632 front, dsc_5601 motor label, dsc_5551
underside, dsc_5552/5553 sides, dsc_5554 shield) replaced the guessed parts; HAL, wiring and BOM follow them:

| Item | 2016 build | Firmware consequence |
|---|---|---|
| Drive motors | GB37Y3530 37 mm DC12V 366 rpm gearmotors, 6-wire hall encoders (11 PPR, ~30:1), blue L-brackets, aluminium flange couplings, ~66 mm wheels | `cfg::VMAX` 350 -> **1150 mm/s** (366 rpm x pi x 66 mm at 11.1 V), `cfg::PWM_MIN` 12 dead-band compensation; `ENC_TICKS_PER_WHEEL_REV` 747 -> 330 (placeholder, measure) |
| Motor driver | red L298N module with heatsink (IN1/IN2/ENA, IN3/IN4/ENB, no STBY) | HAL `PIN_ENA/IN1/IN2` = D9/D30/D31, `PIN_ENB/IN3/IN4` = D10/D32/D33; STBY (D34) removed |
| Power | 3S 2200 mAh LiPo, switch, two LM2596 bucks (5 V logic, ~6 V servos) | VBAT divider 20k/10k still fits (12.6 V -> 4.2 V); low-battery beep below 10.5 V |
| Range | HC-SR04 under the top deck and a Sharp GP2Y0A41SK0F (4-30 cm) right below it | Sharp on A1, fused into `in.us_mm` (Sharp < 250 mm, else HC-SR04) |
| Line | 8-sensor reflectance array at the front underside on the shield's QTR header | unchanged (QTR-8RC on PORTK) |
| Shield | custom "HyperMECH [Auto]" PCB: buzzer, reset button, LED, headers QTR / Sharp / servos / motors L-R / Bluetooth | buzzer D29 (active, beeps on state changes / errors), LED D28 + D13, HC-05 on Serial3 |
| Chassis | two rear ball casters at the rear corners | no firmware change (CAD/Isaac model: see the integrator notes) |

The mission speeds stay in mm/s (cruise 200, creep 80, turn 120/70 mm/s), so they are now only 17-23 % of
the top speed: PWM 27..55 instead of 51..146. The line PD is now expressed in mm/s (same physical gains),
and the handover creep runs at `V_CREEP` (80 mm/s, PWM 29) instead of half of it (PWM 20, too close to the
dead band). The L298N drops ~2 V, so the real top speed may be nearer 0.95-1.0 m/s: measure the speed at
PWM 255 and the highest non-moving PWM on the robot and update `VMAX` / `PWM_MIN` (and the SIL plant
`world.VMAX` / `world.PWM_DEADBAND`) together.

**Buildable rebuild (2026-12).** The CAD now targets parts you can buy today (see `cad/auto_bot/README.md` and
`hardware/BOM.md`): the GB37Y3530 motors could not sit coaxially at the 150 mm track, so ATMoBOT moves to two N20
12 V encoder gearmotors and a TB6612FNG. The sketch defaults to that build (`DRIVER_TB6612`, `ENC_PPR`,
`GEAR_RATIO`). Chosen motor (hardware/SOURCING.md): Olimex MG-12V-1:100-DE, 330 rpm, 7 PPR, stall 0.17 N m / 0.9 A
at 12 V -> `cfg::VMAX` 1000, `PWM_MIN` 20, `LAG_MS` 125, speed PI 0.29 / 2.3, SIL plant `F_STALL` 4.7 N, `M_ROBOT`
1.09 kg. The SIL variants (drag, heavy, dead band) are now scaled from the motor model; with the old fixed 1 N
rub on one wheel (21 % of the N20's stall force) the Jedi placement drifts to ~42 mm and one run errors.
