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
                                    Sharp GP2Y0A41SK0F (A1), L298N, hall encoders, servos, button/switch/
                                    LED/buzzer, HC-05 log on Serial3, EEPROM map + QTR calibration
  auto_bot/src/auto_core.h/.cpp     AUTO core: sensing, motion primitives, navigation, mission
  auto_bot/src/grid_map.h/.cpp      junction map (edge bitmask) + turn-aware shortest-path planner
  auto_bot/src/auto_config.h        every tuning constant
  manual_bot/manual_bot.ino         HAL: HC-05 on Serial1 @ 9600, 2x L298N, flywheel MOSFET, 3 servos
  manual_bot/src/manual_core.h/.cpp MANUAL core: ASCII protocol, skid-steer mixing, slew, watchdog, feeder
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
| sensing | line analysis (white count, "wide" crossing = 4 contiguous white sensors incl. a centre one, weighted line position), odometry from encoders **if they tick**, otherwise from the PWM->speed model (dead band up to PWM 12, then linear to 1150 mm/s at 255; 30 ms first-order lag, integrated exactly) |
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
| `LAG_MS`, `VMAX`, `PWM_MIN` | 30 ms, 1150 mm/s, 12 | motor model: PWM <= 12 stalls, then linear to VMAX at 255 (366 rpm GB37Y3530, 66 mm wheel, 11.1 V). `to_pwm()` adds the 12-count offset (minimum-PWM compensation) so 70 mm/s is PWM 27, not 16. Dead reckoning and stop compensation use the same model |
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
covers. L298N: EN = PWM on D9/D10 (Timer2; the Servo library owns Timer5), zero command = brake (INx = INy,
EN high). Encoders: rising edges of channel A, rescaled from `ENC_TICKS_PER_WHEEL_REV` (placeholder 330)
to the core's 360/rev. EEPROM: `"SLRC"`, version, NX, NY, 80-byte map, checksum at 0..87 (saved
automatically on `DRY_DONE`, loaded at boot); QTR calibration at 128.. USB serial 115200 (mirrored to the
HC-05 on Serial3 at 9600): state changes with junction, heading and battery voltage; `m` prints the map,
`e` erases it, `r` prints sonar / Sharp / fused range, raw encoder counts and VBAT (calibration). LED
patterns: idle heartbeat, 2.5 Hz dry run, solid main run, 5 Hz waiting at the pit, long-on done, 10 Hz
error. Buzzer (active, on/off - `tone()` would take Timer2): chirp on every state change, 2 beeps done /
calibrated, 3 long beeps error/abort, a long double beep at boot without a stored map, 3 short beeps every
5 s when idle below 10.5 V.

**MANUAL** (`manual_bot.ino`): bytes from Serial1 (HC-05) and USB go to `manual_rx_byte`; 100 Hz
`manual_step`; both motors of a side get the same PWM (right side inverted in the HAL); coast on 0;
flywheel `analogWrite` on D8; feeder servo 20 deg rest / 110 deg push.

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
| `auto_bot` | 27 190 B (10 %) | 3 783 B (46 %; 1.9 KB is the planner's static work arrays) |
| `manual_bot` | 10 844 B (4 %) | 659 B (8 %) |

No warnings from the project sources with `--warnings all`.

## 8. Software-in-the-loop tests (`sim/sil2d`)

```bash
python3 sim/sil2d/test_manual_core.py     # 15 unit tests: parsing, clamping, mixing, slew, watchdog, feeder
python3 sim/sil2d/test_auto_core.py       # 8 API tests: struct ABI, map I/O, idle/abort, state names, debug
python3 sim/sil2d/run_sil.py              # dry run + main run for all 9 clone-A positions (~15 s)
python3 sim/sil2d/run_sil.py --variants   # + encoders, wheel mismatch (-4 %/+3 %), sensor noise, motor dead
                                          #   band 18 (encoders) / 14 (PWM model), fused HC-SR04 + Sharp
python3 sim/sil2d/run_sil.py --box 2,6 -v # one main run with the state trace
make -C firmware test                     # build + unit tests + run_sil
```

The harness (`world.py`) simulates a unicycle with the SPEC geometry and the 2016 motor model (|PWM| <= 12
-> 0, else (|PWM| - 12) / 243 x 1.15 m/s, 30 ms lag, optional per-wheel scale error and dead-band
mismatch), samples the 8 QTR sensors with
`arena_spec.qtr_reading` at their true positions (judges' marks via `arena_spec.set_marks([clone A,
CLONE_B], JEDI)` for the main runs only), raycasts the HC-SR04 (3 rays +-7.5 deg, 30 ms update; `range_sensor="fused"` emulates the HAL's Sharp
fusion: < 250 mm reported by the Sharp, never below 40 mm) against
the lane fence, target, gate panel (zero-thickness segment at y = 1.40) and both clone blocks, and attaches
a block when the gripper closes with its centre within +-25 mm of the grip centre. Clone A released over
the closed gate (bottom above `GATE_H`, footprint north of the panel) is "handed over"; overlapping the
panel is a failure. The gate is a segment pivoting about its centre `GATE_HINGE` (closed in the main run,
absent/open in the dry run); the robot footprint (deck, wheel band, sonar nose) pushing it rotates it, past
10 deg it snaps to +90. Manual-bot stand-in: collects clone A 4 s after the handover, fills the pit
(`pit_state = 'filled'`) 20 s after both the pickup and the gate opening. Collisions: separating-axis test
of the footprint against lane fence/target/blocks; gate contacts are only allowed in `PUSH_GATE`.
Pass criteria per main run: `DONE` within 300 s, clone A handed over north of the gate (lands at
y > 1.41 m), collected, then in the pit; gate opened by AUTO after the pickup (final +90 deg, contacts
only in `PUSH_GATE`); clone B on the floor within 30 mm of the Jedi junction; robot clear of
y = 0.60 +- 0.10 m; the core's recorded clone-A junction correct; no collisions; no wheel over the open
pit. Plots: `sim/sil2d/out/*.svg`, summary `sim/sil2d/out/results.json`, map `out/dry_run_map.bin`.

### Results (nominal model, no encoders; 2016 motor model, 2026-12)

Dry run (gate open, pit covered, no marks): `DRY_DONE` after 205 s, exported map = the arena's 131
reachable segments (0 missing, 0 extra), back on the red square within 1.3 mm, no collisions.

| Clone A | Result | Mission | Handover (lands at) | Gate first touch / open | Pit filled | Probes | Clone B on Jedi |
|---|---|---|---|---|---|---|---|
| (1,8) | PASS | 94.2 s | 34.7 s (0.006, 1.478) | 45.6 / 45.8 s | 65.8 s | 3 | 2.7 mm |
| (2,8) | PASS | 88.1 s | 28.8 s (0.008, 1.478) | 39.7 / 39.9 s | 59.9 s | 3 | 2.7 mm |
| (3,8) | PASS | 87.8 s | 28.5 s (0.008, 1.478) | 39.4 / 39.6 s | 59.6 s | 3 | 2.7 mm |
| (1,7) | PASS | 110.6 s | 51.2 s (0.007, 1.479) | 62.1 / 62.3 s | 82.3 s | 3 | 2.7 mm |
| (2,7) | PASS | 104.6 s | 45.3 s (0.008, 1.478) | 56.2 / 56.4 s | 76.4 s | 3 | 2.3 mm |
| (3,7) | PASS | 104.3 s | 45.0 s (0.008, 1.478) | 55.9 / 56.0 s | 76.1 s | 3 | 2.5 mm |
| (1,6) | PASS | 133.2 s | 73.8 s (0.005, 1.478) | 84.6 / 84.8 s | 104.8 s | 3 | 2.1 mm |
| (2,6) | PASS | 121.1 s | 61.8 s (0.008, 1.478) | 72.7 / 72.9 s | 92.9 s | 3 | 2.4 mm |
| (3,6) | PASS | 120.8 s | 61.5 s (0.008, 1.478) | 72.3 / 72.6 s | 92.6 s | 3 | 2.6 mm |

Every run: clone A dropped over the closed gate lands at y = 1.478 m; manual pickup 4 s later; gate open
(+90 deg) 0.2 s after the first touch, only in `PUSH_GATE`; robot parked at (1.50, 0.30) m facing W; no
collisions; no wheel over the open pit. Mission time includes the 8 s `WAIT_PICKUP` and ~13 s waiting at
the pit for the scripted manual bot. (1,6) is slower: clone A's sticker in column 1 forces the handover
approach down column 2. Robustness variants (clone A at (1,6), (2,7), (3,8), (1,8)): encoders, wheel
mismatch with/without encoders, QTR/US noise, motor dead band 18 with encoders (core compensates 12; runs
~20 % slower), dead band 14 on the PWM model alone, fused HC-SR04 + Sharp with noise: 7/7 dry runs exact,
28/28 main runs pass (45/45 in total with the nominal runs). Without encoders the dead band must be
calibrated to within about +-2 PWM counts (a real dead band of 15 already fails: the shortened handover creep
does not drop clone A clear of the gate panel). The hall encoders make this irrelevant - keep them connected.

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

