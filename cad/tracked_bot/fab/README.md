# TRACKED bot - fabrication files

All files are generated (`cad/tools/build_tracked_bot.py`, `tracked_postprocess.py`, `tracked_fab.py`); edit
`cad/tools/tracked_geom.py`, not the outputs. 2026 redesign: Pololu 30T tracks, staggered coaxial N20 drives,
TB6612FNG, front gripper on the tall side panels; Arduino Mega on standoffs on the deck (follow-up: lower
centre of mass), the old top plate replaced by a small mast bridge.

## Laser-cut plates: 4 mm clear cast acrylic

![cut sheet](../../../docs/img/tracked_cut_sheet.png)

| Plate | Qty | Size (mm) | Notes |
|---|---|---|---|
| `side_panel.dxf` | 2 | 116 x 36 | identical: the right panel is the left one turned 180 deg about Z. Gearbox window 10.2 x 12.2 + 2 clamp holes at one end (the drive end), dia 3.4 for the idler shoulder bolt at the other, 2 tabs + T-slot down into the belly plate, 2 tabs + 2 T-slots up into the deck |
| `deck.dxf` | 1 | 120 x 128 | covers both tracks: slots and holes for the side panels and both walls, 4 x dia 3.4 for the Arduino Mega standoffs (between the walls), wire holes dia 10; the wings over the tracks carry the 2 LM2596, the MPU-6050 and the HC-05 |
| `wall_l.dxf` | 1 | 120 x 83 | tall left side panel: deck tabs + 3 T-slots, mast-bridge slot + T-slot, slanted roof edge, cable window just above the deck, arm pivot dia 3.2 and the **arc slot of the arm hard stops** (r 9.5, -12..+44 deg), 2 x dia 3.4 at the rear for the tail arm |
| `wall_r.dxf` | 1 | 120 x 83 | tall right side panel: as the left one, but with the **MG90S window** 23.4 x 12.8 and its 2 flange holes (dia 2.2, 27.8 apart) instead of the arc slot; 2 x dia 3.4 at the rear for the tail arm |
| `mast_bridge.dxf` | 1 | 38 x 76 | front bridge between the wall tops (z 85..89): sonar-mast slots, sonar cable slot; replaces the old 112 x 76 top plate |
| `roof_bridge.dxf` | 1 | 80 x 36 | rocker switch 13.2 x 19.4, 12 mm button, 5 mm LED, 12 mm buzzer, wire hole |
| `sonar_mast.dxf` | 1 | 52 x 45 | HC-SR04: 2 x dia 16.5 transducer holes, 4 x dia 3.0 (fits +-20.5 x +-8.3 and +-21.0 x +-8.5 boards), header slot |
| `belly_plate.dxf` | 1 | 60 x 97 | battery floor + TB6612; slots for the side-panel tabs, 2 screws from below, wire slot |
| `tracked_bot_cut_sheet.dxf` | - | 400 x 232 | all 9 pieces nested (4 mm gaps), layer `SHEET` = sheet outline (do not cut) |

* **Units mm, nominal geometry**, LINE/ARC/CIRCLE entities on layer `CUT`; part labels on layer `INFO`
  (do not cut). Total cut length 5.2 m, 445 cm2.
* **Kerf**: the files are not kerf-compensated. On a CO2 laser 4 mm cast acrylic loses ~0.15 mm (0.1-0.2) of
  width; either apply an offset of kerf/2 in the laser software (outlines out, holes and slots in), or cut as drawn:
  tab slots are drawn 4.2 mm wide (+0.2 play) and 0.2 mm longer than their tabs, which gives a snug fit with typical
  kerf. The **gearbox window** (10.2 x 12.2 for a 10 x 12 N20 gearbox) should stay snug: cut it as drawn.
* **Sheet thickness**: cast acrylic is 4 mm +-0.3. Measure the sheet; if it is over 4.15 mm, widen the slots by
  setting `T` (and `SLOT_PLAY`) in `tracked_geom.py` and regenerate.
* T-slots are for M3 x 12 screws + standard M3 nuts (5.5 AF x 2.4): stem 3.2 x 10 deep, nut pocket 5.8 x 2.6 centred
  6 mm from the edge.
* Holes: dia 3.4 for M3 clearance, dia 3.2 for the arm axle (close fit).

## 3-D printed parts: PETG

| Part (`print/*.stl`) | Qty | Size (mm) | Orientation / settings | Filament each | Time each |
|---|---|---|---|---|---|
| `motor_cradle.stl` | 2 | 24 x 16 x 7.5 | flat bottom down, pocket up, no supports, 40 % gyroid; 4 x M3 heat-set inserts (2 from the panel side, 2 from the top) | ~1.2 g | ~10 min |
| `motor_cap.stl` | 2 | 24 x 16 x 8 | top face down, pocket up, no supports, 40 % | ~1.5 g | ~10 min |
| `arm.stl` | 1 | 57 x 31 x 67 | hub + 24 T sector + rails + gripper head in one part: stop-disc end down (hub axis vertical), tree supports under the head housing only; 0.16 mm layers, 4 perimeters, 40 %; 1 heat-set insert (stop pin), 2 x 623ZZ pressed into the hub ends | ~19 g | ~2 h |
| `servo_gear.stl` | 1 | 18 x 18 x 6 | 16 T, module 1: counterbore face down; 0.12 mm layers, 100 % | ~1.2 g | ~10 min |
| `pinion.stl` | 1 | 18 x 18 x 6.2 | 16 T, module 1: counterbore face down; 0.12 mm layers, 100 % | ~1.2 g | ~10 min |
| `rack.stl` | 2 | 45 x 6.8 x 5.6 | on its side, teeth profile up, 0.12 mm layers, 100 % | ~1.4 g | ~10 min |
| `finger_l.stl`, `finger_r.stl` | 1 + 1 | 30 x 73 x 7 / 30 x 53 x 7 | pad face down, no supports, 40 %; glue 1 mm rubber to the pads | ~3.8 / 3.0 g | ~20 min |
| `head_cover.stl` | 1 | 31 x 41 x 3 | flat, 100 % | ~4.7 g | ~30 min |
| `tail_arm.stl` | 2 | 51 x 51 x 5 | rear anti-tip tail (wheelie bar), one per wall: flat, wall side down, no supports; 4 perimeters, 60 % gyroid; the right arm is the left one flipped | ~2.7 g | ~16 min |

Total ~46.9 g PETG, ~5 h of printing (0.4 mm nozzle, ~10 g/h); estimates from the part volumes in
`print_list.json`. Bearing seats are drawn 10.0 mm: print one test ring and add 0.05-0.15 mm if the 623ZZ does not
press in by hand. Gear teeth have 0.12 mm backlash (module 1, 20 deg).

## Fasteners (counted from the CAD, `fasteners.json`)

| Qty | Item | Where |
|---|---|---|
| 26 | M3 x 12 button head | all T-slot joints (deck, belly, walls, mast bridge, roof, mast) + motor clamp caps (4) + tail arms (4, through the walls, nuts inside) |
| 8 | M3 x 6 button head | Arduino Mega standoffs (4 from below the deck, 4 through the board) |
| 4 | M3 x 10 button head | motor cradles to the side panels (into heat-set inserts) |
| 1 | M3 x 10 set screw (grub) | arm hard-stop pin |
| 1 | M3 threaded rod, 84 mm + 2 nyloc nuts | arm axle |
| 2 | Pololu M3 shoulder bolt, 12 mm thread (+ washer + nut, in the track set) | idlers |
| 2 | M3 nylon spacer 3 mm (ID 3.2-3.3) | idler offset |
| 26 | M3 hex nut (incl. 2 Pololu + 2 nyloc) | T-slots (18), tail arms (4), idler bolts (2), arm axle (2) |
| 4 | M3 washer | arm hub (2), idler bolts (2, Pololu) |
| 9 | M3 heat-set insert (M3 x 4, OD 4.2) | motor cradles (8), arm stop pin (1) |
| 4 | M3 x 10 F-F hex standoff | Arduino Mega on the deck (10 mm: room for the wires under the board) |
| 2 + 2 | M2 x 10 pan head + M2 nut | HC-SR04 behind the mast |
| 8 | M2 x 8 pan head | MG90S flange (2, + 2 M2 nuts), SG90 flange (2, supplied), head cover (2), rack pins (2) |
| 2 | M2 x 4 pan head (supplied with the servos) | horn screws through the servo gear / pinion |

Plus 2 x 623ZZ bearings, hook-and-loop pad under the battery, foam tape. Buy ~20 % spare M3 nuts and screws.
