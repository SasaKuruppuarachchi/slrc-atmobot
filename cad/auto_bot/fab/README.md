# AUTO bot - fabrication files

All files are generated (`cad/tools/build_auto_bot.py`, `auto_postprocess.py`, `auto_fab.py`); edit
`cad/tools/auto_geom.py`, not the outputs.

## Laser-cut plates: 4 mm clear cast acrylic

![cut sheet](../../../docs/img/auto_cut_sheet.png)

| Plate | Qty | Size (mm) | Notes |
|---|---|---|---|
| `lower_deck.dxf` | 1 | 180 x 130 | caster cut-outs at the rear corners, wheel notches, front notch (front-plate tongue, Sharp, HC-SR04 header), slots + T-slot holes for the front plate and side walls, motor-mount / caster-cup / bracket / bucks / columns holes, 24 x 76 cable window |
| `upper_deck.dxf` | 1 | 180 x 130 | wheel notches, slots + T-slot holes for front plate, side walls and both shoulder plates, Mega holes, rocker cut-out 13 x 19.2, battery-strap slot, 3 cable slots, 2 windows under the arm |
| `front_plate.dxf` | 1 | 128 x 47 | sensor bulkhead: HC-SR04 4 x dia 3.0 at +-20.75 x +-8.4 (takes the +-20.5 x +-8.3 and the +-21.0 x +-8.5 board patterns), Sharp 2 x dia 3.4 on the tongue, Sharp-plug and HC-SR04 cable windows, side-wall slots |
| `side_wall.dxf` | 2 | 28.5 x 44 | identical (x 38..62.5, 5 mm ahead of the tyres); tabs into both decks + a tab into the front plate, 2 T-slots, window |
| `shoulder_plate_l.dxf` | 1 | 52 x 46 | M5 axle hole, arc slot = the arm's hard stops (-15 / +98 deg) |
| `shoulder_plate_r.dxf` | 1 | 98 x 46 | M5 axle hole, MG996R window 41.3 x 20.3 + 4 x dia 3.4 flange holes |
| `arm_plate.dxf` | 2 | 137.6 x 32 | identical; pivot dia 9 (sleeve clearance), 2 drive-bolt holes, 2 head-bolt holes, lightening slot, cable-tie holes |
| `auto_bot_cut_sheet.dxf` | - | 400 x 225 | all 9 pieces nested (4 mm gaps), layer `SHEET` = sheet outline (do not cut) |

* **Units mm, nominal geometry**, LINE/ARC/CIRCLE on layer `CUT`, part labels on layer `INFO` (do not cut). Total cut
  length 6.1 m, 519 cm2 of acrylic; fits one 400 x 300 mm sheet.
* **Kerf**: not compensated. A CO2 laser loses ~0.15 mm (0.1-0.2) on 4 mm cast acrylic: either offset by kerf/2 in
  the laser software (outlines out, holes and slots in) or cut as drawn - tab slots are drawn 4.2 wide (+0.2 play) and
  0.2 longer than their tabs, which gives a snug fit with typical kerf.
* **Sheet thickness**: cast acrylic is 4 mm +-0.3. If yours is over 4.15 mm, raise `T` (and `SLOT_PLAY`) in
  `auto_geom.py` and regenerate. Use cast, not extruded, acrylic (cleaner edges, fewer stress cracks round holes).
* T-slots are for M3 x 12 screws + M3 nuts: stem 3.2 x 10 deep, nut pocket 5.8 x 2.6 centred 6 mm from the edge.
* Holes: dia 3.4 M3 clearance, dia 2.4 M2, dia 5.2 M5 axle, dia 9 arm-plate pivot (the dia 7 sleeves pass).
  Do not press bearings or inserts into acrylic: they go into the PETG parts.

## 3-D printed parts: PETG

| Part (`print/*.stl`) | Qty | Size (mm) | Orientation / settings | Filament each | Time each |
|---|---|---|---|---|---|
| `wheel.stl` | 2 | 61 x 61 x 26 | outer face (web) down, cup up, no supports; 0.2 mm, 4 perimeters, 30 %; M3 nut slides into the hub trap; grub + access holes print horizontal | ~28 g | ~2.3 h |
| `motor_mount.stl` | 2 | 28 x 27 x 18 | deck face down; N20 pocket bridges 10.4 mm; 4 perimeters, 40 %; 2 inserts | ~5 g | ~25 min |
| `caster_cup.stl` | 2 | 38 x 39 x 9 | top plate down; 4 perimeters, 40 %; 5 inserts (3 caster + 2 ears) | ~5 g | ~25 min |
| `front_bracket.stl` | 1 | 51 x 80 x 13 | deck face down, QTR legs and bumper up; **support from the bed under the Sharp pocket** (35 x 20 x 4 mm: the only part that needs one); 30 %; 3 inserts. Carries the skid, the QTR-8RC and the front bumper (x 91, z 7..20) | ~18 g | ~91 min |
| `skid_dome.stl` | 1 | 20 x 20 x 10.5 | flat face down, 100 % (wear part, POM/PTFE optional); 1 insert | ~3 g | ~15 min |
| `rear_column.stl` | 2 | 9 x 9 x 36 | standing, 100 % | ~2.5 g | ~12 min |
| `servo_gear.stl` | 1 | 26 x 26 x 10 | tooth face down, boss up; **0.15 mm layers**, 100 % | ~4 g | ~22 min |
| `arm_hub_sector.stl` | 1 | 36 x 36 x 34 | sector face down, hub up; 0.15 mm, 5 perimeters, 60 %; press 2 x 625ZZ (seats 16.0) | ~27 g | ~2.3 h |
| `sleeve_r.stl`, `sleeve_l.stl` | 1 + 1 | dia 7 x 14.4 / 8 | standing, 100 % (or brass tube 7/5.2) | <0.5 g | ~10 min |
| `gripper_head.stl` | 1 | 80 x 46 x 42 | front face down, lugs up; the rack-window ceiling bridges 27 mm (slow bridges, fan 100 %); 30 %; 4 inserts | ~30 g | ~2.5 h |
| `rod_end_block.stl` | 2 | 10 x 46 x 6 | flat, 100 %; press on the rod ends + CA | ~3 g | ~17 min |
| `stop_sleeve.stl` | 1 | dia 5 x 6 | standing, 100 %; bore printed 2.6: screw it onto the upper M3 x 50 drive bolt against the nut (self-threads and locks); it runs in the left shoulder plate's arc slot (hard stops -15 / +98 deg) | 0.1 g | ~8 min |
| `pinion.stl` | 1 | 19 x 19 x 11.5 | gear face down, hub up; 0.15 mm, 100 % | ~3 g | ~15 min |
| `finger.stl` | 2 | 94 x 46 x 16 | pad (outer face) down, carriage up (vertical rod bores); 4 perimeters, 25 %; ream bores to 4.2 if tight | ~17 g | ~1.4 h |
| `rack.stl` | 2 | 84 x 6 x 6 | front face down (teeth are vertical prisms); 0.15 mm, 100 % | ~3 g | ~16 min |

Total ~214 g PETG, ~18.2 h on a 0.4 mm nozzle (estimates from the part volumes in `print_list.json`, ~12 g/h). Print
the test pieces first: a 625ZZ seat ring (16.0), a dia 3.9 rod press-fit, an O-ring groove section. Gears and racks:
module 1, 20 deg, 0.06 mm thinned per gear (0.12 backlash per mesh) - check the mesh by hand before assembly.

## Fasteners (counted from the CAD, `fasteners.json`)

| Qty | Item | Where |
|---|---|---|
| 20 | M3 x 12 button | T-slots (front plate 5, side walls 4, shoulder plates 3), MG996R flange 4, gear to horn 4 |
| 15 | M3 x 8 button | motor mounts 4, caster cups 4, front bracket 3, gripper head lugs 4 (all into heat-set inserts) |
| 14 | M3 x 6 button | Mega standoffs 8, casters 6 (from inside the base into the cup inserts) |
| 5 | M3 x 10 button | LM2596 modules 4, skid dome 1 (from the bracket top) |
| 2 | M3 x 16 button | Sharp |
| 1 + 3 | M3 x 45 + M3 x 50 socket (ISO 4762) | arm drive bolts (the upper x 50 carries the printed stop sleeve); rear column through-bolts 2 |
| 2 | M3 x 6 set screw | wheel hubs |
| 1 | M3 x 8 (supplied) | MG996R horn |
| 28 + 1 | M3 nut, M5 nyloc | T-slots 12, MG996R 4, Sharp 2, bucks 4, drive bolts 2, columns 2, wheel traps 2; axle |
| 22 | M3 heat-set insert (M3 x 4, OD 4.2) | motor mounts 4, caster cups 10, front bracket 3, skid 1, head lugs 4 |
| 4 + 4 | M2 x 16 + M2 nut | HC-SR04 |
| 2 + 3 + 4 | M2 x 20 self-tap, M2 x 8, M1.6 x 4 | rack pins; MG90S (supplied) + QTR; N20 gearbox faces |
| 1 + 2 | M5 x 75 DIN 931 (plain shank >= 50) + 2 M5 washers | shoulder axle |
| 4 / 4 / 2 / 4 | spacers / standoffs | M2 x 5 nylon OD 4 (HC-SR04), M3 x 3 nylon OD 7 (bucks), M3 x 5 nylon OD 7 (Sharp), M3 x 6 F-F brass hex (Mega) |
| 4 | dia 4 x 58 steel rod | gripper guides |
| 8 | O-ring 57 x 3.5 NBR70 (AS568-229 equivalent) | tyres (4 per wheel, grooves dia 59.0, 3.5 % stretch) |

Plus 2 x 625ZZ, 1 hook-and-loop strap, foam tape. Buy ~20 % spare M3 screws and nuts.
