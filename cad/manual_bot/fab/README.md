# MANUAL bot - fabrication files

All files are generated (`cad/tools/build_manual_bot.py`, `manual_postprocess.py`, `manual_fab.py`); edit
`cad/tools/manual_geom.py`, not the outputs.

## Laser-cut plates: 4 mm clear cast acrylic

![cut sheet](../../../docs/img/manual_cut_sheet.png)

| Plate | Qty | Size (mm) | Notes |
|---|---|---|---|
| `lower_deck.dxf` | 1 | 260 x 170 | wheel notches (\|y\| > 81.5 beside the wheels), 4 open motor slots (26 wide, \|y\| 44.5..81.5), 16 motor-clamp bolt holes, slots + T-slot holes for both cheeks and side walls, rear column holes, 8 L298N slots (radial, +-1 mm: the hole pitch is unpublished), 2 battery-strap slots, 2 lightening / cable windows (38 x 48, 32 x 48), battery-lead slot |
| `upper_deck.dxf` | 1 | 260 x 170 | front notch x 112..130, y -67..48 (claw arm, cheeks, lift servo, pivot nut), slots + T-slot holes for cheeks, side walls and launcher plates, Mega holes, rocker cut-out 32 x 25 (KCD4), 5 cable slots, window under the breech (70 x 36) |
| `cheek_l.dxf` | 1 | 62 x 80 | left claw cheek: M5 pivot hole, arc slot r 12 (57..128 deg) = lift hard stops -33 / +38, lead window; tabs + T-slots into both decks |
| `cheek_r.dxf` | 1 | 85 x 80 | right claw cheek: lift MG996R window 41.3 x 20.3 + 4 x dia 3.4 flange holes, lead window; tabs + T-slots into both decks |
| `side_wall.dxf` | 2 | 68 x 59 | identical; tabs + T-slots into both decks, cable window |
| `launcher_plate.dxf` | 2 | 86 x 43 | identical; sloped top edge (12 deg) carries the breech flange (3 mm tabs + T-slot), tabs + T-slot into the upper deck |
| `arm_plate_l.dxf` | 1 | 69 x 32 | dia 13 centre (the stationary M5 head turns inside), 2 hub screws + stop-pin screw at r 12, spacer bolts, head-lug screws, cable-tie holes |
| `arm_plate_r.dxf` | 1 | 69 x 32 | dia 7 centre (horn screw), 4 x dia 3.4 on PCD 14 to the MG996R aluminium horn, spacer bolts, head-lug screws |
| `manual_bot_cut_sheet.dxf` | - | 600 x 298 | all 10 pieces nested (4 mm gaps), layer `SHEET` = sheet outline (do not cut) |

* **Units mm, nominal geometry**, LINE/ARC/CIRCLE on layer `CUT`, part labels on layer `INFO` (do not cut). Total cut
  length 7.4 m, 900 cm2 of acrylic; fits one 600 x 300 mm sheet.
* **Kerf**: not compensated. A CO2 laser loses ~0.15 mm (0.1-0.2) on 4 mm cast acrylic: either offset by kerf/2 in
  the laser software (outlines out, holes and slots in) or cut as drawn - tab slots are drawn 4.2 wide (+0.2 play) and
  0.2 longer than their tabs.
* **Sheet thickness**: cast acrylic is 4 mm +-0.3. If yours is over 4.15 mm, raise `T` (and `SLOT_PLAY`) in
  `manual_geom.py` and regenerate. Use cast, not extruded, acrylic.
* T-slots are for M3 x 12 screws + M3 nuts: stem 3.2 x 10 deep, nut pocket 5.8 x 2.6 centred 6 mm from the edge.
* Holes: dia 3.4 M3 clearance, dia 5.2 M5 pivot. Do not press bearings or inserts into acrylic: they go into PETG.

## 3-D printed parts: PETG

| Part (`print/*.stl`) | Qty | Size (mm) | Orientation / settings | Filament each | Time each |
|---|---|---|---|---|---|
| `wheel.stl` | 4 | 80 x 80 x 35 | outer face (web) down, cup up, no supports; 0.2 mm, 4 perimeters, 30 %; 5 O-ring grooves (76 x 3.5); blind D bore 8.5 deep (25GA-370 shaft 9.8-11.5), grub 3 mm from the hub face; M3 nut slides into the hub trap; grub + access holes print horizontal | ~37 g | ~3.1 h |
| `motor_cap.stl` | 4 | 44 x 56 x 15 | top face down, half-bore up: no supports; 4 perimeters, 40 % | ~21 g | ~1.7 h |
| `motor_cradle.stl` | 4 | 44 x 56 x 15 | bottom face down, half-bore up: no supports; 4 perimeters, 40 %; 6 nut traps on the bed side | ~20 g | ~1.6 h |
| `rear_column.stl` | 2 | 10 x 10 x 51 | standing, 100 % | ~4.5 g | ~22 min |
| `pivot_sleeve.stl` | 1 | dia 7 x 4 | standing, 100 % (or a brass tube 7 / 5.2) | <0.5 g | ~8 min |
| `arm_hub.stl` | 1 | 32 x 32 x 6 | arm-plate face down, 625ZZ pocket up; 0.15 mm, 5 perimeters, 60 %; 2 inserts | ~4 g | ~20 min |
| `stop_sleeve.stl` | 1 | dia 5 x 10 | standing, 100 %; dia 5.0 (it is the lift hard-stop pin: check with calipers), 2.6 bore: the M3 x 16 self-taps into it | <0.5 g | ~8 min |
| `arm_spacer.stl` | 1 | 7 x 34 x 20 | flat, 100 % | ~5 g | ~26 min |
| `claw_head.stl` | 1 | 75 x 67 x 58 | front face down, lugs + servo strip up; the rack window bridges 77 mm (slow bridging, fan 100 %); 0.2 mm, 4 perimeters, 30 %; 8 inserts | ~41 g | ~3.4 h |
| `rod_end_block.stl` | 2 | 11 x 56 x 6 | flat, 100 %; press on the rod ends + CA | ~4.5 g | ~23 min |
| `pinion.stl` | 1 | 24 x 24 x 14 | gear face down, boss up; 0.15 mm, 100 % | ~6 g | ~28 min |
| `finger.stl` | 2 | 89 x 56 x 18 | pad outer face down (rod bores vertical): no supports; 4 perimeters, 25 % | ~24 g | ~2 h |
| `rack.stl` | 2 | 85 x 7 x 8 | front face down (teeth vertical prisms); 0.15 mm, 100 % | ~5 g | ~26 min |
| `breech.stl` | 1 | 111 x 74 x 114 | rear face down, barrel socket up: bores / sockets / motor pods are vertical walls; tree supports only under the hopper-socket ring; slots bridge 6.6 / 13 mm; 0.2 mm, 4 perimeters, 30 % | ~84 g | ~7 h |
| `feed_slider.stl` | 1 | 30 x 44 x 30 | +y face down (pin slot up), 3 perimeters, 15 %; sand the pushing face and the keel | ~19 g | ~1.6 h |
| `flywheel.stl` | 2 | dia 45 x 13.5 | rim face down, hub up; 0.15 mm, 100 % (balance); dia 1.9 bore = press fit on the dia 2 shaft | ~11 g | ~1 h |
| `pod_cap.stl` | 2 | 28 x 24 x 3 | flat, 100 % | ~2 g | ~9 min |

Total ~570 g PETG, ~48 h on a 0.4 mm nozzle (estimates from the part volumes in `print_list.json`, ~12 g/h). Print
the test pieces first: a 625ZZ seat ring (16.0), a dia 3.9 rod press-fit, a 25GA-370 clamp ring (25.2 / 24.6 bores),
one wheel O-ring groove section and the flywheel hub on a 130 motor. Gears and racks: module 1, 20 deg, 0.06 mm thinned
per gear (0.12 backlash per mesh) - check the mesh by hand before assembly.

## Fasteners (counted from the CAD, `fasteners.json`)

| Qty | Item | Where |
|---|---|---|
| 24 | M3 x 30 socket | motor clamps (cap + deck + cradle, nuts trapped in the cradles) |
| 24 | M3 x 12 button | T-slots (cheeks 4, side walls 4, launcher plates 4), lift MG996R flange 4, L298N modules 8 (3 mm nylon spacers OD 7) |
| 12 | M3 x 6 button | Mega standoffs 8, right arm plate to the lift horn 4 (tapped horn) |
| 10 | M3 x 8 button | arm plate to claw head lugs 4, claw MG996R flange to the head strip 4, arm hub 2 (all into heat-set inserts) |
| 8 | M3 x 5 button | 25GA-370 gearbox faces (2 per motor, counterbored in the clamp face plate) |
| 4 / 4 | M3 x 8 countersunk / M3 x 6 set screw | pinion boss to the claw horn / wheel grubs on the D flats |
| 2 / 2 / 1 / 1 / 1 | M3 x 60 socket / M3 x 45 socket (ISO 4762) / M3 x 16 button / M3 x 16 pan / M3 x 8 pan | rear columns / arm spacer / stop pin (self-taps into the printed sleeve) / claw horn screw through the pinion / lift horn screw |
| 56 + 1 | M3 nut, M5 nyloc | motor clamps 24, T-slots 12, L298N 8, lift flange 4, wheel traps 4, arm spacer 2, columns 2; pivot |
| 10 | M3 heat-set insert (M3 x 4, OD 4.2) | claw head lugs 4, servo strip 4, arm hub 2 |
| 6 + 2 + 1 + 1 | M2 x 8 / M2 x 20 / M2 x 18 / M2 x 4 pan | pod caps 4 + SG90 2 (self-tap); rack pins; feeder pin; SG90 horn |
| 1 + 2 | M5 x 25 DIN 931 + 2 M5 washers | claw pivot (head inside the arm, 625ZZ on the plain shank) |
| 8 / 4 | spacers / standoffs | M3 x 3 nylon OD 7 (L298N), M3 x 6 hex F-F (Mega); the stop pin is a printed sleeve (print list) |
| 4 | dia 4 x 63 steel rod | claw guides |
| 20 + 4 | O-rings | metric 76 x 3.5 (wheels, 5 each, stretch 2.6 %), 42 x 3.5 (flywheels, 2 each, stretch 2.4 %) |

Plus 1 x 625ZZ, the 50 x 46 acrylic or 50 mm uPVC tube (barrel 86 + hopper 80), an SR560 flyback diode, 1 hook-and-loop strap, foam tape, epoxy. Buy ~20 %
spare M3 screws and nuts.
