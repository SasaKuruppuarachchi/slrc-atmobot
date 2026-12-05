# AUTO (ATMoBOT) - buildable 2026 revision

The SLRC 2016 grid-follower rebuilt as a design you can make: **laser-cut 4 mm clear cast acrylic (perspex)**,
**3-D printed PETG** and purchased parts, with every joint, bearing, gear, guide and fastener modelled. The sim
interface is unchanged in form: links `chassis, wheel_l, wheel_r, arm, finger_l, finger_r`, every link STL in the
robot frame at the home pose, `visual_parts` that sum to the link STL.

**2026-12 layout change**: the drive axle sits 20 mm further forward under the chassis than in the first rebuild (and
the 2016 robot), so that the robot rests on its rear casters. The robot frame keeps its origin on the axle, so the
wheels stay at (0, +-75, 33) and every chassis / arm number is 20 mm smaller in x (decks x -100..80, casters
(-85, +-45), HC-SR04 / Sharp faces x 85, pivot (50, 0, 85), servo shaft (20, 0, 85), grip centre
(230, 0, 85)). The QTR-8RC stayed at x 85 (the 2-D SIL needs it there) and now has a PETG bumper in front of it; the
skid moved to x 60 with its lowest point at z 2.5 so that, tipped onto it, the QTR faces still clear the floor.

![iso](../../docs/img/cad_auto_bot_iso.png)
![side](../../docs/img/cad_auto_bot_side.png)
![shoulder](../../docs/img/cad_auto_bot_shoulder.png)
![gripper](../../docs/img/cad_auto_bot_gripper.png)
![underside](../../docs/img/cad_auto_bot_underside.png)

## Layout

```
cad/auto_bot/
  auto_bot.sc               native SolidCraft 0.44.1 design (250 bodies, named <link>_<part>, coloured)
  auto_bot.glb              light preview (decimated, metres, Y up, acrylic see-through)
  manifest.json             links, joints (+ hard/soft limits), colours, visual_parts, mass/COM, sensors, sim hints
  stl/<link>.stl            one mesh per link, robot frame, home pose (decimated); stl/parts/<link>__<group>.stl
  step/<link>.step          per link; step/auto_bot.step whole assembly
  interference.json         SolidCraft interference check at home and at the arm / gripper extremes
  fab/                      laser cutting, printing, fasteners: fab/README.md
cad/tools/auto_geom.py          single source of truth (numbers, plate outlines, gear / rack profiles)
cad/tools/fablib.py             shared with the tracked bot: plates, tab/T-slot edges, DXF, cut sheet, gears, GLB
cad/tools/build_auto_bot.py     -> SolidCraft batches + DXFs + fastener count + interference pose batches
cad/tools/auto_postprocess.py   -> print STLs, print list, manifest (masses from the CAD), GLB
cad/tools/auto_fab.py           -> nested cut sheet;   auto_interference.py -> interference.json
cad/tools/verify_auto.py        fabrication / mechanism / firmware / COM checks;  verify_cad.py: SPEC interfaces
```

## Key dimensions

SPEC = interface fixed by docs/SPEC.md (sim, firmware); DATUM = purchased part, to confirm on the real part;
DESIGN = chosen here. Robot frame, mm.

| Item | Value (mm) | Source |
|---|---|---|
| Wheels | dia 66 (O-ring tread), centres (0, +-75, 33), track 150; printed PETG cup wheel, rim 26 wide (y 62..88), tread of 4 O-rings y 63.5..86.5 | SPEC / DESIGN |
| Tyres | 4 x O-rings 57 x 3.5 NBR70 per wheel (AS568-229 equivalent) in grooves dia 59.0 (stretch 3.5 %), 1 mm deep, 3.8 wide (outer dia 66) | DATUM |
| Drive motors | 2 x Olimex MG-12V-1:100-DE (N20 12 V, 1:100, magnetic encoder), coaxial on the axle (x 0, z 33), gearbox face at \|y\| 68, can \|y\| 44..59, encoder board \|y\| 37.4..39 (5 mm behind the can) | DATUM (gearbox 12 x 10 x 9, can dia 12 / 10 flats x 15, encoder board 17.3 x 10.5 incl. its side 6-pin connector, 3 mm D shaft x 10, 2 x M1.6 9 apart) |
| Motor mount | PETG block x +-8.2 (flanges +-14.2), pocket 10.4 x 12.4 (+0.4 on the datum), 2 x M1.6 into the gearbox face, 2 x M3 + heat-set inserts into the lower deck; nests inside the wheel cup | DESIGN |
| Wheel hub | D bore dia 3.1 / flat 1.05, M3 x 6 grub on the flat at y 75 through a captive nut, tool access hole through the rim | DESIGN |
| Shaft overhang | tread centre y 75 is 7 mm outboard of the gearbox face (y 68): the motor sits inside the wheel cup | DESIGN |
| Decks | 180 x 130 x 4 clear acrylic, x -100..80, y +-65, bottoms z 20 / 60 (36 mm apart); wheel notches lower \|x\| <= 34, upper \|x\| <= 22 (\|y\| >= 60.5) | SPEC (thickness DESIGN) |
| Deck joints | front sensor plate (x 62.5..66.5) + 2 side walls (\|y\| 57..61, x 38..62.5, 5 mm ahead of the tyres): tab-and-slot + M3 T-slots into both decks; 2 printed rear columns (-56, +-56) with M3 x 50 through-bolts | DESIGN |
| Casters | Pololu #2692 (1 in POM ball, 29 mm tall, base dia 34, 3 x M3 on PCD 14) at (-85, +-45), ball on z 0; printed cups put the base face at z 29; base overhangs the deck rear edge to x -102 | SPEC / DATUM |
| Front skid | dia 20 PETG dome (sphere centre (60, 0, 12.5), trimmed flat at z 13 against the bracket), lowest point (60, 0, 2.5); M3 x 10 from the bracket top into an insert (the deck is notched above it). Tipped onto the skid the QTR faces clear the floor by 1.38 mm, the bumper by 3.21 mm | SPEC |
| QTR-8RC | Pololu #961: sensor faces z 5, centres x 85, 8 at 9.525; board 74.9 x 12.7 x 1.57 at x 75.1..87.8 (sensor row 2.8 from its front edge, header at the rear), z 6.7..8.27, on 2 legs of the front bracket (dia 2.18 holes at x 77.6, y +-34.95, 2.5 from the rear edge; M2 self-tap) | SPEC / DATUM (Pololu drawing) |
| Front bumper | PETG, part of the front bracket: front face x 91, y +-40, z 7..20 (7..16 in front of the Sharp, y -48.5..-5.5); first contact with walls and the gate panel; bottom 7 stays above the wheel-contact -> skid tipping line | DESIGN |
| HC-SR04 | transducer faces x 85, centre z 40, y +-13; board on 4 x 5 mm M2 spacers in front of the front plate (4 x M2); board holes ~+-21.0 x +-8.5 dia 2; front-plate holes dia 3.0 at +-20.75 x +-8.4 take either +-20.5 x +-8.3 or +-21.0 x +-8.5 | SPEC / DATUM |
| Sharp GP2Y0A41SK0F | face x 85, centre (y -27.5, z 23) under the right transducer; flange 44.5 long with rounded ends (holes 37 apart) at the back, 0.5 mm clear of the HC-SR04 header pins (which point down at y 0); on 2 x 5 mm M3 nylon spacers OD 7 (2 x M3) | SPEC / DATUM |
| Shoulder pivot | (50, 0, 85), stationary M5 x 75 (DIN 931) axle clamped by both shoulder plates; 2 x 625ZZ pressed into the printed arm hub, 34 mm apart | SPEC / DESIGN |
| Shoulder drive | MG996R shaft (20, 0, 85), case x -10.5..30.2, y -64.4..-27.4, z 75..95 (9 mm above the tyre top); PETG 24 T m1 gear (r 12) bolted (4 x M3 on PCD 14) to a separately bought aluminium disc horn dia 20..25 (the gear's flat dia 19 boss seats on either; a dia 25 horn still clears the sector by the 2 mm boss and arm plate R by 1.5 mm); PETG 36 T sector (r 18) on the arm hub; backlash 0.12; servo deg = -1.5 x arm deg | SPEC (joints_auto.h) |
| Arm stops | hard stops -15 / +98 deg: the upper M3 x 50 drive bolt (ISO 4762 socket head) carries a printed PETG stop sleeve dia 5 x 6 (bore 2.6, screwed on against the nut) running in an arc slot (r 11.5, 75..188 deg, width 5.4) of the left shoulder plate; firmware soft range -12..95 | DESIGN / joints_auto.h |
| Arm | 2 x 4 mm acrylic side plates (\|y\| 17..21) from the hub to the gripper head (x 171.6); L = 180 pivot -> grip centre (230, 0, 85); at GRIP -8 deg the grip centre is at x 228 | SPEC |
| Gripper | MG90S (shaft along +x at (y 0, z 85)) with a PETG 16 T m1 pinion (r 8) between two racks (pitch lines z 93 / 77, addendum 0.9); fingers on 4 x dia 4 steel rods (z 66 / 104); stops at gap 104 (cheeks) and 152 (rod end blocks); firmware 105..150 | SPEC (joints_auto.h) / DESIGN |
| Pads | 80 x 40 x 4 PETG, part of each finger, inner faces y +-70 at home (gap 140), x 190..270, z 65..105 | SPEC |
| Electronics | top deck: Mega 2560 + shield x -98..-44.7 along y (USB at -y, x -88.8..-76.8), TB6612FNG x -42..-21.7 y +-10.15 (clone 20.3 x 20.3; Pololu #713 is 15.2 x 20.3), rocker switch x 24..37 y 31.5..50.7; lower deck: 2 x LM2596 x -62..-41 (5 V y 1..44, 6 V y -44..-1) on M3 x 3 nylon spacers OD 7; 3S 2200 LiPo across the rear on the caster cups (x -99.5..-65.5, y +-53, z 33..58) | DESIGN |
| Envelope (home) | x -102 (caster bases) .. 270 (pads), chassis -102..91 (bumper), y +-88 (wheels; head +-86), z 0..109.3 | computed |
| Mass | **1.09 kg** (SPEC 0.85): chassis 0.843, arm 0.134, wheels 2 x 0.037, fingers 2 x 0.019 (CAD volumes x densities + datasheet masses + 35 g wiring) | computed |

## Centre of mass

Computed from the CAD (every body's volume and centre of mass from SolidCraft, PETG at 60 % of solid, datasheet
masses for the purchased parts, 35 g of wiring at (-10, 0, 45)). x < 0 = behind the axle: the robot stands on its
wheels and rear casters; x > 0: it leans forward onto the front skid (3 mm clearance).

| Pose | COM (mm) | Stands on |
|---|---|---|
| STOW (phi 90) | (-12.6, -2.6, 69.0) | casters |
| CARRY (phi 85, firmware ARM_CARRY), no block | (-11.3, -2.6, 69.0) | casters |
| phi 60, no block | (-4.8, -2.6, 66.9) | casters |
| home (phi 0) / GRIP (phi -8), no block | (2.9, -2.6, 53.5) / (2.8, -2.6, 51.4) | skid (arm out) |
| STOW + 80 g clone block | (-8.3, -2.4, 82.4) | casters |
| **CARRY (phi 85) + block** | **(-6.0, -2.4, 82.3)** | **casters** |
| phi 75 + block | (-1.4, -2.4, 81.5) | casters (marginal) |
| phi 60 + block (the old CARRY) | (5.1, -2.4, 78.8) | skid |
| DROP (phi 40) + block | (12.2, -2.4, 72.9) | skid |

So the robot drives on its casters with the arm stowed (13 mm margin) and while carrying a block at CARRY 85
(6 mm margin; the firmware's ARM_CARRY moved from 60 to 85 for this), and leans on the skid only with the arm out
(grabbing / dropping). Tipped onto the skid (x 60, lowest z 2.5) the robot pitches 2.4 deg: the QTR sensor faces then
clear the floor by 1.38 mm and the bumper (bottom z 7) by 3.21 mm (`verify_auto.py` fails below 1.0 mm).

## Design notes

* **Wheels and the N20 shaft load.** The N20 output shaft runs in a sintered bushing and is only 3 mm: the wheel
  is a cup open towards the robot, so the motor and its printed mount sit *inside* the wheel and the tread centre is
  only 7 mm outboard of the gearbox face (static ~3 N per wheel -> ~0.02 N m on the shaft). A conventional wheel on
  the shaft end would have ~20 mm of overhang. The hub engages 7 mm of the D shaft with a grub screw on the flat.
* **Shoulder bearings.** The M5 axle does not turn: it is clamped between the two shoulder plates through two
  printed sleeves that bear only on the 625ZZ inner races; the outer races sit in pockets at both ends of the printed
  arm hub (34 mm apart), and the arm side plates cover the pockets. No bearing blocks or shaft machining; the
  bearings sit on the plain shank of a DIN 931 bolt. Two M3 socket-head drive bolts tie plates, hub and sector; the upper
  one carries the printed hard-stop sleeve.
* **Gears.** Module 1, 20 deg involute profiles generated in `fablib.gear_points` / `rack_points` and inserted into
  SolidCraft from the same DXF text as the cut files; each gear is thinned 0.06 at the pitch circle (0.12 backlash
  per mesh). The rack addendum is 0.9 (below r sin^2 20 = 0.94) so the 16 T pinion has no root interference. The
  sector carries teeth only over 67..210 deg (the mesh range of -15..98 deg plus 1.5 teeth). Print gears at 0.15 mm.
* **Gripper guides.** Each finger (carriage + pad, one PETG part printed pad-down so the rod bores are vertical) runs
  on two dia 4 steel rods; the racks are separate flat-printed PETG bars pinned into the carriages and run in a
  window of the gripper head that backs them against the pinion's separating force.
* **Front.** The HC-SR04 header pins point down at y 0, so the Sharp sits under the right transducer (y -27.5; its 44.5 mm flange clears the header by 0.5 mm). Both
  stand 5 mm in front of the front plate on spacers; the plate's tongue (through a notch in the lower deck) carries
  the Sharp screws. The front bracket (under the lower deck, 3 x M3 into inserts) carries the skid, the QTR legs, a
  recess for the QTR cable, a pocket under the Sharp and the bumper. Solder the HC-SR04 leads (or bend its pins
  90 deg backwards): a straight Dupont housing would hit the bracket.
* **Cable routing.** Lower deck: a 24 x 76 window behind the bracket (QTR cable, sensor leads); front plate: windows
  for the Sharp JST plug and the HC-SR04 wires; top deck: two slots at x -43..-27, \|y\| 33..43 (encoder leads), one
  at x 39..58, y 36..48 (sensor leads), two windows under the arm (x -14..30 and 33..59, MG90S lead with a service
  loop round the pivot). The 36 mm between the decks is open at the sides except the side walls (x 38..62.5).

## Assembly notes

1. Laser-cut the plates and print the PETG parts (fab/README.md). Melt the 22 heat-set inserts (motor mounts 4, caster
   cups 10, front bracket 3, skid 1, gripper head lugs 4). Press the 625ZZ into the arm hub (test-fit ring first).
2. Lower deck: motor mounts (M3 x 8 from below); N20s into the pockets from behind, 2 x M1.6 x 4 through the front
   wall into the gearbox face; wheels (M3 nut into the hub trap, grub through the rim access hole onto the D flat).
   Caster bases onto the caster cups (3 x M3 x 6 from inside the base into the cup inserts), snap the ball housings
   on, cups onto the deck (2 x M3 x 8 from below). Bucks on 3 mm nylon spacers (OD 7). Front bracket with the QTR and the skid.
3. Front plate: HC-SR04 and Sharp on their spacers first, then the plate into the lower deck slots with its tongue
   through the notch, side walls into the deck and the front plate's side slots; T-slot screws from below.
4. Battery on the cups, strap round the battery and the top deck (slot at x -64). Columns, then the top deck onto
   all tabs; T-slot screws and the M3 x 50 column bolts.
5. Shoulder: MG996R through the right shoulder plate (4 x M3 x 12 + nuts), gear on the horn (4 x M3 x 12; centre the
   servo at 1500 us with the arm at phi 41.5 deg before fitting the horn: `q_at_center` in joints_auto.h), both
   plates into the top deck. Arm: plates + hub + sector + bearings + drive bolts (M3 x 50 / x 45 socket heads; the
   printed stop sleeve screwed onto the upper M3 x 50 inside the left plate's arc slot), M5 axle through plate R, sleeve, arm, sleeve, plate L, nyloc (snug).
6. Gripper: MG90S into the head (2 supplied screws), pinion on the trimmed horn hub (supplied screw), rods through
   the cheeks, fingers (racks pinned in) onto the rods at gap 140 with the pinion meshing, end blocks pressed + glued
   on the rod ends; head onto the arm plates (4 x M3 x 8 into the lug inserts).

## Regenerate

```bash
python3 cad/tools/build_auto_bot.py OUT          # OUT = a folder SolidCraft may write (its temp folder)
# SolidCraft MCP: new_design; batch {path: OUT/auto_build_1.json} ... _11.json (expected bodies 250);
# create OUT/auto_bot/{stl,step,parts,print_raw}; batch {path: OUT/auto_export.json}
# inspect_design {measure: true, sketches: false, timeline: false} -> save the reply as OUT/auto_body_props.json
# interference: batch {path: OUT/auto_pose_<pose>.json} for home, arm-15_gap104, arm-15_gap152, arm+98_gap104,
#   arm+98_gap152 (they move the arm / fingers / gears and back; do not save afterwards), save each reply, then
python3 cad/tools/auto_interference.py home=R1.json arm-15_gap104=R2.json ...        # -> interference.json
python3 cad/tools/process_stl.py OUT/auto_bot/stl cad/auto_bot/stl
python3 cad/tools/process_stl.py OUT/auto_bot/parts cad/auto_bot/stl/parts
cp OUT/auto_bot/step/*.step cad/auto_bot/step/; cp OUT/auto_bot/auto_bot.sc cad/auto_bot/
python3 cad/tools/auto_postprocess.py OUT/auto_bot OUT/auto_bodies.json OUT/auto_body_props.json
python3 cad/tools/auto_fab.py
python3 cad/tools/verify_cad.py && python3 cad/tools/verify_auto.py
```

`build_auto_bot.py OUT` also rewrites `fab/dxf/<plate>.dxf` and `fab/fasteners.json` in this folder. The SolidCraft
MCP server may only write into its own temp folder: export there and copy in.

## Open points (to confirm on the real parts)

* **N20 (Olimex MG-12V-1:100-DE)**: gearbox 10 x 12 (pocket 10.4 x 12.4), M1.6 holes 9 mm apart across the 12 mm
  side, shaft >= 10 mm; encoder board 17.3 x 10.5 modelled 5 mm behind the can (|y| 37.4..39) with its 6-pin side
  connector pointing +x: between the decks the plug has ~53 mm free in +x (to the front plate at x 62.5) and the
  74.8 mm between the two boards; confirm the connector side and the PPR on the real motor.
* **MG996R disc horn** (bought separately, dia 20..25, modelled 25): 4 x M3 on PCD 14 and face 2.5 mm above the
  spline top (else redrill the gear / add a washer). **MG996R / MG90S** flange heights and hole pitches (49.5 x 10, 27.8).
* **QTR-8RC** now from Pololu's #961 drawing (74.9 x 12.7, row 2.8 from the front edge, holes dia 2.18 at y +-34.95,
  2.5 from the rear edge); **LM2596** hole pattern (+-15 x +-8 diagonal); **HC-SR04** clone hole pattern
  (~+-21.0 x +-8.5; the dia 3.0 plate holes take +-20.5 x +-8.3 too) and transducer height (11.9); **TB6612** clone
  20.3 x 20.3 (a Pololu #713 15.2 x 20.3 also fits the space).
* **Pololu #2692** caster: 29 mm height, PCD 14 holes (from Pololu's drawing); the base screw heads must clear the
  ball (button heads, 0.15 mm).
* Battery height <= 26 mm (2 mm under the top deck at 25 mm).
* Print fits: 625ZZ seats (16.0), dia 3.9 rod press fits, dia 4.3 finger bores, O-ring grooves - print the test
  pieces first. Acrylic sheet thickness (4 mm +-0.3): see fab/README.md.
