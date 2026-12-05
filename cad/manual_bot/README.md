# MANUAL - buildable 2026 revision

The SLRC 2016 Bluetooth-piloted 4WD skid-steer robot (claw + ping-pong ball launcher) rebuilt as a design you can make:
**laser-cut 4 mm clear cast acrylic (perspex)**, **3-D printed PETG** and purchased parts, with every joint, bearing,
gear, guide, clamp and fastener modelled. All SPEC interfaces of `docs/SPEC.md` s.2 are kept (only the deck thickness
changed, 3 -> 4 mm), and the sim interface is the same: links `chassis, wheel_fl/fr/rl/rr, claw_arm, claw_finger_l,
claw_finger_r`, every link STL in the robot frame at the home pose (claw psi = 0, gap 150), `visual_parts` that sum to
the link STL. Built the same way as the AUTO bot (`cad/auto_bot/README.md`).

![iso](../../docs/img/cad_manual_bot_iso.png)
![side](../../docs/img/cad_manual_bot_side.png)
![claw](../../docs/img/cad_manual_bot_claw.png)
![launcher](../../docs/img/cad_manual_bot_launcher.png)
![underside](../../docs/img/cad_manual_bot_underside.png)

## Layout

```
cad/manual_bot/
  manual_bot.sc             native SolidCraft 0.44.1 design (351 bodies, named <link>_<part>, coloured)
  manual_bot.glb            light preview (decimated, metres, Y up, acrylic see-through)
  manifest.json             links, joints (+ hard/soft limits), colours, visual_parts, mass/COM, launcher data, sim hints
  stl/<link>.stl            one mesh per link, robot frame, home pose (decimated); stl/parts/<link>__<group>.stl
  step/<link>.step          per link; step/manual_bot.step whole assembly
  interference.json         SolidCraft interference check: home, claw at both hard stops x both rack stops, feeder push
  fab/                      laser cutting, printing, fasteners: fab/README.md
cad/tools/manual_geom.py          single source of truth (numbers, plate outlines, launcher frame, gear / rack profiles,
                                  ball-path check)
cad/tools/build_manual_bot.py     -> SolidCraft batches + DXFs + fastener count (+ threaded pairs) + interference poses
cad/tools/manual_postprocess.py   -> print STLs, print list, manifest (masses / COM from the CAD), GLB
cad/tools/manual_fab.py           -> nested cut sheet;   manual_interference.py -> interference.json
cad/tools/verify_manual.py        fabrication / mechanism / firmware / interference / COM checks; verify_cad.py: SPEC
```

## Key dimensions

SPEC = interface fixed by docs/SPEC.md (sim, firmware); DATUM = purchased part, to confirm on the real part;
DESIGN = chosen here.

| Item | Value (mm) | Source |
|---|---|---|
| Wheels | dia 85 (O-ring tread), centres (+-80, +-100, 42.5): wheelbase 160, track 200; printed PETG wheel, rim 35 wide (y 82.5..117.5), cup open towards the robot | SPEC / DESIGN |
| Tyres | 5 x metric 76 x 3.5 NBR O-rings per wheel on a dia 78.0 groove root (stretch 2.6 %, tread dia 85) at y 86 / 93 / 100 / 107 / 114 | DATUM (sourced) |
| Drive motors | 4 x 25GA-370 12 V 300 rpm, coaxial with the axles; gearbox face at \|y\| 101, gearbox dia 25 x 19, can dia 24.4 x 31, body \|y\| 48..101; 4 mm D shaft 9.8-11.5 from the gearbox face (Seeed drawing; CAD uses 9.8) | DATUM (sourced) |
| Motor clamps | PETG cap (above the lower deck) + cradle (below) clamp the deck and the motor (bores 24.6 / 25.2, 0.5 mm clamp gap beyond the deck), 6 x M3 x 30 each, 2 x M3 x 5 into the gearbox face; the clamp nests inside the wheel cup | DESIGN |
| Wheel hub | 4 mm D bore (r 2.05, flat 1.55), blind to y 112.5 (takes an 11.5 shaft); M3 x 6 grub on the flat at y 107 through a captive nut; a 9.8 shaft (y 101..110.8) is engaged 6.8 mm (y 104..110.8) with the grub fully on it; clamp face plate 2.5 thick | DESIGN |
| Decks | 260 x 170 x 4 clear acrylic, x -130..130, y +-85, bottoms z 40 / 95; lower deck cut to \|y\| 81.5 beside the wheels with open motor slots; upper deck front notch x 112..130, y -67..48 | SPEC (thickness DESIGN) |
| Deck joints | 2 claw cheeks (front), 2 side walls (\|y\| 77..81, x -34..34), 2 printed rear columns (-122, +-62) with M3 x 60 through-bolts; tab-and-slot + M3 T-slots | DESIGN |
| Claw pivot | axis \|\| Y at (130, 0, 100) | SPEC |
| Lift drive | MG996R direct drive: aluminium disc horn dia 20 (seat takes 20-25; bought separately) (y -23..-21) bolted with 4 x M3 to the right arm plate; servo case x 119.8..160.5, y -66.4..-29.4, flange on the right cheek's outer face (y -37.4) | SPEC (joints_manual.h) / DATUM |
| Second support | 625ZZ in the printed left hub (y 22..27) on a stationary M5 x 25 DIN 931 (head inside the arm, washer on the inner race, PETG sleeve, left cheek y 31..35, nyloc) | DESIGN |
| Lift stops | hard stops -33 / +38: M3 x 16 self-tapping into a printed PETG sleeve dia 5 x 10 (bore 2.6) at r 12 (local 90 deg) in an arc slot (57..128 deg) of the left cheek; firmware -30..35 | joints_manual.h / DESIGN |
| Claw arm | 2 x 4 mm acrylic plates (\|y\| 17..21) from the pivot (r 16 end) to the head (x 182.6) + printed spacer (x 146..153); L = 120 pivot -> grip centre (250, 0, 100) | SPEC |
| Claw drive | MG996R along +x (case x 153.6..190.6, z 89.8..130.5), aluminium horn + PETG 20 T m1 pinion (r 10, boss with 4 x M3 countersunk); racks pitch lines z 110 / 90 (addendum 1.0) | SPEC (CLAW_R_PINION 10) |
| Claw guides | 4 x dia 4 steel rods (x 205.5, z 77 / 123, \|y\| 25.5..88.5); carriages \|y\| gap/2-14..gap/2+4; stops: carriages on the head cheeks at gap 103, on the rod end blocks at 157 | DESIGN / joints_manual.h |
| Pads | 70 x 50 x 4 PETG, part of each finger, x 215..285, z 75..125, inner faces y +-75 at home (gap 150) | SPEC |
| Barrel | bore u -150..0 (launcher frame: u along the axis from the muzzle): printed breech bore dia 44 (u -150..-86) + clear acrylic tube 50 x 46 or 50 mm uPVC (ID ~45.5) (u -86..0) in a printed socket (ID 50.4); pitch 12 deg, muzzle centre (60, 0, 180) | SPEC / DATUM (tube) |
| Flywheels | 2 x 50 mm PETG (2 x 42 x 3.5 O-rings each, stretch 2.4 %) pressed 6.5 mm onto the 2 x 8 shafts of the 130 motors, axes perpendicular to the barrel at u -110, y +-43.25 -> 3.5 mm squeeze on the 40 mm ball; motors in printed pods below the wheels | DESIGN |
| Feeder | SG90 (shaft at u -156.1, w -13.5, y -32.5) scotch yoke: horn pin r 14 drives a PETG slider (face u -154 at rest, -134.2 pushed, stroke 19.8) whose top closes the hopper while pushed | DESIGN / joints_manual.h (FEED 20 / 110) |
| Hopper | 50 x 46 tube, 80 long, on the breech at u -132 (perpendicular to the barrel): 2 balls + 1 in the chamber | DESIGN |
| Electronics | lower deck: 3S LiPo along x (x -62..43, z 45..70, strap), 2 x L298N (-22, +-45) on 3 mm nylon spacers OD 7 (deck holes slotted +-1 mm: hole pitch unpublished), fuse + XT60; upper deck: Mega (along x, x 2..103.6, under the barrel), HC-05, D4184 MOSFET module 35 x 16 + SR560 flyback diode, XL4015 (room for the 65 x 37 board at x 42..107, y -84..-47), KCD4 rocker in a 32 x 25 cut-out | DESIGN / DATUM (sourced) |
| Envelope (home) | x -130 .. 285 (pads), y +-117.5 (wheels), z 0 .. 260.5 (hopper top) | computed |
| Mass | **2.24 kg** (SPEC ~1.9): chassis 1.764, claw_arm 0.189, wheels 4 x 0.059, fingers 2 x 0.028 (CAD volumes x densities + datasheet masses + 60 g wiring) | computed |

## Design notes (why it is built this way)

* **Wheels and the motor shaft load.** The axle (z 42.5) lies in the lower deck plane, so the motors pass through open
  slots in the deck and are held by a printed split clamp (cap above, cradle below, the deck sandwiched between them,
  bolts through all three). Beyond the deck the two halves clamp the gearbox with a 0.5 mm gap and 2 more bolts, and a
  face plate takes 2 x M3 into the gearbox face. The wheel is a printed cup with the clamp nesting inside it, so the tread
  centre (y 100) is *inboard* of the gearbox face (y 101): the wheel load enters the 4 mm shaft 3..10 mm from the gearbox
  bearing (~5 N per wheel static -> ~0.04 N m), against ~25-30 mm of overhang for a purchased 85 mm wheel on a hex
  coupler. Tyres are 5 O-rings per wheel (cheap, replaceable, grippy), like the AUTO bot. A purchased 85 x 35 wheel with
  a 4 mm coupler still fits the same clamp if preferred (the clamp face plate stays; wheel outboard of y 104).
* **Claw lift.** The MG996R horn is bolted straight to the right arm plate on the pivot axis (direct drive, + = up,
  1 servo degree per psi degree). The far side runs a 625ZZ on a stationary M5 bolt clamped to the left cheek (head
  inside the arm, washer and sleeve bearing only on the inner race), so the servo's output bearing no longer carries
  the whole arm moment. Static lift torque with the cube at the worst preset: 0.25 N m (27 % of the MG996R stall).
  The upper deck is notched x >= 112 so the arm's round end and the cheeks clear it; the cheeks are vertical plates
  tabbed into both decks.
* **Claw gripper.** The AUTO gripper scaled to MG996R / 20 T: one pinion between two opposed racks (left rack above,
  teeth down; right rack below, teeth up), fingers on dia 4 steel rods (L/D of the carriage bushings 4.5), racks backed
  by the head's rack window. The pinion is bolted to the aluminium disc horn through its boss with countersunk screws
  (the 20 T root circle is too small for screw heads in the gear face). The cube sits against the head front (x 215):
  its centre is 145 mm from the pivot, used for the COM and torque numbers. Below psi ~ -30 the pad tips touch the floor
  (hard stop -33 only matters with the robot lifted).
* **Launcher and ball path.** Everything on the launcher is designed in a frame along the barrel (u forward along the
  12 deg axis, w perpendicular). Ball 1 rests against the slider face at u -134 (it rolls back on the 12 deg floor),
  11.6 mm clear of the tyres; a push (SG90 20 -> 110 deg, scotch yoke r 14, stroke 19.8) carries it to u -114.2, 8.2 mm
  past first tyre contact, and the flywheels (axes at u -110, 3.5 mm squeeze) throw it up the bore. While pushed, the
  slider's top (30 wide) closes the hopper outlet (24 mm opening left < 40): ball 2 rests on it and only drops into the
  chamber when the slider returns -> exactly one ball per push. Hopper and barrel are the same purchased tube.
  Flywheels must spin in opposite directions (motor polarity).
* **Structure and wiring passages.** 4 mm decks are tied by the two claw cheeks, two side walls and two rear columns.
  Cable routes: open motor slots + 2 lower-deck windows (motor leads to the L298Ns), lower-deck slot in front of the
  battery (battery / fuse leads), 5 upper-deck slots (L298N + buck to the Mega, launcher motors + SG90 to the MOSFET
  module / Mega, lift-servo lead), window under the breech, lead windows in both cheeks, cable-tie holes along the left
  arm plate for the claw-servo lead (service loop round the pivot).

## Centre of mass

Computed from the CAD (body volumes x densities, datasheet masses for purchased parts, 60 g wiring at (-10, 0, 75)),
claw links rotated about the pivot; the cube (80 g, 120 mm) sits against the head front. Support polygon: x +-80,
y +-100 (wheel contacts). Margin = shortest distance from the COM to the polygon edge.

| Pose | Mass | COM (x, y, z) | Margin |
|---|---|---|---|
| home psi 0 | 2.24 kg | (18.8, -2.3, 74.9) | 61 mm |
| PICK psi -25 | 2.24 kg | (18.3, -2.3, 72.2) | 62 mm |
| CARRY psi 30 | 2.24 kg | (17.8, -2.3, 78.0) | 62 mm |
| home + cube | 2.32 kg | (27.6, -2.3, 75.8) | 52 mm |
| PICK + cube | 2.32 kg | (26.7, -2.3, 71.0) | 53 mm |
| CARRY + cube | 2.32 kg | (26.0, -2.3, 81.3) | 54 mm |

It was checked while laying the robot out: the battery and the launcher (0.25 kg) sit behind the centre to balance the
claw (0.25 kg at ~x 180); the COM stays 52+ mm inside the front axle and ~75 mm high (forward tip-over needs a 35 deg
slope or ~0.7 g of braking with the cube held). The front axle carries 62 % of the weight (67 % with the cube).

## Interference

`interference.json` (SolidCraft `inspect.interference`, 351 bodies): home, psi -33 / +38 each with the fingers at both
rack stops (gap 103 / 157), and the feeder pushed. **Residual overlaps: none in all six poses, no unchecked pairs.**
Intended overlaps (93 pairs, 97 with the feeder pushed), listed by reason: screws in their nuts / standoffs (57), M3
face screws in the tapped gearbox faces (8), rods pressed into the head and end blocks (8), M2 self-tapping screws in
their pilots (pod caps, SG90, rack pins, feeder pin, stop-pin screw in its printed sleeve), horn screws into the servo splines (4), grub screws in their
nuts (4), flywheel hubs pressed on the motor shafts (2), and in the push pose the ball squeezed by the 4 flywheel
O-rings. Screw-into-part pairs are only accepted if `build_manual_bot.py` recorded them (`fab/fasteners.json ->
threaded_into`).

## Assembly notes

1. Laser-cut the plates, print the PETG parts (fab/README.md, incl. the dia 5 stop sleeve). Melt the 10 heat-set
   inserts (claw head 8, arm hub 2).
   Press the 625ZZ into the arm hub, the O-rings onto the wheels (5) and flywheels (2), the flywheels onto the 130 motor
   shafts.
2. Lower deck: battery strap through its slots; L298Ns on 3 mm nylon spacers (M3 x 12 from below); fuse holder on
   foam tape. Motors: cradles under the deck, motors into the slots, caps on top, M3 x 30 through cap + deck + cradle
   into the trapped nuts, 2 x M3 x 5 into each gearbox face; then the wheels (nut into the hub trap, grub through the
   rim access hole onto the D flat).
3. Cheeks and side walls into the lower deck slots (T-slot screws from below); columns. Lift MG996R through the right
   cheek (4 x M3 x 12 + nuts). Upper deck onto all tabs; T-slot screws, M3 x 60 column bolts.
4. Claw arm: centre the lift servo at 1500 us with the arm horizontal (psi 0: `q_at_center` 2.5 deg in
   joints_manual.h, i.e. trim on the bench), horn on the spline + horn screw, right arm plate to the horn (4 x M3 x 6
   from inside). Hub + bearing on the left plate (2 x M3 x 8 into the inserts, stop-pin screw M3 x 16 self-tapping into the printed dia 5 sleeve), spacer
   bolts, M5 bolt from inside through washer / bearing, sleeve, left cheek (stop standoff in the arc slot), washer,
   nyloc (snug).
5. Claw head: claw MG996R through the strip (4 x M3 x 8 into the inserts), horn + pinion (4 x M3 x 8 countersunk, horn
   screw M3 x 16 through the pinion) with the servo at 1500 us = gap 130; rods through the cheeks, fingers (racks pinned
   with M2 x 20) onto the rods at gap 150 meshing with the pinion, rod end blocks pressed + glued; head onto the arm
   plates (4 x M3 x 8).
6. Launcher: 130 motors into the pods (caps, 2 x M2 x 8 each), SG90 onto the bracket (supplied screws), slider in
   from the rear of the chamber, horn with the M2 x 18 pin through the wall window into the slider slot at servo 20 deg
   (pin at the rear-top position); barrel and hopper tubes glued into their sockets; breech onto the launcher plates
   (tabs + 2 x M3 x 12 T-slots); plates into the upper deck. Mega, HC-05, D4184 module + SR560 (across the flywheel motors, cathode to +), XL4015, rocker; wiring.

## Regenerate

```bash
python3 cad/tools/build_manual_bot.py OUT        # OUT = a folder SolidCraft may write (its temp folder)
# SolidCraft MCP: new_design; batch {path: OUT/manual_build_all.json} (= manual_build_1..11.json; expect 351 bodies)
# interference: batch {path: OUT/manual_pose_<pose>.json} for home, psi-33_gap103, psi-33_gap157, psi+38_gap103,
#   psi+38_gap157, feed_push (they move the claw / fingers / feeder and back), save each reply, then
python3 cad/tools/manual_interference.py home=R1.json psi-33_gap103=R2.json ...     # -> interference.json
# create OUT/manual_bot/{stl,step,parts,print_raw}; batch {path: OUT/manual_export.json}
# inspect_design {measure: true, sketches: false, timeline: false} -> save the reply as OUT/manual_body_props.json
python3 cad/tools/process_stl.py OUT/manual_bot/stl cad/manual_bot/stl
mkdir C && ln -s OUT/manual_bot/stl/chassis.stl C/ && python3 cad/tools/process_stl.py C cad/manual_bot/stl 0.4  # < 5 MB
python3 cad/tools/process_stl.py OUT/manual_bot/parts cad/manual_bot/stl/parts
cp OUT/manual_bot/step/*.step cad/manual_bot/step/; cp OUT/manual_bot/manual_bot.sc cad/manual_bot/
python3 cad/tools/manual_postprocess.py OUT/manual_bot OUT/manual_bodies.json OUT/manual_body_props.json
python3 cad/tools/manual_fab.py
python3 cad/tools/verify_cad.py && python3 cad/tools/verify_manual.py
```

`build_manual_bot.py OUT` also rewrites `fab/dxf/<plate>.dxf` and `fab/fasteners.json` in this folder. The chassis
link STL is decimated with err 0.4 (~0.5 mm chordal) to stay under 5 MB; its colour parts use the default 0.02.

## Open points (to confirm on the real parts)

* **25GA-370**: gearbox diameter / length for the chosen ratio (19 assumed for ~1:20; the clamp bores are 25.2 / 24.6),
  centred output shaft, 2 x M3 face holes 17 mm apart (and >= 4.5 deep, else use M3 x 4), total length <= 56. The
  shaft is 9.8-11.5 long (Seeed): the hub works for both.
* **MG996R disc horn** (bought separately, dia 20-25): 4 x M3 tapped holes on PCD 14 and face 2.5 mm above the spline
  top (both servos); flange hole
  pitch 49.5 x 10. **SG90**: flange hole pitch 27.8, spline top 28.5 from the case bottom, a horn hole at r 14.
* **130 motors**: can 20 x 15 x 25 (pod pocket 20.4 x 15.4), 2 x 8 shaft (6.5 mm press fit: add CA if it slips), which
  direction each must spin.
* **L298N** hole pitch (37 assumed, deck slots take +-1.4), **XL4015 / D4184 / HC-05** sizes (foam-taped, no hole datum);
  the rocker body depth (<= 35 free under the deck).
* **Tube**: 50.0 OD (sockets 50.4) and >= 45 ID; clear acrylic 50 x 46 or 50 mm uPVC (ID ~45.5).
* **Balls and flywheels**: 3.5 mm squeeze is a starting point (O-ring cross-section and shore hardness change it):
  test-shoot and adjust with thicker / thinner O-rings. Muzzle speed vs PWM must be measured (SPEC assumes 0..10 m/s).
* **Mass** 2.24 kg vs SPEC ~1.9: the drive motors (4 x 90 g), clamps (8 x ~16 g) and 4 mm decks (0.34 kg) dominate;
  the sim mass (`sim/scene.py` MANUAL mass 1.9) should be updated.
* Print fits: 625ZZ seat (16.0), dia 3.9 rod press fit, dia 4.3 finger bores, O-ring grooves, flywheel hub on dia 2 -
  print the test pieces first. Acrylic sheet thickness (4 mm +-0.3): see fab/README.md.
