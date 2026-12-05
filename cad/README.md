# CAD — SLRC 2016 "Avengers" robots and arena props

Built in **SolidCraft 0.44.1** (headless, through its MCP tools) from the numbers in
[`docs/SPEC.md`](../docs/SPEC.md) §1–2 and [`sim/arena_spec.py`](../sim/arena_spec.py).
Every SPEC dimension is reproduced exactly; `tools/verify_cad.py` re-checks the exported meshes
against SPEC (all checks currently pass). **AUTO and MANUAL were rebuilt in 2026 as buildable designs** (4 mm clear
perspex + PETG + purchased parts, with laser-cut DXFs, print-ready STLs and a fastener list):
[`auto_bot/README.md`](auto_bot/README.md), [`manual_bot/README.md`](manual_bot/README.md).

![AUTO](../docs/img/cad_auto_bot_iso.png)
![MANUAL](../docs/img/cad_manual_bot_iso.png)

## Layout

```
cad/
  auto_bot/    auto_bot.sc          native SolidCraft design (all bodies, coloured)   -> auto_bot/README.md
               auto_bot.glb         whole-robot preview with colours (glTF: metres, Y up)
               fab/                 laser-cut DXFs + nested cut sheet, print-ready PETG STLs, print/cut/fastener lists
               interference.json    SolidCraft interference check at home + arm / gripper extremes
               manifest.json        links, colours, joints, sensor positions
               stl/<link>.stl       one mesh per moving link
               stl/parts/<link>__<colour>.stl  the same links split by colour group (visual_parts)
               step/auto_bot.step   whole assembly;  step/<link>.step  per link
  manual_bot/  (same structure, manual_bot.*)                                       -> manual_bot/README.md
  arena/       arena_props.sc       props at their local origins (overlapping)
               arena_layout_world.sc props moved to their world positions (checking only)
               manifest.json        prop sizes, colours, world placement of each local origin
               stl/<prop>.stl, step/<prop>.step
  tools/       auto_geom.py (AUTO single source of truth), build_auto_bot.py (SolidCraft batches + DXFs + fastener
               count), auto_postprocess.py, auto_fab.py, auto_interference.py, verify_auto.py;
               manual_geom.py, build_manual_bot.py, manual_postprocess.py, manual_fab.py, manual_interference.py,
               verify_manual.py (the same for MANUAL); fablib.py (2-D plates, DXF, cut sheet, gears, GLB: shared by
               the AUTO, MANUAL and tracked bots), decimate.py, process_stl.py, write_manifests.py (arena manifest),
               verify_cad.py   (pure python 3, no deps)
  tracked_bot/ the 2016 rough-terrain mini tracked robot (own tools: tracked_*.py, build_tracked_bot.py): tracked_bot/README.md
docs/img/cad_*.png                   renders (iso + side of each robot, AUTO underside + shoulder gears + gripper, MANUAL underside + claw + launcher, props layout, gate + pole + lane fence, target + clone B); docs/img/auto_cut_sheet.png, manual_cut_sheet.png
```

## Frames and conventions (read this, sim integrator)

* **Units: millimetres** in every STL/STEP/manifest (sim uses metres → scale 0.001). The GLB previews are
  in metres, Y up (glTF convention) and are only for looking at.
* **Robot frame** (SPEC): origin on the ground, +X forward, +Y left, +Z up.
  AUTO origin = midpoint of the two drive-wheel contact points; MANUAL origin = chassis centre on the ground.
* **Every link STL is in the robot frame at the HOME pose** — no per-link offsets:
  AUTO arm φ = 0 (horizontal, pointing +X), gripper gap 140; MANUAL claw ψ = 0, claw gap 150.
  Loading all link STLs of a robot with identity transforms reproduces the assembled robot.
  To use them in a URDF/USD with joint frames, give each child link a visual/collision origin of
  `−origin_mm` of its joint (no rotation: every joint frame is axis-aligned with the robot frame at home).
* **Joints** (`manifest.json → joints`): `origin_mm` = joint point in the robot frame at home pose,
  `origin_in_parent_mm` = same point relative to the parent joint's frame.
  * Wheels: revolute (continuous), axis `[0,1,0]`; **+q rolls the robot forward** on both sides.
    AUTO wheel centres (0, ±75, 33); MANUAL (±80, ±100, 42.5).
  * AUTO `shoulder`: origin (50, 0, 85), axis `[0,−1,0]` so **+q = φ (elevation)**; grip centre =
    pivot + 180·(cos φ, 0, sin φ) = (230, 0, 85) at home.
  * MANUAL `claw_lift`: origin (130, 0, 100), axis `[0,−1,0]`, **+q = ψ**; grip centre (250, 0, 100) at home.
  * Fingers: prismatic along ±Y with the axis pointing **inward**, so **+q closes**:
    `gap = home_gap − 2q` (AUTO: q = (140 − gap)/2, CLOSED 117 → q = 11.5 mm, rack stops q −6…18 = gap 152…104;
    MANUAL: q = (150 − gap)/2, CLOSED 116 → q = 17 mm, rack stops q −3.5…23.5 = gap 157…103). `finger_r` carries a `mimic` of `finger_l`. Joint origin = grip centre.
* **Colours**: `color` = one RGB (0–1) per link. AUTO and MANUAL links also carry **`visual_parts`**: the link split by colour
  group (`stl/parts/<link>__<group>.stl`: clear acrylic with `opacity` 0.35, PETG (orange), steel, metal, brass,
  black, PCBs (blue / green / red / shield), white, nylon, battery, tyre O-rings). The parts together are exactly the
  link's main STL (checked by `verify_cad.py`), so render **either** the main `stl` with `color` **or** all
  `visual_parts`, never both. MANUAL adds the groups `tube` (clear barrel / hopper tubes, `opacity` 0.35) and `ball`
  (the 3 ping-pong balls in the chamber and hopper); it no longer has `visual_accents` / `wheel_*_hub.stl`.
* **Masses**: AUTO and MANUAL masses and `com_mm` are computed from the CAD (body volumes x densities + datasheet
  masses + wiring allowance): AUTO 1.09 kg (COM (−12.6, −2.6, 69) with the arm stowed, on the casters; leans on the
  skid with the arm out or a block held below φ ≈ 75: COM table in `auto_bot/README.md`), MANUAL 2.24 kg (SPEC ~1.9; COM (19, -2, 75) at home, >= 52 mm inside the wheel base in every
  claw preset with or without the cube: `manual_bot/README.md`).
* **Meshes** are closed shells, one per CAD body, concatenated per link (not boolean-merged): some bodies
  inside a link touch/overlap (screws in nuts, rods pressed into their holes, self-tapping screws: see the robots' interference.json).
  Fine for rendering; for physics use convex decomposition or primitive colliders (cylinders for wheels,
  two spheres R12.7 at (−85, ±45, 12.7) for the AUTO rear casters, sphere R10 at (60, 0, 12.5) — lowest
  point z = 2.5 — for the AUTO front skid; both robots' `sim_hints` list collider boxes).
* **Tessellation**: SolidCraft's coarsest STL export still subdivides flat faces heavily (raw files were up to
  11 MB), so `tools/process_stl.py` decimates them (quadric edge collapse onto existing vertices: planar faces
  and box corners stay exact, curved faces deviate < ~0.1 mm; volumes change < 0.3 %). Largest file:
  MANUAL `chassis.stl` 3.7 MB (decimated with err 0.4, ~0.5 mm, to stay under 5 MB; its colour parts use 0.02). Because cylinders become polygons, wheel bottoms are at z = 0.001–0.006 mm
  and the caster balls at z ≈ 0.01 mm instead of exactly 0.
* **Arena props**: each in its own local frame — origin at the bottom-centre of its footprint, Z up, axes
  **parallel to the arena world frame** (no rotation needed when placing; `arena/manifest.json →
  world_origin_mm` gives each placement from `arena_spec.py`). **TARGET** (2016 video re-measure): 340 mm
  cube, open bottom, 8 mm walls, standing on the grid board at x 1955…2295, y 1030…1370 (local origin = world
  (2125, 1200, 0)). Its Ø220 hole is in the **south (−Y) face**, centred at local (−25, −170, 200) = world
  (`hole_x` 2100, 1030, `hole_z` 200): the manual bot shoots due north from SHOOT_ZONE (2080, −420) up column 7.
  In `arena_props.sc` the target is driven by the user parameters `target_size`, `target_h`, `target_wall`,
  `target_hole_d`, `target_hole_x`, `target_hole_z`.
  **GATE** (2016 rules revision): local origin = pivot axis at floor level; panel 660 × 12 × 120 along ±X
  (closed pose), bottom 5 mm above the floor (z 5…125), Ø21 bore on the axis inside a **Ø32 hub sleeve**
  (my addition: a Ø21 bore through a 12 mm panel would otherwise cut it in two). It swivels about +Z on the
  fixed `gate_pole` (Ø20 × 500, same origin, 0.5 mm radial clearance); world pivot GATE_HINGE (−150, 1400).
  `lane_fence` 310 × 10 × 120 (long axis X) sits at x −800…−490, y 1400 (10 mm from the gate's west tip).
  `clone_a` / `clone_b` are identical 120 mm cubes (the old 60 × 120 × 240 "gate" was really clone B; the
  old `box`, `wall`, `pole`, `wall_pole` meshes are gone). **Decals** (0.6 mm, z 0…0.6): `clone_sticker`
  = `clone_sticker_base` (black 150 mm square with four cut-outs) + `clone_sticker_squares` (four white
  30 × 30 squares at (±30, 0), (0, ±30), flush with the base, so they colour separately without z-fighting);
  `jedi_zone` = white 90 mm square. Treat decals as visual only (no collision), one sticker under each clone.
  RAMP: ridge along X (550 wide), rising along Y over 200 mm to 40 mm and falling over the next 200 mm.

## Part list

### AUTO (`auto_bot/`, 250 bodies, 2026 buildable revision; details, datums and assembly: `auto_bot/README.md`)
| Link | Contents |
|---|---|
| chassis | **4 mm clear acrylic**: lower + upper deck (180×130, x −100…80, bottoms z 20 / 60), front sensor plate (x 62.5…66.5) and 2 side walls (x 38…62.5, tab-and-slot + M3 T-slots), left/right shoulder plates on the top deck; 2 printed rear columns. **Drive**: 2 × N20 12 V 1:100 encoder gearmotors (Olimex MG-12V-1:100-DE) coaxial on the axle (x 0, gearbox face \|y\| 68) in printed mounts that nest inside the wheels. **Casters**: 2 × Pololu #2692 (1″ ball) in printed cups at (−85, ±45). **Front**: printed bracket with the QTR-8RC (faces z 5, x 85) on 2 legs, the Ø20 skid dome (lowest (60, 0, 2.5)) and a bumper (face x 91, z 7…20); HC-SR04 (face x 85, z 40, y ±13) and Sharp GP2Y0A41SK0F (face x 85, z 23, y −27.5) on 5 mm spacers in front of the front plate. **Electronics**: Mega 2560 + shield and TB6612FNG on the top deck, rocker switch in the top deck, 2 × LM2596 behind the axle on the lower deck, 3S 2200 LiPo across the rear on the caster cups. **Shoulder**: MG996R (shaft (20, 0, 85)) through the right shoulder plate, PETG 24 T gear on an aluminium disc horn (Ø20…25, 4 × M3 PCD 14), stationary M5 axle + 2 sleeves; fasteners |
| wheel_l / wheel_r | printed PETG cup wheel (rim 26 wide, y 62…88), 4 × O-ring 57 × 3.5 tyres (Ø66), 3 mm D shaft, M3 grub + captive nut |
| arm | printed hub with the 36 T sector (r 18) and 2 × 625ZZ on the pivot (50, 0, 85); 2 acrylic side plates; drive bolts + printed stop sleeve (hard stops −15 / +98 in the left shoulder plate's arc slot); printed gripper head with the MG90S, 16 T pinion (r 8), 4 × Ø4 steel guide rods + 2 printed rod end blocks |
| finger_l / finger_r | printed carriage + pad (pad 80×40×4, x 190…270, z 65…105, inner faces y ±70 at home) running on the rods + printed rack (pitch line z 93 / 77) pinned into the carriage |

### MANUAL (`manual_bot/`, 351 bodies, 2026 buildable revision; details, datums and assembly: `manual_bot/README.md`)
| Link | Contents |
|---|---|
| chassis | **4 mm clear acrylic**: lower + upper deck (260×170, bottoms z 40 / 95; lower deck cut to \|y\| 81.5 beside the wheels with open motor slots, upper deck notched at the front x 112…130), 2 claw cheeks and 2 side walls (tab-and-slot + M3 T-slots), 2 launcher plates; 2 printed rear columns. **Drive**: 4 × 25GA-370 coaxial with the axles in printed split clamps (cap + cradle through the deck, 2 × M3 into each gearbox face). **Electronics**: 3S LiPo along x on the lower deck (strap), 2 × L298N, fuse; Mega + HC-05, D4184 MOSFET module + SR560 flyback diode, XL4015, rocker switch on the upper deck. **Claw lift**: MG996R (shaft on the pivot (130, 0, 100)) through the right cheek, stationary M5 pivot bolt + sleeve in the left cheek. **Launcher** (pitched 12°, muzzle (60, 0, 180)): printed breech (chamber, Ø44 bore, flywheel slots, two 130-motor pods, SG90 bracket, hopper + barrel sockets), clear 50 × 46 (or uPVC 50) barrel (86 long) and hopper (80) tubes, 2 × 50 mm flywheels with O-ring tyres, SG90 scotch-yoke feeder slider (pusher + hopper gate), 3 ping-pong balls; fasteners |
| wheel_fl/fr/rl/rr | printed PETG cup wheel (rim 35 wide, y ±82.5…117.5), 5 × 76 × 3.5 O-ring tyres (Ø85), 4 mm D shaft, M3 grub + captive nut |
| claw_arm | aluminium disc horn of the lift servo, 2 acrylic arm plates (\|y\| 17…21), printed left hub with a 625ZZ, stop pin (hard stops −33 / +38 in the left cheek's arc slot), printed spacer; printed claw head with the claw MG996R, aluminium horn + 20 T pinion (r 10), 4 × Ø4 steel guide rods + 2 rod end blocks |
| claw_finger_l / claw_finger_r | printed carriage + pad (pad 70×50×4, x 215…285, z 75…125, inner faces y ±75 at home) running on the rods + printed rack (pitch line z 110 / 90) pinned into the carriage; rack stops at gap 103 / 157 |

### Arena (`arena/`)
| Prop (stl) | Size (mm) | World origin (mm) |
|---|---|---|
| target | 340³ open bottom, 8 mm walls, Ø220 hole in the −Y (south) face at local (−25, −170, 200) | (2125, 1200), i.e. x 1955…2295, y 1030…1370 |
| clone_a | 120³ white cube | (600, 1800) = BOX_DEFAULT (2,6) |
| clone_b | 120³ white cube (same geometry) | (2100, 900) = CLONE_B (7,3) |
| gate | panel 660 × 12 × 120 at z 5…125, Ø32 hub, Ø21 bore | pivot (−150, 1400) |
| gate_pole | Ø20 × 500 | (−150, 1400) |
| lane_fence | 310 × 10 × 120 | (−645, 1400), i.e. x −800…−490 |
| ramp | 550 × 400 × 40 triangular hump | (−475, 2650) |
| cone | Ø80 × 150 | (2650, 2600) |
| clone_sticker (+ _base, _squares) | 150 × 150 × 0.6 decal | under each clone: (600, 1800), (2100, 900) |
| jedi_zone | 90 × 90 × 0.6 white decal | (1500, 900) = JEDI (5,3) |

## Choices not fixed by SPEC (and small deviations)

* **Wheel clearance notches.** SPEC decks overlap the wheels (AUTO deck half-width 65 > tyre inner face 62;
  MANUAL 85 > 82.5), so: AUTO lower deck notched at |x| ≤ 34, |y| ≥ 60.5, upper deck at |x| ≤ 22, |y| ≥ 60.5;
  MANUAL lower deck is cut to |y| ≤ 81.5 for |x| ≥ 35.5 and has open 26-wide motor slots (x ±80 ± 13, |y| 44.5…81.5)
  because the axle height (42.5) lies inside the lower deck (z 40…44) — the motors pass through the deck in
  split clamps.
* **AUTO deviations from the 2016 robot** (SPEC §1 updated to match): drive axle 20 mm further forward under the
  chassis (chassis / arm x numbers 20 smaller, QTR kept at x 85 behind a PETG bumper at x 91), so the COM is behind
  the axle with the arm stowed (−12.6 mm); decks 4 mm instead of 3 mm (36 mm between them); N20 motors and TB6612FNG
  instead of GB37Y3530 + L298N; the lower deck's rear corners are cut away round the caster bases (Ø34 base, 29 mm
  tall: it passes through the deck and overhangs the rear edge by 2 mm); the Sharp sits at y −27 / z 23 because the
  HC-SR04 header pins point down at y 0; the battery lies across the rear on the caster cups; computed mass 1.09 kg
  (2016: 0.85). COM per pose: `auto_bot/README.md`.
* **MANUAL deviations from SPEC / the 2016 robot** (all sim interfaces kept): decks 4 mm (51 mm between them);
  upper deck notched at the front (x 112…130, y −67…48) for the claw arm, the cheeks, the lift servo and the pivot
  nut (clear through ψ −33…+38); printed O-ring wheels instead of purchased 85 mm wheels on 6 mm couplers; the barrel
  is a printed Ø44 breech bore + a Ø46 tube (ball Ø40); the hopper is perpendicular to the barrel (12° from
  vertical); computed mass 2.24 kg (SPEC ≈ 1.9).
* Robot envelopes at home pose: AUTO x −102…270 (chassis −102…91 incl. the bumper; the Ø34 caster bases overhang the rear deck edge by 2 mm), y ±88, z 0…109.3; MANUAL x −130…285, y ±117.5, z 0…260.5 (hopper top).
* Component sizes not in SPEC (batteries, boards, servos, brackets, standoff positions, arm bracket shape,
  palm width, finger slider tabs, hopper, flywheel pods) were chosen from typical part datasheets; all are
  listed with exact coordinates in the native designs (feature names) and in the tables above.
* Servos are blocks with their flanges, bosses and splines. AUTO and MANUAL have the real mechanisms (AUTO 24/36 T
  shoulder gears + 16 T pinion and 2 racks; MANUAL direct-drive lift + 625ZZ, 20 T pinion and 2 racks, scotch-yoke
  feeder; all gears involute module 1 with 0.12 backlash).

## Open / regenerate

* Open `*.sc` in SolidCraft ≥ 0.44 (File → Open). Bodies are named `<link>_<part>`
  (e.g. `chassis_lower_deck`, `wheel_fl_wheel`, `claw_arm_head`); a link's bodies are the ones with its prefix.
* AUTO from scratch: see `auto_bot/README.md` → Regenerate (`build_auto_bot.py OUT` writes `auto_build_1..11.json`,
  `auto_export.json`, `auto_pose_*.json`, `auto_bodies.json`; then `process_stl.py`, `auto_postprocess.py`,
  `auto_fab.py`, `auto_interference.py`, `verify_cad.py`, `verify_auto.py`). `write_manifests.py` no longer writes the
  AUTO manifest (`auto_postprocess.py` does).
* MANUAL from scratch: see `manual_bot/README.md` → Regenerate (`build_manual_bot.py OUT`, one batch
  `manual_build_all.json`, `manual_export.json`, `manual_pose_*.json`; then `process_stl.py`, `manual_postprocess.py`,
  `manual_fab.py`, `manual_interference.py`, `verify_cad.py`, `verify_manual.py`). `write_manifests.py` now writes
  only the arena manifest.
* Re-export (SolidCraft MCP/CLI `export {path, bodies:[...]}`) each link's bodies to STL in a raw folder, then
  ```
  python3 cad/tools/process_stl.py RAW_DIR cad/auto_bot/stl            # decimate (default err 0.02)
  python3 cad/tools/process_stl.py RAW_DIR/parts cad/auto_bot/stl/parts
  python3 cad/tools/write_manifests.py                                 # arena manifest
  python3 cad/tools/verify_cad.py                                      # checks STLs vs SPEC
  ```
  For the arena use `process_stl.py RAW_DIR cad/arena/stl 0.02 "mm prop-local Z-up"`.
* Note: this SolidCraft MCP server may only write into its own temp/recovery folder unless it is started with
  `--allow-path <repo>/cad`; the files here were exported there and copied in.
