# CAD — SLRC 2016 "Avengers" robots and arena props

Built in **SolidCraft 0.44.1** (headless, through its MCP tools) from the numbers in
[`docs/SPEC.md`](../docs/SPEC.md) §1–2 and [`sim/arena_spec.py`](../sim/arena_spec.py).
Every SPEC dimension is reproduced exactly; `tools/verify_cad.py` re-checks the exported meshes
against SPEC (all checks currently pass).

![AUTO](../docs/img/cad_auto_bot_iso.png)
![MANUAL](../docs/img/cad_manual_bot_iso.png)

## Layout

```
cad/
  auto_bot/    auto_bot.sc          native SolidCraft design (all bodies, coloured)
               auto_bot.glb         whole-robot preview with colours (glTF: metres, Y up)
               manifest.json        links, colours, joints, sensor positions
               stl/<link>.stl       one mesh per moving link
               stl/parts/<link>__<colour>.stl  the same links split by colour group (visual_parts)
               step/auto_bot.step   whole assembly;  step/<link>.step  per link
  manual_bot/  (same structure, manual_bot.*)
  arena/       arena_props.sc       props at their local origins (overlapping)
               arena_layout_world.sc props moved to their world positions (checking only)
               manifest.json        prop sizes, colours, world placement of each local origin
               stl/<prop>.stl, step/<prop>.step
  tools/       build_auto_bot.py (generates the SolidCraft batches that build the AUTO bot),
               decimate.py, process_stl.py, write_manifests.py, verify_cad.py   (pure python 3, no deps)
docs/img/cad_*.png                   renders (iso + side of each robot, AUTO underside + shoulder gears, props layout, gate + pole + lane fence, target + clone B)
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
  * AUTO `shoulder`: origin (70, 0, 85), axis `[0,−1,0]` so **+q = φ (elevation)**; grip centre =
    pivot + 180·(cos φ, 0, sin φ) = (250, 0, 85) at home.
  * MANUAL `claw_lift`: origin (130, 0, 100), axis `[0,−1,0]`, **+q = ψ**; grip centre (250, 0, 100) at home.
  * Fingers: prismatic along ±Y with the axis pointing **inward**, so **+q closes**:
    `gap = home_gap − 2q` (AUTO: q = (140 − gap)/2, CLOSED 110 → q = 15 mm; MANUAL: q = (150 − gap)/2,
    CLOSED 110 → q = 20 mm). `finger_r` carries a `mimic` of `finger_l`. Joint origin = grip centre.
* **Colours**: `color` = one RGB (0–1) per link. AUTO (2016 build-photo revision): near-black carbon chassis,
  arm and fingers, black wheels. For a faithful look, AUTO links also carry **`visual_parts`**: the link split
  by colour group (`stl/parts/<link>__<group>.stl`: carbon, brass, blue brackets, blue PCBs, aluminium, red,
  black, orange shield, white skid, clear acrylic with `opacity` 0.35, tyre). The parts together are exactly
  the link's main STL (checked by `verify_cad.py`), so render **either** the main `stl` with `color` **or**
  all `visual_parts`, never both. MANUAL is unchanged: olive plates, khaki claw, black wheels, and red hub
  caps as **separate accent meshes** (`visual_accents`, a 2 mm cap outside the tyre, NOT in the main STL).
* **Masses**: `mass_kg_estimate` per link sums to SPEC (AUTO 0.85 kg, MANUAL 1.9 kg); rough split only.
* **Meshes** are closed shells, one per CAD body, concatenated per link (not boolean-merged): some bodies
  inside a link touch/overlap (motor through its bracket, launcher posts 1–3 mm into the barrel, etc.).
  Fine for rendering; for physics use convex decomposition or primitive colliders (cylinders for wheels,
  two spheres R12.7 at (−65, ±45, 12.7) for the AUTO rear casters, sphere R10 at (70, 0, 13) — lowest
  point z = 3 — for the AUTO front skid).
* **Tessellation**: SolidCraft's coarsest STL export still subdivides flat faces heavily (raw files were up to
  11 MB), so `tools/process_stl.py` decimates them (quadric edge collapse onto existing vertices: planar faces
  and box corners stay exact, curved faces deviate < ~0.1 mm; volumes change < 0.15 %). Largest file:
  MANUAL `chassis.stl` 1.09 MB. Because cylinders become polygons, wheel bottoms are at z = 0.001–0.006 mm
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

### AUTO (`auto_bot/`, 133 bodies, matched to the 2016 build photos `docs/img/build_2016/`)
| Link | Contents |
|---|---|
| chassis | **decks**: black carbon-look 180×130×3 sheets (bottoms z 20 / 60, x −80…100). The lower deck is cut into a front and a rear plate by the motor slot (|x| ≤ 17) and is bridged underneath by the bracket feet; 4 brass standoffs Ø5.5×37 at (−76, ±61) and (92, ±55). **Drive**: 2 × GB37Y3530 (Ø37 gearbox y ±22…47.5 + Ø35 can, coaxial with the axle at z 33) held by blue bent-aluminium L-brackets (vertical plate at \|y\| 47.5…50, foot tabs under the lower deck). **Casters**: two 1″ ball casters at (−65, ±45): Ø25.4 balls touching z = 0, Ø34 housing rings under the deck, Ø27 deck holes, Ø30 caps on top. **Front PTFE skid**: Ø20 half-dome, lowest point z = 3 at (70, 0). **Sensors**: QTR-style array (red board at x 81.5…94.5, 8 sensors at 9.525 pitch, centres x = 85, face z = 5) at the front underside; HC-SR04 (blue board, face x = 105, centre z 40, transducers y ±13) on a carbon plate hanging from the top deck; **Sharp GP2Y0A41SK0F** (29.5×13×13.5 body, face x = 105, centre z 23.5) directly below it, in a notch of the lower deck edge, on aluminium brackets. **Lower deck**: 3S 2200 mAh LiPo 105×34×24 (red) across the rear (x −61…−27, z 27…51) on a foam pad clearing the caster caps; two blue LM2596 buck modules 43×21 and a rocker switch at the front. **Top deck**: Arduino Mega (x −72…29.6, y −58…−4.7) under the orange **HyperMECH [Auto]** shield with buzzer; L298N (red PCB on brass spacers, finned heatsink, blue terminals); MG996R shoulder servo with its shaft at **(40, 85)** carrying a Ø24 (pitch) aluminium spur gear |
| wheel_l / wheel_r | black tyre ring Ø66/Ø52 × 26 (y 62…88), aluminium hub disc + boss, aluminium 6-hole flange coupling (Ø32 flange + Ø16 hub, y 50.5…62) |
| arm | **gear sector** (pitch R18, teeth from straight up round to 15° below horizontal at the back; meshes the servo gear, ratio 1.5 servo:arm) + idler pin on the pivot axis; carbon U-bracket side plates (\|y\| 24…27), clear-acrylic outer plates (\|y\| 27…30), cross plate, 20×10 beam, gripper palm 8×176×40 at x 200…208, MG90S gripper servo |
| finger_l / finger_r | carbon pad 80×4×40 (x 210…290, z 65…105, inner faces at y ±70) + 4×18 slider tab |

### MANUAL (`manual_bot/`, 68 bodies)
| Link | Contents |
|---|---|
| chassis | lower + upper decks 260×170×3 (bottoms z 40 / 95), 6 standoffs Ø6×52, 4 × 25GA-370 (Ø25 gearbox + Ø24 can, coaxial with the axles) with strap clamps, 3S LiPo 105×34×25, 2 × L298N, 5 V buck, Arduino Mega + HC-05 on the upper deck, MG996R lift servo (shaft at (130, 100)) on a shelf/hanger under the deck front, **launcher**: Ø50/Ø46 barrel 150 long pitched 12° with muzzle centre at (60, 0, 180), breech block, ball hopper, two flywheel pods (for 50 mm wheels) with 130-size motors on a top plate, SG90 feeder servo, two posts to the upper deck |
| wheel_fl/fr/rl/rr | tyre Ø85×35 (+ Ø12 coupler); red hub cap Ø40×2 as accent mesh |
| claw_arm | horn + idler pin on the pivot, U side plates, cross plate, beam, palm 8×190×50 at x 203…211, MG996R claw servo block |
| claw_finger_l/r | pad 70×4×50 (x 215…285, z 75…125, inner faces y ±75) + slider tab |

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
  MANUAL 85 > 82.5), so: AUTO decks have 74×6 mm notches at x −37…37, |y| 59…65 (both decks);
  MANUAL lower deck is cut away at x ±(33…130), |y| ≥ 79 and has 27×60 slots (x ±80 ± 13.5, |y| 19…79)
  because the axle height (42.5) lies inside the lower deck (z 40…43) — the motors pass through the deck.
* **AUTO vs the 2016 build photos** (all SPEC interfaces kept; these are the places where SPEC and the photos
  cannot both hold):
  * **Motors shortened.** Two ~67 mm GB37Y3530s cannot both be coaxial at x = 0 with track 150 (only ~95 mm
    between the brackets). The 2016 robot staggered them side by side (dsc_5551), which would put the wheels
    ~±20 mm off x = 0. SPEC fixes both axles at x = 0, so the CAD keeps them coaxial and models each motor
    46 mm long (25.5 mm gearbox + 20.5 mm can). Its looks and collisions are close; its length is not.
  * **Casters**: two **1″ (Ø25.4)** balls at (−65, ±45) as the sim requires. The photos show smaller metal
    ball casters. Their tops (z 25.4) rise above the lower deck, hence the deck holes and caps.
  * **Lower deck split** into front and rear plates: the Ø37 motors (z 14.5…51.5) and couplings pass through
    the lower deck (z 20…23), because SPEC puts the axle at z 33.
  * **Sharp** sits in a notch of the lower deck front edge (body z 17…30). There are only 9 mm between the
    deck top and the HC-SR04 transducers (z 32).
  * **Shoulder**: the arm geometry and the pivot (70, 85) are unchanged. The MG996R moved back so that its
    shaft (40, 85) drives the arm sector through a 12/18 pitch-radius gear pair.
  * The QTR board (13 deep) sits at x 81.5…94.5 (sensors still at x = 85) to clear the Ø20 skid dome at x = 70.
  * Battery at the rear (centre x −44), as SPEC §1 asks. Mass/CoM estimates are not computed from the CAD.
* **MANUAL upper deck** has a 14×58 notch at the front (x 116…130, |y| < 29) for the lift servo and the
  claw arm's side plates (clear through ψ = −25…+30).
* **MANUAL launcher hopper** top overhangs the rear deck edge by ~9 mm (chassis x-min −138.9).
* Robot envelopes at home pose: AUTO x −82…290 (the Ø34 caster housing rings overhang the rear deck edge by 2 mm), y ±89, z 0…112.7; MANUAL x −138.9…285, y ±119.5, z 0…225.6.
* Component sizes not in SPEC (batteries, boards, servos, brackets, standoff positions, arm bracket shape,
  palm width, finger slider tabs, hopper, flywheel pods) were chosen from typical part datasheets; all are
  listed with exact coordinates in the native designs (feature names) and in the tables above.
* Servos are blocks. AUTO has the shoulder gear pair; there are no gripper linkages or racks.

## Open / regenerate

* Open `*.sc` in SolidCraft ≥ 0.44 (File → Open). Bodies are named `<link>_<part>`
  (e.g. `chassis_deck_lower`, `wheel_fl_tire`, `claw_arm_palm`); a link's bodies are the ones with its prefix
  (MANUAL `wheel_*_hub` bodies are the accent caps).
* AUTO from scratch: `python3 cad/tools/build_auto_bot.py OUT` writes `auto_build_1..6.json` (run each with
  the SolidCraft MCP `batch {path}` in an empty design, in order), `auto_export.json` (save + every link,
  colour-part and STEP export into `OUT/auto_bot/`) and `auto_bodies.json` (body → link, colour group).
* Re-export (SolidCraft MCP/CLI `export {path, bodies:[...]}`) each link's bodies to STL in a raw folder, then
  ```
  python3 cad/tools/process_stl.py RAW_DIR cad/auto_bot/stl            # decimate (default err 0.02)
  python3 cad/tools/process_stl.py RAW_DIR/parts cad/auto_bot/stl/parts
  python3 cad/tools/write_manifests.py                                 # manifests from SPEC numbers
  python3 cad/tools/verify_cad.py                                      # checks STLs vs SPEC
  ```
  For the arena use `process_stl.py RAW_DIR cad/arena/stl 0.02 "mm prop-local Z-up"`.
* Note: this SolidCraft MCP server may only write into its own temp/recovery folder unless it is started with
  `--allow-path <repo>/cad`; the files here were exported there and copied in.
