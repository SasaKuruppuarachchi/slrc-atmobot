# TRACKED bot - rough-terrain mini tracked robot (2016), rebuilt

A compact Arduino tracked robot from 2016, rebuilt as a complete, buildable design (SolidCraft CAD, laser-cut
DXFs, print-ready PETG parts, a fastener list counted from the CAD, wiring, firmware and simulation). This is the
**2026 redesign to the robot as it was built in 2016** (per its builder): Pololu 30T silicone tracks on their own
sprockets, two encoder gearmotors coaxial with the drive sprockets (one at the front, one at the back), motor
driver and battery between the motors, the Arduino Mega on standoffs on the deck right above them, and a servo front
gripper on the front of the tall side panels. It replaces the first rebuild from the photos (HTD belts, road wheels, tensioners, L298N, JGA25 motors).
Every dimension is a purchased-part datum, a design choice or an estimate; the tables say which.

![front](../../docs/img/cad_tracked_bot_front.png)
![grip](../../docs/img/cad_tracked_bot_grip.png)
![carry](../../docs/img/cad_tracked_bot_carry.png)
![rear](../../docs/img/cad_tracked_bot_rear.png)
![underside](../../docs/img/cad_tracked_bot_underside.png)

## Layout

```
cad/tracked_bot/
  tracked_bot.sc            native SolidCraft design (189 bodies, named <link>_<part>, coloured), build pose
  tracked_bot.glb           light preview (decimated, metres, Y up, acrylic frosted: opacity 0.62)
  manifest.json             links, joints + limits + poses, colours, visual_parts, masses, CoM (also with the
                            gripper out holding the payload), track data, sensors, sim hints (PhysX colliders)
  interference.json         SolidCraft interference check: build pose + 5 gripper extremes + USB/barrel-jack access
  stl/<link>.stl            one mesh per link in the robot frame (decimated), stl/parts/<link>__<colour>.stl
  step/<link>.step          per link, step/tracked_bot.step whole assembly
  fab/dxf/<plate>.dxf       laser cutting, one file per plate (nominal geometry, mm)
  fab/dxf/tracked_bot_cut_sheet.dxf   all 9 plates nested on one 400 x 232 mm sheet
  fab/cut_sheet.svg, fab/cut_list.json
  fab/print/<part>.stl      print-ready PETG parts, already in print orientation on the bed
  fab/print_list.json       volumes, filament and time estimates, settings
  fab/fasteners.json        every screw, nut, insert, spacer: counted from the CAD fastener bodies
cad/tools/tracked_geom.py         single source of truth (all numbers, plate outlines, gear/rack profiles, poses)
cad/tools/build_tracked_bot.py    -> SolidCraft batches + DXFs + fastener counts + interference pose batches
cad/tools/tracked_postprocess.py  -> print STLs, manifest (masses, CoM, balance), GLB
cad/tools/tracked_fab.py          -> cut sheet      cad/tools/tracked_interference.py -> interference.json
cad/tools/verify_tracked.py       checks the exports, the firmware joint constants and the balance (all pass)
```

Frames and conventions are the repo's: **mm**, robot frame origin on the ground midway between the two tracks,
**+X forward, +Y left, +Z up**; every link STL is in the robot frame at the build pose (arm level, gripper gap
58 mm): load all of them with identity transforms to get the assembly.

Links and joints (`manifest.json`):

| Link | Joint | Axis / origin (mm) | Range |
|---|---|---|---|
| `sprocket_l`, `sprocket_r` | revolute, driven (N20 shaft) | +Y at (-42.5, 55, 19.5) / (42.5, -55, 19.5) | continuous |
| `idler_l`, `idler_r` | revolute (shoulder bolt) | +Y at (42.5, 55, 19.5) / (-42.5, -55, 19.5) | continuous |
| `track_l`, `track_r` | fixed (visual band) | | |
| `arm` | revolute, MG90S through a 16:24 gear pair | -Y at the pivot (54, 0, 66): +phi raises the arm | soft -8..+40 deg, hard -12..+44 deg |
| `finger_l`, `finger_r` | prismatic (rack and pinion, `finger_r` mimics) | +-Y in the arm frame | gap soft 44..72 mm, hard 41..74 mm |

## Key dimensions

| Item | Value | Source |
|---|---|---|
| Overall L x W x H | 206 x 128 x 130 mm at the build pose (tracks 124 long; gripper pads to x 109, x 131 when stowed; anti-tip tail skid to x -97) | design |
| Mass, centre of mass | **0.65 kg**, CoM (3.0, -0.4, 49.0) mm; 0.70 kg with the 50 g payload | CAD volumes x density + datasheet masses (estimate) |
| Tracks | **Pololu 30T Track Set - White (#3035)**: 30-link silicone track 15 wide, 39 tall over the dia 35 sprockets, 85 mm sprocket centres (Pololu's ideal value; the elastic track keeps the tension) | purchased-part datum (Pololu dimension drawing) |
| Drive sprocket | dia 35, 9.5 wide (8.0 teeth + 1.5 hub lip, inboard), ring dia 24, bore 3 mm D x 8.5 deep, press fit | Pololu drawing |
| Idler | dia 35, 11 wide (8.0 teeth + 2 x 1.5 lips), bore dia 4 x 7.2, on the Pololu M3 shoulder bolt (shoulder dia 4 x 8, head dia 6 x 3.5, 12 mm thread) | Pololu drawing |
| Track geometry | axles at x +-42.5, z 19.5; track centre y +-55 (y 47.5..62.5); **113.3 mm of track per sprocket turn** (12 teeth x 9.44 mm pitch, inferred from 30 links on 85 mm) | design / **estimate** (count the teeth, calibrate with `C`) |
| Drive | 2 x **Olimex MG-12V-1:100-DE** N20 (12 V, 330 rpm, stall 1.75 kg cm, 7 PPR magnetic encoder -> 2800 counts per sprocket turn), coaxial with the drive sprocket: **left track driven at the rear, right track at the front**; gearbox through a snug 10.2 x 12.2 window in the side panel (face 2.7 mm outboard), can clamped by a printed cradle + cap | purchased-part datum (same motor as ATMoBOT) |
| Ground clearance | 11 mm side-panel edges, 12 mm motor clamps, 13 mm belly plate, 13.5 mm motors; approach height 19.5 mm; climbs 20 and 26 mm half-round bumps with the rear anti-tip tail (see below) | design (limited by the 19.5 mm axle height of the track set and the 12 mm N20 gearbox) |
| Levels | belly plate z 13..17 (battery + TB6612), deck z 43..47 (4 mm over the track top): Arduino Mega on 4 x M3 x 10 standoffs between the walls (board z 57), 2 x LM2596 / MPU-6050 / HC-05 on the deck wings over the tracks; mast bridge z 85..89 (front, carries the sonar mast to z 130) and roof bridge (rear) tie the wall tops | design |
| Battery bay | 84 (y) x 61 (x) x 25 (z): 3S 1200 mAh designed to <= 75 x 36 x 24 + 1 mm hook-and-loop pad; the belly plate hangs on 2 tabs + 2 screws and drops out to change it | design |
| Speed | ~0.58 m/s no load at 11.1 V, `VMAX` 500 mm/s loaded, autonomous cruise 0.22 m/s | estimate from the Olimex datasheet |
| Sheet | 4 mm clear cast acrylic, 9 plates (8 designs), 445 cm2, 5.2 m of cut, 400 x 232 sheet | design |

## Front gripper

ATMoBOT's mechanism (`cad/auto_bot`, `firmware/auto_bot/src/servo_joint.h`) scaled to this robot:

* **Shoulder**: the arm pivots on an M3 threaded rod through the front ends of both tall side panels (walls, |y|
  34..38) at (54, 0, 66). The printed arm (hub + 24 T sector + two rails + head housing, one PETG part) turns on 2 x
  623ZZ. An **MG90S** sits in a window of the right wall (flange on its outer face) and drives the sector through a
  16 T PETG gear (module 1, 20 mm centres): the arm turns 2/3 of the servo angle (`gear_gain(8, 12)` = -1.5 servo
  deg per arm deg; 72 deg of servo travel for the 48 deg soft range).
* **Hard stops**: an M3 x 10 grub screw in a heat-set insert in the hub disc runs in an arc slot (r 9.5) in the left
  wall: -12 / +44 deg. Fingers: the carriages hit the head housing's side walls at gap 41; lugs on the racks hit
  the ends of grooves in the head at gap 74.
* **Parallel fingers**: an **SG90** in the head with a 16 T pinion between two racks (upper rack = left finger,
  lower rack = right finger; `rack_gain(8)` = -3.58 servo deg per mm of gap, 100 deg for the 28 mm soft range).
  Each finger is a printed carriage + 30 x 30 pad that hangs 43 mm below the arm axis, so the arm grips **level**:
  at phi = +2.8 deg the pad centre is at z 25 = the centre of a 50 mm cube on the ground, 30 mm in front of the
  tracks (cube centre x 96).
* **Poses** (`tracked_config.h`): STOW +32 deg (driving: pads 30 mm above the ground, head below the sonar cone),
  GRIP +3, CARRY +28 (cube bottom >= 14 mm above the ground), gap OPEN 70, CLOSED 47 (3 mm past contact).
* **Design payload: 50 mm cube, 50 g.** Shoulder load 0.34 kg cm at the arm = 0.23 kg cm at the MG90S (stall
  ~1.8-2.2 kg cm). SG90 squeeze ~11 N per finger at stall (2 x 0.5 x 11 N >> 0.5 N weight).
* **Balance** (CoM, static tip-over angle to the nearest track edge, `manifest.json` -> `balance`):

| Pose | Mass | CoM (mm) | Tip forward / back / back on the tail / side |
|---|---|---|---|
| home, arm level | 0.649 kg | (3.0, -0.4, 49.0) | 38.9 / 42.9 / 76.2 / 51.7 deg |
| stowed (arm +32 deg), driving | 0.649 kg | (2.9, -0.4, 49.9) | 38.4 / 42.3 / 75.7 / 51.2 deg |
| gripping the cube on the ground | 0.699 kg | (9.7, -0.4, 47.4) | 34.7 / 47.8 / 78.0 / 52.7 deg |
| carrying the cube (arm +28 deg) | 0.699 kg | (10.6, -0.4, 49.6) | 32.7 / 46.9 / 76.9 / 51.4 deg |
| arm at the lower hard stop, cube | 0.699 kg | (8.7, -0.4, 46.3) | 36.1 / 47.9 / 78.4 / 53.3 deg |

  The CoM stays well inside the contact patch (x +-42.5, y +-62.5) in every pose; with the cube it moves 6-7 mm
  forward. Moving the Mega from the old top plate (z 85) down to the deck lowered the CoM by 4 mm (z 53.0 -> 49.0)
  and raised the worst tip angle from 30.8 to 31.8 deg (carrying); dropping the top plate saved 24 g. Masses of the servos, boards and battery are datasheet values at their CAD positions; plates, prints
  and fasteners from the CAD volumes. The rear anti-tip tail (11 g with its screws) moved the CoM 1 mm back: the
  worst forward tip angle went from 31.8 to 32.7 deg and the plain backward angles dropped by about 0.7 deg; the
  "back on the tail" column is the angle about the tail skid once the tail touches (it touches at 24 deg nose-up).

## Interference

`build_tracked_bot.py` writes pose batches that move the arm and fingers to every hard-stop combination (arm -12 /
+44 deg x gap 41 / 74) and the grip pose with the fingers open, run `inspect.interference` and move back
(`tracked_interference.py` classifies the results into `interference.json`). A last batch, `usb_access`, places
plug-sized probes (USB-B 18 x 16, barrel 12 x 12) from the Mega's jacks out behind the robot and checks them against
every body. Result: **no residual overlap** in the build pose (189 bodies, 52 intended contacts: screws in nuts /
inserts / pilot holes / standoffs / through PCB holes), in all 5 gripper extremes (7 intended contacts each) and
for the USB / barrel-jack probes. A 50 mm cube placed at the grip pose touches only the pads.

## Design choices

* **Rear anti-tip tail (wheelie bar) for the 20 / 26 mm bumps**: the 2016 course had half-round bumps taller than
  the track's 19.5 mm axle height. With belt-coupled tracks the driven front run pulls the nose up about the rear
  contact; in the Isaac PhysX run the untailed robot reared past 37 deg on the 20 mm bump and flipped backwards on
  the 26 mm one. Two printed PETG arms (5 mm thick, on the walls' outer faces at |y| 38..43, 2 x M3x12 + nut each
  through the wall) carry a round skid r 5 at x -92, z 25.7 (20.7 mm ground clearance). The skid and the rear of the
  track touch flat ground together at **24 deg** nose-up: above the 17.8 deg a 26 mm climb needs (asin(26/85)) and
  below the firmware's 30 deg `PITCH_MAX` back-off, so the robot leans on the tail, the tracks keep pulling, and
  the nose drops over the crest. Raising the front sprocket or adding a top idler was rejected: the #3035 loop is a
  fixed 30 links, so a raised front shortens the ground contact to ~55-62 mm, puts the payload CoM (x ~ 11) near
  the front contact edge (forward tip 1-9 deg) and does not stop the back-flip; the right track's front is also
  the driven N20, which would have to move.
* **N20 instead of the JGA25-370**: the Pololu drive sprocket is a press fit on a 3 mm D shaft, which the N20 has
  natively (no adapter, no extra length); the 12 mm tall gearbox keeps 13.5 mm under the motor where a coaxial
  25 mm JGA25 would leave ~7 mm; both motors (with encoders) fit between the side panels staggered front / back
  without overlapping (each reaches 24 mm inboard of its panel, to |y| 18); torque: stall 0.157 N m at 11.1 V / 18 mm sprocket
  pitch radius = ~8.7 N per track against ~2.3 N needed per track for a 0.71 kg robot on a 20 deg slope with skid
  turning (~3.7x margin); the same part as ATMoBOT (one Olimex order).
* **TB6612FNG instead of the L298N**: 20 x 20 mm fits beside the battery between the motors, ~0.3 V drop instead of
  ~2 V, 1.2 A continuous > 0.82 A N20 stall at 11 V, VM 13.5 V > 12.6 V full 3S.
* **Side-panel window carries the motor**: the gearbox passes through a snug 10.2 x 12.2 window right next to the
  sprocket, so the radial track load goes into the panel; the clamp (cradle + cap, 2 x M3 into inserts each)
  holds the can and sets the axial position (shaft tip 0.3 mm inside the sprocket's outer face).
* **Idler offset**: a 3 mm nylon spacer between the panel and the shoulder of the Pololu bolt puts the idler's
  teeth on the track centre line, like the drive sprocket.
* **Gripper on the tall side panels**: the walls run from the roof bridge to the front (x -58..62) and carry the
  pivot, the shoulder servo and the stop slot, so no extra mount plates are needed; the arm hub spans the 68 mm
  between the walls.
* **Sonar on a tall mast** (transducers at z 116): the stowed gripper head stays below its cone.
* **Mega on the deck, no top plate**: the Mega (37 g) sits on 10 mm standoffs between the walls, behind the
  shoulder gear and the arm's stop disc, its USB-B and barrel jack facing the open rear under the roof bridge; the
  wires to the TB6612 and battery come up through the deck holes under the board. The bucks, the MPU-6050 and the
  HC-05 moved to the deck wings over the tracks, so the old 112 x 76 top plate was no longer needed: a 38 x 76
  mast bridge carries the sonar mast and ties the wall tops at the front, the roof bridge at the rear.
* **Perspex in the renders, GLB and sim** is drawn frosted (light blue-grey, opacity 0.62), not glass-clear.

## Assembly notes

1. Laser-cut the plates (`fab/README.md`: kerf, sheet thickness), print the PETG parts, melt the heat-set inserts
   into the motor cradles (4 each) and the arm's stop disc (1); press the 2 x 623ZZ into the arm hub ends.
2. Motors: push each N20 gearbox through its side-panel window from the inside, cradle under it (2 x M3x10 from
   outside the panel into the inserts), cap on top (2 x M3x12 down into the cradle inserts) - snug, not crushing.
   Press the drive sprocket onto the D shaft from the outside until it sits on the shaft end (0.8 mm gap to the
   gearbox boss).
3. Idlers: shoulder bolt from outside through the idler, 3 mm nylon spacer, panel; Pololu washer + nut inside.
4. Belly plate tabs into the side panels (2 x M3x12 from below, T-slots), battery on its hook-and-loop pad,
   TB6612 on foam tape; 4 x M3x10 standoffs onto the deck (M3x6 from below) before the deck goes on; deck onto the
   side-panel tabs (4 x M3x12 from the top). Fit the tracks over the sprockets.
5. Walls into the deck (tabs + 3 x M3x12 each from below), MG90S into the right wall's window (2 x M2x8 + nuts),
   arm hub between the walls on the M3 rod (washer each side, nyloc nuts outside), grub screw pin into the slot;
   servo gear with the trimmed horn onto the MG90S at 1500 us with the arm at +16 deg (bench `#a 16`).
6. Gripper head: SG90 through the back plate (2 x M2x8), pinion + trimmed horn on its spline at 1500 us with the
   racks at gap 58, racks + fingers into the channels from the front (M2x8 rack pins), head cover (2 x M2x8).
7. Wire the motors, TB6612 and battery up through the deck holes, Mega onto its standoffs (4 x M3x6), mast bridge
   between the wall tops (M3x12 through the walls), sonar mast (M3x12 from below) with the HC-SR04 behind it, roof
   bridge (2 x M3x12), tail arms on the outer wall faces (2 x M3x12 each, nuts inside). The Mega's USB and barrel jack stay reachable from the rear.
8. Electronics per `hardware/tracked_bot_wiring.svg`: LM2596 logic on the left wing, servo on the right wing,
   HC-05 on the left wing; GY-521 flat on the right wing, X arrow forward, Y arrow left. Set
   the bucks to 5.0 V and 6.0 V before connecting anything.

## Regenerate

```bash
python3 cad/tools/build_tracked_bot.py OUT            # OUT = a folder SolidCraft may read/write
# in SolidCraft (MCP): new_design, then batch {path: OUT/tracked_build_1.json} ... _8.json, then
# create OUT/tracked_bot/{stl,step,parts,print_raw} and batch {path: OUT/tracked_export.json}
# interference: batch inspect.interference (all bodies), then each OUT/tracked_pose_<name>.json (sorted), then the
# usb_access probe batch, into one reply file, and: python3 cad/tools/tracked_interference.py REPLY.json \
#   home,arm+44_gap41,arm+44_gap74,arm-12_gap41,arm-12_gap74,grip_gap74,usb_access
python3 cad/tools/process_stl.py OUT/tracked_bot/stl cad/tracked_bot/stl
python3 cad/tools/process_stl.py OUT/tracked_bot/parts cad/tracked_bot/stl/parts
python3 cad/tools/tracked_postprocess.py OUT/tracked_bot OUT/tracked_bodies.json
python3 cad/tools/tracked_fab.py
python3 cad/tools/verify_tracked.py
```

Every plate is inserted into its SolidCraft sketch from the same DXF text the laser cutter gets, so the CAD and the
cut files cannot disagree (`verify_tracked.py` checks CAD acrylic volume = DXF area x 4 mm to 0.2 %). SolidCraft
note: the plate extrude does not take the left wall's arc slot (a polyline loop) as a hole, so the build cuts it
with a separate extrude from the same polyline.

## Open points (to verify on the real parts)

* Pololu sprocket tooth count (12 assumed from the 30-link loop) and therefore 113.3 mm per turn: count the teeth
  and calibrate `MM_PER_REV` with the `C` command over 1 m.
* N20 gearbox / can section 10 x 12 (Olimex drawing) for the window and clamp; encoder board 17.3 x 10.5 incl. its
  side connector (typical listing).
* The shoulder bolt's 12 mm thread variant is needed (spacer 3 + panel 4 + washer 0.5 + nut 2.4 = 9.9 mm).
* SG90 envelope assumed equal to the MG90S (22.8 x 12.2 x 22.7, flange holes 27.8 apart); horns trimmed to r 6 to
  sit inside the gear / pinion pockets.
* 623ZZ seats are drawn 10.0 mm: print a test ring and adjust for a light press fit on your printer.
