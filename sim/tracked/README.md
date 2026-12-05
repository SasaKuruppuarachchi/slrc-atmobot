# TRACKED bot simulation

The firmware core (`firmware/tracked_bot/src`, compiled for the host) drives a simulated robot over a rough-terrain
course (`terrain_spec.py`): two half-round speed bumps (**20 and 26 mm**, taller than the track's 19.5 mm axle height), a 15 deg ramp with an 80 mm plateau, a rubble field of
70 rocks (6-16 mm), crates the sonar must see, and 250 mm arena walls. The robot model follows the 2026 redesign
(`cad/tracked_bot/manifest.json`): Pololu 30T tracks (85 mm sprocket centres, outer radius 19.5 mm), staggered
coaxial N20 drives, front gripper stowed, rear anti-tip tail.

![bumps](../../docs/img/sim_tracked_bumps.png) ![rubble](../../docs/img/sim_tracked_rubble.png)

Demo: [`media/tracked_demo.mp4`](../../media/tracked_demo.mp4) (HUD), [`media/tracked_isaac.mp4`](../../media/tracked_isaac.mp4) (raw Isaac view).

| File | What |
|---|---|
| `tracked_cores.py` | ctypes binding of `libtracked_core.so` (16-byte outputs incl. the gripper joint commands) |
| `test_tracked_core.py`, `plant2d.py` | 23 host unit tests on a 2-D DC-motor / skid-steer plant (N20 numbers) |
| `terrain_spec.py` | the course, shared by both simulators |
| `scene_tracked.py`, `run_tracked.py` | **Isaac Sim 6 / PhysX** model and runner (used for the demo video) |
| `contact_check.py` | interpenetration check: collider coverage of the CAD, and every recorded frame against the terrain |
| `make_tracked_video.py` | checks a recorded run, then HUD video, raw Isaac video, stills, poster (GStreamer H.264) |
| `hud_tracked.py` | HUD (firmware state, sonar, tilt, track speeds, battery, map), cards, GStreamer H.264 |
| `terrain_sil.py` | **CPU terrain SIL**, numbers only (numpy, no GPU): fast behaviour check, no contact model, no video |

## Isaac Sim 6 / PhysX run (demo video)

```bash
flock -o /tmp/isaac.lock ~/isaacsim/python.sh sim/tracked/run_tracked.py --seconds 75 --record sim/out/tracked_rec
~/isaacsim/python.sh sim/tracked/make_tracked_video.py sim/out/tracked_rec    # check, then encode
~/isaacsim/python.sh sim/tracked/contact_check.py --cover                     # colliders vs CAD
```

`run_tracked.py --record DIR` writes the chase-camera view (`raw.avi`, 30 fps), the firmware state per frame
(`frames.jsonl`), the robot and stone poses per frame (`poses.npz`) and the result. `make_tracked_video.py` first
runs `contact_check.py` on the poses and **refuses to encode** if any frame has a robot vertex more than 2 mm inside
the ground, a bump, the ramp, a crate, a wall or a stone (at the stone's logged pose); then it writes
`media/tracked_demo.mp4` (HUD, x2 after 32 s), `media/tracked_isaac.mp4` (raw view, real time),
`docs/img/sim_tracked_{bumps,ramp,rubble,scan}.png` and a poster. No ffmpeg: GStreamer `openh264enc`.

Collisions (`scene_tracked.py`, colliders from `cad/tracked_bot/manifest.json` -> `sim_hints`):

* **chassis**: 29 convex pieces on the chassis body: every plate as a box or a convex prism of its outline (side
  panels, belly, deck, both walls low and high, roof, mast bridge, sonar mast), the two tail arms (mount + strut
  with the round skid, convex prisms of the printed outline), motors + clamps, idler bolts, TB6612,
  bucks, MPU-6050, HC-05, Mega + USB jack, MG90S + shoulder gear, sonar, arm axle nuts.
* **gripper**: 13 pieces: hub, stop disc, gear sector, rails, head, SG90, carriages, racks and pads, at the STOW pose the
  firmware holds in AUTO (fixed to the chassis body).
* **track modules**: per side seven wheels with the track's outer radius (19.5 mm) from the drive sprocket to the
  idler; their union is the stadium-shaped track loop to within 0.8 mm, sprockets included. The belt is modelled by
  hard 1:1 mimic joints (`PhysxMimicJointAPI`): the other six wheels turn exactly with the drive sprocket, which
  alone carries the N20 model (velocity drive: damping = back-EMF, force limit = stall force at the track), so the
  whole motor force reaches whichever wheel touches. Track friction 1.1 / 1.0 (silicone with its tread). Lost: belt
  stretch and tension.
* **terrain**: ground, arena walls, crates, speed bumps (half cylinders), ramp (convex prisms) are static colliders;
  the **70 rubble stones are dynamic** boxes (2.0 g/cm3) that the tracks push, tip and climb.
* contact offset 2 mm, rest offset 0 on the robot and the stones.
* `contact_check.py --cover`: every CAD vertex of the chassis (tail arms included), arm and fingers lies inside a
  collider (0 vertices more than 2 mm out); the track bands and sprockets are at most 0.81 mm outside the 7 cylinders.

Sensors: 3 PhysX raycasts for the HC-SR04 (from the transducers, tilting with the chassis), chassis pose and yaw
rate for the MPU-6050, sprocket joint for the encoders (2800 counts per 113.3 mm). Visuals are the CAD link STLs,
perspex drawn frosted (opacity 0.62).

**Result (2026-12-05, `--seconds 75`, recording kept in the git-ignored `sim/out/tracked_rec`):** both bumps
climbed on the first try with no back-off, then the 15 deg ramp (pitch -16.8..+15.0 deg) and the stone field, stones
pushed aside and tipped; 4 sonar scans at crates and walls, no stall, no tilt event, 10.96 m driven.

| Bump | Height | On it | Peak pitch (nose up / down) | Back-offs |
|---|---|---|---|---|
| 1 | 20 mm | 1.2-3.8 s | +26.6 / -14.1 deg | 0 |
| 2 | 26 mm | 3.8-5.9 s | +28.8 / -22.0 deg | 0 |

The robot rears until the tail skid touches (24 deg on flat ground, a few degrees more while the rear of the track
is still on the bump's flank), leans on it while the tracks pull the front run over the crest, and drops forward.
The peak stays under the firmware's 30 deg `PITCH_MAX`. Contact check: 2250 frames, 0 over 2 mm, deepest 1.9 mm (a track band on a
stone), 99th percentile 0.63 mm. Wall time ~65 s for the run,
~11 min for the contact check.

Sensitivity (`--track-mu 0.9`, 30 s, not recorded): it still climbs both bumps without a back-off or tilt event,
but slowly: it sits on the tail on the 20 mm bump for ~7 s (pitch 17-25 deg, the tracks slipping) before it gets
over, and on the 26 mm bump the pitch reaches 35 deg for ~0.3 s (shorter than the firmware's tilt confirmation
time). At 0.9 the tail is the margin; on the real robot the silicone's grip on the course surface decides it.

What the PhysX run changed:

1. The first run had seven **independently** driven wheels with 1/7 of the motor each; the front wheel could not lift
   the robot over a 20 mm bump (the CPU model below had let it, because it ignores horizontal contact). The belt is
   now the mimic coupling above.
2. With the mimic belt but no tail, the driven front run lifts the nose about the rear contact: at friction 1.1 the
   robot reared over and **flipped backwards** on the 26 mm bump (TILT_FAULT); at 0.9 it reared to 37 deg on the
   20 mm bump and backed off. The fix is the rear anti-tip tail (`cad/tracked_bot/README.md`, design choices), not
   lower bumps: with it the same physics climbs both.
3. The HC-SR04 rays started inside the sonar's own collider and never returned an echo; they now start 8 mm ahead of
   the transducers.

## CPU terrain SIL (numbers only)

```bash
~/isaacsim/python.sh sim/tracked/terrain_sil.py --seconds 75                       # ~4 s, log -> $TMPDIR
```

(Isaac's bundled python is used only for numpy; no Kit app, no GPU.) A fast check of the firmware's behaviour on
the course. It is **not a contact simulation**: the body rests on a heightmap under the track outline and walls /
crates only block the footprint, so plates, tracks and the gripper can overlap stones and bumps. Its old software
renderer showed exactly that, so it was removed; the video and stills come from the PhysX run above. Model:

* **terrain**: 4 mm heightmap of the course.
* **support**: every 5 ms the body rests on the heightmap under the tracks' real lower outline (from the manifest:
  a stadium of radius 19.5 mm around the two sprocket axles, 2 x 35 samples per track) plus the belly plate
  (z 13), motor clamps (z 12), side-panel edges (z 11) and the stowed gripper pads. Height, pitch and roll minimise
  the centre-of-mass height with no sample below the ground (a 3-variable LP on a local grid), rate-limited to
  60 deg/s: the robot rocks over bumps, climbs the ramp, tips over its edge, and can be high-centred.
* **drive**: per track the DC-gearmotor model of `plant2d.py` (N20 100:1 at 11.1 V: stall 8.7 N at the track,
  25-count dead band, 577 mm/s no load), loaded by gravity along the slope, rolling resistance (x3 in the rubble,
  10 % slip) and skid-steer turning resistance; a track off the ground spins free; skid factor 1.45 (the firmware
  assumes 1.55). Mass 0.649 kg and CoM from the manifest. The tail is not a support point here, so this model
  never needs it; only the PhysX run shows whether the robot rears.
* **contacts**: crates and walls block the footprint (tracks + the stowed gripper, x -63..125 mm); the robot slides
  along faces and the tracks slip with a traction-limited load, so the encoders keep counting as on the robot.
* **gripper**: the stowed pads are support points (the core holds STOW in AUTO).
* **sensors**: HC-SR04 = 3 rays (+-7.5 deg) ray-marched in 3-D from the transducers on the mast (x 58, z 116 mm),
  tilting with the body; MPU-6050 = pitch / roll / yaw rate with noise; encoders = track travel x 24.7 / mm.

Result (2026-12-05, `--seconds 75`, 20 / 26 mm bumps): bumps, ramp and rubble crossed, max pitch 24.2 deg,
5 sonar scans, 1 back-off, 1 stall, no tilt event, 9.6 m driven in 75 s.

**Ground clearance**: the Pololu track set puts the axles 19.5 mm above the ground and the coaxial N20 gearbox is
12 mm tall, so the redesign has 11-13 mm under the side panels, motor clamps and belly (the first rebuild had 17 mm).
With the first rebuild's rubble (8-26 mm rocks) the redesigned robot high-centres in the field and stays stuck
(the no-progress check backs it off, but the tracks have no grip while it rests on the rocks), so the rubble rocks
are now 6-16 mm: rocks above ~12 mm are climbed by the 19.5 mm track nose only when they pass under a track.
