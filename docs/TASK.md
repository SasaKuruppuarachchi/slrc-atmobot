# SLRC 2016 "Avengers": the university-category task, reconstructed

The Sri Lanka Robotics Challenge 2016 was run by the E-Club of the University of Moratuwa on
11–12 November 2016 under the theme **"Avengers"**. The university category was also the Sri Lankan
country final for the International Robotics Challenge (IRC). The official rulebook isn't online any more,
so this page rebuilds the task from three sources:

* the team's own video of the **winning run** (152 s, examined frame by frame; timeline below; landmark
  positions re-measured with homographies fitted to the grid in six frames),
* public write-ups of the event (University of Colombo / UoM news posts),
* team memory: *"the gate can only be pushed by the auto bot"*; the clone stickers and the Jedi zone are on
  the floor during the dry run, which is how the auto bot knows where the blocks are; the block is handed over
  beside the grid in front of the manual bot; the gate is open in the dry run and closed for the main run,
* **rules recovered from the 2016 organisers' email to participants**:
  1. The clone block position changes according to the judges' preferences.
  2. To identify the clone block position, a sticker with a special pattern is placed over the
     intersection: black centre, four white squares, then a black gap before the line resumes. The email
     says "3 mm × 3 mm"; the photo shows line-width squares, so the model uses 30 mm.
  3. Once the clone block is picked, that intersection becomes a junction the robot may go through.
  4. The position of the Jedi zone changes.
  5. The Jedi zone is a junction.

Dimensions are estimates from the video, using the robots and the 30 cm grid as scale. Every number the
code uses is in [`sim/arena_spec.py`](../sim/arena_spec.py) and [`SPEC.md`](SPEC.md).

## The task in one paragraph

Each team fields **two interdependent robots**: an **autonomous** grid follower (AUTO, our **ATMoBOT**) and
a **manually driven** robot (MANUAL).

1. Before the timed run, AUTO does a **dry run** (grid search) to discover which grid lines exist. The
   judges' **clone stickers** and the **Jedi zone** are already on the floor, so AUTO also maps where the
   blocks will stand. The gate is open.
2. The judges place two **clone blocks** on the stickers and close the **gate**.
3. AUTO (from the **red** start) drives to **clone A**'s sticker, grips it (the sonar places it under the
   gripper) and sets it down **beside the grid**, in front of MANUAL, which came from the **yellow** start over a
   **ramp** and waits in its lane.
4. AUTO pushes the **gate** that shuts MANUAL in, and checks with its sonar that it is open. **Only AUTO may
   push the gate.**
5. MANUAL leaves through the gate and drops clone A **into the pit**. The filled pit is AUTO's **only
   path** to the other half of the grid.
6. AUTO crosses and takes **clone B**, which stands in front of the target's round hole, to the **Jedi zone**.
7. MANUAL **shoots a small ball** into the target from the yellow square off the board's south-east corner.

If either robot fails, the other cannot finish.

## Arena (as modelled)

```
 north  ┌──────────────── blue ───────────────────────────────────────┐
        │  [ramp]        [YELLOW]=manual start   [RED]=auto start (stub line to grid)
        │  manual lane    ┌─ 8 × 10 junction grid, 300 mm pitch, 30 mm white lines ─┐
        │  (handover:     │  clone A: any of columns 1–3, rows 5–8 (sticker)        │
        │   block set down│                                                    ┌──────┐
        │   beside (0,7)) │                                                    │TARGET│ hole faces S
        │  fence━━━  ━━━━●━━━━ GATE (swivels on pole ● at the grid edge)       └──────┘
        │                    ═══ rows 3|4: no vertical lines except column 0 ═══     │
        │                [PIT] (0,3)          [JEDI] (5,3)   clone B ▣ (7,3)  │
        │                    │                                            │ ┃ line of fire
 south  └────────────────────┴─────────────────────────────────── [SHOOT] ┘  (column 7)
```

| Element | Model |
|---|---|
| Grid | 8 × 10 junctions, 300 mm pitch, 30 mm lines. Several segments are missing; the dry run finds them. |
| Split | No vertical lines between rows 3 and 4 except in column 0. **Junction (0,3) is the pit.** |
| **Gate** | 660 × 12 × 120 mm panel that **swivels about a pole through its centre, standing on the grid's west edge** (−0.15, 1.40). Open (along the grid edge) during the dry run, so its segment (0,4)–(0,5) is in AUTO's map. Closed for the main run: its west half (plus a short fixed fence) shuts MANUAL's lane and its east half lies across column 0 between rows 4 and 5. AUTO plans through it: from (0,4) facing N the sonar sees the panel, AUTO pushes the east half north; past 10° the latch releases and it swings to 90°, opening a 34 cm passage. AUTO reverses to (0,4) and checks with the sonar that the panel has gone. **Only AUTO may push it** (MANUAL contact = foul). |
| Handover | AUTO stands on a junction of the grid's west edge, (0,7) (or (0,6) when clone A was on (1,7)), facing west, and sets clone A down 98 mm outside the board, in front of MANUAL waiting in its lane. |
| Ramp | 40 mm triangular hump across the lane, by the manual start |
| Clone A | 120 mm white cube on a sticker. The judges choose the junction (random in the simulation: columns 1–3, rows 5–8). Its top carries a white "+" on black, so the grid is continuous once it fills the pit. |
| Clone B | 120 mm white cube on a sticker on the line of fire, column 7, rows 0–3 (video: (7,3), right in front of the hole) |
| Stickers | Black 150 mm square: black centre, four 30 mm white squares, black gap. The lines are broken within ±75 mm of the junction. On the floor from the dry run on. |
| Jedi zone | A junction painted with a 90 mm white square, (5,3): same row as clone B, two columns west (video). On the floor from the dry run on. |
| Pit | 130 × 130 mm, 120 mm deep, at the west edge of the grid (5 mm clearance per side) |
| Target | 340 mm cardboard cube standing on the board over (7,4), east face at the board edge, Ø220 mm hole in its **south** face centred on column 7 at 200 mm height (video: 0.375 ± 0.03 m; 0.34 m keeps AUTO's turning circle clear of it). The lines it covers are unusable. |
| Shoot zone | Yellow 0.42 m square just outside the board's south-east corner; MANUAL shoots due north up column 7 (~1.4 m) |
| Ball | 40 mm ping-pong ball |

## Timeline of the 2016 winning run (from `ref/video.mp4`)

| t (s) | What happens |
|---|---|
| 0 – 35 | **Dry run.** The auto bot (small, blue under-glow, tall two-finger arm) leaves the red square, explores the grid line by line and comes back. The manual bot (4WD, green glow) waits on the yellow square. |
| 36 – 44 | Both robots go back to their start squares. |
| 45 – 60 | **Judges set up.** Clone A goes on a sticker next to the gate/pole, a cone goes by the gate, and clone B goes on the sticker in front of the target hole. |
| 66 | **Start.** The auto bot leaves the red square. The manual bot drives off towards the ramp and the lane behind the wall (70–72). |
| 73 – 78 | The auto bot follows the row towards the wall, sees the box with its sonar, and stops in front of it with the arm down. |
| 78 – 80 | Grip, then lift. The parallel arm keeps the box upright overhead. |
| 80 – 87 | The auto bot carries clone A to the grid edge and **sets it down beside the grid** in front of the manual bot (87.5). |
| 88 – 94 | The auto bot drives to the end of the **gate** and **pushes it** (92–94). The panel swings on its pole; a judge's hand completes the swing (94–95). |
| 95 – 96 | The manual bot, holding clone A, comes out **through the opened gate**. |
| 96 – 106 | The manual bot carries the box down the lane to the **pit** at the grid edge. The auto bot waits beside it. |
| 108 – 122 | A team member reloads the ball into the manual bot's launcher (allowed). The manual bot lines up and **pushes the box into the pit** (122.5 → 123, the box vanishes). |
| 124 – 131 | The auto bot **crosses the filled pit** into the other half of the grid. The manual bot drives back towards its start corner. |
| 138 – 147 | The auto bot reaches the target, **grabs clone B** from the sticker in front of the hole, and carries it to the **Jedi zone** (a white junction patch, 146–150). |
| 148 – 150 | The manual bot, lined up on the yellow square, **fires the ball into the target hole**. |
| 151 | The crowd goes wild. Winning run. |

## Interpretation choices made for the rebuild

* The **dry run** happens with the pit covered (the video's dry run crosses that area) and the gate open. The
  judges' marks are already down; AUTO records the stickers and the Jedi patch in its map, which it stores in
  EEPROM. The sticker north of the pit is clone A, the one south of it clone B.
* **Grid size.** A homography measurement of the video suggests the 2016 board was smaller (5 × 9 junctions,
  no missing lines, pit in the south-west corner). The rebuild keeps its 8 × 10 grid with the split at rows
  3|4 (team decision) and places the target, clone B, the Jedi zone and the shoot zone in the video's relative
  positions along the east and south edges.
* Clone positions are random in the simulation (`run_mission.py --seed`), like the judges' choice.
* The real 2016 arm was a parallel-bar lift that kept the payload level. The simulation does the same
  with a driven "wrist" joint.
* The 2016 manual bot was driven by a person with a phone app over Bluetooth. The rebuild keeps that
  exact protocol and adds a **ground-truth pilot** that drives the same protocol automatically
  ([`sim/gt_pilot.py`](../sim/gt_pilot.py)).
* The ball is reloaded by a team member after a miss, as at 108–115 s in the video.
* The rule "only the auto bot may push the gate" is enforced by the simulator's referee. If MANUAL touches
  the gate panel, it is a **foul**, and so is the latch being released by MANUAL. The gate is modelled as
  spring-latched: AUTO pushes it past 10° and it swings open. This stands in for the judge's hand at 94 s.
* AUTO bridges a clone sticker junction it has emptied using odometry, because the sticker breaks the lines.
* Which clone was which is our reading of the video: A was handed over, B was taken to the Jedi zone.
  The team confirmed it.

## Sources

* University of Colombo news, "Team DESTROYER wins silver award at Sri Lanka Robotics Competition"
  (SLRC 2016 task summary): <https://cmb.ac.lk/team-destroyer-wins-silver-award-at-sri-lanka-robotics-competition>
* University of Moratuwa, "Sri Lankan Robotics Challenge": <https://uom.lk/university_news/sri-lankan-robotics-challenge>
* The team's 2016 run video (not redistributed here, because it shows identifiable bystanders).
