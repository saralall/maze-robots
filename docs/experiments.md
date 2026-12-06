# Experimental testing

This chapter describes how the two scout robots were tested and what the tests show. All
numbers come from `results/summary.csv` and `results/summary_by_setup.csv`; all charts are
in `results/charts/`. The commands that produce them are listed at the end.

## 1. Goals

The tests answer three questions:

1. **Does the design work?** Do the robots find every survivor, cover the whole maze, avoid
   the hazards and finish at the exits, on every maze and in every situation we planned
   for (one robot, two robots with and without radio, a failed or late partner)?
2. **What does each part contribute?** What does the second robot give, what does the radio
   rule give, and how does P (PD) wall following compare with bang-bang control?
3. **Where are the limits?** How fast can the robots drive, how much sensor noise and radio
   loss do they tolerate, which controller terms are essential, and which situations break
   the design?

## 2. Method

### 2.1 Simulation and environment

- **Simulator:** Webots R2025a, headless in fast mode (`scripts/run_experiments.py`). All
  three mazes were also run in the normal Webots window and behaved the same.
- **Mazes** (built for this project, 30 cm corridors, no loops, two entrances A and B):

  | Maze | Size | Survivors | Hazards | Character |
  |---|---|---|---|---|
  | maze_a | small | 3 | 2 | simple |
  | maze_b | medium | 4 | 2 | longer corridors |
  | maze_c | large | 5 | 3 | most turns and dead ends |

- **Robots:** two e-pucks using 8 IR distance sensors, the camera, both wheel encoders, a
  compass, 3 floor sensors, the radio and the body LED. Both follow the right wall: robot 1
  from entrance A, robot 2 from entrance B.
- **Time limit:** 300 s simulated time per run.

### 2.2 Setups

**Verification setups** check the design and compare its parts. The **main dataset** is the
realistic version **T1R–T8R**: each setup with extra sensor noise (level 1) and random start
offsets (up to 3 cm and 0.1 rad), so that every seed is a genuinely different run. The same
setups without noise and offsets (T1–T8) are kept as a **noise-free reference**.

| ID | Robots | Radio | Wall following | Question |
|---|---|---|---|---|
| T1(R) | 1 | off | P (PD) | Baseline: one robot drives the full round trip |
| T2(R) | 2 | off | P (PD) | What does a second robot give without cooperation? |
| T3(R) | 2 | on | P (PD) | What does the radio "half done" rule give? |
| T4(R) | 2 | on | bang-bang | P vs bang-bang (compare with T3) |
| T5 | (all runs) | | | Odometry estimate vs true position (no runs of its own) |
| T6(R) | 1 | on | P (PD) | Partner failure: robot 2 never comes |
| T7(R) | 2 | on | P (PD) | Staggered start: robot 2 starts 6 s × seed late (6–30 s) |
| T8(R) | 2 | on | P (PD) | Partner fails mid-mission: robot 2 stops and goes silent at 40 s |

**Experiments** change one setting at a time and may fail; a failure there is a result:

| ID | Changed setting | Values | Based on | Mazes × seeds |
|---|---|---|---|---|
| V06–V16 | cruise speed | 0.06–0.16 m/s (default 0.08) | T3 | 3 × 2 |
| W095, W125 | right-wall setpoint (raw IR) | 95, 125 (default 110) | T3 | 2 × 2 |
| G05, G20 | P gain | 0.5×, 2× | T3 | 2 × 2 |
| N1–N4 | extra sensor noise | levels 1–4 | T3 | 3 × 5 |
| SV | survivors moved sideways in their dead ends | 4.5–15 cm from the wall | T3 | 3 × 5 |
| SO | start offsets | up to 3 cm, 0.1 rad | T3 | 3 × 5 |
| K000–K800 | P gain | 0×–8× | T3R | 2 × 2–3 |
| H000–H200 | compass heading (damping) gain | 0×–2× | T3R | 2 × 2–5 |
| L25–L90 | radio messages dropped on arrival | 25, 50, 90 % | T3R | 3 × 3 |

In total 437 runs: 105 noise-free verification runs, 105 realistic verification runs and
227 experiment runs.

### 2.3 Number of runs

- **Verification:** 5 seeds per setup and maze.
- **Sweeps:** 2 seeds per value. In T1R–T8R the spread between seeds was 0.2–0.7 s (2.6 s for
  bang-bang on maze_c), far smaller than the effects the sweeps measure.
- **Near a pass/fail boundary:** 3–5 seeds, because there the outcome itself can change with
  the seed (T8R maze_c: 1 of 5 runs missed the time limit).
- **Coarse to fine:** a new sweep starts with 1 seed per value to find where the behaviour
  changes; the values around that point then get more seeds. No reported result rests on a
  single run.
- **Noise:** the e-puck model has no encoder noise and its IR noise can't be changed, so extra
  noise is added in the controller (`sensing.py`). Each level roughly doubles the last: a
  random encoder error per step, a systematic right-wheel scale error (0.5–4 %), random and
  systematic compass error, and relative IR noise (2–20 %).

### 2.4 Metrics

All metrics are computed by `analysis/experiments.py` from the robots' logs and the
supervisor's log of the true positions. Only the analysis uses the true positions; the
robots never do.

| Metric | Definition |
|---|---|
| Mission time | When the last robot that must finish reaches DONE (finished runs only) |
| Time to all survivors | When the last survivor is first reported by either robot |
| Time to full coverage | When the last corridor cell is first visited by either robot |
| Coverage | Share of corridor cells visited (from the true positions) |
| Total distance | True distance driven by all robots |
| Wall gap | Distance from the robot's side to the right wall while it hugs the wall: mean and standard deviation (std) |
| Closest to a wall | Smallest true clearance between robot and wall |
| Collision | True clearance ≤ 2 mm, or the two robots touching |
| Hazard entry | The robot's centre inside a hazard tile |
| Hazards reported | Hazard tiles with a robot's own hazard report within 0.3 m of the tile centre (either robot) |
| Odometry error | Distance between the odometry estimate and the true position |
| Survivors known by both | Survivors that both robots know at the end (seen or received by radio) |

- **Success** means every robot that must finish is DONE before 300 s, every survivor is
  reported by the team (either robot) and every corridor cell is visited. The team
  definition is used because the mission is to find the survivors, not to share them.
  Collisions and hazard entries are counted separately and don't fail a run.
- **Only the mission counts:** every metric uses the log rows up to each robot's DONE (or up
  to the mission end, or 300 s, if it never finishes). The robots keep logging after DONE
  until the runner stops Webots, and that moment varies; cutting the logs makes the same
  seed give exactly the same numbers. This was checked: re-runs with logs of different
  length gave identical summary rows, also on another team member's computer.
- The bar charts show means only. The spread between seeds is given in the tables, because
  error bars of 0.2–2.6 s would be invisible at the scale of the charts.

### 2.5 Hypotheses

- **H1:** A second robot cuts the time to find all survivors and to cover the maze, but
  without radio not the mission time (T1 vs T2).
- **H2:** The radio "half done" rule cuts the mission time and the total distance (T2 vs T3).
- **H3:** P control keeps a steadier wall distance than bang-bang (T3 vs T4).
- **H4:** The odometry error grows with the distance driven (T5).
- **H5:** If the partner fails, the wait timeout lets the remaining robot still finish
  (T6, T8).

## 3. Verification of the design (main dataset T1R–T8R)

**104 of 105 runs succeed.** Every survivor was reported, every corridor cell was visited
and there were no collisions and no hazard entries in any of the 210 verification runs (with
and without noise). The one failure is a T8R run in maze_c (section 3.3).

**Every hazard was reported** in every successful verification run (209 of 210; the failed
T8R run stopped at 300 s before its third hazard). A robot reports a hazard when it starts
the U-turn, about 0.2 m from the tile centre, so the reports land 0.15–0.2 m from it. When
the partner fails (T6, T8) robot 1 reports the hazards of the other half too. Both robots
drive the cycle in the same direction, so they meet a hazard from the same side and the
second report of a hazard is recognised as the same place.

### 3.1 Mission time, survivors and coverage (T1R, T2R, T3R)

Charts: `mission_time_realistic.png`, `time_all_survivors.png`, `time_full_coverage.png`,
`distance.png`. Mean ± std of 5 seeds, in seconds (distance in metres):

| Maze | Setup | Mission time | All survivors reported | Full coverage | Total distance |
|---|---|---|---|---|---|
| maze_a | T1R | 175.1 ± 0.2 | 151.3 ± 0.3 | 150.0 ± 0.3 | 9.31 |
| maze_a | T2R | 175.2 ± 0.3 | 70.7 ± 0.5 | 69.3 ± 0.5 | 18.60 |
| maze_a | T3R | 94.5 ± 0.6 | 70.7 ± 0.5 | 69.3 ± 0.5 | 9.50 |
| maze_b | T1R | 229.8 ± 0.4 | 157.9 ± 0.3 | 203.2 ± 0.3 | 12.27 |
| maze_b | T2R | 229.9 ± 0.4 | 92.9 ± 0.4 | 92.8 ± 0.4 | 24.52 |
| maze_b | T3R | 119.5 ± 0.3 | 92.9 ± 0.4 | 92.8 ± 0.4 | 12.45 |
| maze_c | T1R | 251.3 ± 0.7 | 198.5 ± 0.7 | 213.2 ± 0.7 | 12.89 |
| maze_c | T2R | 251.4 ± 0.4 | 77.2 ± 0.4 | 91.9 ± 0.5 | 25.75 |
| maze_c | T3R | 130.1 ± 0.5 | 77.2 ± 0.4 | 91.9 ± 0.5 | 13.07 |

- **A second robot without radio (T1R vs T2R):**
  - The mission time stays the same. Without radio a robot can't know that its partner has
    covered the other half, so each robot still drives the full round trip.
  - The time until all survivors are found drops by 41–61 % and the time to full coverage
    by 54–57 %: the two robots search the two halves at the same time.
  - The total distance doubles, because both robots drive everything.
  - **H1 confirmed.**
- **The radio "half done" rule (T2R vs T3R):**
  - Mission time drops by 46–48 % and total distance by 49 %. Each robot stops at the other
    entrance as soon as the partner reports that its half is done.
  - The time to find all survivors doesn't change: the radio doesn't make the search faster,
    it ends the mission as soon as the search is complete.
  - The robot that arrives first waits on average 2.4–7.6 s for its partner.
  - **H2 confirmed.**
- **Noise-free reference:** without noise and start offsets the same setups take 0.4–2 s
  less (T1 173.7 / 228.2 / 249.3 s, T3 94.1 / 118.9 / 129.2 s on maze_a / b / c), with a
  spread below 0.1 s. Every conclusion is the same (`mission_time.png`).

### 3.2 P vs bang-bang wall following (T3R vs T4R)

Charts: `wall_gap_mean.png`, `wall_gap_std.png`. Mean ± std of 5 seeds:

| Maze | Mode | Mission time (s) | Gap mean (cm) | Gap std (cm) | Closest to a wall (cm) |
|---|---|---|---|---|---|
| maze_a | P (T3R) | 94.5 ± 0.6 | 2.44 | 0.11 | 2.02 |
| maze_a | bang-bang (T4R) | 105.4 ± 0.4 | 2.20 | 0.58 | 0.61 |
| maze_b | P (T3R) | 119.5 ± 0.3 | 2.45 | 0.11 | 2.09 |
| maze_b | bang-bang (T4R) | 127.5 ± 0.6 | 2.18 | 0.58 | 0.57 |
| maze_c | P (T3R) | 130.1 ± 0.5 | 2.44 | 0.11 | 2.08 |
| maze_c | bang-bang (T4R) | 143.4 ± 2.6 | 2.06 | 0.65 | 0.64 |

- **Steadier gap:** P control (really PD: the compass heading error adds damping, see
  section 4.3) keeps the gap 5–6 times steadier than bang-bang (std 0.11 cm vs
  0.58–0.65 cm).
- **Further from the walls:** P control never comes closer than 2.0 cm to a wall, while
  bang-bang swings to 0.6 cm. Neither mode touched a wall.
- **Faster:** P control finishes 7–12 % sooner. Bang-bang zig-zags, which costs time: more
  corrections, and the robot is more often at an angle when it reaches a turn. Bang-bang
  also reacts more to noise (std of the mission time 2.6 s in maze_c).
- **H3 confirmed:** P control is steadier, safer and faster.

### 3.3 Partner failure (T6R, T8R)

Mission time in seconds, mean ± std of 5 seeds:

| Maze | T1R (alone, no radio) | T6R (partner never comes) | T8R (partner fails at 40 s) | T3R (partner works) |
|---|---|---|---|---|
| maze_a | 175.1 ± 0.2 | 205.0 ± 0.2 | 215.3 ± 0.4 | 94.5 ± 0.6 |
| maze_b | 229.8 ± 0.4 | 260.1 ± 0.3 | 270.3 ± 0.6 | 119.5 ± 0.3 |
| maze_c | 251.3 ± 0.7 | 281.0 ± 0.4 | 292.5 ± 0.3 (4/5) | 130.1 ± 0.5 |

- **T6R: the cost of cooperating is the timeout.** Robot 1 reaches B, waits for a "half
  done" message that never comes, gives up after the 30 s timeout and drives back to A.
  T6R takes T1R + 30 s on every maze, with the same distance, and every run succeeds.
- **T8R: a broken-down robot is also an obstacle.** At 40 s robot 2 stops and sends nothing
  more. Robot 1 waits 30 s at B, then drives robot 2's half too. This takes about 10–12 s
  longer than T6R: robot 1 has to get past robot 2, which stands still in a corridor (no
  collisions). Survivors that robot 2 reported before the failure still count, because
  robot 1 received them by radio.
- **The margin in the large maze is thin.** In maze_c, T8R finishes at 292–293 s, only 7–8 s
  before the limit, and one of five seeds missed it. A longer timeout, or a failure that
  leaves the partner in a worse place, would make more runs fail. This is the trade-off of
  the timeout value: long enough for a partner that is merely late (section 3.4), short
  enough for one that has failed.
- **H5 confirmed,** with the limit that the large maze has almost no time reserve.

### 3.4 Staggered start (T7R)

Chart: `staggered_start.png`. Robot 2 starts 6, 12, 18, 24 or 30 s after robot 1 (seeds 1–5;
each seed is one delay, so T7R is not averaged and has no bar in the bar charts). T3R is the
point at 0 s.

| Maze | 0 s (T3R) | 6 s | 12 s | 18 s | 24 s | 30 s |
|---|---|---|---|---|---|---|
| maze_a | 94.5 | 100.8 | 106.7 | 112.3 | 118.4 | 124.6 |
| maze_b | 119.5 | 126.0 | 132.4 | 137.3 | 143.0 | 149.5 |
| maze_c | 130.1 | 135.7 | 141.7 | 147.1 | 154.0 | 159.5 |

- **Mission time grows by the delay, one to one:** the late robot's half takes as long as
  before, and the mission ends when it arrives.
- **Robot 1 waits longer at B:** about the T3R wait plus the delay. When the wait reaches the
  30 s timeout (maze_a from 24 s, maze_b and maze_c at 30 s), robot 1 starts to drive back;
  a few seconds later robot 2's "half done" arrives and robot 1 stops where it is. So when
  the partner is only late, the timeout firing costs almost nothing.
- **Search time** grows with the delay in maze_a and maze_c, where robot 2's half holds the
  last survivor. In maze_b it stays at 92–93 s, because robot 1 finds the last one.

### 3.5 Localisation accuracy (T5)

Charts: `pose_error.png` (error over time), `trajectory_maze_*.png` (estimated vs true
path), `odometry_vs_displacement.png`, `odometry_vs_driven.png`.

- **Size of the error:**
  - Noise-free: mean odometry error 2.3–2.8 cm per setup and maze; largest error in any run
    5.1 cm.
  - With noise (T1R–T8R): mean 2.3–3.2 cm; largest 8.6 cm. At the other entrance, where the
    arrival check needs it, T3R has an error of 5.5 ± 1.6 cm.
  - The arrival check uses a radius of 30 cm and the next dead end is at least 60 cm away,
    so the margin is more than 3 times the worst error. The coloured-panel fallback planned
    in the specification was not needed.
- **Shape over a round trip:** the error grows on the way out (up to about 5 cm halfway) and
  shrinks on the way back, to under 0.5 cm at the start (T1).
  - The heading comes from the compass, so it doesn't drift. What remains is mainly a small,
    constant error in the distance per wheel turn.
  - A constant scale error makes the estimate a slightly stretched copy of the true path, so
    the position error is proportional to the **distance from the start**, not to the
    distance driven: it returns to near 0 after any closed route. Without extra noise it is
    about 2.4 cm per metre from the start (`odometry_vs_displacement.png`).
  - With radio the robots stop at the *other* entrance, near the largest distance from their
    start, so that is where the error is largest.
- **H4 partly confirmed:** the error grows, but with the distance from the start, not with
  the distance driven.
- **Survivor positions:** reported positions are on average 2.4 cm (noise-free) and 2.6 cm
  (with noise) from the true cylinder position.

### 3.6 Repeatability

- Without extra noise the seeds change almost nothing (mission time std below 0.1 s): the
  controller filters the e-puck model's own sensor noise (moving average of the IR readings,
  3-reading hazard confirmation, compass-based turns).
- With noise level 1 and start offsets the spread is real but small: 0.2–0.7 s (2.6 s for
  bang-bang on maze_c). A start offset is corrected as soon as the robot finds the wall.
- So the differences between results come from the mazes and the setups, not from chance.
- The same seed gives exactly the same numbers (section 2.4).

## 4. Experiments

Each experiment changes one setting and keeps everything else. The older experiments
(speed, setpoint, P gain, noise, survivor placement, start offset) change T3 and have T3 as
their reference point; the newer ones (gain sweeps, radio loss) change T3R, so they include
the noise and the start offsets, and T3R is their reference.

### 4.1 Cruise speed (V06–V16)

Charts: `speed_time.png`, `speed_gap_std.png`, `speed_clearance.png`.

| Speed (m/s) | 0.06 | 0.08 (T3) | 0.10 | 0.12 | 0.14 | 0.16 |
|---|---|---|---|---|---|---|
| Success (all mazes) | 6/6 | 15/15 | 6/6 | 6/6 | 0/6 | 0/6 |
| Mission time maze_c (s) | 156.4 | 129.2 | 112.7 | 102.9 | – | – |
| Gap std maze_c (cm) | 0.09 | 0.12 | 0.12 | 0.15 | 0.97 | 0.97 |
| Closest wall maze_c (cm) | 2.21 | 2.13 | 2.07 | 1.96 | 2.02 | 2.02 |

- **Faster works up to 0.12 m/s:** mission time drops by 20–23 % from 0.08 to 0.12 m/s.
  The wall gap gets less steady and the robot comes closer to the walls, but stays
  more than 1.9 cm away.
- **Above 0.129 m/s it can't steer:** the e-puck's wheels turn at most 6.28 rad/s,
  which is 0.129 m/s. At 0.14 m/s both wheels are already at that limit, so steering
  can't speed one wheel up, and 0.14 and 0.16 give exactly the same runs. The robots
  lose the wall, coverage drops to 62–87 % and no run finishes. There are no
  collisions: the front IR still stops them.
- **Conclusion:** 0.08 m/s leaves a large margin. 0.12 m/s would be faster with the
  same reliability, but bang-bang (T4) was only tested at 0.08.

### 4.2 Wall setpoint and P gain (W095, W125, G05, G20; maze_a and maze_c)

Charts: `setpoint_gap.png`, `gain_gap_std.png`.

- **The setpoint sets the gap:** a right IR target of 95 / 110 / 125 gives a mean gap of
  2.8 / 2.45 / 2.2 cm. Both ends make the gap less steady (std 0.17–0.21 cm instead of
  0.10–0.12), and 125 brings the robot to 1.8 cm from a wall. Mission time doesn't change
  (within 0.1 s), so 110 is a good choice.
- **The P gain hardly matters between half and double:** the gap std changes by at most
  0.02 cm. The full sweep below (0× to 8×) and the damping sweep show why.

### 4.3 Controller gains: P gain and damping (K000–K800, H000–H200; maze_b and maze_c, with noise)

Charts: `gain_sweep_p.png` (P gain), `gain_sweep_damping.png` (damping gain). One gain is changed at a time (the other stays at 1×), on T3R
(noise level 1 + start offsets). Each value has 2–3 seeds; the values at the pass/fail
boundary (damping 0× and 0.1×) and T3R have 5. Gap std in cm (maze_b / maze_c) and runs
that succeeded:

| Factor | 0× | 0.1× | 0.25× | 0.5× | 1× (T3R) | 2× | 4× | 8× |
|---|---|---|---|---|---|---|---|---|
| P gain: success | 5/5 | – | 5/5 | 5/5 | 10/10 | 5/5 | 5/5 | 5/5 |
| P gain: gap std | 0.19 / 0.20 | – | 0.12 / 0.15 | 0.11 / 0.11 | 0.11 / 0.11 | 0.11 / 0.12 | 0.13 / 0.14 | 0.19 / 0.24 |
| Damping: success | **0/10** | 10/10 | 4/4 | 5/5 | 10/10 | 5/5 | – | – |
| Damping: gap std | 0.60 / 0.68 | 0.36 / 0.45 | 0.31 / 0.34 | 0.16 / 0.18 | 0.11 / 0.11 | 0.16 / 0.17 | – | – |

- **Without damping the wall following fails, every time:** with the compass heading gain
  at 0, all 10 runs (5 per maze) fail; the robots lose the wall and cover only 81 %
  (maze_b) and 65 % (maze_c) of the maze.
- **A little damping is enough:** already at 0.1× every one of 10 runs succeeds. The
  boundary lies between 0× and 0.1×, and it doesn't depend on the seed or the maze. Less
  damping makes the gap less steady (std 0.36–0.45 cm at 0.1× instead of 0.11), but the
  mission still succeeds in about the same time (119–135 s).
- **Without the P term it still works:** with the P gain at 0, all 5 runs succeed; the
  gap is only less steady (std 0.19–0.20 instead of 0.11 cm) and the robot comes to
  1.7–1.8 cm from a wall instead of 2.1 cm.
- **So the compass damping does most of the work and the P term trims the gap.** The
  heading term keeps the robot parallel to the wall; the IR error then only has to
  correct a slow drift. Large P gains start to oscillate (8×: std 0.19–0.24 cm, 1.8 cm
  from a wall) but never fail up to 8×. The default (1×) is in the flat optimum (0.5×–2× give
  the same std within 0.01 cm). No collisions in any run.
- The two mazes agree on every value; maze_c (longer, more turns) has slightly larger
  spreads.

### 4.4 Sensor noise (N1–N4)

Extra noise is added in the controller (`sensing.py`), because the E-puck PROTO has no
encoder noise and doesn't expose its IR noise. Each level roughly doubles the last
(`NOISE_LEVELS` in `run_experiments.py`): random encoder error per step, a systematic
right-wheel scale error (0.5–4 %), random and systematic compass error, and relative IR
noise (2–20 %). Charts: `noise_success.png`, `noise_final_error.png`,
`odometry_vs_displacement.png`, `odometry_vs_driven.png`.

| Level | 0 (T3) | 1 | 2 | 3 | 4 |
|---|---|---|---|---|---|
| Success (of 15) | 15 | 15 | 15 | 13 | 0 |
| Mission time maze_c (s) | 129.2 | 129.9 | 133.1 | 172.2 | – |
| Gap std (cm) | 0.11 | 0.11 | 0.14 | 0.23 | 0.77 |
| Collisions (all runs) | 0 | 0 | 0 | 0 | 6 |

- **Robust up to level 2** (encoder noise 0.005 rad per step, wheel scale 1 %, compass
  noise 0.02 rad and bias 0.01 rad, IR noise 5 %): every run succeeds and takes at most
  4 % longer.
- **Level 3 slows the robots down** (+27 to +33 % mission time, counting only the runs
  that finished) because the noisy readings trigger extra corrections and turns. One run
  in maze_b and one in maze_c time out. In two successful runs a robot turned back just
  before a hazard tile without the floor sensors confirming it, so that hazard was never
  reported (it was not entered either).
- **Level 4 breaks the wall following:** IR noise of 20 % and compass noise of 0.1 rad
  make the robot lose the wall and touch it. No run finishes.
- **Odometry is not what breaks:** the final odometry error stays at 3–10 cm at every
  level, far below the 30 cm arrival radius. The weak point is the IR and compass noise
  in the wall follower, not the position estimate.
- **The dip at level 4 in `noise_final_error.png` is not better odometry:** those runs fail
  early, close to their start, and the error grows with the distance from the start.
- **Error vs distance:** without extra noise, and up to level 2, the error grows on a
  straight line with the distance from the start (`odometry_vs_displacement.png`).
  Against the distance driven (`odometry_vs_driven.png`) it zig-zags: it shrinks each
  time the robot drives back towards the start, e.g. out of a dead end. At level 3 the line is steeper, because
  the systematic errors (wheel scale, compass bias) are larger.

### 4.5 Radio message loss (L25, L50, L90; with noise)

Charts: `radio_loss_time.png`, `radio_loss_shared.png`. Each message from the partner is dropped on arrival with the
given probability (`RADIO_DROP_RATE`, own random generator seeded per run and robot), on
T3R, 3 mazes × 3 seeds. The message format is unchanged.

| Dropped | 0 % (T3R) | 25 % | 50 % | 90 % |
|---|---|---|---|---|
| Success (team, of 9) | 9 | 9 | 9 | 9 |
| Mission time maze_b (s) | 119.5 | 120.2 | 120.9 | 128.7 |
| Wait timeout fired | 0 | 0 | 0 | 0 |
| Survivors known by both robots | 100 % | 80–100 % | 53–67 % | 33–42 % |

- **The "half done" stop rule is robust to loss:** the status message, which carries the
  flag, is repeated every second (`STATUS_PERIOD_S`), so even at 90 % loss it arrives
  within a few seconds. The 30 s wait timeout never fired, and mission time grows by at
  most 8 % (maze_b at 90 %).
- **Survivor sharing is not:** a survivor message (like a hazard message) is sent only once. A lost one is never
  repeated, so at 90 % loss both robots know only a third of the survivors. The team
  still reports every survivor (each robot reports its own), so the mission succeeds by
  the team definition, but a robot can't rely on its partner's list.
- **For the report:** name this as a weakness. A fix would be to repeat the known
  survivors in the status message; that changes the message content (SPEC §8 contract),
  so it is future work unless the team decides otherwise.

### 4.6 Survivor placement and start pose (SV, SO)

The seeds alone change only the sensor noise, so for these two setups the supervisor
changes the scenario once at t = 0, at random from the seed (5 seeds per maze):

- **SV:** every survivor moves sideways inside its dead end, to 4.5–15 cm from the
  right wall (4.5 cm is the hugging lane where the generator puts it, 15 cm is the
  corridor centre). Every dead end already holds a survivor, so survivors can't move to
  other dead ends. The true positions go to `results/survivors_true_<run_id>.csv`.
- **SO:** each robot starts shifted by up to 3 cm in x and y and turned by up to
  0.1 rad (6°). The robots still assume their nominal start pose.

| Setup | Success | Survivors found | Notes |
|---|---|---|---|
| SO | 15/15 | all | mission time as T3 (±0.2 s) |
| SV | 3/15 | 1–5 of 3–5 | 12 runs time out or miss survivors; 2 collisions |

- **A start offset costs nothing:** the follower finds the wall anyway. The odometry
  starts with exactly the offset (checked: 3.18 cm offset, 3.18 cm error at the first
  log row) and ends at 4.5–5.1 cm, as in T3. The arrival radius of 30 cm covers it easily.
- **Survivors away from the wall break the design:** the detection only works when the
  survivor stands in the robot's lane, so the robot drives straight at it and its front
  IR stops it about 2 cm away (SPEC §4). Further out, two things go wrong:
  - the robot passes it at more than 15 cm or outside the camera's view, and it is
    never reported;
  - a cylinder near the corridor centre is a free-standing obstacle, which the
    right-hand rule doesn't expect. In maze_a seed 1 robot 2 turns back at the cylinder
    in a dead end and then shuttles between that dead end and a hazard; it never gets
    closer than 0.9 m to entrance A. Robot 1 waits 30 s at B, drives on and also fails
    to finish before 300 s.
- **For the report:** the high success rate of T1–T8 depends on survivors lying against
  a wall in the hugging lane. Real victims would not, so this is the main limitation.
  Fixes would be a wider camera search (turn towards a red blob) and treating a red
  obstacle as "survivor", not "wall".

### 4.7 Rescue map (analysis only)

`analysis/rescue_map.py` turns the survivor reports into what rescuers would need:
a floor plan with the reported survivors and the shortest walkable route to each one
from the nearer entrance (`rescue_map_maze_*.png`, from the T3 seed 1 run). The route
is a breadth-first search over the layout grid with walls and hazards blocked. The
robots themselves build no map. Every reported position lands in the right cell (the
survivor position error is about 2.4 cm), so every route ends at the true survivor.

## 5. Observations made during development

- **Survivor in shadow:**
  - The first camera rule (red ≥ 120 and 60 above green and blue) missed a survivor
    that was seen from its shadowed side. The pixels read (B, G, R) = (14, 11, 71):
    clearly red, but dark.
  - A ratio rule (red ≥ 2 × green and ≥ 2 × blue, red ≥ 50) finds it. Walls
    (74, 63, 60) and the wooden floor stay well below the ratio.
- **Dead-end turnaround threshold:** in a 30 cm dead end the robot drives about 18 cm
  between its two left turns. "Half a cell" (15 cm) would never fire, so the threshold
  is 25 cm. Real corners are at least 60 cm apart.
- **Motion test (design choice):** the wall follower was tested in 30 cm and 12.5 cm
  corridors before the mazes were built. 42/42 runs passed at both widths in both modes
  (P and bang-bang), but only 30 cm lets two robots pass each other, so the mazes use
  30 cm. Full results in PR #5; the test code was removed later and can be restored with
  `git checkout motion-tests-final`.

## 6. Summary

| Question | Result |
|---|---|
| Does the design work? | Yes: 104 of 105 realistic runs and all 105 noise-free runs succeed, with no collisions and no hazard entries; every successful run reports every hazard |
| H1: second robot, no radio | Search and coverage 41–61 % faster; mission time unchanged; distance doubled |
| H2: radio "half done" rule | Mission time −46 to −48 %, total distance −49 % |
| H3: P vs bang-bang | P gap 5–6× steadier (std 0.11 vs 0.58–0.65 cm), 7–12 % faster, never closer than 2.0 cm to a wall |
| H4: odometry error | 2–3 cm on average, at most 8.6 cm; grows with the distance from the start, not with the distance driven |
| H5: partner failure | The 30 s timeout lets robot 1 finish alone (T6R 15/15, T8R 14/15) |
| Speed | Works up to 0.12 m/s (20–23 % faster than the default); fails above the wheel limit of 0.129 m/s |
| Controller gains | Compass damping is essential (0×: 0/10, 0.1×: 10/10); the P gain never breaks the following (0×–8×) |
| Sensor noise | Robust up to level 2; level 3 slower, level 4 breaks the wall following |
| Radio loss | The stop rule works even at 90 % loss; survivor sharing degrades (33–42 % known by both) |

**Limitations to state in the report:**

1. **Survivors must lie in the robot's lane.** With survivors moved away from the wall (SV),
   12 of 15 runs fail. Real victims would not lie against a wall, so this is the main
   limitation. Fixes: turn towards a red blob seen off-lane, and treat a red obstacle as a
   survivor, not as a wall.
2. **Survivor messages are sent only once.** Under radio loss the robots' shared survivor
   lists become incomplete. Fix: repeat the known survivors in the periodic status message
   (a change of the message format).
3. **The large maze has little time reserve** when the partner fails (T8R maze_c: 7–8 s, one
   of five runs failed).
4. **Everything was tested in simulation only,** with the noise we added; real e-pucks would
   add wheel slip, lighting changes and radio effects that were not modelled.

## 7. How to reproduce

```bash
# noise-free verification T1-T8 (about 15 min with the default 6 parallel Webots)
uv run python scripts/run_experiments.py --seeds 5
# main dataset: realistic verification T1R-T8R
uv run python scripts/run_experiments.py --setups T1R T2R T3R T4R T6R T7R T8R --seeds 5
# experiments on T3
uv run python scripts/run_experiments.py --setups V06 V10 V12 V14 V16 --seeds 2
uv run python scripts/run_experiments.py --setups W095 W125 G05 G20 --layouts maze_a maze_c --seeds 2
uv run python scripts/run_experiments.py --setups N1 N2 N3 N4 --seeds 5
uv run python scripts/run_experiments.py --setups SV SO --seeds 5
# experiments on T3R: gain sweeps (more seeds at the damping boundary) and radio loss
uv run python scripts/run_experiments.py --layouts maze_b --setups K000 K025 K050 K200 K400 K800 H050 H200 --seeds 3
uv run python scripts/run_experiments.py --layouts maze_b --setups H025 --seeds 2
uv run python scripts/run_experiments.py --layouts maze_c --setups K000 K025 K050 K200 K400 K800 H025 H050 H200 --seeds 2
uv run python scripts/run_experiments.py --layouts maze_b maze_c --setups H000 H010 --seeds 5
uv run python scripts/run_experiments.py --setups L25 L50 L90 --seeds 3
# analysis and charts
uv run python analysis/experiments.py                # results/summary.csv, summary_by_setup.csv
uv run python analysis/plots.py                      # results/charts/*.png
uv run python analysis/rescue_map.py                 # results/charts/rescue_map_*.png
```
