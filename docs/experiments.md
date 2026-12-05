# Experiments: draft for the report chapter "Experimental testing"

All numbers come from `results/summary.csv` and `results/summary_by_setup.csv`, which are
produced by the commands at the end of this file. The charts are in `results/charts/`.
**Headless Webots runs (R2025a, fast mode, sensor noise on).** All three mazes were also
run once in the Webots window and behaved the same.

## Setup

- **Mazes:** `maze_a` (simple, 3 survivors, 2 hazards), `maze_b` (medium, 4 survivors,
  2 hazards) and `maze_c` (complex, 5 survivors, 3 hazards). All have 30 cm corridors,
  no loops and two entrances, A and B.
- **Robots:** e-puck with 8 IR sensors, camera, wheel encoders, compass, 3 floor
  sensors and radio. Both robots follow the right wall: robot 1 from A, robot 2 from B.
- **Setups:**

  | ID | Robots | Radio | Wall following | Question |
  |---|---|---|---|---|
  | T1 | 1 | off | P (PD) | Baseline: one robot drives the full round trip |
  | T2 | 2 | off | P (PD) | What does a second robot give without cooperation? |
  | T3 | 2 | on | P (PD) | What does the radio "half done" rule give? |
  | T4 | 2 | on | bang-bang | P vs bang-bang (compare with T3) |
  | T5 | (all runs) | | | Odometry estimate vs true position |
  | T6 | 1 | on | P (PD) | Partner failure: what does the radio rule cost if robot 2 never comes? |
  | T7 | 2 | on | P (PD) | Staggered start: robot 2 starts late, 6 s × run number (6–30 s) |
  | T8 | 2 | on | P (PD) | Partner fails mid-mission: robot 2 stops and goes silent at 40 s |

- **Runs:** 5 seeds per setup and maze, so 105 runs in total. **Every run succeeded:**
  every survivor was reported, every corridor cell was visited, every robot finished
  before the 300 s limit, and there were no collisions and no hazard entries.
- **Mission time counts only runs that finished.** A run that stops at the 300 s limit
  gets no mission time, so failures don't pull the means up.
- **Measured from the logs:**
  - Mission time: when the last robot reaches DONE.
  - Time until every survivor is reported by either robot.
  - Time until every corridor cell has been visited by either robot.
  - Total true distance driven.
  - Right-wall gap while hugging the wall.
  - Odometry error.

  The true positions come from the supervisor, and only the analysis uses them.
- **Definitions to state next to the tables:**
  - A run *succeeds* when every robot is DONE before 300 s, every survivor is
    reported and every corridor cell is visited. (The runner's PASS/FAIL line checks
    only the first two; the coverage comes from the true log in the analysis.)
    Collisions and hazard entries are counted separately and don't make a run fail
    (SPEC: entering a hazard is a mistake, not a failure). All 105 runs had none.
  - `survivors_found` in a scout log counts the survivors a robot *knows*: the ones it
    saw plus the ones it received by radio. The `source` column of
    `survivors_*.csv` tells them apart.

## Verification of the design

Setups T1–T8 check that the design works and compare its parts (summary column
`kind` = `verification`).

### Mission time, survivors and coverage (T1, T2, T3)

Mean of 5 runs, in seconds. The standard deviations are below 0.1 s, so they are not shown.

| Maze | Setup | Mission time | All survivors reported | Full coverage | Total distance (m) |
|---|---|---|---|---|---|
| maze_a | T1 | 173.7 | 150.1 | 148.8 | 9.29 |
| maze_a | T2 | 173.8 | 70.4 | 69.1 | 18.57 |
| maze_a | T3 | 94.1 | 70.4 | 69.1 | 9.47 |
| maze_b | T1 | 228.2 | 156.6 | 201.7 | 12.24 |
| maze_b | T2 | 228.2 | 92.2 | 92.4 | 24.48 |
| maze_b | T3 | 118.9 | 92.2 | 92.4 | 12.43 |
| maze_c | T1 | 249.3 | 196.9 | 211.4 | 12.85 |
| maze_c | T2 | 249.4 | 76.8 | 91.3 | 25.71 |
| maze_c | T3 | 129.2 | 76.8 | 91.3 | 13.04 |

Charts: `mission_time.png`, `time_all_survivors.png`, `time_full_coverage.png`, `distance.png`.

- **T1 vs T2 (a second robot, no radio).**
  - Mission time stays the same: without radio a robot can't know that its partner
    covered the other half, so each robot still drives the full round trip.
  - The second robot halves the time until all survivors are found (−41 % to −61 %)
    and until the maze is covered (−54 % to −57 %). The two robots search the two
    halves at the same time.
  - The total distance doubles: both robots drive everything.
- **T2 vs T3 (radio "half done" rule).**
  - Mission time drops by 46–48 % and total distance by 49 %. Each robot stops at the
    other entrance as soon as the partner reports that its half is done.
  - Time to find all survivors doesn't change: the radio doesn't make the search
    faster, it ends the mission as soon as the search is complete.
  - The robot that arrives first waits at most 9 s for its partner (maze_a: robot 1
    arrives at 86 s and robot 2 at 94 s).
- **Hypotheses (SPEC §11):** both confirmed. A second robot cuts the search time but
  not the mission time without radio. The radio rule cuts the mission time and the
  distance.

### P vs bang-bang wall following (T3 vs T4)

| Maze | Mode | Mission time (s) | Gap mean (cm) | Gap std (cm) | Closest to a wall (cm) |
|---|---|---|---|---|---|
| maze_a | P (T3) | 94.1 | 2.44 | 0.11 | 2.14 |
| maze_a | bang-bang (T4) | 104.8 | 2.25 | 0.53 | 0.74 |
| maze_b | P (T3) | 118.9 | 2.45 | 0.10 | 2.13 |
| maze_b | bang-bang (T4) | 126.3 | 2.21 | 0.53 | 0.73 |
| maze_c | P (T3) | 129.2 | 2.44 | 0.12 | 2.13 |
| maze_c | bang-bang (T4) | 140.3 | 2.13 | 0.62 | 0.69 |

Chart: `wall_gap.png`.

- **Steadier gap:** P control (really PD: the compass heading error adds damping) keeps
  the gap 5 times steadier than bang-bang (std 0.11 cm vs 0.53–0.62 cm).
- **Never close to a wall:** P control never comes closer than 2.1 cm to a wall, while
  bang-bang swings to 0.7 cm. Neither mode touched a wall.
- **Faster:** P control finishes 6–12 % sooner. Bang-bang zig-zags, which costs time:
  more corrections, and the robot is more often at an angle when it reaches a turn.
- **Hypothesis confirmed:** P control is steadier and faster.

### Partner failure (T6)

Robot 1 alone, radio on: it reaches B, waits for a "half done" message that never
comes, gives up after the 30 s timeout and drives back to A.

| Maze | T1 (no radio) | T6 (radio, partner failed) | T3 (radio, partner works) |
|---|---|---|---|
| maze_a | 173.7 | 203.7 | 94.1 |
| maze_b | 228.2 | 258.3 | 118.9 |
| maze_c | 249.3 | 279.4 | 129.2 |

- **The cost of cooperating is exactly the timeout:** T6 = T1 + 30 s on every maze,
  with the same distance. The mission still succeeds, so the fallback works.
- **The margin is small in the large maze:** maze_c finishes at 279 s, 21 s before
  the 300 s limit. A longer timeout or more survivor stops would make it fail. This
  is the trade-off of the timeout value: long enough for a partner that is late
  (see T7), short enough for a partner that has failed.

### Partner fails during the mission (T8)

As T3, but at 40 s robot 2 breaks down: it stops its wheels and sends nothing more
(it keeps logging, so its state stays frozen). Only robot 1 has to finish. Mission
time in seconds (robot 1's finish), seed 1; the other seeds differ by at most 0.2 s:

| Maze | T6 (partner never started) | T8 (partner fails at 40 s) |
|---|---|---|
| maze_a | 203.7 | 214.2 |
| maze_b | 258.2 | 268.5 |
| maze_c | 279.5 | 290.8 |

- **All 15 runs succeed:** robot 1 waits 30 s at B, gives up and drives robot 2's half
  as well, so every survivor is still found and every cell is visited.
- **A broken-down robot is an obstacle:** T8 takes about 10.5 s longer than T6 on every
  maze, and robot 1 drives about 0.2 m further (maze_a: 9.74 m vs 9.53 m). The extra
  comes from getting past robot 2, which stands still in a corridor. There were no
  collisions.
- **Survivors already shared still count:** in maze_c robot 2 reported one survivor
  (at 14.6 s) before it failed; robot 1 knew it from the radio.
- **The margin gets thin:** maze_c finishes at 291 s, only 9 s before the 300 s limit.
  A failure that leaves the partner in a worse place, or a longer timeout, could make
  the large maze time out.

### Staggered start (T7)

Chart: `staggered_start.png`. Robot 2 starts 6, 12, 18, 24 or 30 s after robot 1
(runs 1–5); T3 is the point at 0 s.

**Design.** In T7 the run number (the runner's `--seeds` value) sets the delay:
delay = 6 s × run number (`start_delay_s()` in `scripts/run_experiments.py`). The run
number is also the random seed, but the seed only changes the sensor noise, which moves
the mission time by less than 0.1 s (T1–T4, T6). So each delay is run once: repeating
it with other seeds would give the same number again. Because the five runs are five
different settings, T7 is not averaged: `summary_by_setup.csv` has one row per delay,
and T7 has no bar in the bar charts (a mean with an error bar would mix a delay we
chose with run-to-run spread). `staggered_start.png` shows it against the delay.

| Maze | 0 s (T3) | 6 s | 12 s | 18 s | 24 s | 30 s |
|---|---|---|---|---|---|---|
| maze_a | 94.1 | 100.2 | 106.0 | 112.0 | 118.0 | 124.0 |
| maze_b | 118.9 | 124.9 | 130.8 | 136.8 | 142.9 | 148.9 |
| maze_c | 129.2 | 135.2 | 141.2 | 147.1 | 153.1 | 159.2 |

- **Mission time grows by the delay, one to one:** the late robot's half takes as long
  as before, and the mission ends when it arrives.
- **Robot 1 waits longer at B:** about 8 s + the delay in maze_a. When the wait
  reaches the 30 s timeout, robot 1 gives up and starts to drive back. A few seconds
  later robot 2's "half done" arrives and robot 1 stops where it is (maze_a, 30 s:
  timeout at 116 s, DONE at 124 s). This happens at 24 s and 30 s in maze_a and only
  at 30 s in maze_b and maze_c, where the first robot's wait without delay is shorter
  (3 s and 2.6 s instead of 8 s). It drove only about 0.15–0.6 m more, so the timeout
  firing early costs almost nothing when the partner is merely late.
- **Search time:** time until all survivors are found grows with the delay in maze_a
  and maze_c, where robot 2's half holds the last survivor. In maze_b it stays at 92 s,
  because robot 1 finds the last one.

### Localisation accuracy (T5)

Chart: `pose_error.png` (error over time) and `trajectory_maze_*.png` (estimated vs true path).

- **Size of the error:**
  - Mean odometry error over the 90 runs of T1–T7: 2.1–2.9 cm. Largest error in any run: 5.1 cm.
  - The arrival check uses a radius of 30 cm and the next dead end is ≥ 60 cm away, so
    the margin is about 6 times the worst error. The coloured-panel fallback (SPEC §6)
    is not needed.
- **Shape over a round trip:** the error grows on the way out (up to about 5 cm halfway)
  and shrinks on the way back, to under 0.5 cm at the start (T1).
  - The heading comes from the compass, so it doesn't drift. What is left is mainly a
    small, constant error in the distance per wheel turn.
  - A constant scale error makes the estimate a slightly stretched copy of the true
    path, so the position error is proportional to the **distance from the start**,
    not to the distance driven: it is back near 0 after *any* closed route.
    `odometry_vs_displacement.png` shows this: without extra noise the error is about
    2.4 cm per metre from the start, on a straight line.
  - With radio the robots stop at the *other* entrance, close to the largest distance
    from their start, so that is where the error is largest (4.5–4.7 cm in T3) and
    where the 30 cm arrival radius matters.
- **Survivor positions:** reported positions are on average 2.4 cm from the true
  cylinder position.

### Repeatability

- All 5 seeds give practically the same result: standard deviation of the mission time
  ≤ 0.07 s, and of the hugging gap ≤ 0.01 cm.
- The seed only changes the sensor noise, and the controller filters it out (moving
  average of the IR readings, 3-reading hazard confirmation, compass-based turns).
- So the variation between runs comes from the mazes and the setups, not from chance.
- A limitation to state in the report: survivor positions and start poses were not
  varied in T1–T8. T6 and T7 add variation of a different kind (a failed partner and a
  late start); in T7 the five runs differ on purpose, one start delay each. The
  experiments SV and SO vary the survivor placement and the start pose (below).

## Experiments

Each experiment changes one setting of T3 (two robots, radio) and keeps everything
else. A failure here is a result, not a bug (summary column `kind` = `experiment`).
Settings equal to T3 are not run again; T3 is the reference point in every chart.
Without extra noise the runs are deterministic, so the sweeps use 2 seeds. The noise
test uses 5, because there the seed changes the noise.

**Seeds in the sweeps (note for the report).** Sweeps use 2 seeds: in the realistic
repeats T1R–T8R (noise level 1 + start offsets) the spread between seeds was 0.2–0.7 s
(2.6 s for bang-bang on maze_c), far smaller than the effects the sweeps measure. Near a
pass/fail boundary we use 3–5 seeds, because there the outcome itself can change with
the seed (T8R maze_c: 1 of 5 runs missed the 300 s limit). No reported result rests on a
single run: a new sweep starts with 1 seed only to find where the behaviour changes, and
the values around that point are then run with more seeds.

### Cruise speed (V06–V16)

Charts: `speed_time.png`, `speed_gap_std.png`, `speed_clearance.png`.

| Speed (m/s) | 0.06 | 0.08 (T3) | 0.10 | 0.12 | 0.14 | 0.16 |
|---|---|---|---|---|---|---|
| Success (all mazes) | 6/6 | 15/15 | 6/6 | 6/6 | 0/6 | 0/6 |
| Mission time maze_c (s) | 156.4 | 129.2 | 112.7 | 102.9 | – | – |
| Gap std maze_c (cm) | 0.10 | 0.12 | 0.11 | 0.15 | 0.97 | 0.97 |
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

### Wall setpoint and P gain (W095, W125, G05, G20; maze_a and maze_c)

Charts: `setpoint_gap.png`, `gain_gap_std.png`.

- **The setpoint sets the gap:** a right IR target of 95 / 110 / 125 gives a mean gap of
  2.7 / 2.4 / 2.2 cm. Both ends make the gap less steady (std about 0.2 cm instead of
  0.11), and 125 brings the robot to 1.8 cm from a wall. Mission time doesn't change
  (within 0.1 s), so 110 is a good choice.
- **The P gain hardly matters in this range:** half or double the gain changes the gap
  std by at most 0.02 cm. The compass damping term (the "D" part) does most of the work.

### Sensor noise (N1–N4)

Extra noise is added in the controller (`sensing.py`), because the E-puck PROTO has no
encoder noise and doesn't expose its IR noise. Each level roughly doubles the last
(`NOISE_LEVELS` in `run_experiments.py`): random encoder error per step, a systematic
right-wheel scale error (0.5–4 %), random and systematic compass error, and relative IR
noise (2–20 %). Charts: `noise_success.png`, `noise_final_error.png`,
`odometry_vs_displacement.png`, `odometry_vs_driven.png`.

| Level | 0 (T3) | 1 | 2 | 3 | 4 |
|---|---|---|---|---|---|
| Success (of 15) | 15 | 15 | 15 | 13 | 0 |
| Mission time maze_c (s) | 129.2 | 129.9 | 133.1 | 166.0 | – |
| Gap std (cm) | 0.11 | 0.11 | 0.14 | 0.23 | 0.71 |
| Collisions (all runs) | 0 | 0 | 0 | 0 | 16 |

- **Robust up to level 2** (encoder noise 0.005 rad per step, wheel scale 1 %, compass
  noise 0.02 rad and bias 0.01 rad, IR noise 5 %): every run succeeds and takes at most
  4 % longer.
- **Level 3 slows the robots down** (+24 to +34 % mission time, counting only the runs
  that finished) because the noisy readings trigger extra corrections and turns. 2 of
  5 runs in maze_b time out.
- **Level 4 breaks the wall following:** IR noise of 20 % and compass noise of 0.1 rad
  make the robot lose the wall and touch it. No run finishes.
- **Odometry is not what breaks:** the final odometry error stays at 4–8 cm at every
  level, far below the 30 cm arrival radius. The weak point is the IR and compass noise
  in the wall follower, not the position estimate.
- **Error vs distance:** without extra noise, and up to level 2, the error grows on a
  straight line with the distance from the start (`odometry_vs_displacement.png`).
  Against the distance driven (`odometry_vs_driven.png`) it zig-zags: it shrinks each
  time the robot drives back towards the start, e.g. out of a dead end. At level 3 the line is steeper, because
  the systematic errors (wheel scale, compass bias) are larger.

### Survivor placement and start pose (SV, SO)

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

### Rescue map (analysis only)

`analysis/rescue_map.py` turns the survivor reports into what rescuers would need:
a floor plan with the reported survivors and the shortest walkable route to each one
from the nearer entrance (`rescue_map_maze_*.png`, from the T3 seed 1 run). The route
is a breadth-first search over the layout grid with walls and hazards blocked. The
robots themselves build no map. Every reported position lands in the right cell (the
survivor position error is about 2.4 cm), so every route ends at the true survivor.

## Observations made while testing (worth a paragraph in the report)

- **Survivor in shadow:**
  - The first camera rule (red ≥ 120 and 60 above green and blue) missed a survivor
    that was seen from its shadowed side. The pixels read (B, G, R) = (14, 11, 71):
    clearly red, but dark.
  - A ratio rule (red ≥ 2 × green and ≥ 2 × blue, red ≥ 50) finds it. Walls
    (74, 63, 60) and the wooden floor stay well below the ratio.
- **Dead-end turnaround threshold:** in a 30 cm dead end the robot drives about 18 cm
  between its two left turns. "Half a cell" (15 cm) would never fire, so the threshold
  is 25 cm. Real corners are at least 60 cm apart.

## How to reproduce

```bash
uv run python scripts/run_experiments.py --seeds 5   # 105 runs, about 30 min with 3 parallel Webots
uv run python analysis/experiments.py                # results/summary.csv, summary_by_setup.csv
uv run python analysis/plots.py                      # results/charts/*.png
uv run python analysis/rescue_map.py                 # results/charts/rescue_map_*.png
# experiments (about 25 min):
uv run python scripts/run_experiments.py --setups N1 N2 N3 N4 --seeds 5
uv run python scripts/run_experiments.py --setups V06 V10 V12 V14 V16 --seeds 2
uv run python scripts/run_experiments.py --setups W095 W125 G05 G20 --layouts maze_a maze_c --seeds 2
uv run python scripts/run_experiments.py --setups SV SO --seeds 5
# extended experiments on the realistic setups (noise level 1 + start offsets, about 20 min with 6 workers, the default):
uv run python scripts/run_experiments.py --setups T1R T2R T3R T4R T6R T7R T8R --seeds 5
uv run python scripts/run_experiments.py --layouts maze_b --setups K000 K025 K050 K200 K400 K800 H000 H050 H200 --seeds 3
uv run python scripts/run_experiments.py --setups L25 L50 L90 --seeds 3
```
