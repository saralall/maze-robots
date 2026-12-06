# Experimental testing

Two small robots search a damaged building (a maze) for survivors, avoid dangerous floor
areas and leave through the other entrance. This chapter tests the design with five
experiments:

1. Does teamwork help?
2. Does smooth steering beat simple steering?
3. What if one robot breaks down?
4. Does the robot know where it is?
5. Where does it fail?

## 1. Method

### 1.1 Mazes and robots

All tests run in the Webots robot simulator, without a window and faster than real
time. We built three mazes for this project. Every corridor is 30 cm wide, there are no
loops, and each maze has two entrances, A and B.

**Table 1.** The three mazes.

| Maze | Size | Survivors | Hazards | Character |
|---|---|---|---|---|
| maze_a | small | 3 | 2 | simple |
| maze_b | medium | 4 | 2 | longer corridors |
| maze_c | large | 5 | 3 | most turns and dead ends |

A survivor is a red cylinder. A hazard is a black floor tile the robot must not drive
onto. The robots are e-pucks, a small two-wheeled teaching robot. They use these sensors:

- **8 infrared distance sensors** measure how far the walls are.
- **The camera** finds survivors by their red colour.
- **Wheel encoders** count how far each wheel has turned.
- **The compass** gives the direction the robot faces.
- **3 floor sensors** see the dark hazard tiles.
- **The radio** lets the two robots exchange messages.

Both robots follow the right-hand wall: robot 1 starts at entrance A, robot 2 at
entrance B. In a maze without loops, keeping a hand on one wall visits every corridor and
leads back to the start. Halfway round, robot 1 passes entrance B, so each robot only has
to search its half if the partner does the other half. This is the "half done" rule: with
radio, a robot stops at the other entrance as soon as its partner reports that its half
is done. If no report comes, it waits 30 s and then drives on alone.

### 1.2 Test setups and runs

Real sensors are never perfect. So in every run we add some random error to the encoders,
the compass and the distance sensors, and we place each robot up to 3 cm and 6° away from
its planned start. We call these **realistic runs**. The amount of noise is small but
real: it makes every run a little different, like repeating a test with a real robot.

Each setup runs on all 3 mazes with 5 different random seeds (a seed fixes the random
errors, so the same seed gives exactly the same run): **15 runs per setup, 90 runs in
total.** Every run has a limit of 300 s of simulated time.

**Table 2.** The setups.

| Setup | Robots | Radio | Steering | Used in |
|---|---|---|---|---|
| One robot | 1 | off | smooth | Experiments 1, 4 |
| Two robots, no radio | 2 | off | smooth | Experiment 1 |
| Two robots with radio | 2 | on | smooth | Experiments 1, 2, 3, 4 |
| Simple steering | 2 | on | simple | Experiment 2 |
| Partner breakdown | 2 (robot 2 stops at 40 s) | on | smooth | Experiment 3 |
| Survivors off the wall | 2 | on | smooth | Experiment 5 |

The setup "Survivors off the wall" ran without the added sensor noise and start offsets,
so under easier conditions than the realistic runs it is compared with ("Two robots with
radio"); its failures are therefore not caused by noise.

### 1.3 Metrics

The robots never see their true position. The simulator logs it separately, and only the
analysis uses it to judge the runs.

**Table 3.** What we measure.

| Metric | Meaning |
|---|---|
| Mission time | When the last robot that must finish has stopped at its exit |
| Time to all survivors | When the last survivor is first reported by either robot |
| Distance | Total distance driven by all robots |
| Wall gap | Distance between the robot's side and the right-hand wall while it follows the wall |
| Odometry error | Distance between where the robot thinks it is and where it really is |
| Collisions | The robot touches a wall or the other robot |

A run is a **success** if every robot that must finish stops at an exit before 300 s,
every survivor is reported by at least one robot, and every corridor is visited.

### 1.4 Hypotheses

- **H1:** A second robot cuts the time to find all survivors and to cover the maze, but
  without radio not the mission time.
- **H2:** The radio "half done" rule cuts the mission time and the total distance.
- **H3:** P control keeps a steadier wall distance than bang-bang.
- **H4:** The odometry error grows with the distance driven.
- **H5:** If the partner fails, the wait timeout lets the remaining robot still finish.

### 1.5 Overall result

**74 of the 75 realistic runs succeed.** There were no collisions, and no robot ever drove
onto a hazard. Every hazard was reported in every successful run. The one failure is
described in Experiment 3. All numbers below are means over the 5 seeds; "±" gives the
standard deviation, a measure of how much the runs differ from each other.

## 2. Experiment 1: Does teamwork help?

**Question.** Does a second robot find the survivors sooner, and does the radio let the
team finish sooner?

**What is tested.** Three setups, 15 runs each: one robot alone, two robots without radio,
and two robots with radio. Without radio, each robot drives the full round trip back to
its own entrance, because it cannot know that the other half is already searched.

**Sensors involved.** All of them; the radio is the one that differs between the setups.

**Result.**

![Figure 1](../results/charts/teamwork_time.png)

**Figure 1.** Time to find every survivor (light bars) and mission time (dark bars) per
maze, for one robot, two robots without radio and two robots with radio. Mean of 5 runs.

**Table 4.** Teamwork results, mean ± standard deviation of 5 runs (distance in metres).

| Maze | Team | Mission time (s) | All survivors (s) | Full coverage (s) | Distance (m) |
|---|---|---|---|---|---|
| maze_a | one robot | 175.1 ± 0.2 | 151.3 ± 0.3 | 150.0 ± 0.3 | 9.3 |
| maze_a | two, no radio | 175.2 ± 0.3 | 70.7 ± 0.5 | 69.3 ± 0.5 | 18.6 |
| maze_a | two with radio | 94.5 ± 0.6 | 70.7 ± 0.5 | 69.3 ± 0.5 | 9.5 |
| maze_b | one robot | 229.8 ± 0.4 | 157.9 ± 0.3 | 203.2 ± 0.3 | 12.3 |
| maze_b | two, no radio | 229.9 ± 0.4 | 92.9 ± 0.4 | 92.8 ± 0.4 | 24.5 |
| maze_b | two with radio | 119.5 ± 0.3 | 92.9 ± 0.4 | 92.8 ± 0.4 | 12.5 |
| maze_c | one robot | 251.3 ± 0.7 | 198.5 ± 0.7 | 213.2 ± 0.7 | 12.9 |
| maze_c | two, no radio | 251.4 ± 0.4 | 77.2 ± 0.4 | 91.9 ± 0.5 | 25.8 |
| maze_c | two with radio | 130.1 ± 0.5 | 77.2 ± 0.4 | 91.9 ± 0.5 | 13.1 |

- **A second robot finds the survivors much sooner.** The time until all survivors are
  found drops by 41–61 %, and the time until every corridor is visited by 54–57 %, because
  the two robots search the two halves at the same time.
- **Without radio the mission does not end sooner (as designed).** Each robot still drives
  the full round trip, so the mission time stays the same and the distance doubles.
- **With radio the mission time drops by 46–48 %** and the total distance by 49 %. Each
  robot stops at the other entrance once its partner reports "half done". The first robot
  to arrive waits on average 2.4–7.6 s for that report.
- **The radio does not make the search itself faster (as designed):** the time to find
  all survivors is the same with and without radio. The radio ends the mission as soon as
  the search is complete.
- **H1 and H2 confirmed.**

**Why it matters.** Two robots alone halve the search time, but only communication turns
that into a shorter mission. A simple message ("my half is done") is enough; the robots
need no shared map.

## 3. Experiment 2: Does smooth steering beat simple steering?

**Question.** Is it worth using a proportional controller instead of a simple on/off
rule to follow the wall?

**What is tested.** Two robots with radio, with two ways of steering, 15 runs each:

- **Smooth steering (P control, really PD):** the robot steers in proportion to how far
  it is from the wanted wall distance, and the compass adds damping: it counter-steers
  when the robot turns away from the corridor direction, which stops it from swinging.
- **Simple steering (bang-bang):** the robot steers by a fixed amount left or right
  whenever it is too far from or too close to the wall, and goes straight in between.

**Sensors involved.** The right-hand distance sensor (wall distance) and the compass
(direction).

**Result.**

![Figure 2](../results/charts/steering_gap.png)

**Figure 2.** How much the distance to the right-hand wall varies while the robot follows
it (standard deviation), smooth vs simple steering, per maze. Mean of 5 runs.

**Table 5.** Steering results, mean of 5 runs; closest to a wall: smallest value in any of the 5 runs.

| Maze | Steering | Mission time (s) | Gap mean (cm) | Gap variation (cm) | Closest to a wall (cm) |
|---|---|---|---|---|---|
| maze_a | smooth | 94.5 ± 0.6 | 2.44 | 0.11 | 2.02 |
| maze_a | simple | 105.4 ± 0.4 | 2.20 | 0.58 | 0.61 |
| maze_b | smooth | 119.5 ± 0.3 | 2.45 | 0.11 | 2.09 |
| maze_b | simple | 127.5 ± 0.6 | 2.18 | 0.58 | 0.57 |
| maze_c | smooth | 130.1 ± 0.5 | 2.44 | 0.11 | 2.08 |
| maze_c | simple | 143.4 ± 2.6 | 2.06 | 0.65 | 0.64 |

- **Steadier:** with smooth steering the wall distance varies 5–6 times less (0.11 cm
  instead of 0.58–0.65 cm).
- **Safer:** smooth steering never comes closer than 2.0 cm to a wall; simple steering
  swings to 0.6 cm. Neither touched a wall.
- **Faster:** smooth steering finishes 7–12 % sooner. Simple steering zig-zags: it makes
  more corrections and more often reaches a corner at an angle. It also reacts more to
  sensor noise (its mission time varies by 2.6 s in maze_c).
- **H3 confirmed.**

**Why it matters.** Both ways of steering complete the mission, but smooth steering gives
a larger safety margin to the walls and a faster mission for the same sensors.

## 4. Experiment 3: What if one robot breaks down?

**Question.** Can one robot still finish the mission if its partner fails?

**What is tested.** Two robots with radio; at 40 s robot 2 stops and stays silent, as if
its battery had died. Robot 1 must finish alone. 15 runs.

**Sensors involved.** The radio (no more messages arrive), and all sensors of robot 1,
which now drives the whole maze.

**Result.**

**Table 6.** Mission time in seconds with a partner breakdown, compared with one robot
alone and with a working team. Mean ± standard deviation of 5 runs.

| Maze | One robot alone | Partner breaks down | Working team | Successful runs |
|---|---|---|---|---|
| maze_a | 175.1 ± 0.2 | 215.3 ± 0.4 | 94.5 ± 0.6 | 5 of 5 |
| maze_b | 229.8 ± 0.4 | 270.3 ± 0.6 | 119.5 ± 0.3 | 5 of 5 |
| maze_c | 251.3 ± 0.7 | 292.5 ± 0.3 | 130.1 ± 0.5 | 4 of 5 |

- **The robot finishes alone.** Robot 1 reaches entrance B, waits 30 s for a "half done"
  message that never comes (as designed), then drives robot 2's half too and returns to A.
- **The breakdown costs about 40 s compared with one robot alone:** the 30 s wait plus
  about 10 s to get past robot 2, which stands still in a corridor. No run had a
  collision.
- **Survivors that robot 2 reported before it failed still count,** because robot 1
  received them by radio.
- **The large maze has almost no time reserve.** In maze_c the mission ends at 292–293 s,
  only 7–8 s before the limit, and one of five runs missed it. The wait time is a
  trade-off: long enough for a partner that is only late, short enough for one that has
  failed.
- **H5 confirmed,** with almost no time reserve in the large maze.

**Why it matters.** Teamwork must not become a weakness. The wait timeout means a failed
partner costs time, not the mission, as long as the maze fits the time limit.

## 5. Experiment 4: Does the robot know where it is?

**Question.** How accurate is the robot's own estimate of its position?

**What is tested.** The robot estimates its position by **odometry**: it adds up how far
the wheels have turned, in the direction the compass shows, starting from its known start
point. The estimate is needed to recognise the other entrance (within 30 cm) and to report
where a survivor is. We compare it with the true position in all 75 realistic runs; this
needs no runs of its own.

**Sensors involved.** Wheel encoders and compass; the camera for the survivor positions.

**Result.**

![Figure 3](../results/charts/odometry_path.png)

**Figure 3.** One robot's round trip through maze_c: true path (solid) and the robot's
own estimate (dashed). Red dots are survivors, dark tiles are hazards.

![Figure 4](../results/charts/odometry_error.png)

**Figure 4.** Odometry error against the distance driven, for one robot driving the full
round trip in each maze. The error rises on the way out and falls again on the way back.

**Table 7.** Odometry accuracy (75 realistic runs).

| Measure | Value |
|---|---|
| Average error during a run | 2.3–3.2 cm (per setup and maze) |
| Largest error in any run | 8.6 cm |
| Error at the other entrance (two robots with radio) | 5.5 ± 1.6 cm |
| Error per metre of distance from the start (one robot, one run per maze) | 2.4–2.6 cm |
| One robot back at its start after the round trip | 2.2 cm on average (on the way out it reaches 4.5 cm on average) |
| Reported survivor position vs true position | 2.6 cm on average |

- **The estimate is good enough.** The largest error (8.6 cm) is far below the 30 cm the
  robot needs to recognise the other entrance, and the next dead end is at least 60 cm
  away. Every reported survivor lands in the right corridor cell.
- **The error does not grow with the distance driven.** In Figure 4 it rises on the way
  out and falls on the way back. Back at the start, after driving twice as far, the
  error is about half the largest one.
- **It grows with the distance from the start instead,** at about 2.4–2.6 cm per metre.
  The compass gives the direction, so the direction never drifts; what remains is mainly
  a small, constant error in the distance per wheel turn. Such an error stretches the
  estimated path like a slightly enlarged copy of the true path (Figure 3), so the error
  is largest far from the start and shrinks when the robot comes back.
- **H4 rejected:** the error grows with the distance from the start, not with the
  distance driven.

**Why it matters.** Odometry alone drifts in most robots because the direction error
builds up. Combining it with a compass keeps the error small and bounded in a maze of
this size, so the robots need no extra landmarks.

## 6. Experiment 5: Where does it fail?

**Question.** What happens when the survivors are not where the design expects them?

**What is tested.** In the mazes every survivor lies at the end of a dead end, close to
the right-hand wall, in the lane of a robot that follows that wall. Here each survivor is
moved sideways at random to between 4.5 cm (the usual lane) and 15 cm (the corridor
centre) from the wall. Two robots with radio, 15 runs.

**Sensors involved.** The camera (it must see the survivor) and the distance sensors (a
survivor in the corridor is also an obstacle).

**Result.**

**Table 8.** Survivors off the wall, compared with the normal placement (two robots with
radio).

| Maze | Successful runs | Survivors found | Normal placement |
|---|---|---|---|
| maze_a | 1 of 5 | 11 of 15 | 5 of 5 runs, all survivors |
| maze_b | 1 of 5 | 17 of 20 | 5 of 5 runs, all survivors |
| maze_c | 1 of 5 | 17 of 25 | 5 of 5 runs, all survivors |

- **Only 3 of 15 runs succeed.** Two things go wrong:
  - The robot reports a survivor only when it sees it within 15 cm. A survivor away from
    the wall is passed at a larger distance or outside the camera's view, and is never
    reported.
  - A survivor near the corridor centre is a free-standing obstacle, which a wall-following
    robot does not expect. In one run the robot turned back at the survivor, shuttled
    between that dead end and a hazard, and never reached its exit.
- 2 collisions happened in these runs (none in the normal placement).

**Why it matters.** This is the main limitation of the design. The high success rate of
the other experiments depends on survivors lying against the wall. Real victims would not,
so a real robot would need to turn towards a red object it sees, and to treat a red
obstacle as a survivor rather than a wall.

## 7. Summary and limitations

**Table 9.** Hypotheses and results.

| Hypothesis | Result | Verdict |
|---|---|---|
| H1: a second robot cuts search time, not the mission time without radio | Search 41–61 % faster; mission time unchanged | Confirmed |
| H2: the radio rule cuts mission time and distance | Mission time −46 to −48 %, distance −49 % | Confirmed |
| H3: P control keeps a steadier wall distance than bang-bang | 5–6 times steadier, 7–12 % faster, never closer than 2 cm | Confirmed |
| H4: the odometry error grows with the distance driven | It grows with the distance from the start (2.4–2.6 cm/m) | Rejected |
| H5: the wait timeout lets the remaining robot finish | 14 of 15 runs; maze_c has only 7–8 s to spare | Confirmed |

The design works: 74 of 75 realistic runs succeed, with no collisions and no robot on a
hazard. Teamwork with one short status message halves the mission time, smooth steering is
safer and faster than simple steering, and compass-aided odometry stays within a few
centimetres.

**Limitations:**

1. **Survivors must lie in the robot's lane** (Experiment 5): with survivors away from the
   wall, 12 of 15 runs fail. This is the main limitation.
2. **Survivor and hazard messages are sent only once** (not tested in this chapter), so a
   lost radio message leaves the partner's list incomplete; the mission itself does not
   depend on it.
3. **The large maze has little time reserve** when a partner fails (Experiment 3).
4. **Everything was tested in simulation only,** with the noise we added. Real robots
   would add wheel slip, changing light and radio effects that were not modelled.
