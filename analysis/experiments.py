"""Per-run metrics of the scout experiments and the summary CSV (SPEC §8, §11).

Purpose: turns the logs of every experiment run into one summary row per run,
written to results/summary.csv, and a table of means per layout and setup,
written to results/summary_by_setup.csv. scripts/run_experiments.py produces the
logs; analysis/plots.py draws the charts from the summary.

Inputs per run (run id e.g. "maze_b-T2-03"):
    results/true_<run_id>.csv          supervisor: true pose of each robot every 0.1 s
    results/scout_<run_id>_r<id>.csv   scout: estimated pose, state, counters
    results/survivors_<run_id>_r<id>.csv  scout: one row per survivor it knows

Metrics (per run):
    success              every robot reached DONE before the time limit, every
                         survivor was reported by a robot's own camera, and every
                         drivable cell was visited.
    time_s               mission time: when the last robot reached DONE. Empty if a
                         robot only stopped at the time limit (not a real finish),
                         so failed runs don't pull the means towards 300 s.
    time_all_survivors_s when the last survivor was first reported by either robot.
    time_full_coverage_s when the last drivable cell was first visited by either robot.
    coverage_pct         share of drivable cells (not walls, not hazards) visited.
    survivors_found      true survivors matched by a robot's own report.
    survivor_pos_error_m mean distance between reported and true survivor positions.
    distance_total_m     true path length of all robots together.
    collisions           times a robot body touched a wall (clearance <= 2 mm) or the
                         other robot; a touch lasting several samples counts once.
    hazard_entries       times a robot's true centre entered a hazard tile.
    mean_pose_error_m / max_pose_error_m / final_pose_error_m
                         odometry estimate vs true position (T5).
    gap_mean_cm / gap_std_cm
                         gap between the body and the right wall while hugging it
                         (heading along a corridor, gap below 6 cm): how steady the
                         wall following is (T4, P vs bang-bang).
    robot2_delay_s       how late robot 2 started (T7; 0 in the other setups).
    wait_partner_s       longest time a robot stood in WAIT_PARTNER at the other
                         entrance (T3, T6, T7, T8); blank if no robot waited.
    robot2_fail_s        when robot 2 broke down (T8; 0 in the other setups). Then
                         only robot 1 must reach DONE, and time_s is its finish.
    kind                 "verification" (T1-T8: does the design work?) or
                         "experiment" (V*, W*, G*, N*: one setting of T3 varied).
    cruise_speed_m_s, right_target_ir, p_gain
                         the scout settings of the run (override or config default).
    noise_level          extra sensor noise level (N1-N4; 1 in the realistic setups; 0 = none).
    heading_gain         compass heading (damping) gain in m/s per rad (H sweep).
    radio_drop_rate      share of received radio messages dropped (L sweep; 0 = none).
    start_offsets        True if the supervisor shifted the start poses (SO, *R, K, H, L).

True positions are used here only, for judging; the robots never see them.
Devices used: none. Pure Python.

Usage:
    uv run python analysis/experiments.py
"""

import bisect
import csv
import itertools
import math
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "analysis"))
sys.path.insert(0, str(ROOT / "scripts"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above
import run_experiments  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above

RESULTS_DIR = ROOT / "results"
TIME_LIMIT_S = 300.0  # SPEC §1
# A reported survivor position within this of a true survivor counts as that survivor.
# Survivors are at least two cells (0.6 m) apart; reports were within about 0.05 m.
SURVIVOR_MATCH_M = 0.3
# e-puck body radius, from the PROTO's collision cylinder.
BODY_RADIUS_M = 0.037
ROBOT_DIAMETER_M = 2 * BODY_RADIUS_M
# The physics keeps the body out of the wall, so contact shows up as a gap of about zero.
TOUCH_CLEARANCE_M = 0.002
# Heading within this of a multiple of 90 degrees counts as "driving along the corridor".
ALIGNED_TOLERANCE_RAD = math.radians(6)
# Right-wall gaps beyond this are not "hugging" any more (an opening, a crossing, the start).
HUGGING_MAX_GAP_M = 0.06
# The wall-gap ray advances in steps of this length (so the gap is accurate to about this)
# and gives up this far from the robot's centre.
RAY_STEP_M = 0.002
MAX_RANGE_M = 0.6

SUMMARY_COLUMNS = (
    # The SPEC §8 summary columns first, then the extra metrics of §11.
    "run_id", "setup", "layout", "success", "time_s", "survivors_found", "distance_total_m",
    "collisions", "hazard_entries", "mean_pose_error_m",
    "seed", "n_robots", "n_survivors", "time_all_survivors_s", "time_full_coverage_s", "coverage_pct",
    "survivor_pos_error_m", "max_pose_error_m", "final_pose_error_m", "min_clearance_cm",
    "gap_mean_cm", "gap_std_cm", "robot2_delay_s", "wait_partner_s", "robot2_fail_s",
    "kind", "cruise_speed_m_s", "right_target_ir", "p_gain", "noise_level", "heading_gain", "radio_drop_rate",
    "start_offsets",
)

Pose = tuple[float, float, float, float]  # t_s, x_m, y_m, heading_rad


def read_csv(path: Path) -> list[dict[str, str]]:
    """Read a CSV file into a list of rows (empty if the file is missing)."""
    if not path.exists():
        return []
    with path.open(newline="", encoding="utf-8") as file:
        return list(csv.DictReader(file))


def load_maze_layout(name: str) -> "gen_maze.Layout":
    """Read worlds/layouts/<name>.txt."""
    path = ROOT / "worlds" / "layouts" / f"{name}.txt"
    return gen_maze.parse_layout(path.read_text(encoding="utf-8"))


def load_run(csv_path: Path, robot: int) -> list[Pose]:
    """Read one robot's true poses from a supervisor log (empty if the file is missing)."""
    if not csv_path.exists():
        return []
    rows = [row for row in read_csv(csv_path) if int(row["robot"]) == robot]
    if not rows:
        return []
    last_run = rows[-1]["run_id"]
    return [
        (float(r["t"]), float(r["true_x"]), float(r["true_y"]), float(r["true_heading"]))
        for r in rows
        if r["run_id"] == last_run
    ]


def is_wall(layout: "gen_maze.Layout", x_m: float, y_m: float) -> bool:
    """True if a world point lies inside a wall cell or outside the maze."""
    col = math.floor(x_m / layout.cell_size_m + layout.n_cols / 2)
    row = math.floor(layout.n_rows / 2 - y_m / layout.cell_size_m)
    if not (0 <= row < layout.n_rows and 0 <= col < layout.n_cols):
        return True
    return layout.rows[row][col] == gen_maze.WALL_CHAR


def wall_gap_m(layout: "gen_maze.Layout", x_m: float, y_m: float, heading_rad: float) -> float | None:
    """Gap between the body and the wall to the robot's right (None if no wall within MAX_RANGE_M)."""
    angle = heading_rad - math.pi / 2
    for step in range(int(MAX_RANGE_M / RAY_STEP_M) + 1):
        distance_m = step * RAY_STEP_M
        if is_wall(layout, x_m + distance_m * math.cos(angle), y_m + distance_m * math.sin(angle)):
            return distance_m - BODY_RADIUS_M
    return None


def clearance_m(layout: "gen_maze.Layout", x_m: float, y_m: float) -> float:
    """Distance between the body and the nearest wall in any direction (<= 0: touching)."""
    half = layout.cell_size_m / 2
    best = math.inf
    for row, line in enumerate(layout.rows):
        for col, char in enumerate(line):
            if char != gen_maze.WALL_CHAR:
                continue
            cx, cy = gen_maze.cell_center_m(layout, row, col)
            dx, dy = max(abs(x_m - cx) - half, 0.0), max(abs(y_m - cy) - half, 0.0)
            best = min(best, math.hypot(dx, dy))
    return best - BODY_RADIUS_M


def is_aligned(heading_rad: float) -> bool:
    """True if the heading is within ALIGNED_TOLERANCE_RAD of a multiple of 90 degrees."""
    quarter = math.pi / 2
    return abs(heading_rad - round(heading_rad / quarter) * quarter) <= ALIGNED_TOLERANCE_RAD


def cell_of(layout: "gen_maze.Layout", x_m: float, y_m: float) -> tuple[int, int]:
    """Return the (row, col) of the cell that contains a point (inverse of gen_maze.cell_center_m)."""
    col = round(x_m / layout.cell_size_m + (layout.n_cols - 1) / 2)
    row = round((layout.n_rows - 1) / 2 - y_m / layout.cell_size_m)
    return row, col


def first_visits(layout: "gen_maze.Layout", robots: list[list[Pose]]) -> dict[tuple[int, int], float]:
    """Time each cell was first entered by any robot's centre.

    Args:
        layout: The maze.
        robots: Each robot's true poses in time order.

    Returns:
        {(row, col): first time in seconds} for every cell that was entered.
    """
    first: dict[tuple[int, int], float] = {}
    for poses in robots:
        for t, x, y, _ in poses:
            cell = cell_of(layout, x, y)
            if cell not in first or t < first[cell]:
                first[cell] = t
    return first


def count_episodes(flags: list[bool]) -> int:
    """Count runs of True in a sequence (a touch over several samples counts once)."""
    return sum(1 for i, flag in enumerate(flags) if flag and (i == 0 or not flags[i - 1]))


def path_length_m(poses: list[Pose]) -> float:
    """Length of the path through the poses, in metres."""
    return sum(math.dist(a[1:3], b[1:3]) for a, b in itertools.pairwise(poses))


def pose_errors(scout_rows: list[dict[str, str]], true_poses: list[Pose]) -> list[tuple[float, float]]:
    """Distance between the estimated and the true position at each scout log row.

    The two logs have different sampling times (0.16 s and 0.1 s), so the true
    position at each scout row's time is interpolated linearly between the two
    true samples around it. (Taking the nearest sample instead would add up to
    0.4 cm of error at 8 cm/s that is not odometry error.)

    Args:
        scout_rows: Rows of one robot's scout log (t, est_x, est_y).
        true_poses: The same robot's true poses in time order.

    Returns:
        (t, error_m) pairs.
    """
    if not true_poses:
        return []
    times = [p[0] for p in true_poses]  # once, not per row: a run has thousands of rows
    errors = []
    for row in scout_rows:
        t = float(row["t"])
        true_xy = true_xy_at(true_poses, t, times)
        errors.append((t, math.dist((float(row["est_x"]), float(row["est_y"])), true_xy)))
    return errors


def true_xy_at(true_poses: list[Pose], t: float, times: list[float] | None = None) -> tuple[float, float]:
    """True (x, y) in metres at time t, interpolated linearly between the two samples around it.

    Args:
        true_poses: One robot's true poses in time order (at least one).
        t: Time in seconds; before the first or after the last sample the end sample is used.
        times: The poses' times, if the caller already has them (saves time in loops).

    Returns:
        The interpolated true position.
    """
    if times is None:
        times = [p[0] for p in true_poses]
    if len(times) == 1:
        return true_poses[0][1], true_poses[0][2]
    i = min(max(bisect.bisect_left(times, t), 1), len(times) - 1)
    (t0, x0, y0, _), (t1, x1, y1, _) = true_poses[i - 1], true_poses[i]
    share = 0.0 if t1 == t0 else min(max((t - t0) / (t1 - t0), 0.0), 1.0)
    return x0 + share * (x1 - x0), y0 + share * (y1 - y0)


def hugging_gaps_m(layout: "gen_maze.Layout", poses: list[Pose]) -> list[float]:
    """Right-wall gaps while the robot hugs the wall (the samples that judge lane keeping).

    Samples during turns (heading not along a corridor) and next to openings (no
    wall within HUGGING_MAX_GAP_M) are left out, as in the motion tests.

    Args:
        layout: The maze.
        poses: One robot's true poses.

    Returns:
        Gaps in metres.
    """
    gaps = []
    for _, x, y, heading in poses:
        if not is_aligned(heading):
            continue
        gap = wall_gap_m(layout, x, y, heading)
        if gap is not None and gap <= HUGGING_MAX_GAP_M:
            gaps.append(gap)
    return gaps


def done_time(scout_rows: list[dict[str, str]]) -> float | None:
    """Time of the first log row in state DONE, or None if the robot never finished."""
    return next((float(r["t"]) for r in scout_rows if r["state"] == "DONE"), None)


def cut_times(done: dict[int, float | None], finishers: list[int]) -> tuple[dict[int, float], float]:
    """Return when each robot's log stops counting, and when the mission ended.

    The scouts keep logging after DONE until the runner stops Webots, and when it
    stops them varies from run to run. Rows after the end would make the metrics
    (wall gap, clearance, pose error, distance) differ slightly between two runs of
    the same seed, so every metric uses only the rows up to these times.

    Args:
        done: Time of each robot's first DONE row in seconds, None if it never finished.
        finishers: The robots that must reach DONE in this setup.

    Returns:
        ({robot id: cut time in s}, mission end in s). The mission ends when the last
        finisher is DONE, or at the time limit if one never is. A robot's log is cut at
        its own DONE or at the mission end, whichever is first (in T8 the broken-down
        robot 2 never finishes, so it is cut at the mission end).
    """
    times = [done.get(r) for r in finishers]
    if all(t is not None and t < TIME_LIMIT_S for t in times):
        end = max(t for t in times if t is not None)
    else:
        end = TIME_LIMIT_S
    cuts = {r: min(end, t if t is not None else math.inf) for r, t in done.items()}
    return cuts, end


def wait_time(scout_rows: list[dict[str, str]]) -> float | None:
    """Seconds a robot spent in WAIT_PARTNER (first to last such log row), or None if never.

    The log has a row only every few steps, so the result can be up to one log
    period (about 0.16 s) short: a 30 s timeout shows as 29.86-29.98 s.
    """
    times = [float(r["t"]) for r in scout_rows if r["state"] == "WAIT_PARTNER"]
    return times[-1] - times[0] if times else None


def match_survivors(
    reports: list[tuple[float, float, float]], true_positions: list[tuple[float, float]]
) -> tuple[dict[int, float], list[float]]:
    """Match reported survivors to the true survivors.

    Args:
        reports: (t, x, y) of each own camera report, of all robots.
        true_positions: (x, y) of each true survivor.

    Returns:
        {index of true survivor: first report time} and the position error of each
        matched report, in metres.
    """
    first: dict[int, float] = {}
    errors = []
    for t, x, y in reports:
        distances = [math.dist((x, y), p) for p in true_positions]
        best = min(range(len(true_positions)), key=lambda i: distances[i])
        if distances[best] <= SURVIVOR_MATCH_M:
            errors.append(distances[best])
            first[best] = min(t, first.get(best, math.inf))
    return first, errors


def summarize_run(run_id: str, results_dir: Path = RESULTS_DIR) -> dict | None:
    """Compute the summary row of one run.

    Args:
        run_id: e.g. "maze_b-T2-03" (layout, setup and seed are read from it).
        results_dir: Folder with the run's logs.

    Returns:
        A row keyed by SUMMARY_COLUMNS, or None if the run has no logs.
    """
    layout_name, setup, seed = run_id.rsplit("-", 2)
    layout = load_maze_layout(layout_name)
    true_log = results_dir / f"true_{run_id}.csv"
    robot_ids = [r for r in (1, 2) if (results_dir / f"scout_{run_id}_r{r}.csv").exists()]
    if not robot_ids or not true_log.exists():
        return None
    true_full = {r: load_run(true_log, r) for r in robot_ids}
    scout_full = {r: read_csv(results_dir / f"scout_{run_id}_r{r}.csv") for r in robot_ids}
    # Only the rows up to the end of the mission count (see cut_times), so the same
    # seed always gives the same numbers, however late the runner stopped Webots.
    cuts, mission_end = cut_times({r: done_time(scout_full[r]) for r in robot_ids}, run_experiments.finishers(setup))
    true = {r: [p for p in true_full[r] if p[0] <= cuts[r]] for r in robot_ids}
    scout = {r: [row for row in scout_full[r] if float(row["t"]) <= cuts[r]] for r in robot_ids}
    reports = [
        (float(row["t"]), float(row["x"]), float(row["y"]))
        for r in robot_ids
        for row in read_csv(results_dir / f"survivors_{run_id}_r{r}.csv")
        if row["source"] == "own"
    ]

    # Mission time: the last robot to finish. After a breakdown (T8) robot 2 never
    # finishes, so only robot 1 counts.
    done = [done_time(scout[r]) for r in robot_ids if r in run_experiments.finishers(setup)]
    # A scout also goes to DONE when the time is up; that is no finish.
    finished = all(d is not None and d < TIME_LIMIT_S for d in done)
    time_s = max(done) if finished else None  # pyright: ignore[reportArgumentType]

    # Survivors.
    # The supervisor writes the true positions if it moved the survivors (setup SV).
    moved = read_csv(results_dir / f"survivors_true_{run_id}.csv")
    if moved:
        true_survivors = [(float(r["x"]), float(r["y"])) for r in moved]
    else:
        survivor_cells = gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR)
        true_survivors = [gen_maze.survivor_position_m(layout, *c) for c in survivor_cells]
    found, survivor_errors = match_survivors(reports, true_survivors)
    all_found = len(found) == len(true_survivors)

    # Coverage.
    drivable = {
        (r, c) for r, row in enumerate(layout.rows) for c, ch in enumerate(row)
        if ch not in (gen_maze.WALL_CHAR, gen_maze.HAZARD_CHAR)
    }
    visits = first_visits(layout, list(true.values()))
    visited = drivable & visits.keys()
    full_coverage = visited == drivable

    # Collisions and hazard entries, from the true poses.
    hazards = set(gen_maze.cells_with(layout, gen_maze.HAZARD_CHAR))
    clearances = {r: [clearance_m(layout, x, y) for _, x, y, _ in true[r]] for r in robot_ids}
    collisions = sum(count_episodes([c <= TOUCH_CLEARANCE_M for c in clearances[r]]) for r in robot_ids)
    if len(robot_ids) == 2:
        # Pairing sample i of both robots is only right because the supervisor logs both
        # robots in the same step; if that ever changes, the times must be matched instead.
        # Up to the mission end, not each robot's own DONE: the partner can still drive
        # into a robot that already stands at its exit.
        pair = {r: [p for p in true_full[r] if p[0] <= mission_end] for r in robot_ids}
        n = min(len(pair[1]), len(pair[2]))
        gaps = [math.dist(pair[1][i][1:3], pair[2][i][1:3]) for i in range(n)]
        collisions += count_episodes([g <= ROBOT_DIAMETER_M + TOUCH_CLEARANCE_M for g in gaps])
    hazard_entries = sum(
        count_episodes([cell_of(layout, x, y) in hazards for _, x, y, _ in true[r]]) for r in robot_ids
    )

    errors = [e for r in robot_ids for _, e in pose_errors(scout[r], true[r])]
    finals = [pose_errors(scout[r][-1:], true[r]) for r in robot_ids]
    min_clearance = min((min(c) for c in clearances.values() if c), default=math.nan)
    gaps = [g for r in robot_ids for g in hugging_gaps_m(layout, true[r])]
    waits = [w for r in robot_ids if (w := wait_time(scout[r])) is not None]

    def rounded(value: float | None, digits: int = 3) -> float | str:
        """Round a value for the CSV; None becomes an empty cell."""
        return "" if value is None else round(value, digits)

    return {
        "run_id": run_id,
        "setup": setup,
        "layout": layout_name,
        "success": time_s is not None and time_s < TIME_LIMIT_S and all_found and full_coverage,
        "time_s": rounded(time_s, 2),
        "survivors_found": len(found),
        "distance_total_m": rounded(sum(path_length_m(true[r]) for r in robot_ids)),
        "collisions": collisions,
        "hazard_entries": hazard_entries,
        "mean_pose_error_m": rounded(statistics.fmean(errors) if errors else None, 4),
        "seed": int(seed),
        "n_robots": len(robot_ids),
        "n_survivors": len(true_survivors),
        "time_all_survivors_s": rounded(max(found.values()) if all_found else None, 2),
        "time_full_coverage_s": rounded(max(visits[c] for c in drivable) if full_coverage else None, 2),
        "coverage_pct": rounded(100 * len(visited) / len(drivable), 1),
        "survivor_pos_error_m": rounded(statistics.fmean(survivor_errors) if survivor_errors else None, 4),
        "max_pose_error_m": rounded(max(errors) if errors else None, 4),
        "final_pose_error_m": rounded(max(f[0][1] for f in finals if f) if any(finals) else None, 4),
        "min_clearance_cm": rounded(min_clearance * 100, 2),
        "gap_mean_cm": rounded(statistics.fmean(gaps) * 100 if gaps else None, 3),
        "gap_std_cm": rounded(statistics.pstdev(gaps) * 100 if gaps else None, 3),
        "robot2_delay_s": run_experiments.start_delay_s(setup, int(seed)),
        "wait_partner_s": rounded(max(waits) if waits else None, 2),
        "robot2_fail_s": run_experiments.robot2_fail_s(setup),
        "kind": run_experiments.kind(setup),
        "cruise_speed_m_s": run_experiments.setting(setup, "CRUISE_SPEED_M_S"),
        "right_target_ir": run_experiments.setting(setup, "RIGHT_TARGET_IR"),
        "p_gain": run_experiments.setting(setup, "P_GAIN_M_S_PER_IR"),
        "noise_level": run_experiments.SETUPS[setup].get("noise_level", 0),
        "heading_gain": run_experiments.setting(setup, "HEADING_GAIN_M_S_PER_RAD"),
        "radio_drop_rate": run_experiments.setting(setup, "RADIO_DROP_RATE"),
        "start_offsets": bool(run_experiments.SETUPS[setup].get("start_offsets")),
    }


def mean_or_blank(values: list[float]) -> float | str:
    """Mean of the values rounded to 3 digits, or an empty cell if there are none."""
    return round(statistics.fmean(values), 3) if values else ""


def std_or_blank(values: list[float]) -> float | str:
    """Sample standard deviation rounded to 3 digits, or empty with fewer than two values."""
    return round(statistics.stdev(values), 3) if len(values) > 1 else ""


def aggregate(rows: list[dict]) -> list[dict]:
    """Means and standard deviations per (layout, setup, robot 2 delay) for the report tables.

    The delay is part of the group because T7 gives each run its own start delay:
    a mean over different delays would mix a setting we chose with run-to-run
    spread. In every other setup the delay is 0, so the groups are the setups.

    Args:
        rows: Summary rows (values as read back from the CSV, i.e. strings).

    Returns:
        One row per (layout, setup, delay) with run count, success rate and mean/std
        of the time, distance and error metrics (blank cells are left out of the means).
    """
    metrics = ("time_s", "time_all_survivors_s", "time_full_coverage_s", "distance_total_m",
               "mean_pose_error_m", "final_pose_error_m", "survivor_pos_error_m", "min_clearance_cm",
               "gap_mean_cm", "gap_std_cm", "wait_partner_s")
    out = []
    for key in sorted({(r["layout"], r["setup"], float(r["robot2_delay_s"])) for r in rows}):
        group = [r for r in rows if (r["layout"], r["setup"], float(r["robot2_delay_s"])) == key]
        row: dict = {"layout": key[0], "setup": key[1], "kind": group[0].get("kind", ""), "robot2_delay_s": key[2],
                     "runs": len(group),
                     "success_rate": round(sum(str(r["success"]) == "True" for r in group) / len(group), 3),
                     "collisions": sum(int(r["collisions"]) for r in group),
                     "hazard_entries": sum(int(r["hazard_entries"]) for r in group)}
        for metric in metrics:
            values = [float(r[metric]) for r in group if r[metric] != ""]
            row[f"{metric}_mean"] = mean_or_blank(values)
            row[f"{metric}_std"] = std_or_blank(values)
        out.append(row)
    return out


def write_csv(path: Path, rows: list[dict], columns: tuple[str, ...] | list[str]) -> None:
    """Write rows to a CSV file with the given column order."""
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=list(columns))
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    """Summarise every run found in results/ and write the two summary CSVs."""
    run_ids = sorted(p.name[len("true_"):-len(".csv")] for p in RESULTS_DIR.glob("true_maze_?-*-??.csv"))
    rows = [row for run_id in run_ids if (row := summarize_run(run_id)) is not None]
    if not rows:
        print("no experiment runs found in results/")
        return 1
    write_csv(RESULTS_DIR / "summary.csv", rows, SUMMARY_COLUMNS)
    as_text = read_csv(RESULTS_DIR / "summary.csv")  # same value types as a later reader sees
    by_setup = aggregate(as_text)
    write_csv(RESULTS_DIR / "summary_by_setup.csv", by_setup, list(by_setup[0]))
    print(f"{len(rows)} runs -> results/summary.csv, results/summary_by_setup.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
