import bisect
import itertools
import math
import statistics
import sys
from pathlib import Path

import pandas as pd

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "analysis"))
sys.path.insert(0, str(ROOT / "scripts"))

# found via the sys.path lines above
import gen_maze
import run_experiments

RESULTS_DIR = ROOT / "results"
TIME_LIMIT_S = 300.0
# a reported survivor position within this of a true survivor counts as that survivor, and
# a hazard report within this of a hazard tile's centre as that hazard. Survivors and hazards
# are at least two cells (0.6 m) apart, survivor reports were within about 0.05 m, hazard
# reports are made from just before the tile, about 0.2 m from its centre
SURVIVOR_MATCH_M = 0.3
# e-puck body radius, from the PROTO's collision cylinder
BODY_RADIUS_M = 0.037
ROBOT_DIAMETER_M = 2 * BODY_RADIUS_M
# the physics keeps the body out of the wall, so contact shows up as a gap of about zero
TOUCH_CLEARANCE_M = 0.002
# heading within this of a multiple of 90 degrees counts as "driving along the corridor"
ALIGNED_TOLERANCE_RAD = math.radians(6)
# right-wall gaps beyond this are not "hugging" any more (an opening, a crossing, the start)
HUGGING_MAX_GAP_M = 0.06
# the wall-gap ray advances in steps of this length (so the gap is accurate to about this)
# and gives up this far from the robot's centre
RAY_STEP_M = 0.002
MAX_RANGE_M = 0.6

SUMMARY_COLUMNS = (
    # the main columns first, then the extra metrics
    "run_id",
    "setup",
    "layout",
    "success",
    "time_s",
    "survivors_found",
    "distance_total_m",
    "collisions",
    "hazard_entries",
    "mean_pose_error_m",
    "seed",
    "n_hazards",
    "hazards_reported",
    "n_robots",
    "n_survivors",
    "time_all_survivors_s",
    "time_full_coverage_s",
    "coverage_pct",
    "survivor_pos_error_m",
    "max_pose_error_m",
    "final_pose_error_m",
    "min_clearance_cm",
    "gap_mean_cm",
    "gap_std_cm",
    "wait_partner_s",
    "robot2_fail_s",
    "kind",
    "noise_level",
    "start_offsets",
)


def read_csv(path):
    """Read a log or summary CSV (empty if the file is missing)"""
    if not path.exists() or path.stat().st_size == 0:
        return pd.DataFrame()
    return pd.read_csv(path)


def load_maze_layout(name):
    """Read worlds/layouts/<name>.txt"""
    path = ROOT / "worlds" / "layouts" / f"{name}.txt"
    return gen_maze.parse_layout(path.read_text(encoding="utf-8"))


def load_run(csv_path, robot):
    """Read one robot's true poses from a supervisor log (empty if the file is missing)"""
    log = read_csv(csv_path)
    if log.empty:
        return []
    log = log[log["robot"] == robot]
    if log.empty:
        return []
    log = log[log["run_id"] == log["run_id"].iloc[-1]]
    return [tuple(row) for row in log[["t", "true_x", "true_y", "true_heading"]].to_numpy().tolist()]


def is_wall(layout, x_m, y_m):
    """True if a world point lies inside a wall cell or outside the maze"""
    col = math.floor(x_m / layout.cell_size_m + layout.n_cols / 2)
    row = math.floor(layout.n_rows / 2 - y_m / layout.cell_size_m)
    if not (0 <= row < layout.n_rows and 0 <= col < layout.n_cols):
        return True
    return layout.rows[row][col] == gen_maze.WALL_CHAR


def wall_gap_m(layout, x_m, y_m, heading_rad):
    """Gap between the body and the wall to the robot's right (None if no wall within MAX_RANGE_M)"""
    angle = heading_rad - math.pi / 2
    for step in range(int(MAX_RANGE_M / RAY_STEP_M) + 1):
        distance_m = step * RAY_STEP_M
        if is_wall(layout, x_m + distance_m * math.cos(angle), y_m + distance_m * math.sin(angle)):
            return distance_m - BODY_RADIUS_M
    return None


def clearance_m(layout, x_m, y_m):
    """Distance between the body and the nearest wall in any direction (<= 0: touching)"""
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


def is_aligned(heading_rad):
    """True if the heading is within ALIGNED_TOLERANCE_RAD of a multiple of 90 degrees"""
    quarter = math.pi / 2
    return abs(heading_rad - round(heading_rad / quarter) * quarter) <= ALIGNED_TOLERANCE_RAD


def first_visits(layout, robots):
    """Time each cell was first entered by any robot's centre"""
    first = {}
    for poses in robots:
        for t, x, y, _ in poses:
            cell = gen_maze.cell_of(layout, x, y)
            if cell not in first or t < first[cell]:
                first[cell] = t
    return first


def count_episodes(flags):
    """Count runs of True in a sequence (a touch over several samples counts once)"""
    return sum(1 for i, flag in enumerate(flags) if flag and (i == 0 or not flags[i - 1]))


def path_length_m(poses):
    """Length of the path through the poses, in metres"""
    return sum(math.dist(a[1:3], b[1:3]) for a, b in itertools.pairwise(poses))


def pose_errors(scout, true_poses):
    """
    Distance between the estimated and the true position at each scout log row.

    The two logs have different sampling times (0.16 s and 0.1 s), so the true
    position at each scout row's time is interpolated linearly between the two
    true samples around it. (Taking the nearest sample instead would add up to
    0.4 cm of error at 8 cm/s that is not odometry error.).
    """
    if not true_poses:
        return []
    # once, not per row: a run has thousands of rows
    times = [p[0] for p in true_poses]
    errors = []
    for t, x, y in scout[["t", "est_x", "est_y"]].to_numpy().tolist():
        errors.append((t, math.dist((x, y), true_xy_at(true_poses, t, times))))
    return errors


def true_xy_at(true_poses, t, times=None):
    """True (x, y) in metres at time t, interpolated linearly between the two samples around it"""
    if times is None:
        times = [p[0] for p in true_poses]
    if len(times) == 1:
        return true_poses[0][1], true_poses[0][2]
    i = min(max(bisect.bisect_left(times, t), 1), len(times) - 1)
    (t0, x0, y0, _), (t1, x1, y1, _) = true_poses[i - 1], true_poses[i]
    if t1 == t0:
        share = 0.0
    else:
        share = min(max((t - t0) / (t1 - t0), 0.0), 1.0)
    return x0 + share * (x1 - x0), y0 + share * (y1 - y0)


def hugging_gaps_m(layout, poses):
    """
    Right-wall gaps while the robot hugs the wall (the samples that judge lane keeping).
    Samples during turns (heading not along a corridor) and next to openings (no
    wall within HUGGING_MAX_GAP_M) are left out, as in the motion tests.
    """
    gaps = []
    for _, x, y, heading in poses:
        if not is_aligned(heading):
            continue
        gap = wall_gap_m(layout, x, y, heading)
        if gap is not None and gap <= HUGGING_MAX_GAP_M:
            gaps.append(gap)
    return gaps


def done_time(scout):
    """Time of the first log row in state DONE, or None if the robot never finished"""
    times = scout.loc[scout["state"] == "DONE", "t"]
    if len(times) == 0:
        return None
    return float(times.iloc[0])


def cut_times(done, finishers):
    """
    Return when each robot's log stops counting, and when the mission ended.

    The scouts keep logging after DONE until the runner stops Webots, and when it
    stops them varies from run to run. Rows after the end would make the metrics
    (wall gap, clearance, pose error, distance) differ slightly between two runs of
    the same seed, so every metric uses only the rows up to these times.
    """
    times = [done.get(r) for r in finishers]
    if all(t is not None and t < TIME_LIMIT_S for t in times):
        end = max(t for t in times if t is not None)
    else:
        end = TIME_LIMIT_S
    cuts = {}
    for r, t in done.items():
        if t is None:
            cuts[r] = end
        else:
            cuts[r] = min(end, t)
    return cuts, end


def wait_time(scout):
    """
    Seconds a robot spent in WAIT_PARTNER (first to last such log row), or None if never.
    The log has a row only every few steps, so the result can be up to one log
    period (about 0.16 s) short: a 30 s timeout shows as 29.86-29.98 s.
    """
    times = scout.loc[scout["state"] == "WAIT_PARTNER", "t"].tolist()
    if not times:
        return None
    return times[-1] - times[0]


def match_survivors(reports, true_positions):
    """Match reported survivors to the true survivors"""
    first = {}
    errors = []
    for t, x, y in reports:
        distances = [math.dist((x, y), p) for p in true_positions]
        best = 0
        for i in range(len(distances)):
            if distances[i] < distances[best]:
                best = i
        if distances[best] <= SURVIVOR_MATCH_M:
            errors.append(distances[best])
            first[best] = min(t, first.get(best, math.inf))
    return first, errors


def mean_or_none(values):
    """Mean of the values, None if there are none"""
    if not values:
        return None
    return statistics.fmean(values)


def max_or_none(values):
    """Largest of the values, None if there are none"""
    if not values:
        return None
    return max(values)


def summarize_run(run_id, results_dir=RESULTS_DIR):
    """Compute the summary row of one run"""
    layout_name, setup, seed = run_id.rsplit("-", 2)
    layout = load_maze_layout(layout_name)
    true_log = results_dir / f"true_{run_id}.csv"
    robot_ids = [r for r in (1, 2) if (results_dir / f"scout_{run_id}_r{r}.csv").exists()]
    if not robot_ids or not true_log.exists():
        return None
    true_full = {r: load_run(true_log, r) for r in robot_ids}
    scout_full = {r: read_csv(results_dir / f"scout_{run_id}_r{r}.csv") for r in robot_ids}
    # only the rows up to the end of the mission count (see cut_times), so the same
    # seed always gives the same numbers, however late the runner stopped Webots
    cuts, mission_end = cut_times({r: done_time(scout_full[r]) for r in robot_ids}, run_experiments.finishers(setup))
    true = {r: [p for p in true_full[r] if p[0] <= cuts[r]] for r in robot_ids}
    scout = {r: scout_full[r][scout_full[r]["t"] <= cuts[r]] for r in robot_ids}
    reports = pd.concat([read_csv(results_dir / f"reports_{run_id}_r{r}.csv") for r in robot_ids])
    own = reports
    if not reports.empty:
        own = reports[reports["source"] == "own"]

    def own_reports(kind):
        """(t, x, y) of each report of this kind that a robot made itself"""
        if own.empty:
            return []
        return [tuple(row) for row in own.loc[own["type"] == kind, ["t", "x", "y"]].to_numpy().tolist()]

    # mission time: the last robot to finish. After a breakdown robot 2 never
    # finishes, so only robot 1 counts
    done = [done_time(scout[r]) for r in robot_ids if r in run_experiments.finishers(setup)]
    # a scout also goes to DONE when the time is up, that is no finish
    finished = all(d is not None and d < TIME_LIMIT_S for d in done)
    time_s = None
    if finished:
        time_s = max(done)  # pyright: ignore[reportArgumentType]

    # survivors: the supervisor writes the true positions if it moved the survivors
    moved = read_csv(results_dir / f"survivors_true_{run_id}.csv")
    if not moved.empty:
        true_survivors = [tuple(xy) for xy in moved[["x", "y"]].to_numpy().tolist()]
    else:
        survivor_cells = gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR)
        true_survivors = [gen_maze.survivor_position_m(layout, row, col) for row, col in survivor_cells]
    found, survivor_errors = match_survivors(own_reports("survivor"), true_survivors)
    all_found = len(found) == len(true_survivors)

    # coverage
    drivable = {
        (r, c)
        for r, row in enumerate(layout.rows)
        for c, ch in enumerate(row)
        if ch not in (gen_maze.WALL_CHAR, gen_maze.HAZARD_CHAR)
    }
    visits = first_visits(layout, list(true.values()))
    visited = drivable & visits.keys()
    full_coverage = visited == drivable

    # collisions and hazard entries, from the true poses
    hazards = set(gen_maze.cells_with(layout, gen_maze.HAZARD_CHAR))
    clearances = {r: [clearance_m(layout, x, y) for _, x, y, _ in true[r]] for r in robot_ids}
    collisions = sum(count_episodes([c <= TOUCH_CLEARANCE_M for c in clearances[r]]) for r in robot_ids)
    if len(robot_ids) == 2:
        # pairing sample i of both robots is only right because the supervisor logs both
        # robots in the same step, if that ever changes, the times must be matched instead.
        # Up to the mission end, not each robot's own DONE: the partner can still drive
        # into a robot that already stands at its exit
        pair = {r: [p for p in true_full[r] if p[0] <= mission_end] for r in robot_ids}
        n = min(len(pair[1]), len(pair[2]))
        gaps = [math.dist(pair[1][i][1:3], pair[2][i][1:3]) for i in range(n)]
        collisions += count_episodes([g <= ROBOT_DIAMETER_M + TOUCH_CLEARANCE_M for g in gaps])
    hazard_entries = sum(
        count_episodes([gen_maze.cell_of(layout, x, y) in hazards for _, x, y, _ in true[r]]) for r in robot_ids
    )
    hazard_reports = own_reports("hazard")
    hazards_reported = sum(
        any(
            math.dist(gen_maze.cell_center_m(layout, row, col), (x, y)) <= SURVIVOR_MATCH_M
            for _, x, y in hazard_reports
        )
        for row, col in hazards
    )

    errors = [e for r in robot_ids for _, e in pose_errors(scout[r], true[r])]
    finals = [pose_errors(scout[r].tail(1), true[r]) for r in robot_ids]
    min_clearance = min((min(c) for c in clearances.values() if c), default=math.nan)
    gaps = [g for r in robot_ids for g in hugging_gaps_m(layout, true[r])]
    waits = []
    for r in robot_ids:
        wait = wait_time(scout[r])
        if wait is not None:
            waits.append(wait)

    time_all_survivors_s = None
    if all_found:
        time_all_survivors_s = max(found.values())
    time_full_coverage_s = None
    if full_coverage:
        time_full_coverage_s = max(visits[c] for c in drivable)
    final_pose_error_m = None
    if any(finals):
        final_pose_error_m = max(f[0][1] for f in finals if f)
    gap_mean_cm = None
    gap_std_cm = None
    if gaps:
        gap_mean_cm = statistics.fmean(gaps) * 100
        gap_std_cm = statistics.pstdev(gaps) * 100

    def rounded(value, digits=3):
        """Round a value for the CSV, None becomes an empty cell"""
        if value is None:
            return ""
        return round(value, digits)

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
        "mean_pose_error_m": rounded(mean_or_none(errors), 4),
        "seed": int(seed),
        "n_hazards": len(hazards),
        "hazards_reported": hazards_reported,
        "n_robots": len(robot_ids),
        "n_survivors": len(true_survivors),
        "time_all_survivors_s": rounded(time_all_survivors_s, 2),
        "time_full_coverage_s": rounded(time_full_coverage_s, 2),
        "coverage_pct": rounded(100 * len(visited) / len(drivable), 1),
        "survivor_pos_error_m": rounded(mean_or_none(survivor_errors), 4),
        "max_pose_error_m": rounded(max_or_none(errors), 4),
        "final_pose_error_m": rounded(final_pose_error_m, 4),
        "min_clearance_cm": rounded(min_clearance * 100, 2),
        "gap_mean_cm": rounded(gap_mean_cm, 3),
        "gap_std_cm": rounded(gap_std_cm, 3),
        "wait_partner_s": rounded(max_or_none(waits), 2),
        "robot2_fail_s": run_experiments.robot2_fail_s(setup),
        "kind": run_experiments.kind(setup),
        "noise_level": run_experiments.SETUPS[setup].get("noise_level", 0),
        "start_offsets": bool(run_experiments.SETUPS[setup].get("start_offsets")),
    }


AGGREGATED_METRICS = (
    "time_s",
    "time_all_survivors_s",
    "time_full_coverage_s",
    "distance_total_m",
    "mean_pose_error_m",
    "final_pose_error_m",
    "survivor_pos_error_m",
    "min_clearance_cm",
    "gap_mean_cm",
    "gap_std_cm",
    "wait_partner_s",
)


def aggregate(summary):
    """
    Means and standard deviations per layout and setup for the report tables.

    Empty metrics (e.g. no mission time in a failed run) are left out of the mean.
    """
    rows = []
    for (layout, setup), group in summary.groupby(["layout", "setup"]):
        row = {
            "layout": layout,
            "setup": setup,
            "kind": group["kind"].iloc[0],
            "runs": len(group),
            "success_rate": round(group["success"].mean(), 3),
            "collisions": int(group["collisions"].sum()),
            "hazard_entries": int(group["hazard_entries"].sum()),
            "hazards_reported": int(group["hazards_reported"].sum()),
            "n_hazards": int(group["n_hazards"].sum()),
        }
        for metric in AGGREGATED_METRICS:
            values = group[metric].dropna().tolist()
            row[f"{metric}_mean"] = ""
            row[f"{metric}_std"] = ""
            if len(values) > 0:
                row[f"{metric}_mean"] = round(statistics.fmean(values), 3)
            if len(values) > 1:
                row[f"{metric}_std"] = round(statistics.stdev(values), 3)
        rows.append(row)
    return pd.DataFrame(rows)


def write_csv(path, table):
    # CRLF and empty cells, as the csv module wrote them, so the committed files stay comparable
    table.to_csv(path, index=False, lineterminator="\r\n")


def main():
    """Summarise every run found in results/ and write the two summary CSVs"""
    run_ids = sorted(p.name[len("true_") : -len(".csv")] for p in RESULTS_DIR.glob("true_maze_?-*-??.csv"))
    rows = []
    for run_id in run_ids:
        row = summarize_run(run_id)
        if row is not None:
            rows.append(row)
    if not rows:
        print("no experiment runs found in results/")
        return 1
    write_csv(RESULTS_DIR / "summary.csv", pd.DataFrame(rows, columns=list(SUMMARY_COLUMNS)))
    # aggregate what was written, so the values are the ones a later reader sees
    write_csv(RESULTS_DIR / "summary_by_setup.csv", aggregate(read_csv(RESULTS_DIR / "summary.csv")))
    print(f"{len(rows)} runs -> results/summary.csv, results/summary_by_setup.csv")
    return 0


if __name__ == "__main__":
    sys.exit(main())
