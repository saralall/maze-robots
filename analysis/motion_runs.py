"""Judge one wall-following test run from the supervisor's true-pose log.

Purpose: the go/no-go runs of the motion test controllers need the same yes/no and
the same numbers for every run: did the robot do what the world asks, did it touch
a wall, how well did it keep its gap, how long did it take. This module computes
them from results/true_<world>.csv and the layout; scripts/run_motion_tests.py runs
the simulations and prints the table.

True poses are for analysis only; the robots never see them.

Devices used: none. Pure Python.

Pass rules per dev world (a "waypoint" is a layout cell the robot's centre must come
within WAYPOINT_RADIUS_CELLS cells of, in the given order):
  corridor  reach the far end.
  corners   reach the first corner, the second corner, the T, the end of the T's branch
            and the T again (so it came back out), in this order.
  deadend   reach the bottom of the side branch (but never enter the hazard tile), then
            the dead end at the end of the main corridor, then come back past its middle.
  passing   two robots swap sides without their bodies touching.
Every world also fails when a robot touches a wall.
"""

import math
import statistics
import sys
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above
import wall_distance  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above

Pose = tuple[float, float, float, float]  # t_s, x_m, y_m, heading_rad

BODY_RADIUS_M = wall_distance.BODY_RADIUS_M
# A robot whose body is this close to a wall (or closer) counts as touching it. The
# physics keeps the body out of the wall, so contact shows up as a gap of about zero.
TOUCH_CLEARANCE_M = 0.002
# A waypoint counts as reached when the robot's centre is within this many cells of its centre.
WAYPOINT_RADIUS_CELLS = 0.7
# Heading within this of a multiple of 90 degrees counts as "driving along the corridor".
ALIGNED_TOLERANCE_RAD = math.radians(6)
# Right-wall gaps beyond this are not "hugging" any more (an opening, a crossing, the start).
HUGGING_MAX_GAP_M = 0.06
# Stuck test: the robot moved less than this over the last STUCK_WINDOW_S seconds of the run.
STUCK_DISTANCE_M = 0.03
STUCK_WINDOW_S = 15.0


@dataclass(frozen=True)
class WorldSpec:
    """What a dev world asks of the robot.

    Attributes:
        layout: Layout file name in worlds/layouts/dev/, without ".txt".
        cell_size_m: Corridor width the world was built with.
        waypoints: (row, col) cells to reach, in this order (robot 1).
        hazard: (row, col) of a hazard tile the robot must not enter, if any.
        passing: True for the head-on world with two robots.
    """

    layout: str
    cell_size_m: float
    waypoints: tuple[tuple[int, int], ...] = ()
    hazard: tuple[int, int] | None = None
    passing: bool = False


WIDE_M, NARROW_M = 0.30, 0.125
WORLD_SPECS: dict[str, WorldSpec] = {
    "dev_corridor_30": WorldSpec("corridor_30", WIDE_M, ((1, 7),)),
    "dev_corridor_12": WorldSpec("corridor_12", NARROW_M, ((1, 16),)),
    "dev_corners_30": WorldSpec("corners", WIDE_M, ((5, 6), (1, 6), (1, 9), (3, 9), (1, 9))),
    "dev_corners_12": WorldSpec("corners", NARROW_M, ((5, 6), (1, 6), (1, 9), (3, 9), (1, 9))),
    "dev_deadend_30": WorldSpec("deadend", WIDE_M, ((3, 5), (1, 10), (1, 7)), hazard=(4, 5)),
    "dev_deadend_12": WorldSpec("deadend", NARROW_M, ((3, 5), (1, 10), (1, 7)), hazard=(4, 5)),
    "dev_passing_30": WorldSpec("passing_30", WIDE_M, passing=True),
}


@dataclass
class RunResult:
    """The verdict and numbers of one run.

    Attributes:
        passed: True if the world's pass rule is met and no wall was touched.
        reason: Why it failed, or "ok".
        finish_s: Time when the last waypoint was reached (or the robots passed), None if not.
        touching_pct: Share of log samples with a robot touching a wall.
        out_of_range_pct: Share of aligned samples (driving along a corridor) in which the right
            wall is farther than the IR range, so the right IR sensor sees nothing.
        gap_mean_cm: Mean gap to the right wall while hugging (aligned, wall within HUGGING_MAX_GAP_M).
        gap_std_cm: Standard deviation of the same gaps.
        min_clearance_cm: Smallest distance between a body and a wall during the run.
        notes: Extra facts (waypoints reached, positions where it got stuck, ...).
    """

    passed: bool
    reason: str
    finish_s: float | None
    touching_pct: float
    out_of_range_pct: float
    gap_mean_cm: float | None
    gap_std_cm: float | None
    min_clearance_cm: float
    notes: list[str] = field(default_factory=list)


def clearance_m(layout: "gen_maze.Layout", x_m: float, y_m: float) -> float:
    """Distance between the robot's body and the nearest wall, in any direction.

    Args:
        layout: The maze drawing, with its cell size.
        x_m: Robot centre x in metres.
        y_m: Robot centre y in metres.

    Returns:
        Metres; zero or negative means the body touches or overlaps a wall.
    """
    half = layout.cell_size_m / 2
    best = math.inf
    for row, line in enumerate(layout.rows):
        for col, char in enumerate(line):
            if char != gen_maze.WALL_CHAR:
                continue
            cx, cy = gen_maze.cell_center_m(layout, row, col)
            # Distance from the point to the wall cell, which is a square of side cell_size_m.
            dx, dy = max(abs(x_m - cx) - half, 0.0), max(abs(y_m - cy) - half, 0.0)
            best = min(best, math.hypot(dx, dy))
    return best - BODY_RADIUS_M


def reach_waypoints(
    layout: "gen_maze.Layout", poses: list[Pose], waypoints: tuple[tuple[int, int], ...]
) -> tuple[int, float | None]:
    """Follow the robot through a list of waypoints in order.

    Args:
        layout: The maze drawing, with its cell size.
        poses: (t, x, y, heading) samples in time order.
        waypoints: (row, col) cells to reach one after the other.

    Returns:
        (number of waypoints reached, time the last one was reached or None).
    """
    reached, last_time = 0, None
    radius = WAYPOINT_RADIUS_CELLS * layout.cell_size_m
    for t_s, x_m, y_m, _ in poses:
        if reached == len(waypoints):
            break
        wx, wy = gen_maze.cell_center_m(layout, *waypoints[reached])
        if math.hypot(x_m - wx, y_m - wy) <= radius:
            reached, last_time = reached + 1, t_s
    return reached, last_time if reached == len(waypoints) else None


def entered_hazard(layout: "gen_maze.Layout", poses: list[Pose], cell: tuple[int, int]) -> bool:
    """True if the robot's centre was ever on the hazard tile."""
    hx, hy = gen_maze.cell_center_m(layout, *cell)
    half = layout.cell_size_m / 2
    return any(abs(x - hx) < half and abs(y - hy) < half for _, x, y, _ in poses)


def is_aligned(heading_rad: float) -> bool:
    """True if the heading is within ALIGNED_TOLERANCE_RAD of a multiple of 90 degrees."""
    quarter = math.pi / 2
    return abs(heading_rad - round(heading_rad / quarter) * quarter) <= ALIGNED_TOLERANCE_RAD


def stuck_report(poses: list[Pose]) -> str | None:
    """Describe where the robot stopped moving at the end of a run, if it did.

    Args:
        poses: (t, x, y, heading) samples in time order.

    Returns:
        A sentence, or None if the robot was still moving.
    """
    if not poses:
        return None
    t_end, x_end, y_end, _ = poses[-1]
    window = [p for p in poses if p[0] >= t_end - STUCK_WINDOW_S]
    if window[0][0] > t_end - STUCK_WINDOW_S + 1.0:
        return None  # the log is shorter than the window
    spread = max(math.hypot(p[1] - x_end, p[2] - y_end) for p in window)
    if spread >= STUCK_DISTANCE_M:
        return None
    return f"stuck at ({x_end:.2f}, {y_end:.2f}) for at least {STUCK_WINDOW_S:.0f} s"


def judge(world: str, poses_1: list[Pose], poses_2: list[Pose] | None = None) -> RunResult:
    """Judge one run of a dev world.

    Args:
        world: Dev world name, a key of WORLD_SPECS (for example "dev_corners_30").
        poses_1: Robot 1's true poses (t, x, y, heading).
        poses_2: Robot 2's true poses, for the passing world.

    Returns:
        The verdict and the numbers.
    """
    spec = WORLD_SPECS[world]
    layout = gen_maze.parse_layout(
        (Path(__file__).resolve().parent.parent / "worlds" / "layouts" / "dev" / f"{spec.layout}.txt").read_text(
            encoding="utf-8"
        ),
        spec.cell_size_m,
    )
    robots = [poses_1] + ([poses_2] if poses_2 else [])
    clearances = [clearance_m(layout, x, y) for poses in robots for _, x, y, _ in poses]
    touching_pct = 100 * sum(c <= TOUCH_CLEARANCE_M for c in clearances) / max(len(clearances), 1)
    min_clearance_cm = min(clearances, default=math.nan) * 100

    gaps, aligned_gaps = [], []
    for _, x, y, heading in poses_1:
        gap = wall_distance.wall_gap_m(layout, x, y, heading, "right")
        if gap is not None and is_aligned(heading):
            aligned_gaps.append(gap)
            if gap <= HUGGING_MAX_GAP_M:
                gaps.append(gap)
    out_of_range_pct = 100 * sum(g > wall_distance.IR_RANGE_M for g in aligned_gaps) / max(len(aligned_gaps), 1)

    notes: list[str] = []
    finish_s: float | None = None
    failure = None
    if spec.passing and poses_2:
        n = min(len(poses_1), len(poses_2))
        gaps_between = [math.hypot(poses_1[i][1] - poses_2[i][1], poses_1[i][2] - poses_2[i][2]) for i in range(n)]
        swapped = next((poses_1[i][0] for i in range(n) if poses_1[i][1] > poses_2[i][1]), None)
        notes.append(f"closest centre distance {min(gaps_between) * 100:.1f} cm")
        if min(gaps_between) < 2 * BODY_RADIUS_M + TOUCH_CLEARANCE_M:
            failure = "the robots touched each other"
        elif swapped is None:
            failure = "the robots never passed each other"
        finish_s = swapped
    else:
        reached, finish_s = reach_waypoints(layout, poses_1, spec.waypoints)
        notes.append(f"waypoints {reached}/{len(spec.waypoints)}")
        if spec.hazard and entered_hazard(layout, poses_1, spec.hazard):
            failure = "entered the hazard tile"
        elif reached < len(spec.waypoints):
            failure = stuck_report(poses_1) or f"did not finish (waypoint {reached + 1} of {len(spec.waypoints)} not reached)"
    if failure is None and touching_pct > 0:
        failure = f"touched a wall ({touching_pct:.1f}% of the samples)"
    elif failure is not None and touching_pct > 0:
        notes.append(f"also touched a wall ({touching_pct:.1f}% of the samples)")
    return RunResult(
        passed=failure is None,
        reason=failure or "ok",
        finish_s=finish_s,
        touching_pct=touching_pct,
        out_of_range_pct=out_of_range_pct,
        gap_mean_cm=statistics.fmean(gaps) * 100 if gaps else None,
        gap_std_cm=statistics.pstdev(gaps) * 100 if len(gaps) > 1 else None,
        min_clearance_cm=min_clearance_cm,
        notes=notes,
    )


def load_run(csv_path: Path, robot: int) -> list[Pose]:
    """Read one robot's poses of the last run in a supervisor log.

    Args:
        csv_path: results/true_<world>.csv.
        robot: Robot id, 1 or 2.

    Returns:
        (t, x, y, heading) samples in time order (empty if the file is missing).
    """
    if not csv_path.exists():
        return []
    return wall_distance.load_poses(csv_path, robot, None)
