"""Charts of the scout experiments for the report (SPEC §11, "Planned charts").

Purpose: reads results/summary.csv (from analysis/experiments.py) and a few raw
run logs, and writes PNG charts to results/charts/:

    mission_time.png         mission time per layout and setup, noise-free reference T1-T8
                             (mean; std in the tables)
    time_all_survivors.png   time until every survivor was reported (T1R-T8R, the main dataset)
    time_full_coverage.png   time until every corridor cell was visited (T1R-T8R)
    distance.png             total distance driven by all robots (T1R-T8R)
    wall_gap.png             right-wall gap while hugging, P (T3R) vs bang-bang (T4R)
    pose_error.png           odometry error over time, one T1 run per layout (T5)
    trajectory_<layout>.png  estimated vs true path of robot 1 in one T1 run
    speed_time.png, speed_gap_std.png, speed_clearance.png
                             speed sweep (T3 + V*): mission time, gap spread, closest wall
    setpoint_gap.png, gain_gap_std.png
                             wall setpoint sweep (T3 + W*) and P gain sweep (T3 + G*)
    noise_success.png, noise_final_error.png
                             extra sensor noise (T3 = level 0, N1-N4)
    odometry_vs_displacement.png, odometry_vs_driven.png
                             odometry error against the distance from the start and
                             against the distance driven (T3 and N1-N4, maze_c, robot 1)
    staggered_start.png      mission time vs robot 2's start delay (T3R at 0 s, T7R)
    mission_time_realistic.png
                             mission time of T1R-T8R (noise level 1 + start offsets),
                             mean of 5 seeds, values printed on the bars
    gain_sweep.png           wall-gap spread vs P gain (K*) and heading gain (H*), T3R = x1,
                             maze_b and maze_c
    radio_loss.png           mission time and survivors known by both robots vs radio drop rate
                             (T3R + L*)

Setups always keep the same colour (T1 blue, T2 orange, T3 aqua, T4 yellow,
T6 magenta, T8 grey), so a setup looks the same in every chart. T7 is only in
staggered_start.png (see SETUPS). Devices used: none.

Usage:
    uv run python analysis/plots.py
"""

import csv
import math
import statistics
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # draw to files only, no window
import matplotlib.pyplot as plt  # must come after choosing the backend
from matplotlib.axes import Axes
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "analysis"))

import experiments  # pyright: ignore[reportMissingImports]  # found via the sys.path line above

RESULTS_DIR = ROOT / "results"
CHARTS_DIR = RESULTS_DIR / "charts"
LAYOUTS = ("maze_a", "maze_b", "maze_c")
# Setups in the bar charts. T7 is left out on purpose: its five runs have five
# different start delays, so one bar with an error bar would mix a setting we chose
# with run-to-run spread. staggered_start.png shows T7 against the delay instead.
SETUPS = ("T1", "T2", "T3", "T4", "T6", "T8")
SETUP_LABELS = {
    "T1": "T1 one robot",
    "T2": "T2 two, no radio",
    "T3": "T3 two, radio",
    "T4": "T4 radio, bang-bang",
    "T6": "T6 partner failed",
    "T8": "T8 partner fails at 40 s",
}
# Fixed categorical order of a validated colour-blind-safe palette (blue, orange, aqua,
# yellow, magenta).
COLOURS = {"T1": "#2a78d6", "T2": "#eb6834", "T3": "#1baf7a", "T4": "#eda100", "T6": "#e87ba4", "T8": "#7a7a7a"}
LAYOUT_COLOURS = {"maze_a": "#2a78d6", "maze_b": "#eb6834", "maze_c": "#1baf7a"}
TEXT, MUTED, GRID = "#222222", "#666666", "#e4e4e4"


def style(ax: Axes, title: str, ylabel: str) -> None:
    """Apply the common look: title, y label, light horizontal grid, no top/right frame."""
    ax.set_title(title, color=TEXT, fontsize=11, loc="left")
    ax.set_ylabel(ylabel, color=MUTED)
    ax.grid(axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.tick_params(colors=MUTED)


def grouped_bars(
    rows: list[dict[str, str]],
    metric: str,
    title: str,
    ylabel: str,
    filename: str,
    limit: float | None = None,
    setups: tuple[str, ...] = SETUPS,
    values_on_bars: bool = False,
) -> None:
    """Draw one grouped bar chart: layouts on the x axis, one bar per setup.

    Args:
        rows: Summary rows (strings, as read from summary.csv).
        metric: Column to plot; blank cells (e.g. a run that did not finish) are skipped.
        title: Chart title.
        ylabel: Y axis label with unit.
        filename: PNG name inside results/charts/.
        limit: Optional horizontal reference line (e.g. the 300 s time limit).
        setups: Setups to draw, one bar each; a realistic setup ("T3R") takes the
            colour and label of its base setup ("T3").
        values_on_bars: Print each mean above its bar, so the chart can be
            read without a table.
    """
    fig, ax = plt.subplots(figsize=(7, 3.8), dpi=150)
    width = 0.8 / len(setups)
    for i, setup in enumerate(setups):
        base = setup.removesuffix("R")
        means, xs, oks, alls = [], [], [], []
        for j, layout in enumerate(LAYOUTS):
            runs = [r for r in rows if r["setup"] == setup and r["layout"] == layout]
            values = [float(r[metric]) for r in runs if r[metric]]
            if values:
                oks.append(sum(r["success"] == "True" for r in runs))
                alls.append(len(runs))
                xs.append(j + (i - (len(setups) - 1) / 2) * width)
                means.append(statistics.fmean(values))
        if xs:
            # No error bars: the spread between seeds is under 3 s (under 0.1 s without
            # noise) and would be invisible at this scale; the report tables give it.
            ax.bar(xs, means, width * 0.92, color=COLOURS[base], label=SETUP_LABELS[base])
            for x, mean, n_ok, n_all in zip(xs, means, oks, alls) if values_on_bars else ():
                # A mean of the finished runs only, so say how many finished.
                note = "" if n_ok == n_all else f"{n_ok}/{n_all} ok\n"
                value = f"{mean:.0f}" if mean >= 100 else f"{mean:.1f}"  # metres need a decimal
                ax.annotate(
                    f"{note}{value}",
                    (x, mean),
                    xytext=(0, 2),
                    textcoords="offset points",
                    ha="center",
                    va="bottom",
                    fontsize=5.5,
                    color=TEXT,
                    zorder=3,  # above the time-limit line
                    bbox={"facecolor": "white", "edgecolor": "none", "pad": 0.3},
                )
    if limit is not None:
        if values_on_bars:
            ax.set_ylim(top=limit * 1.15)  # the printed values above bars near the limit need room
        ax.axhline(limit, color=MUTED, linestyle="--", linewidth=1)
        if values_on_bars:  # left end: on the right the maze_c values sit right under the line
            ax.text(-0.45, limit, "time limit", va="bottom", ha="left", color=MUTED, fontsize=8)
        else:
            ax.text(len(LAYOUTS) - 0.55, limit, "time limit", va="bottom", ha="right", color=MUTED, fontsize=8)
    ax.set_xlim(-0.5, len(LAYOUTS) - 0.5)  # same x range even if a layout has no runs yet
    ax.set_xticks(range(len(LAYOUTS)), LAYOUTS)
    style(ax, title, ylabel)
    # Below the plot, so it never covers bars or the time-limit line.
    ax.legend(frameon=False, fontsize=8, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.1))
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / filename, bbox_inches="tight")
    plt.close(fig)


def wall_gap_chart(rows: list[dict[str, str]], pair: tuple[str, str] = ("T3R", "T4R")) -> None:
    """Mean and standard deviation of the hugging gap, P vs bang-bang, per layout.

    Args:
        rows: Summary rows.
        pair: The P setup and the bang-bang setup; by default the main dataset
            (T3R, T4R: noise level 1 + start offsets).
    """
    fig, axes = plt.subplots(1, 2, figsize=(8, 3.4), dpi=150)
    for ax, metric, title in (
        (axes[0], "gap_mean_cm", "Mean right-wall gap"),
        (axes[1], "gap_std_cm", "Gap variation (std)"),
    ):
        for i, setup in enumerate(pair):
            xs, means = [], []
            for j, layout in enumerate(LAYOUTS):
                values = [float(r[metric]) for r in rows if r["setup"] == setup and r["layout"] == layout and r[metric]]
                if values:
                    xs.append(j + (i - 0.5) * 0.35)
                    means.append(statistics.fmean(values))
            label = f"P control ({setup})" if i == 0 else f"bang-bang ({setup})"
            ax.bar(xs, means, 0.32, color=COLOURS[setup.removesuffix("R")], label=label)
        ax.set_xticks(range(len(LAYOUTS)), LAYOUTS)
        style(ax, title, "cm")
    # One legend below both panels, so it never covers the bars.
    axes[0].legend(frameon=False, fontsize=8, ncol=2, loc="upper left", bbox_to_anchor=(0, -0.1))
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / "wall_gap.png", bbox_inches="tight")
    plt.close(fig)


def staggered_start_chart(rows: list[dict[str, str]], base: str = "T3R", staggered: str = "T7R") -> None:
    """Mission time against robot 2's start delay, one line per layout.

    Args:
        rows: Summary rows.
        base: Setup at delay 0 (the mean of its seeds is the point at 0 s).
        staggered: Setup with one start delay per seed (6 s x seed).
    """
    fig, ax = plt.subplots(figsize=(7, 3.6), dpi=150)
    for layout in LAYOUTS:
        runs = [r for r in rows if r["layout"] == layout and r["time_s"]]
        zero = [float(r["time_s"]) for r in runs if r["setup"] == base]
        points = sorted(
            [(float(r["robot2_delay_s"]), float(r["time_s"])) for r in runs if r["setup"] == staggered]
            + ([(0.0, statistics.fmean(zero))] if zero else [])
        )
        if points:
            ax.plot(
                [d for d, _ in points],
                [t for _, t in points],
                "o-",
                color=LAYOUT_COLOURS[layout],
                linewidth=1.5,
                markersize=5,
                label=layout,
            )
    style(ax, f"Mission time when robot 2 starts late ({base} = 0 s, {staggered})", "mission time (s)")
    ax.set_xlabel("robot 2 start delay (s)", color=MUTED)
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / "staggered_start.png")
    plt.close(fig)


def pose_error_chart() -> None:
    """Odometry position error over time for the first T1 run of each layout (robot 1)."""
    fig, ax = plt.subplots(figsize=(7, 3.6), dpi=150)
    for layout in LAYOUTS:
        run_id = f"{layout}-T1-01"
        scout = experiments.read_csv(RESULTS_DIR / f"scout_{run_id}_r1.csv")
        true = experiments.load_run(RESULTS_DIR / f"true_{run_id}.csv", 1)
        errors = experiments.pose_errors(scout, true)
        if errors:
            ax.plot(
                [t for t, _ in errors],
                [e * 100 for _, e in errors],
                color=LAYOUT_COLOURS[layout],
                linewidth=1.5,
                label=layout,
            )
    style(ax, "Odometry error over a full round trip (T1, robot 1)", "position error (cm)")
    ax.set_xlabel("time (s)", color=MUTED)
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / "pose_error.png")
    plt.close(fig)


def mark_north_and_entrances(ax: Axes, layout) -> None:
    """Label the entrances A and B and add a north arrow to a maze plan.

    The plans are drawn north up and east right, like the layout files and the
    start view of the simulation, so the report figures and the demo agree.

    Args:
        ax: The axes with the maze drawn in metres.
        layout: The maze (gen_maze.Layout).
    """
    gm = experiments.gen_maze
    for i, (row, col, _) in enumerate(gm.start_cells(layout)):
        ex, ey = gm.cell_center_m(layout, row, col)
        ax.text(ex, ey, gm.ENTRANCE_NAMES[i], ha="center", va="center", fontsize=11, fontweight="bold", color=TEXT)
    # North arrow in the top-right corner, just outside the maze.
    x_m = layout.n_cols * layout.cell_size_m / 2 + 0.08
    y_m = layout.n_rows * layout.cell_size_m / 2
    ax.annotate(
        "N",
        xy=(x_m, y_m),
        xytext=(x_m, y_m - 0.25),
        ha="center",
        va="top",
        fontsize=9,
        color=TEXT,
        arrowprops={"arrowstyle": "->", "color": TEXT},
    )


def trajectory_chart(layout_name: str) -> None:
    """Estimated (odometry) vs true path of robot 1 in the first T1 run, over the maze walls."""
    run_id = f"{layout_name}-T1-01"
    scout = experiments.read_csv(RESULTS_DIR / f"scout_{run_id}_r1.csv")
    true = experiments.load_run(RESULTS_DIR / f"true_{run_id}.csv", 1)
    if not scout or not true:
        return
    layout = experiments.load_maze_layout(layout_name)
    gm = experiments.gen_maze
    half = layout.cell_size_m / 2
    fig, ax = plt.subplots(figsize=(6, 6 * layout.n_rows / layout.n_cols), dpi=150)
    for row, line in enumerate(layout.rows):
        for col, char in enumerate(line):
            cx, cy = gm.cell_center_m(layout, row, col)
            if char == gm.WALL_CHAR:
                ax.add_patch(Rectangle((cx - half, cy - half), 2 * half, 2 * half, color="#cfcfcf", linewidth=0))
            elif char == gm.HAZARD_CHAR:
                ax.add_patch(Rectangle((cx - half, cy - half), 2 * half, 2 * half, color="#555555", linewidth=0))
    for cell in gm.cells_with(layout, gm.SURVIVOR_CHAR):
        sx, sy = gm.survivor_position_m(layout, *cell)
        ax.plot(sx, sy, "o", color="#d62728", markersize=6)
    mark_north_and_entrances(ax, layout)
    ax.plot([p[1] for p in true], [p[2] for p in true], color=COLOURS["T1"], linewidth=1.5, label="true path")
    ax.plot(
        [float(r["est_x"]) for r in scout],
        [float(r["est_y"]) for r in scout],
        color=COLOURS["T2"],
        linewidth=1.0,
        linestyle="--",
        label="odometry estimate",
    )
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for side in ax.spines.values():
        side.set_visible(False)
    ax.set_title(
        f"{layout_name}: robot 1 round trip (T1); red = survivors, dark = hazards", color=TEXT, fontsize=10, loc="left"
    )
    ax.legend(frameon=False, fontsize=8, loc="upper left", bbox_to_anchor=(0, -0.01), ncol=2)
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / f"trajectory_{layout_name}.png")
    plt.close(fig)


def sweep_chart(
    rows: list[dict[str, str]],
    prefix: str,
    x_column: str,
    metric: str,
    title: str,
    xlabel: str,
    ylabel: str,
    filename: str,
    fail_y: float | None = None,
) -> None:
    """Line chart of one metric against one varied setting, one line per layout.

    T3 is the reference point of every sweep (its setting is the default), so it is
    included. A point is the mean over the runs with that setting; success is
    counted as 1 and failure as 0, and an empty metric (e.g. no mission time
    because the run failed) is left out of the mean.

    Args:
        rows: Summary rows.
        prefix: Setup name prefix of the sweep, e.g. "V" (plus T3).
        x_column: Summary column of the varied setting, e.g. "cruise_speed_m_s".
        metric: Summary column to plot, or "success".
        title: Chart title.
        xlabel: x axis label.
        ylabel: y axis label.
        filename: PNG name in results/charts/.
        fail_y: If given, a setting where no run has a value (e.g. no run finished)
            is marked with an x at this height instead of being left out silently.
    """
    fig, ax = plt.subplots(figsize=(7, 3.6), dpi=150)
    failed: set[float] = set()
    for layout in LAYOUTS:
        points: dict[float, list[float]] = {}
        for r in rows:
            if r["layout"] == layout and (r["setup"] == "T3" or r["setup"].startswith(prefix)):
                value = (r["success"] == "True") if metric == "success" else r[metric]
                values = points.setdefault(float(r[x_column]), [])
                if value != "":
                    values.append(float(value))
        measured = sorted(x for x, v in points.items() if v)
        if len(measured) > 1:
            ax.plot(
                measured,
                [statistics.fmean(points[x]) for x in measured],
                "o-",
                color=LAYOUT_COLOURS[layout],
                linewidth=1.5,
                markersize=4,
                label=layout,
            )
        failed |= {x for x, v in points.items() if not v}
    if fail_y is not None and failed:
        # One grey mark per setting: the layouts' marks would lie on top of each other.
        ax.plot(
            sorted(failed), [fail_y] * len(failed), "x", color=MUTED, markersize=8, label="no run finished (any maze)"
        )
    style(ax, title, ylabel)
    ax.set_xlabel(xlabel, color=MUTED)
    ax.legend(frameon=False, fontsize=8)
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / filename)
    plt.close(fig)


def odometry_charts(layout: str = "maze_c") -> None:
    """Odometry error against the distance from the start and against the distance driven.

    Uses robot 1 of seed 1 in T3 (no extra noise) and N1-N4, one line per noise
    level. The heading comes from the compass, so it does not drift; position errors
    from systematic causes (wheel scale, compass bias) grow with the displacement
    from the start, random ones roughly with the square root of the distance driven.

    Args:
        layout: The maze to use; maze_c has the longest routes.
    """
    figures = {key: plt.subplots(figsize=(7, 3.6), dpi=150) for key in ("displacement", "driven")}
    for level, setup in enumerate(("T3", "N1", "N2", "N3", "N4")):
        run_id = f"{layout}-{setup}-01"
        scout = experiments.read_csv(RESULTS_DIR / f"scout_{run_id}_r1.csv")
        true = experiments.load_run(RESULTS_DIR / f"true_{run_id}.csv", 1)
        if not scout or not true:
            continue
        start = true[0][1:3]
        errors = experiments.pose_errors(scout, true)
        times = [pose[0] for pose in true]
        true_xy = [experiments.true_xy_at(true, float(r["t"]), times) for r in scout]
        x_values = {
            "displacement": [math.dist(start, xy) for xy in true_xy],
            "driven": [float(r["distance_m"]) for r in scout],
        }
        colour = plt.get_cmap("viridis")(level / 4)
        for key, (_, ax) in figures.items():
            ax.plot(
                x_values[key],
                [e * 100 for _, e in errors],
                ".",
                color=colour,
                markersize=1.5,
                label="no extra noise" if level == 0 else f"noise level {level}",
            )
    labels = {"displacement": "distance from the start (m)", "driven": "distance driven (m)"}
    for key, (fig, ax) in figures.items():
        style(ax, f"Odometry error vs {labels[key].split(' (')[0]} ({layout}, robot 1)", "position error (cm)")
        ax.set_xlabel(labels[key], color=MUTED)
        ax.legend(frameon=False, fontsize=8, markerscale=6)
        fig.tight_layout()
        fig.savefig(CHARTS_DIR / f"odometry_vs_{key}.png")
        plt.close(fig)


def factor_label(factor: float) -> str:
    """Return a gain factor as a readable tick label, e.g. 0.25 -> "0.25×", 2.0 -> "2×"."""
    return f"{factor:g}×"


def gain_sweep_chart(rows: list[dict[str, str]], layouts: tuple[str, ...] = ("maze_b", "maze_c")) -> None:
    """Wall-gap spread against the P gain (K*) and the heading/damping gain (H*), T3R = x1.

    One panel per gain; the other gain stays at x1. A point is the mean over all
    seeds of that setting (2-5; more near the pass/fail boundary) with a bar of
    +-1 std, one colour per maze. The label above it is the number of runs that
    succeeded, because a low spread is worthless if the run fails; a point where
    a run failed is drawn as an x (in the maze's colour, so the mazes stay apart).

    Args:
        rows: Summary rows.
        layouts: The mazes of the sweep, drawn side by side at each factor.
    """
    import run_experiments  # pyright: ignore[reportMissingImports]  # on sys.path through experiments

    fig, axes = plt.subplots(1, 2, figsize=(8.5, 3.8), dpi=150)
    titles = {"K": "P gain on the IR error", "H": "Heading (damping) gain"}
    offset = 0.24  # x shift between the mazes at one factor, wide enough for the labels
    for ax, prefix in zip(axes, ("K", "H")):
        factors = sorted((*run_experiments.GAIN_FACTORS[prefix], 1.0))
        names = {f: ("T3R" if f == 1.0 else f"{prefix}{round(f * 100):03d}") for f in factors}
        for j, layout in enumerate(layouts):
            dx = (j - (len(layouts) - 1) / 2) * offset
            for k, factor in enumerate(factors):
                runs = [r for r in rows if r["setup"] == names[factor] and r["layout"] == layout]
                gaps = [float(r["gap_std_cm"]) for r in runs if r["gap_std_cm"]]
                if not runs or not gaps:
                    continue
                mean = statistics.fmean(gaps)
                std = statistics.stdev(gaps) if len(gaps) > 1 else 0.0
                ok = sum(r["success"] == "True" for r in runs)
                colour = LAYOUT_COLOURS[layout]
                marker = "o" if ok == len(runs) else "x"
                ax.errorbar(
                    k + dx,
                    mean,
                    yerr=std,
                    fmt=marker,
                    color=colour,
                    ecolor=TEXT,
                    elinewidth=1,
                    capsize=2,
                    markersize=4 if marker == "o" else 6,
                    markeredgewidth=1.5,
                    label=layout if k == len(factors) - 1 else None,
                )
                ax.text(k + dx, mean + std, f"{ok}/{len(runs)}", ha="center", va="bottom", fontsize=5.5, color=colour)
        ax.set_xticks(range(len(factors)), [factor_label(f) for f in factors])
        ax.set_xlabel("gain factor (1× = default)", color=MUTED)
        style(ax, titles[prefix], "gap std (cm)")
        ax.set_ylim(bottom=0)
        ax.margins(y=0.15)  # room for the labels above the highest point
    axes[0].legend(frameon=False, fontsize=8, loc="upper center")
    fig.suptitle(
        "Wall-gap spread vs controller gains (noise 1 + start offsets; 2-3 seeds per point, "
        "5 at the damping boundary and at 1×)\nlabel = runs succeeded; x = a run failed",
        fontsize=8,
        color=MUTED,
    )
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / "gain_sweep.png", bbox_inches="tight")
    plt.close(fig)


def survivors_known_by_both(run_id: str, n_survivors: int) -> float:
    """Share (0..1) of a run's survivors that both robots know at the end of their logs.

    Each robot's last log row gives survivors_found: the survivors it saw plus
    those it received by radio. The smaller of the two counts is what both know.

    Args:
        run_id: Run id, e.g. "maze_a-L50-02".
        n_survivors: Number of survivors in the maze.

    Returns:
        The share known by both robots, or 0 if a log is missing.
    """
    counts = []
    for robot in (1, 2):
        log = experiments.read_csv(RESULTS_DIR / f"scout_{run_id}_r{robot}.csv")
        if not log:
            return 0.0
        counts.append(int(log[-1]["survivors_found"]))
    return min(counts) / n_survivors


def radio_loss_chart(rows: list[dict[str, str]]) -> None:
    """Mission time and shared survivor knowledge against the radio message drop rate (T3R = 0 %).

    Left: mean mission time (finished runs) +- std per maze, labelled with the
    runs that succeeded (every robot DONE, every survivor reported by either
    robot, full coverage). Right: share of the survivors that both robots know at
    the end. A survivor message is sent once, while the status message repeats
    every STATUS_PERIOD_S, so loss hits the shared survivor list first. The title
    says in how many runs the wait timeout at the other entrance fired.

    Args:
        rows: Summary rows.
    """
    sys.path.insert(0, str(ROOT / "controllers" / "scout"))
    import config as scout_config  # pyright: ignore[reportMissingImports]  # the timeout value

    rates = {0: "T3R", 25: "L25", 50: "L50", 90: "L90"}
    fig, axes = plt.subplots(1, 2, figsize=(8, 3.4), dpi=150)
    width = 0.8 / len(LAYOUTS)
    n_runs = n_timeouts = 0
    for j, layout in enumerate(LAYOUTS):
        times_x, means, stds, shares = [], [], [], []
        for k, setup in enumerate(rates.values()):
            # Seeds 1-3 only, so T3R (5 seeds) is compared with the same seeds as the L runs.
            runs = [r for r in rows if r["setup"] == setup and r["layout"] == layout and int(r["seed"]) <= 3]
            if not runs:
                continue
            x = k + (j - 1) * width
            times = [float(r["time_s"]) for r in runs if r["time_s"]]
            ok = sum(r["success"] == "True" for r in runs)
            if times:
                times_x.append(x)
                means.append(statistics.fmean(times))
                stds.append(statistics.stdev(times) if len(times) > 1 else 0.0)
                axes[0].text(
                    x, means[-1] + stds[-1] + 2, f"{ok}/{len(runs)}", ha="center", va="bottom", fontsize=6, color=TEXT
                )
            n_runs += len(runs)
            n_timeouts += sum(
                bool(r["wait_partner_s"]) and float(r["wait_partner_s"]) >= scout_config.WAIT_PARTNER_TIMEOUT_S - 0.1
                for r in runs
            )
            known = [survivors_known_by_both(r["run_id"], int(r["n_survivors"])) for r in runs]
            shares.append((x, 100 * statistics.fmean(known)))
        axes[0].bar(
            times_x,
            means,
            width * 0.92,
            yerr=stds,
            color=LAYOUT_COLOURS[layout],
            label=layout,
            error_kw={"ecolor": TEXT, "elinewidth": 1, "capsize": 2.5},
        )
        axes[1].bar([x for x, _ in shares], [v for _, v in shares], width * 0.92, color=LAYOUT_COLOURS[layout])
        for x, v in shares:
            axes[1].text(x, v + 1, f"{v:.0f}", ha="center", va="bottom", fontsize=6, color=TEXT)
    for ax in axes:
        ax.set_xticks(range(len(rates)), [f"{r} %" for r in rates])
        ax.set_xlabel("received radio messages dropped", color=MUTED)
    style(axes[0], "Mission time (label = runs succeeded)", "seconds")
    style(axes[1], "Survivors known by both robots", "% of survivors")
    axes[1].set_ylim(0, 110)
    fig.suptitle(
        f"Radio message loss (T3R + L*, seeds 1-3); wait timeout fired in {n_timeouts} of {n_runs} runs",
        fontsize=9,
        color=MUTED,
    )
    axes[0].legend(frameon=False, fontsize=8, ncol=3, loc="upper left", bbox_to_anchor=(0, -0.2))
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / "radio_loss.png", bbox_inches="tight")
    plt.close(fig)


def main() -> int:
    """Draw every chart from results/summary.csv and the raw logs."""
    summary = RESULTS_DIR / "summary.csv"
    if not summary.exists():
        print("results/summary.csv is missing; run analysis/experiments.py first")
        return 1
    with summary.open(newline="", encoding="utf-8") as file:
        rows = list(csv.DictReader(file))
    CHARTS_DIR.mkdir(exist_ok=True)
    grouped_bars(
        rows,
        "time_s",
        "Mission time, noise-free reference (T1-T8)",
        "seconds",
        "mission_time.png",
        limit=experiments.TIME_LIMIT_S,
    )
    # The main dataset of the report: T1R-T8R (noise level 1 + start offsets). mission_time.png
    # above stays on the noise-free T1-T8 as the reference.
    realistic = tuple(f"{s}R" for s in SETUPS)
    grouped_bars(
        rows,
        "time_all_survivors_s",
        "Time until every survivor is reported (T1R-T8R)",
        "seconds",
        "time_all_survivors.png",
        setups=realistic,
        values_on_bars=True,
    )
    grouped_bars(
        rows,
        "time_full_coverage_s",
        "Time until every corridor cell is visited (T1R-T8R)",
        "seconds",
        "time_full_coverage.png",
        setups=realistic,
        values_on_bars=True,
    )
    grouped_bars(
        rows,
        "distance_total_m",
        "Total distance driven by all robots (T1R-T8R)",
        "metres",
        "distance.png",
        setups=realistic,
        values_on_bars=True,
    )
    wall_gap_chart(rows)
    staggered_start_chart(rows)
    pose_error_chart()
    for layout in LAYOUTS:
        trajectory_chart(layout)
    sweep_chart(
        rows,
        "V",
        "cruise_speed_m_s",
        "time_s",
        "Mission time vs cruise speed (T3 + V*)",
        "cruise speed (m/s)",
        "seconds (finished runs)",
        "speed_time.png",
        fail_y=experiments.TIME_LIMIT_S,
    )
    sweep_chart(
        rows,
        "V",
        "cruise_speed_m_s",
        "gap_std_cm",
        "Spread of the wall gap vs cruise speed",
        "cruise speed (m/s)",
        "gap std (cm)",
        "speed_gap_std.png",
    )
    sweep_chart(
        rows,
        "V",
        "cruise_speed_m_s",
        "min_clearance_cm",
        "Closest approach to a wall vs cruise speed",
        "cruise speed (m/s)",
        "min clearance (cm)",
        "speed_clearance.png",
    )
    sweep_chart(
        rows,
        "W",
        "right_target_ir",
        "gap_mean_cm",
        "Mean wall gap vs setpoint (T3 + W*)",
        "right IR setpoint (raw reading)",
        "gap mean (cm)",
        "setpoint_gap.png",
    )
    sweep_chart(
        rows,
        "G",
        "p_gain",
        "gap_std_cm",
        "Spread of the wall gap vs P gain (T3 + G*)",
        "P gain (m/s per IR count)",
        "gap std (cm)",
        "gain_gap_std.png",
    )
    sweep_chart(
        rows,
        "N",
        "noise_level",
        "success",
        "Success rate vs extra sensor noise (T3 = level 0)",
        "noise level",
        "success rate",
        "noise_success.png",
    )
    sweep_chart(
        rows,
        "N",
        "noise_level",
        "final_pose_error_m",
        "Odometry error at the finish vs sensor noise",
        "noise level",
        "final position error (m)",
        "noise_final_error.png",
    )
    odometry_charts()
    # Extended experiments on the realistic setups (noise level 1 + start offsets).
    # T7R is left out for the same reason as T7 (each seed is another start delay).
    grouped_bars(
        rows,
        "time_s",
        "Mission time (T1R-T8R: noise level 1 + start offsets, mean of 5 seeds; no T7R)",
        "seconds",
        "mission_time_realistic.png",
        limit=experiments.TIME_LIMIT_S,
        setups=tuple(f"{s}R" for s in SETUPS),
        values_on_bars=True,
    )
    gain_sweep_chart(rows)
    radio_loss_chart(rows)
    print(f"charts written to {CHARTS_DIR.relative_to(ROOT)}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
