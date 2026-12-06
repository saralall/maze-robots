"""Charts of the scout experiments for the report, one chart per PNG in results/charts/.

Reads results/summary.csv (from analysis/experiments.py) and a few raw run logs:

    mission_time.png            mission time per layout and setup, noise-free reference T1-T8
    mission_time_realistic.png  mission time of T1R-T8R (the main dataset), values on the bars
    time_all_survivors.png      time until every survivor was reported (T1R-T8R)
    time_full_coverage.png      time until every corridor cell was visited (T1R-T8R)
    distance.png                total distance driven by all robots (T1R-T8R)
    wall_gap_mean.png, wall_gap_std.png
                                right-wall gap while hugging, P (T3R) vs bang-bang (T4R)
    staggered_start.png         mission time vs robot 2's start delay (T3R at 0 s, T7R)
    pose_error.png              odometry error over time, one T1 run per layout (T5)
    trajectory_<layout>.png     estimated vs true path of robot 1 in one T1 run
    speed_time.png, speed_gap_std.png, speed_clearance.png      speed sweep (T3 + V*)
    setpoint_gap.png, gain_gap_std.png      wall setpoint (T3 + W*) and P gain (T3 + G*)
    noise_success.png, noise_final_error.png      extra sensor noise (T3 = level 0, N1-N4)
    odometry_vs_displacement.png, odometry_vs_driven.png
                                odometry error against the distance from the start and driven
    gain_sweep_p.png, gain_sweep_damping.png
                                wall-gap spread vs P gain (K*) and damping gain (H*), T3R = x1
    radio_loss_time.png, radio_loss_shared.png
                                mission time and survivors known by both robots vs radio loss

Colours come from seaborn's colour-blind palette; a setup or a maze keeps its colour in
every chart.

Usage:
    uv run python analysis/plots.py
"""

import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # draw to files only, no window
import matplotlib.pyplot as plt  # must come after choosing the backend
import pandas as pd
import seaborn as sns
from matplotlib.axes import Axes
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "analysis"))
sys.path.insert(0, str(ROOT / "controllers" / "scout"))

import experiments  # pyright: ignore[reportMissingImports]
from experiments import gen_maze, run_experiments  # pyright: ignore[reportMissingImports]

import config as scout_config  # pyright: ignore[reportMissingImports]  # found via the sys.path lines above

RESULTS_DIR = ROOT / "results"
CHARTS_DIR = RESULTS_DIR / "charts"
LAYOUTS = ("maze_a", "maze_b", "maze_c")
# T7 is left out of the bar charts: its five runs have five different start delays, so
# one bar would mix a chosen setting with run-to-run spread (staggered_start.png has it).
SETUPS = ("T1", "T2", "T3", "T4", "T6", "T8")
SETUP_LABELS = {
    "T1": "T1 one robot",
    "T2": "T2 two, no radio",
    "T3": "T3 two, radio",
    "T4": "T4 radio, bang-bang",
    "T6": "T6 partner failed",
    "T8": "T8 partner fails at 40 s",
}
PALETTE = sns.color_palette("colorblind")
# Blue, orange, green, yellow, pink, grey: as far apart as the palette allows.
COLOURS: dict[str, tuple[float, float, float]] = dict(
    zip(SETUPS, (PALETTE[i] for i in (0, 1, 2, 8, 6, 7)), strict=True)
)
LAYOUT_COLOURS: dict[str, tuple[float, float, float]] = dict(zip(LAYOUTS, PALETTE, strict=False))
TEXT, MUTED = "#222222", "#666666"


def save(fig: Figure, ax: Axes, title: str, ylabel: str, filename: str, xlabel: str = "") -> None:
    ax.set_title(title, color=TEXT, fontsize=11, loc="left")
    ax.set_ylabel(ylabel)
    ax.set_xlabel(xlabel)
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / filename, bbox_inches="tight")
    plt.close(fig)


def new_chart(width: float = 7, height: float = 3.6) -> tuple[Figure, Axes]:
    return plt.subplots(figsize=(width, height), dpi=150)


def grouped_bars(
    summary: pd.DataFrame,
    metric: str,
    title: str,
    ylabel: str,
    filename: str,
    limit: float | None = None,
    setups: tuple[str, ...] = SETUPS,
    values_on_bars: bool = False,
) -> None:
    """Layouts on the x axis, one bar per setup: the mean of the runs that have the metric."""
    runs = summary[summary["setup"].isin(setups)]
    stats = (
        runs.groupby(["setup", "layout"])
        .agg(mean=(metric, "mean"), ok=("success", "sum"), runs=("success", "size"))
        .dropna()
        .reset_index()
    )
    fig, ax = new_chart(7, 3.8)
    width = 0.8 / len(setups)
    for i, setup in enumerate(setups):
        base = setup.removesuffix("R")
        rows = stats[stats["setup"] == setup]
        for k, (layout, mean, ok, n_runs) in enumerate(rows[["layout", "mean", "ok", "runs"]].itertuples(index=False)):
            x = LAYOUTS.index(layout) + (i - (len(setups) - 1) / 2) * width
            # No error bars: the spread between seeds is under 3 s and would be invisible
            # at this scale; the report tables give it.
            ax.bar(x, mean, width * 0.92, color=COLOURS[base], label=SETUP_LABELS[base] if k == 0 else None)
            if values_on_bars:
                note = "" if ok == n_runs else f"{ok:.0f}/{n_runs:.0f} ok\n"  # the mean is of finished runs
                value = f"{mean:.0f}" if mean >= 100 else f"{mean:.1f}"
                ax.annotate(
                    f"{note}{value}",
                    (x, mean),
                    xytext=(0, 2),
                    textcoords="offset points",
                    ha="center",
                    va="bottom",
                    fontsize=5.5,
                    zorder=3,
                    bbox={"facecolor": "white", "edgecolor": "none", "pad": 0.3},
                )
    if limit is not None:
        if values_on_bars:
            ax.set_ylim(top=limit * 1.15)  # room for the values above bars near the limit
        ax.axhline(limit, color=MUTED, linestyle="--", linewidth=1)
        x_text, align = (-0.45, "left") if values_on_bars else (len(LAYOUTS) - 0.55, "right")
        ax.text(x_text, limit, "time limit", va="bottom", ha=align, color=MUTED, fontsize=8)
    ax.set_xlim(-0.5, len(LAYOUTS) - 0.5)
    ax.set_xticks(range(len(LAYOUTS)), LAYOUTS)
    ax.legend(frameon=False, fontsize=8, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.1))
    save(fig, ax, title, ylabel, filename)


def wall_gap_charts(summary: pd.DataFrame, pair: tuple[str, str] = ("T3R", "T4R")) -> None:
    """Mean and spread of the hugging gap, P vs bang-bang, per layout: two charts."""
    labels = {pair[0]: f"P control ({pair[0]})", pair[1]: f"bang-bang ({pair[1]})"}
    runs = summary[summary["setup"].isin(pair)].assign(control=lambda d: d["setup"].map(labels))
    for metric, title, filename in (
        ("gap_mean_cm", "Mean right-wall gap", "wall_gap_mean.png"),
        ("gap_std_cm", "Right-wall gap variation (std)", "wall_gap_std.png"),
    ):
        fig, ax = new_chart(5, 3.4)
        sns.barplot(
            data=runs,
            x="layout",
            y=metric,
            hue="control",
            order=LAYOUTS,
            hue_order=list(labels.values()),
            palette=[COLOURS[s.removesuffix("R")] for s in pair],
            errorbar=None,
            ax=ax,
        )
        ax.legend(frameon=False, fontsize=8, ncol=2, loc="upper left", bbox_to_anchor=(0, -0.12))
        save(fig, ax, title, "cm", filename)


def staggered_start_chart(summary: pd.DataFrame, base: str = "T3R", staggered: str = "T7R") -> None:
    """Mission time against robot 2's start delay, one line per layout (T3R is the 0 s point)."""
    fig, ax = new_chart()
    for layout in LAYOUTS:
        runs = summary[(summary["layout"] == layout) & summary["time_s"].notna()]
        zero = runs.loc[runs["setup"] == base, "time_s"]
        points = runs.loc[runs["setup"] == staggered, ["robot2_delay_s", "time_s"]]
        if len(zero):
            points = pd.concat([points, pd.DataFrame({"robot2_delay_s": [0.0], "time_s": [zero.mean()]})])
        points = points.sort_values("robot2_delay_s")
        if len(points):
            ax.plot(points["robot2_delay_s"], points["time_s"], "o-", color=LAYOUT_COLOURS[layout], label=layout)
    ax.legend(frameon=False, fontsize=8)
    title = f"Mission time when robot 2 starts late ({base} = 0 s, {staggered})"
    save(fig, ax, title, "mission time (s)", "staggered_start.png", "robot 2 start delay (s)")


def load_robot_1(run_id: str) -> tuple[pd.DataFrame, list]:
    """Robot 1's scout log and true poses of one run."""
    scout = experiments.read_csv(RESULTS_DIR / f"scout_{run_id}_r1.csv")
    return scout, experiments.load_run(RESULTS_DIR / f"true_{run_id}.csv", 1)


def pose_error_chart() -> None:
    """Odometry position error over time, robot 1 in the first T1 run of each layout."""
    fig, ax = new_chart()
    for layout in LAYOUTS:
        scout, true = load_robot_1(f"{layout}-T1-01")
        errors = experiments.pose_errors(scout, true) if not scout.empty else []
        if errors:
            ax.plot([t for t, _ in errors], [e * 100 for _, e in errors], color=LAYOUT_COLOURS[layout], label=layout)
    ax.legend(frameon=False, fontsize=8)
    title = "Odometry error over a full round trip (T1, robot 1)"
    save(fig, ax, title, "position error (cm)", "pose_error.png", "time (s)")


def draw_maze(ax: Axes, layout: "gen_maze.Layout", survivors: bool = True) -> None:
    """Walls, hazards, survivors, entrance letters and a north arrow (north up, as in the layouts)."""
    half = layout.cell_size_m / 2
    shades = {gen_maze.WALL_CHAR: "#cfcfcf", gen_maze.HAZARD_CHAR: "#555555"}
    for row, line in enumerate(layout.rows):
        for col, char in enumerate(line):
            if char in shades:
                cx, cy = gen_maze.cell_center_m(layout, row, col)
                ax.add_patch(Rectangle((cx - half, cy - half), 2 * half, 2 * half, color=shades[char], linewidth=0))
    for cell in gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR) if survivors else []:
        ax.plot(*gen_maze.survivor_position_m(layout, *cell), "o", color="#d62728", markersize=6)
    for i, (row, col, _) in enumerate(gen_maze.start_cells(layout)):
        ex, ey = gen_maze.cell_center_m(layout, row, col)
        ax.text(ex, ey, gen_maze.ENTRANCE_NAMES[i], ha="center", va="center", fontsize=11, fontweight="bold")
    x_m = layout.n_cols * layout.cell_size_m / 2 + 0.08
    y_m = layout.n_rows * layout.cell_size_m / 2
    ax.annotate(
        "N",
        xy=(x_m, y_m),
        xytext=(x_m, y_m - 0.25),
        ha="center",
        va="top",
        annotation_clip=False,
        arrowprops={"arrowstyle": "->", "color": TEXT},
    )
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for side in ax.spines.values():
        side.set_visible(False)


def trajectory_chart(layout_name: str) -> None:
    """Estimated (odometry) vs true path of robot 1 in the first T1 run, over the maze."""
    scout, true = load_robot_1(f"{layout_name}-T1-01")
    if scout.empty or not true:
        return
    layout = experiments.load_maze_layout(layout_name)
    fig, ax = plt.subplots(figsize=(6, 6 * layout.n_rows / layout.n_cols), dpi=150)
    draw_maze(ax, layout)
    ax.plot([p[1] for p in true], [p[2] for p in true], color=PALETTE[0], linewidth=1.5, label="true path")
    ax.plot(scout["est_x"], scout["est_y"], color=PALETTE[1], linewidth=1.0, linestyle="--", label="odometry estimate")
    ax.legend(frameon=False, fontsize=8, loc="upper left", bbox_to_anchor=(0, -0.01), ncol=2)
    title = f"{layout_name}: robot 1 round trip (T1); red = survivors, dark = hazards"
    ax.set_title(title, color=TEXT, fontsize=10, loc="left")
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / f"trajectory_{layout_name}.png")
    plt.close(fig)


def sweep_chart(
    summary: pd.DataFrame,
    prefix: str,
    x_column: str,
    metric: str,
    title: str,
    xlabel: str,
    ylabel: str,
    filename: str,
    fail_y: float | None = None,
) -> None:
    """One metric against one varied setting, one line per layout; T3 is the default point.

    A point is the mean over the runs with that setting (success counts as 1); an empty
    metric (no mission time because the run failed) is left out of the mean.
    """
    runs = summary[(summary["setup"] == "T3") | summary["setup"].str.startswith(prefix)].copy()
    runs["value"] = runs["success"].astype(float) if metric == "success" else runs[metric]
    means = runs.groupby(["layout", x_column])["value"].mean().reset_index()
    fig, ax = new_chart()
    for layout in LAYOUTS:
        line = means[(means["layout"] == layout) & means["value"].notna()]
        if len(line) > 1:
            ax.plot(line[x_column], line["value"], "o-", color=LAYOUT_COLOURS[layout], markersize=4, label=layout)
    failed = sorted(means.loc[means["value"].isna(), x_column].unique())
    if fail_y is not None and failed:
        # One grey mark per setting: the layouts' marks would lie on top of each other.
        ax.plot(failed, [fail_y] * len(failed), "x", color=MUTED, markersize=8, label="no run finished (any maze)")
    ax.legend(frameon=False, fontsize=8)
    save(fig, ax, title, ylabel, filename, xlabel)


def odometry_charts(layout: str = "maze_c") -> None:
    """Odometry error against the distance from the start and against the distance driven.

    Robot 1 of seed 1 in T3 (no extra noise) and N1-N4. The heading comes from the compass
    and does not drift, so systematic errors (wheel scale, compass bias) grow with the
    displacement from the start, random ones roughly with the square root of the distance.
    """
    charts = {key: new_chart() for key in ("displacement", "driven")}
    for level, setup in enumerate(("T3", "N1", "N2", "N3", "N4")):
        scout, true = load_robot_1(f"{layout}-{setup}-01")
        if scout.empty or not true:
            continue
        errors_cm = [e * 100 for _, e in experiments.pose_errors(scout, true)]
        times = [pose[0] for pose in true]
        true_xy = [experiments.true_xy_at(true, t, times) for t in scout["t"]]
        x_values = {"displacement": [math.dist(true[0][1:3], xy) for xy in true_xy], "driven": scout["distance_m"]}
        label = "no extra noise" if level == 0 else f"noise level {level}"
        for key, (_, ax) in charts.items():
            ax.plot(x_values[key], errors_cm, ".", color=PALETTE[level], markersize=1.5, label=label)
    labels = {"displacement": "distance from the start (m)", "driven": "distance driven (m)"}
    for key, (fig, ax) in charts.items():
        ax.legend(frameon=False, fontsize=8, markerscale=6)
        title = f"Odometry error vs {labels[key].split(' (')[0]} ({layout}, robot 1)"
        save(fig, ax, title, "position error (cm)", f"odometry_vs_{key}.png", labels[key])


def gain_sweep_charts(summary: pd.DataFrame, layouts: tuple[str, ...] = ("maze_b", "maze_c")) -> None:
    """Wall-gap spread against the P gain (K*) and the damping gain (H*), T3R = x1: two charts.

    A point is the mean over the seeds of that setting with a bar of +-1 std; the label is
    the number of runs that succeeded (a low spread is worthless if the run fails), and a
    point where a run failed is drawn as an x.
    """
    for prefix, title, filename in (
        ("K", "Wall-gap spread vs P gain on the IR error", "gain_sweep_p.png"),
        ("H", "Wall-gap spread vs heading (damping) gain", "gain_sweep_damping.png"),
    ):
        factors = sorted((*run_experiments.GAIN_FACTORS[prefix], 1.0))
        names = {("T3R" if f == 1.0 else f"{prefix}{round(f * 100):03d}"): k for k, f in enumerate(factors)}
        runs = summary[summary["setup"].isin(names) & summary["layout"].isin(layouts)]
        stats = (
            runs.groupby(["layout", "setup"])
            .agg(
                mean=("gap_std_cm", "mean"), std=("gap_std_cm", "std"), ok=("success", "sum"), runs=("success", "size")
            )
            .reset_index()
            .dropna(subset=["mean"])
            .fillna({"std": 0.0})
        )
        fig, ax = new_chart(6, 3.8)
        for j, layout in enumerate(layouts):
            dx = (j - (len(layouts) - 1) / 2) * 0.24
            rows = stats[stats["layout"] == layout]
            for setup, mean, std, ok, n_runs in rows[["setup", "mean", "std", "ok", "runs"]].itertuples(index=False):
                x = names[setup] + dx
                all_ok = ok == n_runs
                ax.errorbar(
                    x,
                    mean,
                    yerr=std,
                    fmt="o" if all_ok else "x",
                    color=LAYOUT_COLOURS[layout],
                    ecolor=TEXT,
                    elinewidth=1,
                    capsize=2,
                    markeredgewidth=1.5,
                    label=layout if setup == "T3R" else None,
                )
                label = f"{ok:.0f}/{n_runs:.0f}"
                ax.text(x, mean + std, label, ha="center", va="bottom", fontsize=5.5, color=LAYOUT_COLOURS[layout])
        ax.set_xticks(range(len(factors)), [f"{f:g}×" for f in factors])
        ax.set_ylim(bottom=0)
        ax.margins(y=0.15)
        ax.legend(frameon=False, fontsize=8, loc="upper center")
        save(fig, ax, f"{title}\nlabel = runs succeeded; x = a run failed", "gap std (cm)", filename, "gain factor")


def survivors_known_by_both(run_id: str, n_survivors: int) -> float:
    """Share (0..1) of the survivors both robots know at the end (the smaller final count)."""
    logs = [experiments.read_csv(RESULTS_DIR / f"scout_{run_id}_r{robot}.csv") for robot in (1, 2)]
    if any(log.empty for log in logs):
        return 0.0
    return min(int(log["survivors_found"].iloc[-1]) for log in logs) / n_survivors


def radio_loss_charts(summary: pd.DataFrame) -> None:
    """Mission time and shared survivor knowledge against the radio drop rate (T3R = 0 %).

    Seeds 1-3 only, so T3R (5 seeds) is compared on the same seeds as the L runs. A survivor
    message is sent once while the status repeats every second, so loss hits the shared
    survivor list first. The title says how often the wait timeout fired.
    """
    rates = {"T3R": 0, "L25": 25, "L50": 50, "L90": 90}
    runs = summary[summary["setup"].isin(rates) & (summary["seed"] <= 3)].copy()
    runs["drop_pct"] = runs["setup"].map(rates)
    runs["known_pct"] = [100 * survivors_known_by_both(r, n) for r, n in zip(runs["run_id"], runs["n_survivors"])]
    timeouts = int((runs["wait_partner_s"] >= scout_config.WAIT_PARTNER_TIMEOUT_S - 0.1).sum())
    note = f"(T3R + L*, seeds 1-3; wait timeout fired in {timeouts} of {len(runs)} runs)"
    width = 0.8 / len(LAYOUTS)
    xs = {rate: k for k, rate in enumerate(rates.values())}

    fig, ax = new_chart(6, 3.6)
    stats = runs.groupby(["layout", "drop_pct"]).agg(
        mean=("time_s", "mean"), std=("time_s", "std"), ok=("success", "sum"), runs=("success", "size")
    )
    for j, layout in enumerate(LAYOUTS):
        part = stats.loc[layout] if layout in stats.index.get_level_values(0) else stats.iloc[:0]
        x = [xs[rate] + (j - 1) * width for rate in part.index]
        std = part["std"].fillna(0.0)
        ax.bar(x, part["mean"], width * 0.92, yerr=std, color=LAYOUT_COLOURS[layout], label=layout, capsize=2.5)
        for xi, mean, s, ok, n in zip(x, part["mean"], std, part["ok"], part["runs"]):
            ax.text(xi, mean + s + 2, f"{ok:.0f}/{n:.0f}", ha="center", va="bottom", fontsize=6)
    ax.set_xticks(range(len(rates)), [f"{r} %" for r in rates.values()])
    ax.legend(frameon=False, fontsize=8, ncol=3, loc="upper left", bbox_to_anchor=(0, -0.2))
    title = f"Mission time vs radio message loss (label = runs succeeded)\n{note}"
    save(fig, ax, title, "seconds", "radio_loss_time.png", "received radio messages dropped")

    fig, ax = new_chart(6, 3.6)
    sns.barplot(
        data=runs,
        x="drop_pct",
        y="known_pct",
        hue="layout",
        hue_order=LAYOUTS,
        palette=LAYOUT_COLOURS,
        errorbar=None,
        ax=ax,
    )
    for bars in ax.containers:
        ax.bar_label(bars, fmt="%.0f", fontsize=6)  # pyright: ignore[reportArgumentType]
    ax.set_xticks(range(len(rates)), [f"{r} %" for r in rates.values()])
    ax.set_ylim(0, 110)
    ax.legend(frameon=False, fontsize=8, ncol=3, loc="upper left", bbox_to_anchor=(0, -0.2))
    title = f"Survivors known by both robots vs radio message loss\n{note}"
    save(fig, ax, title, "% of survivors", "radio_loss_shared.png", "received radio messages dropped")


def main() -> int:
    summary = experiments.read_csv(RESULTS_DIR / "summary.csv")
    if summary.empty:
        print("results/summary.csv is missing; run analysis/experiments.py first")
        return 1
    sns.set_theme(style="ticks", palette="colorblind")
    CHARTS_DIR.mkdir(exist_ok=True)
    limit = experiments.TIME_LIMIT_S
    realistic = tuple(f"{s}R" for s in SETUPS)  # the main dataset of the report
    grouped_bars(summary, "time_s", "Mission time, noise-free reference (T1-T8)", "seconds", "mission_time.png", limit)
    grouped_bars(
        summary,
        "time_s",
        "Mission time (T1R-T8R: noise level 1 + start offsets, mean of 5 seeds; no T7R)",
        "seconds",
        "mission_time_realistic.png",
        limit,
        realistic,
        values_on_bars=True,
    )
    for metric, title, ylabel, filename in (
        (
            "time_all_survivors_s",
            "Time until every survivor is reported (T1R-T8R)",
            "seconds",
            "time_all_survivors.png",
        ),
        (
            "time_full_coverage_s",
            "Time until every corridor cell is visited (T1R-T8R)",
            "seconds",
            "time_full_coverage.png",
        ),
        ("distance_total_m", "Total distance driven by all robots (T1R-T8R)", "metres", "distance.png"),
    ):
        grouped_bars(summary, metric, title, ylabel, filename, setups=realistic, values_on_bars=True)
    wall_gap_charts(summary)
    staggered_start_chart(summary)
    pose_error_chart()
    for layout in LAYOUTS:
        trajectory_chart(layout)
    speed = ("V", "cruise_speed_m_s")
    sweep_chart(
        summary,
        *speed,
        "time_s",
        "Mission time vs cruise speed (T3 + V*)",
        "cruise speed (m/s)",
        "seconds (finished runs)",
        "speed_time.png",
        fail_y=limit,
    )
    sweep_chart(
        summary,
        *speed,
        "gap_std_cm",
        "Spread of the wall gap vs cruise speed",
        "cruise speed (m/s)",
        "gap std (cm)",
        "speed_gap_std.png",
    )
    sweep_chart(
        summary,
        *speed,
        "min_clearance_cm",
        "Closest approach to a wall vs cruise speed",
        "cruise speed (m/s)",
        "min clearance (cm)",
        "speed_clearance.png",
    )
    sweep_chart(
        summary,
        "W",
        "right_target_ir",
        "gap_mean_cm",
        "Mean wall gap vs setpoint (T3 + W*)",
        "right IR setpoint (raw reading)",
        "gap mean (cm)",
        "setpoint_gap.png",
    )
    sweep_chart(
        summary,
        "G",
        "p_gain",
        "gap_std_cm",
        "Spread of the wall gap vs P gain (T3 + G*)",
        "P gain (m/s per IR count)",
        "gap std (cm)",
        "gain_gap_std.png",
    )
    sweep_chart(
        summary,
        "N",
        "noise_level",
        "success",
        "Success rate vs extra sensor noise (T3 = level 0)",
        "noise level",
        "success rate",
        "noise_success.png",
    )
    sweep_chart(
        summary,
        "N",
        "noise_level",
        "final_pose_error_m",
        "Odometry error at the finish vs sensor noise",
        "noise level",
        "final position error (m)",
        "noise_final_error.png",
    )
    odometry_charts()
    gain_sweep_charts(summary)
    radio_loss_charts(summary)
    print(f"charts written to {CHARTS_DIR.relative_to(ROOT)}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
