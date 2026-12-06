"""Charts of the scout experiments for the report, one chart per PNG in results/charts/.

Reads results/summary.csv (from analysis/experiments.py) and one run's raw logs per maze:

    teamwork_time.png     time to find every survivor and mission time: one robot, two without and with radio
    steering_gap.png      spread of the right-wall gap, smooth (PD) vs simple (bang-bang) steering
    odometry_path.png     estimated vs true path of robot 1 on a full round trip (maze_c)
    odometry_error.png    odometry error against the distance driven, one round trip per maze

Colours come from seaborn's colour-blind palette.

Usage:
    uv run python analysis/plots.py
"""

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # draw to files only, no window
import matplotlib.pyplot as plt  # must come after choosing the backend
import pandas as pd
import seaborn as sns
from matplotlib.axes import Axes
from matplotlib.figure import Figure
from matplotlib.patches import Patch, Rectangle

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "analysis"))

import experiments  # found via the sys.path line above
from experiments import gen_maze

RESULTS_DIR = ROOT / "results"
CHARTS_DIR = RESULTS_DIR / "charts"
LAYOUTS = ("maze_a", "maze_b", "maze_c")
TEAMWORK = {"T1R": "one robot", "T2R": "two robots, no radio", "T3R": "two robots with radio"}
STEERING = {"T3R": "smooth (PD)", "T4R": "simple (bang-bang)"}
ROUND_TRIP = "T1R"  # robot 1 alone drives the whole round trip from A back to A
PALETTE = sns.color_palette("colorblind")
LAYOUT_COLOURS: dict[str, tuple[float, float, float]] = dict(zip(LAYOUTS, PALETTE, strict=False))
TEXT, MUTED = "#222222", "#666666"


def save(fig: Figure, ax: Axes, title: str, ylabel: str, filename: str, xlabel: str = "") -> None:
    ax.set_title(title, color=TEXT, fontsize=11, loc="left")
    ax.set_ylabel(ylabel)
    ax.set_xlabel(xlabel)
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / filename, bbox_inches="tight")
    plt.close(fig)


def teamwork_chart(summary: pd.DataFrame) -> None:
    """Per maze and team, two bars: time to the last survivor (light) and mission time (solid)."""
    means = summary[summary["setup"].isin(TEAMWORK)].groupby(["layout", "setup"])
    fig, ax = plt.subplots(figsize=(7.5, 3.8), dpi=150)
    width = 0.13
    for i, (setup, label) in enumerate(TEAMWORK.items()):
        for j, (metric, alpha) in enumerate((("time_all_survivors_s", 0.45), ("time_s", 1.0))):
            for layout in LAYOUTS:
                value = means[metric].mean()[(layout, setup)]
                x = LAYOUTS.index(layout) + (2 * i + j - 2.5) * width
                ax.bar(x, value, width * 0.92, color=PALETTE[i], alpha=alpha)
                ax.annotate(
                    f"{value:.0f}", (x, value), xytext=(0, 2), textcoords="offset points", ha="center", fontsize=6
                )
    ax.axhline(experiments.TIME_LIMIT_S, color=MUTED, linestyle="--", linewidth=1)
    ax.text(-0.45, experiments.TIME_LIMIT_S, "time limit", va="bottom", color=MUTED, fontsize=8)
    ax.set_ylim(top=experiments.TIME_LIMIT_S * 1.12)
    ax.set_xticks(range(len(LAYOUTS)), LAYOUTS)
    teams = [Patch(color=PALETTE[i], label=label) for i, label in enumerate(TEAMWORK.values())]
    kinds = [Patch(color=MUTED, alpha=0.45, label="all survivors found"), Patch(color=MUTED, label="mission done")]
    ax.legend(handles=teams + kinds, frameon=False, fontsize=8, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.08))
    save(fig, ax, "Time to find every survivor and to finish the mission", "seconds", "teamwork_time.png")


def steering_chart(summary: pd.DataFrame) -> None:
    """Spread of the hugging gap per maze, smooth vs simple steering."""
    runs = summary[summary["setup"].isin(STEERING)].assign(steering=lambda d: d["setup"].map(STEERING))
    fig, ax = plt.subplots(figsize=(5, 3.4), dpi=150)
    sns.barplot(
        data=runs,
        x="layout",
        y="gap_std_cm",
        hue="steering",
        order=LAYOUTS,
        hue_order=list(STEERING.values()),
        errorbar=None,
        ax=ax,
    )
    ax.legend(frameon=False, fontsize=8, ncol=2, loc="upper left", bbox_to_anchor=(0, -0.12))
    save(fig, ax, "How much the distance to the right wall varies", "standard deviation (cm)", "steering_gap.png")


def load_robot_1(run_id: str) -> tuple[pd.DataFrame, list]:
    """Robot 1's scout log and true poses of one run."""
    scout = experiments.read_csv(RESULTS_DIR / f"scout_{run_id}_r1.csv")
    return scout, experiments.load_run(RESULTS_DIR / f"true_{run_id}.csv", 1)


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


def path_chart(layout_name: str = "maze_c") -> None:
    """Estimated (odometry) vs true path of robot 1 on one round trip, over the maze."""
    scout, true = load_robot_1(f"{layout_name}-{ROUND_TRIP}-01")
    if scout.empty or not true:
        return
    layout = experiments.load_maze_layout(layout_name)
    fig, ax = plt.subplots(figsize=(6, 6 * layout.n_rows / layout.n_cols), dpi=150)
    draw_maze(ax, layout)
    ax.plot([p[1] for p in true], [p[2] for p in true], color=PALETTE[0], linewidth=1.5, label="true path")
    ax.plot(scout["est_x"], scout["est_y"], color=PALETTE[1], linewidth=1.0, linestyle="--", label="odometry estimate")
    ax.legend(frameon=False, fontsize=8, loc="upper left", bbox_to_anchor=(0, -0.01), ncol=2)
    title = f"{layout_name}: one robot's round trip; red = survivors, dark = hazards"
    ax.set_title(title, color=TEXT, fontsize=10, loc="left")
    fig.tight_layout()
    fig.savefig(CHARTS_DIR / "odometry_path.png")
    plt.close(fig)


def odometry_error_chart() -> None:
    """Odometry error of robot 1 against the distance driven on one round trip per maze.

    The heading comes from the compass and does not drift, so the error follows the
    distance from the start: it grows on the way out and shrinks on the way back.
    """
    fig, ax = plt.subplots(figsize=(7, 3.6), dpi=150)
    for layout in LAYOUTS:
        scout, true = load_robot_1(f"{layout}-{ROUND_TRIP}-01")
        if scout.empty or not true:
            continue
        errors_cm = [e * 100 for _, e in experiments.pose_errors(scout, true)]
        ax.plot(scout["distance_m"], errors_cm, color=LAYOUT_COLOURS[layout], linewidth=1, label=layout)
    ax.legend(frameon=False, fontsize=8)
    save(fig, ax, "Odometry error on a round trip", "position error (cm)", "odometry_error.png", "distance driven (m)")


def main() -> int:
    summary = experiments.read_csv(RESULTS_DIR / "summary.csv")
    if summary.empty:
        print("results/summary.csv is missing; run analysis/experiments.py first")
        return 1
    sns.set_theme(style="ticks", palette="colorblind")
    CHARTS_DIR.mkdir(exist_ok=True)
    teamwork_chart(summary)
    steering_chart(summary)
    path_chart()
    odometry_error_chart()
    print(f"charts written to {CHARTS_DIR.relative_to(ROOT)}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
