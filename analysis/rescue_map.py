"""Rescue map: shortest routes from the entrances to the survivors the robots reported.

Purpose: shows what the scouts' reports are good for. Human rescuers would get a
floor plan with the survivors marked where the robots *estimated* them (odometry)
and the shortest walkable route to each one from the nearer entrance. The route
is a breadth-first search (BFS) over the layout grid, where walls and hazard
tiles are blocked. BFS visits cells in order of their distance from the start,
so the first time it reaches the goal it has found a shortest route.

This is offline analysis only: the robots themselves build no map (SPEC §7).
Input: the layout files and results/survivors_<run_id>_r<id>.csv of one run
(default: the T3 seed 1 run of each maze). Output: results/charts/rescue_map_<maze>.png.
Devices used: none.

Usage:
    uv run python analysis/rescue_map.py
"""

import sys
from collections import deque
from pathlib import Path

import matplotlib

matplotlib.use("Agg")  # draw to files only, no window
import matplotlib.pyplot as plt  # must come after choosing the backend
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "analysis"))

import experiments  # pyright: ignore[reportMissingImports]  # found via the sys.path line above
import plots  # pyright: ignore[reportMissingImports]

gen_maze = experiments.gen_maze
Cell = tuple[int, int]  # (row, col)
# Neighbour steps: north, east, south, west.
STEPS = ((-1, 0), (0, 1), (1, 0), (0, -1))


def shortest_route(layout: "gen_maze.Layout", start: Cell, goal: Cell) -> list[Cell] | None:
    """Find a shortest route between two cells with breadth-first search.

    Args:
        layout: The maze; walls and hazard tiles can't be entered.
        start: Start cell (row, col).
        goal: Goal cell (row, col).

    Returns:
        The cells from start to goal (both included), or None if the goal can't be reached.
    """
    blocked = (gen_maze.WALL_CHAR, gen_maze.HAZARD_CHAR)
    came_from: dict[Cell, Cell | None] = {start: None}
    queue = deque([start])
    while queue:
        cell = queue.popleft()
        if cell == goal:
            route = []
            step: Cell | None = cell
            while step is not None:  # walk back to the start along came_from
                route.append(step)
                step = came_from[step]
            return route[::-1]
        for d_row, d_col in STEPS:
            row, col = cell[0] + d_row, cell[1] + d_col
            inside = 0 <= row < layout.n_rows and 0 <= col < layout.n_cols
            if inside and (row, col) not in came_from and layout.rows[row][col] not in blocked:
                came_from[(row, col)] = cell
                queue.append((row, col))
    return None


def best_route(layout: "gen_maze.Layout", entrances: list[Cell], goal: Cell) -> list[Cell] | None:
    """Return the shortest route to a goal from whichever entrance is nearer (None if unreachable)."""
    routes = [r for e in entrances if (r := shortest_route(layout, e, goal)) is not None]
    return min(routes, key=len, default=None)


def reported_survivors(run_id: str) -> list[tuple[float, float]]:
    """Estimated (x, y) in metres of every survivor a robot saw itself in one run."""
    return [
        (float(row["x"]), float(row["y"]))
        for robot in (1, 2)
        for row in experiments.read_csv(experiments.RESULTS_DIR / f"survivors_{run_id}_r{robot}.csv")
        if row["source"] == "own"
    ]


def draw(layout_name: str, run_id: str, out_path: Path) -> None:
    """Draw the rescue map of one maze from one run's survivor reports.

    Args:
        layout_name: e.g. "maze_a".
        run_id: The run whose reports are used, e.g. "maze_a-T3-01".
        out_path: PNG file to write.
    """
    layout = experiments.load_maze_layout(layout_name)
    entrances = [(r, c) for r, c, _ in gen_maze.start_cells(layout)]
    half = layout.cell_size_m / 2
    fig, ax = plt.subplots(figsize=(6, 6 * layout.n_rows / layout.n_cols), dpi=150)
    for row, line in enumerate(layout.rows):
        for col, char in enumerate(line):
            cx, cy = gen_maze.cell_center_m(layout, row, col)
            if char in (gen_maze.WALL_CHAR, gen_maze.HAZARD_CHAR):
                colour = "#cfcfcf" if char == gen_maze.WALL_CHAR else "#555555"
                ax.add_patch(Rectangle((cx - half, cy - half), 2 * half, 2 * half, color=colour, linewidth=0))
    plots.mark_north_and_entrances(ax, layout)
    for i, cell in enumerate(gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR)):
        ax.plot(
            *gen_maze.survivor_position_m(layout, *cell),
            "o",
            color="#d62728",
            markersize=7,
            markerfacecolor="none",
            label="true survivor" if i == 0 else None,
        )
    for i, (x_m, y_m) in enumerate(reported_survivors(run_id)):
        route = best_route(layout, entrances, experiments.gen_maze.cell_of(layout, x_m, y_m))
        if route is not None:
            xy = [gen_maze.cell_center_m(layout, *cell) for cell in route]
            ax.plot(
                [p[0] for p in xy],
                [p[1] for p in xy],
                color="#2a78d6",
                linewidth=1.5,
                alpha=0.8,
                label="shortest route" if i == 0 else None,
            )
            ax.text(x_m, y_m + 0.06, f"{len(route) - 1}", ha="center", fontsize=7, color="#2a78d6")
        ax.plot(x_m, y_m, "x", color="#d62728", markersize=7, label="reported (odometry)" if i == 0 else None)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])
    for side in ax.spines.values():
        side.set_visible(False)
    ax.set_title(
        f"{layout_name}: rescue routes to the reported survivors (numbers = cells)",
        color="#222222",
        fontsize=10,
        loc="left",
    )
    ax.legend(frameon=False, fontsize=8, loc="upper left", bbox_to_anchor=(0, -0.01), ncol=3)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def main() -> int:
    """Draw a rescue map per maze from its T3 seed 1 run."""
    out_dir = experiments.RESULTS_DIR / "charts"
    out_dir.mkdir(exist_ok=True)
    for layout_name in ("maze_a", "maze_b", "maze_c"):
        draw(layout_name, f"{layout_name}-T3-01", out_dir / f"rescue_map_{layout_name}.png")
    print(f"rescue maps written to {out_dir.relative_to(ROOT)}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
