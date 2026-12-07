import sys
from pathlib import Path

import matplotlib

# draw to files only, no window
matplotlib.use("Agg")
# must come after choosing the backend
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "analysis"))

# found via the sys.path line above
import experiments
import plots

gen_maze = experiments.gen_maze
# neighbour steps: north, east, south, west
STEPS = ((-1, 0), (0, 1), (1, 0), (0, -1))


def shortest_route(layout, start, goal):
    """Find a shortest route between two cells with breadth-first search"""
    blocked = (gen_maze.WALL_CHAR, gen_maze.HAZARD_CHAR)
    came_from = {start: None}
    queue = [start]
    while queue:
        cell = queue.pop(0)
        if cell == goal:
            route = []
            step = cell
            # walk back to the start along came_from
            while step is not None:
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


def best_route(layout, entrances, goal):
    """Return the shortest route to a goal from whichever entrance is nearer (None if unreachable)"""
    best = None
    for entrance in entrances:
        route = shortest_route(layout, entrance, goal)
        if route is not None and (best is None or len(route) < len(best)):
            best = route
    return best


def reported_survivors(run_id):
    """Estimated (x, y) in metres of every survivor a robot saw itself in one run"""
    logs = [experiments.read_csv(experiments.RESULTS_DIR / f"reports_{run_id}_r{robot}.csv") for robot in (1, 2)]
    return [
        tuple(xy)
        for log in logs
        if not log.empty
        for xy in log.loc[(log["source"] == "own") & (log["type"] == "survivor"), ["x", "y"]].to_numpy().tolist()
    ]


def draw(layout_name, run_id, out_path):
    """Draw the rescue map of one maze from one run's survivor reports"""
    layout = experiments.load_maze_layout(layout_name)
    entrances = [(r, c) for r, c, _ in gen_maze.start_cells(layout)]
    fig, ax = plt.subplots(figsize=(6, 6 * layout.n_rows / layout.n_cols), dpi=150)
    plots.draw_maze(ax, layout, survivors=False)
    # each legend entry is labelled once, on the first item of its kind
    for i, (row, col) in enumerate(gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR)):
        label = None
        if i == 0:
            label = "true survivor"
        x_m, y_m = gen_maze.survivor_position_m(layout, row, col)
        ax.plot(x_m, y_m, "o", color="#d62728", markersize=7, markerfacecolor="none", label=label)
    for i, (x_m, y_m) in enumerate(reported_survivors(run_id)):
        route_label = None
        report_label = None
        if i == 0:
            route_label = "shortest route"
            report_label = "reported (odometry)"
        route = best_route(layout, entrances, gen_maze.cell_of(layout, x_m, y_m))
        if route is not None:
            xy = [gen_maze.cell_center_m(layout, row, col) for row, col in route]
            ax.plot(
                [p[0] for p in xy],
                [p[1] for p in xy],
                color=plots.PALETTE[0],
                linewidth=1.5,
                alpha=0.8,
                label=route_label,
            )
            ax.text(x_m, y_m + 0.06, f"{len(route) - 1}", ha="center", fontsize=7, color=plots.PALETTE[0])
        ax.plot(x_m, y_m, "x", color="#d62728", markersize=7, label=report_label)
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


def main():
    """Draw a rescue map per maze from its T3R seed 1 run"""
    out_dir = experiments.RESULTS_DIR / "charts"
    out_dir.mkdir(exist_ok=True)
    for layout_name in ("maze_a", "maze_b", "maze_c"):
        draw(layout_name, f"{layout_name}-T3R-01", out_dir / f"rescue_map_{layout_name}.png")
    print(f"rescue maps written to {out_dir.relative_to(ROOT)}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
