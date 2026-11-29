"""Build all motion-test (dev) worlds, worlds/dev_*.wbt, from worlds/layouts/dev/.

Purpose: the motion layer is tuned in small worlds at two corridor widths, 30 cm
(robots hug the right wall and pass each other) and 12.5 cm (a centred robot sees
both walls). This script is the single place that says which layout is built at
which width, so the worlds can always be regenerated the same way.

The worlds are written straight into worlds/ (not a sub-folder): Webots looks for
controllers in "../controllers" relative to the world file, so a world in
worlds/dev/ would not find supervisor_logger or the scout controller.

Devices used: none. It only calls scripts/gen_maze.py; it is an offline tool and
never runs inside Webots.

Usage:
    uv run python scripts/gen_dev_worlds.py
"""

import sys
from pathlib import Path

import gen_maze

ROOT = Path(__file__).resolve().parent.parent
LAYOUT_DIR = ROOT / "worlds" / "layouts" / "dev"
WORLD_DIR = ROOT / "worlds"

# Corridor widths in metres. The 12.5 cm worlds are named "_12".
WIDE_M = 0.30
NARROW_M = 0.125

# (layout file name without ".txt", world file name without ".wbt", cell size in metres).
# All world names start with "dev_" so they are easy to tell from the final mazes.
# The straight corridor and the passing corridor are drawn per width, because the
# length of a corridor (about 2 m) is a number of cells that depends on the width.
# The passing world exists only at 30 cm: two robots cannot pass in 12.5 cm.
DEV_WORLDS = (
    ("corridor_30", "dev_corridor_30", WIDE_M),
    ("corridor_12", "dev_corridor_12", NARROW_M),
    ("corners", "dev_corners_30", WIDE_M),
    ("corners", "dev_corners_12", NARROW_M),
    ("deadend", "dev_deadend_30", WIDE_M),
    ("deadend", "dev_deadend_12", NARROW_M),
    ("passing_30", "dev_passing_30", WIDE_M),
)


def build_dev_world(layout_name: str, cell_size_m: float) -> str:
    """Return the world file text for one dev layout.

    Args:
        layout_name: Layout file name in worlds/layouts/dev/, without ".txt".
        cell_size_m: Corridor width in metres.

    Returns:
        The .wbt file content.
    """
    text = (LAYOUT_DIR / f"{layout_name}.txt").read_text(encoding="utf-8")
    # No controller: the dev worlds are not in the scout's START_POSES, and the motion
    # test runner sets the test controller in its own copy of the world.
    return gen_maze.build_world(gen_maze.parse_layout(text, cell_size_m), robot_controller="<none>")


def main() -> int:
    """Write every dev world to worlds/.

    Returns:
        Process exit code, always 0.
    """
    for layout_name, world_name, cell_size_m in DEV_WORLDS:
        path = WORLD_DIR / f"{world_name}.wbt"
        path.write_text(build_dev_world(layout_name, cell_size_m), encoding="utf-8")
        print(f"wrote {path.relative_to(ROOT)} ({cell_size_m * 100:g} cm corridors)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
