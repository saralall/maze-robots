"""Generate a Webots maze world (.wbt) from a simple text layout.

Purpose: the team designs mazes as ASCII drawings (easy to review in Git and to
change) and this script turns them into world files, so nobody has to place
walls by hand in the Webots GUI.

Devices used: none itself. The generated e-pucks get ground sensors (gs0-gs2)
and a compass (their built-in emitter and receiver are kept), plus a Supervisor robot that runs the
supervisor_logger controller. This script is an offline tool and never runs
inside Webots.

Layout characters (one character = one square cell, CELL_SIZE_M wide):

    #  wall
    .  empty corridor floor
    S  start / exit cell of robot 1; the e-puck starts here, facing east (+x)
    2  optional start cell of robot 2 (next to S); also facing east
    R  survivor (red cylinder, found by the camera)
    H  hazard (black floor patch, found by the floor sensors)

Usage:
    uv run python scripts/gen_maze.py worlds/layouts/test_corridor.txt worlds/test_corridor.wbt
"""

import sys
from dataclasses import dataclass
from pathlib import Path

# --- Tunable numbers (SI units: metres) -------------------------------------
# SPEC section 4: corridors are about 25 cm wide, so one cell is 25 cm.
CELL_SIZE_M = 0.25
# High enough for the e-puck's IR sensors to see the wall (README section 7).
WALL_HEIGHT_M = 0.1
# Survivor: a red cylinder, thin enough to leave room to pass in a corridor.
SURVIVOR_RADIUS_M = 0.03
SURVIVOR_HEIGHT_M = 0.1
# Hazard: a very thin black tile. It needs a bounding object so that the
# floor sensors can "see" it, but it must be low enough not to block wheels.
HAZARD_THICKNESS_M = 0.001
# SPEC section 3 default time step.
TIME_STEP_MS = 32

WALL_CHAR = "#"
FLOOR_CHAR = "."
START_CHAR = "S"
SURVIVOR_CHAR = "R"
HAZARD_CHAR = "H"
SECOND_START_CHAR = "2"
VALID_CHARS = {WALL_CHAR, FLOOR_CHAR, START_CHAR, SECOND_START_CHAR, SURVIVOR_CHAR, HAZARD_CHAR}

# Webots DEF names. The supervisor_logger controller finds the robots by these names.
ROBOT_DEF_NAMES = ("ROBOT_1", "ROBOT_2")
SUPERVISOR_CONTROLLER = "supervisor_logger"

# Same proto URLs as worlds/maze_test.wbt, so every world uses the same Webots version.
WORLD_HEADER = """#VRML_SIM R2025a utf8

EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackground.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/floors/protos/RectangleArena.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/gctronic/e-puck/protos/E-puck.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/gctronic/e-puck/protos/E-puckGroundSensors.proto"
"""


@dataclass(frozen=True)
class Layout:
    """A parsed maze drawing.

    Attributes:
        rows: The text lines, all of the same length. Row 0 is the north edge.
    """

    rows: tuple[str, ...]

    @property
    def n_rows(self) -> int:
        """Number of cell rows (north to south)."""
        return len(self.rows)

    @property
    def n_cols(self) -> int:
        """Number of cell columns (west to east)."""
        return len(self.rows[0])


def parse_layout(text: str) -> Layout:
    """Check a layout drawing and turn it into a Layout.

    Args:
        text: The layout file content. Blank lines at the start or end are ignored.

    Returns:
        The validated layout.

    Raises:
        ValueError: If the layout is empty, has uneven line lengths, has an unknown
            character, does not contain exactly one start cell ``S``, or has more
            than one second-robot start cell ``2``.
    """
    rows = tuple(line.rstrip() for line in text.strip("\n").splitlines())
    if not rows or not rows[0]:
        raise ValueError("layout is empty")
    for row_index, row in enumerate(rows):
        if len(row) != len(rows[0]):
            raise ValueError(f"row {row_index} has {len(row)} cells, expected {len(rows[0])}")
        for col_index, char in enumerate(row):
            if char not in VALID_CHARS:
                raise ValueError(f"unknown character {char!r} at row {row_index}, column {col_index}")
    n_starts = sum(row.count(START_CHAR) for row in rows)
    if n_starts != 1:
        raise ValueError(f"layout needs exactly one {START_CHAR!r} start cell, found {n_starts}")
    n_second = sum(row.count(SECOND_START_CHAR) for row in rows)
    if n_second > 1:
        raise ValueError(f"layout may have at most one {SECOND_START_CHAR!r} start cell, found {n_second}")
    return Layout(rows)


def cell_center_m(layout: Layout, row: float, col: float) -> tuple[float, float]:
    """Convert a cell position to world coordinates.

    The arena is centred on the world origin. Webots uses x = east, y = north,
    z = up, so row 0 (the top line of the drawing) has the largest y.

    Args:
        layout: The maze, used for its size.
        row: Row index; a float so that the middle of a wall run can be computed.
        col: Column index; a float for the same reason.

    Returns:
        (x_m, y_m) of the cell centre in metres.
    """
    x_m = (col - (layout.n_cols - 1) / 2) * CELL_SIZE_M
    y_m = ((layout.n_rows - 1) / 2 - row) * CELL_SIZE_M
    return x_m, y_m


def wall_runs(layout: Layout) -> list[tuple[int, int, int]]:
    """Merge neighbouring wall cells in each row into one long wall.

    One box per run instead of one per cell keeps the world file small and
    avoids tiny gaps between boxes that the IR sensors could see through.

    Args:
        layout: The maze.

    Returns:
        A list of (row, first_col, last_col) tuples; both columns are inclusive.
    """
    runs: list[tuple[int, int, int]] = []
    for row_index, row in enumerate(layout.rows):
        first_col: int | None = None
        for col_index, char in enumerate(row + FLOOR_CHAR):  # sentinel closes a run at the row end
            if char == WALL_CHAR and first_col is None:
                first_col = col_index
            elif char != WALL_CHAR and first_col is not None:
                runs.append((row_index, first_col, col_index - 1))
                first_col = None
    return runs


def cells_with(layout: Layout, char: str) -> list[tuple[int, int]]:
    """Find every cell with a given character.

    Args:
        layout: The maze.
        char: One of the layout characters.

    Returns:
        (row, col) of each match, in reading order (north to south, west to east).
    """
    return [
        (row_index, col_index)
        for row_index, row in enumerate(layout.rows)
        for col_index, found in enumerate(row)
        if found == char
    ]


def _wall_node(layout: Layout, index: int, run: tuple[int, int, int]) -> str:
    """Build the Webots text for one wall run.

    Args:
        layout: The maze, used for coordinates.
        index: Running number, used to give the wall a unique name.
        run: (row, first_col, last_col) from wall_runs().

    Returns:
        A Solid node with a box shape and the same box as bounding object.
    """
    row, first_col, last_col = run
    x_m, y_m = cell_center_m(layout, row, (first_col + last_col) / 2)
    size = f"{(last_col - first_col + 1) * CELL_SIZE_M:.4f} {CELL_SIZE_M:.4f} {WALL_HEIGHT_M:.4f}"
    return f"""Solid {{
  translation {x_m:.4f} {y_m:.4f} {WALL_HEIGHT_M / 2:.4f}
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.6 0.6 0.6
        roughness 1
        metalness 0
      }}
      geometry Box {{
        size {size}
      }}
    }}
  ]
  name "wall_{index}"
  boundingObject Box {{
    size {size}
  }}
}}
"""


def _survivor_node(layout: Layout, index: int, row: int, col: int) -> str:
    """Build the Webots text for one survivor (red cylinder).

    Args:
        layout: The maze, used for coordinates.
        index: Running number, used to give the survivor a unique name.
        row: Cell row.
        col: Cell column.

    Returns:
        A Solid node with a red cylinder.
    """
    x_m, y_m = cell_center_m(layout, row, col)
    geometry = f"Cylinder {{\n        height {SURVIVOR_HEIGHT_M:.4f}\n        radius {SURVIVOR_RADIUS_M:.4f}\n      }}"
    return f"""Solid {{
  translation {x_m:.4f} {y_m:.4f} {SURVIVOR_HEIGHT_M / 2:.4f}
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 1 0 0
        roughness 1
        metalness 0
      }}
      geometry {geometry}
    }}
  ]
  name "survivor_{index}"
  boundingObject {geometry}
}}
"""


def _hazard_node(layout: Layout, index: int, row: int, col: int) -> str:
    """Build the Webots text for one hazard (black floor tile).

    Args:
        layout: The maze, used for coordinates.
        index: Running number, used to give the hazard a unique name.
        row: Cell row.
        col: Cell column.

    Returns:
        A Solid node with a flat black box that fills the whole cell.
    """
    x_m, y_m = cell_center_m(layout, row, col)
    size = f"{CELL_SIZE_M:.4f} {CELL_SIZE_M:.4f} {HAZARD_THICKNESS_M:.4f}"
    return f"""Solid {{
  translation {x_m:.4f} {y_m:.4f} {HAZARD_THICKNESS_M / 2:.4f}
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0 0 0
        roughness 1
        metalness 0
      }}
      geometry Box {{
        size {size}
      }}
    }}
  ]
  name "hazard_{index}"
  boundingObject Box {{
    size {size}
  }}
}}
"""


def _epuck_node(layout: Layout, def_name: str, row: int, col: int) -> str:
    """Build the Webots text for one e-puck with all sensors the project needs.

    Device names are the Webots defaults (SPEC section 5 is to be updated):
    ground sensors ``gs0``-``gs2`` (added here) and ``compass`` (added in the
    turret slot). The radio ``emitter`` and ``receiver`` are already built into
    the E-puck PROTO (channel 1), so they are not added again: a second device
    with the same name would make ``getDevice()`` ambiguous.
    The controller is left empty until the team has a scout controller.
    Each robot also gets a unique name (e.g. "robot_1"), because Webots requires
    robot names to be unique and both would otherwise be called "e-puck".

    Args:
        layout: The maze, used for coordinates.
        def_name: Webots DEF name, e.g. "ROBOT_1".
        row: Start cell row.
        col: Start cell column.

    Returns:
        An E-puck node facing east.
    """
    x_m, y_m = cell_center_m(layout, row, col)
    # z is slightly negative, as in maze_test.wbt, so the e-puck settles onto the floor.
    return f"""DEF {def_name} E-puck {{
  translation {x_m:.4f} {y_m:.4f} -0.0100
  name "{def_name.lower()}"
  controller "<none>"
  groundSensorsSlot [
    E-puckGroundSensors {{
    }}
  ]
  turretSlot [
    Compass {{
      name "compass"
    }}
  ]
}}
"""


def build_world(layout: Layout) -> str:
    """Create the full .wbt file text for a layout.

    Args:
        layout: The validated maze.

    Returns:
        The world file content.
    """
    width_m = layout.n_cols * CELL_SIZE_M
    depth_m = layout.n_rows * CELL_SIZE_M
    # Same tilted view as worlds/maze_test.wbt (a 1 m arena), scaled to the maze size.
    scale = max(width_m, depth_m)
    parts = [
        WORLD_HEADER,
        f"WorldInfo {{\n  basicTimeStep {TIME_STEP_MS}\n}}\n",
        (
            "Viewpoint {\n"
            "  orientation -0.3047842660317909 0.3017532374024159 0.9033557078452671 1.6822079589736338\n"
            f"  position {-0.0197 * scale:.4f} {-0.8051 * scale:.4f} {0.6386 * scale:.4f}\n"
            "}\n"
        ),
        "TexturedBackground {\n}\n",
        "TexturedBackgroundLight {\n}\n",
        f"RectangleArena {{\n  floorSize {width_m:.4f} {depth_m:.4f}\n  wallHeight {WALL_HEIGHT_M:.4f}\n}}\n",
    ]
    parts += [_wall_node(layout, i, run) for i, run in enumerate(wall_runs(layout))]
    parts += [_survivor_node(layout, i, r, c) for i, (r, c) in enumerate(cells_with(layout, SURVIVOR_CHAR))]
    parts += [_hazard_node(layout, i, r, c) for i, (r, c) in enumerate(cells_with(layout, HAZARD_CHAR))]
    start_cells = cells_with(layout, START_CHAR) + cells_with(layout, SECOND_START_CHAR)
    parts += [_epuck_node(layout, name, r, c) for name, (r, c) in zip(ROBOT_DEF_NAMES, start_cells, strict=False)]
    # The Supervisor is a robot without a body that can read every true position.
    parts.append(f'Robot {{\n  name "supervisor"\n  controller "{SUPERVISOR_CONTROLLER}"\n  supervisor TRUE\n}}\n')
    return "\n".join(parts)


def main(argv: list[str]) -> int:
    """Command line entry point.

    Args:
        argv: Two paths: the layout .txt file and the .wbt file to write.

    Returns:
        Process exit code: 0 on success, 2 on wrong usage.
    """
    if len(argv) != 2:
        print("usage: gen_maze.py <layout.txt> <world.wbt>", file=sys.stderr)
        return 2
    layout = parse_layout(Path(argv[0]).read_text(encoding="utf-8"))
    Path(argv[1]).write_text(build_world(layout), encoding="utf-8")
    print(f"wrote {argv[1]} ({layout.n_cols}x{layout.n_rows} cells)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
