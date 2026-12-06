"""Generate a Webots maze world (.wbt) from a simple text layout.

Purpose: the team designs mazes as ASCII drawings (easy to review in Git and to
change) and this script turns them into world files, so nobody has to place
walls by hand in the Webots GUI.

Devices used: none itself. The generated e-pucks get ground sensors (gs0-gs2)
and a compass (their built-in emitter and receiver are kept), plus a Supervisor robot that runs the
supervisor_logger controller. This script is an offline tool and never runs
inside Webots.

Looks: a light parquet floor, light plaster walls, pale green start/exit tiles
with a large floor letter (A or B) and a green "EXIT A" / "EXIT B" sign. The colours are limited by the sensors; see the
"Looks" constants below for the reasons.

Layout characters (one character = one square cell, CELL_SIZE_M wide by default;
the width can be changed with --cell-size, see Usage):

    #  wall
    .  empty corridor floor
    S  entrance A: start / exit cell of robot 1; the e-puck starts here, facing
       east (+x)
    2  optional entrance B: start cell of robot 2, facing east
    <  like 2, but robot 2 faces west (-x); a layout may have either a 2 or a <,
       not both
    R  survivor (red cylinder, found by the camera)
    H  hazard (black floor patch, found by the floor sensors)

Final mazes (SPEC section 4): every robot follows the right wall, so the start
cells are dead ends (alcoves) and each robot starts facing the closed end. Its
first moves are the same two left turns as at any dead end, after which it hugs
the right wall on the way out. A survivor in a dead end stands in the hugging
lane against the end wall (see survivor_position_m), so the front IR stops the
robot right in front of it. right_hand_round_trip() simulates the right-hand rule
on the grid; main() prints the round trip and the A -> B share.

Usage:
    uv run python scripts/gen_maze.py worlds/layouts/maze_a.txt worlds/maze_a.wbt
    uv run python scripts/gen_maze.py worlds/layouts/dev/corridor_12.txt worlds/dev_corridor_12.wbt --cell-size 0.125
"""

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path

# --- Tunable numbers (SI units: metres) -------------------------------------
# SPEC section 4: corridors are 30 cm wide (wall hugging plan), so one cell is 30 cm.
CELL_SIZE_M = 0.30
# High enough for the e-puck's IR sensors to see the wall (README section 7).
WALL_HEIGHT_M = 0.1
# Survivor: a red cylinder, thin enough to leave room to pass in a corridor.
SURVIVOR_RADIUS_M = 0.03
SURVIVOR_HEIGHT_M = 0.1
# A survivor in a dead end stands this far from the right wall (as the robot drives
# in), measured to its centre. A robot hugging the right wall has its centre about
# 2.4 cm (gap) + 3.7 cm (body radius) from the wall, so the cylinder is in its lane
# and the front IR stops the robot about 2 cm in front of it, with the cylinder
# about 6 degrees off the camera axis. In the cell centre (15 cm from the wall) the
# hugging robot would pass about 9 cm beside it and never have it within 15 cm
# inside the camera's +-24 degree view. The 1.5 cm gap left between the cylinder and
# the wall is far too narrow for the 7.4 cm robot to get into.
# Tested in Webots with motion_test_30: at 4.5 cm the robot turns back with the same
# two left turns as at an empty dead end. At 6 and 7.5 cm the side IR saw the
# cylinder after the first left turn and the robot drove one extra right/left turn
# around it (no contact, but about 6 s slower).
SURVIVOR_LANE_OFFSET_M = 0.045
# Hazard: a very thin black tile. It needs a bounding object so that the
# floor sensors can "see" it, but it must be low enough not to block wheels.
HAZARD_THICKNESS_M = 0.001
# The e-puck has a flat collision box under its body whose bottom is only
# 0.1 mm above the floor, so a 1 mm tile stopped the robot like a low wall.
# The tile's collision box is therefore sunk into the floor with only its top
# 0.05 mm above it: low enough to drive onto, but still above the floor, so the
# floor sensors hit the tile and not the floor. (Tested in Webots: with the top
# exactly at floor level the sensors mostly saw the floor instead.)
HAZARD_COLLISION_TOP_M = 0.00005
# The black surface is drawn a little higher than the collision box, so it does
# not flicker against the floor; drawn shapes have no collision.
HAZARD_VISUAL_TOP_M = 0.0005
# SPEC section 3 default time step. Written into the world file; the
# controllers read it back with getBasicTimeStep(), so it lives only here.
TIME_STEP_MS = 32
# Height of the e-puck's origin at the start. Its origin is at the bottom of the
# wheels, so 0 puts it on the floor. (A negative value started it inside the
# floor and physics pushed it up in the first steps.)
ROBOT_START_Z_M = 0.0

# --- Looks (colours are RGB from 0 to 1) --------------------------------------
# The sensors put limits on every colour choice:
# - The floor must stay light and plain. The floor sensors tell a hazard from the
#   floor by brightness, so the Webots default chequered floor (with dark squares)
#   could look like a hazard. "light strip" is a light wooden parquet.
# - Walls stay light and not red: the e-puck's infra-red sensors respond more
#   strongly to light and red surfaces, and red is reserved for survivors (camera).
FLOOR_PARQUET_TYPE = "light strip"
FLOOR_TEXTURE_SIZE_M = 0.5
WALL_COLOR = (0.85, 0.82, 0.76)  # light warm plaster
# Start/exit tile under the robots: pale green, purely visual, with no bounding
# object. The robots start and finish on it in every run, so it does not disturb
# the floor sensors in practice (unlike a flat trail strip that was tried).
EXIT_TILE_COLOR = (0.7, 0.9, 0.7)
EXIT_TILE_HEIGHT_M = 0.0005  # just above the floor, so it does not flicker with it
# The entrances are called A (robot 1's start, S) and B (robot 2's start).
ENTRANCE_NAMES = "AB"
# "EXIT A" / "EXIT B" sign standing on the wall just north of each start cell, facing
# south towards the start view, so it hides nothing of the start cell. It is above
# the IR sensors' reach (they look sideways at about 2 cm height) and has no
# bounding object, so the robots cannot bump into it. Runs with the signs gave the
# same robot logs as runs without them (identity check of PR #19).
SIGN_WIDTH_M = 0.3
SIGN_HEIGHT_M = 0.12
SIGN_THICKNESS_M = 0.01
SIGN_COLOR = (0.0, 0.55, 0.25)  # emergency-exit green
LETTER_COLOR = (1.0, 1.0, 1.0)
LETTER_WIDTH_M = 0.04
LETTER_HEIGHT_M = 0.08
LETTER_STROKE_M = 0.012
LETTER_GAP_M = 0.015
LETTER_SPACE_M = 0.02  # width of the space between "EXIT" and the entrance letter
# Letters are this much thicker than the board, so they stick out on both faces.
LETTER_EXTRA_DEPTH_M = 0.004
# Large entrance letter lying on the start tile, readable from above (north up).
# Visual only, like the tile: no bounding object, and dark green (not black like a
# hazard, not red like a survivor), so neither sensor should mistake it. A missing
# bounding object alone is no guarantee (a flat trail strip without one still
# changed the robots' runs), but runs with these letters gave the same robot logs as
# runs without them (identity check of PR #19).
FLOOR_LETTER_HEIGHT_M = 0.2  # letter size along north-south
FLOOR_LETTER_WIDTH_M = 0.13
FLOOR_LETTER_STROKE_M = 0.03
FLOOR_LETTER_THICKNESS_M = 0.001
# Start view: from the south, looking north and down at the whole maze, so north is
# up and east is right, as in the layout files and the charts.
VIEW_PITCH_RAD = 0.95  # how far the view looks down; 0 is horizontal
# The view must show the whole maze in the Webots window. Webots' Viewpoint has a
# horizontal field of view of 0.785 rad by default; the 3D view of a Full HD
# window is about 16:9.
VIEW_FIELD_OF_VIEW_RAD = 0.785
VIEW_ASPECT = 16 / 9
# Share of the view width kept free on the left for the overlay text, and the
# margin left around the maze, both as fractions of the half-width or half-height.
VIEW_OVERLAY_STRIP = 0.25
VIEW_MARGIN = 0.05
VIEW_STEP_M = 0.01  # the camera steps back by this much until the maze fits

WALL_CHAR = "#"
FLOOR_CHAR = "."
START_CHAR = "S"
SURVIVOR_CHAR = "R"
HAZARD_CHAR = "H"
SECOND_START_CHAR = "2"
# Second robot start cell facing west; used by the head-on "passing" dev world.
SECOND_START_WEST_CHAR = "<"
VALID_CHARS = {
    WALL_CHAR,
    FLOOR_CHAR,
    START_CHAR,
    SECOND_START_CHAR,
    SECOND_START_WEST_CHAR,
    SURVIVOR_CHAR,
    HAZARD_CHAR,
}

# Grid directions as (row step, column step); row 0 is north. Listed counter-clockwise
# (east, north, west, south), so index + 1 is a left turn and index - 1 a right turn.
DIRECTIONS = ((0, 1), (-1, 0), (0, -1), (1, 0))
EAST, WEST = 0, 2

# Webots DEF names. The supervisor_logger controller finds the robots by these names.
ROBOT_DEF_NAMES = ("ROBOT_1", "ROBOT_2")
SUPERVISOR_CONTROLLER = "supervisor_logger"
# Radio channel of the scouts (scout config RADIO_CHANNEL); the supervisor listens on it too.
RADIO_CHANNEL = 1
# Both robots run the scout by default, so a maze world works as soon as it is opened.
ROBOT_CONTROLLER = "scout"

# Same proto URLs as worlds/maze_test.wbt, so every world uses the same Webots version.
WORLD_HEADER = """#VRML_SIM R2025a utf8

EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackground.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/backgrounds/protos/TexturedBackgroundLight.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/objects/floors/protos/RectangleArena.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/gctronic/e-puck/protos/E-puck.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/gctronic/e-puck/protos/E-puckGroundSensors.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/appearances/protos/Parquetry.proto"
EXTERNPROTO "https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/appearances/protos/Roughcast.proto"
"""


@dataclass(frozen=True)
class Layout:
    """A parsed maze drawing.

    Attributes:
        rows: The text lines, all of the same length. Row 0 is the north edge.
        cell_size_m: Width of one cell in metres. Walls are one cell thick and
            corridors one cell wide, so this is also the corridor width.
    """

    rows: tuple[str, ...]
    cell_size_m: float = CELL_SIZE_M

    @property
    def n_rows(self) -> int:
        """Number of cell rows (north to south)."""
        return len(self.rows)

    @property
    def n_cols(self) -> int:
        """Number of cell columns (west to east)."""
        return len(self.rows[0])


def parse_layout(text: str, cell_size_m: float = CELL_SIZE_M) -> Layout:
    """Check a layout drawing and turn it into a Layout.

    Args:
        text: The layout file content. Blank lines at the start or end are ignored.
        cell_size_m: Width of one cell in metres (the corridor width).

    Returns:
        The validated layout.

    Raises:
        ValueError: If the cell size is not positive, the layout is empty, has uneven
            line lengths, has an unknown character, does not contain exactly one
            start cell ``S``, or has more than one second-robot start cell
            (``2`` or ``<``).
    """
    if cell_size_m <= 0:
        raise ValueError(f"cell size must be positive, got {cell_size_m}")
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
    n_second = sum(row.count(SECOND_START_CHAR) + row.count(SECOND_START_WEST_CHAR) for row in rows)
    if n_second > 1:
        raise ValueError(
            f"layout may have at most one second start cell ({SECOND_START_CHAR!r} or "
            f"{SECOND_START_WEST_CHAR!r}), found {n_second}"
        )
    return Layout(rows, cell_size_m)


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
    x_m = (col - (layout.n_cols - 1) / 2) * layout.cell_size_m
    y_m = ((layout.n_rows - 1) / 2 - row) * layout.cell_size_m
    return x_m, y_m


def cell_of(layout: Layout, x_m: float, y_m: float) -> tuple[int, int]:
    """Return the (row, col) of the cell that contains a world point (inverse of cell_center_m)."""
    col = round(x_m / layout.cell_size_m + (layout.n_cols - 1) / 2)
    row = round((layout.n_rows - 1) / 2 - y_m / layout.cell_size_m)
    return row, col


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


def start_cells(layout: Layout) -> list[tuple[int, int, int]]:
    """Find the robots' start cells and the direction each robot faces.

    Args:
        layout: The maze.

    Returns:
        (row, col, direction) for robot 1 (``S``) and, if there is one, robot 2
        (``2`` or ``<``). direction is an index into DIRECTIONS (EAST or WEST).
    """
    cells = [(r, c, EAST) for r, c in cells_with(layout, START_CHAR)]
    cells += [(r, c, EAST) for r, c in cells_with(layout, SECOND_START_CHAR)]
    cells += [(r, c, WEST) for r, c in cells_with(layout, SECOND_START_WEST_CHAR)]
    return cells


def heading_rad(direction: int) -> float:
    """Convert a DIRECTIONS index to a heading (radians, counter-clockwise from east)."""
    return direction * math.pi / 2


def open_neighbours(layout: Layout, row: int, col: int, blocked: str = WALL_CHAR) -> list[int]:
    """List the directions in which a cell has a neighbour that is not blocked.

    Args:
        layout: The maze.
        row: Cell row.
        col: Cell column.
        blocked: Layout characters that count as closed (cells outside the drawing
            are always closed).

    Returns:
        DIRECTIONS indices of the open neighbours.
    """
    found = []
    for index, (d_row, d_col) in enumerate(DIRECTIONS):
        r, c = row + d_row, col + d_col
        if 0 <= r < layout.n_rows and 0 <= c < layout.n_cols and layout.rows[r][c] not in blocked:
            found.append(index)
    return found


def right_hand_round_trip(layout: Layout) -> list[tuple[int, int]]:
    """Simulate the right-hand rule on the grid, from robot 1's start until it is back.

    This is what a robot that hugs the right wall does at cell level: in every cell
    it takes the first open way out in the order right, straight, left, back. Hazards
    count as walls, because the robot turns back at them. In a maze without loops
    this drives every corridor exactly twice (once in each direction), which is a
    depth-first traversal of the maze tree, and ends back in the start cell.

    Args:
        layout: The maze; it must have an ``S`` cell.

    Returns:
        The visited cells in order, starting and ending with the start cell. The
        number of steps of the round trip is ``len(result) - 1``.

    Raises:
        ValueError: If the walk does not come back to the start (it cannot happen in a
            finite maze, so this only guards against a programming error).
    """
    row, col, direction = start_cells(layout)[0]
    path = [(row, col)]
    max_steps = 4 * layout.n_rows * layout.n_cols
    while len(path) == 1 or (row, col) != path[0]:
        if len(path) > max_steps:
            raise ValueError("the right-hand walk did not return to the start")
        exits = open_neighbours(layout, row, col, blocked=WALL_CHAR + HAZARD_CHAR)
        if not exits:
            return path  # a start cell closed on all sides; nothing to drive
        for turn in (-1, 0, 1, 2):  # right, straight, left, back
            if (direction + turn) % 4 in exits:
                direction = (direction + turn) % 4
                break
        row, col = row + DIRECTIONS[direction][0], col + DIRECTIONS[direction][1]
        path.append((row, col))
    return path


def round_trip_split(layout: Layout) -> tuple[int, int]:
    """Length of the round trip and of its first part, from entrance A to entrance B.

    Args:
        layout: The maze, with an ``S`` and a second start cell.

    Returns:
        (round-trip steps, steps from S until the walk first reaches robot 2's cell).
        The second number is -1 if the walk never reaches it.
    """
    path = right_hand_round_trip(layout)
    second = start_cells(layout)[1:]
    if not second:
        return len(path) - 1, -1
    target = second[0][:2]
    return len(path) - 1, path.index(target) if target in path else -1


def _rgb(color: tuple[float, float, float]) -> str:
    """Format an RGB colour for a Webots file.

    Args:
        color: Red, green and blue, each from 0 to 1.

    Returns:
        The three numbers separated by spaces, e.g. "0.85 0.82 0.76".
    """
    return " ".join(f"{channel:g}" for channel in color)


def _box_shape(size_m: tuple[float, float, float], color: tuple[float, float, float]) -> str:
    """Build a plain, matt coloured box shape (no bounding object).

    Args:
        size_m: Box size along x, y and z in metres.
        color: RGB colour, each channel from 0 to 1.

    Returns:
        A Webots Shape node.
    """
    size = " ".join(f"{length:.4f}" for length in size_m)
    return (
        f"Shape {{ appearance PBRAppearance {{ baseColor {_rgb(color)} roughness 1 metalness 0 }} "
        f"geometry Box {{ size {size} }} }}"
    )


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
    n_cells = last_col - first_col + 1
    x_m, y_m = cell_center_m(layout, row, (first_col + last_col) / 2)
    size = f"{n_cells * layout.cell_size_m:.4f} {layout.cell_size_m:.4f} {WALL_HEIGHT_M:.4f}"
    # A box stretches its texture over each whole face, so the texture is
    # repeated once per cell to keep the plaster grain the same on every wall.
    return f"""Solid {{
  translation {x_m:.4f} {y_m:.4f} {WALL_HEIGHT_M / 2:.4f}
  children [
    Shape {{
      appearance Roughcast {{
        colorOverride {_rgb(WALL_COLOR)}
        textureTransform TextureTransform {{
          scale {n_cells} 1
        }}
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


def survivor_position_m(
    layout: Layout, row: int, col: int, lane_offset_m: float = SURVIVOR_LANE_OFFSET_M
) -> tuple[float, float]:
    """Where the survivor cylinder of a cell stands.

    In a dead end (a cell with one open neighbour) the cylinder stands against the
    end wall, SURVIVOR_LANE_OFFSET_M from the wall that is on the robot's right as
    it drives in: in the lane of a robot that hugs the right wall (see the constant).
    Anywhere else it stands in the cell centre.

    Args:
        layout: The maze, used for coordinates.
        row: Cell row.
        col: Cell column.
        lane_offset_m: Distance of the cylinder's centre from the right wall in a dead
            end. The default is the hugging lane; the supervisor's scenario variation
            (experiment SV) uses other values.

    Returns:
        (x_m, y_m) of the cylinder's centre in metres.
    """
    x_m, y_m = cell_center_m(layout, row, col)
    exits = open_neighbours(layout, row, col)
    if len(exits) != 1:
        return x_m, y_m
    # Driving direction into the dead end, as a world vector (x east, y north).
    d_row, d_col = DIRECTIONS[(exits[0] + 2) % 4]
    ahead_x, ahead_y = d_col, -d_row
    right_x, right_y = ahead_y, -ahead_x  # a quarter turn clockwise
    half_m = layout.cell_size_m / 2
    forward_m = half_m - SURVIVOR_RADIUS_M  # touching the end wall
    sideways_m = half_m - lane_offset_m
    return x_m + ahead_x * forward_m + right_x * sideways_m, y_m + ahead_y * forward_m + right_y * sideways_m


def _survivor_node(layout: Layout, index: int, row: int, col: int) -> str:
    """Build the Webots text for one survivor (red cylinder).

    Args:
        layout: The maze, used for coordinates.
        index: Running number, used to give the survivor a unique name.
        row: Cell row.
        col: Cell column.

    Returns:
        A Solid node with a red cylinder, placed by survivor_position_m().
    """
    x_m, y_m = survivor_position_m(layout, row, col)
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
        A Solid node with a flat black box that fills the whole cell. It keeps a
        bounding object, so the floor sensors are sure to detect it.
    """
    x_m, y_m = cell_center_m(layout, row, col)
    size = f"{layout.cell_size_m:.4f} {layout.cell_size_m:.4f} {HAZARD_THICKNESS_M:.4f}"
    # Each box is moved down so that its top surface ends at the wanted height;
    # the part below the floor is hidden and harmless.
    visual_z_m = HAZARD_VISUAL_TOP_M - HAZARD_THICKNESS_M / 2
    collision_z_m = HAZARD_COLLISION_TOP_M - HAZARD_THICKNESS_M / 2
    return f"""Solid {{
  translation {x_m:.4f} {y_m:.4f} 0
  children [
    Pose {{
      translation 0 0 {visual_z_m:.6f}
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
    }}
  ]
  name "hazard_{index}"
  boundingObject Pose {{
    translation 0 0 {collision_z_m:.6f}
    children [
      Box {{
        size {size}
      }}
    ]
  }}
}}
"""


def _exit_tile_node(layout: Layout, index: int, row: int, col: int) -> str:
    """Build the pale green floor tile that marks one robot's start/exit cell.

    Each start cell gets its own tile: the two entrances are far apart, and one
    tile around both would also cover the walls and corridors between them.

    Args:
        layout: The maze, used for coordinates.
        index: Running number, used to give the tile a unique name.
        row: Start cell row.
        col: Start cell column.

    Returns:
        A Solid node without a bounding object (visual only; tested not to change
        the robots' runs).
    """
    x_m, y_m = cell_center_m(layout, row, col)
    size_m = (layout.cell_size_m, layout.cell_size_m, EXIT_TILE_HEIGHT_M)
    return f"""Solid {{
  translation {x_m:.4f} {y_m:.4f} {EXIT_TILE_HEIGHT_M / 2:.4f}
  children [
    {_box_shape(size_m, EXIT_TILE_COLOR)}
  ]
  name "exit_tile_{index}"
}}
"""


def _letter_strokes(
    letter: str, w: float = LETTER_WIDTH_M, h: float = LETTER_HEIGHT_M, s: float = LETTER_STROKE_M
) -> list[tuple[float, float, float, float, float]]:
    """Describe one letter as a few straight bars.

    Webots has no text node, so each letter is drawn from thin boxes.

    Args:
        letter: One of "E", "X", "I", "T", "A", "B".
        w: Letter width in metres.
        h: Letter height in metres.
        s: Bar (stroke) thickness in metres.

    Returns:
        One (centre_x_m, centre_up_m, length_m, thickness_m, angle_rad) tuple per
        bar, relative to the letter's centre, with x to the reader's right and "up"
        to the top of the letter. A bar lies along x before it is turned by
        angle_rad clockwise (as the reader sees it).
    """
    top, bottom, left, right = h / 2 - s / 2, -h / 2 + s / 2, -w / 2 + s / 2, w / 2 - s / 2
    upright = -math.pi / 2  # a bar turned a quarter turn clockwise stands upright
    # The two bars of the X run corner to corner of the letter box.
    diagonal, slope = math.hypot(w, h) - s, math.atan2(h, w)
    # The legs of the A run from the bottom corners to the top middle.
    leg, leg_slope = math.hypot(w / 2, h) - s / 2, math.atan2(h, w / 2)
    # The B is a block letter: a full bar on the left, three cross bars, and two
    # short bars on the right with notched corners, so it reads as B and not as 8.
    half = (h - 3 * s) / 2  # height of each of the B's two openings
    strokes = {
        "E": [(left, 0.0, h, s, upright), (0.0, top, w, s, 0.0), (0.0, 0.0, w, s, 0.0), (0.0, bottom, w, s, 0.0)],
        "X": [(0.0, 0.0, diagonal, s, slope), (0.0, 0.0, diagonal, s, -slope)],
        "I": [(0.0, 0.0, h, s, upright)],
        "T": [(0.0, top, w, s, 0.0), (0.0, 0.0, h, s, upright)],
        "A": [(-w / 4, 0.0, leg, s, -leg_slope), (w / 4, 0.0, leg, s, leg_slope), (0.0, -h / 8, 0.6 * w, s, 0.0)],
        "B": [
            (left, 0.0, h, s, upright),
            (-s / 2, top, w - s, s, 0.0),
            (-s / 2, 0.0, w - s, s, 0.0),
            (-s / 2, bottom, w - s, s, 0.0),
            (right, (half + s) / 2, half, s, upright),
            (right, -(half + s) / 2, half, s, upright),
        ],
    }
    return strokes[letter]


def _sign_text_bars(text: str) -> list[tuple[float, float, float, float, float]]:
    """Lay out a line of sign text as bars, centred on the sign.

    Args:
        text: Letters known to _letter_strokes() and spaces.

    Returns:
        Bars as in _letter_strokes(), relative to the sign's centre.
    """
    widths = [LETTER_SPACE_M if ch == " " else LETTER_STROKE_M if ch == "I" else LETTER_WIDTH_M for ch in text]
    letter_x_m = -(sum(widths) + LETTER_GAP_M * (len(text) - 1)) / 2
    bars = []
    for letter, width_m in zip(text, widths, strict=True):
        center_m = letter_x_m + width_m / 2
        if letter != " ":
            bars += [
                (center_m + x_m, up_m, length_m, thick_m, angle_rad)
                for x_m, up_m, length_m, thick_m, angle_rad in _letter_strokes(letter)
            ]
        letter_x_m += width_m + LETTER_GAP_M
    return bars


def _exit_sign_node(layout: Layout, index: int, start_row: int, start_col: int) -> str:
    """Build a green "EXIT A" (or "EXIT B") sign on top of the wall just north of one start cell.

    Args:
        layout: The maze, used for coordinates.
        index: Entrance number: 0 is A (robot 1), 1 is B (robot 2).
        start_row: Row of the start cell.
        start_col: Column of the start cell.

    Returns:
        A Solid node without a bounding object, facing south (towards the start
        view), or an empty string if the cell north of the start cell is not a
        wall (the sign is only decoration, so a layout without a place for it is
        still valid). Also empty if the cells are narrower than the sign.
    """
    if start_row == 0 or layout.rows[start_row - 1][start_col] != WALL_CHAR:
        return ""
    if layout.cell_size_m < SIGN_WIDTH_M:
        # The sign would stick out over the corridors next to the wall.
        return ""
    center_x_m, y_m = cell_center_m(layout, start_row - 1, start_col)
    # Letters stick out slightly on both faces of the board, so they are not hidden.
    letter_depth_m = SIGN_THICKNESS_M + LETTER_EXTRA_DEPTH_M
    children = [_box_shape((SIGN_WIDTH_M, SIGN_THICKNESS_M, SIGN_HEIGHT_M), SIGN_COLOR)]
    # The sign is not turned, so its front faces south (-y) and its +x points east,
    # which is "to the right" for a reader looking north at it. A bar turned by
    # angle_rad clockwise for that reader is a turn by +angle_rad about the y axis.
    for x_m, z_m, length_m, thick_m, angle_rad in _sign_text_bars(f"EXIT {ENTRANCE_NAMES[index]}"):
        bar = _box_shape((length_m, letter_depth_m, thick_m), LETTER_COLOR)
        children.append(
            f"Pose {{ translation {x_m:.4f} 0 {z_m:.4f} rotation 0 1 0 {angle_rad:.4f} children [ {bar} ] }}"
        )
    body = "\n    ".join(children)
    return f"""Solid {{
  translation {center_x_m:.4f} {y_m:.4f} {WALL_HEIGHT_M + SIGN_HEIGHT_M / 2:.4f}
  children [
    {body}
  ]
  name "exit_sign_{index}"
}}
"""


def _floor_letter_node(layout: Layout, index: int, row: int, col: int) -> str:
    """Build the large entrance letter (A or B) lying on one start tile.

    Args:
        layout: The maze, used for coordinates.
        index: Entrance number: 0 is A (robot 1), 1 is B (robot 2).
        row: Start cell row.
        col: Start cell column.

    Returns:
        A Solid node without a bounding object (visual only; tested not to change
        the robots' runs), or an empty string if the cells are too narrow for the letter.
    """
    if layout.cell_size_m < FLOOR_LETTER_HEIGHT_M:
        return ""  # the letter would stick out of the start cell
    x_m, y_m = cell_center_m(layout, row, col)
    strokes = _letter_strokes(ENTRANCE_NAMES[index], FLOOR_LETTER_WIDTH_M, FLOOR_LETTER_HEIGHT_M, FLOOR_LETTER_STROKE_M)
    children = []
    # Seen from above with north up, the letter's "up" is north (+y) and its right
    # is east (+x); a clockwise turn for that reader is a turn by -angle about z.
    for bar_x_m, bar_y_m, length_m, thick_m, angle_rad in strokes:
        bar = _box_shape((length_m, thick_m, FLOOR_LETTER_THICKNESS_M), SIGN_COLOR)
        children.append(
            f"Pose {{ translation {bar_x_m:.4f} {bar_y_m:.4f} 0 rotation 0 0 1 {-angle_rad:.4f} children [ {bar} ] }}"
        )
    body = "\n    ".join(children)
    # Just above the start tile, so the two do not flicker.
    z_m = EXIT_TILE_HEIGHT_M + FLOOR_LETTER_THICKNESS_M / 2
    return f"""Solid {{
  translation {x_m:.4f} {y_m:.4f} {z_m:.4f}
  children [
    {body}
  ]
  name "entrance_letter_{index}"
}}
"""


def view_rotation(yaw_rad: float, pitch_rad: float) -> tuple[tuple[float, float, float], float]:
    """Return the Webots rotation (axis, angle) of a camera with a given yaw and pitch.

    A Webots camera looks along its own x axis with z up. The view is a turn of
    yaw_rad about the vertical z axis (0 = looking east, pi/2 = north), followed
    by a tilt of pitch_rad about the camera's own sideways y axis (positive looks
    down). Multiplying the two quaternions gives the combined rotation, and Webots
    stores a rotation as a unit axis and an angle.

    Args:
        yaw_rad: Compass direction of the view in radians (0 = east, counter-clockwise).
        pitch_rad: How far the view looks down in radians (0 = horizontal, pi/2 = straight down).

    Returns:
        ((x, y, z) unit axis, angle in radians).
    """
    w = math.cos(yaw_rad / 2) * math.cos(pitch_rad / 2)
    axis = (
        -math.sin(yaw_rad / 2) * math.sin(pitch_rad / 2),
        math.cos(yaw_rad / 2) * math.sin(pitch_rad / 2),
        math.sin(yaw_rad / 2) * math.cos(pitch_rad / 2),
    )
    norm = math.sqrt(sum(a * a for a in axis))
    if norm == 0.0:
        return (0.0, 0.0, 1.0), 0.0  # no rotation at all; any axis will do
    return (axis[0] / norm, axis[1] / norm, axis[2] / norm), 2 * math.acos(w)


def _image_x_y(point: tuple[float, float, float], camera: tuple[float, float, float]) -> tuple[float, float]:
    """Project a point into the start view (a pinhole camera looking north and down).

    Args:
        point: (x, y, z) of the point in metres.
        camera: (x, y, z) of the camera in metres.

    Returns:
        (x, y) in the image: -1 is the left / bottom edge, +1 the right / top edge.
    """
    forward = (0.0, math.cos(VIEW_PITCH_RAD), -math.sin(VIEW_PITCH_RAD))
    up = (0.0, math.sin(VIEW_PITCH_RAD), math.cos(VIEW_PITCH_RAD))
    v = [p - c for p, c in zip(point, camera, strict=True)]
    depth_m = sum(a * b for a, b in zip(v, forward, strict=True))
    half_width = math.tan(VIEW_FIELD_OF_VIEW_RAD / 2)  # at 1 m depth
    half_height = half_width / VIEW_ASPECT
    x = v[0] / depth_m / half_width  # the camera's right is east (+x)
    y = sum(a * b for a, b in zip(v, up, strict=True)) / depth_m / half_height
    return x, y


def view_position(layout: Layout) -> tuple[float, float, float]:
    """Find a start view position that shows the whole maze, with a free strip for the overlay.

    The camera looks north and down at VIEW_PITCH_RAD. It starts close to the maze
    and steps back until every corner of the maze (on the floor and at the top of
    the signs) lies inside the picture, leaving VIEW_MARGIN at the edges and
    VIEW_OVERLAY_STRIP free on the left. To leave the strip, the camera is moved
    west, so the maze appears right of the middle.

    Args:
        layout: The maze, used for its size.

    Returns:
        (x, y, z) of the camera in metres.
    """
    half_x_m = layout.n_cols * layout.cell_size_m / 2
    half_y_m = layout.n_rows * layout.cell_size_m / 2
    top_m = WALL_HEIGHT_M + SIGN_HEIGHT_M
    corners = [(sx * half_x_m, sy * half_y_m, z) for sx in (-1, 1) for sy in (-1, 1) for z in (0.0, top_m)]
    # The maze must lie between these image edges (-1 = left edge of the view).
    left, right = -1 + 2 * VIEW_OVERLAY_STRIP + VIEW_MARGIN, 1 - VIEW_MARGIN
    distance_m = max(half_x_m, half_y_m)
    while True:
        # Aim the middle of the free part of the view at the maze centre: at the
        # maze centre's depth the view is 2 * distance * tan(fov / 2) wide.
        shift_m = (left + right) / 2 * distance_m * math.tan(VIEW_FIELD_OF_VIEW_RAD / 2)
        camera = (-shift_m, -distance_m * math.cos(VIEW_PITCH_RAD), distance_m * math.sin(VIEW_PITCH_RAD))
        points = [_image_x_y(corner, camera) for corner in corners]
        if all(left <= x <= right and abs(y) <= 1 - VIEW_MARGIN for x, y in points):
            return camera
        distance_m += VIEW_STEP_M


def _viewpoint_node(layout: Layout) -> str:
    """Build the start camera view: from the south, looking north and down at the whole maze.

    Args:
        layout: The maze, used for its size.

    Returns:
        A Viewpoint node.
    """
    axis, angle_rad = view_rotation(math.pi / 2, VIEW_PITCH_RAD)  # yaw pi/2 = looking north
    x_m, y_m, z_m = view_position(layout)
    orientation = " ".join(f"{a:.6f}" for a in axis)
    return (
        f"Viewpoint {{\n  fieldOfView {VIEW_FIELD_OF_VIEW_RAD}\n  orientation {orientation} {angle_rad:.6f}\n"
        f"  position {x_m:.4f} {y_m:.4f} {z_m:.4f}\n}}\n"
    )


def _epuck_node(
    layout: Layout, def_name: str, row: int, col: int, heading_rad: float = 0.0, controller: str = ROBOT_CONTROLLER
) -> str:
    """Build the Webots text for one e-puck with all sensors the project needs.

    Device names are the Webots defaults (listed in SPEC section 5):
    ground sensors ``gs0``-``gs2`` (added here) and ``compass`` (added in the
    turret slot). The radio ``emitter`` and ``receiver`` are already built into
    the E-puck PROTO (channel 1), so they are not added again: a second device
    with the same name would make ``getDevice()`` ambiguous.
    Each robot also gets a unique name (e.g. "robot_1"): Webots requires unique robot
    names, and the scout takes its id from it.

    Args:
        layout: The maze, used for coordinates.
        def_name: Webots DEF name, e.g. "ROBOT_1".
        row: Start cell row.
        col: Start cell column.
        heading_rad: Direction the robot faces, counter-clockwise from east.
        controller: Controller folder name, or "<none>" for no controller.

    Returns:
        An E-puck node, facing east unless a heading is given.
    """
    x_m, y_m = cell_center_m(layout, row, col)
    # No rotation line for the usual east-facing start, so existing worlds do not change.
    rotation = f"  rotation 0 0 1 {heading_rad:.4f}\n" if heading_rad else ""
    return f"""DEF {def_name} E-puck {{
  translation {x_m:.4f} {y_m:.4f} {ROBOT_START_Z_M:.4f}
{rotation}  name "{def_name.lower()}"
  controller "{controller}"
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


def build_world(layout: Layout, robot_controller: str = ROBOT_CONTROLLER) -> str:
    """Create the full .wbt file text for a layout.

    Args:
        layout: The validated maze.
        robot_controller: Controller of both robots ("scout", or "<none>" for the dev worlds).

    Returns:
        The world file content.
    """
    width_m = layout.n_cols * layout.cell_size_m
    depth_m = layout.n_rows * layout.cell_size_m
    parts = [
        WORLD_HEADER,
        f"WorldInfo {{\n  basicTimeStep {TIME_STEP_MS}\n}}\n",
        _viewpoint_node(layout),
        "TexturedBackground {\n}\n",
        "TexturedBackgroundLight {\n}\n",
        (
            f"RectangleArena {{\n  floorSize {width_m:.4f} {depth_m:.4f}\n"
            f"  floorTileSize {FLOOR_TEXTURE_SIZE_M:.4f} {FLOOR_TEXTURE_SIZE_M:.4f}\n"
            f'  floorAppearance Parquetry {{\n    type "{FLOOR_PARQUET_TYPE}"\n  }}\n'
            f"  wallHeight {WALL_HEIGHT_M:.4f}\n}}\n"
        ),
    ]
    parts += [_wall_node(layout, i, run) for i, run in enumerate(wall_runs(layout))]
    parts += [_survivor_node(layout, i, r, c) for i, (r, c) in enumerate(cells_with(layout, SURVIVOR_CHAR))]
    parts += [_hazard_node(layout, i, r, c) for i, (r, c) in enumerate(cells_with(layout, HAZARD_CHAR))]
    starts = start_cells(layout)
    parts += [_exit_tile_node(layout, i, r, c) for i, (r, c, _) in enumerate(starts)]
    parts += [letter for i, (r, c, _) in enumerate(starts) if (letter := _floor_letter_node(layout, i, r, c))]
    parts += [sign for i, (r, c, _) in enumerate(starts) if (sign := _exit_sign_node(layout, i, r, c))]
    for name, (r, c, direction) in zip(ROBOT_DEF_NAMES, starts, strict=False):
        parts.append(_epuck_node(layout, name, r, c, heading_rad(direction), robot_controller))
    # The Supervisor is a robot without a body that can read every true position.
    # Its receiver hears the scouts' radio (channel 1) for the demo overlay; each
    # receiver gets its own copy of a packet, so the robots lose nothing.
    parts.append(
        f'Robot {{\n  name "supervisor"\n  controller "{SUPERVISOR_CONTROLLER}"\n  supervisor TRUE\n'
        f"  children [\n    Receiver {{\n      channel {RADIO_CHANNEL}\n    }}\n  ]\n}}\n"
    )
    return "\n".join(parts)


def main(argv: list[str]) -> int:
    """Command line entry point.

    Args:
        argv: The layout .txt file, the .wbt file to write, and optionally
            ``--cell-size <metres>`` (default CELL_SIZE_M).

    Returns:
        Process exit code: 0 on success, 2 on wrong usage (argparse exits with 2).
    """
    parser = argparse.ArgumentParser(description="Generate a Webots world from a text layout.")
    parser.add_argument("layout", help="layout .txt file")
    parser.add_argument("world", help=".wbt file to write")
    parser.add_argument(
        "--cell-size",
        type=float,
        default=CELL_SIZE_M,
        metavar="METRES",
        help=f"cell (= corridor) width in metres; default {CELL_SIZE_M}",
    )
    args = parser.parse_args(argv)
    layout = parse_layout(Path(args.layout).read_text(encoding="utf-8"), args.cell_size)
    Path(args.world).write_text(build_world(layout), encoding="utf-8")
    print(f"wrote {args.world} ({layout.n_cols}x{layout.n_rows} cells of {layout.cell_size_m * 100:g} cm)")
    steps, to_b = round_trip_split(layout)
    if to_b > 0:
        print(f"right-hand round trip {steps} cell steps; A->B {to_b} ({100 * to_b / steps:.0f}%), B->A {steps - to_b}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
