"""Generate a Webots maze world (.wbt) from a simple text layout.

Purpose: the team designs mazes as ASCII drawings (easy to review in Git and to
change) and this script turns them into world files, so nobody has to place
walls by hand in the Webots GUI.

Devices used: none itself. The generated e-pucks get ground sensors (gs0-gs2)
and a compass (their built-in emitter and receiver are kept), plus a Supervisor robot that runs the
supervisor_logger controller. This script is an offline tool and never runs
inside Webots.

Looks: a light parquet floor, light plaster walls, pale green start/exit tiles
and a green "EXIT" sign. The colours are limited by the sensors; see the
"Looks" constants below for the reasons.

Layout characters (one character = one square cell, CELL_SIZE_M wide by default;
the width can be changed with --cell-size, see Usage):

    #  wall
    .  empty corridor floor
    S  start / exit cell of robot 1; the e-puck starts here, facing east (+x)
    2  optional start cell of robot 2, a separate cell away from S (the two start
       cells must not touch); also facing east
    <  like 2, but robot 2 faces west (-x). Only for dev worlds in which two
       robots meet head-on (worlds/layouts/dev/passing_30.txt); a layout may have
       either a 2 or a <, not both
    R  survivor (red cylinder, found by the camera)
    H  hazard (black floor patch, found by the floor sensors)

Usage:
    uv run python scripts/gen_maze.py worlds/layouts/test_corridor.txt worlds/test_corridor.wbt
    uv run python scripts/gen_maze.py worlds/layouts/dev/corners.txt worlds/dev/corners_30.wbt --cell-size 0.30
"""

import argparse
import math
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
# Start/exit tile under the robots: pale green, purely visual. It has no bounding
# object, so the floor sensors' rays pass through it and still see the floor.
EXIT_TILE_COLOR = (0.7, 0.9, 0.7)
EXIT_TILE_HEIGHT_M = 0.0005  # just above the floor, so it does not flicker with it
# "EXIT" sign standing on the wall just south of the start cell. It is above the
# IR sensors' reach (they look sideways at about 2 cm height) and has no bounding
# object, so the robots cannot detect it or bump into it.
SIGN_WIDTH_M = 0.3
SIGN_HEIGHT_M = 0.12
SIGN_THICKNESS_M = 0.01
SIGN_COLOR = (0.0, 0.55, 0.25)  # emergency-exit green
LETTER_COLOR = (1.0, 1.0, 1.0)
LETTER_WIDTH_M = 0.05
LETTER_HEIGHT_M = 0.08
LETTER_STROKE_M = 0.012
LETTER_GAP_M = 0.02
# Letters are this much thicker than the board, so they stick out on both faces.
LETTER_EXTRA_DEPTH_M = 0.004
# Start view: from the north, looking south and down at the whole maze, so the
# exit sign (which faces into the maze, i.e. north) is readable in screenshots.
VIEW_PITCH_RAD = 0.95  # how far the view looks down; 0 is horizontal
VIEW_DISTANCE_FACTOR = 1.35  # camera distance from the maze centre / maze size

WALL_CHAR = "#"
FLOOR_CHAR = "."
START_CHAR = "S"
SURVIVOR_CHAR = "R"
HAZARD_CHAR = "H"
SECOND_START_CHAR = "2"
# Second robot start cell facing west; used by the head-on "passing" dev world.
SECOND_START_WEST_CHAR = "<"
VALID_CHARS = {
    WALL_CHAR, FLOOR_CHAR, START_CHAR, SECOND_START_CHAR, SECOND_START_WEST_CHAR, SURVIVOR_CHAR, HAZARD_CHAR,
}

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
        A Solid node with a flat black box that fills the whole cell. It keeps a
        bounding object, because the floor sensors only detect bounding objects.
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

    Each start cell gets its own tile: the two start cells are a few cells
    apart (so that neither robot blocks the other), and one tile around both
    would also cover the walls and corridors between them.

    Args:
        layout: The maze, used for coordinates.
        index: Running number, used to give the tile a unique name.
        row: Start cell row.
        col: Start cell column.

    Returns:
        A Solid node without a bounding object (visual only, invisible to sensors).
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


def _letter_strokes(letter: str) -> list[tuple[float, float, float, float, float]]:
    """Describe one sign letter as a few straight bars.

    Webots has no text node, so each letter is drawn from thin boxes.

    Args:
        letter: One of "E", "X", "I", "T".

    Returns:
        One (centre_x_m, centre_z_m, width_m, height_m, angle_rad) tuple per bar,
        relative to the letter's centre; angle tilts the bar within the sign.
    """
    w, h, s = LETTER_WIDTH_M, LETTER_HEIGHT_M, LETTER_STROKE_M
    top, bottom, left = h / 2 - s / 2, -h / 2 + s / 2, -w / 2 + s / 2
    # The two bars of the X run corner to corner of the letter box.
    diagonal, slope = math.hypot(w, h) - s, math.atan2(h, w)
    strokes = {
        "E": [(left, 0.0, s, h, 0.0), (0.0, top, w, s, 0.0), (0.0, 0.0, w, s, 0.0), (0.0, bottom, w, s, 0.0)],
        "X": [(0.0, 0.0, diagonal, s, slope), (0.0, 0.0, diagonal, s, -slope)],
        "I": [(0.0, 0.0, s, h, 0.0)],
        "T": [(0.0, top, w, s, 0.0), (0.0, 0.0, s, h, 0.0)],
    }
    return strokes[letter]


def _exit_sign_node(layout: Layout, start_row: int, start_col: int, center_x_m: float) -> str:
    """Build a green "EXIT" sign on top of the wall just south of the start cell.

    Args:
        layout: The maze, used for coordinates.
        start_row: Row of robot 1's start cell.
        start_col: Column of robot 1's start cell.
        center_x_m: World x of the sign centre in metres (middle of the start area).

    Returns:
        A Solid node without a bounding object, facing north into the maze, or an
        empty string if the cell south of the start cell is not a wall (the sign
        is only decoration, so a layout without a place for it is still valid).
        Also empty if the cells are narrower than the default CELL_SIZE_M.
    """
    if start_row + 1 >= layout.n_rows or layout.rows[start_row + 1][start_col] != WALL_CHAR:
        return ""
    if layout.cell_size_m < CELL_SIZE_M:
        # The sign is SIGN_WIDTH_M wide: much wider than a narrow maze's walls.
        return ""
    _, y_m = cell_center_m(layout, start_row + 1, start_col)
    letters = "EXIT"
    widths = [LETTER_STROKE_M if letter == "I" else LETTER_WIDTH_M for letter in letters]
    letter_x_m = -(sum(widths) + LETTER_GAP_M * (len(letters) - 1)) / 2
    # Letters stick out slightly on both faces of the board, so they are not hidden.
    letter_depth_m = SIGN_THICKNESS_M + LETTER_EXTRA_DEPTH_M
    children = [_box_shape((SIGN_WIDTH_M, SIGN_THICKNESS_M, SIGN_HEIGHT_M), SIGN_COLOR)]
    for letter, width_m in zip(letters, widths, strict=True):
        center_m = letter_x_m + width_m / 2
        for x_m, z_m, bar_w_m, bar_h_m, angle_rad in _letter_strokes(letter):
            bar = _box_shape((bar_w_m, letter_depth_m, bar_h_m), LETTER_COLOR)
            children.append(
                f"Pose {{ translation {center_m + x_m:.4f} 0 {z_m:.4f} rotation 0 1 0 {angle_rad:.4f} children [ {bar} ] }}"
            )
        letter_x_m += width_m + LETTER_GAP_M
    body = "\n    ".join(children)
    # Rotating by pi about z turns the sign's front to face north (+y), and makes
    # the sign's local +x point west, which is "to the right" for a reader there.
    return f"""Solid {{
  translation {center_x_m:.4f} {y_m:.4f} {WALL_HEIGHT_M + SIGN_HEIGHT_M / 2:.4f}
  rotation 0 0 1 {math.pi:.4f}
  children [
    {body}
  ]
  name "exit_sign"
}}
"""


def _viewpoint_node(layout: Layout) -> str:
    """Build the start camera view: from the north, looking south and down at the maze.

    Webots stores an orientation as a rotation axis and angle. The view is a turn
    of -90 degrees about the vertical z axis (to face south), followed by a tilt
    of VIEW_PITCH_RAD about the camera's own sideways y axis (to look down).
    Multiplying the two quaternions gives the combined rotation.

    Args:
        layout: The maze, used for its size.

    Returns:
        A Viewpoint node.
    """
    yaw_rad, pitch_rad = -math.pi / 2, VIEW_PITCH_RAD
    w = math.cos(yaw_rad / 2) * math.cos(pitch_rad / 2)
    axis = (
        -math.sin(yaw_rad / 2) * math.sin(pitch_rad / 2),
        math.cos(yaw_rad / 2) * math.sin(pitch_rad / 2),
        math.sin(yaw_rad / 2) * math.cos(pitch_rad / 2),
    )
    norm = math.sqrt(sum(a * a for a in axis))
    angle_rad = 2 * math.acos(w)
    # Step back from the maze centre against the viewing direction (south, down).
    distance_m = VIEW_DISTANCE_FACTOR * max(layout.n_cols, layout.n_rows) * layout.cell_size_m
    y_m, z_m = distance_m * math.cos(pitch_rad), distance_m * math.sin(pitch_rad)
    orientation = " ".join(f"{a / norm:.6f}" for a in axis)
    return f"Viewpoint {{\n  orientation {orientation} {angle_rad:.6f}\n  position 0 {y_m:.4f} {z_m:.4f}\n}}\n"


def _epuck_node(layout: Layout, def_name: str, row: int, col: int, heading_rad: float = 0.0) -> str:
    """Build the Webots text for one e-puck with all sensors the project needs.

    Device names are the Webots defaults (listed in SPEC section 5):
    ground sensors ``gs0``-``gs2`` (added here) and ``compass`` (added in the
    turret slot). The radio ``emitter`` and ``receiver`` are already built into
    the E-puck PROTO (channel 1), so they are not added again: a second device
    with the same name would make ``getDevice()`` ambiguous.
    The controller is left empty until the team has a scout controller.
    Each robot also gets a unique name (e.g. "robot_1"), because Webots requires
    robot names to be unique and both would otherwise be called "e-puck".
    The robot id (1 or 2) is passed as the controller's first argument, so the
    scout controller can read it from ``sys.argv[1]``.

    Args:
        layout: The maze, used for coordinates.
        def_name: Webots DEF name, e.g. "ROBOT_1".
        row: Start cell row.
        col: Start cell column.
        heading_rad: Direction the robot faces, counter-clockwise from east.

    Returns:
        An E-puck node, facing east unless a heading is given.
    """
    x_m, y_m = cell_center_m(layout, row, col)
    robot_id = def_name.split("_")[-1]  # "ROBOT_1" -> "1"
    # No rotation line for the usual east-facing start, so existing worlds do not change.
    rotation = f"  rotation 0 0 1 {heading_rad:.4f}\n" if heading_rad else ""
    return f"""DEF {def_name} E-puck {{
  translation {x_m:.4f} {y_m:.4f} {ROBOT_START_Z_M:.4f}
{rotation}  name "{def_name.lower()}"
  controller "<none>"
  controllerArgs [
    "{robot_id}"
  ]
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
    west_cells = cells_with(layout, SECOND_START_WEST_CHAR)
    start_cells = cells_with(layout, START_CHAR) + cells_with(layout, SECOND_START_CHAR) + west_cells
    parts += [_exit_tile_node(layout, i, r, c) for i, (r, c) in enumerate(start_cells)]
    start_x_m = sum(cell_center_m(layout, r, c)[0] for r, c in start_cells) / len(start_cells)
    sign = _exit_sign_node(layout, *start_cells[0], start_x_m)
    if sign:
        parts.append(sign)
    for name, (r, c) in zip(ROBOT_DEF_NAMES, start_cells, strict=False):
        parts.append(_epuck_node(layout, name, r, c, math.pi if (r, c) in west_cells else 0.0))
    # The Supervisor is a robot without a body that can read every true position.
    parts.append(f'Robot {{\n  name "supervisor"\n  controller "{SUPERVISOR_CONTROLLER}"\n  supervisor TRUE\n}}\n')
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
        "--cell-size", type=float, default=CELL_SIZE_M, metavar="METRES",
        help=f"cell (= corridor) width in metres; default {CELL_SIZE_M}",
    )
    args = parser.parse_args(argv)
    layout = parse_layout(Path(args.layout).read_text(encoding="utf-8"), args.cell_size)
    Path(args.world).write_text(build_world(layout), encoding="utf-8")
    print(f"wrote {args.world} ({layout.n_cols}x{layout.n_rows} cells of {layout.cell_size_m * 100:g} cm)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
