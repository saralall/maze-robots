"""Generate a Webots maze world (.wbt) from a text layout (an offline tool, not run in Webots).

Layout characters (one character = one 30 cm cell):
    #  wall                 .  corridor floor
    S  entrance A: robot 1 starts here facing east
    <  entrance B: robot 2 starts here facing west
    R  survivor (red cylinder, found by the camera)
    H  hazard (black floor tile, found by the floor sensors)

The robots follow the right wall, so the start cells are dead ends and each robot starts
facing the closed end. The e-pucks get ground sensors and a compass; a Supervisor robot
runs supervisor_logger.

Usage:
    uv run python scripts/gen_maze.py worlds/layouts/maze_a.txt worlds/maze_a.wbt
"""

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path

CELL_SIZE_M = 0.30  # 30 cm corridors: wide enough for two robots to pass
WALL_HEIGHT_M = 0.1
SURVIVOR_RADIUS_M = 0.03
SURVIVOR_HEIGHT_M = 0.1
# A survivor in a dead end stands this far (centre) from the right wall: in the lane of
# a robot hugging the wall (2.4 cm gap + 3.7 cm body radius), so the front IR stops the
# robot about 2 cm in front of it. In the cell centre the robot would pass 9 cm beside
# it and never have it within 15 cm in view. At 6 cm and more the side IR saw the
# cylinder and the robot drove an extra turn around it.
SURVIVOR_LANE_OFFSET_M = 0.045
# The floor sensors need the hazard tile to have a bounding object. The e-puck's
# collision box is only 0.1 mm above the floor, so a 1 mm tile stopped it like a wall:
# the tile's collision box is sunk into the floor with only its top 0.05 mm above it
# (at exactly floor level the sensors mostly saw the floor).
HAZARD_THICKNESS_M = 0.001
HAZARD_COLLISION_TOP_M = 0.00005
HAZARD_VISUAL_TOP_M = 0.0005  # drawn a little higher, so it does not flicker with the floor
TIME_STEP_MS = 32  # the controllers read it back with getBasicTimeStep()
ROBOT_START_Z_M = 0.0  # the e-puck's origin is at the bottom of its wheels

# Looks (RGB 0..1), limited by the sensors: the floor stays light and plain (the floor
# sensors find hazards by darkness; the default chequered floor has dark squares), and
# nothing but the survivors is red (the camera looks for red).
FLOOR_PARQUET_TYPE = "light strip"
FLOOR_TEXTURE_SIZE_M = 0.5
WALL_COLOR = (0.85, 0.82, 0.76)  # light warm plaster
# Start/exit tile: visual only, no bounding object.
EXIT_TILE_COLOR = (0.7, 0.9, 0.7)
EXIT_TILE_HEIGHT_M = 0.0005  # just above the floor, so it does not flicker with it
ENTRANCE_NAMES = "AB"  # A: robot 1's start, B: robot 2's start
# "EXIT A" / "EXIT B" sign on the wall north of each start cell, above the IR sensors'
# reach and without bounding object.
SIGN_WIDTH_M = 0.3
SIGN_HEIGHT_M = 0.12
SIGN_THICKNESS_M = 0.01
SIGN_COLOR = (0.0, 0.55, 0.25)  # emergency-exit green
LETTER_COLOR = (1.0, 1.0, 1.0)
LETTER_WIDTH_M = 0.04
LETTER_HEIGHT_M = 0.08
LETTER_STROKE_M = 0.012
LETTER_GAP_M = 0.015
LETTER_SPACE_M = 0.02
LETTER_EXTRA_DEPTH_M = 0.004  # letters stick out on both faces of the board
# Large entrance letter on the start tile, visual only, green (not black like a hazard,
# not red like a survivor). Runs with the letters gave the same robot logs as without.
FLOOR_LETTER_HEIGHT_M = 0.2
FLOOR_LETTER_WIDTH_M = 0.13
FLOOR_LETTER_STROKE_M = 0.03
FLOOR_LETTER_THICKNESS_M = 0.001
# Start view from the south (north up, as in the layouts and charts), showing the whole
# maze in a 16:9 window with the left quarter free for the overlay.
VIEW_PITCH_RAD = 0.95  # 0 is horizontal
VIEW_FIELD_OF_VIEW_RAD = 0.785  # Webots' default
VIEW_ASPECT = 16 / 9
VIEW_OVERLAY_STRIP = 0.25
VIEW_MARGIN = 0.05
VIEW_STEP_M = 0.01

WALL_CHAR = "#"
FLOOR_CHAR = "."
START_CHAR = "S"
SURVIVOR_CHAR = "R"
HAZARD_CHAR = "H"
SECOND_START_CHAR = "<"
VALID_CHARS = {WALL_CHAR, FLOOR_CHAR, START_CHAR, SECOND_START_CHAR, SURVIVOR_CHAR, HAZARD_CHAR}

# Grid directions as (row step, column step); row 0 is north. Listed counter-clockwise
# (east, north, west, south), so index + 1 is a left turn and index - 1 a right turn.
DIRECTIONS = ((0, 1), (-1, 0), (0, -1), (1, 0))
EAST, WEST = 0, 2

ROBOT_DEF_NAMES = ("ROBOT_1", "ROBOT_2")  # the supervisor finds the robots by these names
SUPERVISOR_CONTROLLER = "supervisor_logger"
RADIO_CHANNEL = 1  # the scouts' channel; the supervisor listens on it too
ROBOT_CONTROLLER = "scout"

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
    """A parsed maze drawing; row 0 is the north edge."""

    rows: tuple[str, ...]
    cell_size_m: float = CELL_SIZE_M

    @property
    def n_rows(self) -> int:
        return len(self.rows)

    @property
    def n_cols(self) -> int:
        return len(self.rows[0])


def parse_layout(text: str) -> Layout:
    """Check a layout drawing and turn it into a Layout (ValueError if it is invalid)."""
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
        raise ValueError(
            f"layout may have at most one second start cell {SECOND_START_CHAR!r}, found {n_second}"
        )
    return Layout(rows)


def cell_center_m(layout: Layout, row: float, col: float) -> tuple[float, float]:
    """Convert a cell position to world coordinates.

    The arena is centred on the world origin. Webots uses x = east, y = north,
    z = up, so row 0 (the top line of the drawing) has the largest y.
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
    """Find every cell with a given character."""
    return [
        (row_index, col_index)
        for row_index, row in enumerate(layout.rows)
        for col_index, found in enumerate(row)
        if found == char
    ]


def start_cells(layout: Layout) -> list[tuple[int, int, int]]:
    """Find the robots' start cells and the direction each robot faces."""
    cells = [(r, c, EAST) for r, c in cells_with(layout, START_CHAR)]
    cells += [(r, c, WEST) for r, c in cells_with(layout, SECOND_START_CHAR)]
    return cells


def heading_rad(direction: int) -> float:
    """Convert a DIRECTIONS index to a heading (radians, counter-clockwise from east)."""
    return direction * math.pi / 2


def open_neighbours(layout: Layout, row: int, col: int, blocked: str = WALL_CHAR) -> list[int]:
    """List the directions in which a cell has a neighbour that is not blocked."""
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
    """Length of the round trip and of its first part, from entrance A to entrance B."""
    path = right_hand_round_trip(layout)
    second = start_cells(layout)[1:]
    if not second:
        return len(path) - 1, -1
    target = second[0][:2]
    return len(path) - 1, path.index(target) if target in path else -1


def _rgb(color: tuple[float, float, float]) -> str:
    """Format an RGB colour for a Webots file."""
    return " ".join(f"{channel:g}" for channel in color)


def _box_shape(size_m: tuple[float, float, float], color: tuple[float, float, float]) -> str:
    """Build a plain, matt coloured box shape (no bounding object)."""
    size = " ".join(f"{length:.4f}" for length in size_m)
    return (
        f"Shape {{ appearance PBRAppearance {{ baseColor {_rgb(color)} roughness 1 metalness 0 }} "
        f"geometry Box {{ size {size} }} }}"
    )


def _wall_node(layout: Layout, index: int, run: tuple[int, int, int]) -> str:
    """Build the Webots text for one wall run."""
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
    """Build the Webots text for one survivor (red cylinder)."""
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
    """Build the Webots text for one hazard (black floor tile)."""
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
    """Lay out a line of sign text as bars, centred on the sign."""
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
    """Build the large entrance letter (A or B) lying on one start tile."""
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
    """Project a point into the start view (a pinhole camera looking north and down)."""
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
    """Build the start camera view: from the south, looking north and down at the whole maze."""
    axis, angle_rad = view_rotation(math.pi / 2, VIEW_PITCH_RAD)  # yaw pi/2 = looking north
    x_m, y_m, z_m = view_position(layout)
    orientation = " ".join(f"{a:.6f}" for a in axis)
    return (
        f"Viewpoint {{\n  fieldOfView {VIEW_FIELD_OF_VIEW_RAD}\n  orientation {orientation} {angle_rad:.6f}\n"
        f"  position {x_m:.4f} {y_m:.4f} {z_m:.4f}\n}}\n"
    )


def _epuck_node(layout: Layout, def_name: str, row: int, col: int, heading_rad: float = 0.0) -> str:
    """One e-puck with ground sensors and a compass added (emitter and receiver are built in).

    Webots needs unique robot names; the scout takes its id from the name (robot_1, robot_2).
    """
    x_m, y_m = cell_center_m(layout, row, col)
    # No rotation line for the usual east-facing start, so existing worlds do not change.
    rotation = f"  rotation 0 0 1 {heading_rad:.4f}\n" if heading_rad else ""
    return f"""DEF {def_name} E-puck {{
  translation {x_m:.4f} {y_m:.4f} {ROBOT_START_Z_M:.4f}
{rotation}  name "{def_name.lower()}"
  controller "{ROBOT_CONTROLLER}"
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
    """Create the full .wbt file text for a layout."""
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
        parts.append(_epuck_node(layout, name, r, c, heading_rad(direction)))
    # The Supervisor is a robot without a body that can read every true position.
    # Its receiver hears the scouts' radio (channel 1) for the demo overlay; each
    # receiver gets its own copy of a packet, so the robots lose nothing.
    parts.append(
        f'Robot {{\n  name "supervisor"\n  controller "{SUPERVISOR_CONTROLLER}"\n  supervisor TRUE\n'
        f"  children [\n    Receiver {{\n      channel {RADIO_CHANNEL}\n    }}\n  ]\n}}\n"
    )
    return "\n".join(parts)


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(description="Generate a Webots world from a text layout.")
    parser.add_argument("layout", help="layout .txt file")
    parser.add_argument("world", help=".wbt file to write")
    args = parser.parse_args(argv)
    layout = parse_layout(Path(args.layout).read_text(encoding="utf-8"))
    Path(args.world).write_text(build_world(layout), encoding="utf-8")
    print(f"wrote {args.world} ({layout.n_cols}x{layout.n_rows} cells of {layout.cell_size_m * 100:g} cm)")
    steps, to_b = round_trip_split(layout)
    if to_b > 0:
        print(f"right-hand round trip {steps} cell steps; A->B {to_b} ({100 * to_b / steps:.0f}%), B->A {steps - to_b}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
