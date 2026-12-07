import math
from pathlib import Path

import pytest

import gen_maze

ROOT = Path(__file__).resolve().parent.parent


def rotate(axis, angle_rad, v):
    """Rotate a vector about a unit axis (Rodrigues' formula)"""
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    dot = sum(a * b for a, b in zip(axis, v, strict=True))
    cross = (axis[1] * v[2] - axis[2] * v[1], axis[2] * v[0] - axis[0] * v[2], axis[0] * v[1] - axis[1] * v[0])
    return [v[i] * c + cross[i] * s + axis[i] * dot * (1 - c) for i in range(3)]


def test_view_rotation_looks_where_asked():
    """The camera's forward axis (local x) points along the yaw, tilted down by the pitch"""
    axis, angle_rad = gen_maze.view_rotation(math.pi / 2, 0.5)
    forward = rotate(axis, angle_rad, (1.0, 0.0, 0.0))
    assert math.isclose(forward[0], 0.0, abs_tol=1e-9)
    assert math.isclose(forward[1], math.cos(0.5))
    assert math.isclose(forward[2], -math.sin(0.5))


def test_view_rotation_without_turn():
    """No yaw and no pitch is no rotation (and no division by zero)"""
    assert gen_maze.view_rotation(0.0, 0.0) == ((0.0, 0.0, 1.0), 0.0)


SMALL = """
#####
#S.R#
#.#H#
#####
"""


def test_parse_accepts_valid_layout():
    """A well-formed drawing is parsed with the right number of rows and columns"""
    layout = gen_maze.parse_layout(SMALL)
    assert (layout.n_rows, layout.n_cols) == (4, 5)


def test_parse_rejects_unknown_character():
    """A character outside the legend is reported, so typos in a layout are caught early"""
    with pytest.raises(ValueError, match="unknown character"):
        gen_maze.parse_layout("###\n#S?\n###")


def test_parse_rejects_uneven_rows():
    """Rows of different lengths are reported with the row number"""
    with pytest.raises(ValueError, match="row 1"):
        gen_maze.parse_layout("####\n#S.\n####")


def test_parse_rejects_missing_or_double_start():
    """A layout needs exactly one robot 1 start cell S"""
    with pytest.raises(ValueError, match="found 0"):
        gen_maze.parse_layout("###\n#.#\n###")
    with pytest.raises(ValueError, match="found 2"):
        gen_maze.parse_layout("####\n#SS#\n####")


def test_parse_rejects_empty():
    """An empty file is rejected instead of producing an empty world"""
    with pytest.raises(ValueError, match="empty"):
        gen_maze.parse_layout("\n\n")


def test_wall_runs_merge_neighbours():
    """Neighbouring wall cells in a row become one long wall box"""
    layout = gen_maze.parse_layout(SMALL)
    runs = gen_maze.wall_runs(layout)
    # whole top row is one run
    assert (0, 0, 4) in runs
    # side walls are separate runs
    assert (1, 0, 0) in runs and (1, 4, 4) in runs
    assert (2, 0, 0) in runs and (2, 2, 2) in runs and (2, 4, 4) in runs


def test_cell_center_is_symmetric_around_origin():
    """The maze is centred on the world origin, with row 0 at the north (+y)"""
    layout = gen_maze.parse_layout(SMALL)
    x_nw, y_nw = gen_maze.cell_center_m(layout, 0, 0)
    x_se, y_se = gen_maze.cell_center_m(layout, 3, 4)
    assert x_nw == pytest.approx(-x_se)
    assert y_nw == pytest.approx(-y_se)
    # row 0 is north, so +y
    assert y_nw > 0


def test_cell_center_spacing_is_one_cell():
    """Neighbouring cells are exactly one cell size (30 cm by default) apart"""
    layout = gen_maze.parse_layout(SMALL)
    x0, _ = gen_maze.cell_center_m(layout, 1, 1)
    x1, _ = gen_maze.cell_center_m(layout, 1, 2)
    assert x1 - x0 == pytest.approx(gen_maze.CELL_SIZE_M)


def test_build_world_contains_expected_nodes():
    """The world has one robot, survivor, hazard, the walls and the right floor size"""
    world = gen_maze.build_world(gen_maze.parse_layout(SMALL))
    assert world.startswith("#VRML_SIM R2025a utf8")
    assert world.count("E-puck {") == 1
    assert world.count('name "survivor_') == 1
    # since Webots R2022a a Cylinder already stands along z, so no rotation is needed
    assert "rotation 1 0 0" not in world
    assert world.count('name "hazard_') == 1
    assert 'name "wall_0"' in world
    # 5 x 4 cells of 30 cm
    assert "floorSize 1.5000 1.2000" in world


def test_start_cell_position_in_world():
    """The e-puck is placed at the centre of the S cell"""
    layout = gen_maze.parse_layout(SMALL)
    x_m, y_m = gen_maze.cell_center_m(layout, 1, 1)
    world = gen_maze.build_world(layout)
    assert f"translation {x_m:.4f} {y_m:.4f} {gen_maze.ROBOT_START_Z_M:.4f}" in world


TWO_ROBOTS = """
#####
#S.<#
#####
"""


def test_single_robot_world_has_devices_and_supervisor():
    """A robot gets the extra sensors, no duplicate radio, and the world gets the logger"""
    world = gen_maze.build_world(gen_maze.parse_layout(SMALL))
    assert world.count("DEF ROBOT_1 E-puck") == 1
    assert "ROBOT_2" not in world
    assert world.count("E-puckGroundSensors {") == 1
    assert 'name "compass"' in world
    # emitter and receiver are built into the E-puck PROTO, adding them again would duplicate names.
    # The only Receiver is the supervisor's (demo overlay), so it comes after the robot
    assert "Emitter {" not in world and world.count("Receiver {") == 1
    assert world.index("Receiver {") > world.index('controller "supervisor_logger"')
    assert 'controller "supervisor_logger"' in world
    assert "supervisor TRUE" in world


def test_second_start_cell_adds_second_robot():
    """A '<' cell adds a second robot with a unique name at that cell"""
    layout = gen_maze.parse_layout(TWO_ROBOTS)
    world = gen_maze.build_world(layout)
    assert "DEF ROBOT_1 E-puck" in world and "DEF ROBOT_2 E-puck" in world
    # Webots requires unique robot names
    assert 'name "robot_1"' in world and 'name "robot_2"' in world
    x1, _ = gen_maze.cell_center_m(layout, 1, 1)
    x2, _ = gen_maze.cell_center_m(layout, 1, 3)
    assert f"translation {x1:.4f}" in world.split("DEF ROBOT_1")[1].split("DEF ROBOT_2")[0]
    assert f"translation {x2:.4f}" in world.split("DEF ROBOT_2")[1]


def test_robots_are_named_by_id_without_controller_arguments():
    """The scout takes its id from its name, the runner adds the arguments it needs"""
    world = gen_maze.build_world(gen_maze.parse_layout(TWO_ROBOTS))
    assert 'name "robot_1"' in world and 'name "robot_2"' in world
    assert "controllerArgs" not in world


def test_hazard_is_drivable_but_detectable():
    """
    The hazard keeps a bounding object (floor sensors need it) whose top is barely above the floor.
    The e-puck's lowest collision box is 0.1 mm above the floor, so anything
    higher blocks it, a top exactly at the floor would hide the tile from the
    floor sensors.
    """
    assert 0 < gen_maze.HAZARD_COLLISION_TOP_M < 0.0001
    world = gen_maze.build_world(gen_maze.parse_layout(SMALL))
    hazard = world.split('name "hazard_0"')[1].split("\n}")[0]
    assert "boundingObject" in hazard
    top_z_m = gen_maze.HAZARD_COLLISION_TOP_M - gen_maze.HAZARD_THICKNESS_M / 2
    assert f"translation 0 0 {top_z_m:.6f}" in hazard


def test_exit_tiles_and_letters_are_invisible_to_sensors():
    """The decorations must have no bounding object, so no sensor can detect them, there are no signs"""
    world = gen_maze.build_world(gen_maze.parse_layout(TWO_ROBOTS))
    assert "exit_sign" not in world
    for name in ("exit_tile_0", "exit_tile_1", "entrance_letter_0", "entrance_letter_1"):
        node = world.split(f'name "{name}"')[0].rsplit("Solid {", 1)[1]
        assert "boundingObject" not in node
    # one tile per start cell, each exactly one cell in size
    assert world.count('name "exit_tile_') == 2
    assert f"size {gen_maze.CELL_SIZE_M:.4f} {gen_maze.CELL_SIZE_M:.4f}" in world


def test_floor_is_not_the_default_chequered_floor():
    """Dark chequered squares could look like hazards to the floor sensors"""
    world = gen_maze.build_world(gen_maze.parse_layout(SMALL))
    assert f'type "{gen_maze.FLOOR_PARQUET_TYPE}"' in world
    assert gen_maze.FLOOR_PARQUET_TYPE != "chequered"


def test_parse_rejects_two_second_starts():
    with pytest.raises(ValueError, match="at most one"):
        gen_maze.parse_layout("######\n#S.<<#\n######")


def test_west_facing_robot_is_rotated_by_pi():
    """Only the west-facing robot 2 gets a rotation line"""
    world = gen_maze.build_world(gen_maze.parse_layout("#####\n#S.<#\n#####"))
    robot_1 = world.split("DEF ROBOT_1")[1].split("DEF ROBOT_2")[0]
    robot_2 = world.split("DEF ROBOT_2")[1]
    assert "rotation" not in robot_1
    assert f"rotation 0 0 1 {math.pi:.4f}" in robot_2


def test_default_cell_size_is_30_cm():
    """30 cm corridors"""
    assert gen_maze.parse_layout(SMALL).cell_size_m == gen_maze.CELL_SIZE_M == pytest.approx(0.30)


# a small tree maze: S faces east into its alcove, < faces west into its alcove
TREE = """
#######
#<...S#
###.###
###R###
#######
"""


def test_start_cells_give_robot_and_heading():
    """S faces east, < faces west, robot 1 always comes first"""
    assert gen_maze.start_cells(gen_maze.parse_layout(TREE)) == [(1, 5, gen_maze.EAST), (1, 1, gen_maze.WEST)]
    assert gen_maze.heading_rad(gen_maze.EAST) == 0.0
    assert gen_maze.heading_rad(gen_maze.WEST) == pytest.approx(math.pi)


def test_right_hand_round_trip_drives_every_corridor_twice():
    """From S the walk goes out, into the side branch on its right, on to <, and back to S"""
    layout = gen_maze.parse_layout(TREE)
    trip = gen_maze.right_hand_round_trip(layout)
    # facing west out of S, the branch south of (1, 3) is on the left, so the robot passes it
    # first and takes it on the way back, when it is on the right
    assert trip == [
        (1, 5),
        (1, 4),
        (1, 3),
        (1, 2),
        (1, 1),
        (1, 2),
        (1, 3),
        (2, 3),
        (3, 3),
        (2, 3),
        (1, 3),
        (1, 4),
        (1, 5),
    ]
    assert gen_maze.round_trip_split(layout) == (12, 4)


def test_right_hand_round_trip_turns_back_at_hazards():
    """A hazard counts as a wall: the walk never enters it"""
    layout = gen_maze.parse_layout("#######\n#H...S#\n#######")
    trip = gen_maze.right_hand_round_trip(layout)
    assert (1, 1) not in trip
    assert trip == [(1, 5), (1, 4), (1, 3), (1, 2), (1, 3), (1, 4), (1, 5)]


def test_survivor_in_a_dead_end_stands_in_the_hugging_lane():
    """In a dead end the cylinder touches the end wall and stands SURVIVOR_LANE_OFFSET_M from the right wall"""
    layout = gen_maze.parse_layout(TREE)
    x_m, y_m = gen_maze.survivor_position_m(layout, 3, 3)
    cx, cy = gen_maze.cell_center_m(layout, 3, 3)
    half = layout.cell_size_m / 2
    # driving south into the dead end: the end wall is south (-y) and the right wall is west (-x)
    assert y_m == pytest.approx(cy - half + gen_maze.SURVIVOR_RADIUS_M)
    assert x_m == pytest.approx(cx - half + gen_maze.SURVIVOR_LANE_OFFSET_M)
    # the gap between cylinder and right wall is far too narrow for the 7.4 cm robot
    assert gen_maze.SURVIVOR_LANE_OFFSET_M - gen_maze.SURVIVOR_RADIUS_M < 0.074


def test_survivor_outside_a_dead_end_stays_in_the_cell_centre():
    """With two or more open neighbours there is no end wall, so the cylinder stays centred"""
    # R at (1, 3) has the floor to its west and a hazard to its south
    layout = gen_maze.parse_layout(SMALL)
    assert gen_maze.survivor_position_m(layout, 1, 3) == pytest.approx(gen_maze.cell_center_m(layout, 1, 3))


def test_floor_letters_name_the_entrances():
    """Entrance A (robot 1, S) gets an A on its start tile and entrance B (robot 2) a B"""
    layout = gen_maze.parse_layout("#######\n#S...<#\n#######")
    world = gen_maze.build_world(layout)
    for index in (0, 1):
        letter = world.split(f'name "entrance_letter_{index}"')[0].rsplit("Solid {", 1)[1]
        assert "boundingObject" not in letter
        x_m, y_m = gen_maze.cell_center_m(layout, 1, (1, 5)[index])
        assert f"translation {x_m:.4f} {y_m:.4f}" in letter
    letters = [world.split(f'name "entrance_letter_{i}"')[0].rsplit("Solid {", 1)[1] for i in (0, 1)]
    # A has 3 bars, B 6
    assert [letter.count("Pose {") for letter in letters] == [3, 6]


def test_letter_bars_stay_inside_the_letter_box():
    """Every bar of both letters ends inside the letter's width and height"""
    w, h, s = gen_maze.FLOOR_LETTER_WIDTH_M, gen_maze.FLOOR_LETTER_HEIGHT_M, gen_maze.FLOOR_LETTER_STROKE_M
    for letter in "AB":
        for x_m, up_m, length_m, _, angle_rad in gen_maze.letter_strokes(letter, w, h, s):
            for end in (-1, 1):
                end_x = x_m + end * length_m / 2 * math.cos(angle_rad)
                end_up = up_m - end * length_m / 2 * math.sin(angle_rad)
                assert abs(end_x) <= w / 2 + 1e-9, letter
                assert abs(end_up) <= h / 2 + 1e-9, letter


def test_start_view_looks_north_at_the_maze_centre():
    world = gen_maze.build_world(gen_maze.parse_layout(TWO_ROBOTS))
    view = world.split("Viewpoint {")[1].split("}")[0]
    # south of the centre, above it
    assert "position 0 -" in view
    # Webots' default
    assert "fieldOfView" not in view


def test_cell_of_inverts_cell_center():
    layout = gen_maze.parse_layout(TWO_ROBOTS)
    for row in range(layout.n_rows):
        for col in range(layout.n_cols):
            x_m, y_m = gen_maze.cell_center_m(layout, row, col)
            assert gen_maze.cell_of(layout, x_m + 0.1, y_m - 0.1) == (row, col)


# --- the final mazes in worlds/layouts/ fit the wall-hugging plan

LAYOUT_DIR = Path(__file__).resolve().parent.parent / "worlds" / "layouts"
FINAL_LAYOUTS = sorted(LAYOUT_DIR.glob("maze_*.txt"))

# longest allowed right-hand round trip, in cell steps (SPEC section 4: it must fit in
# 250 s). The first estimate was about 55 steps at 0.08 m/s, but in Webots the
# motion_test_30 controller needed 5.6-5.9 s per step including turns, dead ends and
# hazards (maze_b: 38 steps in 215 s, maze_c: 40 steps in 235 s), so 42 steps is the
# most that stays under 250 s
MAX_ROUND_TRIP_STEPS = 42
# entrance A to entrance B must be this share of the round trip, so both robots
# drive about the same distance (SPEC section 4)
MIN_SHARE_A_TO_B, MAX_SHARE_A_TO_B = 0.40, 0.60


def open_cells(layout, allow_hazard):
    """Return all cells a robot may stand on (everything except walls, and optionally hazards)"""
    blocked = {gen_maze.WALL_CHAR, gen_maze.HAZARD_CHAR}
    if allow_hazard:
        blocked = {gen_maze.WALL_CHAR}
    return {(r, c) for r, row in enumerate(layout.rows) for c, char in enumerate(row) if char not in blocked}


def reachable_from(cells, start):
    """Breadth-first search over 4-connected cells, returns every cell reachable from start"""
    seen = {start}
    queue = [start]
    while queue:
        r, c = queue.pop(0)
        for step in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if step in cells and step not in seen:
                seen.add(step)
                queue.append(step)
    return seen


def load_layout(path):
    """Read and parse one layout file"""
    return gen_maze.parse_layout(path.read_text(encoding="utf-8"))


def test_three_final_layouts_exist():
    """SPEC section 4 asks for three layouts (simple, medium, complex)"""
    assert len(FINAL_LAYOUTS) >= 3


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=[path.stem for path in FINAL_LAYOUTS])
def test_counts_match_spec(path):
    """Each maze has 3-5 survivors, 2-3 hazards and a second robot (SPEC section 4)"""
    layout = load_layout(path)
    n_survivors = len(gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR))
    n_hazards = len(gen_maze.cells_with(layout, gen_maze.HAZARD_CHAR))
    assert 3 <= n_survivors <= 5
    assert 2 <= n_hazards <= 3
    assert len(gen_maze.start_cells(layout)) == 2


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=[path.stem for path in FINAL_LAYOUTS])
def test_everything_reachable_without_hazards(path):
    """A hazard must never be the only route to a survivor, to robot 2, or to a floor cell"""
    layout = load_layout(path)
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    reachable = reachable_from(open_cells(layout, allow_hazard=False), start)
    targets = gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR) + [(r, c) for r, c, _ in gen_maze.start_cells(layout)]
    for cell in targets:
        assert cell in reachable, f"{path.name}: {cell} is not reachable"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=[path.stem for path in FINAL_LAYOUTS])
def test_no_unreachable_pockets(path):
    """Every open cell can be reached from the start, so no part of the maze is wasted"""
    layout = load_layout(path)
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    cells = open_cells(layout, allow_hazard=True)
    assert reachable_from(cells, start) == cells


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=[path.stem for path in FINAL_LAYOUTS])
def test_survivors_are_in_dead_ends(path):
    """
    A survivor must stand in a dead end, never in a corridor the robots drive through.

    A hugging robot only comes within 15 cm of the camera's view of a survivor when
    the cylinder stands in its lane (gen_maze places it against the end wall of the
    dead end), and the front IR sees the cylinder as a wall: on a through-route it
    would turn the robot back and cut the maze in two. A hazard counts as a wall
    here, because the robots turn back at hazards as well.
    """
    layout = load_layout(path)
    cells = open_cells(layout, allow_hazard=False)
    for r, c in gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR):
        open_neighbours = [n for n in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)) if n in cells]
        assert len(open_neighbours) <= 1, f"{path.name}: survivor at {(r, c)} is not in a dead end"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=[path.stem for path in FINAL_LAYOUTS])
def test_every_hazard_ends_a_short_dead_end_branch(path):
    """
    Each hazard is the far end of a straight dead-end branch, so turning back there cuts nothing off.

    The hazard has exactly one open neighbour, the branch cell. With the hazard counted
    as a wall that cell is a dead end, and the hazard lies straight ahead of a robot
    that drives in, so the robot really drives up to the tile before it turns back.
    """
    layout = load_layout(path)
    for r, c in gen_maze.cells_with(layout, gen_maze.HAZARD_CHAR):
        exits = gen_maze.open_neighbours(layout, r, c)
        assert len(exits) == 1, f"{path.name}: hazard at {(r, c)} is not at the end of a branch"
        d_row, d_col = gen_maze.DIRECTIONS[exits[0]]
        branch = (r + d_row, c + d_col)
        assert layout.rows[branch[0]][branch[1]] == gen_maze.FLOOR_CHAR, (
            f"{path.name}: {(r, c)} branch cell is not plain floor"
        )
        blocked = gen_maze.WALL_CHAR + gen_maze.HAZARD_CHAR
        branch_exits = gen_maze.open_neighbours(layout, branch[0], branch[1], blocked=blocked)
        assert branch_exits == [exits[0]], f"{path.name}: the branch before the hazard at {(r, c)} is not straight"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=[path.stem for path in FINAL_LAYOUTS])
def test_no_open_two_by_two_areas(path):
    """
    Every open cell is part of a corridor, never of a wider open area.
    Wall following assumes corridors one cell wide, and a 2 x 2 open square is
    also a tiny loop, which the right-hand rule would not cover.
    """
    cells = open_cells(load_layout(path), allow_hazard=True)
    squares = [(r, c) for r, c in cells if {(r + 1, c), (r, c + 1), (r + 1, c + 1)} <= cells]
    assert not squares, f"{path.name}: open 2 x 2 area at {squares}"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=[path.stem for path in FINAL_LAYOUTS])
def test_start_cells_are_dead_ends_facing_the_closed_end(path):
    """
    Each start cell is an alcove, and its robot faces the closed end.

    The robot then starts with the same two left turns as at any dead end and hugs
    the right wall on the way out, so it picks up its wall at once (tested with
    motion_test_30). The only way out is therefore straight behind the robot.
    """
    layout = load_layout(path)
    for r, c, direction in gen_maze.start_cells(layout):
        exits = gen_maze.open_neighbours(layout, r, c)
        assert exits == [(direction + 2) % 4], f"{path.name}: start cell {(r, c)} has exits {exits}"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=[path.stem for path in FINAL_LAYOUTS])
def test_robots_never_block_each_other_at_the_start(path):
    """
    Neither start cell lies on a route the other robot needs.

    If one robot's start cell were removed from the maze, every other free cell
    must still be connected. Then a robot waiting in (or returning to) its
    start cell never blocks the other robot's way out, its way home, or any
    corridor it still has to explore.
    """
    layout = load_layout(path)
    free = open_cells(layout, allow_hazard=False) - set(gen_maze.cells_with(layout, gen_maze.SURVIVOR_CHAR))
    robot_1, robot_2 = [(r, c) for r, c, _ in gen_maze.start_cells(layout)]
    for parked, other in ((robot_1, robot_2), (robot_2, robot_1)):
        rest = free - {parked}
        assert reachable_from(rest, other) == rest, f"{path.name}: a robot at {parked} cuts the maze in two"


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=[path.stem for path in FINAL_LAYOUTS])
def test_no_loops(path):
    """
    No maze contains a loop, with hazards counted as walls.

    The right-hand rule only drives through every corridor in a maze without loops
    (SPEC section 4). A connected graph has no cycle exactly when it has one edge
    fewer than vertices, so the count is taken over the part reachable from S.
    """
    layout = load_layout(path)
    start = gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    cells = reachable_from(open_cells(layout, allow_hazard=False), start)
    edges = sum(((r + 1, c) in cells) + ((r, c + 1) in cells) for r, c in cells)
    assert edges == len(cells) - 1


@pytest.mark.parametrize("path", FINAL_LAYOUTS, ids=[path.stem for path in FINAL_LAYOUTS])
def test_right_hand_round_trip_covers_the_maze_fairly(path):
    """
    The right-hand round trip from S visits every cell, passes B, splits fairly and is short enough.
    Robot 1 drives A -> B and robot 2 B -> A, these are the two halves of the same
    round trip, so together they cover the maze once.
    """
    layout = load_layout(path)
    trip = gen_maze.right_hand_round_trip(layout)
    assert trip[0] == trip[-1] == gen_maze.cells_with(layout, gen_maze.START_CHAR)[0]
    assert set(trip) == open_cells(layout, allow_hazard=False)
    steps, a_to_b = gen_maze.round_trip_split(layout)
    assert a_to_b > 0, f"{path.name}: the round trip never passes entrance B"
    assert MIN_SHARE_A_TO_B <= a_to_b / steps <= MAX_SHARE_A_TO_B
    assert steps <= MAX_ROUND_TRIP_STEPS
