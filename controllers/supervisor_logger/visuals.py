"""Demo visuals drawn by the Supervisor: robot trails, a text overlay and "found" markers.

Purpose: makes the demo video easy to follow. Everything here is for display
only. The robots never receive anything from it; the trails and the green
"found" balls have no boundingObject and are hidden from both robot cameras, and
runs with them give the same robot logs as runs without them (identity checks
of PRs #14 and #20); the overlay is a 2D label in the main 3D view only. Nothing that is already in the world is changed.

Devices used: the supervisor's own radio receiver (channel 1, added by
scripts/gen_maze.py) to hear the robots' messages. Every receiver gets its own
copy of a packet, so listening takes nothing away from the robots. True poses
come from the robot nodes, as in the logger.
"""

import sys
from pathlib import Path

import overlay
import supervisor_config

# gen_maze (a pure module in scripts/) reads the layout file, so the coverage uses
# the same cells as the world. resolve() follows the batch runner's symlinked folder.
ROOT = Path(__file__).resolve().parents[2]
sys.path.append(str(ROOT / "scripts"))

import gen_maze  # pyright: ignore[reportMissingImports]  # found via the sys.path line above


def layout_file(world_name: str) -> Path:
    """Return the layout file of a maze world, e.g. worlds/layouts/maze_a.txt.

    Args:
        world_name: World file name without extension, e.g. "maze_a" or the batch
            runner's "maze_a-T3-01"; the layout name is the part before the first "-".

    Returns:
        The path; it does not exist for the dev worlds, which then get no visuals.
    """
    return ROOT / "worlds" / "layouts" / f"{world_name.split('-')[0]}.txt"


def _rgb(color: tuple[float, float, float]) -> str:
    """Format an RGB colour (0..1 each) as Webots text, e.g. "0.1 0.5 0.8"."""
    return " ".join(f"{c:.3f}" for c in color)


def label_color(robot_id: int | None) -> int:
    """Return the label colour (0xRRGGBB) of an overlay line: the robot's trail colour, or plain text.

    Args:
        robot_id: The robot whose line it is, or None for a plain line.

    Returns:
        The colour as an integer, as Supervisor.setLabel() wants it.
    """
    if robot_id is None:
        return supervisor_config.LABEL_COLOR
    red, green, blue = (round(255 * c) for c in supervisor_config.TRAIL_COLORS[robot_id])
    return (red << 16) | (green << 8) | blue


def routes(robot_ids: list[int]) -> dict[int, str]:
    """Return each robot's route between the entrances for the overlay, e.g. {1: "A->B", 2: "B->A"}.

    Robot 1 starts at entrance A and robot 2 at B (gen_maze.ENTRANCE_NAMES). Each
    finishes at the other robot's entrance; a robot alone drives back to its own.
    """
    names = gen_maze.ENTRANCE_NAMES
    if len(robot_ids) == 1:
        r = robot_ids[0]
        return {r: f"{names[r - 1]}->{names[r - 1]}"}
    return {r: f"{names[r - 1]}->{names[2 - r]}" for r in robot_ids}


def draw_overlay(supervisor, lines: list[tuple[str, int | None]]) -> None:
    """Draw the overlay lines in the top-left corner of the 3D view, on a light panel.

    Each line is its own label (a label has one colour), one LABEL_LINE_STEP below
    the other. The panel is drawn first, as lines of block characters as wide as
    the longest text line; unused slots are cleared, so lines that went away vanish.

    Args:
        supervisor: The Webots Supervisor.
        lines: (text, robot id or None) per line, from overlay.overlay_lines().
    """
    s = supervisor_config
    width = max((len(text) for text, _ in lines), default=0)
    for i in range(s.MAX_LINES):
        text, robot_id = lines[i] if i < len(lines) else ("", None)
        y = s.LABEL_Y + i * s.LABEL_LINE_STEP
        panel = s.PANEL_CHAR * (width + 1) if text else ""
        supervisor.setLabel(s.LABEL_ID + s.MAX_LINES + i, panel, s.LABEL_X, y, s.LABEL_SIZE, s.PANEL_COLOR,
                            s.PANEL_TRANSPARENCY, s.LABEL_FONT)
        supervisor.setLabel(s.LABEL_ID + i, text, s.LABEL_X, y, s.LABEL_SIZE, label_color(robot_id), 0, s.LABEL_FONT)


class Visuals:
    """Trails, overlay and "found" markers, updated once per supervisor step."""

    def __init__(
        self, supervisor, robot_nodes: dict, world_name: str, time_step_ms: int,
        survivor_xy: list[tuple[float, float]] | None = None,
    ) -> None:
        """Create the trails and find the survivors, the receiver and the layout.

        Args:
            supervisor: The Webots Supervisor.
            robot_nodes: {robot id: robot node}.
            world_name: World file name without extension (see layout_file()).
            time_step_ms: Simulation time step in milliseconds.
            survivor_xy: Survivor positions if the scenario variation moved them;
                None means where gen_maze put them.
        """
        self.supervisor = supervisor
        self.robot_nodes = robot_nodes
        self.layout = gen_maze.parse_layout(layout_file(world_name).read_text(encoding="utf-8"))
        self.drivable = {
            (r, c) for r, row in enumerate(self.layout.rows) for c, ch in enumerate(row)
            if ch not in (gen_maze.WALL_CHAR, gen_maze.HAZARD_CHAR)
        }
        self.visited: set[tuple[int, int]] = set()

        self.receiver = supervisor.getDevice("receiver")
        self.receiver.setChannel(supervisor_config.RADIO_CHANNEL)
        self.receiver.enable(time_step_ms)

        # Survivor positions; the visuals never touch the cylinders themselves.
        self.survivor_xy = survivor_xy or [gen_maze.survivor_position_m(self.layout, r, c)
                                           for r, c in gen_maze.cells_with(self.layout, gen_maze.SURVIVOR_CHAR)]
        self.found: set[int] = set()

        self.states: dict[int, str] = {}
        self.half_done: dict[int, bool] = {}
        self.events: list[str] = []

        self.cameras = [c for node in robot_nodes.values() if (c := node.getFromProtoDef("EPUCK_CAMERA")) is not None]
        self.root = supervisor.getRoot().getField("children")
        # Webots warns about a line with fewer than two points, so each trail starts
        # with the robot's start position twice.
        self.trail_points = {robot_id: 2 for robot_id in robot_nodes}
        self.trail_fields = {}
        for robot_id, node in robot_nodes.items():
            color = _rgb(supervisor_config.TRAIL_COLORS[robot_id])
            x_m, y_m = node.getPosition()[:2]
            start = f"{x_m:.4f} {y_m:.4f} {supervisor_config.TRAIL_HEIGHT_M:.4f}"
            self.root.importMFNodeFromString(-1, (
                f"DEF TRAIL_{robot_id} Shape {{ appearance Appearance {{ material Material {{ "
                f"diffuseColor {color} emissiveColor {color} }} }} "
                f"geometry IndexedLineSet {{ coord Coordinate {{ point [ {start}, {start} ] }} coordIndex [ 0 1 ] }} "
                "castShadows FALSE }"
            ))
            trail = self.hide_from_robots(f"TRAIL_{robot_id}")
            geometry = trail.getField("geometry").getSFNode()
            self.trail_fields[robot_id] = (
                geometry.getField("coord").getSFNode().getField("point"),
                geometry.getField("coordIndex"),
            )

    def update(self, t_s: float, step_count: int) -> None:
        """Do this step's visual work.

        Args:
            t_s: Simulation time in seconds.
            step_count: Number of supervisor steps so far.
        """
        self.read_radio(t_s)
        if step_count % supervisor_config.TRAIL_EVERY_N_STEPS == 0:
            for robot_id, node in self.robot_nodes.items():
                self.add_trail_point(robot_id, node.getPosition())
        if step_count % supervisor_config.LABEL_EVERY_N_STEPS == 0:
            for node in self.robot_nodes.values():
                x_m, y_m = node.getPosition()[:2]
                self.visited.add(overlay.cell_of(self.layout.n_rows, self.layout.n_cols,
                                                 self.layout.cell_size_m, x_m, y_m))
            coverage_pct = 100 * len(self.visited & self.drivable) / len(self.drivable)
            lines = overlay.overlay_lines(t_s, self.states, routes(list(self.robot_nodes)), len(self.found),
                                          len(self.survivor_xy), coverage_pct, self.events)
            draw_overlay(self.supervisor, lines)

    def read_radio(self, t_s: float) -> None:
        """Read the robots' messages: note news for the overlay and mark reported survivors."""
        while self.receiver.getQueueLength() > 0:
            msg = overlay.decode(self.receiver.getString())
            self.receiver.nextPacket()
            if msg is None:
                continue
            event = overlay.message_event(msg, self.states, self.half_done)
            if event is not None:
                self.events = [*self.events, f"{t_s:5.1f} s {event}"][-supervisor_config.RECENT_MESSAGES:]
            if msg["type"] == "survivor":
                index = overlay.nearest_survivor(tuple(msg["pos"]), self.survivor_xy, supervisor_config.SURVIVOR_MATCH_RADIUS_M)
                if index is not None and index not in self.found:
                    self.found.add(index)
                    self.mark_found(index)

    def hide_from_robots(self, def_name: str):  # returns a Webots Node
        """Hide a node from both robot cameras and return it.

        Args:
            def_name: DEF name of a node this class added.

        Returns:
            The node.
        """
        node = self.supervisor.getFromDef(def_name)
        for camera in self.cameras:
            node.setVisibility(camera, False)  # a robot must never see the visuals
        return node

    def mark_found(self, index: int) -> None:
        """Put a green ball above a reported survivor.

        The red cylinder itself is left alone: changing it during the run changed
        the robots' runs in the identity check, and green paint would also hide it
        from the cameras. The ball has no physics and the cameras don't see it.
        """
        x_m, y_m = self.survivor_xy[index]
        self.root.importMFNodeFromString(-1, (
            f"DEF FOUND_{index} Pose {{ translation {x_m:.4f} {y_m:.4f} {supervisor_config.FOUND_MARKER_HEIGHT_M:.4f} "
            f"children [ Shape {{ appearance PBRAppearance {{ baseColor {_rgb(supervisor_config.FOUND_COLOR)} "
            f"roughness 1 metalness 0 }} geometry Sphere {{ radius {supervisor_config.FOUND_MARKER_RADIUS_M:.4f} }} }} ] }}"
        ))
        self.hide_from_robots(f"FOUND_{index}")

    def add_trail_point(self, robot_id: int, position: list[float]) -> None:
        """Append the robot's true position to its trail (a single polyline)."""
        n = self.trail_points[robot_id]
        if n >= supervisor_config.TRAIL_MAX_POINTS:
            return
        points, indices = self.trail_fields[robot_id]
        points.insertMFVec3f(n, [position[0], position[1], supervisor_config.TRAIL_HEIGHT_M])
        indices.insertMFInt32(n, n)  # coordIndex 0 1 2 ... n joins the points in order
        self.trail_points[robot_id] = n + 1
