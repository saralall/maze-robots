from pathlib import Path

# comms and gen_maze are found via supervisor_logger.py's sys.path lines
import comms
import gen_maze
import helpers
import supervisor_config

# project root folder
ROOT = Path(__file__).resolve().parents[2]


def layout_file(world_name):
    """Path of worlds/layouts/<layout>.txt, batch run worlds are named <layout>-<setup>-<seed>"""
    return ROOT / "worlds" / "layouts" / f"{world_name.split('-')[0]}.txt"


def rgb(color):
    return " ".join(f"{c:.3f}" for c in color)


def label_color(robot_id):
    """0xRRGGBB of an overlay line: the robot's trail colour, or the plain text colour"""
    if robot_id is None:
        return supervisor_config.LABEL_COLOR
    red, green, blue = supervisor_config.TRAIL_COLORS[robot_id]
    # 0xRRGGBB = red * 65536 + green * 256 + blue, each channel 0-255
    return round(255 * red) * 65536 + round(255 * green) * 256 + round(255 * blue)


def routes(robot_ids):
    """Each robot's route, e.g. {1: "A->B", 2: "B->A"}, a robot alone drives back to its own entrance"""
    names = gen_maze.ENTRANCE_NAMES
    if len(robot_ids) == 1:
        r = robot_ids[0]
        return {r: f"{names[r - 1]}->{names[r - 1]}"}
    return {r: f"{names[r - 1]}->{names[2 - r]}" for r in robot_ids}


def draw_overlay(supervisor, lines):
    """
    Draw the overlay lines in the top-left corner on a light panel, unused line slots are cleared.

    A label has one colour, so each line is its own label. Labels have no background, so
    the panel is a line of block characters as wide as the longest text, drawn first.
    """
    s = supervisor_config
    width = max((len(text) for text, _ in lines), default=0)
    for i in range(s.MAX_LINES):
        text, robot_id = lines[i] if i < len(lines) else ("", None)
        y = s.LABEL_Y + i * s.LABEL_LINE_STEP
        panel = s.PANEL_CHAR * (width + 1) if text else ""
        supervisor.setLabel(
            s.LABEL_ID + s.MAX_LINES + i,
            panel,
            s.LABEL_X,
            y,
            s.LABEL_SIZE,
            s.PANEL_COLOR,
            s.PANEL_TRANSPARENCY,
            s.LABEL_FONT,
        )
        supervisor.setLabel(s.LABEL_ID + i, text, s.LABEL_X, y, s.LABEL_SIZE, label_color(robot_id), 0, s.LABEL_FONT)


class Visuals:
    """
    Demo visuals: robot trails, a text overlay, "found" markers, and a pause when all robots are DONE.

    Trails and markers have no physics and are hidden from the robot cameras, so the robots
    run the same. The supervisor's own receiver gets its own copy of every packet, taking
    nothing from the robots. Webots' Reset restarts this controller but keeps the nodes it
    added, so old trails and markers are removed first. Webots warns about a line with fewer
    than two points, so each trail starts with the start position twice.
    """

    def __init__(
        self,
        supervisor,
        robot_nodes,
        world_name,
        time_step_ms,
        survivor_xy=None,
    ):
        """survivor_xy: positions if the scenario variation moved the survivors, else None"""
        self.supervisor = supervisor
        self.robot_nodes = robot_nodes
        self.layout = gen_maze.parse_layout(layout_file(world_name).read_text(encoding="utf-8"))
        self.drivable = {
            (r, c)
            for r, row in enumerate(self.layout.rows)
            for c, ch in enumerate(row)
            if ch not in (gen_maze.WALL_CHAR, gen_maze.HAZARD_CHAR)
        }
        self.visited = set()

        self.receiver = supervisor.getDevice("receiver")
        self.receiver.enable(time_step_ms)

        self.survivor_xy = survivor_xy or [
            gen_maze.survivor_position_m(self.layout, r, c)
            for r, c in gen_maze.cells_with(self.layout, gen_maze.SURVIVOR_CHAR)
        ]
        self.found = set()

        self.states = {}
        self.half_done = {}
        self.events = []
        self.done_at_s = None
        self.paused = False

        self.cameras = []
        for node in robot_nodes.values():
            camera = node.getFromProtoDef("EPUCK_CAMERA")
            if camera is not None:
                self.cameras.append(camera)
        self.root = supervisor.getRoot().getField("children")
        old_names = [f"TRAIL_{r}" for r in robot_nodes] + [f"FOUND_{i}" for i in range(len(self.survivor_xy))]
        for name in old_names:
            old = supervisor.getFromDef(name)
            while old is not None:
                old.remove()
                old = supervisor.getFromDef(name)
        self.trail_points = {robot_id: 2 for robot_id in robot_nodes}
        self.trail_fields = {}
        for robot_id, node in robot_nodes.items():
            color = rgb(supervisor_config.TRAIL_COLORS[robot_id])
            x_m, y_m = node.getPosition()[:2]
            start = f"{x_m:.4f} {y_m:.4f} {supervisor_config.TRAIL_HEIGHT_M:.4f}"
            self.root.importMFNodeFromString(
                -1,
                (
                    f"DEF TRAIL_{robot_id} Shape {{ appearance Appearance {{ material Material {{ "
                    f"diffuseColor {color} emissiveColor {color} }} }} "
                    f"geometry IndexedLineSet {{ coord Coordinate {{ point [ {start}, {start} ] }} "
                    "coordIndex [ 0 1 ] } castShadows FALSE }"
                ),
            )
            trail = self.hide_from_robots()
            geometry = trail.getField("geometry").getSFNode()
            self.trail_fields[robot_id] = (
                geometry.getField("coord").getSFNode().getField("point"),
                geometry.getField("coordIndex"),
            )

    def update(self, t_s, step_count):
        self.read_radio(t_s)
        self.pause_when_done(t_s)
        if step_count % supervisor_config.TRAIL_EVERY_N_STEPS == 0:
            for robot_id, node in self.robot_nodes.items():
                self.add_trail_point(robot_id, node.getPosition())
        if step_count % supervisor_config.LABEL_EVERY_N_STEPS == 0:
            for node in self.robot_nodes.values():
                x_m, y_m = node.getPosition()[:2]
                self.visited.add(gen_maze.cell_of(self.layout, x_m, y_m))
            coverage_pct = 100 * len(self.visited & self.drivable) / len(self.drivable)
            lines = helpers.overlay_lines(
                t_s,
                self.states,
                routes(list(self.robot_nodes)),
                len(self.found),
                len(self.survivor_xy),
                coverage_pct,
                self.events,
            )
            draw_overlay(self.supervisor, lines)

    def pause_when_done(self, t_s):
        """Pause once, PAUSE_DELAY_S after every robot reported DONE, ▶ then lets the run go on"""
        if not supervisor_config.PAUSE_WHEN_DONE or self.paused:
            return
        if self.done_at_s is None:
            if helpers.all_done(self.states, list(self.robot_nodes)):
                self.done_at_s = t_s
        elif t_s >= self.done_at_s + supervisor_config.PAUSE_DELAY_S:
            self.supervisor.simulationSetMode(self.supervisor.SIMULATION_MODE_PAUSE)
            self.paused = True

    def read_radio(self, t_s):
        """Note news for the overlay and mark reported survivors"""
        while self.receiver.getQueueLength() > 0:
            msg = comms.decode(self.receiver.getString())
            self.receiver.nextPacket()
            if msg is None:
                continue
            event = helpers.message_event(msg, self.states, self.half_done)
            if event is not None:
                self.events.append(f"{t_s:5.1f} s {event}")
                if len(self.events) > supervisor_config.RECENT_MESSAGES:
                    self.events.pop(0)
            if msg["type"] == "survivor":
                index = helpers.nearest_survivor(
                    tuple(msg["pos"]), self.survivor_xy, supervisor_config.SURVIVOR_MATCH_RADIUS_M
                )
                if index is not None and index not in self.found:
                    self.found.add(index)
                    self.mark_found(index)

    def hide_from_robots(self):
        """
        Hide the node just added (the last child of the root) from both robot cameras and return it.
        A robot must never see the visuals.
        """
        node = self.root.getMFNode(-1)
        for camera in self.cameras:
            node.setVisibility(camera, False)
        return node

    def mark_found(self, index):
        """
        Put a green ball above a reported survivor.
        The red survivor itself is left unchanged, because the robots' cameras still see it.
        """
        x_m, y_m = self.survivor_xy[index]
        s = supervisor_config
        self.root.importMFNodeFromString(
            -1,
            (
                f"DEF FOUND_{index} Pose {{ translation {x_m:.4f} {y_m:.4f} {s.FOUND_MARKER_HEIGHT_M:.4f} "
                f"children [ Shape {{ appearance PBRAppearance {{ baseColor {rgb(s.FOUND_COLOR)} "
                f"roughness 1 metalness 0 }} geometry Sphere {{ radius {s.FOUND_MARKER_RADIUS_M:.4f} }} }} ] }}"
            ),
        )
        self.hide_from_robots()

    def add_trail_point(self, robot_id, position):
        """Append the robot's true position to its trail, coordIndex 0 1 2 ... n joins the points in order"""
        n = self.trail_points[robot_id]
        if n >= supervisor_config.TRAIL_MAX_POINTS:
            return
        points, indices = self.trail_fields[robot_id]
        points.insertMFVec3f(n, [position[0], position[1], supervisor_config.TRAIL_HEIGHT_M])
        indices.insertMFInt32(n, n)
        self.trail_points[robot_id] = n + 1
