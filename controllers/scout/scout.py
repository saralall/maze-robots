"""Scout robot controller: main loop and state machine actions.

Each simulation step the robot reads its sensors, merges radio messages into
its junction map, chooses a state (see states.py) and carries out that
state's action. At junctions it updates the map and picks an exit with DFS
while exploring, or with BFS while returning to the start (see mapping.py).

Devices used (SPEC §5): IR sensors, floor sensors, wheel motors and encoders
and compass through `motion.py` and `sensing.py`; the camera through
`vision.py`; the radio through `comms.py`; the ring LEDs directly here.

Usage: set the robot's controller to "scout". The worlds made by
scripts/gen_maze.py already pass the robot id ("1" or "2") as controllerArgs;
without an argument the robot is robot 1. The start pose is looked up in
config.START_POSES by the name of the open world file (e.g. "maze_a").

NOTE: `motion.py` and `sensing.py` belong to Member B (branch
feat/motion-layer) and are not merged yet. This file is written against the
SPEC §8 interface plus three assumed functions that §8 does not list yet:
`motion.init(robot, start_pose)`, `sensing.init(robot)` and
`motion.drive_distance(distance_m) -> bool` (negative = reverse). It has not
been run in Webots.
"""

import math
import sys
from pathlib import Path

import sensing  # pyright: ignore[reportMissingImports]  # Member B, not merged yet
from controller import LED, Camera, Emitter, Receiver, Robot
from controller.device import Device

import comms
import config
import motion  # pyright: ignore[reportMissingImports]  # Member B, not merged yet
import vision
from datatypes import Pose
from logger import StepLogger
from mapping import (
    JunctionGraph,
    direction_to_heading,
    heading_to_direction,
    is_junction,
    opposite,
    right_hand_exit,
    turn_left,
    turn_right,
)
from states import Inputs, State, next_state

# Logs go to <repo>/results/, two folders above this controller's folder.
RESULTS_DIR = Path(__file__).resolve().parents[2] / "results"


def get_device[T: Device](robot: Robot, name: str, kind: type[T]) -> T:
    """Return a device by name, checking that it exists and has the right type.

    Args:
        robot: The Webots robot.
        name: Device name from SPEC §5.
        kind: Expected device class, for example Camera.

    Returns:
        The device.

    Raises:
        RuntimeError: If the device is missing. Failing at start-up is better
            than a robot that silently ignores a sensor.
        TypeError: If the device exists but is of another type.
    """
    device = robot.getDevice(name)
    if device is None:
        raise RuntimeError(f"Device '{name}' not found on the robot")
    if not isinstance(device, kind):
        raise TypeError(f"Device '{name}' is not a {kind.__name__}")
    return device


def parse_robot_id(argv: list[str]) -> int:
    """Return the robot id from the controller arguments (default 1).

    Args:
        argv: The controller's command line; argv[1] is the id set in the
            world's controllerArgs.

    Returns:
        The robot id, one of config.ROBOT_IDS.

    Raises:
        ValueError: If the id is not one of config.ROBOT_IDS.
    """
    robot_id = int(argv[1]) if len(argv) > 1 else 1
    if robot_id not in config.ROBOT_IDS:
        raise ValueError(f"Unknown robot id {robot_id}")
    return robot_id


def start_pose_for(layout: str, robot_id: int) -> Pose:
    """Return the known start pose of a robot in a layout (SPEC §7).

    This is the fixed, known start position from config, not a true position
    read during the run, so it is allowed for navigation.

    Args:
        layout: World file name without ".wbt", e.g. "maze_a".
        robot_id: 1 or 2.

    Returns:
        The start pose in the shared world frame (metres, radians).

    Raises:
        ValueError: If config.START_POSES has no entry for this layout and
            robot. Failing at start-up is better than odometry that starts
            from a wrong place.
    """
    poses = config.START_POSES.get(layout, {})
    if robot_id not in poses:
        raise ValueError(
            f"No start pose for robot {robot_id} in layout '{layout}'; "
            "add it to config.START_POSES"
        )
    return Pose(*poses[robot_id])


class Scout:
    """One scout robot: its map, mission state and per-step behaviour."""

    def __init__(self, robot: Robot, robot_id: int) -> None:
        """Set up all devices, the map and the log.

        Args:
            robot: The Webots robot.
            robot_id: 1 or 2; selects the start pose and give-way priority.
        """
        self.robot = robot
        self.robot_id = robot_id
        # The world file name ("maze_a", ...) names the layout; it selects the
        # start pose and fills the layout column of the log.
        self.layout = Path(robot.getWorldPath()).stem
        self.start_pose = start_pose_for(self.layout, robot_id)

        # The time step comes from the world file (WorldInfo.basicTimeStep,
        # written by scripts/gen_maze.py), so it is defined in one place only.
        self.time_step_ms = int(robot.getBasicTimeStep())

        motion.init(robot, self.start_pose)
        sensing.init(robot)
        vision.init(get_device(robot, config.CAMERA_NAME, Camera), self.time_step_ms)
        comms.init(
            get_device(robot, config.EMITTER_NAME, Emitter),
            get_device(robot, config.RECEIVER_NAME, Receiver),
            robot_id,
            self.time_step_ms,
        )
        self.leds = [get_device(robot, name, LED) for name in config.LED_NAMES]

        self.graph = JunctionGraph(
            config.JUNCTION_MATCH_RADIUS_M, config.SURVIVOR_SAME_RADIUS_M
        )
        # The start position is the first junction and the goal of RETURN.
        self.home_jid = self.graph.match_or_add(self.start_pose)

        self.state = State.EXPLORE
        self.started = False  # becomes True after the first exit is chosen
        self.exploration_done = False
        # Junction id and direction of the corridor the robot is driving in,
        # or None when that is unknown (after turning around in a corridor).
        self.came_from: tuple[int, str] | None = None
        self.prev_pose = self.start_pose
        self.distance_m = 0.0
        self.dist_since_junction_m = 0.0
        self.give_way_since_s = 0.0
        self.survivor_pos: tuple[float, float] | None = None

        # Counters for the log (SPEC §8).
        self.step_count = 0
        self.survivors_reported = 0
        self.hazard_entries = 0
        # TODO(§14): collision definition is still open; logged as 0 for now.
        self.collisions = 0

        log_path = RESULTS_DIR / f"{config.RUN_ID}_robot{robot_id}.csv"
        self.log = StepLogger(log_path)

    # --- one simulation step ---------------------------------------------

    def step(self) -> None:
        """Run one control step: sense, update the map, decide, act, log."""
        pose = motion.get_pose()
        self._update_distance(pose)

        for msg in comms.receive_all():
            self.graph.merge(msg)

        robot_ahead = sensing.robot_ahead()
        inputs = Inputs(
            on_hazard=sensing.on_hazard(),
            robot_ahead=robot_ahead,
            must_yield=self.robot_id != config.PRIORITY_ROBOT_ID,
            new_survivor=self._look_for_new_survivor(pose),
            exploration_done=self.exploration_done,
            time_nearly_up=self.robot.getTime()
            >= config.MISSION_TIME_LIMIT_S - config.RETURN_RESERVE_S,
            at_start=math.hypot(pose.x - self.start_pose.x, pose.y - self.start_pose.y)
            <= config.START_AREA_RADIUS_M,
        )
        new_state = next_state(self.state, inputs)
        if new_state != self.state:
            self._on_state_change(new_state)
        self.state = new_state

        if self.state in (State.EXPLORE, State.RETURN):
            self._drive(robot_ahead)
        elif self.state == State.AVOID_HAZARD:
            self._avoid_hazard()
        elif self.state == State.REPORT_SURVIVOR:
            self._report_survivor()
        elif self.state == State.GIVE_WAY:
            self._give_way()
        else:  # State.DONE
            motion.stop()

        if self.step_count % config.LOG_EVERY_N_STEPS == 0:
            self._write_log_row()
        self.step_count += 1

    def _update_distance(self, pose: Pose) -> None:
        """Add the distance driven since the last step to both counters."""
        step_m = math.hypot(pose.x - self.prev_pose.x, pose.y - self.prev_pose.y)
        self.distance_m += step_m
        self.dist_since_junction_m += step_m
        self.prev_pose = pose

    def _look_for_new_survivor(self, pose: Pose) -> bool:
        """Check the camera for a survivor that is close and not yet known.

        The estimated survivor position is kept in `self.survivor_pos` so
        that REPORT_SURVIVOR can record and broadcast it.

        Returns:
            True if a new survivor is within the report distance.
        """
        detection = vision.detect_survivor()
        # Only report when close: far-away distance estimates are too rough
        # to tell two survivors apart (SPEC §1: found within ~15 cm).
        if detection is None or detection.distance_m > config.SURVIVOR_REPORT_DIST_M:
            return False
        x, y = vision.survivor_position(pose, detection)
        if self.graph.is_known_survivor(x, y):
            return False
        self.survivor_pos = (x, y)
        return True

    def _on_state_change(self, new_state: State) -> None:
        """Handle things that happen once when a state is entered."""
        print(f"Robot {self.robot_id}: {self.state} -> {new_state}")
        if new_state == State.GIVE_WAY:
            self.give_way_since_s = self.robot.getTime()
        elif new_state == State.DONE:
            comms.send(self._message("status", state=str(State.DONE)))

    # --- state actions ---------------------------------------------------

    def _drive(self, robot_ahead: bool) -> None:
        """EXPLORE and RETURN: follow the wall until a junction, then decide."""
        if not self.started:
            # The start position counts as a junction, so the first exit is
            # chosen by the same DFS rule as every other one.
            self.started = True
            self._handle_junction(drive_to_centre=False)
            return
        if robot_ahead:
            # Only the priority robot gets here with a robot ahead (the other
            # one is in GIVE_WAY). It waits instead of pushing into the other
            # robot, and the blocked front must not be mistaken for a junction.
            motion.stop()
            return
        if self.dist_since_junction_m >= config.JUNCTION_MIN_SPACING_M and is_junction(
            sensing.openings()
        ):
            self._handle_junction(drive_to_centre=True)
        else:
            motion.follow_wall("right")

    def _handle_junction(self, drive_to_centre: bool) -> None:
        """Map the junction the robot has reached and leave through the next exit.

        Args:
            drive_to_centre: True to drive on to the middle of the junction
                first. The side sensors see an opening before the robot is
                level with it, and turning early would hit the corner.
        """
        if drive_to_centre:
            motion.drive_distance(config.JUNCTION_CENTRE_OFFSET_M)
        pose = motion.get_pose()
        heading = heading_to_direction(pose.heading)
        jid = self.graph.match_or_add(pose)

        openings = sensing.openings()
        if openings.front:
            self.graph.mark_exit(jid, heading, "unexplored")
        if openings.left:
            self.graph.mark_exit(jid, turn_left(heading), "unexplored")
        if openings.right:
            self.graph.mark_exit(jid, turn_right(heading), "unexplored")

        msg_fields: dict[str, object] = {}
        if self.came_from is not None:
            from_jid, from_dir = self.came_from
            if from_jid != jid:
                self.graph.connect(from_jid, from_dir, jid, opposite(heading))
                from_junction = self.graph.junctions[from_jid]
                msg_fields = {"from": [from_junction.x, from_junction.y], "dir": from_dir}

        junction = self.graph.junctions[jid]
        comms.send(self._message("junction", pos=[junction.x, junction.y],
                                 exits=junction.exits, **msg_fields))

        direction = self._choose_direction(jid, heading)
        if direction is None:
            # Already at the home junction; the state machine ends the mission.
            motion.stop()
            return
        if not motion.turn_to(direction_to_heading(direction)):
            print(f"Robot {self.robot_id}: turn timed out at junction {jid}")
        self.came_from = (jid, direction)
        self.dist_since_junction_m = 0.0

    def _choose_direction(self, jid: int, heading: str) -> str | None:
        """Pick the exit to take at a junction.

        While exploring, DFS chooses. When DFS has nothing left (or while
        returning), BFS gives the shortest route to the start. If the start
        cannot be reached through known corridors, the right-hand rule is
        used, which always finds the exit of a maze without loops.

        Args:
            jid: Current junction id.
            heading: Direction the robot faces ("N", "E", "S", "W").

        Returns:
            Direction to leave in, or None if this is the home junction.
        """
        if self.state == State.EXPLORE:
            direction = self.graph.dfs_direction(jid, heading)
            if direction is not None:
                return direction
            self.exploration_done = True

        path = self.graph.path_to(jid, self.home_jid)
        if len(path) == 1:
            return None
        if len(path) >= 2:
            return self.graph.direction_between(path[0], path[1])
        return right_hand_exit(self.graph.junctions[jid].exits, heading)

    def _avoid_hazard(self) -> None:
        """AVOID_HAZARD: back away, mark the corridor blocked and turn around."""
        self.hazard_entries += 1
        motion.stop()
        motion.drive_distance(-config.HAZARD_REVERSE_M)
        if self.came_from is not None:
            jid, direction = self.came_from
            self.graph.mark_exit(jid, direction, "blocked")
            pose = motion.get_pose()
            junction = self.graph.junctions[jid]
            comms.send(self._message("hazard", pos=[pose.x, pose.y],
                                     jid_pos=[junction.x, junction.y], dir=direction))
        self._turn_around()

    def _report_survivor(self) -> None:
        """REPORT_SURVIVOR: stop, record and broadcast the survivor, flash LEDs."""
        motion.stop()
        if self.survivor_pos is None:
            return
        x, y = self.survivor_pos
        self.graph.add_survivor(x, y)
        self.survivors_reported += 1
        print(f"Robot {self.robot_id}: survivor at ({x:.2f}, {y:.2f})")
        comms.send(self._message("survivor", pos=[x, y]))
        self._flash_leds()

    def _give_way(self) -> None:
        """GIVE_WAY: wait for the other robot; turn around if it does not pass.

        Waiting is enough when the other robot is driving away. When the two
        robots meet head-on, the priority robot also stops, so after the
        timeout this robot turns around and clears the corridor.
        """
        motion.stop()
        if self.robot.getTime() - self.give_way_since_s >= config.GIVE_WAY_TIMEOUT_S:
            self._turn_around()
            self.give_way_since_s = self.robot.getTime()

    def _turn_around(self) -> None:
        """Turn 180 degrees in a corridor.

        The robot will arrive back at the junction it came from, so this
        corridor must not be recorded as a connection; `came_from` is cleared.
        """
        pose = motion.get_pose()
        if not motion.turn_to(pose.heading + math.pi):
            print(f"Robot {self.robot_id}: turn-around timed out")
        self.came_from = None

    def _flash_leds(self) -> None:
        """Blink the ring LEDs as a visible "survivor found" signal.

        This blocks, but it calls robot.step() itself, so the simulation keeps
        running, and it ends after a fixed time.
        """
        end_s = self.robot.getTime() + config.REPORT_FLASH_DURATION_S
        while self.robot.getTime() < end_s:
            # LEDs are on during the first half of every flash period.
            phase = (self.robot.getTime() % config.REPORT_FLASH_PERIOD_S)
            on = phase < config.REPORT_FLASH_PERIOD_S / 2
            for led in self.leds:
                led.set(int(on))
            if self.robot.step(self.time_step_ms) == -1:
                return
        for led in self.leds:
            led.set(0)

    # --- output ----------------------------------------------------------

    def _message(self, msg_type: str, **fields: object) -> dict:
        """Build a radio message from this robot at the current time."""
        return comms.make_message(msg_type, self.robot_id, self.robot.getTime(), **fields)

    def _write_log_row(self) -> None:
        """Write the current step to the CSV log (SPEC §8 columns)."""
        pose = motion.get_pose()
        self.log.write({
            "run_id": config.RUN_ID,
            "setup": config.SETUP,
            "layout": self.layout,
            "seed": config.SEED,
            "t": f"{self.robot.getTime():.3f}",
            "robot": self.robot_id,
            "state": str(self.state),
            "est_x": f"{pose.x:.4f}",
            "est_y": f"{pose.y:.4f}",
            "est_heading": f"{pose.heading:.4f}",
            # true_x / true_y stay empty: only the supervisor may read them.
            "survivors_found": self.survivors_reported,
            "hazard_entries": self.hazard_entries,
            "collisions": self.collisions,
            "distance_m": f"{self.distance_m:.4f}",
        })

    def close(self) -> None:
        """Stop the motors and close the log."""
        motion.stop()
        self.log.close()


def main() -> None:
    """Create the robot and run the main loop until the simulation stops."""
    robot = Robot()
    scout = Scout(robot, parse_robot_id(sys.argv))
    try:
        while robot.step(scout.time_step_ms) != -1:
            scout.step()
    finally:
        scout.close()


if __name__ == "__main__":
    main()
