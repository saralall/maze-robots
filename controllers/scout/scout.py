"""Scout robot controller: main loop, devices and the actions of each state.

Each simulation step the robot:
  1. updates its pose estimate (odometry from the wheel encoders and compass),
  2. reads radio messages from the partner (survivors, "half done" status),
  3. looks for a survivor with the camera,
  4. checks whether it has just arrived at an entrance (dead-end turnaround
     close to that entrance's start pose, SPEC §6),
  5. chooses its state with states.next_state(), and
  6. carries out that state's action: the wall follower drives in EXPLORE and
     AVOID_HAZARD; the robot stands still in the other states.

Devices used (SPEC §5): IR sensors, floor sensors, compass and wheel encoders
through sensing.py; the wheel motors and the body LED (led8) here; the camera
through vision.py; the radio emitter/receiver through comms.py. The true
position is never read: the robot only knows its odometry estimate.

Usage: set the robot's controller to "scout". The worlds made by
scripts/gen_maze.py pass the robot id ("1" or "2") as the first controllerArgs
entry. Further entries of the form NAME=VALUE override config.py for one run, for
example RUN_ID=maze_b-T3-02 SETUP=T3 SEED=2 RADIO_ENABLED=1 or ROBOT_2_FAIL_AT_S=40 (the batch runner
scripts/run_experiments.py sets them). The start pose is looked up in
config.START_POSES by the layout name (config.LAYOUT, or the world file name).

Outputs: results/scout_<run_id>_r<id>.csv (per-step log, SPEC §8) and
results/survivors_<run_id>_r<id>.csv (one row per known survivor).
"""

import sys
from pathlib import Path

from controller import LED, Camera, Emitter, Motor, Receiver, Robot  # pyright: ignore[reportMissingImports]

import comms
import config
import vision
from datatypes import Pose
from logger import SURVIVOR_COLUMNS, StepLogger
from motion import Odometry, WallFollower, apply_overrides
from motion import State as FollowerState
from sensing import SensorReader, get_device
from states import Inputs, State, next_state, within

# Logs go to <repo>/results/, two folders above this controller's folder.
RESULTS_DIR = Path(__file__).resolve().parents[2] / "results"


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
    robot_id = int(argv[1]) if len(argv) > 1 and "=" not in argv[1] else 1
    if robot_id not in config.ROBOT_IDS:
        raise ValueError(f"Unknown robot id {robot_id}")
    return robot_id


def start_pose_for(layout: str, robot_id: int) -> Pose:
    """Return the known start pose of a robot in a layout (SPEC §7).

    This is the fixed, known start position from config, not a true position
    read during the run, so it is allowed for navigation.

    Args:
        layout: Layout name, e.g. "maze_a".
        robot_id: 1 or 2.

    Returns:
        The start pose in the shared world frame (metres, radians).

    Raises:
        ValueError: If config.START_POSES has no entry for this layout and robot.
            Failing at start-up is better than odometry that starts from a wrong place.
    """
    poses = config.START_POSES.get(layout, {})
    if robot_id not in poses:
        raise ValueError(f"No start pose for robot {robot_id} in layout '{layout}'; add it to config.START_POSES")
    return Pose(*poses[robot_id])


class Scout:
    """One scout robot: its devices, mission state and per-step behaviour."""

    def __init__(self, robot: Robot, robot_id: int) -> None:
        """Set up all devices, the motion layer and the logs.

        Args:
            robot: The Webots robot.
            robot_id: 1 or 2; selects the start pose and so the two entrances.
        """
        self.robot = robot
        self.robot_id = robot_id
        self.time_step_ms = int(robot.getBasicTimeStep())  # set in the world file
        self.layout = config.LAYOUT or Path(robot.getWorldPath()).stem
        start = start_pose_for(self.layout, robot_id)
        partner_id = 3 - robot_id  # ids are 1 and 2
        # Each robot starts at its own entrance and must first reach the partner's
        # entrance, whose position is the partner's start pose (SPEC §6).
        self.own_entrance = (start.x, start.y)
        other = start_pose_for(self.layout, partner_id)
        self.other_entrance = (other.x, other.y)

        # Each robot gets its own noise seed, so the two robots' noise differs.
        self.sensors = SensorReader(robot, self.time_step_ms, config.SEED * 10 + robot_id)
        self.motors = [get_device(robot, f"{side} wheel motor", Motor) for side in ("left", "right")]
        for motor in self.motors:
            motor.setPosition(float("inf"))  # velocity control
            motor.setVelocity(0.0)
        self.led = get_device(robot, config.LED_NAME, LED)
        vision.init(get_device(robot, config.CAMERA_NAME, Camera), self.time_step_ms)
        if config.RADIO_ENABLED:
            comms.init(get_device(robot, config.EMITTER_NAME, Emitter),
                       get_device(robot, config.RECEIVER_NAME, Receiver), robot_id, self.time_step_ms)

        self.odometry = Odometry(start)
        self.follower = WallFollower(config)
        self.state = State.EXPLORE
        self.start_delay_s = config.ROBOT_2_START_DELAY_S if robot_id == 2 else 0.0
        self.fail_at_s = config.ROBOT_2_FAIL_AT_S if robot_id == 2 else 0.0
        self.state_since_s = 0.0
        self.half_done = False  # reached the other entrance
        self.partner_half_done = False  # the partner said so by radio
        self.survivors: list[tuple[float, float]] = []  # known survivors, own and received
        self.hazard_entries = 0  # hazards detected by the floor sensors
        self.hazard_manoeuvre = False  # the follower is in its hazard U-turn
        self.turnarounds_seen = 0
        self.next_status_s = 0.0
        self.step_count = 0

        tag = f"{config.RUN_ID}_r{robot_id}"
        self.log = StepLogger(RESULTS_DIR / f"scout_{tag}.csv")
        self.survivor_log = StepLogger(RESULTS_DIR / f"survivors_{tag}.csv", SURVIVOR_COLUMNS)
        self.say(f"start layout={self.layout} run_id={config.RUN_ID} setup={config.SETUP} "
                 f"radio={config.RADIO_ENABLED} mode={config.MODE}")

    # --- helpers --------------------------------------------------------------

    def say(self, text: str) -> None:
        """Print a line to the Webots console, marked with the robot id and time."""
        print(f"[scout {self.robot_id}] t={self.robot.getTime():6.2f} {text}", flush=True)

    def set_wheels(self, left_rad_s: float, right_rad_s: float) -> None:
        """Set both wheel speeds in rad/s."""
        self.motors[0].setVelocity(left_rad_s)
        self.motors[1].setVelocity(right_rad_s)

    def add_survivor(self, pos: tuple[float, float], t_s: float, source: str) -> None:
        """Remember a survivor and write it to the survivor log.

        Args:
            pos: Estimated (x, y) in metres.
            t_s: Simulation time in seconds.
            source: "own" (seen by this robot's camera) or "partner" (by radio).
        """
        self.survivors.append(pos)
        self.survivor_log.write({"run_id": config.RUN_ID, "robot": self.robot_id, "t": round(t_s, 3),
                                 "x": round(pos[0], 3), "y": round(pos[1], 3), "source": source})
        self.say(f"survivor #{len(self.survivors)} ({source}) at ({pos[0]:.2f}, {pos[1]:.2f})")

    def send_status(self, t_s: float, pose: Pose) -> None:
        """Broadcast this robot's position, state and "half done" flag (SPEC §8)."""
        if config.RADIO_ENABLED:
            comms.send(comms.make_message("status", self.robot_id, t_s, pos=[round(pose.x, 3), round(pose.y, 3)],
                                          state=str(self.state), half_done=self.half_done))

    def read_radio(self, t_s: float) -> None:
        """Merge the partner's messages: new survivors and its "half done" flag."""
        if not config.RADIO_ENABLED:
            return
        for msg in comms.receive_all():
            if msg["type"] == "status" and msg.get("half_done"):
                if not self.partner_half_done:
                    self.say("partner reports half done")
                self.partner_half_done = True
            elif msg["type"] == "survivor":
                pos = (float(msg["pos"][0]), float(msg["pos"][1]))
                if comms.is_new_survivor(pos, self.survivors, config.SURVIVOR_SAME_RADIUS_M):
                    self.add_survivor(pos, t_s, "partner")

    def write_log_row(self, t_s: float, pose: Pose) -> None:
        """Write one row of the per-step log (SPEC §8).

        The robot cannot know its true position, so true_x / true_y stay empty
        (the analysis fills them from the supervisor's log) and collisions is 0.
        survivors_found counts the survivors this robot knows (own and received).
        """
        self.log.write({
            "run_id": config.RUN_ID, "setup": config.SETUP, "layout": self.layout, "seed": config.SEED,
            "t": round(t_s, 3), "robot": self.robot_id, "state": str(self.state),
            "est_x": round(pose.x, 4), "est_y": round(pose.y, 4), "est_heading": round(pose.heading, 4),
            "true_x": "", "true_y": "", "survivors_found": len(self.survivors),
            "hazard_entries": self.hazard_entries, "collisions": 0,
            "distance_m": round(self.odometry.distance_m, 4),
        })

    # --- one step -------------------------------------------------------------

    def step(self) -> None:
        """Run one control step: sense, decide, act, log."""
        t_s = self.robot.getTime()
        pose = self.odometry.update(*self.sensors.encoders_rad(), self.sensors.heading_rad())
        if 0.0 < self.fail_at_s <= t_s:
            # Simulated breakdown (T8): stand still, decide and send nothing, but keep
            # logging so the analysis still has this robot's rows.
            self.set_wheels(0.0, 0.0)
            if self.step_count % config.LOG_EVERY_N_STEPS == 0:
                self.write_log_row(t_s, pose)
            self.step_count += 1
            return
        self.read_radio(t_s)

        # Arrival at an entrance: a new dead-end turnaround near that entrance (SPEC §6).
        new_turnaround = self.follower.turnarounds > self.turnarounds_seen
        self.turnarounds_seen = self.follower.turnarounds
        near_other = within((pose.x, pose.y), self.other_entrance, config.ARRIVAL_RADIUS_M)
        near_own = within((pose.x, pose.y), self.own_entrance, config.ARRIVAL_RADIUS_M)
        arrived_other = new_turnaround and near_other and not self.half_done
        arrived_own = new_turnaround and near_own and self.half_done
        if arrived_other:
            self.half_done = True
            self.say("arrived at the other entrance: my half is done")

        # A survivor counts only when close, so that its position estimate is good,
        # and only while the follower drives straight (not in the middle of a turn).
        survivor_pos = None
        detection = vision.detect_survivor()
        if detection is not None and detection.distance_m <= config.SURVIVOR_REPORT_DIST_M:
            pos = vision.survivor_position(pose, detection)
            if comms.is_new_survivor(pos, self.survivors, config.SURVIVOR_SAME_RADIUS_M):
                survivor_pos = pos
        can_report = self.follower.state == FollowerState.FOLLOW

        inputs = Inputs(
            hazard_manoeuvre=self.hazard_manoeuvre,
            new_survivor=survivor_pos is not None and can_report,
            report_finished=t_s - self.state_since_s >= config.REPORT_STOP_S,
            arrived_other=arrived_other,
            arrived_own=arrived_own,
            half_done=self.half_done,
            partner_half_done=self.partner_half_done,
            radio_enabled=config.RADIO_ENABLED,
            wait_timed_out=t_s - self.state_since_s >= config.WAIT_PARTNER_TIMEOUT_S,
            time_up=t_s >= config.MISSION_TIME_LIMIT_S,
        )
        new_state = next_state(self.state, inputs)
        if new_state != self.state:
            self.enter(new_state, t_s, pose, survivor_pos)

        self.act()
        if config.RADIO_ENABLED and t_s >= self.next_status_s:
            self.send_status(t_s, pose)
            self.next_status_s = t_s + config.STATUS_PERIOD_S
        if self.step_count % config.LOG_EVERY_N_STEPS == 0:
            self.write_log_row(t_s, pose)
        self.step_count += 1

    def enter(self, new_state: State, t_s: float, pose: Pose, survivor_pos: tuple[float, float] | None) -> None:
        """Change state and do the one-off actions of entering or leaving a state.

        Args:
            new_state: The state to enter.
            t_s: Simulation time in seconds.
            pose: Current pose estimate.
            survivor_pos: Position of the new survivor, when entering REPORT_SURVIVOR.
        """
        old_state = self.state
        self.state = new_state
        self.state_since_s = t_s
        self.say(f"{old_state} -> {new_state}")
        if old_state == State.REPORT_SURVIVOR:
            self.led.set(0)
        if new_state == State.REPORT_SURVIVOR and survivor_pos is not None:
            self.led.set(1)  # the visible "survivor found" signal (SPEC §1)
            self.add_survivor(survivor_pos, t_s, "own")
            if config.RADIO_ENABLED:
                comms.send(comms.make_message("survivor", self.robot_id, t_s,
                                              pos=[round(survivor_pos[0], 3), round(survivor_pos[1], 3)]))
        if new_state in (State.WAIT_PARTNER, State.DONE):
            self.send_status(t_s, pose)  # tell the partner at once, not at the next periodic status
        self.write_log_row(t_s, pose)  # every state change is in the log, between the periodic rows

    def act(self) -> None:
        """Carry out the current state's action for this step."""
        if self.state not in (State.EXPLORE, State.AVOID_HAZARD):
            self.set_wheels(0.0, 0.0)  # REPORT_SURVIVOR, WAIT_PARTNER and DONE stand still
            return
        if self.robot.getTime() < self.start_delay_s:
            self.set_wheels(0.0, 0.0)  # staggered start (T7): not started yet
            return
        before = self.follower.state
        readings = self.sensors.read(self.robot.getTime(), self.odometry.travelled_m)
        self.set_wheels(*self.follower.update(readings))
        after = self.follower.state
        # The hazard U-turn is BACK_OFF -> TURN -> CROSS -> TURN -> FOLLOW. It starts
        # with BACK_OFF and ends when the follower is back in FOLLOW; the TURNs in
        # between keep the flag as it is.
        if after == FollowerState.BACK_OFF and before != FollowerState.BACK_OFF:
            self.hazard_entries += 1
            self.hazard_manoeuvre = True
        elif after in (FollowerState.FOLLOW, FollowerState.PASS_OPENING):
            self.hazard_manoeuvre = False


def main() -> None:
    """Create the robot and run the control loop until the simulation ends."""
    robot = Robot()
    applied = apply_overrides(config, sys.argv[1:])
    scout = Scout(robot, parse_robot_id(sys.argv))
    if applied:
        scout.say(f"config overrides: {' '.join(applied)}")
    # robot.step() returns -1 when Webots stops the simulation.
    while robot.step(scout.time_step_ms) != -1:
        scout.step()
    scout.log.close()
    scout.survivor_log.close()


if __name__ == "__main__":
    main()
