"""Scout robot controller: devices, main loop and the actions of each state.

Each step (Scout.step):
  1. update the pose estimate (odometry from wheel encoders and compass),
  2. read_radio: the partner's survivors and "half done" status,
  3. check_arrival: has the robot just reached an entrance?
  4. look_for_survivor: a new survivor close in front of the camera?
  5. next_state (states.py) chooses the state from build_inputs,
  6. act: the wall follower drives in EXPLORE and AVOID_HAZARD, else stand still,
  7. send the periodic status and write the log row.

Devices: wheel motors, body LED (led8), camera, radio emitter/receiver; the IR, floor,
compass and encoder sensors through sensing.py. The true position is never read.

The robot id comes from the robot's name (robot_1 / robot_2). NAME=VALUE controller
arguments override config.py for one run (the batch runner sets them).
Logs: results/scout_<run_id>_r<id>.csv and results/survivors_<run_id>_r<id>.csv.
"""

import sys
from pathlib import Path

from controller import LED, Camera, Emitter, Motor, Receiver, Robot  # pyright: ignore[reportMissingImports]

import config
import vision
from comms import Radio, is_new_survivor, make_message
from logger import SURVIVOR_COLUMNS, StepLogger
from motion import FollowerState, Odometry, Pose, WallFollower
from sensing import SensorReader, get_device
from states import Inputs, State, next_state, within

RESULTS_DIR = Path(__file__).resolve().parents[2] / "results"


def robot_id_from_name(name: str) -> int:
    """Return the id of a robot named "robot_<id>"."""
    prefix, _, number = name.partition("_")
    if prefix != "robot" or not number.isdigit() or int(number) not in config.ROBOT_IDS:
        raise ValueError(f"robot name must be robot_1 or robot_2, not {name!r}")
    return int(number)


def start_pose_for(layout: str, robot_id: int) -> Pose:
    """The known start pose from config (allowed for navigation; it is not a true position read in the run)."""
    poses = config.START_POSES.get(layout, {})
    if robot_id not in poses:
        raise ValueError(f"No start pose for robot {robot_id} in layout '{layout}'; add it to config.START_POSES")
    return Pose(*poses[robot_id])


class Scout:
    def __init__(self, robot: Robot) -> None:
        self.robot = robot
        self.robot_id = robot_id_from_name(robot.getName())
        self.time_step_ms = int(robot.getBasicTimeStep())
        self.layout = config.LAYOUT or Path(robot.getWorldPath()).stem
        start = start_pose_for(self.layout, self.robot_id)
        # Each robot must first reach the partner's entrance, which is the partner's start pose.
        self.own_entrance = (start.x, start.y)
        other = start_pose_for(self.layout, 3 - self.robot_id)
        self.other_entrance = (other.x, other.y)

        # Each robot gets its own noise seed, so the two robots' noise differs.
        self.sensors = SensorReader(robot, self.time_step_ms, config.SEED * 10 + self.robot_id)
        self.motors = [get_device(robot, f"{side} wheel motor", Motor) for side in ("left", "right")]
        for motor in self.motors:
            motor.setPosition(float("inf"))  # velocity control
            motor.setVelocity(0.0)
        self.led = get_device(robot, config.LED_NAME, LED)
        self.camera = get_device(robot, config.CAMERA_NAME, Camera)
        self.camera.enable(self.time_step_ms)
        # Without radio the robot never sends or listens.
        self.radio = None
        if config.RADIO_ENABLED:
            self.radio = Radio(
                get_device(robot, config.EMITTER_NAME, Emitter),
                get_device(robot, config.RECEIVER_NAME, Receiver),
                self.robot_id,
                self.time_step_ms,
            )

        self.odometry = Odometry(start)
        self.follower = WallFollower(config)
        self.state = State.EXPLORE
        self.start_delay_s = config.ROBOT_2_START_DELAY_S if self.robot_id == 2 else 0.0
        self.fail_at_s = config.ROBOT_2_FAIL_AT_S if self.robot_id == 2 else 0.0
        self.state_since_s = 0.0
        self.half_done = False  # reached the other entrance
        self.partner_half_done = False
        self.survivors: list[tuple[float, float]] = []  # own and received
        self.hazard_entries = 0
        self.hazard_manoeuvre = False  # the follower is in its hazard U-turn
        self.turnarounds_seen = 0
        self.next_status_s = 0.0
        self.step_count = 0

        tag = f"{config.RUN_ID}_r{self.robot_id}"
        self.log = StepLogger(RESULTS_DIR / f"scout_{tag}.csv")
        self.survivor_log = StepLogger(RESULTS_DIR / f"survivors_{tag}.csv", SURVIVOR_COLUMNS)
        self.say(
            f"start layout={self.layout} run_id={config.RUN_ID} setup={config.SETUP} "
            f"radio={config.RADIO_ENABLED} mode={config.MODE}"
        )

    def say(self, text: str) -> None:
        print(f"[scout {self.robot_id}] t={self.robot.getTime():6.2f} {text}", flush=True)

    def set_wheels(self, left_rad_s: float, right_rad_s: float) -> None:
        self.motors[0].setVelocity(left_rad_s)
        self.motors[1].setVelocity(right_rad_s)

    def add_survivor(self, pos: tuple[float, float], t_s: float, source: str) -> None:
        """Remember a survivor and log it; source is "own" (camera) or "partner" (radio)."""
        self.survivors.append(pos)
        self.survivor_log.write(
            {
                "run_id": config.RUN_ID,
                "robot": self.robot_id,
                "t": round(t_s, 3),
                "x": round(pos[0], 3),
                "y": round(pos[1], 3),
                "source": source,
            }
        )
        self.say(f"survivor #{len(self.survivors)} ({source}) at ({pos[0]:.2f}, {pos[1]:.2f})")

    def send_status(self) -> None:
        if self.radio is not None:
            self.radio.send(make_message("status", self.robot_id, state=str(self.state), half_done=self.half_done))

    def read_radio(self, t_s: float) -> None:
        if self.radio is None:
            return
        for msg in self.radio.receive_all():
            if msg["type"] == "status" and msg.get("half_done"):
                if not self.partner_half_done:
                    self.say("partner reports half done")
                self.partner_half_done = True
            elif msg["type"] == "survivor":
                pos = (float(msg["pos"][0]), float(msg["pos"][1]))
                if is_new_survivor(pos, self.survivors, config.SURVIVOR_SAME_RADIUS_M):
                    self.add_survivor(pos, t_s, "partner")

    def write_log_row(self, t_s: float, pose: Pose) -> None:
        # survivors_found counts the survivors this robot knows (own and received).
        self.log.write(
            {
                "run_id": config.RUN_ID,
                "setup": config.SETUP,
                "layout": self.layout,
                "seed": config.SEED,
                "t": round(t_s, 3),
                "robot": self.robot_id,
                "state": str(self.state),
                "est_x": round(pose.x, 4),
                "est_y": round(pose.y, 4),
                "est_heading": round(pose.heading, 4),
                "survivors_found": len(self.survivors),
                "hazard_entries": self.hazard_entries,
                "distance_m": round(self.odometry.distance_m, 4),
            }
        )

    def log_step(self, t_s: float, pose: Pose) -> None:
        if self.step_count % config.LOG_EVERY_N_STEPS == 0:
            self.write_log_row(t_s, pose)
        self.step_count += 1

    def step(self) -> None:
        t_s = self.robot.getTime()
        pose = self.odometry.update(*self.sensors.encoders_rad(), self.sensors.heading_rad())
        if 0.0 < self.fail_at_s <= t_s:
            # Simulated breakdown (T8): stand still and stay silent, but keep logging.
            self.set_wheels(0.0, 0.0)
            self.log_step(t_s, pose)
            return
        self.read_radio(t_s)
        arrived_other, arrived_own = self.check_arrival(pose)
        survivor_pos = self.look_for_survivor(pose)
        inputs = self.build_inputs(t_s, arrived_other, arrived_own, survivor_pos)
        new_state = next_state(self.state, inputs)
        if new_state != self.state:
            self.enter(new_state, t_s, pose, survivor_pos)
        self.act()
        if self.radio is not None and t_s >= self.next_status_s:
            self.send_status()
            self.next_status_s = t_s + config.STATUS_PERIOD_S
        self.log_step(t_s, pose)

    def check_arrival(self, pose: Pose) -> tuple[bool, bool]:
        """Return (arrived at the other entrance, arrived back at the own entrance) in this step."""
        # Arriving = a new dead-end turnaround near the entrance: every entrance is a dead end.
        new_turnaround = self.follower.turnarounds > self.turnarounds_seen
        self.turnarounds_seen = self.follower.turnarounds
        near_other = within((pose.x, pose.y), self.other_entrance, config.ARRIVAL_RADIUS_M)
        near_own = within((pose.x, pose.y), self.own_entrance, config.ARRIVAL_RADIUS_M)
        arrived_other = new_turnaround and near_other and not self.half_done
        arrived_own = new_turnaround and near_own and self.half_done
        if arrived_other:
            self.half_done = True
            self.say("arrived at the other entrance: my half is done")
        return arrived_other, arrived_own

    def look_for_survivor(self, pose: Pose) -> tuple[float, float] | None:
        """Position of a new survivor close enough to report, else None."""
        # Only close survivors count, so that the position estimate is good.
        detection = vision.detect_survivor(self.camera)
        if detection is None or detection.distance_m > config.SURVIVOR_REPORT_DIST_M:
            return None
        pos = vision.survivor_position(pose, detection)
        return pos if is_new_survivor(pos, self.survivors, config.SURVIVOR_SAME_RADIUS_M) else None

    def build_inputs(
        self, t_s: float, arrived_other: bool, arrived_own: bool, survivor_pos: tuple[float, float] | None
    ) -> Inputs:
        # A survivor is reported only while driving straight, not in the middle of a turn.
        can_report = self.follower.state == FollowerState.FOLLOW
        return Inputs(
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

    def enter(self, new_state: State, t_s: float, pose: Pose, survivor_pos: tuple[float, float] | None) -> None:
        """Change state and do the one-off actions of leaving the old and entering the new state."""
        old_state = self.state
        self.state = new_state
        self.state_since_s = t_s
        self.say(f"{old_state} -> {new_state}")
        if old_state == State.REPORT_SURVIVOR:
            self.led.set(0)
        if new_state == State.REPORT_SURVIVOR and survivor_pos is not None:
            self.led.set(1)  # the visible "survivor found" signal
            self.add_survivor(survivor_pos, t_s, "own")
            if self.radio is not None:
                pos = [round(survivor_pos[0], 3), round(survivor_pos[1], 3)]
                self.radio.send(make_message("survivor", self.robot_id, pos=pos))
        if new_state in (State.WAIT_PARTNER, State.DONE):
            self.send_status()  # tell the partner at once, not at the next periodic status
        self.write_log_row(t_s, pose)  # every state change is logged, between the periodic rows

    def act(self) -> None:
        if self.state not in (State.EXPLORE, State.AVOID_HAZARD):
            self.set_wheels(0.0, 0.0)
            return
        if self.robot.getTime() < self.start_delay_s:
            self.set_wheels(0.0, 0.0)  # staggered start (T7)
            return
        before = self.follower.state
        readings = self.sensors.read(self.robot.getTime(), self.odometry.travelled_m)
        self.set_wheels(*self.follower.update(readings))
        after = self.follower.state
        # The hazard U-turn is BACK_OFF -> TURN -> CROSS -> TURN -> FOLLOW: it starts with
        # BACK_OFF and ends back in FOLLOW; the TURNs in between keep the flag.
        if after == FollowerState.BACK_OFF and before != FollowerState.BACK_OFF:
            self.hazard_entries += 1
            self.hazard_manoeuvre = True
        elif after in (FollowerState.FOLLOW, FollowerState.PASS_OPENING):
            self.hazard_manoeuvre = False


def main() -> None:
    robot = Robot()
    applied = config.apply_overrides(config, sys.argv[1:])
    scout = Scout(robot)
    if applied:
        scout.say(f"config overrides: {' '.join(applied)}")
    while robot.step(scout.time_step_ms) != -1:
        scout.step()
    scout.log.close()
    scout.survivor_log.close()


if __name__ == "__main__":
    main()
