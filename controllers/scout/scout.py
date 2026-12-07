import sys
from pathlib import Path

from controller import LED, Camera, Emitter, Motor, Receiver, Robot

import config
import vision
from comms import Radio, is_new_place
from logger import REPORT_COLUMNS, StepLogger
from motion import FollowerState, Odometry, Pose, WallFollower
from sensing import SensorReader, get_device
from states import Inputs, State, next_state, within

# folder for the log files, in the project root
RESULTS_DIR = Path(__file__).resolve().parents[2] / "results"


def robot_id_from_name(name):
    """Return the id (1 or 2) of a robot named robot_1 or robot_2"""
    if name == "robot_1":
        return 1
    if name == "robot_2":
        return 2
    raise ValueError(f"robot name must be robot_1 or robot_2, not {name!r}")


def start_pose_for(layout, robot_id):
    """The start pose from config, the robot may use it, because it is known before the run"""
    poses = config.START_POSES.get(layout, {})
    if robot_id not in poses:
        raise ValueError(f"No start pose for robot {robot_id} in layout '{layout}'; add it to config.START_POSES")
    x_m, y_m, heading_rad = poses[robot_id]
    return Pose(x_m, y_m, heading_rad)


class Scout:
    """
    One scout robot: its devices, the main step and the actions of each mission state.

    Devices: wheel motors, the green body LED led8 (the red ring LEDs could look like a
    survivor to the partner's camera), camera and radio. IR, floor, compass and encoders
    are read through SensorReader. The true position is never read.

    The world is named after the layout, with a "-<run>" suffix in batch runs. Each robot
    must first reach the partner's entrance, which is the partner's start pose. Each robot
    gets its own noise seed, so the two robots' noise differs. Without radio the robot never
    sends or listens. known holds the survivor and hazard places the robot knows, its own and
    received. sighting is a new survivor close in front of the camera.
    """

    def __init__(self, robot):
        self.robot = robot
        self.robot_id = robot_id_from_name(robot.getName())
        self.time_step_ms = int(robot.getBasicTimeStep())
        self.layout = Path(robot.getWorldPath()).stem.split("-")[0]
        start = start_pose_for(self.layout, self.robot_id)
        self.own_entrance = (start.x, start.y)
        other = start_pose_for(self.layout, 3 - self.robot_id)
        self.other_entrance = (other.x, other.y)

        self.sensors = SensorReader(robot, self.time_step_ms, config.SEED * 10 + self.robot_id)
        self.motors = [get_device(robot, f"{side} wheel motor", Motor) for side in ("left", "right")]
        for motor in self.motors:
            # infinite target position: the motor is driven by velocity
            motor.setPosition(float("inf"))
            motor.setVelocity(0.0)
        self.led = get_device(robot, "led8", LED)
        self.camera = get_device(robot, "camera", Camera)
        self.camera.enable(self.time_step_ms)
        self.radio = None
        if config.RADIO_ENABLED:
            self.radio = Radio(
                get_device(robot, "emitter", Emitter),
                get_device(robot, "receiver", Receiver),
                self.robot_id,
                self.time_step_ms,
            )

        self.odometry = Odometry(start)
        self.follower = WallFollower()
        self.state = State.EXPLORE
        if self.robot_id == 2:
            self.fail_at_s = config.ROBOT_2_FAIL_AT_S
        else:
            self.fail_at_s = 0.0
        self.state_since_s = 0.0
        self.half_done = False
        self.partner_half_done = False
        self.known = {"survivor": [], "hazard": []}
        self.sighting = None
        self.turnarounds_seen = 0
        self.next_status_s = 0.0
        self.step_count = 0

        tag = f"{config.RUN_ID}_r{self.robot_id}"
        self.log = StepLogger(RESULTS_DIR / f"scout_{tag}.csv")
        self.report_log = StepLogger(RESULTS_DIR / f"reports_{tag}.csv", REPORT_COLUMNS)
        self.say(f"start layout={self.layout} run_id={config.RUN_ID} radio={config.RADIO_ENABLED} mode={config.MODE}")

    def say(self, text):
        print(f"[scout {self.robot_id}] t={self.robot.getTime():6.2f} {text}", flush=True)

    def set_wheels(self, left_rad_s, right_rad_s):
        self.motors[0].setVelocity(left_rad_s)
        self.motors[1].setVelocity(right_rad_s)

    def report(self, kind, pos, t_s, source):
        """
        Remember, log and (if it is the robot's own) send a survivor or hazard at a new place.
        kind is "survivor" or "hazard", source is "own" (camera or floor sensors) or "partner" (radio).
        """
        if not is_new_place(pos, self.known[kind], config.SAME_PLACE_RADIUS_M):
            return
        self.known[kind].append(pos)
        x, y = round(pos[0], 3), round(pos[1], 3)
        row = {"run_id": config.RUN_ID, "robot": self.robot_id, "t": round(t_s, 3), "type": kind, "x": x, "y": y}
        row["source"] = source
        self.report_log.write(row)
        self.say(f"{kind} #{len(self.known[kind])} ({source}) at ({x:.2f}, {y:.2f})")
        if source == "own" and self.radio is not None:
            self.radio.send({"type": kind, "robot": self.robot_id, "pos": [x, y]})

    def send_status(self):
        if self.radio is not None:
            self.radio.send(
                {"type": "status", "robot": self.robot_id, "state": str(self.state), "half_done": self.half_done}
            )

    def read_radio(self, t_s):
        if self.radio is None:
            return
        for msg in self.radio.receive_all():
            if msg["type"] == "status" and msg.get("half_done"):
                if not self.partner_half_done:
                    self.say("partner reports half done")
                self.partner_half_done = True
            elif msg["type"] in ("survivor", "hazard"):
                self.report(msg["type"], (float(msg["pos"][0]), float(msg["pos"][1])), t_s, "partner")

    def write_log_row(self, t_s, pose):
        self.log.write(
            {
                "run_id": config.RUN_ID,
                "t": round(t_s, 3),
                "robot": self.robot_id,
                "state": str(self.state),
                "est_x": round(pose.x, 4),
                "est_y": round(pose.y, 4),
                "est_heading": round(pose.heading, 4),
                "survivors_found": len(self.known["survivor"]),
                "distance_m": round(self.odometry.distance_m, 4),
            }
        )

    def log_step(self, t_s, pose):
        if self.step_count % config.LOG_EVERY_N_STEPS == 0:
            self.write_log_row(t_s, pose)
        self.step_count += 1

    def step(self):
        """
        One control cycle: sense, read the radio, decide the mission state, act, send the status.
        A broken robot (see ROBOT_2_FAIL_AT_S) stands still and stays silent, but keeps logging.
        """
        t_s = self.robot.getTime()
        enc_left_rad, enc_right_rad = self.sensors.encoders_rad()
        pose = self.odometry.update(enc_left_rad, enc_right_rad, self.sensors.heading_rad())
        if 0.0 < self.fail_at_s <= t_s:
            self.set_wheels(0.0, 0.0)
            self.log_step(t_s, pose)
            return
        self.read_radio(t_s)
        arrived_other, arrived_own = self.check_arrival(pose)
        self.sighting = self.look_for_survivor(pose)
        inputs = self.build_inputs(t_s, arrived_other, arrived_own)
        new_state = next_state(self.state, inputs)
        if new_state != self.state:
            self.enter(new_state, t_s, pose)
        self.act(t_s)
        if self.radio is not None and t_s >= self.next_status_s:
            self.send_status()
            self.next_status_s = t_s + config.STATUS_PERIOD_S
        self.log_step(t_s, pose)

    def check_arrival(self, pose):
        """
        Return (arrived at the other entrance, arrived back at the own entrance) in this step.
        Arriving is a new dead-end turnaround near the entrance, because every entrance is a dead end.
        """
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

    def look_for_survivor(self, pose):
        """Position of a new survivor close enough to report, else None, only close ones give a good position"""
        detection = vision.detect_survivor(self.camera)
        if detection is None or detection.distance_m > config.SURVIVOR_REPORT_DIST_M:
            return None
        pos = vision.survivor_position(pose, detection)
        if is_new_place(pos, self.known["survivor"], config.SAME_PLACE_RADIUS_M):
            return pos
        return None

    def build_inputs(self, t_s, arrived_other, arrived_own):
        """Collect what the robot knows for the state machine, a survivor is reported only while following a wall"""
        can_report = self.follower.state == FollowerState.FOLLOW
        return Inputs(
            hazard_uturn=self.follower.hazard_uturn,
            new_survivor=self.sighting is not None and can_report,
            report_finished=t_s - self.state_since_s >= config.REPORT_STOP_S,
            arrived_other=arrived_other,
            arrived_own=arrived_own,
            half_done=self.half_done,
            partner_half_done=self.partner_half_done,
            radio_enabled=config.RADIO_ENABLED,
            wait_timed_out=t_s - self.state_since_s >= config.WAIT_PARTNER_TIMEOUT_S,
            time_up=t_s >= config.MISSION_TIME_LIMIT_S,
        )

    def enter(self, new_state, t_s, pose):
        """
        Change state and do the one-off actions of leaving the old and entering the new state.

        A hazard U-turn starts at every hazard, but only a hazard at a new place is reported.
        A survivor turns the LED on (the visible "survivor found" signal) and is reported.
        WAIT_PARTNER and DONE are sent to the partner at once, not at the next periodic status.
        Every state change is logged, between the periodic log rows.
        """
        old_state = self.state
        self.state = new_state
        self.state_since_s = t_s
        self.say(f"{old_state} -> {new_state}")
        if old_state == State.REPORT_SURVIVOR:
            self.led.set(0)
        if new_state == State.AVOID_HAZARD:
            self.report("hazard", (pose.x, pose.y), t_s, "own")
        if new_state == State.REPORT_SURVIVOR and self.sighting is not None:
            self.led.set(1)
            self.report("survivor", self.sighting, t_s, "own")
        if new_state in (State.WAIT_PARTNER, State.DONE):
            self.send_status()
        self.write_log_row(t_s, pose)

    def act(self, t_s):
        """Drive with the wall follower in EXPLORE and AVOID_HAZARD, else stand still"""
        if self.state not in (State.EXPLORE, State.AVOID_HAZARD):
            self.set_wheels(0.0, 0.0)
            return
        readings = self.sensors.read(t_s, self.odometry.travelled_m)
        left_rad_s, right_rad_s = self.follower.update(readings)
        self.set_wheels(left_rad_s, right_rad_s)


def main():
    """Run the scout until Webots ends the simulation, NAME=VALUE arguments override config.py for one run"""
    robot = Robot()
    applied = config.apply_overrides(config, sys.argv[1:])
    scout = Scout(robot)
    if applied:
        scout.say(f"config overrides: {' '.join(applied)}")
    while robot.step(scout.time_step_ms) != -1:
        scout.step()
    scout.log.close()
    scout.report_log.close()


if __name__ == "__main__":
    main()
