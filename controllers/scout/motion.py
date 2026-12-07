import math
from dataclasses import dataclass
from enum import StrEnum

import config

# e-puck wheel size, distance between the wheels and top wheel speed
WHEEL_RADIUS_M = 0.0205
AXLE_TRACK_M = 0.052
MAX_WHEEL_SPEED_RAD_S = 6.28

# numbers of the IR sensors used: ps0 front right, ps2 right, ps7 front left
PS_FRONT_RIGHT, PS_RIGHT, PS_FRONT_LEFT = 0, 2, 7
# right-wall readings kept to spot an opening: 3 older ones and the 2 newest
HISTORY_LEN = 5
HISTORY_BEFORE = 3
# readings averaged for the gap to the wall, to smooth out the IR noise
SMOOTHING_LEN = 2
QUARTER_TURN_RAD = math.pi / 2


@dataclass
class Pose:
    """Pose in the shared world frame: x east and y north in metres, heading counter-clockwise from east"""

    x: float
    y: float
    heading: float


class FollowerState(StrEnum):
    """What the wall follower is doing: following, or one of its manoeuvres"""

    FOLLOW = "FOLLOW"
    PASS_OPENING = "PASS_OPENING"
    TURN = "TURN"
    BACK_OFF = "BACK_OFF"
    CROSS = "CROSS"


@dataclass
class Sensors:
    """One step of readings, travelled_m is the signed path length from odometry (reversing subtracts)"""

    t_s: float
    ps: tuple[float, ...]
    gs: tuple[float, ...]
    heading_rad: float
    travelled_m: float


def wrap_angle(angle_rad):
    """Wrap an angle into [-pi, pi)"""
    return (angle_rad + math.pi) % (2 * math.pi) - math.pi


def snap_to_quarter_turn(angle_rad):
    """Round a heading to the nearest multiple of 90 degrees (the corridors run along the axes)"""
    return wrap_angle(round(angle_rad / QUARTER_TURN_RAD) * QUARTER_TURN_RAD)


def heading_from_compass(values):
    """Heading in radians from the compass values, in these worlds the compass reads (0, 1) facing east"""
    return math.atan2(values[0], values[1])


def clip(value, limit):
    return max(-limit, min(limit, value))


def mean(values):
    return sum(values) / len(values)


class WallFollower:
    """
    The right-hand-rule wall follower, in a maze without loops it visits every corridor.

    Follow the right wall at a fixed gap. Front blocked: turn left. Opening on the right:
    drive on a little and turn right. Hazard: back off, turn left, cross, turn left (a
    U-turn onto the other wall). Call update() once per simulation step.

    nominal_rad is the corridor direction the robot is aligned with, set by the first compass
    reading and after every turn. hazard_uturn is true from the back-off until the robot
    follows a wall again. turnarounds counts dead-end turnarounds (see count_turnaround).
    """

    def __init__(self):
        self.state = FollowerState.FOLLOW
        self.nominal_rad = 0.0
        self.first_step = True
        self.right = []
        self.state_since_s = 0.0
        self.travel_at_entry_m = 0.0
        self.settled_at_m = 0.0
        self.turn_target_rad = 0.0
        self.turn_after = FollowerState.FOLLOW
        self.turn_confirmed = 0
        self.hazard_steps = 0
        self.hazard_uturn = False
        self.turnarounds = 0
        self.last_left_turn_end_m = None
        self.front_left_turn = False

    def update(self, sensors):
        """Return the (left, right) wheel speeds in rad/s for this step"""
        if self.first_step:
            self.nominal_rad = snap_to_quarter_turn(sensors.heading_rad)
            self.first_step = False
        self.right.append(sensors.ps[PS_RIGHT])
        if len(self.right) > HISTORY_LEN:
            self.right.pop(0)
        match self.state:
            case FollowerState.FOLLOW:
                return self.follow(sensors)
            case FollowerState.PASS_OPENING:
                return self.pass_opening(sensors)
            case FollowerState.TURN:
                return self.turn(sensors)
            case FollowerState.BACK_OFF:
                return self.back_off(sensors)
            case FollowerState.CROSS:
                return self.cross(sensors)

    def enter(self, state, sensors):
        """Change state and stop the wheels for this step"""
        self.state = state
        if state == FollowerState.BACK_OFF:
            self.hazard_uturn = True
        elif state == FollowerState.FOLLOW:
            self.hazard_uturn = False
        self.state_since_s = sensors.t_s
        self.travel_at_entry_m = sensors.travelled_m
        return 0.0, 0.0

    def timed_out(self, sensors):
        """A manoeuvre that takes too long (e.g. a blocked wheel) ends anyway"""
        return sensors.t_s - self.state_since_s > config.MANOEUVRE_TIMEOUT_S

    def drive(self, speed_m_s, steer_m_s):
        """Wheel speeds in rad/s for a forward speed and a steering amount (positive steers right)"""
        left = (speed_m_s + steer_m_s) / WHEEL_RADIUS_M
        right = (speed_m_s - steer_m_s) / WHEEL_RADIUS_M
        return clip(left, MAX_WHEEL_SPEED_RAD_S), clip(right, MAX_WHEEL_SPEED_RAD_S)

    def heading_hold(self, sensors, aim_right_rad=0.0):
        """Steering in m/s back to the corridor direction (or aim_right_rad to the right of it)"""
        error = wrap_angle(sensors.heading_rad - (self.nominal_rad - aim_right_rad))
        return config.HEADING_GAIN_M_S_PER_RAD * error

    def front_blocked(self, sensors):
        return max(sensors.ps[PS_FRONT_RIGHT], sensors.ps[PS_FRONT_LEFT]) > config.FRONT_BLOCKED_IR

    def right_wall_lost(self):
        """
        True at an opening on the right: the right IR reading drops sharply.

        A robot drifting away from the wall loses it slowly, over many steps. At an opening
        the reading drops to "nothing" within one step. So the mean of the two newest
        readings is compared with the three before them.
        """
        if len(self.right) < HISTORY_LEN:
            return False
        before = mean(self.right[:HISTORY_BEFORE])
        now = mean(self.right[HISTORY_BEFORE:])
        return before >= config.RIGHT_WAS_SEEN_IR and now < config.RIGHT_LOST_IR

    def correction(self, error_ir):
        """Steering in m/s for a lane error in IR counts (positive: steer right), P or bang-bang"""
        if config.MODE == "bang_bang":
            if error_ir > config.BANG_BANG_DEADBAND_IR:
                return config.BANG_BANG_STEER_M_S
            if error_ir < -config.BANG_BANG_DEADBAND_IR:
                return -config.BANG_BANG_STEER_M_S
            return 0.0
        return clip(config.P_GAIN_M_S_PER_IR * error_ir, config.STEER_LIMIT_M_S)

    def lane_steering(self, sensors):
        """
        Steering in m/s that keeps the gap to the right wall (positive: steer right).

        A reading above the target means too close to the wall, so the robot steers left.
        With no wall in reach it aims a little right of the corridor and closes in on the
        wall slowly instead of hitting it. In P mode the compass heading error is added as
        damping (the D of the PD controller): it reacts before the IR error grows, so the
        robot does not swing about the target.
        """
        right = mean(self.right[-SMOOTHING_LEN:])
        if right < config.WALL_SEEN_IR:
            return clip(self.heading_hold(sensors, config.FIND_WALL_ANGLE_RAD), config.STEER_LIMIT_M_S)
        steer = -self.correction(right - config.RIGHT_TARGET_IR)
        if config.MODE == "p":
            steer += self.heading_hold(sensors)
        return clip(steer, config.STEER_LIMIT_M_S)

    def follow(self, sensors):
        """
        Follow the right wall, reacting to a hazard, a wall ahead or an opening on the right, in that order.

        One dark floor reading can be a dip while the robot speeds up (it tips forward), so
        only several dark readings in a row count as a hazard. A wall ahead while the robot
        is not straight in the corridor is a side wall met at an angle: the robot only turns
        back to the corridor direction.
        """
        if min(sensors.gs) < config.HAZARD_GS_BELOW:
            self.hazard_steps += 1
        else:
            self.hazard_steps = 0
        if self.hazard_steps >= config.HAZARD_CONFIRM_STEPS:
            self.hazard_steps = 0
            self.right.clear()
            return self.enter(FollowerState.BACK_OFF, sensors)
        if self.front_blocked(sensors):
            if abs(wrap_angle(sensors.heading_rad - self.nominal_rad)) > config.FRONT_ALIGNED_TOLERANCE_RAD:
                return self.start_turn(sensors, self.nominal_rad, FollowerState.FOLLOW)
            return self.start_turn(sensors, self.nominal_rad + QUARTER_TURN_RAD, FollowerState.FOLLOW, front_left=True)
        if self.right_wall_lost() and sensors.travelled_m - self.settled_at_m >= config.SETTLE_DISTANCE_M:
            return self.enter(FollowerState.PASS_OPENING, sensors)
        return self.drive(config.CRUISE_SPEED_M_S, self.lane_steering(sensors))

    def pass_opening(self, sensors):
        """Drive on until the robot's centre is beside the middle of the new lane, then turn right"""
        driven = sensors.travelled_m - self.travel_at_entry_m
        if driven >= config.PASS_DISTANCE_M or self.front_blocked(sensors) or self.timed_out(sensors):
            return self.start_turn(sensors, self.nominal_rad - QUARTER_TURN_RAD, FollowerState.FOLLOW)
        return self.drive(config.CRUISE_SPEED_M_S, self.heading_hold(sensors))

    def start_turn(self, sensors, target_rad, after, front_left=False):
        """
        Begin turning in place to target_rad, front_left marks a left turn at a wall across the corridor.
        The hazard count restarts, because readings from before and after a turn are not "in a row".
        """
        self.turn_target_rad = wrap_angle(target_rad)
        self.turn_after = after
        self.turn_confirmed = 0
        self.front_left_turn = front_left
        self.hazard_steps = 0
        return self.enter(FollowerState.TURN, sensors)

    def turn(self, sensors):
        """
        Turn in place towards the target heading, then go on to the next follower state.

        The turn speed is fast for large errors and slow near the target, but never below
        TURN_MIN_RAD_S, so the turn always arrives. A positive error is a left turn: left
        wheel back, right wheel forward.
        """
        error = wrap_angle(self.turn_target_rad - sensors.heading_rad)
        if abs(error) < config.TURN_TOLERANCE_RAD:
            self.turn_confirmed += 1
        else:
            self.turn_confirmed = 0
        if self.turn_confirmed >= config.TURN_CONFIRM_STEPS or self.timed_out(sensors):
            self.nominal_rad = snap_to_quarter_turn(self.turn_target_rad)
            self.settled_at_m = sensors.travelled_m
            self.count_turnaround(sensors)
            self.right.clear()
            return self.enter(self.turn_after, sensors)
        speed = max(min(abs(config.TURN_GAIN_RAD_S_PER_RAD * error), config.TURN_MAX_RAD_S), config.TURN_MIN_RAD_S)
        speed = math.copysign(speed, error)
        return -speed, speed

    def count_turnaround(self, sensors):
        """
        Count a dead-end turnaround: two "front blocked" left turns close together.

        In a dead end the robot turns left at the end wall, drives about 18 cm across and
        turns left again. Two left turns at maze corners are at least a wall length apart,
        so two such turns less than TURNAROUND_MAX_DRIVE_M apart mean a dead end. Any other
        turn breaks the pair. The scout uses this to notice arriving at an entrance.
        """
        if not self.front_left_turn:
            self.last_left_turn_end_m = None
            return
        previous = self.last_left_turn_end_m
        if previous is not None and sensors.travelled_m - previous < config.TURNAROUND_MAX_DRIVE_M:
            self.turnarounds += 1
            self.last_left_turn_end_m = None
        else:
            self.last_left_turn_end_m = sensors.travelled_m

    def back_off(self, sensors):
        """Reverse a little away from a hazard, then turn left (the start of the hazard U-turn)"""
        backed = self.travel_at_entry_m - sensors.travelled_m
        if backed >= config.BACKOFF_DISTANCE_M or self.timed_out(sensors):
            return self.start_turn(sensors, self.nominal_rad + QUARTER_TURN_RAD, FollowerState.CROSS)
        return self.drive(-config.BACKOFF_SPEED_M_S, self.heading_hold(sensors))

    def cross(self, sensors):
        """Drive straight over to the far wall (no wall following here), then turn left"""
        if self.front_blocked(sensors) or self.timed_out(sensors):
            return self.start_turn(sensors, self.nominal_rad + QUARTER_TURN_RAD, FollowerState.FOLLOW)
        return self.drive(config.CRUISE_SPEED_M_S, self.heading_hold(sensors))


class Odometry:
    """
    Dead reckoning: each step's wheel travel moved along the compass heading.

    The compass does not drift, so only wheel slip adds up as position error. The start
    pose comes from config.START_POSES, so both robots share the world frame. distance_m
    is the path length, travelled_m is signed (reversing subtracts), which the back-off uses.
    """

    def __init__(self, start):
        self.pose = start
        self.distance_m = 0.0
        self.travelled_m = 0.0
        self.last_enc = None

    def update(self, enc_left_rad, enc_right_rad, heading_rad):
        """
        Move the pose by this step's wheel travel and return it, the first call only sets the reference.
        Turning in place moves the wheels in opposite directions, so their mean travel is
        about 0 and the position does not change.
        """
        if self.last_enc is None:
            self.last_enc = (enc_left_rad, enc_right_rad)
            self.pose = Pose(self.pose.x, self.pose.y, heading_rad)
            return self.pose
        d_left = (enc_left_rad - self.last_enc[0]) * WHEEL_RADIUS_M
        d_right = (enc_right_rad - self.last_enc[1]) * WHEEL_RADIUS_M
        self.last_enc = (enc_left_rad, enc_right_rad)
        step_m = (d_left + d_right) / 2
        self.distance_m += abs(step_m)
        self.travelled_m += step_m
        self.pose = Pose(
            self.pose.x + step_m * math.cos(heading_rad),
            self.pose.y + step_m * math.sin(heading_rad),
            heading_rad,
        )
        return self.pose
