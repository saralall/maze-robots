"""Motion layer of the scout: the right-hand-rule wall follower and wheel odometry.

WallFollower turns one step of sensor readings into two wheel speeds; Odometry turns
the wheel encoders and the compass into an estimated pose. No map, only reactive rules.
Pure Python (no devices), so it is tested with pytest.

Rules of the wall follower (in a maze without loops they visit every corridor):
  FOLLOW        hold the right IR (ps2) at RIGHT_TARGET_IR, a fixed gap to the right wall.
                No wall in reach: drive at a shallow angle towards the right.
  Front blocked turn left 90 degrees in place: the wall ahead becomes the right wall.
  Wall lost     an opening on the right: drive on a little (PASS_OPENING), turn right 90 degrees.
  Hazard        back off (BACK_OFF), turn left, cross to the far wall (CROSS), turn left
                again: a U-turn that ends on the other wall, as the right-hand rule wants.
"""

import math
from collections import deque
from dataclasses import dataclass
from enum import StrEnum
from typing import Any

# e-puck geometry, from the Webots PROTO.
WHEEL_RADIUS_M = 0.0205
AXLE_TRACK_M = 0.052
MAX_WHEEL_SPEED_RAD_S = 6.28

PS_FRONT_RIGHT, PS_RIGHT, PS_FRONT_LEFT = 0, 2, 7
# Right-wall readings kept for the "wall lost" test: 3 from before and 2 from now.
HISTORY_LEN = 5
HISTORY_BEFORE = 3
# Readings averaged for the lane error, to take the IR noise (about +-4) out of it.
SMOOTHING_LEN = 2
QUARTER_TURN_RAD = math.pi / 2
BACK_OFF_TIMEOUT_S = 5.0


@dataclass(frozen=True)
class Pose:
    """Pose in the shared world frame: x east and y north in metres, heading counter-clockwise from east."""

    x: float
    y: float
    heading: float


class FollowerState(StrEnum):
    FOLLOW = "FOLLOW"
    PASS_OPENING = "PASS_OPENING"
    TURN = "TURN"
    BACK_OFF = "BACK_OFF"
    CROSS = "CROSS"


@dataclass(frozen=True)
class Sensors:
    """One step of readings. travelled_m is the signed path length from odometry (reversing subtracts)."""

    t_s: float
    ps: tuple[float, ...]
    gs: tuple[float, ...]
    heading_rad: float
    travelled_m: float


def wrap_angle(angle_rad: float) -> float:
    """Wrap an angle into [-pi, pi)."""
    return (angle_rad + math.pi) % (2 * math.pi) - math.pi


def snap_to_quarter_turn(angle_rad: float) -> float:
    """Round a heading to the nearest multiple of 90 degrees (the corridors run along the axes)."""
    return wrap_angle(round(angle_rad / QUARTER_TURN_RAD) * QUARTER_TURN_RAD)


def heading_from_compass(values: list[float] | tuple[float, ...]) -> float:
    # In these worlds the compass reads (0, 1) facing east and (1, 0) facing north
    # (checked in Webots R2025a), so the heading is atan2(x, y).
    return math.atan2(values[0], values[1])


def clip(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def mean(values: list[float] | deque[float]) -> float:
    return sum(values) / len(values)


class WallFollower:
    """The right-hand-rule wall follower. Call update() once per simulation step."""

    def __init__(self, cfg: Any) -> None:
        self.cfg = cfg
        self.state = FollowerState.FOLLOW
        self._nominal_rad: float | None = None  # the corridor direction the robot is aligned with
        self._right: deque[float] = deque(maxlen=HISTORY_LEN)  # recent ps2 readings
        self._state_since_s = 0.0
        self._travel_at_entry_m = 0.0
        self._settled_at_m = 0.0  # travelled_m at the end of the last manoeuvre
        self._turn_target_rad = 0.0
        self._turn_after = FollowerState.FOLLOW
        self._turn_confirmed = 0
        self._hazard_steps = 0  # low floor readings in a row
        self.turnarounds = 0  # dead-end turnarounds so far (see _count_turnaround)
        # travelled_m at the end of the last "front blocked" left turn, or None if the
        # last turn was another kind.
        self._last_left_turn_end_m: float | None = None
        self._front_left_turn = False

    def update(self, s: Sensors) -> tuple[float, float]:
        """Return the (left, right) wheel speeds in rad/s for this step."""
        if self._nominal_rad is None:
            self._nominal_rad = snap_to_quarter_turn(s.heading_rad)
        self._right.append(s.ps[PS_RIGHT])
        handlers = {
            FollowerState.FOLLOW: self._follow,
            FollowerState.PASS_OPENING: self._pass_opening,
            FollowerState.TURN: self._turn,
            FollowerState.BACK_OFF: self._back_off,
            FollowerState.CROSS: self._cross,
        }
        return handlers[self.state](s)

    @property
    def nominal_rad(self) -> float:
        assert self._nominal_rad is not None
        return self._nominal_rad

    def _enter(self, state: FollowerState, s: Sensors) -> tuple[float, float]:
        """Change state and stop the wheels for this step."""
        self.state = state
        self._state_since_s = s.t_s
        self._travel_at_entry_m = s.travelled_m
        return 0.0, 0.0

    def _drive(self, speed_m_s: float, steer_m_s: float) -> tuple[float, float]:
        """Wheel speeds in rad/s for a forward speed and a steering amount (positive steers right)."""
        left = (speed_m_s + steer_m_s) / WHEEL_RADIUS_M
        right = (speed_m_s - steer_m_s) / WHEEL_RADIUS_M
        return clip(left, MAX_WHEEL_SPEED_RAD_S), clip(right, MAX_WHEEL_SPEED_RAD_S)

    def _heading_hold(self, s: Sensors, aim_right_rad: float = 0.0) -> float:
        """Steering in m/s back to the corridor direction (or aim_right_rad to the right of it)."""
        error = wrap_angle(s.heading_rad - (self.nominal_rad - aim_right_rad))
        return self.cfg.HEADING_GAIN_M_S_PER_RAD * error

    def _front_blocked(self, s: Sensors) -> bool:
        return max(s.ps[PS_FRONT_RIGHT], s.ps[PS_FRONT_LEFT]) > self.cfg.FRONT_BLOCKED_IR

    def _right_wall_lost(self) -> bool:
        # A robot drifting away from the wall reads 105, 90, 76, 67 over many steps; an
        # opening drops from about the target to "nothing" within one step. So the mean
        # of the last two readings is compared with the three before them.
        if len(self._right) < HISTORY_LEN:
            return False
        before = mean(list(self._right)[:HISTORY_BEFORE])
        now = mean(list(self._right)[HISTORY_BEFORE:])
        return before >= self.cfg.RIGHT_WAS_SEEN_IR and now < self.cfg.RIGHT_LOST_IR

    def _correction(self, error_ir: float) -> float:
        """Steering in m/s for a lane error in IR counts (positive: steer right)."""
        if self.cfg.MODE == "bang_bang":
            if error_ir > self.cfg.BANG_BANG_DEADBAND_IR:
                return self.cfg.BANG_BANG_STEER_M_S
            if error_ir < -self.cfg.BANG_BANG_DEADBAND_IR:
                return -self.cfg.BANG_BANG_STEER_M_S
            return 0.0
        return clip(self.cfg.P_GAIN_M_S_PER_IR * error_ir, self.cfg.STEER_LIMIT_M_S)

    def _lane_steering(self, s: Sensors) -> float:
        """Steering in m/s that keeps the gap to the right wall (positive: steer right)."""
        cfg = self.cfg
        right = mean(list(self._right)[-SMOOTHING_LEN:])
        if right < cfg.WALL_SEEN_IR:
            # No wall in reach: aim a little right of the corridor, so the robot closes in
            # on the wall slowly instead of hitting it.
            return clip(self._heading_hold(s, cfg.FIND_WALL_ANGLE_RAD), cfg.STEER_LIMIT_M_S)
        # A reading above the target means too close to the wall: steer left.
        steer = -self._correction(right - cfg.RIGHT_TARGET_IR)
        if cfg.MODE == "p":
            # Damping (the D of the PD controller): the compass heading error reacts before
            # the IR error grows, so the robot does not swing about the target.
            steer += self._heading_hold(s)
        return clip(steer, cfg.STEER_LIMIT_M_S)

    def _follow(self, s: Sensors) -> tuple[float, float]:
        # The events in order of importance: hazard, wall ahead, opening on the right.
        # One low floor reading can be a dip while accelerating (the robot pitches
        # forward), so only several low readings in a row count as a hazard.
        self._hazard_steps = self._hazard_steps + 1 if min(s.gs) < self.cfg.HAZARD_GS_BELOW else 0
        if self._hazard_steps >= self.cfg.HAZARD_CONFIRM_STEPS:
            self._hazard_steps = 0
            self._right.clear()
            return self._enter(FollowerState.BACK_OFF, s)
        if self._front_blocked(s):
            if abs(wrap_angle(s.heading_rad - self.nominal_rad)) > self.cfg.FRONT_ALIGNED_TOLERANCE_RAD:
                # Not a wall across the corridor: the robot came at a side wall at an angle.
                return self._start_turn(s, self.nominal_rad, FollowerState.FOLLOW)
            return self._start_turn(s, self.nominal_rad + QUARTER_TURN_RAD, FollowerState.FOLLOW, front_left=True)
        if self._right_wall_lost() and s.travelled_m - self._settled_at_m >= self.cfg.SETTLE_DISTANCE_M:
            return self._enter(FollowerState.PASS_OPENING, s)
        return self._drive(self.cfg.CRUISE_SPEED_M_S, self._lane_steering(s))

    def _pass_opening(self, s: Sensors) -> tuple[float, float]:
        # Drive on until the robot's centre is beside the middle of the new lane, then turn right.
        driven = s.travelled_m - self._travel_at_entry_m
        timed_out = s.t_s - self._state_since_s > self.cfg.PASS_TIMEOUT_S
        if driven >= self.cfg.PASS_DISTANCE_M or self._front_blocked(s) or timed_out:
            return self._start_turn(s, self.nominal_rad - QUARTER_TURN_RAD, FollowerState.FOLLOW)
        return self._drive(self.cfg.CRUISE_SPEED_M_S, self._heading_hold(s))

    def _start_turn(
        self, s: Sensors, target_rad: float, after: FollowerState, front_left: bool = False
    ) -> tuple[float, float]:
        """Begin turning in place to target_rad. front_left marks a left turn at a wall across the corridor."""
        self._turn_target_rad = wrap_angle(target_rad)
        self._turn_after = after
        self._turn_confirmed = 0
        self._front_left_turn = front_left
        # Readings from before and after a turn are not "in a row".
        self._hazard_steps = 0
        return self._enter(FollowerState.TURN, s)

    def _turn(self, s: Sensors) -> tuple[float, float]:
        cfg = self.cfg
        error = wrap_angle(self._turn_target_rad - s.heading_rad)
        self._turn_confirmed = self._turn_confirmed + 1 if abs(error) < cfg.TURN_TOLERANCE_RAD else 0
        timed_out = s.t_s - self._state_since_s > cfg.TURN_TIMEOUT_S
        if self._turn_confirmed >= cfg.TURN_CONFIRM_STEPS or timed_out:
            self._nominal_rad = snap_to_quarter_turn(self._turn_target_rad)
            self._settled_at_m = s.travelled_m
            self._count_turnaround(s)
            self._right.clear()
            return self._enter(self._turn_after, s)
        # Fast for large errors, slow near the target, never below TURN_MIN so it always arrives.
        speed = max(min(abs(cfg.TURN_GAIN_RAD_S_PER_RAD * error), cfg.TURN_MAX_RAD_S), cfg.TURN_MIN_RAD_S)
        speed = math.copysign(speed, error)
        return -speed, speed  # positive error = left turn: left wheel back, right wheel forward

    def _count_turnaround(self, s: Sensors) -> None:
        # Dead-end turnaround: in a dead end the robot turns left at the end wall, drives
        # about 18 cm across and turns left again. Two left turns at maze corners are at
        # least a wall length apart, so two "front blocked" left turns less than
        # TURNAROUND_MAX_DRIVE_M apart mean a dead end. The scout uses this to notice
        # arriving at an entrance.
        if not self._front_left_turn:
            self._last_left_turn_end_m = None  # a right turn or a hazard turn breaks the pair
            return
        previous = self._last_left_turn_end_m
        if previous is not None and s.travelled_m - previous < self.cfg.TURNAROUND_MAX_DRIVE_M:
            self.turnarounds += 1
            self._last_left_turn_end_m = None
        else:
            self._last_left_turn_end_m = s.travelled_m

    def _back_off(self, s: Sensors) -> tuple[float, float]:
        backed = self._travel_at_entry_m - s.travelled_m
        if backed >= self.cfg.BACKOFF_DISTANCE_M or s.t_s - self._state_since_s > BACK_OFF_TIMEOUT_S:
            return self._start_turn(s, self.nominal_rad + QUARTER_TURN_RAD, FollowerState.CROSS)
        return self._drive(-self.cfg.BACKOFF_SPEED_M_S, self._heading_hold(s))

    def _cross(self, s: Sensors) -> tuple[float, float]:
        # Drive straight over to the far wall (no wall following here), then turn left.
        timed_out = s.t_s - self._state_since_s > self.cfg.CROSS_TIMEOUT_S
        if self._front_blocked(s) or timed_out:
            return self._start_turn(s, self.nominal_rad + QUARTER_TURN_RAD, FollowerState.FOLLOW)
        return self._drive(self.cfg.CRUISE_SPEED_M_S, self._heading_hold(s))


class Odometry:
    """Dead reckoning: each step's wheel travel moved along the compass heading.

    The compass does not drift, so only wheel slip adds up as position error. The start
    pose comes from config.START_POSES, so both robots share the world frame.
    """

    def __init__(self, start: Pose) -> None:
        self.pose = start
        self.distance_m = 0.0  # path length, reversing counts as well
        self.travelled_m = 0.0  # signed path length, reversing subtracts (the back-off uses it)
        self._last_enc: tuple[float, float] | None = None

    def update(self, enc_left_rad: float, enc_right_rad: float, heading_rad: float) -> Pose:
        if self._last_enc is None:
            # The first reading only sets the reference.
            self._last_enc = (enc_left_rad, enc_right_rad)
            self.pose = Pose(self.pose.x, self.pose.y, heading_rad)
            return self.pose
        d_left = (enc_left_rad - self._last_enc[0]) * WHEEL_RADIUS_M
        d_right = (enc_right_rad - self._last_enc[1]) * WHEEL_RADIUS_M
        self._last_enc = (enc_left_rad, enc_right_rad)
        # Turning in place moves the wheels in opposite directions, so the mean is ~0.
        step_m = (d_left + d_right) / 2
        self.distance_m += abs(step_m)
        self.travelled_m += step_m
        self.pose = Pose(
            self.pose.x + step_m * math.cos(heading_rad),
            self.pose.y + step_m * math.sin(heading_rad),
            heading_rad,
        )
        return self.pose
