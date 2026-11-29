"""Motion layer of the scout: the reactive wall follower and wheel odometry.

Purpose: every simulation step WallFollower turns the robot's own sensor readings
into two wheel speeds, and Odometry turns the wheel encoders and the compass into
an estimated pose. There is no map and no junction logic, only reactive rules.
The scout (controllers/scout) and the motion test controllers (motion_test_30 and
motion_test_12, through controllers/motion_common/runner.py) share this code; they
differ only in the numbers of their config.py.

Rules (the right-hand rule, so a maze without loops is explored completely):
  FOLLOW        Keep the lane. Two sources, set by config.LATERAL_SOURCE:
                "right_wall" holds the right IR sensor (ps2) at a target value, which
                is a fixed gap to the right wall; "centre" uses ps5 - ps2 as the error
                so the robot stays between both walls.
  No wall in reach (the start, or after a U-turn): drive on at a shallow angle (config.
                FIND_WALL_ANGLE_RAD) towards the right wall until the right IR sees it.
  Front blocked (ps0 or ps7 high): stop, turn left in place by 90 degrees. The wall
                that was in front becomes the right wall, so a dead end is simply two
                such turns with a short drive along the end wall in between. If the
                robot is not aligned with the corridor (it came at the wall at an
                angle) it only turns back to the corridor direction instead.
  Right wall lost (ps2 drops in a step): an opening on the right. Drive on a short
                distance (PASS_OPENING), turn right in place by 90 degrees and go on.
  Hazard (a floor sensor below config.HAZARD_GS_BELOW for config.HAZARD_CONFIRM_STEPS
                steps in a row): stop, back off (BACK_OFF),
                turn left, drive across to the far wall (CROSS), turn left again. This is
                a U-turn that ends on the other wall, which is where the right-hand
                rule wants to be after turning around.

Two control modes (config.MODE): "bang_bang" steers by a fixed amount when the error
is outside a dead band; "p" steers in proportion to the error and damps it with the
heading error from the compass (a PD controller, named "p" in the experiments).

Dead-end turnaround (SPEC section 6, arrival at an entrance): two "front blocked" left
turns with less than config.TURNAROUND_MAX_DRIVE_M driven between them and no right turn
in between. WallFollower counts these in `turnarounds`; the scout compares the count
between steps to notice a new one.

This module uses no devices and does not import Webots, so it can be tested with
pytest. The Webots sides are controllers/scout/scout.py and motion_common/runner.py. Units are SI (metres, seconds, radians);
IR values are raw e-puck proximity readings (about 67 means "nothing there").
"""

import math
from collections import deque
from dataclasses import dataclass
from enum import StrEnum
from types import ModuleType
from typing import Any

from datatypes import Pose

# e-puck geometry, from the Webots PROTO (also used in feat/motion-layer).
WHEEL_RADIUS_M = 0.0205
AXLE_TRACK_M = 0.052
MAX_WHEEL_SPEED_RAD_S = 6.28

# Indices of the IR distance sensors ps0..ps7 (ps0 front right, ps2 right, ps5 left, ps7 front left).
PS_FRONT_RIGHT, PS_RIGHT, PS_LEFT, PS_FRONT_LEFT = 0, 2, 5, 7
# Right-wall readings kept for the "wall lost" test: 3 from before and 2 from now.
HISTORY_LEN = 5
HISTORY_BEFORE = 3
# Readings averaged for the lane-keeping error, to take the noise (about +-4) out of it.
SMOOTHING_LEN = 2
QUARTER_TURN_RAD = math.pi / 2
# A state that does not finish within this time is left anyway (never get stuck for good).
BACK_OFF_TIMEOUT_S = 5.0


class State(StrEnum):
    """What the robot is doing."""

    FOLLOW = "FOLLOW"
    PASS_OPENING = "PASS_OPENING"
    TURN = "TURN"
    BACK_OFF = "BACK_OFF"
    CROSS = "CROSS"


@dataclass(frozen=True)
class Sensors:
    """Everything the follower reads in one step.

    Attributes:
        t_s: Simulation time in seconds.
        ps: The eight IR proximity values ps0..ps7.
        gs: The three floor sensor values gs0..gs2.
        heading_rad: Compass heading in radians, counter-clockwise from east (+x).
        travelled_m: Path length driven so far in metres, from the wheel encoders
            (negative while reversing; turning in place adds nothing).
    """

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


def apply_overrides(cfg: ModuleType, argv: list[str]) -> list[str]:
    """Override config values from NAME=VALUE command line arguments.

    Args:
        cfg: The controller's config module.
        argv: The controller's arguments (without the program name).

    Returns:
        The overrides that were applied, as "NAME=VALUE" strings, for the log.

    Raises:
        AttributeError: If a name is not in the config module (a typo must not be silently ignored).
    """
    applied = []
    for item in argv:
        if "=" not in item:
            continue
        name, value = item.split("=", 1)
        if not hasattr(cfg, name):
            # Name the real file: the supervisor passes supervisor_config, the scout config.
            raise AttributeError(f"{cfg.__name__}.py has no setting {name!r}")
        current = getattr(cfg, name)
        if isinstance(current, bool):
            # bool("False") would be True, so booleans are read from the text.
            setattr(cfg, name, value.strip().lower() in ("1", "true", "yes", "on"))
        else:
            setattr(cfg, name, type(current)(value))
        applied.append(item)
    return applied


def heading_from_compass(values: list[float] | tuple[float, ...]) -> float:
    """Heading from a Webots compass reading.

    In these worlds the compass vector is (0, 1) when the robot faces east, (1, 0)
    when it faces north and (0, -1) when it faces west (checked in Webots R2025a),
    so the heading is atan2(x, y).

    Args:
        values: The compass vector (x, y, z).

    Returns:
        Heading in radians, counter-clockwise from east, in (-pi, pi].
    """
    return math.atan2(values[0], values[1])


def clip(value: float, limit: float) -> float:
    """Limit a value to the range [-limit, +limit]."""
    return max(-limit, min(limit, value))


def mean(values: list[float] | deque[float]) -> float:
    """Average of a non-empty sequence."""
    return sum(values) / len(values)


class WallFollower:
    """The right-hand-rule wall follower. Call update() once per simulation step."""

    def __init__(self, cfg: Any) -> None:
        """Create a follower.

        Args:
            cfg: The controller's config module (see motion_test_30/config.py for
                every name that is used).
        """
        self.cfg = cfg
        self.state = State.FOLLOW
        self.events: list[str] = []  # human-readable log of state changes, printed by runner.py
        self._nominal_rad: float | None = None  # the corridor direction the robot is aligned with
        self._right: deque[float] = deque(maxlen=HISTORY_LEN)  # recent ps2 readings
        self._left: deque[float] = deque(maxlen=HISTORY_LEN)  # recent ps5 readings
        self._state_since_s = 0.0
        self._travel_at_entry_m = 0.0
        self._settled_at_m = 0.0  # travelled_m at the end of the last manoeuvre
        self._turn_target_rad = 0.0
        self._turn_after = State.FOLLOW
        self._turn_confirmed = 0
        self._hazard_steps = 0  # floor readings below the threshold in a row
        self.turnarounds = 0  # dead-end turnarounds so far (see the module docstring)
        # travelled_m at the end of the last "front blocked" left turn, or None if the
        # last turn was something else (a right turn or a hazard manoeuvre).
        self._last_left_turn_end_m: float | None = None
        self._front_left_turn = False  # the current turn is a left turn at a wall across the corridor

    # --- public ---------------------------------------------------------------

    def update(self, s: Sensors) -> tuple[float, float]:
        """Decide the wheel speeds for this step.

        Args:
            s: The current sensor readings.

        Returns:
            (left, right) wheel speeds in rad/s.
        """
        if self._nominal_rad is None:
            self._nominal_rad = snap_to_quarter_turn(s.heading_rad)
        self._right.append(s.ps[PS_RIGHT])
        self._left.append(s.ps[PS_LEFT])
        handlers = {
            State.FOLLOW: self._follow,
            State.PASS_OPENING: self._pass_opening,
            State.TURN: self._turn,
            State.BACK_OFF: self._back_off,
            State.CROSS: self._cross,
        }
        return handlers[self.state](s)

    # --- helpers --------------------------------------------------------------

    @property
    def nominal_rad(self) -> float:
        """The heading the robot is aligned with (a multiple of 90 degrees)."""
        assert self._nominal_rad is not None
        return self._nominal_rad

    def _enter(self, state: State, s: Sensors, why: str) -> tuple[float, float]:
        """Change state, log it, and stop the wheels for this step."""
        self.events.append(f"t={s.t_s:6.2f} {self.state} -> {state}: {why}")
        self.state = state
        self._state_since_s = s.t_s
        self._travel_at_entry_m = s.travelled_m
        return 0.0, 0.0

    def _drive(self, speed_m_s: float, steer_m_s: float) -> tuple[float, float]:
        """Convert a forward speed and a steering amount into wheel speeds.

        Args:
            speed_m_s: Forward speed of the robot centre (negative reverses).
            steer_m_s: Speed difference between the wheels' ground speeds, positive to
                turn right (the left wheel runs faster).

        Returns:
            (left, right) wheel speeds in rad/s, limited to the motors' maximum.
        """
        left = (speed_m_s + steer_m_s) / WHEEL_RADIUS_M
        right = (speed_m_s - steer_m_s) / WHEEL_RADIUS_M
        return clip(left, MAX_WHEEL_SPEED_RAD_S), clip(right, MAX_WHEEL_SPEED_RAD_S)

    def _heading_hold(self, s: Sensors, aim_right_rad: float = 0.0) -> float:
        """Steering that brings the heading back to the corridor direction.

        Args:
            s: The current sensor readings.
            aim_right_rad: Aim this far to the right of the corridor direction instead.

        Returns:
            Steering in m/s: positive when the robot is turned left of where it should
            point, which is a right-hand correction (see _drive).
        """
        error = wrap_angle(s.heading_rad - (self.nominal_rad - aim_right_rad))
        return self.cfg.HEADING_GAIN_M_S_PER_RAD * error

    def _front_blocked(self, s: Sensors) -> bool:
        """True if a wall (or something else) is right in front of the robot."""
        return max(s.ps[PS_FRONT_RIGHT], s.ps[PS_FRONT_LEFT]) > self.cfg.FRONT_BLOCKED_IR

    def _right_wall_lost(self) -> bool:
        """True when the right IR reading has just dropped in a step.

        A robot that slowly drifts away from the wall moves through the readings
        105, 90, 76, 67 over many steps. An opening in the wall is different: the
        reading falls from about the target to "nothing" within one step. So the
        average of the last two readings is compared with the three before them.
        """
        if len(self._right) < HISTORY_LEN:
            return False
        before = mean(list(self._right)[:HISTORY_BEFORE])
        now = mean(list(self._right)[HISTORY_BEFORE:])
        return before >= self.cfg.RIGHT_WAS_SEEN_IR and now < self.cfg.RIGHT_LOST_IR

    def _correction(self, error_ir: float) -> float:
        """Steering for a lane error, positive meaning "steer right".

        Args:
            error_ir: Lane error in IR counts; positive means the robot should move right.

        Returns:
            Steering in m/s: a fixed amount outside the dead band (bang-bang) or in
            proportion to the error (p), limited to STEER_LIMIT_M_S.
        """
        if self.cfg.MODE == "bang_bang":
            if error_ir > self.cfg.BANG_BANG_DEADBAND_IR:
                return self.cfg.BANG_BANG_STEER_M_S
            if error_ir < -self.cfg.BANG_BANG_DEADBAND_IR:
                return -self.cfg.BANG_BANG_STEER_M_S
            return 0.0
        return clip(self.cfg.P_GAIN_M_S_PER_IR * error_ir, self.cfg.STEER_LIMIT_M_S)

    def _lane_steering(self, s: Sensors) -> float:
        """Steering that keeps the robot in its lane, positive meaning "steer right"."""
        cfg = self.cfg
        right = mean(list(self._right)[-SMOOTHING_LEN:])
        left = mean(list(self._left)[-SMOOTHING_LEN:])
        right_seen = right >= cfg.WALL_SEEN_IR
        left_seen = left >= cfg.WALL_SEEN_IR
        if cfg.LATERAL_SOURCE == "centre" and right_seen and left_seen:
            # ps5 - ps2 is positive when the robot is too far left; steer right.
            steer = self._correction(left - right)
        elif right_seen:
            # A reading above the target means too close to the right wall; steer left.
            steer = -self._correction(right - cfg.RIGHT_TARGET_IR)
        elif cfg.LATERAL_SOURCE == "right_wall" or left_seen:
            # No right wall in reach: aim a little to the right of the corridor direction, so
            # the robot closes in on the wall slowly instead of hitting it.
            return clip(self._heading_hold(s, cfg.FIND_WALL_ANGLE_RAD), cfg.STEER_LIMIT_M_S)
        else:
            steer = 0.0
        if cfg.MODE == "p":
            steer += self._heading_hold(s)  # the damping term
        return clip(steer, cfg.STEER_LIMIT_M_S)

    # --- states ---------------------------------------------------------------

    def _follow(self, s: Sensors) -> tuple[float, float]:
        """FOLLOW: check the three events in order of importance, else keep the lane."""
        # One low floor reading can be a dip while accelerating (the robot pitches
        # forward), so only several low readings in a row count as a hazard.
        self._hazard_steps = self._hazard_steps + 1 if min(s.gs) < self.cfg.HAZARD_GS_BELOW else 0
        if self._hazard_steps >= self.cfg.HAZARD_CONFIRM_STEPS:
            self._hazard_steps = 0
            self._right.clear()
            return self._enter(State.BACK_OFF, s, f"hazard, floor sensors {min(s.gs):.0f}")
        if self._front_blocked(s):
            if abs(wrap_angle(s.heading_rad - self.nominal_rad)) > self.cfg.FRONT_ALIGNED_TOLERANCE_RAD:
                # Not a wall across the corridor: the robot came at a side wall at an angle.
                return self._start_turn(s, self.nominal_rad, State.FOLLOW, "front blocked at an angle, realign")
            return self._start_turn(
                s, self.nominal_rad + QUARTER_TURN_RAD, State.FOLLOW, "front blocked, turn left", front_left=True
            )
        if self._right_wall_lost() and s.travelled_m - self._settled_at_m >= self.cfg.SETTLE_DISTANCE_M:
            return self._enter(State.PASS_OPENING, s, "right wall lost")
        return self._drive(self.cfg.CRUISE_SPEED_M_S, self._lane_steering(s))

    def _pass_opening(self, s: Sensors) -> tuple[float, float]:
        """PASS_OPENING: drive on until the robot's centre is beside the middle of the lane, then turn right."""
        driven = s.travelled_m - self._travel_at_entry_m
        timed_out = s.t_s - self._state_since_s > self.cfg.PASS_TIMEOUT_S
        if driven >= self.cfg.PASS_DISTANCE_M or self._front_blocked(s) or timed_out:
            return self._start_turn(s, self.nominal_rad - QUARTER_TURN_RAD, State.FOLLOW, "opening reached, turn right")
        return self._drive(self.cfg.CRUISE_SPEED_M_S, self._heading_hold(s))

    def _start_turn(
        self, s: Sensors, target_rad: float, after: State, why: str, front_left: bool = False
    ) -> tuple[float, float]:
        """Begin turning in place to a heading.

        Args:
            s: The current sensor readings.
            target_rad: Heading to turn to.
            after: State to go to when the turn is done.
            why: Reason written to the event log.
            front_left: True for a left turn at a wall across the corridor (the
                only kind of turn the dead-end turnaround counter looks at).

        Returns:
            The wheel speeds of the first TURN step.
        """
        self._turn_target_rad = wrap_angle(target_rad)
        self._turn_after = after
        self._turn_confirmed = 0
        self._front_left_turn = front_left
        # "Several low readings in a row" must not carry over a turn: readings
        # from before and after the turn are not in a row.
        self._hazard_steps = 0
        return self._enter(State.TURN, s, why)

    def _turn(self, s: Sensors) -> tuple[float, float]:
        """TURN: rotate in place until the compass heading matches the target."""
        cfg = self.cfg
        error = wrap_angle(self._turn_target_rad - s.heading_rad)
        self._turn_confirmed = self._turn_confirmed + 1 if abs(error) < cfg.TURN_TOLERANCE_RAD else 0
        timed_out = s.t_s - self._state_since_s > cfg.TURN_TIMEOUT_S
        if self._turn_confirmed >= cfg.TURN_CONFIRM_STEPS or timed_out:
            self._nominal_rad = snap_to_quarter_turn(self._turn_target_rad)
            self._settled_at_m = s.travelled_m
            self._count_turnaround(s)
            self._right.clear()
            self._left.clear()
            why = "turn timed out" if timed_out else f"heading {math.degrees(s.heading_rad):.0f} deg"
            return self._enter(self._turn_after, s, why)
        # Fast for large errors, slow near the target; never below TURN_MIN so it always arrives.
        speed = max(min(abs(cfg.TURN_GAIN_RAD_S_PER_RAD * error), cfg.TURN_MAX_RAD_S), cfg.TURN_MIN_RAD_S)
        speed = math.copysign(speed, error)
        return -speed, speed  # a positive error is a left turn: left wheel back, right wheel forward

    def _count_turnaround(self, s: Sensors) -> None:
        """Count a dead-end turnaround when a turn has just finished.

        In a dead end the robot turns left at the end wall, drives across the
        corridor (about 18 cm in a 30 cm corridor) and turns left again at the
        other side wall. Two left turns at a corner of the maze are always at least
        a whole wall length apart, so a short drive between two "front blocked"
        left turns means the robot has just turned around in a dead end.

        Known limitation: a "front blocked at an angle, realign" turn during the
        crossing breaks the pair, so that dead end is not counted. It never
        happened in the headless runs.

        Args:
            s: The current sensor readings (travelled_m is used).
        """
        if not self._front_left_turn:
            self._last_left_turn_end_m = None  # a right turn or a hazard turn breaks the pair
            return
        previous = self._last_left_turn_end_m
        if previous is not None and s.travelled_m - previous < self.cfg.TURNAROUND_MAX_DRIVE_M:
            self.turnarounds += 1
            self.events.append(f"t={s.t_s:6.2f} dead-end turnaround #{self.turnarounds}")
            self._last_left_turn_end_m = None  # the next pair starts fresh
        else:
            self._last_left_turn_end_m = s.travelled_m

    def _back_off(self, s: Sensors) -> tuple[float, float]:
        """BACK_OFF: reverse a short distance away from the hazard, then turn left."""
        backed = self._travel_at_entry_m - s.travelled_m
        if backed >= self.cfg.BACKOFF_DISTANCE_M or s.t_s - self._state_since_s > BACK_OFF_TIMEOUT_S:
            return self._start_turn(s, self.nominal_rad + QUARTER_TURN_RAD, State.CROSS, "hazard, turn to the far wall")
        return self._drive(-self.cfg.BACKOFF_SPEED_M_S, self._heading_hold(s))

    def _cross(self, s: Sensors) -> tuple[float, float]:
        """CROSS: drive over to the far wall (the right-wall rule is off), then turn left."""
        timed_out = s.t_s - self._state_since_s > self.cfg.CROSS_TIMEOUT_S
        if self._front_blocked(s) or timed_out:
            return self._start_turn(s, self.nominal_rad + QUARTER_TURN_RAD, State.FOLLOW, "far wall reached, turn left")
        return self._drive(self.cfg.CRUISE_SPEED_M_S, self._heading_hold(s))


class Odometry:
    """Estimated pose from the wheel encoders and the compass (SPEC section 7).

    x and y are dead reckoning: the distance each wheel turned since the last
    step, times the wheel radius, averaged over both wheels, moved along the
    current compass heading. The heading comes straight from the compass, which
    does not drift, so only the wheel slip adds up as position error. The start
    pose comes from config.START_POSES, so both robots share the world frame.
    """

    def __init__(self, start: Pose) -> None:
        """Start the estimate at a known pose.

        Args:
            start: The robot's start pose in the world frame (metres, radians).
        """
        self.pose = start
        self.distance_m = 0.0  # path length driven so far (reversing counts as well)
        # Signed path length: reversing subtracts. The wall follower measures its
        # back-off distance with it (motion.Sensors.travelled_m).
        self.travelled_m = 0.0
        self._last_enc: tuple[float, float] | None = None

    def update(self, enc_left_rad: float, enc_right_rad: float, heading_rad: float) -> Pose:
        """Move the estimate by one step.

        Args:
            enc_left_rad: Left wheel encoder angle in radians (total, as Webots gives it).
            enc_right_rad: Right wheel encoder angle in radians.
            heading_rad: Compass heading in radians, counter-clockwise from east.

        Returns:
            The new estimated pose (x and y in metres, heading in radians).
        """
        if self._last_enc is None:
            # The first reading only sets the reference; the robot has not moved yet.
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
